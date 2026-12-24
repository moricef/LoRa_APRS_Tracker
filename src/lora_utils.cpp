/* Copyright (C) 2025 Ricardo Guzman - CA2RXU
 * 
 * This file is part of LoRa APRS Tracker.
 * 
 * LoRa APRS Tracker is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or 
 * (at your option) any later version.
 * 
 * LoRa APRS Tracker is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
 * GNU General Public License for more details.
 * 
 * You should have received a copy of the GNU General Public License
 * along with LoRa APRS Tracker. If not, see <https://www.gnu.org/licenses/>.
 */

#include <esp_log.h>
#include <RadioLib.h>
#include <atomic>
#include "lora_tx_queue.h"
#include "sd_logger.h"
#include "shared_spi_guard.h"
#include <SPI.h>
#if defined(CROWPANEL_ADVANCE_35)
#include "esp32-hal-matrix.h"   // pinMatrixOutAttach/InAttach for GPIO matrix remapping
#include "soc/gpio_sig_map.h"   // SPI3_CLK_OUT_IDX, SPI3_D_IN_IDX, SPI3_Q_OUT_IDX
#endif
#include <freertos/semphr.h>
#include "notification_utils.h"
#include "configuration.h"
#include "board_pinout.h"
#include "lora_utils.h"
#include "native_aprs.h"
#include "lacf_tracker.h"
#include "voice_loopback.h"
#include <esp_timer.h>

#include "display.h"
#include "station_utils.h"
#include "storage_utils.h"
#ifdef USE_LVGL_UI
#include "lvgl_ui.h"
#endif

extern Configuration    Config;
extern LoraType         *currentLoRaType;
extern uint8_t          loraIndex;
extern int              loraIndexSize;
extern SemaphoreHandle_t spiMutex;

static const char *TAG = "LoRa";

// CrowPanel: display owns FSPI (SPI2_HOST), SD owns HSPI (SPI3_HOST) at boot.
// LoRa gets a dedicated SPIClass on HSPI — pin reconfiguration via loraSpiBegin()
// before each LoRa operation (spiMutex protects against SD contention).
#if defined(CROWPANEL_ADVANCE_35)
    SPIClass loraSPI(HSPI);
#endif
static inline void loraSpiBegin() {
    #if defined(CROWPANEL_ADVANCE_35)
    // Direct GPIO matrix remap — SPIClass::begin() is idempotent (_spi non-null → no-op)
    pinMatrixOutAttach(RADIO_SCLK_PIN, SPI3_CLK_OUT_IDX, false, false);
    pinMatrixOutAttach(RADIO_MOSI_PIN, SPI3_D_OUT_IDX,   false, false);
    pinMatrixInAttach( RADIO_MISO_PIN, SPI3_Q_IN_IDX,    false);
    #endif
}
static inline void loraSpiEnd() {
    #if defined(CROWPANEL_ADVANCE_35)
    // Restore SD pins on HSPI GPIO matrix
    pinMatrixOutAttach(BOARD_SDCARD_SCK,  SPI3_CLK_OUT_IDX, false, false);
    pinMatrixOutAttach(BOARD_SDCARD_MOSI, SPI3_D_OUT_IDX,   false, false);
    pinMatrixInAttach( BOARD_SDCARD_MISO, SPI3_Q_IN_IDX,    false);
    #endif
}

static std::atomic<bool> operationDone{false};
bool loraInitOk      = false;  // Set true only after successful radio.begin()

// Flags for configuration changes to apply outside ISR
bool pendingFrequencyChange = false;
int pendingLoraIndex = -1;
bool pendingDataRateChange = false;
int pendingDataRate = -1;

#if defined(HAS_SX1262)
    #if defined(CROWPANEL_ADVANCE_35)
        // CrowPanel: LoRa on HSPI, display on FSPI. IO2 shared with TFT RST — managed manually.
        SX1262 radio = new Module(RADIO_CS_PIN, RADIO_DIO1_PIN, RADIOLIB_NC, RADIO_BUSY_PIN, loraSPI);
    #else
        SX1262 radio = new Module(RADIO_CS_PIN, RADIO_DIO1_PIN, RADIO_RST_PIN, RADIO_BUSY_PIN);
    #endif
#endif
#if defined(HAS_SX1268)
    #if defined(LIGHTTRACKER_PLUS_1_0)
        SPIClass loraSPI(FSPI);
        SX1268 radio = new Module(RADIO_CS_PIN, RADIO_DIO1_PIN, RADIO_RST_PIN, RADIO_BUSY_PIN, loraSPI); 
    #else
        SX1268 radio = new Module(RADIO_CS_PIN, RADIO_DIO1_PIN, RADIO_RST_PIN, RADIO_BUSY_PIN);
    #endif
#endif
#if defined(HAS_SX1278)
    SX1278 radio = new Module(RADIO_CS_PIN, RADIO_BUSY_PIN, RADIO_RST_PIN);
#endif
#if defined(HAS_SX1276)
    SX1276 radio = new Module(RADIO_CS_PIN, RADIO_BUSY_PIN, RADIO_RST_PIN);
#endif
#if defined(HAS_LLCC68) //  LLCC68 supports spreading factor only in range of 5-11!
    LLCC68 radio = new Module(RADIO_CS_PIN, RADIO_DIO1_PIN, RADIO_RST_PIN, RADIO_BUSY_PIN);
#endif

namespace LoRa_Utils {

    static LoRaTx::Queue tx;
    static uint32_t lastAnnouncement = 0;
    static bool announced = false;
    static bool reapplyProfile = false;
    static bool voiceActive = false;     // radio on the voice channel

    bool txPending() { return tx.pending(); }
    size_t txAvailable() { return tx.available(); }

    // Caller owns SPI and has selected the LoRa pins.
    static int startRx() {
        operationDone = false;
        #ifdef HAS_SX1262
        // Voice channel: continuous RX, so that a late read of one packet no
        // longer makes the radio miss the next one (packets 48 ms apart).
        // readData() reads the last packet at its buffer offset and clears the
        // interrupt without leaving RX. APRS keeps the single-shot mode.
        if (voiceActive) return radio.startReceive(RADIOLIB_SX126X_RX_TIMEOUT_INF);
        return radio.startReceive(RADIOLIB_SX126X_RX_TIMEOUT_NONE);
        #else
        return radio.startReceive();
        #endif
    }

    // Time of the last radio interrupt (end of RX or TX), for the voice mode
    // measurement of how long the radio waits before it listens again.
    static volatile uint32_t irqAtUs = 0;

    void setFlag(void) {
        irqAtUs = static_cast<uint32_t>(esp_timer_get_time());
        operationDone = true;
    }

    void requestFrequencyChange(int newLoraIndex) {
        // ISR-safe function - just sets a flag
        pendingLoraIndex = newLoraIndex;
        pendingFrequencyChange = true;
    }

    void requestDataRateChange(int newDataRate) {
        // ISR-safe function - just sets a flag
        pendingDataRate = newDataRate;
        pendingDataRateChange = true;
    }

    void processPendingChanges() {
        if (!loraInitOk || txPending() || operationDone) return;
        // Call from main loop, not from ISR
        if (reapplyProfile) {
            reapplyProfile = false;
            applyLoraConfig();
        }
        if (pendingFrequencyChange) {
            pendingFrequencyChange = false;
            if (pendingLoraIndex >= 0 && pendingLoraIndex < loraIndexSize) {
                String profileName = Config.loraTypes[pendingLoraIndex].profileName;

                if (pendingLoraIndex != loraIndex) {
                    loraIndex = pendingLoraIndex;
                    #ifndef USE_LVGL_UI
                        displayShow("LORA PROFILE>", "", "CHANGED TO: " + profileName, "", "", "", 2000);
                    #else
                        LVGL_UI::refreshLoRaInfo();
                    #endif
                    applyLoraConfig();
                    STATION_Utils::saveIndex(1, loraIndex);
                } else {
                    // Already on this frequency, just show confirmation
                    #ifndef USE_LVGL_UI
                        displayShow("LORA PROFILE>", "", "ALREADY ON: " + profileName, "", "", "", 2000);
                    #endif
                }
            }
        }

        if (pendingDataRateChange) {
            pendingDataRateChange = false;
            if (pendingDataRate > 0) {
                #ifndef USE_LVGL_UI
                    displayShow("DATA RATE>", "", "CHANGED TO: " + String(pendingDataRate) + " bps", "", "", "", 2000);
                #endif
                setDataRate(pendingDataRate);
                STATION_Utils::saveIndex(1, loraIndex);
                #ifdef USE_LVGL_UI
                    LVGL_UI::refreshLoRaInfo();
                #endif
            }
        }
    }

    int calculateDataRate(int sf, int cr, int bw) {
        // LoRa physical bit rate, rounded to the nearest bit per second.
        if (sf < 5 || sf > 12 || cr < 5 || cr > 8 || bw <= 0) return 0;
        double rate = (double)sf * ((double)bw / (1 << sf)) * (4.0 / cr);
        return (int)(rate + 0.5);
    }

    DataRateConfig getDataRateConfig(int dataRate) {
        // Map the 6 speeds to their LoRa parameters
        const DataRateConfig configs[] = {
            {293,  12, 5, 125000},  // SF12, CR4/5
            {244,  12, 6, 125000},  // SF12, CR4/6
            {209,  12, 7, 125000},  // SF12, CR4/7
            {183,  12, 8, 125000},  // SF12, CR4/8
            {610,  10, 8, 125000},  // SF10, CR4/8
            {1256,  9, 7, 125000}   // SF9, CR4/7
        };

        for (int i = 0; i < 6; i++) {
            if (configs[i].dataRate == dataRate) {
                return configs[i];
            }
        }

        // Default value if not found
        return configs[0];  // 293 bps
    }

    int getNextDataRate(int currentDataRate) {
        // The 6 available speeds
        const int dataRates[] = {293, 244, 209, 183, 610, 1256};

        for (int i = 0; i < 6; i++) {
            if (dataRates[i] == currentDataRate) {
                return dataRates[(i + 1) % 6];  // Cycle through the 6 options
            }
        }

        return 293;  // Default value
    }

    void changeDataRate() {
        int currentDataRate = Config.loraTypes[loraIndex].dataRate;
        int nextDataRate = getNextDataRate(currentDataRate);
        setDataRate(nextDataRate);
    }

    void setDataRate(int dataRate) {
        if (txPending()) {
            requestDataRateChange(dataRate);
            return;
        }
        DataRateConfig config = getDataRateConfig(dataRate);

        // Update configuration
        Config.loraTypes[loraIndex].dataRate = config.dataRate;
        Config.loraTypes[loraIndex].spreadingFactor = config.spreadingFactor;
        Config.loraTypes[loraIndex].codingRate4 = config.codingRate4;
        Config.loraTypes[loraIndex].signalBandwidth = config.signalBandwidth;

        currentLoRaType = &Config.loraTypes[loraIndex];

        // Reconfigure radio with new parameters
        if (spiMutex) xSemaphoreTakeRecursive(spiMutex, portMAX_DELAY);
        loraSpiBegin();
        radio.setSpreadingFactor(config.spreadingFactor);
        radio.setCodingRate(config.codingRate4);
        float signalBandwidth = config.signalBandwidth / 1000;
        radio.setBandwidth(signalBandwidth);
        startRx();
        loraSpiEnd();
        if (spiMutex) xSemaphoreGiveRecursive(spiMutex);

        ESP_LOGI(TAG, "Data Rate changed to %d bps (SF%d, CR4/%d)",
                   dataRate, config.spreadingFactor, config.codingRate4);
        Config.writeFile();
    }

    void applyLoraConfig() {
        if (txPending()) {
            reapplyProfile = true;
            return;
        }
        voiceActive = false;
        // Apply current loraIndex configuration to radio
        // Safety check: ensure loraIndex is valid
        if (loraIndex < 0 || loraIndex >= loraIndexSize) {
            ESP_LOGE(TAG, "Invalid loraIndex: %d (max: %d)", loraIndex, loraIndexSize);
            loraIndex = 0;  // Reset to safe default
        }

        currentLoRaType = &Config.loraTypes[loraIndex];

        // Validate frequency and bandwidth values
        #if defined(LORA_FREQ_MIN) && defined(LORA_FREQ_MAX)
            // Board-specific frequency validation
            if (currentLoRaType->frequency < LORA_FREQ_MIN || currentLoRaType->frequency > LORA_FREQ_MAX) {
                ESP_LOGE(TAG, "Frequency %ld Hz out of range (%ld-%ld)",
                    currentLoRaType->frequency, (long)LORA_FREQ_MIN, (long)LORA_FREQ_MAX);
                return;
            }
        #else
            // Generic frequency validation
            if (currentLoRaType->frequency < 100000000 || currentLoRaType->frequency > 1000000000) {
                ESP_LOGE(TAG, "Invalid frequency value: %ld", currentLoRaType->frequency);
                return;
            }
        #endif
        if (currentLoRaType->signalBandwidth < 1000 || currentLoRaType->signalBandwidth > 1000000) {
            ESP_LOGE(TAG, "Invalid bandwidth value: %ld", currentLoRaType->signalBandwidth);
            return;
        }

        float freq = (float)currentLoRaType->frequency/1000000;
        if (spiMutex) xSemaphoreTakeRecursive(spiMutex, portMAX_DELAY);
        loraSpiBegin();
        radio.setFrequency(freq);
        radio.setSpreadingFactor(currentLoRaType->spreadingFactor);
        float signalBandwidth = currentLoRaType->signalBandwidth/1000;
        radio.setBandwidth(signalBandwidth);
        radio.setCodingRate(currentLoRaType->codingRate4);
        #if (defined(HAS_SX1268) || defined(HAS_SX1262)) && !defined(HAS_1W_LORA)
            radio.setOutputPower(constrain(currentLoRaType->power + 2, -9, 22));   // SX126x: -9..22 dBm
        #endif
        #if defined(HAS_SX1278) || defined(HAS_SX1276) || defined(HAS_1W_LORA)
            radio.setOutputPower(currentLoRaType->power);
        #endif
        startRx();
        loraSpiEnd();
        if (spiMutex) xSemaphoreGiveRecursive(spiMutex);

        String currentLoRainfo = "LoRa ";
        currentLoRainfo += currentLoRaType->profileName;
        currentLoRainfo += " / Freq: ";
        currentLoRainfo += String(currentLoRaType->frequency);
        currentLoRainfo += " / SF:";
        currentLoRainfo += String(currentLoRaType->spreadingFactor);
        currentLoRainfo += " / CR: ";
        currentLoRainfo += String(currentLoRaType->codingRate4);

        ESP_LOGI(TAG, "%s", currentLoRainfo.c_str());
    }

    bool setVoiceChannel(bool on, long frequency, int spreadingFactor, long bandwidth, int codingRate4) {
        if (!loraInitOk || txPending()) return false;
        if (!on) {
            applyLoraConfig();
            return true;
        }
        const int power = currentLoRaType ? currentLoRaType->power : 20;
        if (spiMutex) xSemaphoreTakeRecursive(spiMutex, portMAX_DELAY);
        loraSpiBegin();
        radio.setFrequency(frequency / 1000000.0f);
        radio.setSpreadingFactor(spreadingFactor);
        radio.setBandwidth(bandwidth / 1000.0f);
        radio.setCodingRate(codingRate4);
        #if (defined(HAS_SX1268) || defined(HAS_SX1262)) && !defined(HAS_1W_LORA)
            radio.setOutputPower(constrain(power + 2, -9, 22));   // same rule as the APRS profile
        #endif
        #if defined(HAS_SX1278) || defined(HAS_SX1276) || defined(HAS_1W_LORA)
            radio.setOutputPower(power);
        #endif
        voiceActive = true;     // before startRx(): it selects the continuous RX mode
        startRx();
        loraSpiEnd();
        if (spiMutex) xSemaphoreGiveRecursive(spiMutex);
        ESP_LOGI(TAG, "LoRa voice channel: %ld Hz / SF%d / BW%ld / CR4/%d / power %d, continuous RX",
                 frequency, spreadingFactor, bandwidth, codingRate4, power);
        return true;
    }

    bool voiceChannel() { return voiceActive; }

    bool sendRaw(const std::vector<uint8_t>& frame) {
        if (!loraInitOk || frame.empty() || frame.size() > 255) return false;
        LoRaTx::Packet packet;
        packet.first = frame;
        packet.readyAt = millis();
        return tx.push(std::move(packet));
    }

    void changeFreq() {
        if (txPending()) {
            requestFrequencyChange(loraIndex + 1 >= loraIndexSize ? 0 : loraIndex + 1);
            return;
        }
        // Cycle to next frequency
        if(loraIndex >= (loraIndexSize - 1)) {
            loraIndex = 0;
        } else {
            loraIndex++;
        }
        applyLoraConfig();
    }

    void setup() {
        if (Config.lora.txFormat == TrackerLacf::FORMAT && !LACF::start()) {
            ESP_LOGE(TAG, "LACF codec unavailable");
        }
        #ifdef CROWPANEL_ADVANCE_35
            // Switch IO45 to LOW to activate Wireless Module header instead of internal MIC
            // IO9 and IO10 are shared between I2S Mic and SPI Radio
            pinMode(45, OUTPUT);
            digitalWrite(45, LOW);
            delay(50); // Small delay for power stabilization
        #endif
        #ifdef LIGHTTRACKER_PLUS_1_0
            pinMode(RADIO_VCC_PIN,OUTPUT);
            digitalWrite(RADIO_VCC_PIN,HIGH);
        #endif
        ESP_LOGD(TAG, "Set SPI pins!");
        #if defined(CROWPANEL_ADVANCE_35)
            // GPIO45 LOW = enable LoRa module (factory firmware: digitalWrite(45, LOW))
            pinMode(45, OUTPUT);
            digitalWrite(45, LOW);
        #endif
        #if defined(LIGHTTRACKER_PLUS_1_0) || defined(CROWPANEL_ADVANCE_35)
            loraSPI.begin(RADIO_SCLK_PIN, RADIO_MISO_PIN, RADIO_MOSI_PIN, RADIO_CS_PIN);
        #else
            SPI.begin(RADIO_SCLK_PIN, RADIO_MISO_PIN, RADIO_MOSI_PIN);
        #endif
        float freq = (float)currentLoRaType->frequency/1000000;
        #if defined(CROWPANEL_ADVANCE_35)
            // Manual hardware reset with RadioLib timing (10ms+10ms)
            pinMode(RADIO_RST_PIN, OUTPUT);
            digitalWrite(RADIO_RST_PIN, LOW);
            delay(10);
            digitalWrite(RADIO_RST_PIN, HIGH);
            delay(10);
        #endif
        #if defined(RADIO_HAS_XTAL)
            radio.XTAL = true;
        #endif
        #if defined(CROWPANEL_ADVANCE_35)
            int state = radio.begin(freq, 125.0, 9, 7, RADIOLIB_SX126X_SYNC_WORD_PRIVATE, 10, 8, 3.3);
        #else
            int state = radio.begin(freq);
        #endif
        if (state == RADIOLIB_ERR_NONE) {
            #if defined(HAS_SX1262) || defined(HAS_SX1268)
            ESP_LOGI(TAG, "Initializing SX126X ...");
            #if defined(CROWPANEL_ADVANCE_35)
                radio.setDio2AsRfSwitch(true);
            #endif
            #else
            ESP_LOGI(TAG, "Initializing SX127X ...");
            #endif
        } else {
            ESP_LOGE(TAG, "Starting LoRa failed! State: %d", state);
            #if defined(LIGHTTRACKER_PLUS_1_0) || defined(CROWPANEL_ADVANCE_35)
                loraSpiEnd();
            #else
                SPI.end();
            #endif
            return;
        }
        #if defined(HAS_SX1262) || defined(HAS_SX1268) || defined(HAS_LLCC68)
            radio.setDio1Action(setFlag);
        #endif
        #if defined(HAS_SX1278) || defined(HAS_SX1276)
            radio.setDio0Action(setFlag, RISING);
        #endif
        radio.setSpreadingFactor(currentLoRaType->spreadingFactor);
        float signalBandwidth = currentLoRaType->signalBandwidth/1000;
        radio.setBandwidth(signalBandwidth);
        radio.setCodingRate(currentLoRaType->codingRate4);
        radio.setCRC(true);
        
        #if defined(RADIO_RXEN) && defined(RADIO_TXEN)
            radio.setRfSwitchPins(RADIO_RXEN, RADIO_TXEN);
        #endif

        #ifdef HAS_1W_LORA  // Ebyte E22 400M30S (SX1268) / 900M30S (SX1262) / Ebyte E220 400M30S (LLCC68)
            state = radio.setOutputPower(currentLoRaType->power); // max value 20 (when 20dB in setup 30dB in output as 400M30S has Low Noise Amp)
            radio.setCurrentLimit(140); // to be validated (100 , 120, 140)?
        #endif

        #if (defined(HAS_SX1268) || defined(HAS_SX1262)) && !defined(HAS_1W_LORA)
            state = radio.setOutputPower(constrain(currentLoRaType->power + 2, -9, 22)); // values available: 10, 17, 22 --> if 20 in tracker_conf.json it will be updated to 22.
            radio.setCurrentLimit(140);
        #endif
        
        #if defined(HAS_SX1278) || defined(HAS_SX1276)
            state = radio.setOutputPower(currentLoRaType->power);
            radio.setCurrentLimit(100); // to be validated (80 , 100)?
        #endif

        #if defined(HAS_SX1262) || defined(HAS_SX1268) || defined(HAS_LLCC68)
        radio.setRxBoostedGainMode(true);
        #endif

        if (state == RADIOLIB_ERR_NONE) {
            loraInitOk = true;

            startRx();

            #if defined(LIGHTTRACKER_PLUS_1_0) || defined(CROWPANEL_ADVANCE_35)
            loraSpiEnd();  // Restore SD GPIO mapping — LoRa setup done
            #endif
            ESP_LOGI(TAG, "LoRa init done!");
        } else {
            ESP_LOGE(TAG, "LoRa config failed! State: %d", state);
            loraSpiEnd();
            return;
        }
    }

    // Received payload as text. A native frame becomes "<\xff\x01" + TNC2
    // with its RXT block as a v2 trailer, so every consumer sees what a text
    // frame would have given; a text frame keeps the behaviour of
    // readData(String&), which stops at the first zero byte.
    static String payloadToText(uint8_t* data, size_t length, ReceivedLoRaPacket& received) {
        if (length >= 3 && data[0] == 0x3c && data[1] == 0xff && data[2] == 3) {
            std::string text;
            if (Config.lora.txFormat != TrackerLacf::FORMAT ||
                !TrackerLacf::receive(data, length, text)) return "";
            received.frameType = 3;
            received.lacfFrame.assign(data, data + length);
            return String("\x3c\xff\x01") + text.c_str();
        }
        if (NATIVE_APRS::isNativeFrame(data, length)) {
            std::string tnc2;
            std::vector<NATIVE_APRS::RxtTuple> rxt;
            if (!NATIVE_APRS::decode(data, length, tnc2, rxt)) {
                ESP_LOGW(TAG, "Native frame not decodable (%u bytes)", (unsigned)length);
                return "";
            }
            received.frameType = 2;
            ESP_LOGI(TAG, "Native frame %u bytes", (unsigned)length);
            return String("\x3c\xff\x01") + NATIVE_APRS::toText(tnc2, rxt).c_str();
        }
        data[length] = 0;
        return String(reinterpret_cast<char*>(data));
    }

    // Raw read: a native frame contains zero bytes, which readData(String&) would cut at.
    static int readPayload(String& text, ReceivedLoRaPacket& received) {
        uint8_t buffer[256];
        size_t length = radio.getPacketLength();
        if (length > sizeof(buffer) - 1) length = sizeof(buffer) - 1;
        int state = radio.readData(buffer, length);
        #ifdef VOICE_LOOPBACK
        // Voice packets (3C FF 10) go to the voice receiver, never to APRS.
        if (state == RADIOLIB_ERR_NONE && length >= 3 &&
            buffer[0] == 0x3c && buffer[1] == 0xff && buffer[2] == 0x10) {
            // Single-shot RX: the radio stays deaf from the interrupt until
            // receivePacket() restarts it right after this read.
            const uint32_t deafUs = static_cast<uint32_t>(esp_timer_get_time()) - irqAtUs;
            VOICE_Loopback::onRadioFrame(buffer, length, radio.getRSSI(), radio.getSNR(),
                                         radio.getFrequencyError(), deafUs);
            text = "";
            return state;
        }
        #endif
        if (state == RADIOLIB_ERR_NONE) text = payloadToText(buffer, length, received);
        return state;
    }

    // Native form of a text packet, or empty when it has to go as text.
    static std::vector<uint8_t> nativeFrame(const String& packet) {
        std::string tnc2;
        std::vector<NATIVE_APRS::RxtTuple> rxt;
        std::vector<uint8_t> frame;
        if (!NATIVE_APRS::fromText(std::string(packet.c_str(), packet.length()), "", tnc2, rxt) ||
            !NATIVE_APRS::encode(tnc2, rxt, frame) || frame.size() > 255) {
            return {};
        }
        return frame;
    }

    static bool sendPacket(const String& newPacket, bool beacon,
                           const ReceivedLoRaPacket* received, const String& call,
                           uint32_t delayMs, uint32_t gapMs, void (*onFinished)()) {
        if (!loraInitOk) return false;
        if (!tx.available()) {
            ESP_LOGW(TAG, "TX queue full, dropping packet");
            return false;
        }
        bool sendingCapability = false;
        int format = Config.lora.txFormat;
        std::vector<uint8_t> native;
        if (received && format == TrackerLacf::FORMAT) {
            if (received->frameType == 3) {
                if (!TrackerLacf::repeat(received->lacfFrame, newPacket.c_str(), call.c_str(), native)) return false;
            } else {
                format = received->frameType == 2 ? 1 : 0;
            }
        } else if (format == TrackerLacf::FORMAT) {
            if (beacon && currentLoRaType && (!announced || millis() - lastAnnouncement >= 3600000UL)) {
                const auto& profile = *currentLoRaType;
                uint8_t cap[4];
                const int role = Config.lora.repeaterMode ? 2 : 1;
                if (LACF::capability(role, profile.spreadingFactor, profile.signalBandwidth,
                                     profile.codingRate4, profile.power, profile.frequency, cap)) {
                    sendingCapability = TrackerLacf::originate(newPacket.c_str(), native, cap);
                }
            }
            if (!sendingCapability && !TrackerLacf::originate(newPacket.c_str(), native)) return false;
        }
        if (format == 1 || format == 2) {
            native = nativeFrame(newPacket);
            if (native.empty()) {
                if (received && Config.lora.txFormat == TrackerLacf::FORMAT) return false;
                ESP_LOGW(TAG, "Native: sent as text, packet cannot be encoded");
            }
        }
        LoRaTx::Packet packet;
        if ((format == 1 || format == TrackerLacf::FORMAT) && !native.empty()) {
            packet.first = std::move(native);
        } else {
            if (newPacket.length() > 252) {
                ESP_LOGW(TAG, "TX text frame too long");
                return false;
            }
            const auto* bytes = reinterpret_cast<const uint8_t*>(newPacket.c_str());
            packet.first = {0x3c, 0xff, 0x01};
            packet.first.insert(packet.first.end(), bytes, bytes + newPacket.length());
            if (format == 2) packet.second = std::move(native);
        }
        packet.readyAt = millis() + delayMs;
        packet.gapMs = gapMs;
        packet.capability = sendingCapability;
        packet.onFinished = onFinished;
        ESP_LOGI(TAG, "TX queued ---> %s", newPacket.c_str());
        return tx.push(std::move(packet));
    }

    bool sendNewPacket(const String& newPacket, bool beacon, void (*onFinished)(), uint32_t gapMs) {
        return sendPacket(newPacket, beacon, nullptr, "", 0, gapMs, onFinished);
    }

    void repeatPacket(const String& newPacket, const ReceivedLoRaPacket& received,
                      const String& call, uint32_t delayMs) {
        // Encode now: the RX packet and its binary LACF tuples belong to this loop iteration.
        sendPacket(newPacket, false, &received, call, delayMs, 0, nullptr);
    }

    // Try again next loop if the SD card owns the bus. Restore CrowPanel pins
    // on every exit, including a failed start or an unrelated interrupt.
    struct RadioSpi : SharedSpiGuard {
        RadioSpi() : SharedSpiGuard(0) { if (acquired()) loraSpiBegin(); }
        ~RadioSpi() { if (acquired()) loraSpiEnd(); }
    };

    struct TxDriver {
        using Result = LoRaTx::Result;
        PTT ptt{};
        int led = -1;
        int state = RADIOLIB_ERR_NONE;
        bool missedIrq = false;
        std::atomic<bool> sounding{false};
        uint32_t soundStarted = 0;

        uint32_t now() const { return millis(); }

        bool prepare(uint32_t& pre) {
            // Let receivePacket consume a pending RX before taking over DIO.
            {
                RadioSpi bus;
                if (!bus.acquired() || operationDone) return false;
                state = radio.standby();
                if (operationDone) return false;
            }
            ptt = Config.ptt;
            ptt.active = ptt.active && ptt.io_pin >= 0 && ptt.io_pin <= 48;
            if (ptt.active) {
                digitalWrite(ptt.io_pin, ptt.reverse ? LOW : HIGH);
                if (ptt.preDelay > 0) pre = ptt.preDelay;
            }
            return true;
        }

        void indicate() {
            led = Config.notification.ledTx ? Config.notification.ledTxPin : -1;
            if (led >= 0 && led <= 48) digitalWrite(led, HIGH);
            // The existing sound routine waits on I2S or LEDC. Keep its position
            // before the first frame without making loop() wait for the tones.
            // No TX beep on the voice channel: one would sound every 200 ms.
            if (Config.notification.buzzerActive && Config.notification.txBeep && !sounding && !voiceActive) {
                soundStarted = now();
                sounding = true;
                if (xTaskCreate([](void* context) {
                        NOTIFICATION_Utils::beaconTxBeep();
                        static_cast<TxDriver*>(context)->sounding = false;
                        vTaskDelete(nullptr);
                    }, "TxBeep", 4096, this, 1, nullptr) != pdPASS) {
                    sounding = false;
                    ESP_LOGW(TAG, "TX beep skipped: no task memory");
                }
            }
        }

        Result start(const LoRaTx::Frame& frame, uint32_t& timeout) {
            // A stalled audio peripheral must not hold PTT indefinitely.
            if (sounding && now() - soundStarted < 1000) return Result::Busy;
            RadioSpi bus;
            if (!bus.acquired()) return Result::Busy;
            operationDone = false;
            if (state == RADIOLIB_ERR_NONE) {
                // RadioLib returns microseconds. Compute a separate guard for each format.
                const uint32_t airMs = (radio.getTimeOnAir(frame.size()) + 999) / 1000;
                timeout = airMs + airMs / 2 + 250;
                state = radio.startTransmit(frame.data(), frame.size());
            }
            if (state == RADIOLIB_ERR_NONE) return Result::Ok;
            radio.finishTransmit();
            return Result::Failed;
        }

        Result finish(bool expired) {
            if (!operationDone && !expired) return Result::Busy;
            RadioSpi bus;
            if (!bus.acquired()) return Result::Busy;
            const bool signalled = operationDone.exchange(false);
            // An old RX edge must never count as a successful transmission.
            const bool sent = radio.checkIrq(RADIOLIB_IRQ_TX_DONE) > 0;
            if (!sent && !expired) return Result::Busy;
            missedIrq |= !signalled;
            state = radio.finishTransmit();
            if (!sent) state = RADIOLIB_ERR_TX_TIMEOUT;
            return state == RADIOLIB_ERR_NONE ? Result::Ok : Result::Failed;
        }

        uint32_t end(Result result, bool capability) {
            if (led >= 0 && led <= 48) digitalWrite(led, LOW);
            if (result == Result::Ok) {
                if (capability) {
                    announced = true;
                    lastAnnouncement = millis();
                }
                STORAGE_Utils::updateTxStats();
            } else {
                ESP_LOGE(TAG, "TX failed, code %d", state);
            }
            return ptt.active && ptt.postDelay > 0 ? ptt.postDelay : 0;
        }

        void release() {
            if (ptt.active) digitalWrite(ptt.io_pin, ptt.reverse ? HIGH : LOW);
        }

        bool restore() {
            int rx;
            {
                RadioSpi bus;
                if (!bus.acquired()) return false;
                rx = startRx();
            }
            if (rx != RADIOLIB_ERR_NONE) ESP_LOGE(TAG, "RX restart failed, code %d", rx);
            if (missedIrq) ESP_LOGW(TAG, "TX guard expired without DIO interrupt");
            if (missedIrq || state != RADIOLIB_ERR_NONE || rx != RADIOLIB_ERR_NONE) {
                SD_Logger::logf(SD_Logger::WARN, TAG, "TX code=%d missing IRQ=%d RX code=%d",
                                state, missedIrq, rx);
            }
            missedIrq = false;
            return true;
        }
    };

    void serviceTx() {
        static TxDriver driver;
        tx.service(driver);
    }

    void wakeRadio() {
        if (!loraInitOk || txPending()) return;
        if (spiMutex) xSemaphoreTakeRecursive(spiMutex, portMAX_DELAY);
        loraSpiBegin();
        startRx();
        loraSpiEnd();
        if (spiMutex) xSemaphoreGiveRecursive(spiMutex);
    }

    ReceivedLoRaPacket receiveFromSleep() {
        ReceivedLoRaPacket receivedLoraPacket;
        if (!loraInitOk || txPending()) return receivedLoraPacket;
        String packet = "";
        if (spiMutex) xSemaphoreTakeRecursive(spiMutex, portMAX_DELAY);
        loraSpiBegin();
        int state = readPayload(packet, receivedLoraPacket);
        if (state == RADIOLIB_ERR_NONE) {
            receivedLoraPacket.text       = packet;
            receivedLoraPacket.rssi       = radio.getRSSI();
            receivedLoraPacket.snr        = radio.getSNR();
            receivedLoraPacket.freqError  = radio.getFrequencyError();
        } else {
            //
        }
        loraSpiEnd();
        if (spiMutex) xSemaphoreGiveRecursive(spiMutex);
        return receivedLoraPacket;
    }

    ReceivedLoRaPacket receivePacket() {
        ReceivedLoRaPacket receivedLoraPacket;
        if (!loraInitOk || tx.ownsRadio() || !operationDone) return receivedLoraPacket;
        #if defined(HAS_SX1262) || defined(HAS_SX1268) || defined(HAS_LLCC68)
        // Keep the 500 ms startup BUSY guard without spinning or holding SPI.
        static bool waiting = false;
        static uint32_t since = 0;
        if (digitalRead(RADIO_BUSY_PIN)) {
            if (!waiting) since = millis();
            waiting = true;
            if (millis() - since < 500) return receivedLoraPacket;
        }
        waiting = false;
        #endif
        String packet;
        int state;
        {
            RadioSpi bus;
            if (!bus.acquired()) return receivedLoraPacket;
            operationDone = false;
            state = readPayload(packet, receivedLoraPacket);
            if (state == RADIOLIB_ERR_NONE && !packet.isEmpty()) {
                receivedLoraPacket.text = packet;
                receivedLoraPacket.rssi = radio.getRSSI();
                receivedLoraPacket.snr = radio.getSNR();
                receivedLoraPacket.freqError = radio.getFrequencyError();
            }
            startRx();
        }
        if (state != RADIOLIB_ERR_NONE) ESP_LOGE(TAG, "Rx failed, code %d", state);
        else if (!packet.isEmpty()) ESP_LOGI(TAG, "Rx ---> %s", packet.substring(3).c_str());
        return receivedLoraPacket;
    }

    void sleepRadio() {
        if (!loraInitOk || txPending()) return;
        if (spiMutex) xSemaphoreTakeRecursive(spiMutex, portMAX_DELAY);
        loraSpiBegin();
        radio.sleep();
        loraSpiEnd();
        if (spiMutex) xSemaphoreGiveRecursive(spiMutex);
    }

}
