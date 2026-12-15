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

extern bool digipeaterActive;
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

bool operationDone   = true;
bool transmitFlag    = true;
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

    void setFlag(void) {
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
        if (!loraInitOk) return;
        // Call from main loop, not from ISR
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
        loraSpiEnd();
        if (spiMutex) xSemaphoreGiveRecursive(spiMutex);

        ESP_LOGI(TAG, "Data Rate changed to %d bps (SF%d, CR4/%d)",
                   dataRate, config.spreadingFactor, config.codingRate4);
        Config.writeFile();
    }

    void applyLoraConfig() {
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

    void changeFreq() {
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

            #ifdef HAS_SX1262
            radio.startReceive(RADIOLIB_SX126X_RX_TIMEOUT_NONE);
            #else
            radio.startReceive();
            #endif

            #if defined(LIGHTTRACKER_PLUS_1_0) || defined(CROWPANEL_ADVANCE_35)
            loraSpiEnd();  // Restore SD GPIO mapping — LoRa setup done
            #endif
            operationDone = false;  // No pending operation yet — avoid spurious readData()
            transmitFlag = false;   // We're in RX mode, not post-TX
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

    static void sendPacket(const String& newPacket, bool beacon,
                           const ReceivedLoRaPacket* received, const String& call) {
        if (!loraInitOk) return;
        static uint32_t lastAnnouncement = 0;
        static bool announced = false;
        bool sendingCapability = false;
        int format = Config.lora.txFormat;
        std::vector<uint8_t> native;
        if (received && format == TrackerLacf::FORMAT) {
            if (received->frameType == 3) {
                if (!TrackerLacf::repeat(received->lacfFrame, newPacket.c_str(), call.c_str(), native)) return;
            } else {
                format = received->frameType == 2 ? 1 : 0;
            }
        } else if (format == TrackerLacf::FORMAT) {
            if (beacon && currentLoRaType && (!announced || millis() - lastAnnouncement >= 3600000UL)) {
                const auto& profile = *currentLoRaType;
                uint8_t cap[4];
                const int role = (Config.lora.repeaterMode || digipeaterActive) ? 2 : 1;
                if (LACF::capability(role, profile.spreadingFactor, profile.signalBandwidth,
                                     profile.codingRate4, profile.power, profile.frequency, cap)) {
                    sendingCapability = TrackerLacf::originate(newPacket.c_str(), native, cap);
                }
            }
            if (!sendingCapability && !TrackerLacf::originate(newPacket.c_str(), native)) return;
        }
        if (format == 1 || format == 2) {
            native = nativeFrame(newPacket);
            if (native.empty()) {
                if (received && Config.lora.txFormat == TrackerLacf::FORMAT) return;
                ESP_LOGW(TAG, "Native: sent as text, packet cannot be encoded");
            }
        }
        if (received && Config.lora.txFormat == TrackerLacf::FORMAT &&
            format == 0 && newPacket.length() > 252) return;
        ESP_LOGI(TAG, "Tx ---> %s", newPacket.c_str());
        /*logger.log(logging::LoggerLevel::LOGGER_LEVEL_WARN, "LoRa","Send data: %s", newPacket.c_str());
        ESP_LOGE(TAG,"Send data: %s", newPacket.c_str());
        ESP_LOGD(TAG,"Send data: %s", newPacket.c_str());*/

        if (Config.ptt.active && Config.ptt.io_pin >= 0 && Config.ptt.io_pin <= 48) {
            digitalWrite(Config.ptt.io_pin, Config.ptt.reverse ? LOW : HIGH);
            delay(Config.ptt.preDelay);
        }
        if (Config.notification.ledTx && Config.notification.ledTxPin >= 0 && Config.notification.ledTxPin <= 48) {
            digitalWrite(Config.notification.ledTxPin, HIGH);
        }
        if (Config.notification.buzzerActive && Config.notification.txBeep) NOTIFICATION_Utils::beaconTxBeep();

        // Acquire SPI mutex — SD card shares the same SPI bus
        if (spiMutex) xSemaphoreTakeRecursive(spiMutex, portMAX_DELAY);
        loraSpiBegin();

        int state;
        if ((format == 1 || format == TrackerLacf::FORMAT) && !native.empty()) {
            state = radio.transmit(native.data(), native.size());
        } else {
            state = radio.transmit("\x3c\xff\x01" + newPacket);
            if (state == RADIOLIB_ERR_NONE && format == 2 && !native.empty()) {
                state = radio.transmit(native.data(), native.size());
            }
        }
        if (!native.empty()) {
            ESP_LOGI(TAG, "%s Tx %u bytes (text frame %u bytes)",
                     format == TrackerLacf::FORMAT ? "LACF" : "Native",
                     (unsigned)native.size(), (unsigned)(newPacket.length() + 3));
        }
        transmitFlag = true;
        loraSpiEnd();
        if (spiMutex) xSemaphoreGiveRecursive(spiMutex);
        if (state == RADIOLIB_ERR_NONE) {
            if (sendingCapability) {
                announced = true;
                lastAnnouncement = millis();
            }
            STORAGE_Utils::updateTxStats();
        } else {
            ESP_LOGE(TAG, "Tx failed, code %d", state);
        }

        if (Config.notification.ledTx && Config.notification.ledTxPin >= 0 && Config.notification.ledTxPin <= 48) {
            digitalWrite(Config.notification.ledTxPin, LOW);
        }
        if (Config.ptt.active && Config.ptt.io_pin >= 0 && Config.ptt.io_pin <= 48) {
            delay(Config.ptt.postDelay);
            digitalWrite(Config.ptt.io_pin, Config.ptt.reverse ? HIGH : LOW);
        }
    }

    void sendNewPacket(const String& newPacket, bool beacon) {
        sendPacket(newPacket, beacon, nullptr, "");
    }

    void repeatPacket(const String& newPacket, const ReceivedLoRaPacket& received, const String& call) {
        sendPacket(newPacket, false, &received, call);
    }

    void wakeRadio() {
        if (spiMutex) xSemaphoreTakeRecursive(spiMutex, portMAX_DELAY);
        loraSpiBegin();
        #ifdef HAS_SX1262
        radio.startReceive(RADIOLIB_SX126X_RX_TIMEOUT_NONE);
        #else
        radio.startReceive();
        #endif
        loraSpiEnd();
        if (spiMutex) xSemaphoreGiveRecursive(spiMutex);
    }

    ReceivedLoRaPacket receiveFromSleep() {
        ReceivedLoRaPacket receivedLoraPacket;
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
        if (!loraInitOk) return receivedLoraPacket;
        String packet = "";
        if (operationDone) {
            operationDone = false;
            if (spiMutex) xSemaphoreTakeRecursive(spiMutex, portMAX_DELAY);
            loraSpiBegin();
            if (transmitFlag) {
                #ifdef HAS_SX1262
                radio.startReceive(RADIOLIB_SX126X_RX_TIMEOUT_NONE);
                #else
                radio.startReceive();
                #endif
                transmitFlag = false;
            } else {
                // Single-shot RX: after RX_DONE, radio is in STBY_RC with BUSY=0 — no wait needed.
                // Safety wait in case of unexpected BUSY (e.g., startup race): 500ms max.
                uint32_t busyWaitStart = millis();
                while (digitalRead(RADIO_BUSY_PIN) && (millis() - busyWaitStart < 500)) {
                    yield();
                }
                int state = readPayload(packet, receivedLoraPacket);
                #ifdef HAS_SX1262
                radio.startReceive(RADIOLIB_SX126X_RX_TIMEOUT_NONE);  // re-arm single-shot RX
                #else
                radio.startReceive();  // re-arm single-shot RX
                #endif
                ESP_LOGD(TAG, "readData state=%d", state);
                if (state == RADIOLIB_ERR_NONE) {
                    if(!packet.isEmpty()) {
                        ESP_LOGI(TAG, "Rx ---> %s", packet.substring(3).c_str());
                        receivedLoraPacket.text       = packet;
                        receivedLoraPacket.rssi       = radio.getRSSI();
                        receivedLoraPacket.snr        = radio.getSNR();
                        receivedLoraPacket.freqError  = radio.getFrequencyError();
                    }
                } else {
                    ESP_LOGE(TAG, "Rx failed, code %d", state);  // 7 = CRC mismatch
                }
            }
            loraSpiEnd();
            if (spiMutex) xSemaphoreGiveRecursive(spiMutex);
        }
        return receivedLoraPacket;
    }

    void sleepRadio() {
        if (!loraInitOk) return;
        if (spiMutex) xSemaphoreTakeRecursive(spiMutex, portMAX_DELAY);
        loraSpiBegin();
        radio.sleep();
        loraSpiEnd();
        if (spiMutex) xSemaphoreGiveRecursive(spiMutex);
    }

}
