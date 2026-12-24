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

#include "notification_utils.h"
#include "configuration.h"
#include "board_pinout.h"

#ifdef HAS_I2S
    // The two I2S drivers cannot coexist in one firmware: ESP-IDF 5 boards use
    // the channel driver, ESP-IDF 4.4 boards only have the legacy one.
    #if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 0, 0)
        #include <atomic>
        #include <driver/i2s_std.h>
        #define I2S_CHANNEL_DRIVER
    #else
        #include "driver/i2s.h"
    #endif
    #include <math.h>

    #define I2S_SAMPLE_RATE     44100
    #define I2S_SAMPLE_BITS     16
    #define I2S_CHANNELS        1
    #define MAX_AMPLITUDE       32767

    bool i2sInitialized = false;

    #ifdef I2S_CHANNEL_DRIVER
        // 8 x 256 frames: 128 ms at 16 kHz, so that decoding a 40 ms voice frame
        // (about 26 ms) never empties the speaker; about 46 ms for beeps at 44.1 kHz.
        #define I2S_DMA_BUFFERS 8
        #define I2S_DMA_FRAMES  256

        static const char *TAG = "Notification";
        static i2s_chan_handle_t        speaker = nullptr;
        static std::atomic<bool>        speakerReserved{false};
        static std::atomic<uint32_t>    speakerUnderflows{0};
    #endif
#endif

uint8_t channel                 = 0;
uint8_t resolution              = 8;
uint8_t pauseDuration           = 20;

int     startUpSound[]          = {440, 880, 440, 1760};
uint8_t startUpSoundDuration[]  = {100, 100, 100, 200};

int     shutDownSound[]         = {1720, 880, 400};
uint8_t shutDownSoundDuration[] = {60, 60, 200};

extern Configuration    Config;

namespace NOTIFICATION_Utils {

#ifdef HAS_I2S
    #ifdef VOICE_LOOPBACK
    static bool IRAM_ATTR onSpeakerUnderflow(i2s_chan_handle_t, i2s_event_data_t *, void *) {
        speakerUnderflows.fetch_add(1, std::memory_order_relaxed);
        return false;
    }

    static esp_err_t registerUnderflowCounter() {
        i2s_event_callbacks_t callbacks = {};
        callbacks.on_send_q_ovf = onSpeakerUnderflow;
        return i2s_channel_register_event_callback(speaker, &callbacks, nullptr);
    }
    #endif

    void initI2S() {
        if (i2sInitialized) return;

        #ifdef CROWPANEL_ADVANCE_35
        // Elecrow factory code pulls these LOW before audio tests.
        // Likely amplifier enable or routing switches.
        pinMode(14, OUTPUT);
        digitalWrite(14, LOW);
        pinMode(21, OUTPUT);
        digitalWrite(21, LOW);

        // Give the hardware amplifier time to wake up and stabilize
        // otherwise the first few hundred milliseconds of audio (the boot beeps) are swallowed.
        delay(250);
        #endif

        #ifdef I2S_CHANNEL_DRIVER
        i2s_chan_config_t channelConfig = I2S_CHANNEL_DEFAULT_CONFIG(SPK_I2S_PORT, I2S_ROLE_MASTER);
        channelConfig.dma_desc_num  = I2S_DMA_BUFFERS;
        channelConfig.dma_frame_num = I2S_DMA_FRAMES;
        channelConfig.auto_clear    = true;     // silence when nothing is written

        i2s_std_config_t config = {};
        config.clk_cfg  = I2S_STD_CLK_DEFAULT_CONFIG(I2S_SAMPLE_RATE);
        config.slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_16BIT, I2S_SLOT_MODE_MONO);
        config.slot_cfg.slot_mask = I2S_STD_SLOT_LEFT;
        config.gpio_cfg.mclk = I2S_GPIO_UNUSED;
        config.gpio_cfg.bclk = static_cast<gpio_num_t>(DAC_I2S_BCK);
        config.gpio_cfg.ws   = static_cast<gpio_num_t>(DAC_I2S_WS);
        config.gpio_cfg.dout = static_cast<gpio_num_t>(DAC_I2S_DOUT);
        config.gpio_cfg.din  = I2S_GPIO_UNUSED;

        esp_err_t err = i2s_new_channel(&channelConfig, &speaker, nullptr);
        if (err == ESP_OK) {
            err = i2s_channel_init_std_mode(speaker, &config);
            #ifdef VOICE_LOOPBACK
            if (err == ESP_OK) err = registerUnderflowCounter();
            #endif
            if (err == ESP_OK) err = i2s_channel_enable(speaker);
            if (err != ESP_OK) i2s_del_channel(speaker);
        }
        if (err != ESP_OK) {
            speaker = nullptr;
            ESP_LOGE(TAG, "Speaker setup: %s", esp_err_to_name(err));
            return;
        }
        #else
        i2s_config_t i2s_config = {
            .mode = (i2s_mode_t)(I2S_MODE_MASTER | I2S_MODE_TX),
            .sample_rate = I2S_SAMPLE_RATE,
            .bits_per_sample = I2S_BITS_PER_SAMPLE_16BIT,
            .channel_format = I2S_CHANNEL_FMT_ONLY_LEFT,
            .communication_format = I2S_COMM_FORMAT_STAND_I2S,
            .intr_alloc_flags = ESP_INTR_FLAG_LEVEL1,
            .dma_buf_count = 8,
            .dma_buf_len = 64,
            .use_apll = false,
            .tx_desc_auto_clear = true,
            .fixed_mclk = 0
        };

        i2s_pin_config_t pin_config = {
            .bck_io_num = DAC_I2S_BCK,
            .ws_io_num = DAC_I2S_WS,
            .data_out_num = DAC_I2S_DOUT,
            .data_in_num = I2S_PIN_NO_CHANGE
        };

        i2s_driver_install(SPK_I2S_PORT, &i2s_config, 0, NULL);
        i2s_set_pin(SPK_I2S_PORT, &pin_config);
        #endif
        i2sInitialized = true;
    }

    void playToneI2S(int frequency, uint8_t duration) {
        #ifdef I2S_CHANNEL_DRIVER
        if (speakerReserved) return;    // a beep never waits for, nor cuts into, voice
        #endif
        initI2S();
        #ifdef I2S_CHANNEL_DRIVER
        if (!speaker) return;
        #endif

        // Calculate amplitude with logarithmic curve for natural volume perception
        // Quadratic curve: 50% slider = 25% amplitude, 70% = 49%, 100% = 100%
        float normalized = Config.notification.volume / 100.0f;
        int amplitude = (int)(MAX_AMPLITUDE * normalized * normalized);
        if (amplitude <= 0) return;  // Skip if volume is 0

        int numSamples = (I2S_SAMPLE_RATE * duration) / 1000;
        #ifdef BOARD_HAS_PSRAM
            int16_t* samples = (int16_t*)ps_malloc(numSamples * sizeof(int16_t));
        #else
            int16_t* samples = (int16_t*)malloc(numSamples * sizeof(int16_t));
        #endif

        if (samples == NULL) return;

        // Generate sine wave with volume-adjusted amplitude
        for (int i = 0; i < numSamples; i++) {
            double t = (double)i / I2S_SAMPLE_RATE;
            samples[i] = (int16_t)(amplitude * sin(2.0 * M_PI * frequency * t));
        }

        size_t bytesWritten;
        #ifdef I2S_CHANNEL_DRIVER
        // Bounded: the tone itself lasts at most 255 ms.
        i2s_channel_write(speaker, samples, numSamples * sizeof(int16_t), &bytesWritten, 1000);
        #else
        i2s_write(SPK_I2S_PORT, samples, numSamples * sizeof(int16_t), &bytesWritten, portMAX_DELAY);
        #endif

        free(samples);
        delay(pauseDuration);
    }

    void playTone(int frequency, uint8_t duration) {
        playToneI2S(frequency, duration);
    }

    #ifdef VOICE_LOOPBACK
    static bool setSpeakerRate(uint32_t rate) {
        i2s_std_clk_config_t clock = I2S_STD_CLK_DEFAULT_CONFIG(rate);
        esp_err_t err = i2s_channel_disable(speaker);
        if (err == ESP_OK) err = i2s_channel_reconfig_std_clock(speaker, &clock);
        const esp_err_t enabled = i2s_channel_enable(speaker);
        if (err == ESP_OK) err = enabled;
        if (err != ESP_OK) ESP_LOGE(TAG, "Speaker rate %u: %s", (unsigned)rate, esp_err_to_name(err));
        return err == ESP_OK;
    }

    void speakerReserve() {
        initI2S();
        speakerReserved = true;
    }

    void speakerRelease() { speakerReserved = false; }

    bool speakerOpen(uint32_t rate) {
        if (!speaker || !setSpeakerRate(rate)) return false;
        speakerUnderflows = 0;
        return true;
    }

    bool speakerWrite(const int16_t *samples, size_t count, uint32_t timeoutMs) {
        const float normalized = Config.notification.volume / 100.0f;
        const float volume = normalized * normalized;   // same curve as the beeps
        int16_t scaled[64];
        while (count > 0) {
            const size_t n = min(count, sizeof(scaled) / sizeof(scaled[0]));
            for (size_t i = 0; i < n; i++) scaled[i] = static_cast<int16_t>(samples[i] * volume);
            size_t written = 0;
            if (i2s_channel_write(speaker, scaled, n * sizeof(int16_t), &written, timeoutMs) != ESP_OK) return false;
            samples += n;
            count   -= n;
        }
        return true;
    }

    uint32_t speakerClose() {
        const uint32_t underflows = speakerUnderflows;
        delay(140);     // the DMA still holds up to 8 x 256 samples, 128 ms at 16 kHz
        setSpeakerRate(I2S_SAMPLE_RATE);
        return underflows;
    }
    #endif
#else
    void playTone(int frequency, uint8_t duration) {
#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 0, 0)
        ledcAttach(Config.notification.buzzerPinTone, frequency, resolution);
        ledcWrite(Config.notification.buzzerPinTone, 128);
        delay(duration);
        ledcWrite(Config.notification.buzzerPinTone, 0);
#else
        ledcSetup(channel, frequency, resolution);
        ledcAttachPin(Config.notification.buzzerPinTone, channel);
        ledcWrite(channel, 128);
        delay(duration);
        ledcWrite(channel, 0);
#endif
        delay(pauseDuration);
    }
#endif

    static inline void buzzerVccHigh() {
        #ifndef HAS_I2S
            if (Config.notification.buzzerPinVcc >= 0 && Config.notification.buzzerPinVcc <= 48)
                digitalWrite(Config.notification.buzzerPinVcc, HIGH);
        #endif
    }
    static inline void buzzerVccLow() {
        #ifndef HAS_I2S
            if (Config.notification.buzzerPinVcc >= 0 && Config.notification.buzzerPinVcc <= 48)
                digitalWrite(Config.notification.buzzerPinVcc, LOW);
        #endif
    }

    void beaconTxBeep() {
        buzzerVccHigh();
        playTone(1320,100);
        buzzerVccLow();
    }

    void messageBeep() {
        buzzerVccHigh();
        playTone(1100,100);
        playTone(1100,100);
        buzzerVccLow();
    }

    void stationHeardBeep() {
        buzzerVccHigh();
        playTone(1200,100);
        playTone(600,100);
        buzzerVccLow();
    }

    void shutDownBeep() {
        buzzerVccHigh();
        for (int i = 0; i < sizeof(shutDownSound) / sizeof(shutDownSound[0]); i++) {
            playTone(shutDownSound[i], shutDownSoundDuration[i]);
        }
        buzzerVccLow();
    }

    void lowBatteryBeep() {
        buzzerVccHigh();
        playTone(1550,100);
        playTone(650,100);
        playTone(1550,100);
        playTone(650,100);
        buzzerVccLow();
    }

    void start() {
        buzzerVccHigh();
        for (int i = 0; i < sizeof(startUpSound) / sizeof(startUpSound[0]); i++) {
            playTone(startUpSound[i], startUpSoundDuration[i]);
        }
        buzzerVccLow();
    }

}
