/* Voice loopback bench: microphone -> PSRAM -> speaker. Nothing is transmitted.
 *
 * This file is part of LoRa APRS Tracker, GNU General Public License v3 or later.
 *
 * Threads: the main loop owns the button, the I2C bus (shared with touch and
 * keyboard) and the CPU frequency. A short-lived task on core 0 owns the audio,
 * so that no audio wait ever blocks the main loop.
 */

#ifdef VOICE_LOOPBACK

#include <Arduino.h>
#include <LovyanGFX.hpp>
#include <lvgl.h>
#include <atomic>
#include <math.h>
#include <driver/i2s_tdm.h>
#include <esp_heap_caps.h>
#include <esp_timer.h>
#include "board_pinout.h"
#include "notification_utils.h"
#include "power_utils.h"
#include "voice_loopback.h"

static const char *TAG = "Voice";

namespace VOICE_Loopback {

    static const uint32_t SAMPLE_RATE  = MIC_I2S_SAMPLE_RATE;
    static const size_t   SLOTS        = 4;                     // the ES7210 sends its 4 ADCs in TDM
    // Measured on a T-Deck Plus: slots 0 and 1 carry the voice, 2 and 3 only noise.
    static const size_t   MIC_SLOT     = 1;
    static const size_t   BLOCK_FRAMES = SAMPLE_RATE / 100;     // 10 ms
    static const size_t   MAX_FRAMES   = SAMPLE_RATE * 3;       // 3 s
    static const size_t   MIN_FRAMES   = SAMPLE_RATE / 5;       // shorter presses are ignored
    static const size_t   SKIP_BLOCKS  = 10;                    // 100 ms for the ADC to settle
    static const uint32_t IO_TIMEOUT_MS = 200;
    static const int      TARGET_PEAK  = 23000;                 // about -3 dBFS
    static const float    MAX_GAIN     = 8.0f;

    enum State : uint8_t { IDLE, RECORDING, PLAYING, FINISHED };

    static std::atomic<State>    state{IDLE};
    static std::atomic<bool>     stopRequested{false};
    static std::atomic<uint32_t> rxOverflows{0};

    static i2s_chan_handle_t rxChannel = nullptr;
    static int16_t *buffer     = nullptr;
    static lv_obj_t *button    = nullptr;
    static lv_obj_t *label     = nullptr;
    static State     shown     = IDLE;

    // Written by the task before FINISHED, read by the main loop after it.
    struct Report {
        const char *error;
        size_t   frames;
        float    rms[SLOTS];
        int      peak[SLOTS];
        float    gain;
        uint32_t recordMs;
        uint32_t playMs;
        uint32_t rxOverflows;
        uint32_t txUnderflows;
        uint32_t stackFree;
    };
    static Report   report;
    static uint32_t cycles   = 0;
    static uint32_t failures = 0;

    // ---------------------------------------------------------------- ES7210

    static const int     ES7210_ADDR = 0x40;
    static const uint8_t ES7210_GAIN = 0x06;    // 3 dB steps: 18 dB (30 dB clips on close speech)

    static bool writeReg(uint8_t reg, uint8_t value) {
        return lgfx::v1::i2c::writeRegister8(0, ES7210_ADDR, reg, value, 0, 400000).has_value();
    }

    struct RegValue { uint8_t reg, value; };

    template <size_t N>
    static bool writeAll(const RegValue (&list)[N]) {
        for (const RegValue &r : list) {
            if (!writeReg(r.reg, r.value)) {
                ESP_LOGE(TAG, "ES7210 does not answer (register 0x%02X)", r.reg);
                return false;
            }
        }
        return true;
    }

    // 16 kHz, MCLK 256 fs, 16-bit I2S, 4 slots in TDM.
    // Sequence and clock values from Espressif's esp-bsp es7210 component (Apache-2.0).
    static bool codecStart() {
        static const RegValue init[] = {
            {0x00, 0xFF}, {0x00, 0x32},                             // reset
            {0x01, 0x00},                                           // all clocks on
            {0x09, 0x30}, {0x0A, 0x30},                             // power-up timing
            {0x23, 0x2A}, {0x22, 0x0A}, {0x21, 0x2A}, {0x20, 0x0A}, // high-pass filters
            {0x11, 0x60}, {0x12, 0x02},                             // 16-bit I2S, TDM
            {0x40, 0xC3}, {0x41, 0x70}, {0x42, 0x70},               // analog supply, 2.87 V bias
            {0x43, ES7210_GAIN | 0x10}, {0x44, ES7210_GAIN | 0x10},
            {0x45, ES7210_GAIN | 0x10}, {0x46, ES7210_GAIN | 0x10},
            {0x47, 0x08}, {0x48, 0x08}, {0x49, 0x08}, {0x4A, 0x08}, // microphones on
            {0x07, 0x20}, {0x02, 0xC1}, {0x04, 0x01}, {0x05, 0x00}, // 4.096 MHz -> 16 kHz
            {0x06, 0x04},                                           // DLL off
            {0x4B, 0x0F}, {0x4C, 0x0F},                             // bias, ADC and PGA on
            {0x00, 0x71}, {0x00, 0x41},                             // run
        };
        return writeAll(init);
    }

    static void codecStop() {
        static const RegValue off[] = {
            {0x47, 0xFF}, {0x48, 0xFF}, {0x49, 0xFF}, {0x4A, 0xFF},
            {0x4B, 0xFF}, {0x4C, 0xFF}, {0x01, 0x7F}, {0x06, 0x07},
        };
        writeAll(off);
    }

    // ------------------------------------------------------------ microphone

    static bool IRAM_ATTR onRxOverflow(i2s_chan_handle_t, i2s_event_data_t *, void *) {
        rxOverflows.fetch_add(1, std::memory_order_relaxed);
        return false;
    }

    static void micClose() {
        if (!rxChannel) return;
        i2s_channel_disable(rxChannel);     // harmless error if it was never enabled
        i2s_del_channel(rxChannel);
        rxChannel = nullptr;
    }

    static bool micOpen() {
        i2s_chan_config_t channel = I2S_CHANNEL_DEFAULT_CONFIG(MIC_I2S_PORT, I2S_ROLE_MASTER);
        channel.dma_desc_num  = 6;
        channel.dma_frame_num = BLOCK_FRAMES;
        esp_err_t err = i2s_new_channel(&channel, nullptr, &rxChannel);
        if (err != ESP_OK) {
            rxChannel = nullptr;
            ESP_LOGE(TAG, "Microphone channel: %s", esp_err_to_name(err));
            return false;
        }

        i2s_tdm_config_t config = {};
        config.clk_cfg  = I2S_TDM_CLK_DEFAULT_CONFIG(SAMPLE_RATE);
        config.slot_cfg = I2S_TDM_PHILIPS_SLOT_DEFAULT_CONFIG(
            I2S_DATA_BIT_WIDTH_16BIT, I2S_SLOT_MODE_STEREO,
            static_cast<i2s_tdm_slot_mask_t>(I2S_TDM_SLOT0 | I2S_TDM_SLOT1 | I2S_TDM_SLOT2 | I2S_TDM_SLOT3));
        config.gpio_cfg.mclk = static_cast<gpio_num_t>(MIC_I2S_MCLK);
        config.gpio_cfg.bclk = static_cast<gpio_num_t>(MIC_I2S_BCK);
        config.gpio_cfg.ws   = static_cast<gpio_num_t>(MIC_I2S_WS);
        config.gpio_cfg.dout = I2S_GPIO_UNUSED;
        config.gpio_cfg.din  = static_cast<gpio_num_t>(MIC_I2S_DIN);

        i2s_event_callbacks_t callbacks = {};
        callbacks.on_recv_q_ovf = onRxOverflow;

        err = i2s_channel_init_tdm_mode(rxChannel, &config);
        if (err == ESP_OK) err = i2s_channel_register_event_callback(rxChannel, &callbacks, nullptr);
        if (err == ESP_OK) err = i2s_channel_enable(rxChannel);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "Microphone setup: %s", esp_err_to_name(err));
            i2s_del_channel(rxChannel);
            rxChannel = nullptr;
            return false;
        }
        return true;
    }

    // ------------------------------------------------------------ audio task

    static bool readBlock(int16_t *destination) {
        const size_t wanted = BLOCK_FRAMES * SLOTS * sizeof(int16_t);
        size_t got = 0;
        return i2s_channel_read(rxChannel, destination, wanted, &got, IO_TIMEOUT_MS) == ESP_OK
            && got == wanted;
    }

    // Measures the four slots, then packs the microphone slot as mono at the
    // start of buffer.
    static void extractVoice() {
        for (size_t s = 0; s < SLOTS; s++) {
            int64_t sum = 0;
            for (size_t i = 0; i < report.frames; i++) sum += buffer[i * SLOTS + s];
            const int mean = static_cast<int>(sum / static_cast<int64_t>(report.frames));
            uint64_t energy = 0;
            int peak = 0;
            for (size_t i = 0; i < report.frames; i++) {
                const int v = buffer[i * SLOTS + s] - mean;
                energy += static_cast<uint64_t>(static_cast<int64_t>(v) * v);
                if (abs(v) > peak) peak = abs(v);
            }
            report.rms[s]  = sqrtf(static_cast<float>(energy) / report.frames);
            report.peak[s] = peak;
        }

        const int peak = report.peak[MIC_SLOT];
        report.gain = peak > 0 ? constrain(static_cast<float>(TARGET_PEAK) / peak, 1.0f, MAX_GAIN) : 1.0f;
        for (size_t i = 0; i < report.frames; i++) {
            const float v = buffer[i * SLOTS + MIC_SLOT] * report.gain;
            buffer[i] = static_cast<int16_t>(constrain(v, -32768.0f, 32767.0f));
        }
    }

    static void record() {
        for (size_t i = 0; i < SKIP_BLOCKS; i++) {
            if (!readBlock(buffer)) { report.error = "microphone read"; return; }
        }
        rxOverflows = 0;
        const int64_t start = esp_timer_get_time();
        while (!stopRequested && report.frames + BLOCK_FRAMES <= MAX_FRAMES) {
            if (!readBlock(buffer + report.frames * SLOTS)) { report.error = "microphone read"; break; }
            report.frames += BLOCK_FRAMES;
        }
        report.recordMs    = (esp_timer_get_time() - start) / 1000;
        report.rxOverflows = rxOverflows;
    }

    static void play() {
        if (!NOTIFICATION_Utils::speakerOpen(SAMPLE_RATE)) { report.error = "speaker setup"; return; }
        const int64_t start = esp_timer_get_time();
        for (size_t done = 0; done < report.frames; done += BLOCK_FRAMES) {
            if (!NOTIFICATION_Utils::speakerWrite(buffer + done, BLOCK_FRAMES, IO_TIMEOUT_MS)) {
                report.error = "speaker write";
                break;
            }
        }
        report.txUnderflows = NOTIFICATION_Utils::speakerClose();
        report.playMs = (esp_timer_get_time() - start) / 1000;
    }

    static void audioTask(void *) {
        record();
        micClose();
        if (!report.error && report.frames >= MIN_FRAMES) {
            state = PLAYING;
            extractVoice();
            play();
        }
        report.stackFree = uxTaskGetStackHighWaterMark(nullptr);
        state = FINISHED;
        vTaskDelete(nullptr);
    }

    // ------------------------------------------------------------- main loop

    static void logMemory(const char *when) {
        ESP_LOGI(TAG, "Memory %s: internal %u (largest %u, minimum %u), DMA %u (largest %u), PSRAM %u", when,
                 (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL),
                 (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL),
                 (unsigned)heap_caps_get_minimum_free_size(MALLOC_CAP_INTERNAL),
                 (unsigned)heap_caps_get_free_size(MALLOC_CAP_DMA),
                 (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_DMA),
                 (unsigned)heap_caps_get_free_size(MALLOC_CAP_SPIRAM));
    }

    static void release() {
        codecStop();
        heap_caps_free(buffer);
        buffer = nullptr;
        NOTIFICATION_Utils::speakerRelease();
        POWER_Utils::cpuRelax(POWER_Utils::CPU_BOOST_AUDIO);
        state = IDLE;
    }

    static void start() {
        if (state != IDLE) return;
        cycles++;
        report = {};
        stopRequested = false;
        rxOverflows   = 0;

        NOTIFICATION_Utils::speakerReserve();
        POWER_Utils::cpuBoost(POWER_Utils::CPU_BOOST_AUDIO);

        buffer = static_cast<int16_t *>(heap_caps_malloc(MAX_FRAMES * SLOTS * sizeof(int16_t), MALLOC_CAP_SPIRAM));
        // The codec needs its master clock before it is configured.
        bool ok = buffer && micOpen() && codecStart();
        if (ok) {
            state = RECORDING;
            ok = xTaskCreatePinnedToCore(audioTask, "voice", 4096, nullptr, 6, nullptr, 0) == pdPASS;
        }
        if (!ok) {
            failures++;
            ESP_LOGE(TAG, "Cycle %u could not start", (unsigned)cycles);
            micClose();
            release();
        }
    }

    static void finish() {
        if (report.error) {
            failures++;
            ESP_LOGE(TAG, "Cycle %u failed: %s", (unsigned)cycles, report.error);
        } else if (report.frames < MIN_FRAMES) {
            ESP_LOGI(TAG, "Cycle %u: press too short, ignored", (unsigned)cycles);
        } else {
            ESP_LOGI(TAG, "Cycle %u: %u samples recorded in %u ms, played in %u ms, overflows %u, underflows %u",
                     (unsigned)cycles, (unsigned)report.frames, (unsigned)report.recordMs, (unsigned)report.playMs,
                     (unsigned)report.rxOverflows, (unsigned)report.txUnderflows);
            for (size_t s = 0; s < SLOTS; s++) {
                ESP_LOGI(TAG, "  slot %u: rms %.0f, peak %d%s", (unsigned)s, report.rms[s], report.peak[s],
                         s == MIC_SLOT ? "  <- played" : "");
            }
            ESP_LOGI(TAG, "  playback gain %.1f, task stack left %u bytes, failures so far %u",
                     report.gain, (unsigned)report.stackFree, (unsigned)failures);
        }
        release();
        logMemory("after cycle");
        ESP_LOGI(TAG, "CPU at %u MHz", (unsigned)getCpuFrequencyMhz());
    }

    static void onButton(lv_event_t *event) {
        const lv_event_code_t code = lv_event_get_code(event);
        if (code == LV_EVENT_PRESSED) start();
        else if (code == LV_EVENT_RELEASED || code == LV_EVENT_PRESS_LOST) stopRequested = true;
    }

    static void createButton() {
        // The keyboard only reports key presses, never releases: a touch button
        // is the simplest control that gives both.
        button = lv_btn_create(lv_layer_top());
        lv_obj_set_size(button, 48, 48);
        lv_obj_align(button, LV_ALIGN_RIGHT_MID, -4, 0);
        lv_obj_set_style_radius(button, LV_RADIUS_CIRCLE, 0);
        lv_obj_set_style_bg_opa(button, LV_OPA_80, 0);
        lv_obj_add_event_cb(button, onButton, LV_EVENT_ALL, nullptr);
        label = lv_label_create(button);
        lv_obj_center(label);
        lv_label_set_text(label, "MIC");
        lv_obj_set_style_bg_color(button, lv_color_hex(0x555555), 0);
        logMemory("before first cycle");
    }

    static void showState(State current) {
        if (current == shown) return;
        shown = current;
        lv_label_set_text(label, current == RECORDING ? "REC" : current == PLAYING ? LV_SYMBOL_VOLUME_MAX : "MIC");
        lv_obj_set_style_bg_color(button, lv_color_hex(current == RECORDING ? 0xcc0000 :
                                                       current == PLAYING   ? 0x0066cc : 0x555555), 0);
    }

    void loop() {
        if (!button) createButton();
        if (state == FINISHED) finish();
        showState(state);
    }

}

#endif
