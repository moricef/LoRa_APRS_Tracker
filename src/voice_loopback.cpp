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
#include <algorithm>
#include <atomic>
#include <math.h>
#include <driver/i2s_tdm.h>
#include <esp_heap_caps.h>
#include <esp_timer.h>
#include "board_pinout.h"
#include "notification_utils.h"
#include "power_utils.h"
#include "voice_loopback.h"
#include "voice_codec_bench.h"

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
    // Speech processing before playback (high-pass, compressor, soft limiter).
    static const float    HPF_HZ          = 300.0f;    // the small speaker does not render lower
    static const float    PRESENCE_HZ     = 2000.0f;   // where the speaker is most efficient
    static const float    PRESENCE_DB     = 6.0f;
    static const float    ATTACK_MS       = 5.0f;
    static const float    RELEASE_MS      = 60.0f;     // short, so the gain drops right after the last word
    static const float    GAIN_RISE_MS    = 50.0f;     // gain increases are slowed to avoid pumping
    static const float    TARGET_ENVELOPE = 15500.0f;  // mean |x| aimed at, about -9 dBFS RMS
    static const size_t   TRIM_END_FRAMES = SAMPLE_RATE / 10;   // 100 ms: release of the MIC button
    static const size_t   FADE_FRAMES     = SAMPLE_RATE / 100;  // 10 ms fade in and out
    static const float    MAX_GAIN        = 16.0f;     // +24 dB
    static const float    GATE_FACTOR     = 2.5f;      // below this many times the noise floor: no boost
    static const float    LIMIT_KNEE      = 24000.0f;  // soft limiter starts here, never exceeds 32767

    enum State : uint8_t { IDLE, RECORDING, PLAYING, FINISHED };

    static std::atomic<State>    state{IDLE};
    static std::atomic<bool>     stopRequested{false};
    static std::atomic<uint32_t> rxOverflows{0};

    static i2s_chan_handle_t rxChannel = nullptr;
    static int16_t *buffer     = nullptr;
    static int16_t *playback   = nullptr;   // processed take, or its decoded copy
    static lv_obj_t *button    = nullptr;
    static lv_obj_t *label     = nullptr;
    static State     shown     = IDLE;

    // Codec bench settings, changed only between cycles.
    static VOICE_Codec::Profile profile   = VOICE_Codec::PCM;
    static unsigned             lossBurst = 0;          // consecutive packets dropped, 0..3
    static const unsigned       MAX_LOSS_BURST = 3;
    static lv_obj_t *codecButton = nullptr, *codecLabel = nullptr;
    static lv_obj_t *lossButton  = nullptr, *lossLabel  = nullptr;
    // Opus keeps its work buffers on the stack.
    static const uint32_t AUDIO_TASK_STACK = 32768;

    // Written by the task before FINISHED, read by the main loop after it.
    struct Report {
        const char *error;
        size_t   frames;
        size_t   playFrames;     // frames minus the trimmed end
        float    rms[SLOTS];
        int      peak[SLOTS];
        float    noiseFloor;     // 20th percentile of the 10 ms block RMS of the microphone slot
        float    gainAverage;    // compressor gain over the samples above the gate
        float    gainMax;
        float    outRms;
        int      outPeak;
        uint32_t recordMs;
        uint32_t playMs;
        uint32_t rxOverflows;
        uint32_t txUnderflows;
        uint32_t stackFree;
        VOICE_Codec::Profile profile;
        unsigned lossBurst;
        VOICE_Codec::Stats   codec;
    };
    static Report   report;
    static uint32_t cycles   = 0;
    static uint32_t failures = 0;

    // ---------------------------------------------------------------- ES7210

    static const int     ES7210_ADDR = 0x40;
    static const uint8_t ES7210_GAIN = 0x08;    // 3 dB steps: 24 dB (30 dB clips on close speech,
                                                // 18 dB leaves normal speech at the 8x playback limit)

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

    // Noise floor of the microphone slot: 20th percentile of the RMS of its
    // 10 ms blocks, with the DC offset removed.
    static float noiseFloor(int mean) {
        const size_t blocks = report.frames / BLOCK_FRAMES;
        float *rms = static_cast<float *>(heap_caps_malloc(blocks * sizeof(float), MALLOC_CAP_SPIRAM));
        if (!rms) return 0.0f;
        for (size_t b = 0; b < blocks; b++) {
            uint64_t energy = 0;
            for (size_t i = b * BLOCK_FRAMES; i < (b + 1) * BLOCK_FRAMES; i++) {
                const int v = buffer[i * SLOTS + MIC_SLOT] - mean;
                energy += static_cast<uint64_t>(static_cast<int64_t>(v) * v);
            }
            rms[b] = sqrtf(static_cast<float>(energy) / BLOCK_FRAMES);
        }
        float *nth = rms + blocks / 5;
        std::nth_element(rms, nth, rms + blocks);
        const float floorRms = *nth;
        heap_caps_free(rms);
        return floorRms;
    }

    // Keeps |x| below 32767 without a hard clip: linear up to LIMIT_KNEE,
    // then a tanh curve towards full scale.
    static float softLimit(float x) {
        const float a = fabsf(x);
        if (a <= LIMIT_KNEE) return x;
        const float room = 32767.0f - LIMIT_KNEE;
        const float y = LIMIT_KNEE + room * tanhf((a - LIMIT_KNEE) / room);
        return x < 0 ? -y : y;
    }

    // Speech processing of the microphone slot, written as mono at the start
    // of buffer: DC removal, high-pass, compressor with a noise gate, soft
    // limiter. Writing sample i only after reading interleaved frame i is safe
    // because i <= i * SLOTS + MIC_SLOT.
    static void processVoice(int mean) {
        const float fs = static_cast<float>(SAMPLE_RATE);

        // Second-order Butterworth high-pass (RBJ cookbook).
        const float w0 = 2.0f * static_cast<float>(M_PI) * HPF_HZ / fs;
        const float cw = cosf(w0);
        const float alpha = sinf(w0) / (2.0f * 0.70710678f);
        const float a0 = 1.0f + alpha;
        const float b0 = (1.0f + cw) / 2.0f / a0, b1 = -(1.0f + cw) / a0, b2 = b0;
        const float a1 = -2.0f * cw / a0, a2 = (1.0f - alpha) / a0;
        float x1 = 0, x2 = 0, y1 = 0, y2 = 0;

        // Presence boost: peaking filter (RBJ cookbook), Q = 1.
        const float pA  = powf(10.0f, PRESENCE_DB / 40.0f);
        const float pw0 = 2.0f * static_cast<float>(M_PI) * PRESENCE_HZ / fs;
        const float pcw = cosf(pw0);
        const float pal = sinf(pw0) / 2.0f;
        const float pa0 = 1.0f + pal / pA;
        const float pb0 = (1.0f + pal * pA) / pa0, pb1 = -2.0f * pcw / pa0, pb2 = (1.0f - pal * pA) / pa0;
        const float pa1 = -2.0f * pcw / pa0, pa2 = (1.0f - pal / pA) / pa0;
        float px1 = 0, px2 = 0, py1 = 0, py2 = 0;

        const float attack  = expf(-1.0f / (ATTACK_MS * 0.001f * fs));
        const float release = expf(-1.0f / (RELEASE_MS * 0.001f * fs));
        const float rise    = expf(-1.0f / (GAIN_RISE_MS * 0.001f * fs));
        // Mean |x| of noise is about 0.8 times its RMS.
        const float gate = GATE_FACTOR * 0.8f * report.noiseFloor;

        float envelope = 0, gain = 1.0f;
        double gainSum = 0, energy = 0;
        size_t gainCount = 0;
        report.gainMax = 1.0f;
        report.outPeak = 0;

        // The last TRIM_END_FRAMES hold the release of the MIC button: dropped.
        report.playFrames = report.frames - TRIM_END_FRAMES;
        for (size_t i = 0; i < report.playFrames; i++) {
            const float x = static_cast<float>(buffer[i * SLOTS + MIC_SLOT] - mean);
            const float hp = b0 * x + b1 * x1 + b2 * x2 - a1 * y1 - a2 * y2;
            x2 = x1; x1 = x; y2 = y1; y1 = hp;
            const float h = pb0 * hp + pb1 * px1 + pb2 * px2 - pa1 * py1 - pa2 * py2;
            px2 = px1; px1 = hp; py2 = py1; py1 = h;

            const float level = fabsf(h);
            const float k = level > envelope ? attack : release;
            envelope = k * envelope + (1.0f - k) * level;

            const bool speech = envelope > gate;
            const float wanted = speech ? constrain(TARGET_ENVELOPE / envelope, 1.0f, MAX_GAIN) : 1.0f;
            const float g = wanted < gain ? attack : rise;
            gain = g * gain + (1.0f - g) * wanted;
            if (speech) { gainSum += gain; gainCount++; }
            if (gain > report.gainMax) report.gainMax = gain;

            float fade = 1.0f;
            if (i < FADE_FRAMES) fade = static_cast<float>(i) / FADE_FRAMES;
            else if (i + FADE_FRAMES > report.playFrames) fade = static_cast<float>(report.playFrames - i) / FADE_FRAMES;
            const float out = softLimit(h * gain) * fade;
            const int16_t o = static_cast<int16_t>(constrain(out, -32767.0f, 32767.0f));
            buffer[i] = o;
            energy += static_cast<double>(o) * o;
            if (abs(o) > report.outPeak) report.outPeak = abs(o);
        }
        report.gainAverage = gainCount ? static_cast<float>(gainSum / gainCount) : 1.0f;
        report.outRms = sqrtf(static_cast<float>(energy / report.playFrames));
    }

    // Measures the four slots, then packs the processed microphone slot as
    // mono at the start of buffer.
    static void extractVoice() {
        int micMean = 0;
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
            if (s == MIC_SLOT) micMean = mean;
        }

        report.noiseFloor = noiseFloor(micMean);
        processVoice(micMean);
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
        for (size_t done = 0; done < report.playFrames; done += BLOCK_FRAMES) {
            if (!NOTIFICATION_Utils::speakerWrite(playback + done, BLOCK_FRAMES, IO_TIMEOUT_MS)) {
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
            playback = buffer;
            if (report.profile != VOICE_Codec::PCM) {
                // The decoded copy goes after the processed take, which uses
                // at most MAX_FRAMES samples of the 4-slot buffer.
                int16_t *decoded = buffer + MAX_FRAMES;
                const size_t n = VOICE_Codec::run(report.profile, report.lossBurst, buffer,
                                                  report.playFrames, decoded, report.codec);
                if (report.codec.error) report.error = report.codec.error;
                else { playback = decoded; report.playFrames = n; }
            }
            if (!report.error) play();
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
        report.profile   = profile;
        report.lossBurst = lossBurst;
        stopRequested = false;
        rxOverflows   = 0;

        NOTIFICATION_Utils::speakerReserve();
        POWER_Utils::cpuBoost(POWER_Utils::CPU_BOOST_AUDIO);

        buffer = static_cast<int16_t *>(heap_caps_malloc(MAX_FRAMES * SLOTS * sizeof(int16_t), MALLOC_CAP_SPIRAM));
        // The codec needs its master clock before it is configured.
        bool ok = buffer && micOpen() && codecStart();
        if (ok) {
            state = RECORDING;
            ok = xTaskCreatePinnedToCore(audioTask, "voice", AUDIO_TASK_STACK, nullptr, 6, nullptr, 0) == pdPASS;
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
            ESP_LOGI(TAG, "  processed: noise floor %.0f, gain avg %.1f max %.1f, output rms %.0f peak %d",
                     report.noiseFloor, report.gainAverage, report.gainMax, report.outRms, report.outPeak);
            if (report.profile != VOICE_Codec::PCM) {
                const VOICE_Codec::Stats &c = report.codec;
                ESP_LOGI(TAG, "  codec %s, %u ms packets: %u packets of %u-%u bytes, %u lost on purpose, %u ms in total",
                         VOICE_Codec::name(report.profile), (unsigned)VOICE_Codec::PACKET_MS,
                         (unsigned)c.packets, (unsigned)c.bytesMin, (unsigned)c.bytesMax, (unsigned)c.lost,
                         (unsigned)c.totalMs);
                ESP_LOGI(TAG, "  encode us: median %u, p95 %u, max %u | decode us: median %u, p95 %u, max %u",
                         (unsigned)c.encMedian, (unsigned)c.encP95, (unsigned)c.encMax,
                         (unsigned)c.decMedian, (unsigned)c.decP95, (unsigned)c.decMax);
            }
            ESP_LOGI(TAG, "  task stack left %u of %u bytes, failures so far %u",
                     (unsigned)report.stackFree, (unsigned)AUDIO_TASK_STACK, (unsigned)failures);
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

    // Codec and loss settings: shown on two small buttons around MIC, changed
    // by a tap, only between cycles.
    static void showSettings() {
        lv_label_set_text(codecLabel, VOICE_Codec::shortName(profile));
        char text[8];
        snprintf(text, sizeof(text), "P%u", lossBurst);
        lv_label_set_text(lossLabel, text);
    }

    static void onCodecButton(lv_event_t *) {
        if (state != IDLE) return;
        profile = static_cast<VOICE_Codec::Profile>((profile + 1) % VOICE_Codec::PROFILE_COUNT);
        showSettings();
        ESP_LOGI(TAG, "Codec: %s", VOICE_Codec::name(profile));
    }

    static void onLossButton(lv_event_t *) {
        if (state != IDLE) return;
        lossBurst = (lossBurst + 1) % (MAX_LOSS_BURST + 1);
        showSettings();
        ESP_LOGI(TAG, "Packets dropped in each take: %u in a row", lossBurst);
    }

    static lv_obj_t *smallButton(int yOffset, lv_event_cb_t callback, lv_obj_t **text) {
        lv_obj_t *b = lv_btn_create(lv_layer_top());
        lv_obj_set_size(b, 48, 32);
        lv_obj_align(b, LV_ALIGN_RIGHT_MID, -4, yOffset);
        lv_obj_set_style_bg_opa(b, LV_OPA_80, 0);
        lv_obj_set_style_bg_color(b, lv_color_hex(0x333333), 0);
        lv_obj_add_event_cb(b, callback, LV_EVENT_CLICKED, nullptr);
        *text = lv_label_create(b);
        lv_obj_center(*text);
        return b;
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

        codecButton = smallButton(-56, onCodecButton, &codecLabel);
        lossButton  = smallButton(56, onLossButton, &lossLabel);
        showSettings();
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
