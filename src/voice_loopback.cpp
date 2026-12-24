/* Voice bench: microphone -> PSRAM -> speaker loopback (nothing transmitted),
 * and the radio voice mode (VOX) that sends Codec2 1600 over LoRa.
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
#include <vector>
#include <freertos/queue.h>
#include <codec2.h>
#include "configuration.h"
#include "lora_utils.h"

extern Beacon *currentBeacon;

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

    // ------------------------------------------------------- radio voice mode
    //
    // VOX on: the radio moves to the voice channel. Under MIC, each 40 ms of
    // speech is processed, resampled to 8 kHz and encoded with Codec2 1600 as
    // soon as it is captured; FRAMES_PER_PACKET frames make one LoRa packet:
    //   3C FF 10 | sequence | flags (1 start, 2 end) | frame count | 8 bytes per frame
    // A second T-Deck decodes and plays the packets as they arrive. Half-duplex:
    // packets received while transmitting are ignored.

    static const long     VOICE_FREQUENCY = 434500000;
    static const int      VOICE_SF        = 7;
    static const long     VOICE_BW        = 125000;
    static const int      VOICE_CR        = 5;
    static const size_t   CHUNK_16K       = SAMPLE_RATE * 40 / 1000;   // 640 samples, one Codec2 1600 frame
    static const size_t   CHUNK_8K        = CHUNK_16K / 2;
    static const size_t   C2_BYTES        = 8;                         // Codec2 1600, 40 ms
    // 120 ms of speech per packet: 72 ms of airtime at SF7/BW125 (60 % of the
    // channel); 5 frames (200 ms) used 46 % but added 80 ms of delay.
    static const size_t   FRAMES_PER_PACKET = 3;
    static const size_t   HEADER_BYTES    = 6;
    static const size_t   PACKET_BYTES    = HEADER_BYTES + FRAMES_PER_PACKET * C2_BYTES;
    static const size_t   TRIM_FRAMES     = 2;                         // 80 ms: release of the MIC button
    static const uint8_t  FLAG_START = 1, FLAG_END = 2;
    static const size_t   MAX_CHUNKS      = 30 * 25;                   // 30 s per transmission
    // Receiver reserve before playing. 0: the 128 ms speaker DMA is the reserve.
    static const uint32_t PREBUFFER_MS    = 0;
    static const uint32_t SILENCE_END_MS  = 600;                       // end of a transmission without its end packet
    // Radio silence between two packets: 120 ms of speech minus 72 ms of airtime.
    // With single-shot RX, a read later than this missed the next packet. The
    // voice channel now uses continuous RX: only a read later than about
    // 120 ms (next packet fully received) loses one. Kept to compare.
    static const uint32_t DEAF_LIMIT_MS   = 48;
    static const uint32_t RADIO_TASK_STACK = 24576;

    struct VoiceItem {
        uint8_t length;
        uint8_t data[PACKET_BYTES];
        float   rssi, snr;
        float   freqError;      // Hz, received carrier minus our own frequency (SX1262 estimate)
        uint32_t deafUs;        // radio not listening, from end-of-RX interrupt to read
    };

    static bool              radioMode   = false;
    static bool              radioReady  = false;     // codecs, queues and receiver task created
    static std::atomic<bool> transmitting{false};
    static struct CODEC2    *c2tx = nullptr, *c2rx = nullptr;
    static QueueHandle_t     txPackets = nullptr, rxPackets = nullptr;
    static lv_obj_t         *voxButton = nullptr, *voxLabel = nullptr;
    static uint8_t           txSequence = 0;
    static size_t            txDepthMax = 0;          // packets waiting before the radio, main loop

    struct TxReport {
        size_t   chunks, packets, dropped, trimmed;
        uint32_t encMax, encSum, dspMax;
        uint32_t overflows;
    };
    static TxReport txReport;

    // Streaming version of the speech processing of the loopback: same filters,
    // compressor and limiter, but the noise floor follows the speech instead of
    // being measured on the whole take.
    struct StreamDsp {
        float b0, b1, b2, a1, a2, x1, x2, y1, y2;          // high-pass
        float pb0, pb1, pb2, pa1, pa2, px1, px2, py1, py2;  // presence
        float attack, release, rise, envelope, gain, noise, blockEnergy;
        size_t blockCount;

        void reset() {
            const float fs = static_cast<float>(SAMPLE_RATE);
            const float w0 = 2.0f * static_cast<float>(M_PI) * HPF_HZ / fs;
            const float cw = cosf(w0), alpha = sinf(w0) / (2.0f * 0.70710678f), a0 = 1.0f + alpha;
            b0 = (1.0f + cw) / 2.0f / a0; b1 = -(1.0f + cw) / a0; b2 = b0;
            a1 = -2.0f * cw / a0; a2 = (1.0f - alpha) / a0;
            const float pA = powf(10.0f, PRESENCE_DB / 40.0f);
            const float pw0 = 2.0f * static_cast<float>(M_PI) * PRESENCE_HZ / fs;
            const float pcw = cosf(pw0), pal = sinf(pw0) / 2.0f, pa0 = 1.0f + pal / pA;
            pb0 = (1.0f + pal * pA) / pa0; pb1 = -2.0f * pcw / pa0; pb2 = (1.0f - pal * pA) / pa0;
            pa1 = -2.0f * pcw / pa0; pa2 = (1.0f - pal / pA) / pa0;
            attack  = expf(-1.0f / (ATTACK_MS * 0.001f * fs));
            release = expf(-1.0f / (RELEASE_MS * 0.001f * fs));
            rise    = expf(-1.0f / (GAIN_RISE_MS * 0.001f * fs));
            x1 = x2 = y1 = y2 = px1 = px2 = py1 = py2 = 0;
            envelope = 0; gain = 1.0f;
            noise = 100.0f;                 // typical floor at 24 dB; falls on the first quiet block
            blockEnergy = 0; blockCount = 0;
        }

        int16_t sample(float x) {
            const float hp = b0 * x + b1 * x1 + b2 * x2 - a1 * y1 - a2 * y2;
            x2 = x1; x1 = x; y2 = y1; y1 = hp;
            const float h = pb0 * hp + pb1 * px1 + pb2 * px2 - pa1 * py1 - pa2 * py2;
            px2 = px1; px1 = hp; py2 = py1; py1 = h;

            // Noise floor: minimum of the 10 ms block RMS, rising 0.2 % per block
            // (about +20 % per second) so that it recovers from a quiet start.
            blockEnergy += hp * hp;
            if (++blockCount == BLOCK_FRAMES) {
                const float rms = sqrtf(blockEnergy / BLOCK_FRAMES);
                noise = rms < noise ? rms : noise * 1.002f;
                blockEnergy = 0; blockCount = 0;
            }

            const float level = fabsf(h);
            const float k = level > envelope ? attack : release;
            envelope = k * envelope + (1.0f - k) * level;
            const bool speech = envelope > GATE_FACTOR * 0.8f * noise;
            const float wanted = speech ? constrain(TARGET_ENVELOPE / envelope, 1.0f, MAX_GAIN) : 1.0f;
            const float g = wanted < gain ? attack : rise;
            gain = g * gain + (1.0f - g) * wanted;
            return static_cast<int16_t>(constrain(softLimit(h * gain), -32767.0f, 32767.0f));
        }
    };

    // 16 kHz -> 8 kHz and back with the codec bench FIR, keeping the filter
    // history from one 40 ms chunk to the next.
    struct Decimator {
        int16_t history[64] = {};
        void run(const int16_t *in, int16_t *out) {     // CHUNK_16K in, CHUNK_8K out
            int taps; const float *h = VOICE_Codec::resampleFir(taps);
            for (size_t m = 0; m < CHUNK_8K; m++) {
                float acc = 0;
                for (int k = 0; k < taps; k++) {
                    const long i = static_cast<long>(2 * m) - k;
                    acc += h[k] * (i >= 0 ? in[i] : history[taps - 1 + i]);
                }
                out[m] = static_cast<int16_t>(constrain(acc, -32768.0f, 32767.0f));
            }
            for (int k = 0; k < taps - 1; k++) history[k] = in[CHUNK_16K - (taps - 1) + k];
        }
    };

    struct Interpolator {
        int16_t history[32] = {};                       // last input samples at 8 kHz
        void run(const int16_t *in, int16_t *out) {     // CHUNK_8K in, CHUNK_16K out
            int taps; const float *h = VOICE_Codec::resampleFir(taps);
            const int keep = taps / 2 + 1;
            for (size_t n = 0; n < CHUNK_16K; n++) {
                float acc = 0;
                for (int k = (n & 1); k < taps; k += 2) {
                    const long i = (static_cast<long>(n) - k) / 2;   // n - k is even here
                    acc += h[k] * (i >= 0 ? in[i] : history[keep + i]);
                }
                out[n] = static_cast<int16_t>(constrain(2.0f * acc, -32768.0f, 32767.0f));
            }
            for (int k = 0; k < keep; k++) history[k] = in[CHUNK_8K - keep + k];
        }
    };

    static void sendPacket(const uint8_t *frames, size_t count, uint8_t flags) {
        VoiceItem item = {};
        item.data[0] = 0x3c; item.data[1] = 0xff; item.data[2] = 0x10;
        item.data[3] = txSequence++;
        item.data[4] = flags;
        item.data[5] = static_cast<uint8_t>(count);
        memcpy(item.data + HEADER_BYTES, frames, count * C2_BYTES);
        item.length = static_cast<uint8_t>(HEADER_BYTES + count * C2_BYTES);
        if (xQueueSend(txPackets, &item, 0) == pdTRUE) txReport.packets++;
        else txReport.dropped++;
    }

    // Transmit side of the radio mode, run by the radio task (half-duplex: the
    // receiver is idle meanwhile): encodes while the operator speaks.
    static void radioCapture() {
        static StreamDsp dsp;
        static Decimator decimator;
        int16_t mono[CHUNK_16K], low[CHUNK_8K];
        // Encoded frames not yet packed; the last TRIM_FRAMES wait in case the
        // MIC button is released right after them.
        uint8_t pending[(FRAMES_PER_PACKET + TRIM_FRAMES) * C2_BYTES];
        size_t pendingCount = 0;
        bool first = true;

        dsp.reset();
        decimator = Decimator();
        for (size_t i = 0; i < SKIP_BLOCKS; i++) {
            if (!readBlock(buffer)) { report.error = "microphone read"; break; }
        }
        rxOverflows = 0;
        const int64_t start = esp_timer_get_time();
        while (!report.error && !stopRequested && txReport.chunks < MAX_CHUNKS) {
            bool ok = true;
            for (size_t b = 0; b < CHUNK_16K / BLOCK_FRAMES && ok; b++) {
                ok = readBlock(buffer + b * BLOCK_FRAMES * SLOTS);
            }
            if (!ok) { report.error = "microphone read"; break; }

            const int64_t t0 = esp_timer_get_time();
            for (size_t i = 0; i < CHUNK_16K; i++) mono[i] = dsp.sample(buffer[i * SLOTS + MIC_SLOT]);
            decimator.run(mono, low);
            const int64_t t1 = esp_timer_get_time();
            codec2_encode(c2tx, pending + pendingCount * C2_BYTES, low);
            const uint32_t enc = esp_timer_get_time() - t1;
            txReport.encSum += enc;
            txReport.encMax = std::max(txReport.encMax, enc);
            txReport.dspMax = std::max(txReport.dspMax, static_cast<uint32_t>(t1 - t0));
            txReport.chunks++;
            pendingCount++;

            if (pendingCount == FRAMES_PER_PACKET + TRIM_FRAMES) {
                sendPacket(pending, FRAMES_PER_PACKET, first ? FLAG_START : 0);
                first = false;
                memmove(pending, pending + FRAMES_PER_PACKET * C2_BYTES, TRIM_FRAMES * C2_BYTES);
                pendingCount = TRIM_FRAMES;
            }
        }
        report.recordMs = (esp_timer_get_time() - start) / 1000;

        // The last frames hold the release of the MIC button: dropped.
        txReport.trimmed = std::min(pendingCount, TRIM_FRAMES);
        pendingCount -= txReport.trimmed;
        sendPacket(pending, pendingCount, static_cast<uint8_t>(FLAG_END | (first ? FLAG_START : 0)));
        txReport.overflows = rxOverflows;
        micClose();             // otherwise the next press finds I2S1 still taken
        report.stackFree = uxTaskGetStackHighWaterMark(nullptr);
        state = FINISHED;
    }

    static std::atomic<bool> captureRequested{false};

    // The single task of the radio mode: plays received packets as they come,
    // and runs the capture when MIC is pressed. One task instead of two keeps
    // the internal RAM needed for stacks within reach when Wi-Fi is on.
    static void radioTask(void *) {
        static Interpolator interpolator;
        VoiceItem item;
        int16_t low[CHUNK_8K], pcm[CHUNK_16K];
        bool active = false;
        uint8_t expected = 0;
        size_t received = 0, lost = 0, frames = 0;
        uint32_t decMax = 0, decSum = 0, underflows = 0;
        float rssiSum = 0, snrSum = 0, rssiMin = 0;
        float freqSum = 0, freqMin = 0, freqMax = 0;
        uint32_t deafSum = 0, deafMax = 0, deafOver = 0;   // over: longer than the gap between packets
        int64_t started = 0;

        auto finishTransmission = [&](const char *why) {
            underflows = NOTIFICATION_Utils::speakerClose();
            ESP_LOGI(TAG, "RX transmission %s after %u ms: %u packets, %u lost, %u frames played, underflows %u",
                     why, (unsigned)((esp_timer_get_time() - started) / 1000), (unsigned)received,
                     (unsigned)lost, (unsigned)frames, (unsigned)underflows);
            ESP_LOGI(TAG, "  RSSI avg %.0f min %.0f dBm, SNR avg %.1f dB, decode per frame avg %u max %u us",
                     received ? rssiSum / received : 0.0f, rssiMin, received ? snrSum / received : 0.0f,
                     (unsigned)(frames ? decSum / frames : 0), (unsigned)decMax);
            const float freqAvg = received ? freqSum / received : 0.0f;
            ESP_LOGI(TAG, "  frequency error avg %.0f Hz (%.2f ppm), min %.0f, max %.0f Hz",
                     freqAvg, freqAvg / (VOICE_FREQUENCY / 1e6f), freqMin, freqMax);
            ESP_LOGI(TAG, "  packet read delay after its interrupt: avg %.1f ms, max %.1f ms, %u times over %u ms",
                     received ? deafSum / 1000.0f / received : 0.0f, deafMax / 1000.0f,
                     (unsigned)deafOver, (unsigned)DEAF_LIMIT_MS);
            active = false;
        };

        int64_t lastPacket = 0;
        for (;;) {
            if (captureRequested) {
                if (active) finishTransmission("cut by our own transmission");
                radioCapture();
                captureRequested = false;
                continue;
            }
            if (xQueueReceive(rxPackets, &item, pdMS_TO_TICKS(20)) != pdTRUE) {
                if (active && (esp_timer_get_time() - lastPacket) / 1000 > SILENCE_END_MS) {
                    finishTransmission("timed out");
                }
                continue;
            }
            lastPacket = esp_timer_get_time();
            const size_t count = item.data[5];
            if (count > FRAMES_PER_PACKET || item.length != HEADER_BYTES + count * C2_BYTES) {
                ESP_LOGW(TAG, "RX voice packet with a bad length (%u bytes)", (unsigned)item.length);
                continue;
            }
            const uint8_t seq = item.data[3], flags = item.data[4];

            if (!active) {
                if (!NOTIFICATION_Utils::speakerOpen(SAMPLE_RATE)) {
                    ESP_LOGE(TAG, "RX: speaker setup failed");
                    continue;
                }
                active = true;
                interpolator = Interpolator();
                received = lost = frames = 0; decMax = decSum = 0;
                rssiSum = snrSum = 0; rssiMin = item.rssi;
                freqSum = 0; freqMin = freqMax = item.freqError;
                deafSum = deafMax = deafOver = 0;
                expected = seq;
                started = esp_timer_get_time();
                ESP_LOGI(TAG, "RX transmission starts (packet %u%s)", seq, (flags & FLAG_START) ? "" : ", start missed");
                if (PREBUFFER_MS) vTaskDelay(pdMS_TO_TICKS(PREBUFFER_MS));   // reserve against airtime jitter
            }

            const uint8_t gap = static_cast<uint8_t>(seq - expected);
            if (gap > 0 && gap < 32) {
                // Codec2 has no concealment: a lost packet is 120 ms of silence.
                lost += gap;
                memset(pcm, 0, sizeof(pcm));
                for (size_t i = 0; i < gap * FRAMES_PER_PACKET; i++) {
                    NOTIFICATION_Utils::speakerWrite(pcm, CHUNK_16K, IO_TIMEOUT_MS);
                }
            }
            expected = seq + 1;
            received++;
            rssiSum += item.rssi; snrSum += item.snr;
            rssiMin = std::min(rssiMin, item.rssi);
            freqSum += item.freqError;
            deafSum += item.deafUs;
            deafMax = std::max(deafMax, item.deafUs);
            if (item.deafUs > DEAF_LIMIT_MS * 1000) deafOver++;
            freqMin = std::min(freqMin, item.freqError);
            freqMax = std::max(freqMax, item.freqError);

            for (size_t f = 0; f < count; f++) {
                const int64_t t = esp_timer_get_time();
                codec2_decode(c2rx, low, item.data + HEADER_BYTES + f * C2_BYTES);
                interpolator.run(low, pcm);
                const uint32_t dec = esp_timer_get_time() - t;
                decSum += dec; decMax = std::max(decMax, dec);
                frames++;
                NOTIFICATION_Utils::speakerWrite(pcm, CHUNK_16K, IO_TIMEOUT_MS);
            }
            if (flags & FLAG_END) finishTransmission("ended");
        }
    }

    void onRadioFrame(const uint8_t *data, size_t length, float rssi, float snr, float freqErrorHz,
                      uint32_t deafUs) {
        if (!radioMode || transmitting || !rxPackets || length > PACKET_BYTES) return;
        VoiceItem item;
        item.length = static_cast<uint8_t>(length);
        memcpy(item.data, data, length);
        item.rssi = rssi; item.snr = snr; item.freqError = freqErrorHz; item.deafUs = deafUs;
        if (xQueueSend(rxPackets, &item, 0) != pdTRUE) ESP_LOGW(TAG, "RX voice queue full");
    }

    static bool radioPrepare() {
        if (radioReady) return true;
        c2tx = codec2_create(CODEC2_MODE_1600);
        c2rx = codec2_create(CODEC2_MODE_1600);
        txPackets = xQueueCreate(16, sizeof(VoiceItem));
        rxPackets = xQueueCreate(16, sizeof(VoiceItem));
        if (!c2tx || !c2rx || !txPackets || !rxPackets ||
            xTaskCreatePinnedToCore(radioTask, "voiceRadio", RADIO_TASK_STACK, nullptr, 6, nullptr, 0) != pdPASS) {
            ESP_LOGE(TAG, "Radio voice mode: not enough memory (largest internal block %u bytes)",
                     (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL));
            return false;
        }
        radioReady = true;
        return true;
    }

    // ID frame in clear text on the voice channel, at the start and end of each transmission.
    static void sendIdentification(const char *what) {
        if (!currentBeacon || !LoRa_Utils::voiceChannel()) return;   // only on the voice channel
        String id = currentBeacon->callsign + ">APLVGL:>Voice test 434.500 " + what;
        LoRa_Utils::sendNewPacket(id);
    }

    static void showVox() {
        lv_label_set_text(voxLabel, radioMode ? "VOX" : "APRS");
        lv_obj_set_style_bg_color(voxButton, lv_color_hex(radioMode ? 0x008800 : 0x333333), 0);
    }

    static void onVoxButton(lv_event_t *) {
        if (state != IDLE) return;
        if (!radioMode) {
            if (!radioPrepare()) return;
            if (!LoRa_Utils::setVoiceChannel(true, VOICE_FREQUENCY, VOICE_SF, VOICE_BW, VOICE_CR)) {
                ESP_LOGW(TAG, "Voice channel refused: an APRS frame is still queued, try again");
                return;
            }
            radioMode = true;
            POWER_Utils::cpuBoost(POWER_Utils::CPU_BOOST_VOICE_RADIO);
            NOTIFICATION_Utils::speakerReserve();
        } else {
            if (!LoRa_Utils::setVoiceChannel(false)) {
                ESP_LOGW(TAG, "APRS profile refused: a voice packet is still queued, try again");
                return;
            }
            radioMode = false;
            NOTIFICATION_Utils::speakerRelease();
            POWER_Utils::cpuRelax(POWER_Utils::CPU_BOOST_VOICE_RADIO);
        }
        ESP_LOGI(TAG, "Radio voice mode %s", radioMode ? "on (434.500 MHz, SF7, BW125, Codec2 1600)" : "off, back to APRS");
        showVox();
    }

    // Main loop: a LoRa profile applied during the VOX mode (web configuration,
    // keyboard) puts the radio back on that profile. Return to the voice
    // channel as soon as the transmit queue is empty.
    static void keepVoiceChannel() {
        if (!radioMode || LoRa_Utils::voiceChannel()) return;
        static bool warned = false;
        if (!warned) {
            ESP_LOGW(TAG, "Radio left the voice channel (LoRa profile applied), voice packets held");
            warned = true;
        }
        if (LoRa_Utils::setVoiceChannel(true, VOICE_FREQUENCY, VOICE_SF, VOICE_BW, VOICE_CR)) {
            ESP_LOGW(TAG, "Radio back on the voice channel");
            warned = false;
        }
    }

    // Main loop: hand voice packets to the LoRa queue, which belongs to the loop.
    static void drainTxPackets() {
        // Never send voice on another channel than the voice one.
        if (!txPackets || !LoRa_Utils::voiceChannel()) return;
        VoiceItem item;
        while (LoRa_Utils::txAvailable() > 0 && xQueueReceive(txPackets, &item, 0) == pdTRUE) {
            if (!LoRa_Utils::sendRaw(std::vector<uint8_t>(item.data, item.data + item.length))) {
                ESP_LOGW(TAG, "TX voice packet refused by the LoRa queue");
            }
        }
        // Packets waiting before the radio: our queue plus the LoRa queue.
        const size_t depth = uxQueueMessagesWaiting(txPackets) + (8 - LoRa_Utils::txAvailable());
        txDepthMax = std::max(txDepthMax, depth);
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
        if (!radioMode) NOTIFICATION_Utils::speakerRelease();   // the receiver keeps it in radio mode
        POWER_Utils::cpuRelax(POWER_Utils::CPU_BOOST_AUDIO);
        transmitting = false;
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
        if (ok && radioMode) {
            txReport = {};
            txDepthMax = 0;
            transmitting = true;
            sendIdentification("start");
        }
        if (ok) {
            state = RECORDING;
            if (radioMode) captureRequested = true;      // the radio task runs the capture
            else ok = xTaskCreatePinnedToCore(audioTask, "voice", AUDIO_TASK_STACK,
                                              nullptr, 6, nullptr, 0) == pdPASS;
        }
        if (!ok) {
            failures++;
            ESP_LOGE(TAG, "Cycle %u could not start (largest internal block %u bytes)", (unsigned)cycles,
                     (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL));
            micClose();
            release();
        }
    }

    static void finishRadio() {
        sendIdentification("end");
        if (report.error) {
            failures++;
            ESP_LOGE(TAG, "TX transmission %u failed: %s", (unsigned)cycles, report.error);
        }
        const TxReport &t = txReport;
        ESP_LOGI(TAG, "TX transmission %u: %u ms spoken, %u frames encoded (%u trimmed), %u packets queued, %u dropped",
                 (unsigned)cycles, (unsigned)report.recordMs, (unsigned)t.chunks, (unsigned)t.trimmed,
                 (unsigned)t.packets, (unsigned)t.dropped);
        ESP_LOGI(TAG, "  per 40 ms frame: encode avg %u max %u us, processing max %u us; capture overflows %u",
                 (unsigned)(t.chunks ? t.encSum / t.chunks : 0), (unsigned)t.encMax, (unsigned)t.dspMax,
                 (unsigned)t.overflows);
        ESP_LOGI(TAG, "  packets waiting before the radio: at most %u; radio task stack left %u of %u bytes",
                 (unsigned)txDepthMax, (unsigned)report.stackFree, (unsigned)RADIO_TASK_STACK);
        release();
        logMemory("after transmission");
    }

    static void finish() {
        if (radioMode) { finishRadio(); return; }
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

    static lv_obj_t *smallButton(int xOffset, int yOffset, lv_event_cb_t callback, lv_obj_t **text) {
        lv_obj_t *b = lv_btn_create(lv_layer_top());
        lv_obj_set_size(b, 48, 32);
        lv_obj_align(b, LV_ALIGN_RIGHT_MID, xOffset, yOffset);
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

        codecButton = smallButton(-4, -56, onCodecButton, &codecLabel);
        lossButton  = smallButton(-4, 56, onLossButton, &lossLabel);
        // Left of MIC: below, it covered the SET button of the dashboard.
        voxButton   = smallButton(-56, 0, onVoxButton, &voxLabel);
        showSettings();
        showVox();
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
        keepVoiceChannel();
        drainTxPackets();
        if (state == FINISHED) finish();
        showState(state);
    }

}

#endif
