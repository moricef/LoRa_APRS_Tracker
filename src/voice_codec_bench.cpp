/* Voice codec bench: encodes a processed take, drops packets on purpose,
 * decodes it back and measures the codec. Nothing is transmitted.
 *
 * This file is part of LoRa APRS Tracker, GNU General Public License v3 or later.
 */

#ifdef VOICE_LOOPBACK

#include <Arduino.h>
#include <algorithm>
#include <math.h>
#include <esp_heap_caps.h>
#include <esp_timer.h>
#include <opus.h>
#include <codec2.h>
#include "voice_codec_bench.h"

namespace VOICE_Codec {

    static const uint32_t RATE_HIGH    = 16000;                        // microphone and speaker
    static const size_t   PACKET_16K   = RATE_HIGH * PACKET_MS / 1000; // 640 samples
    static const size_t   PACKET_8K    = PACKET_16K / 2;               // 320 samples for Codec2
    static const size_t   MAX_PACKETS  = 96;                           // 3.84 s, more than a take
    static const size_t   MAX_PACKET_BYTES = 256;
    static const int      OPUS_COMPLEXITY  = 5;                        // 0..10, default of the bench

    // Low-pass FIR for 16 kHz <-> 8 kHz (Codec2 runs at 8 kHz): windowed sinc,
    // cutoff 3.4 kHz, Hamming window.
    static const int FIR_TAPS = 31;
    static float fir[FIR_TAPS];
    static bool  firReady = false;

    const char *name(Profile profile) {
        switch (profile) {
            case PCM:         return "PCM (no codec)";
            case OPUS_12K:    return "Opus 12 kbit/s";
            case OPUS_16K:    return "Opus 16 kbit/s";
            case OPUS_12K_C1: return "Opus 12 kbit/s, complexity 1";
            case OPUS_12K_C0: return "Opus 12 kbit/s, complexity 0";
            case CODEC2_3200: return "Codec2 3200 bit/s";
            case CODEC2_1600: return "Codec2 1600 bit/s";
            default:          return "?";
        }
    }

    const char *shortName(Profile profile) {
        switch (profile) {
            case PCM:         return "PCM";
            case OPUS_12K:    return "O12";
            case OPUS_16K:    return "O16";
            case OPUS_12K_C1: return "Oc1";
            case OPUS_12K_C0: return "Oc0";
            case CODEC2_3200: return "C32";
            case CODEC2_1600: return "C16";
            default:          return "?";
        }
    }

    static void buildFir() {
        if (firReady) return;
        const float fc = 3400.0f / RATE_HIGH;    // normalised cutoff
        const int   mid = FIR_TAPS / 2;
        float sum = 0;
        for (int k = 0; k < FIR_TAPS; k++) {
            const int n = k - mid;
            const float sinc = n == 0 ? 2.0f * fc
                                      : sinf(2.0f * static_cast<float>(M_PI) * fc * n) / (static_cast<float>(M_PI) * n);
            const float window = 0.54f - 0.46f * cosf(2.0f * static_cast<float>(M_PI) * k / (FIR_TAPS - 1));
            fir[k] = sinc * window;
            sum += fir[k];
        }
        for (int k = 0; k < FIR_TAPS; k++) fir[k] /= sum;   // unity gain at DC
        firReady = true;
    }

    const float *resampleFir(int &taps) {
        buildFir();
        taps = FIR_TAPS;
        return fir;
    }

    static int16_t clip16(float v) {
        return static_cast<int16_t>(constrain(v, -32768.0f, 32767.0f));
    }

    // 16 kHz -> 8 kHz: filter, keep one sample in two.
    static void downsample(const int16_t *in, size_t inFrames, int16_t *out) {
        for (size_t m = 0; m < inFrames / 2; m++) {
            float acc = 0;
            for (int k = 0; k < FIR_TAPS; k++) {
                const long i = static_cast<long>(2 * m) - k;
                if (i >= 0) acc += fir[k] * in[i];
            }
            out[m] = clip16(acc);
        }
    }

    // 8 kHz -> 16 kHz: insert zeros, filter, gain 2 for the inserted zeros.
    static void upsample(const int16_t *in, size_t inFrames, int16_t *out) {
        for (size_t n = 0; n < inFrames * 2; n++) {
            float acc = 0;
            for (int k = (n & 1); k < FIR_TAPS; k += 2) {
                const long i = static_cast<long>(n) - k;
                if (i >= 0) acc += fir[k] * in[i / 2];
            }
            out[n] = clip16(2.0f * acc);
        }
    }

    static void percentiles(uint32_t *values, size_t count, uint32_t &median, uint32_t &p95, uint32_t &maximum) {
        if (count == 0) { median = p95 = maximum = 0; return; }
        std::sort(values, values + count);
        median  = values[count / 2];
        p95     = values[std::min(count - 1, (count * 95) / 100)];
        maximum = values[count - 1];
    }

    static bool dropped(size_t packet, size_t packets, unsigned lossBurst) {
        const size_t first = packets / 2;
        return packet >= first && packet < first + lossBurst;
    }

    static size_t runOpus(int bitrate, int complexity, unsigned lossBurst, const int16_t *in, size_t packets,
                          int16_t *out, Stats &stats, uint32_t *enc, uint32_t *dec) {
        int err = 0;
        OpusEncoder *encoder = opus_encoder_create(RATE_HIGH, 1, OPUS_APPLICATION_VOIP, &err);
        if (!encoder || err != OPUS_OK) { stats.error = "opus encoder"; return 0; }
        OpusDecoder *decoder = opus_decoder_create(RATE_HIGH, 1, &err);
        if (!decoder || err != OPUS_OK) { opus_encoder_destroy(encoder); stats.error = "opus decoder"; return 0; }
        opus_encoder_ctl(encoder, OPUS_SET_BITRATE(bitrate));
        opus_encoder_ctl(encoder, OPUS_SET_VBR(0));                    // constant bit rate
        opus_encoder_ctl(encoder, OPUS_SET_SIGNAL(OPUS_SIGNAL_VOICE));
        opus_encoder_ctl(encoder, OPUS_SET_COMPLEXITY(complexity));

        unsigned char bytes[MAX_PACKET_BYTES];
        size_t written = 0;
        for (size_t p = 0; p < packets; p++) {
            int64_t t = esp_timer_get_time();
            const int n = opus_encode(encoder, in + p * PACKET_16K, PACKET_16K, bytes, sizeof(bytes));
            enc[p] = esp_timer_get_time() - t;
            if (n < 0) { stats.error = "opus encode"; break; }
            stats.bytesMin = std::min(stats.bytesMin, static_cast<size_t>(n));
            stats.bytesMax = std::max(stats.bytesMax, static_cast<size_t>(n));

            const bool lost = dropped(p, packets, lossBurst);
            if (lost) stats.lost++;
            t = esp_timer_get_time();
            // A lost packet is concealed by the decoder (packet loss concealment).
            const int got = lost ? opus_decode(decoder, nullptr, 0, out + written, PACKET_16K, 0)
                                 : opus_decode(decoder, bytes, n, out + written, PACKET_16K, 0);
            dec[p] = esp_timer_get_time() - t;
            if (got < 0) { stats.error = "opus decode"; break; }
            written += got;
            stats.packets++;
        }
        opus_decoder_destroy(decoder);
        opus_encoder_destroy(encoder);
        return written;
    }

    static size_t runCodec2(int mode, unsigned lossBurst, const int16_t *in, size_t packets,
                            int16_t *out, Stats &stats, uint32_t *enc, uint32_t *dec) {
        struct CODEC2 *c2 = codec2_create(mode);
        if (!c2) { stats.error = "codec2 create"; return 0; }
        const size_t spf = codec2_samples_per_frame(c2);      // at 8 kHz
        const size_t bpf = codec2_bytes_per_frame(c2);
        const size_t framesPerPacket = PACKET_8K / spf;
        if (framesPerPacket == 0 || bpf * framesPerPacket > MAX_PACKET_BYTES) {
            codec2_destroy(c2);
            stats.error = "codec2 frame size";
            return 0;
        }

        int16_t *low = static_cast<int16_t *>(heap_caps_malloc(packets * PACKET_8K * 2 * sizeof(int16_t), MALLOC_CAP_SPIRAM));
        if (!low) { codec2_destroy(c2); stats.error = "codec2 buffer"; return 0; }
        int16_t *lowIn  = low;
        int16_t *lowOut = low + packets * PACKET_8K;
        downsample(in, packets * PACKET_16K, lowIn);

        unsigned char bytes[MAX_PACKET_BYTES];
        for (size_t p = 0; p < packets; p++) {
            int64_t t = esp_timer_get_time();
            for (size_t f = 0; f < framesPerPacket; f++) {
                codec2_encode(c2, bytes + f * bpf, lowIn + p * PACKET_8K + f * spf);
            }
            enc[p] = esp_timer_get_time() - t;
            stats.bytesMin = std::min(stats.bytesMin, bpf * framesPerPacket);
            stats.bytesMax = std::max(stats.bytesMax, bpf * framesPerPacket);

            const bool lost = dropped(p, packets, lossBurst);
            if (lost) stats.lost++;
            t = esp_timer_get_time();
            if (lost) {
                // Codec2 has no concealment: a lost packet is silence.
                memset(lowOut + p * PACKET_8K, 0, PACKET_8K * sizeof(int16_t));
            } else {
                for (size_t f = 0; f < framesPerPacket; f++) {
                    codec2_decode(c2, lowOut + p * PACKET_8K + f * spf, bytes + f * bpf);
                }
            }
            dec[p] = esp_timer_get_time() - t;
            stats.packets++;
        }
        upsample(lowOut, packets * PACKET_8K, out);
        heap_caps_free(low);
        codec2_destroy(c2);
        return packets * PACKET_16K;
    }

    size_t run(Profile profile, unsigned lossBurst, const int16_t *in, size_t frames,
               int16_t *out, Stats &stats) {
        stats = {};
        stats.bytesMin = SIZE_MAX;
        const size_t packets = std::min(frames / PACKET_16K, MAX_PACKETS);
        if (packets == 0) { stats.error = "take too short"; return 0; }
        buildFir();

        uint32_t enc[MAX_PACKETS], dec[MAX_PACKETS];
        size_t written = 0;
        const int64_t start = esp_timer_get_time();
        switch (profile) {
            case OPUS_12K:    written = runOpus(12000, OPUS_COMPLEXITY, lossBurst, in, packets, out, stats, enc, dec); break;
            case OPUS_16K:    written = runOpus(16000, OPUS_COMPLEXITY, lossBurst, in, packets, out, stats, enc, dec); break;
            case OPUS_12K_C1: written = runOpus(12000, 1, lossBurst, in, packets, out, stats, enc, dec); break;
            case OPUS_12K_C0: written = runOpus(12000, 0, lossBurst, in, packets, out, stats, enc, dec); break;
            case CODEC2_3200: written = runCodec2(CODEC2_MODE_3200, lossBurst, in, packets, out, stats, enc, dec); break;
            case CODEC2_1600: written = runCodec2(CODEC2_MODE_1600, lossBurst, in, packets, out, stats, enc, dec); break;
            default:          stats.error = "no codec"; return 0;
        }
        stats.totalMs = (esp_timer_get_time() - start) / 1000;
        if (stats.bytesMin == SIZE_MAX) stats.bytesMin = 0;
        percentiles(enc, stats.packets, stats.encMedian, stats.encP95, stats.encMax);
        percentiles(dec, stats.packets, stats.decMedian, stats.decP95, stats.decMax);
        return written;
    }

}

#endif
