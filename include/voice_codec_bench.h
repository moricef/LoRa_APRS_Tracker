/* Voice codec bench: encodes a processed take, drops packets on purpose,
 * decodes it back and measures the codec. Nothing is transmitted.
 *
 * This file is part of LoRa APRS Tracker, GNU General Public License v3 or later.
 *
 * Built only with -D VOICE_LOOPBACK (env ttgo_t_deck_plus_433_voice).
 */

#ifndef VOICE_CODEC_BENCH_H_
#define VOICE_CODEC_BENCH_H_

#ifdef VOICE_LOOPBACK

#include <stddef.h>
#include <stdint.h>

namespace VOICE_Codec {

    // Opus runs at encoder complexity 5 unless the profile says otherwise.
    enum Profile : uint8_t { PCM = 0, OPUS_12K, OPUS_16K, OPUS_12K_C1, OPUS_12K_C0,
                             CODEC2_3200, CODEC2_1600, PROFILE_COUNT };

    // Every profile sends one packet per PACKET_MS of speech.
    static const uint32_t PACKET_MS = 40;

    const char *name(Profile profile);        // long name, for the log
    const char *shortName(Profile profile);   // fits a small button

    struct Stats {
        const char *error;        // nullptr when the run went through
        size_t   packets;         // packets encoded
        size_t   lost;            // packets dropped on purpose
        size_t   bytesMin, bytesMax;
        uint32_t encMedian, encP95, encMax;   // microseconds per packet
        uint32_t decMedian, decP95, decMax;
        uint32_t totalMs;         // whole take through the codec, resampling included
    };

    // Low-pass FIR (cutoff 3.4 kHz at 16 kHz) used for 16 kHz <-> 8 kHz,
    // shared with the radio voice mode.
    const float *resampleFir(int &taps);

    // in: processed mono speech at 16 kHz. out: decoded speech at 16 kHz,
    // room for frames samples. lossBurst consecutive packets are dropped in
    // the middle of the take. Returns the number of samples written to out.
    // Needs a large stack: Opus allocates its work buffers there.
    size_t run(Profile profile, unsigned lossBurst, const int16_t *in, size_t frames,
               int16_t *out, Stats &stats);

}

#endif
#endif
