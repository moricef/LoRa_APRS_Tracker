/* Voice bench: microphone -> PSRAM -> speaker loopback, and a radio voice
 * mode (VOX) that sends Codec2 1600 over LoRa to a second T-Deck.
 *
 * This file is part of LoRa APRS Tracker, GNU General Public License v3 or later.
 *
 * Built only with -D VOICE_LOOPBACK (env ttgo_t_deck_plus_433_voice).
 */

#ifndef VOICE_LOOPBACK_H_
#define VOICE_LOOPBACK_H_

#ifdef VOICE_LOOPBACK

#include <stddef.h>
#include <stdint.h>

namespace VOICE_Loopback {

    // Call from the main loop only: creates the on-screen buttons, does the
    // end-of-cycle work that needs the I2C bus or a CPU frequency change, and
    // hands encoded voice packets to the LoRa transmit queue.
    void loop();

    // Called by the LoRa receive path for a voice packet (3C FF 10 ...).
    // Copies it for the voice receiver; ignored outside the voice mode.
    // deafUs: time from the end-of-RX interrupt to this read, while the radio
    // does not listen (single-shot RX).
    void onRadioFrame(const uint8_t *data, size_t length, float rssi, float snr, float freqErrorHz,
                      uint32_t deafUs);

}

#endif
#endif
