/* Voice loopback bench: microphone -> PSRAM -> speaker. Nothing is transmitted.
 *
 * This file is part of LoRa APRS Tracker, GNU General Public License v3 or later.
 *
 * Built only with -D VOICE_LOOPBACK (env ttgo_t_deck_plus_433_voice).
 */

#ifndef VOICE_LOOPBACK_H_
#define VOICE_LOOPBACK_H_

#ifdef VOICE_LOOPBACK

namespace VOICE_Loopback {

    // Call from the main loop only: creates the on-screen button, then does the
    // end-of-cycle work that needs the I2C bus or a CPU frequency change.
    void loop();

}

#endif
#endif
