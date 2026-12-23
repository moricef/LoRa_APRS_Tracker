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

#ifndef NOTIFICATION_UTILS_H_
#define NOTIFICATION_UTILS_H_

#include <Arduino.h>

namespace NOTIFICATION_Utils {

    void playTone(int frequency, uint8_t duration);

    #ifdef VOICE_LOOPBACK
    // Lends the speaker to voice. Reserve and release from the main loop, where
    // all beeps are played: beeps are skipped in between. Open, write and close
    // from the audio task; close restores the beep rate and returns underflows.
    void        speakerReserve();
    void        speakerRelease();
    bool        speakerOpen(uint32_t rate);
    bool        speakerWrite(const int16_t *samples, size_t count, uint32_t timeoutMs);
    uint32_t    speakerClose();
    #endif

    void beaconTxBeep();
    void messageBeep();
    void stationHeardBeep();
    void shutDownBeep();
    void lowBatteryBeep();
    void start();

}

#endif