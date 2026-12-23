/* Copyright (C) 2026 Fabrice - F4MLV
 *
 * This file is part of LoRa APRS Tracker.
 *
 * LoRa APRS Tracker is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 */

#ifndef DASHBOARD_RX_LINE_H_
#define DASHBOARD_RX_LINE_H_

#include <Arduino.h>
#include <cstdio>

// One line of the dashboard "last RX" list, built for an LVGL label with
// recolouring enabled ("#RRGGBB text#"). Kept free of LVGL so that it can be
// tested on the host.
namespace DashboardRxLine {

    // A received callsign is raw frame text. A '#' would close the colour tag
    // early and bytes outside printable ASCII are not in the font: both are
    // shown as '?' so that one bad frame cannot break the line or the list.
    inline String safeField(const String& field) {
        String out;
        for (int i = 0; i < (int)field.length(); i++) {
            const char c = field[i];
            out += (c > ' ' && c <= '~' && c != '#') ? c : '?';
        }
        return out;
    }

    // Direct = green, digipeated = orange, as in the Frames tab
    // (LV_PALETTE_GREEN 0x4CAF50 / LV_PALETTE_ORANGE 0xFF9800).
    inline String format(bool isDirect, const String& callsign, int rssi, float snr,
                         const String& rfTransmitter) {
        char line[128];
        snprintf(line, sizeof(line), "\n#%s %-9.9s %4d   %3.0f   %-9.9s#",
                 isDirect ? "4CAF50" : "FF9800",
                 safeField(callsign).c_str(), rssi, snr,
                 safeField(rfTransmitter).c_str());
        return String(line);
    }

} // namespace DashboardRxLine

#endif // DASHBOARD_RX_LINE_H_
