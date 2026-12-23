/* Copyright (C) 2026 Fabrice - F4MLV
 *
 * This file is part of LoRa APRS Tracker.
 *
 * LoRa APRS Tracker is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 */

#ifndef RX_FRAME_UTILS_H_
#define RX_FRAME_UTILS_H_

#include <Arduino.h>

// Header analysis of a received APRS frame, without any hardware access, so
// that it can be tested on the host. The main loop uses it for the station
// statistics, the digipeater statistics and the dashboard "last RX" list.
namespace RxFrameUtils {

    struct ParsedRxFrame {
        bool   hasPath       = false;  // both '>' and ':' were found
        String path;                   // text between '>' and ':' (when hasPath)
        bool   isDirect      = true;   // no '*' in the path
        bool   hasSender     = false;  // '>' found after at least one character
        String sender;                 // text before the first '>' (when hasSender)
        String rfTransmitter;          // station heard on RF (when hasSender)
    };

    // rawFrame is the received text without the 3-byte LoRa APRS header.
    inline ParsedRxFrame parse(const String& rawFrame) {
        ParsedRxFrame out;
        const int pathStart = rawFrame.indexOf('>');
        const int pathEnd   = rawFrame.indexOf(':');

        if (pathStart != -1 && pathEnd != -1) {
            out.hasPath = true;
            out.path = rawFrame.substring(pathStart + 1, pathEnd);
            if (out.path.indexOf('*') != -1) {
                out.isDirect = false;

                // The last path component marked as repeated is the station
                // whose RF transmission was received directly.
                int segmentStart = 0;
                while (segmentStart < (int)out.path.length()) {
                    int segmentEnd = out.path.indexOf(',', segmentStart);
                    if (segmentEnd == -1) segmentEnd = out.path.length();
                    String segment = out.path.substring(segmentStart, segmentEnd);
                    if (segment.endsWith("*")) {
                        segment.remove(segment.length() - 1);
                        // WIDEn-N and TRACEn-N are routing aliases, not station
                        // callsigns. Keep the last explicit repeated callsign.
                        if (!segment.startsWith("WIDE") &&
                            !segment.startsWith("TRACE")) {
                            out.rfTransmitter = segment;
                        }
                    }
                    segmentStart = segmentEnd + 1;
                }
            }
        }

        if (pathStart > 0) {
            out.hasSender = true;
            out.sender = rawFrame.substring(0, pathStart);
            if (out.rfTransmitter.isEmpty()) {
                out.rfTransmitter = out.isDirect ? out.sender : String("?");
            }
        }
        return out;
    }

} // namespace RxFrameUtils

#endif // RX_FRAME_UTILS_H_
