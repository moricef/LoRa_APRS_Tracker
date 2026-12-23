/* Copyright (C) 2026 Fabrice - F4MLV
 *
 * This file is part of LoRa APRS Tracker.
 *
 * LoRa APRS Tracker is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 */

#ifndef DIGI_UTILS_H_
#define DIGI_UTILS_H_

#include <Arduino.h>

// Checks of the repeater mode (main loop), without any hardware access.
namespace DigiUtils {

    // True when the alias already appears in used form ("ALIAS*") in the
    // header of the received text (everything before the first ':', or the
    // whole text when there is none). APRSPacketLib replaces the alias
    // globally, so a header carrying both the used and the free form would be
    // rewritten twice, emitting an invalid "CALL**" path: such frames must
    // not be repeated.
    inline bool aliasAlreadyUsed(const String& packetText, const String& alias) {
        const int colon = packetText.indexOf(':');
        const String header = (colon > 0) ? packetText.substring(0, colon) : packetText;
        return header.indexOf((alias + "*").c_str()) != -1;
    }

} // namespace DigiUtils

#endif // DIGI_UTILS_H_
