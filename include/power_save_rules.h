/* Copyright (C) 2026 Fabrice Morel - F4MLV
 *
 * This file is part of LoRa APRS Tracker.
 *
 * LoRa APRS Tracker is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 */

#ifndef POWER_SAVE_RULES_H_
#define POWER_SAVE_RULES_H_

#include "power_save.h"

// Choice of the cause that keeps the main loop awake, from a snapshot of the
// device state, without hardware access so that it can be tested on the host.
namespace POWER_Save {

    struct BlockerInputs {
        bool enabled            = true;
        bool hasLvglUi          = true;   // boards without LVGL never throttle
        bool screenDimmed       = false;
        bool bleClientConnected = false;
        bool wifiUserDisabled   = true;
        bool wifiConnected      = false;
        bool bluetoothActive    = false;
        bool bleSleeping        = false;
        bool externallyPowered  = false;
        bool txPending          = false;  // LoRa frame queued or on air
    };

    // BLK_COUNT when nothing blocks (the loop may be slowed down), otherwise
    // the first cause found, in the order of the Blocker enum.
    inline Blocker decideBlocker(const BlockerInputs& in) {
        if (!in.enabled)                                return BLK_DISABLED;
        // Boards without the LVGL UI (OLED): the saver was not validated on
        // the hardware, the loop keeps its original rate.
        if (!in.hasLvglUi)                              return BLK_DISABLED;
        if (!in.screenDimmed)                           return BLK_SCREEN_ON;
        if (in.bleClientConnected)                      return BLK_BLE_CLIENT;
        if (!in.wifiUserDisabled || in.wifiConnected)   return BLK_WIFI_ON;
        if (in.bluetoothActive && !in.bleSleeping)      return BLK_BLE_ON;
        if (in.externallyPowered)                       return BLK_EXTERNAL_POWER;
        // A queued or on-air frame keeps the loop fast so that the end of
        // transmission (DIO1), the PTT deadlines and a second frame are
        // handled without the 50 ms pause.
        if (in.txPending)                               return BLK_TX;
        // Reception needs no condition: it is interrupt driven (DIO1 ->
        // setFlag), the frame waits in the SX1262 FIFO and a 50 ms delay does
        // not lose it. operationDone means "something to read", not "radio
        // busy": testing it here blocked the slowdown from the first frame on.
        return BLK_COUNT;
    }

}

#endif // POWER_SAVE_RULES_H_
