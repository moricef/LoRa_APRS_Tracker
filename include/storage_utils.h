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

#ifndef STORAGE_UTILS_H_
#define STORAGE_UTILS_H_

#include <Arduino.h>
#include <cstdio>
#include <vector>
#include <sys/stat.h>
#include <dirent.h>

// Contact structure
struct Contact {
    String callsign;
    String name;
    String comment;
};

// Link statistics structure
struct LinkStats {
    uint32_t rxCount;       // Total frames received
    uint32_t txCount;       // Total frames transmitted
    uint32_t ackCount;      // ACKs received
    int rssiMin;
    int rssiMax;
    int32_t rssiTotal;      // For average calculation
    float snrMin;
    float snrMax;
    float snrTotal;         // For average calculation
};

// Digipeater statistics
struct DigiStats {
    String callsign;
    uint32_t count;         // Times seen in path
};

// Per-station statistics
struct StationStats {
    String callsign;
    uint32_t count;         // Total packets observed (direct + digipeated)
    uint32_t directCount;   // Direct RF receptions only — divisor for the averages
    int lastRssi;
    float lastSnr;
    // RSSI/SNR are OUR local measurements: on a digipeated frame they describe the
    // digi, not the originating station. Only direct receptions are accumulated so
    // the averages stay a true RF-neighbourhood figure.
    int32_t rssiTotal;      // Sum over direct receptions only
    float snrTotal;         // Sum over direct receptions only
    uint32_t lastHeard;     // Unix timestamp
    bool lastIsDirect;
};

// Dashboard Last RX cache (RAM only, max 15, cleared at boot)
struct DashboardRxEntry {
    String callsign;
    String rfTransmitter;
    int rssi;
    float snr;
    uint32_t timestamp;     // millis() when received
    bool isDirect;          // heard directly (green) vs digipeated (orange)
};

// SD card VFS mount point (Arduino SD.h mounts here)
#define SD_MOUNT_POINT "/sd"

namespace STORAGE_Utils {

    void    setup();
    bool    isSDAvailable();
    void    checkSDCard();     // loop: mounts a card put in, unmounts a card pulled out
    uint32_t mountCount();     // changes each time a card is mounted while running

    // Build full VFS path from a logical path
    // "/LoRa_Tracker/foo" → "/sd/LoRa_Tracker/foo"
    String  sdPath(const String& path);

    // Path getters (return full VFS paths)
    String  getRootPath();      // /sd/LoRa_Tracker
    String  getMessagesPath();  // /sd/LoRa_Tracker/Messages
    String  getInboxPath();     // /sd/LoRa_Tracker/Messages/inbox
    String  getOutboxPath();    // /sd/LoRa_Tracker/Messages/outbox
    String  getContactsPath();  // /sd/LoRa_Tracker/Contacts
    String  getMapsPath();      // /sd/LoRa_Tracker/Maps

    // File operations (POSIX C — no Arduino SD.h dependency)
    bool    fileExists(const String& path);
    FILE*   openFile(const String& path, const char* mode);
    bool    removeFile(const String& path);
    bool    sdMkdir(const String& path);

    // Directory listing (SD only)
    std::vector<String> listFiles(const String& dirPath);
    std::vector<String> listDirs(const String& dirPath);

    // Storage info
    String  getStorageType();
    uint64_t getUsedBytes();
    uint64_t getTotalBytes();

    // Contacts management
    std::vector<Contact> loadContacts();
    bool saveContacts(const std::vector<Contact>& contacts);
    bool addContact(const Contact& contact);
    bool removeContact(const String& callsign);
    bool updateContact(const String& callsign, const Contact& newData);
    Contact* findContact(const String& callsign);
    int getContactCount();

    // Raw frames logging
    bool logRawFrame(const String& frame, int rssi, float snr, bool isDirect);
    void updateStationStats(const String& callsign, int rssi, float snr, bool isDirect,
                            const String& rfTransmitter);
    const std::vector<String>& getLastFrames(int count);
    void checkFramesLogRotation();
    void loadFramesFromSD();

    // Link statistics
    void resetStats();
    void updateRxStats(int rssi, float snr);
    void updateTxStats();
    void updateAckStats();
    void updateDigiStats(const String& path);
    LinkStats getStats();
    float getAvgRssi();
    float getAvgSnr();
    const std::vector<DigiStats>& getDigiStats();

    // Per-station statistics
    void updateStationStats(const String& callsign, int rssi, float snr);
    const std::vector<StationStats>& getStationStats();

    // Dashboard Last RX (RAM only, not persisted)
    const std::vector<DashboardRxEntry>& getDashboardLastRx();

    // History for charts (last 50 values)
    const int HISTORY_SIZE = 50;
    const std::vector<int>& getRssiHistory();
    const std::vector<float>& getSnrHistory();

    // Stats persistence (SD card)
    void loadStats();
    bool saveStats();
    void checkStatsSave();

    // Dirty flags for conditional refresh (avoid unnecessary UI updates)
    bool isFramesDirty();
    void clearFramesDirty();
    bool isStatsDirty();
    void clearStatsDirty();

}

#endif
