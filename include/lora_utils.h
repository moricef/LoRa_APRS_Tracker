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

#ifndef LORA_UTILS_H_
#define LORA_UTILS_H_

#include <Arduino.h>
#include <vector>

struct ReceivedLoRaPacket {
    String  text;
    uint8_t frameType = 1;
    std::vector<uint8_t> lacfFrame;
    int     rssi;
    float   snr;
    int     freqError;
};

struct DataRateConfig {
    int dataRate;
    int spreadingFactor;
    int codingRate4;
    long signalBandwidth;
};

// Flags externes pour les changements de configuration pendants
extern bool pendingFrequencyChange;
extern int pendingLoraIndex;
extern bool pendingDataRateChange;
extern int pendingDataRate;

namespace LoRa_Utils {

    void setFlag();
    void requestFrequencyChange(int newLoraIndex);
    void requestDataRateChange(int newDataRate);
    void processPendingChanges();
    int calculateDataRate(int sf, int cr, int bw);
    void changeFreq();
    void applyLoraConfig();
    void changeDataRate();
    void setDataRate(int dataRate);
    DataRateConfig getDataRateConfig(int dataRate);
    int getNextDataRate(int currentDataRate);
    void setup();
    // Producers and serviceTx run in loop(). Payloads are copied before return.
    bool sendNewPacket(const String& newPacket, bool beacon = false,
                       void (*onFinished)() = nullptr, uint32_t gapMs = 0);
    void serviceTx();
    bool txPending();
    size_t txAvailable();
    void repeatPacket(const String& newPacket, const ReceivedLoRaPacket& received, const String& call, uint32_t delayMs);
    void wakeRadio();
    ReceivedLoRaPacket receiveFromSleep();
    ReceivedLoRaPacket receivePacket();
    void sleepRadio();

    // Voice channel (VOICE_LOOPBACK builds): the radio leaves the APRS profile
    // for the given frequency, SF, bandwidth and CR, at the profile's power.
    // Refused (false) while a frame is queued. Off restores the APRS profile.
    bool setVoiceChannel(bool on, long frequency = 0, int spreadingFactor = 0,
                         long bandwidth = 0, int codingRate4 = 0);
    bool voiceChannel();
    // Queues a binary frame as is (voice packets). False when the queue is full.
    bool sendRaw(const std::vector<uint8_t>& frame);

}

#endif