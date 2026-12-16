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

/*___________________________________________________________________

██╗      ██████╗ ██████╗  █████╗      █████╗ ██████╗ ██████╗ ███████╗
██║     ██╔═══██╗██╔══██╗██╔══██╗    ██╔══██╗██╔══██╗██╔══██╗██╔════╝
██║     ██║   ██║██████╔╝███████║    ███████║██████╔╝██████╔╝███████╗
██║     ██║   ██║██╔══██╗██╔══██║    ██╔══██║██╔═══╝ ██╔══██╗╚════██║
███████╗╚██████╔╝██║  ██║██║  ██║    ██║  ██║██║     ██║  ██║███████║
╚══════╝ ╚═════╝ ╚═╝  ╚═╝╚═╝  ╚═╝    ╚═╝  ╚═╝╚═╝     ╚═╝  ╚═╝╚══════╝

      ████████╗██████╗  █████╗  ██████╗██╗  ██╗███████╗██████╗
      ╚══██╔══╝██╔══██╗██╔══██╗██╔════╝██║ ██╔╝██╔════╝██╔══██╗
         ██║   ██████╔╝███████║██║     █████╔╝ █████╗  ██████╔╝
         ██║   ██╔══██╗██╔══██║██║     ██╔═██╗ ██╔══╝  ██╔══██╗
         ██║   ██║  ██║██║  ██║╚██████╗██║  ██╗███████╗██║  ██║
         ╚═╝   ╚═╝  ╚═╝╚═╝  ╚═╝ ╚═════╝╚═╝  ╚═╝╚══════╝╚═╝  ╚═╝

                       Ricardo Guzman - CA2RXU 
          https://github.com/richonguzman/LoRa_APRS_Tracker
             (donations : http://paypal.me/richonguzman)
____________________________________________________________________*/

#ifdef UNIT_TEST
#include "mock_esp_log.h"
#else
#include <esp_log.h>
#endif
static const char *TAG = "Main";

#include <BluetoothSerial.h>
#include <APRSPacketLib.h>
#include <esp_task_wdt.h>
#include <NMEAGPS.h>
#include <Arduino.h>
#include "smartbeacon_utils.h"
#include "bluetooth_utils.h"
#include "keyboard_utils.h"
#include "joystick_utils.h"
#include "sd_logger.h"
#include "configuration.h"
#include "battery_utils.h"
#include "power_save.h"
#include "station_utils.h"
#include "board_pinout.h"
#include "button_utils.h"
#include "power_utils.h"
#include "sleep_utils.h"
#include "menu_utils.h"
#include "lora_utils.h"
#include "wifi_utils.h"
#include "storage_utils.h"
#include "msg_utils.h"
#include "gps_utils.h"
#include "aprs_is_utils.h"
#include "web_utils.h"
#include "ble_utils.h"
#include "wx_utils.h"
#include "display.h"
#include "utils.h"
#ifdef HAS_TOUCHSCREEN
#include "touch_utils.h"
#endif
#ifdef USE_LVGL_UI
#include "lvgl_ui.h"
#include "trace_sd.h"
#include "ui_map_manager.h"
#endif


// Historical upstream CA2RXU firmware date restored from this fork's commits.
// Keep fixed: do not update it when bumping this fork/LVGL UI versions.
String      versionDate             = "2026-01-12";
String      versionNumber           = "2.4.1";
Configuration                       Config;
HardwareSerial                      gpsSerial(1);
NMEAGPS                             nmeaGPS;
gps_fix                             gpsFix;
#ifdef HAS_BT_CLASSIC
    BluetoothSerial                 SerialBT;
#endif

uint8_t     myBeaconsIndex          = 0;
int         myBeaconsSize           = Config.beacons.size();
Beacon      *currentBeacon          = &Config.beacons[myBeaconsIndex];

// Expose variables to UIMapManager namespace
#ifdef USE_LVGL_UI
namespace UIMapManager {
    Configuration& Config = ::Config;
    uint8_t& myBeaconsIndex = ::myBeaconsIndex;
}
#endif

uint8_t     loraIndex               = 0;
int         loraIndexSize           = Config.loraTypes.size();
LoraType    *currentLoRaType        = &Config.loraTypes[loraIndex];

int         menuDisplay             = 100;
uint32_t    menuTime                = millis();

bool        statusUpdate            = true;
bool        displayEcoMode          = Config.display.ecoMode;
bool        displayState            = true;
uint32_t    displayTime             = millis();
uint32_t    refreshDisplayTime      = millis();

bool        sendUpdate              = true;

bool        bluetoothActive         = Config.bluetooth.active;
bool        bluetoothConnected      = false;

uint32_t    lastTx                  = 0.0;
uint32_t    txInterval              = 60000L;
uint32_t    lastTxTime              = 0;
double      lastTxLat               = 0.0;
double      lastTxLng               = 0.0;
double      lastTxDistance          = 0.0;

bool        flashlight              = false;
bool        digipeaterActive        = false;
bool        sosActive               = false;

bool        smartBeaconActive       = true;

uint32_t    lastGPSTime             = 0;

APRSPacket                          lastReceivedPacket;

//#define DEBUG

extern bool gpsIsActive;

void setup() {
    Serial.begin(115200);
    #if ARDUINO_USB_CDC_ON_BOOT && ARDUINO_USB_MODE
    // Native USB (HWCDC): when the PC is plugged in but does not empty the
    // buffer (seen after a replug without a terminal), each write waited up to
    // 100 ms, again and again, and the main loop stalled (keyboard, touch).
    // 0 = never wait: what does not fit is dropped.
    Serial.setTxTimeoutMs(0);
    #endif

    // Silence GPIO 14 warning spam: Arduino Core 3 warns on every digitalRead()
    // of an unconfigured pin, and checkFlashlight() reads pin 14 in each loop.
    pinMode(14, INPUT);

    // Boost CPU to 240MHz for fast init
    setCpuFrequencyMhz(240);
    ESP_LOGI(TAG, "CPU frequency: %d MHz", getCpuFrequencyMhz());

    // Turn off backlight immediately to avoid garbage display during init
    #if defined(USE_LVGL_UI) && defined(BOARD_BL_PIN)
        pinMode(BOARD_BL_PIN, OUTPUT);
        digitalWrite(BOARD_BL_PIN, LOW);
    #endif

    // CrowPanel: IO2 is shared between TFT RST and LoRa RST.
    // Reset SX1262 NOW (before TFT init) so RadioLib doesn't need to pulse IO2 later.
    #if defined(CROWPANEL_ADVANCE_35)
        pinMode(RADIO_RST_PIN, OUTPUT);
        digitalWrite(RADIO_RST_PIN, LOW);
        delay(10);
        digitalWrite(RADIO_RST_PIN, HIGH);
        delay(20);
        ESP_LOGI(TAG, "SX1262 pre-reset done on IO%d", RADIO_RST_PIN);
    #endif

    POWER_Utils::setup();
    #ifndef USE_LVGL_UI
        displaySetup();  // Skip for LVGL - it does its own TFT init
    #endif

    STATION_Utils::nearStationInit();
    STATION_Utils::mapStationsInit();
    #ifdef USE_LVGL_UI
        LVGL_UI::showSplashScreen(loraIndex, versionDate.c_str());
        LVGL_UI::showInitScreen();
    #else
        startupScreen(loraIndex, versionDate);
    #endif

    // Storage + Config after TFT init: SD uses the same SPI bus as display
    #ifdef USE_LVGL_UI
        LVGL_UI::updateInitStatus("Storage...");
    #endif
    STORAGE_Utils::setup();        // Formats LittleFS on first boot
    Config.init();                 // Now LittleFS is ready, load or create config

    STATION_Utils::loadIndex(0);    // callsign index
    STATION_Utils::loadIndex(1);    // LoRa profile index
    myBeaconsSize = Config.beacons.size();
    if (myBeaconsIndex >= myBeaconsSize) {
        ESP_LOGW(TAG, "Saved callsign profile index %d is invalid, using profile 0", myBeaconsIndex);
        myBeaconsIndex = 0;
        STATION_Utils::saveIndex(0, myBeaconsIndex);
    }
    currentBeacon = &Config.beacons[myBeaconsIndex];

    loraIndexSize = Config.loraTypes.size();
    if (loraIndex >= loraIndexSize) {
        ESP_LOGW(TAG, "Saved LoRa profile index %d is invalid, using profile 0", loraIndex);
        loraIndex = 0;
        STATION_Utils::saveIndex(1, loraIndex);
    }
    POWER_Utils::externalPinSetup();  // After Config.init — needs valid GPIO pins
    STORAGE_Utils::loadStats();

    // WiFi/BLE: no auto-start at boot — manual activation only via Settings
    // (first boot web-conf handled after LVGL init via needsWebConfig())
    WIFI_Utils::setup();
    MSG_Utils::loadNumMessages();

    // Initialize SD logger for debugging reboots
    SD_Logger::init();
    SD_Logger::logBootInfo();

    #ifdef USE_LVGL_UI
        // Trace persistence: open dir + guard. Session clear is deferred until
        // GPS has a valid date (see trace_sd.cpp appendPoint).
        TraceSD::init();
    #endif

    #ifdef USE_LVGL_UI
        LVGL_UI::updateInitStatus("GPS...");
    #endif
    GPS_Utils::setup();

    #ifdef USE_LVGL_UI
        LVGL_UI::updateInitStatus("LoRa...");
    #endif
    currentLoRaType = &Config.loraTypes[loraIndex];
    LoRa_Utils::setup();
    // CrowPanel: ensure IO2 (shared TFT RST / LoRa NRESET) stays HIGH after LoRa init
    #if defined(CROWPANEL_ADVANCE_35)
        pinMode(RADIO_RST_PIN, OUTPUT);
        digitalWrite(RADIO_RST_PIN, HIGH);
        ESP_LOGD(TAG, "IO2 forced HIGH after LoRa init");
    #endif
    #ifdef USE_LVGL_UI
        LVGL_UI::updateInitStatus("I2C scan...");
    #endif
    #if !defined(CROWPANEL_ADVANCE_35)
    Utils::i2cScannerForPeripherals();  // GT911 on CrowPanel crashes on I2C scan
    #endif
    #ifdef USE_LVGL_UI
        LVGL_UI::updateInitStatus("WX...");
    #endif
    WX_Utils::setup();

    #ifdef BUTTON_PIN
        BUTTON_Utils::setup();
    #endif
    #ifdef HAS_JOYSTICK
        JOYSTICK_Utils::setup();
    #endif
    #ifdef USE_LVGL_UI
        LVGL_UI::updateInitStatus("Keyboard...");
    #endif
    KEYBOARD_Utils::setup();
    #ifdef HAS_TOUCHSCREEN
        #ifndef USE_LVGL_UI
            TOUCH_Utils::setup();  // Only use old touch when LVGL not active
        #endif
    #endif

    #ifdef USE_LVGL_UI
        LVGL_UI::updateInitStatus("Ready!");
        delay(500);
        LVGL_UI::setup();  // LVGL handles its own touch - also cleans up init screens

        // Check if first boot web-conf needed (NOCALL or no WiFi configured)
        if (WIFI_Utils::needsWebConfig()) {
            LVGL_UI::showBootWebConfig();  // Blocking - never returns, reboots after config
        }
    #endif

    BATTERY_Utils::initBatteryGauge();

    ESP_LOGD(TAG, "Smart Beacon is: %s", Utils::getSmartBeaconState());

    // Memory stats
    #ifdef BOARD_HAS_PSRAM
        ESP_LOGI(TAG, "PSRAM: %u KB total, %u KB free", ESP.getPsramSize()/1024, ESP.getFreePsram()/1024);
    #endif
    ESP_LOGI(TAG, "Heap: %u KB total, %u KB free", ESP.getHeapSize()/1024, ESP.getFreeHeap()/1024);

    // Arduino Core 3 initializes TWDT before setup().
    esp_task_wdt_config_t wdtConfig = {
        .timeout_ms = 30000,
        .idle_core_mask = 0,   // tasks subscribe themselves (loopTask, MapRender)
        .trigger_panic = true
    };
    esp_task_wdt_reconfigure(&wdtConfig);
    esp_err_t wdtResult = esp_task_wdt_add(NULL);
    ESP_LOGI(TAG, "Watchdog reconfigured (30s), add=%s", esp_err_to_name(wdtResult));

    ESP_LOGI(TAG, "Setup Done!");

    // Lower CPU frequency for power saving in normal operation
    // Map screen will boost back to 240MHz when needed
    POWER_Utils::lowerCpuFrequency();

    menuDisplay = 0;
}

void loop() {
    // Consume a pending RX before switching the radio to TX. While transmitting
    // receivePacket leaves the shared DIO event for serviceTx.
    ReceivedLoRaPacket packet = LoRa_Utils::receivePacket();
    LoRa_Utils::serviceTx();
    if (POWER_Utils::serviceShutdown()) {
        // No new producers while draining the queue for shutdown/reboot.
        if (gpsIsActive) GPS_Utils::getData();
        #ifdef USE_LVGL_UI
            LVGL_UI::loop();
        #endif
        esp_task_wdt_reset();
        yield();
        return;
    }
    currentBeacon = &Config.beacons[myBeaconsIndex];
    if (statusUpdate) {
        if (APRSPacketLib::checkNocall(currentBeacon->callsign)) {
            ESP_LOGE(TAG, "Change your callsigns in WebConfig");
            displayShow("ERROR", "Callsigns = NOCALL!", "---> change it !!!", 2000);
            KEYBOARD_Utils::rightArrow();
            currentBeacon = &Config.beacons[myBeaconsIndex];
        }
    }

    SMARTBEACON_Utils::checkSettings(currentBeacon->smartBeaconSetting);
    SMARTBEACON_Utils::checkState();

    BATTERY_Utils::monitor();
    #ifndef USE_LVGL_UI
        Utils::checkDisplayEcoMode();
    #endif
    WIFI_Utils::checkWiFi();
    APRS_IS_Utils::checkConnection();

    #ifdef BUTTON_PIN
        BUTTON_Utils::loop();
    #endif
    KEYBOARD_Utils::read();
    #ifdef HAS_JOYSTICK
        JOYSTICK_Utils::loop();
    #endif
    #ifdef HAS_TOUCHSCREEN
        #ifndef USE_LVGL_UI
            TOUCH_Utils::loop();
        #endif
    #endif

    // Process pending LoRa configuration changes (from ISR)
    if (packet.text.isEmpty()) LoRa_Utils::processPendingChanges();

    if (!LoRa_Utils::txPending()) {
        static bool busyLogged = false;
        int b = digitalRead(RADIO_BUSY_PIN);
        if (b == 1 && !busyLogged) {
            ESP_LOGW(TAG, "BUSY went HIGH at %lu ms, RST(IO2)=%d", millis(), digitalRead(RADIO_RST_PIN));
            busyLogged = true;
        }
    }

    // Log raw frame and update stats (if packet received)
    if (!packet.text.isEmpty()) {
        String rawFrame = packet.text.substring(3);
        
        // --- 1. Extract path and detect Direct/Digi ---
        int pathStart = rawFrame.indexOf('>');
        int pathEnd = rawFrame.indexOf(':');
        bool isDirect = true; // Direct by default
        String rfTransmitter;

        if (pathStart != -1 && pathEnd != -1) {
            String path = rawFrame.substring(pathStart + 1, pathEnd);
            if (path.indexOf('*') != -1) {
                isDirect = false; // Asterisk found = Relayed

                // The last path component marked as repeated is the station
                // whose RF transmission was received directly.
                int segmentStart = 0;
                while (segmentStart < (int)path.length()) {
                    int segmentEnd = path.indexOf(',', segmentStart);
                    if (segmentEnd == -1) segmentEnd = path.length();
                    String segment = path.substring(segmentStart, segmentEnd);
                    if (segment.endsWith("*")) {
                        segment.remove(segment.length() - 1);
                        // WIDEn-N and TRACEn-N are routing aliases, not station
                        // callsigns. Keep the last explicit repeated callsign.
                        if (!segment.startsWith("WIDE") &&
                            !segment.startsWith("TRACE")) {
                            rfTransmitter = segment;
                        }
                    }
                    segmentStart = segmentEnd + 1;
                }
            }
            // Update digi stats (original code)
            STORAGE_Utils::updateDigiStats(path);
        }

        // --- 2. Frame recording ---
        STORAGE_Utils::logRawFrame(rawFrame, packet.rssi, packet.snr, isDirect);
        STORAGE_Utils::updateRxStats(packet.rssi, packet.snr);

        // --- 3. Per-station stats (Sender) ---
        String sender;
        if (pathStart > 0) {
            sender = rawFrame.substring(0, pathStart);
            if (rfTransmitter.isEmpty()) {
                rfTransmitter = isDirect ? sender : "?";
            }
            STORAGE_Utils::updateStationStats(sender, packet.rssi, packet.snr,
                                              isDirect, rfTransmitter);
        }

        #ifdef USE_LVGL_UI
            LVGL_UI::refreshFramesList();
        #endif

        // Repeater mode: retransmit received packet with proper APRS digipeating.
        // Guard against self-echo: never repeat our own beacon when a neighbour
        // sends it back to us with the alias still intact (path 2 already does this).
        // Also refuse when the alias already appears in used form (ALIAS*): the
        // library's replace is global, so a path carrying both the used and the
        // free form would be rewritten twice, emitting an invalid "CALL**" path.
        int digiColon = packet.text.indexOf(':');
        String digiHeader = (digiColon > 0) ? packet.text.substring(0, digiColon) : packet.text;
        bool aliasAlreadyUsed = (digiHeader.indexOf(Config.lora.digipeatAlias + "*") != -1);
        if (Config.lora.repeaterMode && sender != currentBeacon->callsign && !aliasAlreadyUsed) {
            String digipeatedPacket = APRSPacketLib::generateDigipeatedPacket(packet.text, currentBeacon->callsign, Config.lora.digipeatAlias);
            if (digipeatedPacket != "X") {
                ESP_LOGI(TAG, "Digipeating: %s", digipeatedPacket.c_str());
                // Keep the random collision backoff without blocking the GPS.
                LoRa_Utils::repeatPacket(digipeatedPacket, packet, currentBeacon->callsign, random(100, 500));
            } else {
                ESP_LOGW(TAG, "Packet won't be repeated (Missing WIDEn-N)");
            }
        }
    }

    MSG_Utils::checkReceivedMessage(packet);
    MSG_Utils::processOutputBuffer();
    MSG_Utils::clean15SegBuffer();

    if (bluetoothActive && bluetoothConnected) {
        if (Config.bluetooth.useBLE) {
            BLE_Utils::sendToPhone(packet.text.substring(3));
            BLE_Utils::sendToLoRa();
            BLE_Utils::tryReadDeviceName();  // Try to read device name after connection
        } else {
            #ifdef HAS_BT_CLASSIC
                BLUETOOTH_Utils::sendToPhone(packet.text.substring(3));
                BLUETOOTH_Utils::sendToLoRa();
            #endif
        }
    }

    // Check BLE eco mode timeout (sleep BLE after inactivity)
    if (bluetoothActive && Config.bluetooth.useBLE) {
        BLE_Utils::checkEcoMode();
    }

    MSG_Utils::ledNotification();
    Utils::checkFlashlight();
    STATION_Utils::checkListenedStationsByTimeAndDelete();
    STATION_Utils::cleanOldMapStations();

    lastTx = millis() - lastTxTime;
    if (gpsIsActive) {
        GPS_Utils::getData();
        bool gps_time_update = GPS_Utils::hasNewFix() && gpsFix.valid.time;
        bool gps_loc_update  = GPS_Utils::hasNewFix() && gpsFix.valid.location;
        GPS_Utils::setDateFromData();

        // Keep SD Logger timestamps accurate with GPS wall-clock time
        if (gps_time_update && gpsFix.valid.date) {
            SD_Logger::setGpsTime(
                gpsFix.dateTime.hours, gpsFix.dateTime.minutes, gpsFix.dateTime.seconds,
                gpsFix.dateTime.date,  gpsFix.dateTime.month,   2000 + gpsFix.dateTime.year
            );
        }

        int currentSpeed = gpsFix.valid.speed ? (int)gpsFix.speed_kph() : 0;

        if (gps_loc_update) Utils::checkStatus();

        if (!sendUpdate && !STATION_Utils::beaconPending() && gps_loc_update && smartBeaconActive) {
            GPS_Utils::calculateDistanceTraveled();
            if (!sendUpdate) GPS_Utils::calculateHeadingDelta(currentSpeed);
            STATION_Utils::checkStandingUpdateTime();
        }
        if (!STATION_Utils::beaconPending()) SMARTBEACON_Utils::checkFixedBeaconTime();

        // Check if GPS quality meets criteria for sending a beacon
        bool gpsQualityOk = false;
        if (Config.gpsConfig.strict3DFix) {
            // Strict Mountain Mode: Requires a very accurate 3D position to avoid sending wrong altitudes
            // PDOP <= 5.0 ensures that both HDOP and VDOP are geometrically solid
            gpsQualityOk = (gpsFix.satellites >= 6) && (gpsPdop() <= 5.0f);
        } else {
            // Normal Mode: Only cares about 2D horizontal accuracy (HDOP)
            gpsQualityOk = (gpsFix.satellites >= 6) && (gpsHdop() <= 5.0f);
        }

        if (sendUpdate && gps_loc_update && gpsQualityOk) {
            STATION_Utils::sendBeacon();
        } else if (sendUpdate && gps_loc_update && !gpsQualityOk) {
            // Rate-limited log: at most once every 30 seconds to avoid serial flood
            static uint32_t lastGpsQualityLogMs = 0;
            static uint32_t gpsQualitySkipCount = 0;
            gpsQualitySkipCount++;
            uint32_t now = millis();
            if (now - lastGpsQualityLogMs >= 30000) {
                if (Config.gpsConfig.strict3DFix) {
                    ESP_LOGD(TAG, "GPS strict 3D quality too low (sats=%d, PDOP=%.1f), skipping beacon (x%u)",
                             gpsFix.satellites, gpsPdop(), gpsQualitySkipCount);
                } else {
                    ESP_LOGD(TAG, "GPS quality too low (sats=%d, HDOP=%.1f), skipping beacon (x%u)",
                             gpsFix.satellites, gpsHdop(), gpsQualitySkipCount);
                }
                lastGpsQualityLogMs = now;
                gpsQualitySkipCount = 0;
            }
        }

        if (gps_time_update) SMARTBEACON_Utils::checkInterval(currentSpeed);

        if (millis() - refreshDisplayTime >= 1000 || gps_time_update) {
            GPS_Utils::checkStartUpFrames();
            #ifndef USE_LVGL_UI
                MENU_Utils::showOnScreen();
            #endif
            refreshDisplayTime = millis();
        }
        if (!LoRa_Utils::txPending()) SLEEP_Utils::checkIfGPSShouldSleep();
    } else {
        if (millis() - lastGPSTime > txInterval) {
            SLEEP_Utils::gpsWakeUp();
        }
        STATION_Utils::checkStandingUpdateTime();
        if (millis() - refreshDisplayTime >= 1000) {
            #ifndef USE_LVGL_UI
                MENU_Utils::showOnScreen();
            #endif
            refreshDisplayTime = millis();
        }
    }

    STORAGE_Utils::checkStatsSave();
    STORAGE_Utils::checkSDCard();

    #ifdef USE_LVGL_UI
        UIMapManager::updateOwnPosition();   // own position and trace, any screen
        LVGL_UI::loop();
    #endif

    // Reset watchdog timer
    esp_task_wdt_reset();

    // Periodic heartbeat to SD (every 5 min)
    static uint32_t lastHeartbeat = 0;
    if (millis() - lastHeartbeat >= 300000) {  // 5 minutes
        lastHeartbeat = millis();
        SD_Logger::logf(SD_Logger::INFO, "LOOP", "Heartbeat - Free heap: %u KB", ESP.getFreeHeap() / 1024);
        // Effet de l'economiseur de boucle : sans lui le rythme est de plusieurs
        // centaines de tours/s en attente active, avec il tombe vers 20/s.
        String ps = POWER_Save::statusLine();
        SD_Logger::logf(SD_Logger::INFO, "PWRSAVE", "%s", ps.c_str());
        ESP_LOGI(TAG, "PowerSave: %s", ps.c_str());
    }

    // Update RTC crash context every 5s — readable at next boot after PANIC/WDT
    static uint32_t lastCrashCtxUpdate = 0;
    if (millis() - lastCrashCtxUpdate >= 5000) {
        lastCrashCtxUpdate = millis();
        float lat = gpsFix.valid.location ? (float)gpsFix.latitude() : 0.0f;
        float lon = gpsFix.valid.location ? (float)gpsFix.longitude() : 0.0f;
        SD_Logger::updateCrashContext("LOOP", lat, lon);
    }

    // Remplace yield() : ralentit la boucle quand l'appareil est au repos.
    // yield() est un vTaskDelay(0) qui ne laisse jamais la tache idle mettre
    // le coeur en WFI ; voir power_save.h.
    POWER_Save::loopEnd();
}
