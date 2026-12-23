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

#include <esp_log.h>
#include <ArduinoJson.h>
#include <sys/stat.h>
#include <cstdio>
#include <string>
#include "sd_logger.h"
#include "shared_spi_guard.h"
#include "configuration.h"
#include "lacf_tracker.h"
#include "lora_utils.h"
#include "power_utils.h"
#include "web_utils.h"
#include "wifi_utils.h"
#include "display.h"
#include "utils.h"
#ifdef USE_LVGL_UI
#include "lvgl_ui.h"
#endif

static const char *TAG = "WebServer";

extern Configuration               Config;
extern bool                        sendUpdate;      // LoRa_APRS_Tracker.cpp

extern const char web_index_html[] asm("_binary_index_html_gz_start");
extern const char web_index_html_end[] asm("_binary_index_html_gz_end");
extern const size_t web_index_html_len = web_index_html_end - web_index_html;

extern const char web_style_css[] asm("_binary_style_css_gz_start");
extern const char web_style_css_end[] asm("_binary_style_css_gz_end");
extern const size_t web_style_css_len = web_style_css_end - web_style_css;

extern const char web_script_js[] asm("_binary_script_js_gz_start");
extern const char web_script_js_end[] asm("_binary_script_js_gz_end");
extern const size_t web_script_js_len = web_script_js_end - web_script_js;

extern const char web_bootstrap_css[] asm("_binary_bootstrap_css_gz_start");
extern const char web_bootstrap_css_end[] asm("_binary_bootstrap_css_gz_end");
extern const size_t web_bootstrap_css_len = web_bootstrap_css_end - web_bootstrap_css;

extern const char web_bootstrap_js[] asm("_binary_bootstrap_js_gz_start");
extern const char web_bootstrap_js_end[] asm("_binary_bootstrap_js_gz_end");
extern const size_t web_bootstrap_js_len = web_bootstrap_js_end - web_bootstrap_js;

// Declare external symbols for the embedded image data
extern const unsigned char favicon_data[] asm("_binary_favicon_png_gz_start");
extern const unsigned char favicon_data_end[] asm("_binary_favicon_png_gz_end");
extern const size_t favicon_data_len = favicon_data_end - favicon_data;

extern const unsigned char github_sponsors_data[] asm("_binary_github_sponsors_png_gz_start");
extern const unsigned char github_sponsors_data_end[] asm("_binary_github_sponsors_png_gz_end");
extern const size_t github_sponsors_data_len = github_sponsors_data_end - github_sponsors_data;

extern const unsigned char paypal_data[] asm("_binary_paypalme_png_gz_start");
extern const unsigned char paypal_data_end[] asm("_binary_paypalme_png_gz_end");
extern const size_t paypal_data_len = paypal_data_end - paypal_data;

namespace WEB_Utils {

    AsyncWebServer server(80);
    static bool serverStarted = false;

    void handleNotFound(AsyncWebServerRequest *request) {
        AsyncWebServerResponse *response = request->beginResponse(404, "text/plain", "Not found");
        response->addHeader("Cache-Control", "max-age=3600");
        request->send(response);
    }

    void handleStatus(AsyncWebServerRequest *request) {
        request->send(200, "text/plain", "OK");
    }

    // Sert le journal de la carte SD tel quel, pour pouvoir le relire apres une
    // sortie sur batterie sans demonter l'appareil ni extraire la carte.
    //   /log           -> journal courant
    //   /log?old=1     -> journal precedent (apres rotation)
    //   /log?grep=TAG  -> ne garde que les lignes contenant TAG (ex: PWRSAVE)
    void handleLog(AsyncWebServerRequest *request) {
        String path = SD_Logger::getLogFilePath();   // VFS path (SD_MOUNT_POINT/...)
        if (request->hasParam("old")) path += ".old";

        String filter;
        if (request->hasParam("grep")) filter = request->getParam("grep")->value();

        // The SD shares the SPI bus with the display and LoRa: every access
        // below is a complete open/read/close transaction under the bus lock.
        {
            SharedSpiGuard spiGuard(pdMS_TO_TICKS(1000));
            if (!spiGuard.acquired()) {
                request->send(503, "text/plain", "SD busy, retry");
                return;
            }
            struct stat st;
            if (stat(path.c_str(), &st) != 0) {
                request->send(404, "text/plain", "No log file at " + path);
                return;
            }
        }

        ESP_LOGI(TAG, "GET /log (%s%s) from %s", path.c_str(),
                 filter.length() ? (" grep=" + filter).c_str() : "",
                 request->client()->remoteIP().toString().c_str());

        if (filter.length() == 0) {
            // Streamed in chunks (the log can weigh several hundred KB): each
            // chunk reopens the file at the current offset under the bus lock.
            std::string filePath(path.c_str());
            AsyncWebServerResponse *response = request->beginChunkedResponse("text/plain",
                [filePath](uint8_t *buffer, size_t maxLen, size_t index) -> size_t {
                    SharedSpiGuard spiGuard(pdMS_TO_TICKS(100));
                    if (!spiGuard.acquired()) return RESPONSE_TRY_AGAIN;
                    FILE* f = fopen(filePath.c_str(), "rb");
                    if (!f) return 0;
                    size_t n = 0;
                    if (fseek(f, (long)index, SEEK_SET) == 0) n = fread(buffer, 1, maxLen, f);
                    fclose(f);
                    return n;
                });
            request->send(response);
            return;
        }

        // With a filter, read line by line and keep only the matching lines.
        String out;
        out.reserve(8192);
        {
            SharedSpiGuard spiGuard(pdMS_TO_TICKS(1000));
            if (!spiGuard.acquired()) {
                request->send(503, "text/plain", "SD busy, retry");
                return;
            }
            FILE* f = fopen(path.c_str(), "r");
            if (!f) {
                request->send(500, "text/plain", "Cannot open " + path);
                return;
            }
            char line[512];
            while (fgets(line, sizeof(line), f)) {
                if (strstr(line, filter.c_str())) out += line;
            }
            fclose(f);
        }
        request->send(200, "text/plain", out);
    }

#ifdef USE_LVGL_UI
    // Capture de l'ecran courant en BMP 16 bits, pour la documentation :
    //   curl -o ecran.bmp http://<tracker>/screenshot
    void handleScreenshot(AsyncWebServerRequest *request) {
        const uint8_t *data = nullptr;
        size_t size = 0;
        if (!LVGL_UI::takeScreenshot(&data, &size, 3000)) {
            request->send(503, "text/plain", "Screenshot not available");
            return;
        }
        AsyncWebServerResponse *response = request->beginResponse(200, "image/bmp", data, size);
        response->addHeader("Cache-Control", "no-store");
        request->send(response);
    }
#endif

    void handleHome(AsyncWebServerRequest *request) {
        ESP_LOGI(TAG, "GET / from %s", request->client()->remoteIP().toString().c_str());
        AsyncWebServerResponse *response = request->beginResponse(200, "text/html", (const uint8_t*)web_index_html, web_index_html_len);
        response->addHeader("Content-Encoding", "gzip");
        request->send(response);
    }

    void handleFavicon(AsyncWebServerRequest *request) {
        AsyncWebServerResponse *response = request->beginResponse(200, "image/x-icon", (const uint8_t*)favicon_data, favicon_data_len);
        response->addHeader("Content-Encoding", "gzip");
        request->send(response);
    }

    void handleGithubSponsorsImage(AsyncWebServerRequest *request) {
        AsyncWebServerResponse *response = request->beginResponse(200, "image/png", (const uint8_t*)github_sponsors_data, github_sponsors_data_len);
        response->addHeader("Content-Encoding", "gzip");
        request->send(response);
    }

    void handlePaypalImage(AsyncWebServerRequest *request) {
        AsyncWebServerResponse *response = request->beginResponse(200, "image/png", (const uint8_t*)paypal_data, paypal_data_len);
        response->addHeader("Content-Encoding", "gzip");
        request->send(response);
    }

    void handleReadConfiguration(AsyncWebServerRequest *request) {
        File file = LittleFS.open("/tracker_conf.json");
        if (!file) {
            request->send(404, "text/plain", "Config file not found");
            return;
        }

        String fileContent = file.readString();
        file.close();

        // Add board-specific frequency limits dynamically
        DynamicJsonDocument doc(24576);
        DeserializationError error = deserializeJson(doc, fileContent);
        if (!error) {
            #if defined(LORA_FREQ_MIN) && defined(LORA_FREQ_MAX)
                doc["loraFreqMin"] = LORA_FREQ_MIN;
                doc["loraFreqMax"] = LORA_FREQ_MAX;
            #else
                doc["loraFreqMin"] = 100000000;
                doc["loraFreqMax"] = 1000000000;
            #endif

            String output;
            serializeJson(doc, output);
            request->send(200, "application/json", output);
        } else {
            request->send(200, "application/json", fileContent);
        }
    }

    void handleReceivedPackets(AsyncWebServerRequest *request) {
        StaticJsonDocument<2048> data;

        String buffer;

        serializeJson(data, buffer);

        request->send(200, "application/json", buffer);
    }

    void handleWriteConfiguration(AsyncWebServerRequest *request) {
        ESP_LOGI(TAG, "Got new config from www");
        // Apply the posted settings on reboot. Replacing the live profile vector
        // here would invalidate currentLoRaType while queued packets drain.
        Configuration Config = ::Config;

        auto getParamStringSafe = [&](const String& name, const String& defaultValue = "") -> String {
            if (request->hasParam(name, true)) {
                return request->getParam(name, true)->value();
            }
            return defaultValue;
        };

        auto getParamIntSafe = [&](const String& name, int defaultValue = 0) -> int {
            if (request->hasParam(name, true)) {
                return request->getParam(name, true)->value().toInt();
            }
            return defaultValue;
        };

        auto getParamFloatSafe = [&](const String& name, float defaultValue = 0.0) -> float {
            if (request->hasParam(name, true)) {
                return request->getParam(name, true)->value().toFloat();
            }
            return defaultValue;
        };

        auto getParamDoubleSafe = [&](const String& name, double defaultValue = 0.0) -> double {
            if (request->hasParam(name, true)) {
                return request->getParam(name, true)->value().toDouble();
            }
            return defaultValue;
        };

        //  Beacons
        for (int i = 0; i < 4; i++) {
            String prefix = "beacons." + String(i) + ".";
            Config.beacons[i].callsign          = getParamStringSafe(prefix + "callsign", Config.beacons[i].callsign);
            Config.beacons[i].symbol            = getParamStringSafe(prefix + "symbol", Config.beacons[i].symbol);
            Config.beacons[i].overlay           = getParamStringSafe(prefix + "overlay", Config.beacons[i].overlay);
            Config.beacons[i].micE              = getParamStringSafe(prefix + "micE", Config.beacons[i].micE);
            Config.beacons[i].comment           = getParamStringSafe(prefix + "comment", Config.beacons[i].comment);
            Config.beacons[i].status            = getParamStringSafe(prefix + "status", Config.beacons[i].status);
            Config.beacons[i].profileLabel      = getParamStringSafe(prefix + "profileLabel", Config.beacons[i].profileLabel);
            Config.beacons[i].gpsEcoMode        = request->hasParam(prefix + "gpsEcoMode", true);
            Config.beacons[i].smartBeaconActive = request->hasParam(prefix + "smartBeaconActive", true);
            Config.beacons[i].smartBeaconSetting = getParamIntSafe(prefix + "smartBeaconSetting", Config.beacons[i].smartBeaconSetting);
            Config.beacons[i].sbSlowRate       = getParamIntSafe(prefix + "sbSlowRate", Config.beacons[i].sbSlowRate);
            Config.beacons[i].sbFastRate       = getParamIntSafe(prefix + "sbFastRate", Config.beacons[i].sbFastRate);
            Config.beacons[i].sbMinSpeed       = getParamIntSafe(prefix + "sbMinSpeed", Config.beacons[i].sbMinSpeed);
            Config.beacons[i].sbMaxSpeed       = getParamIntSafe(prefix + "sbMaxSpeed", Config.beacons[i].sbMaxSpeed);
            Config.beacons[i].sbMinTurnAngle   = getParamIntSafe(prefix + "sbMinTurnAngle", Config.beacons[i].sbMinTurnAngle);
            Config.beacons[i].sbTurnSlope      = getParamIntSafe(prefix + "sbTurnSlope", Config.beacons[i].sbTurnSlope);
            Config.beacons[i].sbMinBeaconTime  = getParamIntSafe(prefix + "sbMinBeaconTime", Config.beacons[i].sbMinBeaconTime);
        }
        
        //  Station Config
        Config.path                             = getParamStringSafe("path", Config.path);
        Config.sendCommentAfterXBeacons         = getParamIntSafe("sendCommentAfterXBeacons", Config.sendCommentAfterXBeacons);
        Config.nonSmartBeaconRate               = getParamIntSafe("nonSmartBeaconRate", Config.nonSmartBeaconRate);
        Config.standingUpdateTime               = getParamIntSafe("standingUpdateTime", Config.standingUpdateTime);
        Config.email                            = getParamStringSafe("email", Config.email);
        Config.rememberStationTime              = getParamIntSafe("rememberStationTime", Config.rememberStationTime);
        Config.sendAltitude                     = request->hasParam("sendAltitude", true);
        Config.disableGPS                       = request->hasParam("disableGPS", true);        
        Config.simplifiedTrackerMode            = request->hasParam("simplifiedTrackerMode", true);

        //  Display
        Config.display.ecoMode                  = request->hasParam("display.ecoMode", true);
        Config.display.timeout                  = getParamIntSafe("display.timeout", Config.display.timeout);
        Config.display.turn180                  = request->hasParam("display.turn180", true);
        Config.display.showSymbol               = request->hasParam("display.showSymbol", true);
        Config.display.tileUrl                  = getParamStringSafe("display.tileUrl", Config.display.tileUrl);
        Config.display.heatMap                  = request->hasParam("display.heatMap", true);
        Config.display.mapWifi                  = request->hasParam("display.mapWifi", true);

        //  Bluetooth
        Config.bluetooth.active                 = request->hasParam("bluetooth.active", true);
        if (Config.bluetooth.active) {
            Config.bluetooth.deviceName         = getParamStringSafe("bluetooth.deviceName", Config.bluetooth.deviceName);
            Config.bluetooth.useBLE             = request->hasParam("bluetooth.useBLE", true);
            if (request->hasParam("bluetooth.protocol", true)) {
                Config.bluetooth.useKISS =
                    getParamStringSafe("bluetooth.protocol", "tnc2") == "kiss";
            } else {
                // Compatibility with older WebConfig pages/backups.
                Config.bluetooth.useKISS = request->hasParam("bluetooth.useKISS", true);
            }
        }

        //  APRS-IS
        Config.aprs_is.active                   = request->hasParam("aprs_is.active", true);
        if (Config.aprs_is.active) {
            Config.aprs_is.server               = getParamStringSafe("aprs_is.server", Config.aprs_is.server);
            Config.aprs_is.port                 = getParamIntSafe("aprs_is.port", Config.aprs_is.port);
            Config.aprs_is.passcode             = getParamStringSafe("aprs_is.passcode", Config.aprs_is.passcode);
        }

        // LoRa profiles are posted as a compact, variable-length array.
        int loraProfileCount = getParamIntSafe("lora.count", 0);
        loraProfileCount = constrain(loraProfileCount, 1, 64);
        std::vector<LoraType> postedLoraProfiles;
        postedLoraProfiles.reserve(loraProfileCount);

        for (int i = 0; i < loraProfileCount; i++) {
            const String prefix = "lora." + String(i) + ".";
            LoraType profile;
            profile.profileName = getParamStringSafe(
                prefix + "profileName", "PROFILE " + String(i + 1)
            );
            profile.profileName.trim();
            if (profile.profileName.isEmpty()) {
                profile.profileName = "PROFILE " + String(i + 1);
            } else if (profile.profileName.length() > 16) {
                profile.profileName.remove(16);
            }

            profile.frequency = getParamDoubleSafe(prefix + "frequency", 433775000);
            #if defined(LORA_FREQ_MIN) && defined(LORA_FREQ_MAX)
                profile.frequency = constrain(
                    profile.frequency, (long)LORA_FREQ_MIN, (long)LORA_FREQ_MAX
                );
            #endif
            profile.spreadingFactor = constrain(
                getParamIntSafe(prefix + "spreadingFactor", 12), 5, 12
            );
            profile.codingRate4 = constrain(
                getParamIntSafe(prefix + "codingRate4", 5), 5, 8
            );
            profile.signalBandwidth =
                getParamIntSafe(prefix + "signalBandwidth", 125000) == 62500
                    ? 62500 : 125000;
            profile.power = constrain(
                getParamIntSafe(prefix + "power", 20), 1, 22
            );
            profile.dataRate = LoRa_Utils::calculateDataRate(
                profile.spreadingFactor,
                profile.codingRate4,
                profile.signalBandwidth
            );
            postedLoraProfiles.push_back(profile);
        }
        Config.loraTypes = std::move(postedLoraProfiles);

        //  LoRa digipeater options
        Config.lora.sendInfo              = request->hasParam("loraConfig.sendInfo", true);
        Config.lora.repeaterMode          = request->hasParam("loraConfig.repeaterMode", true);
        Config.lora.digipeatAlias         = getParamStringSafe("loraConfig.digipeatAlias", Config.lora.digipeatAlias);
        Config.lora.digipeatAlias.trim();
        Config.lora.digipeatAlias.toUpperCase();
        if (Config.lora.digipeatAlias.isEmpty()) Config.lora.digipeatAlias = "WIDE1-1";
        Config.lora.txFormat              = getParamIntSafe("loraConfig.txFormat", Config.lora.txFormat);
        if (Config.lora.txFormat < 0 || (Config.lora.txFormat > 2 && Config.lora.txFormat != TrackerLacf::FORMAT)) Config.lora.txFormat = 0;

        //  Battery
        Config.battery.sendVoltage              = request->hasParam("battery.sendVoltage", true);
        if (Config.battery.sendVoltage) {
            Config.battery.voltageAsTelemetry   = request->hasParam("battery.voltageAsTelemetry", true);
            Config.battery.sendVoltageAlways    = request->hasParam("battery.sendVoltageAlways", true);
        }
        Config.battery.monitorVoltage           = request->hasParam("battery.monitorVoltage", true);
        if (Config.battery.monitorVoltage) Config.battery.sleepVoltage = getParamFloatSafe("battery.sleepVoltage", Config.battery.sleepVoltage);

        //  Telemetry
        Config.telemetry.active                 = request->hasParam("telemetry.active", true);
        if (Config.telemetry.active) {
            Config.telemetry.sendTelemetry          = request->hasParam("telemetry.sendTelemetry", true);
            Config.telemetry.temperatureCorrection  = getParamFloatSafe("telemetry.temperatureCorrection", Config.telemetry.temperatureCorrection);
        }

        //  Winlink
        Config.winlink.password                 = getParamStringSafe("winlink.password", Config.winlink.password);

        // WiFi STA profiles are posted as a compact, variable-length array.
        int wifiAPCount = getParamIntSafe("wifi.AP.count", Config.wifiAPs.size());
        wifiAPCount = constrain(wifiAPCount, 1, 64);
        std::vector<WiFi_AP> postedWifiAPs;
        postedWifiAPs.reserve(wifiAPCount);

        for (int i = 0; i < wifiAPCount; i++) {
            const String prefix = "wifi.AP." + String(i) + ".";
            WiFi_AP wifiap;
            wifiap.ssid = getParamStringSafe(prefix + "ssid", "");
            wifiap.ssid.trim();
            wifiap.password = getParamStringSafe(prefix + "password", "");
            postedWifiAPs.push_back(wifiap);
        }
        Config.wifiAPs = std::move(postedWifiAPs);

        //  WiFi Auto AP
        Config.wifiAutoAP.password              = getParamStringSafe("wifi.autoAP.password", Config.wifiAutoAP.password);
        Config.wifiAutoAP.active                = false;    // Exit web-conf mode after validation
        Config.wifiAutoOff.noLinkMinutes        = getParamIntSafe("wifi.autoOff.noLink", Config.wifiAutoOff.noLinkMinutes);
        Config.wifiAutoOff.idleMinutes          = getParamIntSafe("wifi.autoOff.idle", Config.wifiAutoOff.idleMinutes);

        //  Notification
        Config.notification.ledTx               = request->hasParam("notification.ledTx", true);
        if (Config.notification.ledTx) Config.notification.ledTxPin = getParamIntSafe("notification.ledTxPin", Config.notification.ledTxPin);
        Config.notification.ledMessage          = request->hasParam("notification.ledMessage", true);
        if (Config.notification.ledMessage) Config.notification.ledMessagePin = getParamIntSafe("notification.ledMessagePin", Config.notification.ledMessagePin);
        Config.notification.buzzerActive        = request->hasParam("notification.buzzerActive", true);
        if (Config.notification.buzzerActive) {
            Config.notification.buzzerPinTone   = getParamIntSafe("notification.buzzerPinTone", Config.notification.buzzerPinTone);
            Config.notification.buzzerPinVcc    = getParamIntSafe("notification.buzzerPinVcc", Config.notification.buzzerPinVcc);
            Config.notification.volume          = getParamIntSafe("notification.volume", Config.notification.volume);
            Config.notification.bootUpBeep      = request->hasParam("notification.bootUpBeep", true);
            Config.notification.txBeep          = request->hasParam("notification.txBeep", true);
            Config.notification.messageRxBeep   = request->hasParam("notification.messageRxBeep", true);
            Config.notification.stationBeep     = request->hasParam("notification.stationBeep", true);
            Config.notification.lowBatteryBeep  = request->hasParam("notification.lowBatteryBeep", true);
            Config.notification.shutDownBeep    = request->hasParam("notification.shutDownBeep", true);
        }
        Config.notification.ledFlashlight           = request->hasParam("notification.ledFlashlight", true);
        if (Config.notification.ledFlashlight) Config.notification.ledFlashlightPin = getParamIntSafe("notification.ledFlashlightPin", Config.notification.ledFlashlightPin);

        //  PTT Trigger
        Config.ptt.active                       = request->hasParam("ptt.active", true);
        if (Config.ptt.active) {
            Config.ptt.reverse                  = request->hasParam("ptt.reverse", true);
            Config.ptt.io_pin                   = getParamIntSafe("ptt.io_pin", Config.ptt.io_pin);
            Config.ptt.preDelay                 = getParamIntSafe("ptt.preDelay", Config.ptt.preDelay);
            Config.ptt.postDelay                = getParamIntSafe("ptt.postDelay", Config.ptt.postDelay);
        }

        bool saveSuccess = Config.writeFile();

        if (saveSuccess) {
            ESP_LOGI(TAG, "Configuration saved successfully");
            AsyncWebServerResponse *response = request->beginResponse(302, "text/html", "");
            response->addHeader("Location", "/?success=1");
            request->send(response);
            
            displayToggle(false);
            delay(500);
            POWER_Utils::requestRestart();
        } else {
            ESP_LOGE(TAG, "Error saving configuration!");
            String errorPage = "<!DOCTYPE html><html><head><title>Error</title></head><body>";
            errorPage += "<h1>Configuration Error:</h1>";
            errorPage += "<p>Couldn't save new configuration. Please try again.</p>";
            errorPage += "<a href='/'>Back</a></body></html>";
            
            AsyncWebServerResponse *response = request->beginResponse(500, "text/html", errorPage);
            request->send(response);
        }
    }

    void handleAction(AsyncWebServerRequest *request) {
        String type = request->getParam("type", false)->value();

        if (type == "send-beacon") {
            sendUpdate = true;      // same request as the BCN button, handled by the main loop

            request->send(200, "text/plain", "Beacon will be sent in a while");
        } else if (type == "reboot") {
            displayToggle(false);
            POWER_Utils::requestRestart();
        } else {
            request->send(404, "text/plain", "Not Found");
        }
    }

    void handleStyle(AsyncWebServerRequest *request) {
        AsyncWebServerResponse *response = request->beginResponse(200, "text/css", (const uint8_t*)web_style_css, web_style_css_len);
        response->addHeader("Content-Encoding", "gzip");
        request->send(response);
    }

    void handleScript(AsyncWebServerRequest *request) {
        AsyncWebServerResponse *response = request->beginResponse(200, "text/javascript", (const uint8_t*)web_script_js, web_script_js_len);
        response->addHeader("Content-Encoding", "gzip");
        request->send(response);
    }

    void handleBootstrapStyle(AsyncWebServerRequest *request) {
        AsyncWebServerResponse *response = request->beginResponse(200, "text/css", (const uint8_t*)web_bootstrap_css, web_bootstrap_css_len);
        response->addHeader("Content-Encoding", "gzip");
        response->addHeader("Cache-Control", "max-age=3600");
        request->send(response);
    }

    void handleBootstrapScript(AsyncWebServerRequest *request) {
        AsyncWebServerResponse *response = request->beginResponse(200, "text/javascript", (const uint8_t*)web_bootstrap_js, web_bootstrap_js_len);
        response->addHeader("Content-Encoding", "gzip");
        response->addHeader("Cache-Control", "max-age=3600");
        request->send(response);
    }

    void stop() {
        if (serverStarted) {
            server.end();
            serverStarted = false;
            ESP_LOGI(TAG, "Server stopped");
        }
    }

    void setup() {
        static bool routesRegistered = false;

        if (!routesRegistered) {
            // Any web request counts as Wi-Fi use (delays the automatic switch-off)
            server.addMiddleware([](AsyncWebServerRequest* request, ArMiddlewareNext next) {
                WIFI_Utils::noteActivity();
                next();
            });
            server.on("/", HTTP_GET, handleHome);
            server.on("/status", HTTP_GET, handleStatus);
            server.on("/log", HTTP_GET, handleLog);
#ifdef USE_LVGL_UI
            server.on("/screenshot", HTTP_GET, handleScreenshot);
#endif
            server.on("/configuration.json", HTTP_GET, handleReadConfiguration);
            server.on("/configuration.json", HTTP_POST, handleWriteConfiguration);
            server.on("/action", HTTP_POST, handleAction);
            server.on("/style.css", HTTP_GET, handleStyle);
            server.on("/script.js", HTTP_GET, handleScript);
            server.on("/bootstrap.css", HTTP_GET, handleBootstrapStyle);
            server.on("/bootstrap.js", HTTP_GET, handleBootstrapScript);
            server.on("/favicon.png", HTTP_GET, handleFavicon);
            server.on("/github-sponsors.png", HTTP_GET, handleGithubSponsorsImage);
            server.on("/paypalme.png", HTTP_GET, handlePaypalImage);

            server.onNotFound(handleNotFound);

            server.onRequestBody([](AsyncWebServerRequest *request, uint8_t *data, size_t len, size_t index, size_t total) {
                ESP_LOGD(TAG, "Body: %s %s (%d bytes)", request->methodToString(), request->url().c_str(), total);
            });
            routesRegistered = true;
            ESP_LOGI(TAG, "Routes registered");
        }

        if (!serverStarted) {
            server.begin();
            serverStarted = true;
            ESP_LOGI(TAG, "Started on port 80");
        } else {
            ESP_LOGI(TAG, "Server already running, skipping begin()");
        }
    }

}
