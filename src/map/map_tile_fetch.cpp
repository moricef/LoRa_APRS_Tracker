/* Map tile download over Wi-Fi into the SD folder cache.
 * Interactive use only (tiles the map is showing), as tile servers such as
 * tile.openstreetmap.org require: identifying User-Agent, bounded request rate,
 * no prefetch of areas nobody looks at.
 */

#ifdef USE_LVGL_UI

#include <Arduino.h>
#include <esp_http_client.h>
#include <esp_crt_bundle.h>
#include <esp_heap_caps.h>
#include <esp_log.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <freertos/semphr.h>
#include <freertos/task.h>
#include <freertos/idf_additions.h>
#include <sys/stat.h>
#include <cstdio>
#include <cstring>

#include "map_tile_fetch.h"
#include "configuration.h"
#include "shared_spi_guard.h"
#include "storage_utils.h"
#include "wifi_utils.h"
#include "ui_common.h"

extern Configuration Config;

static const char* TAG = "MapTileFetch";

namespace {
    struct TileRequest {
        uint8_t  zoom;
        int32_t  x;
        int32_t  y;
        char     dir[64];   // folder under /LoRa_Tracker/Maps: the region, or MAP_ONLINE_DIR
    };

    struct Attempt {
        uint64_t key;
        uint32_t timeMs;
    };

    constexpr int      kQueueSize      = 32;
    constexpr int      kAttempts       = 64;
    constexpr uint32_t kRetryMs        = 120000;   // a request still pending: not asked again for 2 min
    constexpr uint32_t kFailRetryMs    = 5000;     // a failed download: asked again after 5 s
    constexpr uint32_t kMinIntervalMs  = 500;      // <= 2 requests per second
    constexpr uint32_t kIdleCloseMs    = 10000;    // drop the TLS session when idle
    constexpr size_t   kMaxTileBytes   = 256 * 1024;
    constexpr uint32_t kTaskStack      = 12288;

    QueueHandle_t   queue_      = nullptr;
    TaskHandle_t    task_       = nullptr;
    volatile bool   newTiles_   = false;
    volatile bool   wifiWanted_ = false;      // a tile was missing while Wi-Fi was off
    Attempt         attempts_[kAttempts] = {};    // guarded by memMutex_
    int             attemptNext_ = 0;

    uint8_t*        body_       = nullptr;         // PSRAM, allocated once
    size_t          bodyLen_    = 0;
    bool            bodyOverflow_ = false;

    // Downloaded tiles kept in PSRAM, so they show at once whatever happens
    // on the SD card, and stay available without a card at all. One block
    // filled in turn (no per-tile allocation): each tile is written after the
    // previous one, and the oldest tiles are overwritten when it wraps.
    struct MemoryTile {
        uint64_t key;
        size_t   length;      // 0 = empty
        size_t   offset;      // inside memBlock_
        uint32_t seq;
    };
    constexpr int    kMemTiles     = 64;             // index entries
    constexpr size_t kMemBytes     = 1024 * 1024;    // about 40 compressed tiles
    MemoryTile        memTiles_[kMemTiles] = {};
    uint8_t*          memBlock_    = nullptr;      // PSRAM, allocated once
    size_t            memWritePos_ = 0;
    SemaphoreHandle_t memMutex_    = nullptr;
    uint32_t          memSeq_      = 0;

    // Writes a tile at the write position. Caller holds memMutex_. src may be
    // a tile already in the block (moved to the end to keep it); returns false
    // when it would overwrite itself.
    bool appendLocked(uint64_t key, const uint8_t* src, size_t len) {
        size_t pos = memWritePos_;
        if (pos + len > kMemBytes) pos = 0;                      // wrap
        const uint8_t* dst = memBlock_ + pos;
        if (src >= memBlock_ && src < memBlock_ + kMemBytes && src < dst + len && dst < src + len)
            return false;
        MemoryTile* slot = nullptr;
        for (MemoryTile& t : memTiles_) {
            if (!t.length) continue;
            const bool overlaps = t.offset < pos + len && pos < t.offset + t.length;
            if (overlaps) t.length = 0;                          // overwritten
        }
        memcpy(memBlock_ + pos, src, len);
        for (MemoryTile& t : memTiles_) {                        // the old copy of this tile
            if (t.length && t.key == key) t.length = 0;
        }
        for (MemoryTile& t : memTiles_) {
            if (!t.length) { slot = &t; break; }
            if (!slot || t.seq < slot->seq) slot = &t;
        }
        slot->key = key;
        slot->offset = pos;
        slot->length = len;
        slot->seq = ++memSeq_;
        memWritePos_ = pos + len;
        return true;
    }

    void keepInMemory(uint64_t key) {
        if (bodyLen_ == 0 || bodyLen_ > kMemBytes / 4) return;   // too big: SD copy only
        xSemaphoreTake(memMutex_, portMAX_DELAY);
        appendLocked(key, body_, bodyLen_);
        xSemaphoreGive(memMutex_);
    }

    // After a download: a tile received is forgotten (asked again at once if it
    // is lost later); a failed one is asked again after kFailRetryMs.
    void endAttempt(uint64_t key, bool received) {
        xSemaphoreTake(memMutex_, portMAX_DELAY);
        const uint32_t now = millis();
        for (Attempt& a : attempts_) {
            if (a.key != key || a.timeMs == 0) continue;
            a.timeMs = received ? 0 : (now - (kRetryMs - kFailRetryMs)) | 1;
        }
        xSemaphoreGive(memMutex_);
    }

    int lastFound_ = -1;   // memTiles_ entry handed out by findInMemory()

    const char* kUserAgent = "LoRa_APRS_Tracker/" UI_VERSION
                             " (+https://github.com/moricef/LoRa_APRS_Tracker)";

    uint64_t keyOf(uint8_t zoom, int32_t x, int32_t y) {
        return ((uint64_t)zoom << 40) | ((uint64_t)(uint32_t)x << 20) | (uint64_t)(uint32_t)y;
    }

    esp_err_t onHttpEvent(esp_http_client_event_t* evt) {
        if (evt->event_id == HTTP_EVENT_ON_DATA && evt->data_len > 0) {
            if (bodyLen_ + evt->data_len > kMaxTileBytes) {
                bodyOverflow_ = true;
            } else {
                memcpy(body_ + bodyLen_, evt->data, evt->data_len);
                bodyLen_ += evt->data_len;
            }
        }
        return ESP_OK;
    }

    // {z}, {x}, {y} replaced; false when the template does not fit.
    bool buildUrl(const String& tmpl, const TileRequest& r, char* out, size_t cap) {
        size_t n = 0;
        for (size_t i = 0; i < tmpl.length(); i++) {
            char value[12] = {0};
            if (tmpl[i] == '{' && i + 2 < tmpl.length() && tmpl[i + 2] == '}') {
                const char c = tmpl[i + 1];
                if (c == 'z') snprintf(value, sizeof(value), "%u", (unsigned)r.zoom);
                else if (c == 'x') snprintf(value, sizeof(value), "%ld", (long)r.x);
                else if (c == 'y') snprintf(value, sizeof(value), "%ld", (long)r.y);
            }
            if (value[0]) {
                const size_t len = strlen(value);
                if (n + len >= cap) return false;
                memcpy(out + n, value, len);
                n += len;
                i += 2;
            } else {
                if (n + 1 >= cap) return false;
                out[n++] = tmpl[i];
            }
        }
        out[n] = '\0';
        return true;
    }

    bool writeTile(const TileRequest& r) {
        char dir[128], path[160], tmp[168];
        SharedSpiGuard spiGuard(pdMS_TO_TICKS(2000));
        if (!spiGuard.acquired() || !STORAGE_Utils::isSDAvailable()) return false;

        snprintf(dir, sizeof(dir), SD_MOUNT_POINT "/LoRa_Tracker/Maps/%s", r.dir);
        mkdir(dir, 0775);
        snprintf(dir, sizeof(dir), SD_MOUNT_POINT "/LoRa_Tracker/Maps/%s/%u", r.dir, (unsigned)r.zoom);
        mkdir(dir, 0775);
        snprintf(dir, sizeof(dir), SD_MOUNT_POINT "/LoRa_Tracker/Maps/%s/%u/%ld",
                 r.dir, (unsigned)r.zoom, (long)r.x);
        mkdir(dir, 0775);
        snprintf(path, sizeof(path), "%s/%ld.png", dir, (long)r.y);
        snprintf(tmp, sizeof(tmp), "%s.tmp", path);

        FILE* f = fopen(tmp, "wb");
        if (!f) return false;
        const bool ok = fwrite(body_, 1, bodyLen_, f) == bodyLen_;
        fclose(f);
        if (ok) {
            remove(path);
            if (rename(tmp, path) == 0) return true;
        }
        remove(tmp);
        return false;
    }

    void fetchTask(void*) {
        esp_http_client_handle_t client = nullptr;
        uint32_t lastRequestMs = 0;
        TileRequest r;

        while (true) {
            if (xQueueReceive(queue_, &r, pdMS_TO_TICKS(kIdleCloseMs)) != pdTRUE) {
                if (client) {
                    esp_http_client_cleanup(client);
                    client = nullptr;
                }
                continue;
            }

            const uint64_t key = keyOf(r.zoom, r.x, r.y);
            const String tmpl = Config.display.tileUrl;
            if (tmpl.isEmpty() || !WIFI_Utils::isConnected()) {
                endAttempt(key, false);
                continue;
            }

            char url[256];
            if (!buildUrl(tmpl, r, url, sizeof(url))) {
                ESP_LOGW(TAG, "Tile URL template too long");
                continue;
            }

            const uint32_t since = millis() - lastRequestMs;
            if (since < kMinIntervalMs) vTaskDelay(pdMS_TO_TICKS(kMinIntervalMs - since));
            lastRequestMs = millis();

            if (!client) {
                esp_http_client_config_t cfg = {};
                cfg.url = url;
                cfg.user_agent = kUserAgent;
                cfg.timeout_ms = 10000;
                cfg.keep_alive_enable = true;
                cfg.crt_bundle_attach = esp_crt_bundle_attach;
                cfg.event_handler = onHttpEvent;
                client = esp_http_client_init(&cfg);
                if (!client) {
                    ESP_LOGE(TAG, "esp_http_client_init failed");
                    continue;
                }
            } else {
                esp_http_client_set_url(client, url);
            }

            bodyLen_ = 0;
            bodyOverflow_ = false;
            const esp_err_t err = esp_http_client_perform(client);
            const int status = err == ESP_OK ? esp_http_client_get_status_code(client) : 0;
            static const uint8_t kPng[8] = {0x89, 'P', 'N', 'G', 0x0D, 0x0A, 0x1A, 0x0A};

            if (err != ESP_OK || status != 200 || bodyOverflow_ ||
                bodyLen_ < sizeof(kPng) || memcmp(body_, kPng, sizeof(kPng)) != 0) {
                ESP_LOGW(TAG, "%u/%ld/%ld: %s, HTTP %d, %u bytes",
                         (unsigned)r.zoom, (long)r.x, (long)r.y, esp_err_to_name(err),
                         status, (unsigned)bodyLen_);
                if (err != ESP_OK) {   // a broken session is not reused
                    esp_http_client_cleanup(client);
                    client = nullptr;
                }
                endAttempt(key, false);
                continue;
            }

            keepInMemory(key);
            endAttempt(key, true);
            newTiles_ = true;

            // A failing card can hold the shared SPI bus for seconds per write
            // (driver retries and re-inits), which freezes the screen. After two
            // failures in a row, tiles stay in memory only until a card is
            // mounted again.
            static uint8_t  writeFailures = 0;
            static bool     sdWritesOff = false;
            static uint32_t offAtMount = 0;
            if (sdWritesOff && STORAGE_Utils::mountCount() != offAtMount) {
                sdWritesOff = false;
                writeFailures = 0;
            }
            if (sdWritesOff) {
                // memory copy only
            } else if (writeTile(r)) {
                writeFailures = 0;
                ESP_LOGD(TAG, "%u/%ld/%ld: %u bytes saved",
                         (unsigned)r.zoom, (long)r.x, (long)r.y, (unsigned)bodyLen_);
            } else {
                ESP_LOGW(TAG, "%u/%ld/%ld: SD write failed", (unsigned)r.zoom, (long)r.x, (long)r.y);
                if (++writeFailures >= 2) {
                    sdWritesOff = true;
                    offAtMount = STORAGE_Utils::mountCount();
                    ESP_LOGW(TAG, "SD writes stopped after %u failures: tiles kept in memory only",
                             (unsigned)writeFailures);
                }
            }
        }
    }

    bool start() {
        if (task_) return true;
        if (!body_) body_ = (uint8_t*)heap_caps_malloc(kMaxTileBytes, MALLOC_CAP_SPIRAM);
        if (!body_) return false;
        if (!memBlock_) {
            memBlock_ = (uint8_t*)heap_caps_malloc(kMemBytes, MALLOC_CAP_SPIRAM);
            if (!memBlock_) return false;
        }
        if (!memMutex_) memMutex_ = xSemaphoreCreateMutex();
        if (!memMutex_) return false;
        if (!queue_) queue_ = xQueueCreate(kQueueSize, sizeof(TileRequest));
        if (!queue_) return false;
        if (xTaskCreatePinnedToCoreWithCaps(fetchTask, "TileFetch", kTaskStack, nullptr, 1,
                                            &task_, 0, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT) != pdPASS) {
            task_ = nullptr;
            return false;
        }
        ESP_LOGI(TAG, "Tile download task started on Core 0");
        return true;
    }
}

namespace MapTileFetch {

    void request(uint8_t zoom, int tileX, int tileY, const char* region) {
        if (tileX < 0 || tileY < 0) return;
        if (tileX >= (1 << zoom) || tileY >= (1 << zoom)) return;
        if (Config.display.tileUrl.isEmpty()) return;
        if (!WIFI_Utils::isConnected()) {   // the map may turn Wi-Fi on (loop task)
            wifiWanted_ = true;
            return;
        }

        const uint64_t key = keyOf(zoom, tileX, tileY);
        if (!start()) return;
        xSemaphoreTake(memMutex_, portMAX_DELAY);
        const uint32_t now = millis();
        for (const Attempt& a : attempts_) {
            if (a.key == key && a.timeMs != 0 && now - a.timeMs < kRetryMs) {
                xSemaphoreGive(memMutex_);
                return;
            }
        }

        TileRequest r = {};
        r.zoom = zoom;
        r.x = tileX;
        r.y = tileY;
        snprintf(r.dir, sizeof(r.dir), "%s", (region && region[0]) ? region : MAP_ONLINE_DIR);
        if (xQueueSend(queue_, &r, 0) != pdTRUE) {   // full: asked again on a later render
            xSemaphoreGive(memMutex_);
            return;
        }

        attempts_[attemptNext_] = {key, now ? now : 1};
        attemptNext_ = (attemptNext_ + 1) % kAttempts;
        xSemaphoreGive(memMutex_);
    }

    bool findInMemory(uint8_t zoom, int tileX, int tileY, uint8_t** data, size_t* length) {
        if (!memMutex_ || tileX < 0 || tileY < 0) return false;
        const uint64_t key = keyOf(zoom, tileX, tileY);
        xSemaphoreTake(memMutex_, portMAX_DELAY);
        for (int i = 0; i < kMemTiles; i++) {
            const MemoryTile& t = memTiles_[i];
            if (t.length && t.key == key) {
                *data = memBlock_ + t.offset;
                *length = t.length;
                lastFound_ = i;
                return true;   // lock kept until releaseMemoryTile()
            }
        }
        xSemaphoreGive(memMutex_);
        return false;
    }

    void releaseMemoryTile() {
        // The tile was just displayed: move it to the end of the block, so it
        // is not the next one overwritten (unless it is among the newest).
        if (lastFound_ >= 0) {
            const MemoryTile t = memTiles_[lastFound_];
            if (t.length && memSeq_ - t.seq > kMemTiles / 4)
                appendLocked(t.key, memBlock_ + t.offset, t.length);
            lastFound_ = -1;
        }
        xSemaphoreGive(memMutex_);
    }

    bool takeWifiWanted() {
        if (!wifiWanted_) return false;
        wifiWanted_ = false;
        return true;
    }

    bool takeNewTiles() {
        if (!newTiles_) return false;
        newTiles_ = false;
        return true;
    }

} // namespace MapTileFetch

#endif // USE_LVGL_UI
