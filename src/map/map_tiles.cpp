/* Map tile loading, symbol caching, region discovery
 * Extracted from ui_map_manager.cpp — Étape 2 of refactoring
 */

#ifdef USE_LVGL_UI

// Include order is critical: LVGL (lv_meter.h) uses 'local' as a parameter name.
// PNGdec (zutil.h) defines 'local' as a macro (#define local static).
// LVGL must be included before PNGdec to avoid the macro expansion clash.
// Same include order as ui_map_manager.cpp.
#include <Arduino.h>
#include <sys/stat.h>
#include <dirent.h>
#include <LovyanGFX.hpp>
#include <lvgl.h>           // Must precede PNGdec (lv_meter.h uses 'local' as param name)
#include "map_state.h"      // Must precede PNGdec (zconf.h leaks a GCC optimize pragma)
#include <JPEGDEC.h>
// Undefine macros that conflict between PNGdec and JPEGDEC
#undef INTELSHORT
#undef INTELLONG
#undef MOTOSHORT
#undef MOTOLONG
#include <PNGdec.h>         // Defines 'local' as static — LVGL already parsed above
#include <vector>
#include <climits>
#include <algorithm>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <freertos/queue.h>
#include <freertos/idf_additions.h>
#include <esp_log.h>

#include "map_tiles.h"
#include "map_pmtiles.h"
#include "map_tile_fetch.h"
#include "map_engine.h"
#include "map_coordinate_math.h"
#include "storage_utils.h"
#include "shared_spi_guard.h"
#include "map_internal.h"   // psram_new
#include "ui_map_manager.h"  // For spiMutex, MAP_TILE_SIZE, MAP_SPRITE_SIZE

using namespace MapState;

static const char *TAG = "MapTiles";

// =============================================================================
// File-scope statics — private to map_tiles.cpp
// =============================================================================

// Negative tile cache (tiles not found on SD — avoid repeated lookups)
#define NOT_FOUND_CACHE_SIZE 128
static std::vector<uint64_t> notFoundCache;
static int notFoundCacheIndex = 0;

// Symbol cache in PSRAM
#define SYMBOL_CACHE_SIZE 10
#define SYMBOL_SIZE 24
#define SYMBOL_DATA_SIZE (SYMBOL_SIZE * SYMBOL_SIZE * sizeof(uint16_t) \
                          + SYMBOL_SIZE * SYMBOL_SIZE)  // RGB565 + alpha

static CachedSymbol symbolCache[SYMBOL_CACHE_SIZE];
static uint32_t symbolCacheAccessCounter = 0;
static bool symbolCacheInitialized = false;

// PNG decoder state (file-scope, used only by pngSymbolCallback)
static bool pngFileOpened = false;
static uint8_t* symbolCombinedBuffer = nullptr;  // Target buffer for PNG decode
static PNG* symbolDecoder = nullptr;             // Decoder currently filling symbolCombinedBuffer
// Use the shared PSRAM decoder for symbol loading.

// Tile preload task state
struct TileRequest {
    int tileX;
    int tileY;
    int zoom;
};
static QueueHandle_t tilePreloadQueue = nullptr;
static TaskHandle_t tilePreloadTask = nullptr;
static bool preloadTaskRunning = false;
#define TILE_PRELOAD_QUEUE_SIZE 20

// =============================================================================
// PNG file callbacks (private)
// =============================================================================

static void* pngOpenFile(const char* filename, int32_t* size) {
    pngFileOpened = false;
    FILE* f = fopen(filename, "rb");
    if (!f) return nullptr;
    fseek(f, 0, SEEK_END);
    *size = (int32_t)ftell(f);
    fseek(f, 0, SEEK_SET);
    pngFileOpened = true;
    return f;
}

static void pngCloseFile(void* handle) {
    if (handle) fclose((FILE*)handle);
}

static int32_t pngReadFile(PNGFILE* pFile, uint8_t* pBuf, int32_t iLen) {
    return (int32_t)fread(pBuf, 1, iLen, (FILE*)pFile->fHandle);
}

static int32_t pngSeekFile(PNGFILE* pFile, int32_t iPosition) {
    return (fseek((FILE*)pFile->fHandle, iPosition, SEEK_SET) == 0) ? 1 : 0;
}

static int pngSymbolCallback(PNGDRAW* pDraw) {
    if (!symbolCombinedBuffer) return 1;
    if (pDraw->y >= SYMBOL_SIZE) return 1;  // Clamp oversized PNGs

    const int w = (pDraw->iWidth < SYMBOL_SIZE) ? pDraw->iWidth : SYMBOL_SIZE;
    const size_t rgb565Offset = pDraw->y * SYMBOL_SIZE;
    const size_t alphaOffset  = SYMBOL_SIZE * SYMBOL_SIZE * sizeof(uint16_t)
                              + pDraw->y * SYMBOL_SIZE;

    uint8_t*  alphaRow  = symbolCombinedBuffer + alphaOffset;
    uint16_t* rgb565Row = (uint16_t*)symbolCombinedBuffer + rgb565Offset;

    if (pDraw->iPixelType == PNG_PIXEL_INDEXED) {
        uint8_t* indices = (uint8_t*)pDraw->pPixels;
        uint8_t* palette = (uint8_t*)pDraw->pPalette;

        for (int x = 0; x < w; x++) {
            uint8_t idx = indices[x];
            uint8_t r = palette[idx * 3 + 0];
            uint8_t g = palette[idx * 3 + 1];
            uint8_t b = palette[idx * 3 + 2];
            uint8_t a = pDraw->iHasAlpha ? palette[768 + idx] : 255;
            a = (a > 50) ? 255 : 0;
            uint16_t rgb565 = ((r & 0xF8) << 8) | ((g & 0xFC) << 3) | (b >> 3);
#if LV_COLOR_16_SWAP
            rgb565Row[x] = (rgb565 >> 8) | (rgb565 << 8);
#else
            rgb565Row[x] = rgb565;
#endif
            alphaRow[x] = a;
        }
        for (int x = w; x < SYMBOL_SIZE; x++) { rgb565Row[x] = 0; alphaRow[x] = 0; }
    } else {
        if (pDraw->iHasAlpha) {
            for (int x = 0; x < w; x++) {
                uint8_t a = pDraw->pPixels[x * 4 + 3];
                alphaRow[x] = (a > 50) ? 255 : 0;
            }
            for (int x = w; x < SYMBOL_SIZE; x++) alphaRow[x] = 0;
        } else {
            memset(alphaRow, 255, SYMBOL_SIZE);
        }
#if LV_COLOR_16_SWAP
        symbolDecoder->getLineAsRGB565(pDraw, rgb565Row, PNG_RGB565_BIG_ENDIAN, 0x00000000);
#else
        symbolDecoder->getLineAsRGB565(pDraw, rgb565Row, PNG_RGB565_LITTLE_ENDIAN, 0x00000000);
#endif
    }
    return 1;
}

// =============================================================================
// Tile preload task (private)
// =============================================================================

static void tilePreloadTaskFunc(void* param) {
    ESP_LOGI(TAG, "Tile preload task started on Core 1");
    TileRequest req;

    while (preloadTaskRunning) {
        if (mainThreadLoading) {
            vTaskDelay(pdMS_TO_TICKS(50));
            continue;
        }
        if (xQueueReceive(tilePreloadQueue, &req, pdMS_TO_TICKS(100)) == pdTRUE) {
            if (mainThreadLoading) continue;
            if (MapEngine::findCachedRasterTile(req.zoom, req.tileX, req.tileY) == nullptr) {
                ESP_LOGD(TAG, "Preloading tile %d/%d/%d", req.zoom, req.tileX, req.tileY);
                MapTiles::preloadTileToCache(req.tileX, req.tileY, req.zoom);
            }
        }
    }

    ESP_LOGI(TAG, "Tile preload task stopped");
    vTaskDeleteWithCaps(NULL);
}

// =============================================================================
// MapTiles namespace — public API
// =============================================================================

namespace MapTiles {

    // -------------------------------------------------------------------------
    // Symbol cache
    // -------------------------------------------------------------------------

    void initSymbolCache() {
        for (int i = 0; i < SYMBOL_CACHE_SIZE; i++) {
            symbolCache[i].data = nullptr;
            symbolCache[i].valid = false;
            symbolCache[i].table = 0;
            symbolCache[i].symbol = 0;
            symbolCache[i].lastAccess = 0;
        }
        symbolCacheInitialized = true;
        ESP_LOGI(TAG, "Symbol cache initialized");
    }

    // APRS symbols packed into the firmware (tools/pack_symbols.py)
    extern "C" const uint8_t embeddedSymbols[] asm("_binary_symbols24_bin_start");
    extern "C" const uint8_t embeddedSymbolsEnd[] asm("_binary_symbols24_bin_end");

    static bool findEmbeddedSymbol(char table, char symbol, const uint8_t** data, int* length) {
        const size_t size = embeddedSymbolsEnd - embeddedSymbols;
        if (size < 6 || memcmp(embeddedSymbols, "SYM1", 4) != 0) return false;
        const uint16_t count = embeddedSymbols[4] | (embeddedSymbols[5] << 8);
        for (uint16_t i = 0; i < count; i++) {
            const uint8_t* e = embeddedSymbols + 6 + i * 10;
            if (e + 10 > embeddedSymbolsEnd) return false;
            if (e[0] != (uint8_t)table || e[1] != (uint8_t)symbol) continue;
            const uint32_t offset = e[2] | (e[3] << 8) | (e[4] << 16) | ((uint32_t)e[5] << 24);
            const uint32_t len    = e[6] | (e[7] << 8) | (e[8] << 16) | ((uint32_t)e[9] << 24);
            if (offset + len > size) return false;
            *data = embeddedSymbols + offset;
            *length = (int)len;
            return true;
        }
        return false;
    }

    // Decodes a symbol PNG held in flash; no SD or SPI access
    static uint8_t* loadEmbeddedSymbol(char table, char symbol) {
        const uint8_t* png = nullptr;
        int pngLength = 0;
        if (!findEmbeddedSymbol(table, symbol, &png, &pngLength)) return nullptr;

        const size_t totalSize = SYMBOL_SIZE * SYMBOL_SIZE * (sizeof(uint16_t) + 1);
        uint8_t* combined = (uint8_t*)ps_malloc(totalSize);
        if (!combined) return nullptr;
        memset(combined, 0, totalSize);

        // Own decoder: the shared one may be decoding a tile on the render
        // task at the same moment. Symbols are only loaded from the UI task.
        static PNG* symbolPNG = nullptr;
        if (!symbolPNG) symbolPNG = psram_new<PNG>();
        if (!symbolPNG) { free(combined); return nullptr; }
        symbolCombinedBuffer = combined;
        symbolDecoder = symbolPNG;
        bool ok = false;
        if (symbolPNG->openRAM((uint8_t*)png, pngLength, pngSymbolCallback) == PNG_SUCCESS) {
            ok = symbolPNG->decode(nullptr, 0) == PNG_SUCCESS;
            symbolPNG->close();
        }
        symbolCombinedBuffer = nullptr;
        if (!ok) { free(combined); return nullptr; }
        return combined;
    }

    uint8_t* loadSymbolFromSD(char table, char symbol) {
        // Symbols built into the firmware first; the SD card is only a fallback
        if (uint8_t* embedded = loadEmbeddedSymbol(table, symbol)) return embedded;

        String tableName = (table == '/') ? "primary" : "alternate";
        char hexCode[3];
        snprintf(hexCode, sizeof(hexCode), "%02X", (uint8_t)symbol);
        String path = String(SD_MOUNT_POINT "/LoRa_Tracker/Symbols/") + tableName + "/" + hexCode + ".png";

        if (!STORAGE_Utils::isSDAvailable()) {
            ESP_LOGE(TAG, "SD not available for symbol load");
            return nullptr;
        }

        // PNG open/decode/close is one SD transaction on the shared SPI bus
        SharedSpiGuard spiGuard(pdMS_TO_TICKS(1000));
        if (!spiGuard.acquired()) {
            ESP_LOGW(TAG, "SPI bus busy, symbol load deferred");
            return nullptr;
        }

        const size_t rgb565Size = SYMBOL_SIZE * SYMBOL_SIZE * sizeof(uint16_t);
        const size_t alphaSize  = SYMBOL_SIZE * SYMBOL_SIZE;
        const size_t totalSize  = rgb565Size + alphaSize;

        uint8_t* combined = (uint8_t*)ps_malloc(totalSize);
        if (!combined) {
            ESP_LOGE(TAG, "PSRAM allocation failed for symbol");
            return nullptr;
        }
        memset(combined, 0, totalSize);

        symbolCombinedBuffer = combined;

        MapEngine::initDecoders();
        if (!MapEngine::sharedPNG) {
            free(combined);
            symbolCombinedBuffer = nullptr;
            return nullptr;
        }
        symbolDecoder = MapEngine::sharedPNG;
        int rc = MapEngine::sharedPNG->open(path.c_str(), pngOpenFile, pngCloseFile,
                                pngReadFile, pngSeekFile, pngSymbolCallback);
        if (rc == PNG_SUCCESS && pngFileOpened) {
            MapEngine::sharedPNG->decode(nullptr, 0);
            MapEngine::sharedPNG->close();
        } else {
            // A failed header parse still leaves pngOpenFile's File open —
            // PNGdec does not call the close callback on that path.
            if (pngFileOpened) MapEngine::sharedPNG->close();
            if (rc != PNG_SUCCESS)
                ESP_LOGE(TAG, "PNG open failed rc=%d for %s", rc, path.c_str());
            free(combined);
            symbolCombinedBuffer = nullptr;
            return nullptr;
        }

        symbolCombinedBuffer = nullptr;
        return combined;
    }

    CachedSymbol* getSymbolCacheEntry(char table, char symbol) {
        if (!symbolCacheInitialized) initSymbolCache();

        symbolCacheAccessCounter++;

        // Search existing entry
        for (int i = 0; i < SYMBOL_CACHE_SIZE; i++) {
            if (symbolCache[i].valid &&
                symbolCache[i].table  == table &&
                symbolCache[i].symbol == symbol) {
                symbolCache[i].lastAccess = symbolCacheAccessCounter;
                return &symbolCache[i];
            }
        }

        // Cache miss — find LRU slot
        int lruIdx = 0;
        uint32_t lruTime = symbolCache[0].lastAccess;
        for (int i = 1; i < SYMBOL_CACHE_SIZE; i++) {
            if (!symbolCache[i].valid) { lruIdx = i; break; }
            if (symbolCache[i].lastAccess < lruTime) {
                lruTime = symbolCache[i].lastAccess;
                lruIdx  = i;
            }
        }

        // Evict existing entry if needed
        if (symbolCache[lruIdx].data) {
            free(symbolCache[lruIdx].data);
            symbolCache[lruIdx].data = nullptr;
        }
        symbolCache[lruIdx].valid = false;

        // Load from SD
        uint8_t* data = loadSymbolFromSD(table, symbol);
        if (!data) return nullptr;

        const size_t rgb565Size = SYMBOL_SIZE * SYMBOL_SIZE * sizeof(uint16_t);
        const size_t alphaSize  = SYMBOL_SIZE * SYMBOL_SIZE;

        symbolCache[lruIdx].data       = data;
        symbolCache[lruIdx].valid      = true;
        symbolCache[lruIdx].table      = table;
        symbolCache[lruIdx].symbol     = symbol;
        symbolCache[lruIdx].lastAccess = symbolCacheAccessCounter;

        symbolCache[lruIdx].img_dsc.header.always_zero = 0;
        symbolCache[lruIdx].img_dsc.header.w  = SYMBOL_SIZE;
        symbolCache[lruIdx].img_dsc.header.h  = SYMBOL_SIZE;
        symbolCache[lruIdx].img_dsc.data_size = rgb565Size + alphaSize;
        symbolCache[lruIdx].img_dsc.header.cf = LV_IMG_CF_RGB565A8;
        symbolCache[lruIdx].img_dsc.data      = data;

        return &symbolCache[lruIdx];
    }

    // -------------------------------------------------------------------------
    // Tile loading
    // -------------------------------------------------------------------------

    bool loadTileFromSD(int tileX, int tileY, int zoom,
                        lv_obj_t* canvas, int offsetX, int offsetY) {
        if (spiMutex == NULL) {
            ESP_LOGE(TAG, "spiMutex is NULL, skipping SD access");
            return false;
        }

        // 1. Check cache
        MapEngine::CachedTile* cacheSlot = MapEngine::getRasterCacheSlot(zoom, tileX, tileY);
        if (!cacheSlot) return false;

        if (cacheSlot->isValid) {
            MapEngine::copySpriteToCanvasWithClip(canvas, cacheSlot->sprite, offsetX, offsetY);
            return true;
        }

        // 2. Negative cache
        uint64_t tileHash = cacheSlot->tileHash;
        for (const auto& hash : notFoundCache) {
            if (hash == tileHash) return false;
        }

        // 3. Find tile file on SD
        char path[128], found_path[128] = {0};
        bool found = false;
        struct stat _pst;

        if (map_current_region.isEmpty()) {
            ESP_LOGE(TAG, "loadTileFromSD: region empty, cannot load %d/%d/%d", zoom, tileX, tileY);
            return false;
        }

        if (xSemaphoreTakeRecursive(spiMutex, pdMS_TO_TICKS(1000)) == pdTRUE) {
            if (STORAGE_Utils::isSDAvailable()) {
                const char* region = map_current_region.c_str();
                snprintf(path, sizeof(path), SD_MOUNT_POINT "/LoRa_Tracker/Maps/%s/%d/%d/%d.png",
                         region, zoom, tileX, tileY);
                if (stat(path, &_pst) == 0) { strcpy(found_path, path); found = true; }
                else {
                    snprintf(path, sizeof(path), SD_MOUNT_POINT "/LoRa_Tracker/Maps/%s/%d/%d/%d.jpg",
                             region, zoom, tileX, tileY);
                    if (stat(path, &_pst) == 0) { strcpy(found_path, path); found = true; }
                }
            }
            xSemaphoreGiveRecursive(spiMutex);
        }

        // 4. Not found — add to negative cache
        if (!found) {
            if ((int)notFoundCache.size() < NOT_FOUND_CACHE_SIZE)
                notFoundCache.push_back(tileHash);
            else {
                notFoundCache[notFoundCacheIndex] = tileHash;
                notFoundCacheIndex = (notFoundCacheIndex + 1) % NOT_FOUND_CACHE_SIZE;
            }
            return false;
        }

        // 5. Decode into cache slot sprite
        LGFX_Sprite* tileSprite = cacheSlot->sprite;
        bool decoded = false;
        if (MapEngine::spriteMutex &&
            xSemaphoreTake(MapEngine::spriteMutex, pdMS_TO_TICKS(2000)) == pdTRUE) {
            decoded = MapEngine::renderTile(found_path, 0, 0, *tileSprite, (uint8_t)zoom);
            xSemaphoreGive(MapEngine::spriteMutex);
        }

        if (decoded) {
            MapEngine::copySpriteToCanvasWithClip(canvas, tileSprite, offsetX, offsetY);
            strncpy(cacheSlot->filePath, found_path, sizeof(cacheSlot->filePath) - 1);
            cacheSlot->filePath[sizeof(cacheSlot->filePath) - 1] = '\0';
            cacheSlot->isValid = true;
            return true;
        }
        return false;
    }

    bool preloadTileToCache(int tileX, int tileY, int zoom) {
        MapEngine::CachedTile* cacheSlot = MapEngine::getRasterCacheSlot(zoom, tileX, tileY);
        if (cacheSlot->isValid) return true;

        char path[128], found_path[128] = {0};
        bool found = false;
        struct stat _pst;

        if (spiMutex != NULL && xSemaphoreTakeRecursive(spiMutex, pdMS_TO_TICKS(500)) == pdTRUE) {
            if (STORAGE_Utils::isSDAvailable()) {
                const char* region = map_current_region.c_str();
                snprintf(path, sizeof(path), SD_MOUNT_POINT "/LoRa_Tracker/Maps/%s/%d/%d/%d.png",
                         region, zoom, tileX, tileY);
                if (stat(path, &_pst) == 0) { strcpy(found_path, path); found = true; }
                else {
                    snprintf(path, sizeof(path), SD_MOUNT_POINT "/LoRa_Tracker/Maps/%s/%d/%d/%d.jpg",
                             region, zoom, tileX, tileY);
                    if (stat(path, &_pst) == 0) { strcpy(found_path, path); found = true; }
                }
            }
            xSemaphoreGiveRecursive(spiMutex);
        }

        if (!found) { cacheSlot->isValid = false; return false; }

        LGFX_Sprite* tileSprite = cacheSlot->sprite;
        if (!tileSprite) { cacheSlot->isValid = false; return false; }

        bool success = false;
        if (MapEngine::spriteMutex &&
            xSemaphoreTake(MapEngine::spriteMutex, pdMS_TO_TICKS(2000)) == pdTRUE) {
            success = MapEngine::renderTile(found_path, 0, 0, *tileSprite, (uint8_t)zoom);
            xSemaphoreGive(MapEngine::spriteMutex);
        }

        if (success) {
            strncpy(cacheSlot->filePath, found_path, sizeof(cacheSlot->filePath) - 1);
            cacheSlot->filePath[sizeof(cacheSlot->filePath) - 1] = '\0';
            cacheSlot->isValid = true;
        } else {
            cacheSlot->isValid = false;
        }
        return success;
    }

    // -------------------------------------------------------------------------
    // Tile preload task
    // -------------------------------------------------------------------------

    void startTilePreloadTask() {
        if (tilePreloadTask != nullptr) return;
        static uint8_t* preloadQBuf = nullptr;
        static StaticQueue_t preloadQStruct;
        if (!preloadQBuf) preloadQBuf = (uint8_t*)heap_caps_malloc(TILE_PRELOAD_QUEUE_SIZE * sizeof(TileRequest), MALLOC_CAP_SPIRAM);
        if (tilePreloadQueue == nullptr) {
            if (preloadQBuf) tilePreloadQueue = xQueueCreateStatic(TILE_PRELOAD_QUEUE_SIZE, sizeof(TileRequest), preloadQBuf, &preloadQStruct);
            else tilePreloadQueue = xQueueCreate(TILE_PRELOAD_QUEUE_SIZE, sizeof(TileRequest));
        }
        preloadTaskRunning = true;
        xTaskCreatePinnedToCoreWithCaps(tilePreloadTaskFunc, "TilePreload", 4096,
                                NULL, 1, &tilePreloadTask, 1,
                                MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    }

    void stopTilePreloadTask() {
        if (tilePreloadTask == nullptr) return;
        preloadTaskRunning = false;
        vTaskDelay(pdMS_TO_TICKS(200));  // Wait for task self-delete
        tilePreloadTask = nullptr;
        if (tilePreloadQueue) {
            vQueueDelete(tilePreloadQueue);
            tilePreloadQueue = nullptr;
        }
    }

    // -------------------------------------------------------------------------
    // Region discovery
    // -------------------------------------------------------------------------

    void discoverDefaultPosition() {
        if (map_current_region.isEmpty()) return;

        const int zoom = 6;
        char path[128];
        snprintf(path, sizeof(path), SD_MOUNT_POINT "/LoRa_Tracker/Maps/%s/%d",
                 map_current_region.c_str(), zoom);

        int xMin = INT_MAX, xMax = INT_MIN;
        int yMin = INT_MAX, yMax = INT_MIN;

        if (spiMutex != NULL &&
            xSemaphoreTakeRecursive(spiMutex, pdMS_TO_TICKS(300)) == pdTRUE) {
            if (STORAGE_Utils::isSDAvailable()) {
                DIR* zoomDir = opendir(path);
                if (zoomDir) {
                    struct dirent* xEntry;
                    while ((xEntry = readdir(zoomDir)) != nullptr) {
                        if (xEntry->d_type == DT_DIR) {
                            int tx = atoi(xEntry->d_name);
                            if (tx < xMin) xMin = tx;
                            if (tx > xMax) xMax = tx;
                            char xPath[160];
                            if (snprintf(xPath, sizeof(xPath), "%s/%s", path, xEntry->d_name) >= (int)sizeof(xPath))
                                continue;   // name too long for a tile folder
                            DIR* xDir = opendir(xPath);
                            if (xDir) {
                                struct dirent* yEntry;
                                while ((yEntry = readdir(xDir)) != nullptr) {
                                    if (yEntry->d_type == DT_REG) {
                                        // Strip extension to get Y number
                                        char base[32];
                                        strncpy(base, yEntry->d_name, sizeof(base) - 1);
                                        base[sizeof(base) - 1] = '\0';
                                        char* dot = strrchr(base, '.');
                                        if (dot) *dot = '\0';
                                        int ty = atoi(base);
                                        if (ty < yMin) yMin = ty;
                                        if (ty > yMax) yMax = ty;
                                    }
                                }
                                closedir(xDir);
                            }
                        }
                    }
                    closedir(zoomDir);
                }
            }
            xSemaphoreGiveRecursive(spiMutex);
        }

        if (xMin <= xMax && yMin <= yMax) {
            int cx = (xMin + xMax) / 2;
            int cy = (yMin + yMax) / 2;
            MapMath::tileToLatLon(cx, cy, zoom, &defaultLat, &defaultLon);
            ESP_LOGI(TAG, "Default position from Z%d: %.4f,%.4f (X:%d-%d Y:%d-%d)",
                          zoom, defaultLat, defaultLon, xMin, xMax, yMin, yMax);
        } else {
            ESP_LOGW(TAG, "No Z%d raster tiles found, default 0,0", zoom);
        }
    }

    // Regions: the folders of /LoRa_Tracker/Maps except Online, each with the
    // area it covers: the bounds in its PMTiles archive header (fixed, never
    // grown by downloads), else the extent of its tile folders at their lowest
    // zoom. The region used is the smallest one that contains the map center;
    // none = no region. Downloads go to the region only if it has an archive,
    // else to Online, so a folder-only region never grows.
    struct RegionInfo {
        char  name[64];
        float minLat, minLon, maxLat, maxLon;
        bool  hasArchive;
    };
    static constexpr int kMaxRegions = 8;
    static RegionInfo regions_[kMaxRegions];
    static int  regionCount_ = 0;
    static bool regionsScanned_ = false;
    static bool currentWritable_ = false;

    static int32_t readI32le(const uint8_t* p) {
        return (int32_t)((uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24));
    }

    // Bounds from the PMTiles v3 header: min lon/lat at bytes 102/106, max lon/lat
    // at 110/114, int32 x 1e7. Caller holds the SPI guard.
    static bool archiveBounds(const char* region, RegionInfo& r) {
        char path[160];
        snprintf(path, sizeof(path), SD_MOUNT_POINT "/LoRa_Tracker/Maps/%s/%s.pmtiles", region, region);
        FILE* f = fopen(path, "rb");
        if (!f) return false;
        uint8_t h[127];
        const bool ok = fread(h, 1, sizeof(h), f) == sizeof(h);
        fclose(f);
        if (!ok || memcmp(h, "PMTiles", 7) != 0 || h[7] != 3) return false;
        r.minLon = readI32le(h + 102) / 1e7f;
        r.minLat = readI32le(h + 106) / 1e7f;
        r.maxLon = readI32le(h + 110) / 1e7f;
        r.maxLat = readI32le(h + 114) / 1e7f;
        return r.minLat < r.maxLat && r.minLon < r.maxLon;
    }

    // Bounds from the tile folders at their lowest zoom. Caller holds the SPI guard.
    static bool folderBounds(const char* region, RegionInfo& r) {
        char path[160];
        snprintf(path, sizeof(path), SD_MOUNT_POINT "/LoRa_Tracker/Maps/%s", region);
        DIR* d = opendir(path);
        if (!d) return false;
        int zoom = INT_MAX;
        struct dirent* e;
        while ((e = readdir(d)) != nullptr) {
            if (e->d_type == DT_DIR && e->d_name[0] >= '0' && e->d_name[0] <= '9') {
                const int z = atoi(e->d_name);
                if (z < zoom) zoom = z;
            }
        }
        closedir(d);
        if (zoom == INT_MAX || zoom > 20) return false;

        snprintf(path, sizeof(path), SD_MOUNT_POINT "/LoRa_Tracker/Maps/%s/%d", region, zoom);
        int xMin = INT_MAX, xMax = INT_MIN, yMin = INT_MAX, yMax = INT_MIN;
        DIR* zd = opendir(path);
        if (!zd) return false;
        while ((e = readdir(zd)) != nullptr) {
            if (e->d_type != DT_DIR || e->d_name[0] < '0' || e->d_name[0] > '9') continue;
            const int x = atoi(e->d_name);
            char xPath[192];
            if (snprintf(xPath, sizeof(xPath), "%s/%s", path, e->d_name) >= (int)sizeof(xPath)) continue;
            DIR* xd = opendir(xPath);
            if (!xd) continue;
            struct dirent* ye;
            while ((ye = readdir(xd)) != nullptr) {
                if (ye->d_type != DT_REG || ye->d_name[0] < '0' || ye->d_name[0] > '9') continue;
                const int y = atoi(ye->d_name);
                if (x < xMin) xMin = x;
                if (x > xMax) xMax = x;
                if (y < yMin) yMin = y;
                if (y > yMax) yMax = y;
            }
            closedir(xd);
        }
        closedir(zd);
        if (xMin > xMax) return false;
        // Tile corners: top-left of the first tile, bottom-right of the last
        MapMath::tileToLatLon(xMin, yMin, zoom, &r.maxLat, &r.minLon);
        MapMath::tileToLatLon(xMax + 1, yMax + 1, zoom, &r.minLat, &r.maxLon);
        return r.minLat < r.maxLat && r.minLon < r.maxLon;
    }

    static void scanRegions() {
        regionCount_ = 0;
        regionsScanned_ = true;
        SharedSpiGuard spiGuard(pdMS_TO_TICKS(1000));
        if (!spiGuard.acquired() || !STORAGE_Utils::isSDAvailable()) return;
        DIR* mapsDir = opendir(SD_MOUNT_POINT "/LoRa_Tracker/Maps");
        if (!mapsDir) {
            ESP_LOGW(TAG, "No /LoRa_Tracker/Maps folder");
            return;
        }
        struct dirent* entry;
        while ((entry = readdir(mapsDir)) != nullptr && regionCount_ < kMaxRegions) {
            if (entry->d_type != DT_DIR || entry->d_name[0] == '.' ||
                strcmp(entry->d_name, MAP_ONLINE_DIR) == 0) continue;   // downloaded tiles, not a region
            RegionInfo& r = regions_[regionCount_];
            const size_t nameLen = strlen(entry->d_name);
            if (nameLen >= sizeof(r.name)) {
                ESP_LOGW(TAG, "Region '%s' ignored: folder name exceeds %u bytes",
                         entry->d_name, (unsigned)(sizeof(r.name) - 1));
                continue;
            }
            memcpy(r.name, entry->d_name, nameLen + 1);
            // Area = archive bounds; the folder extent only for a region without archive
            r.hasArchive = archiveBounds(r.name, r);
            if (!r.hasArchive && !folderBounds(r.name, r)) {
                ESP_LOGW(TAG, "Region %s: no archive and no tiles, ignored", r.name);
                continue;
            }
            ESP_LOGI(TAG, "Region %s (%s): lat %.3f..%.3f lon %.3f..%.3f", r.name,
                     r.hasArchive ? "archive" : "folders, read only",
                     r.minLat, r.maxLat, r.minLon, r.maxLon);
            regionCount_++;
        }
        closedir(mapsDir);
    }

    bool currentRegionWritable() {
        return currentWritable_;
    }

    void forgetRegions() {
        regionsScanned_ = false;
        regionCount_ = 0;
        currentWritable_ = false;
        if (MapEngine::spriteMutex &&
            xSemaphoreTake(MapEngine::spriteMutex, pdMS_TO_TICKS(500)) == pdTRUE) {
            MapPmTiles::reset();
            xSemaphoreGive(MapEngine::spriteMutex);
        }
        map_current_region = "";
    }

    bool updateRegionForCenter(float lat, float lon) {
        if (!regionsScanned_) scanRegions();
        int chosen = -1;
        if (lat == 0.0f && lon == 0.0f) {
            if (regionCount_ > 0) chosen = 0;   // no position yet: first region
        } else {
            float bestArea = 0.0f;
            for (int i = 0; i < regionCount_; i++) {
                const RegionInfo& r = regions_[i];
                if (lat < r.minLat || lat > r.maxLat || lon < r.minLon || lon > r.maxLon) continue;
                const float area = (r.maxLat - r.minLat) * (r.maxLon - r.minLon);
                if (chosen < 0 || area < bestArea) { chosen = i; bestArea = area; }   // smallest wins
            }
        }
        const char* name = chosen >= 0 ? regions_[chosen].name : "";
        currentWritable_ = chosen >= 0 && regions_[chosen].hasArchive;
        if (map_current_region == name) return false;

        // The render task reads the archive under spriteMutex: switch only when
        // it is free, else keep the current region until the next redraw.
        // No mutex yet: the render task is not running.
        if (MapEngine::spriteMutex) {
            if (xSemaphoreTake(MapEngine::spriteMutex, pdMS_TO_TICKS(500)) != pdTRUE) return false;
            MapPmTiles::reset();
            xSemaphoreGive(MapEngine::spriteMutex);
        } else {
            MapPmTiles::reset();
        }
        map_current_region = name;
        MapPmTiles::open(name);
        switchToRasterZoomTable();
        ESP_LOGI(TAG, "Region now '%s' (archive %s)", name, MapPmTiles::isReady() ? "yes" : "no");
        return true;
    }

    // -------------------------------------------------------------------------
    // Zoom table & center tile
    // -------------------------------------------------------------------------

    void switchZoomTable(const int* newTable, int newCount) {
        map_available_zooms = newTable;
        map_zoom_count = newCount;
        int bestIdx = 0;
        int bestDiff = abs(map_current_zoom - newTable[0]);
        for (int i = 1; i < newCount; i++) {
            int diff = abs(map_current_zoom - newTable[i]);
            if (diff < bestDiff) { bestDiff = diff; bestIdx = i; }
        }
        map_zoom_index = bestIdx;
        map_current_zoom = newTable[bestIdx];
    }

    // Raster zoom table: the region PMTiles archive's range when one is open,
    // else the fixed raster table. Switched only when it differs.
    void switchToRasterZoomTable() {
        int count = raster_zoom_count;
        const int* table = MapPmTiles::isReady() ? MapPmTiles::zoomTable(&count) : raster_zooms;
        if (map_available_zooms != table) switchZoomTable(table, count);
    }

    void initCenterTileFromLatLon(float lat, float lon) {
        MapMath::latLonToTile(lat, lon, map_current_zoom, &centerTileX, &centerTileY);
        renderTileX = centerTileX;
        renderTileY = centerTileY;
        map_center_lat = lat;
        map_center_lon = lon;
    }

} // namespace MapTiles

#endif // USE_LVGL_UI
