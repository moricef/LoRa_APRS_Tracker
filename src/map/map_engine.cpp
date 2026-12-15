/* Map rendering engine for T-Deck Plus
 * Raster tile decoding, viewport compositing and caching.
 */
#ifdef USE_LVGL_UI

#include "map_engine.h"
#include "map_pmtiles.h"
#include "map_tile_fetch.h"
#include "map_tiles.h"
#include "map_heat.h"
#include "configuration.h"
extern Configuration Config;
#include "map_internal.h"
#include "ui_map_manager.h"
#include "sd_logger.h"
#include <esp_log.h>
#include <JPEGDEC.h>
#undef INTELSHORT
#undef INTELLONG
#undef MOTOSHORT
#undef MOTOLONG
#include <PNGdec.h>
#include "storage_utils.h"
#include "shared_spi_guard.h"
#include <sys/stat.h>
#include <esp_task_wdt.h>
#include <freertos/idf_additions.h>
#include <algorithm>
#include <climits>
#include <cmath>
#include <new>

// Global sprite pointer for raster decoder callbacks
static LGFX_Sprite* targetSprite_ = nullptr;

static const char *TAG = "MapEngine";

namespace MapEngine {

    const char* TAG_ENGINE = TAG;

    // Handles for the asynchronous rendering system
    QueueHandle_t mapRenderQueue = nullptr;
    SemaphoreHandle_t spriteMutex = nullptr;
    static TaskHandle_t mapRenderTaskHandle = nullptr;
    static lv_obj_t* canvas_to_invalidate_ = nullptr;

    // Render lock: held for the entire renderRasterViewport() duration.
    // clearTileCache defers when this is held.
    SemaphoreHandle_t renderLock = nullptr;
    volatile bool renderActive_ = false;
    static volatile bool renderPending_ = false;   // Request queued, not yet started
    volatile bool deferredClearRequested = false;

    bool isRenderActive() { return renderActive_ || renderPending_; }

    // Async viewport rendering
    EventGroupHandle_t mapEventGroup = nullptr;
    QueueHandle_t viewportRenderQueue = nullptr;
    volatile int lastRenderedTileX = 0;
    volatile int lastRenderedTileY = 0;
    volatile uint8_t lastRenderedZoom = 0;

    // --- RASTER TILE CACHE (STATIC POOL) ---
    static LGFX_Sprite* _tileSpritePool[RASTER_TILE_CACHE_SIZE] = {nullptr};
    static std::vector<CachedTile> _tileCache;
    static bool _isRasterCacheInitialized = false;
    static uint32_t _rasterCacheAccessCounter = 0;

    static LovyanGFX* _gfx = nullptr;

    // LVGL async call to invalidate the map canvas from another thread
    static void invalidate_map_canvas_cb(void* user_data) {
        lv_obj_t* canvas = (lv_obj_t*)user_data;
        if (canvas) {
            lv_obj_invalidate(canvas);
        }
    }

    // --- RASTER DECODING ENGINE ---
    PNG* sharedPNG = nullptr;
    JPEGDEC* sharedJPEG = nullptr;

    void initDecoders() {
        if (!sharedPNG) sharedPNG = psram_new<PNG>();
        if (!sharedJPEG) sharedJPEG = psram_new<JPEGDEC>();
        if (!sharedPNG || !sharedJPEG)
            ESP_LOGE(TAG, "Image decoder PSRAM allocation failed");
    }

    // Set by rasterOpenFile when it actually handed a File back to the decoder.
    // PNGdec's open() returns 0 both for "open callback failed" and for
    // PNG_SUCCESS, so this flag is what tells the two apart — and it tells us
    // whether a File is still outstanding and must be closed. Same technique
    // as pngFileOpened in map_tiles.cpp.
    static bool rasterFileOpened = false;

    // Generic file callbacks for raster decoders (POSIX FILE*)
    static void* rasterOpenFile(const char* filename, int32_t* size) {
        rasterFileOpened = false;
        FILE* f = fopen(filename, "rb");
        if (!f) return nullptr;
        fseek(f, 0, SEEK_END);
        *size = (int32_t)ftell(f);
        fseek(f, 0, SEEK_SET);
        rasterFileOpened = true;
        return f;
    }

    static void rasterCloseFile(void* handle) {
        if (handle) fclose((FILE*)handle);
        rasterFileOpened = false;
    }

    static int32_t rasterReadFile(void* handle, uint8_t* pBuf, int32_t iLen) {
        return (int32_t)fread(pBuf, 1, iLen, (FILE*)handle);
    }

    static int32_t rasterReadFileJPEG(JPEGFILE* pFile, uint8_t* pBuf, int32_t iLen) {
        return rasterReadFile(pFile->fHandle, pBuf, iLen);
    }

    static int32_t rasterReadFilePNG(PNGFILE* pFile, uint8_t* pBuf, int32_t iLen) {
        return rasterReadFile(pFile->fHandle, pBuf, iLen);
    }

    static int32_t rasterSeekFile(void* handle, int32_t iPosition) {
        return (fseek((FILE*)handle, iPosition, SEEK_SET) == 0) ? 1 : 0;
    }

    static int32_t rasterSeekFileJPEG(JPEGFILE* pFile, int32_t iPosition) {
        return rasterSeekFile(pFile->fHandle, iPosition);
    }

    static int32_t rasterSeekFilePNG(PNGFILE* pFile, int32_t iPosition) {
        return rasterSeekFile(pFile->fHandle, iPosition);
    }

    // JPEG draw callback
    static int jpegDrawCallback(JPEGDRAW* pDraw) {
        if (!targetSprite_) return 0;
        targetSprite_->pushImage(pDraw->x, pDraw->y, pDraw->iWidth, pDraw->iHeight, pDraw->pPixels);
        return 1;
    }

    // PNG draw callback
    static int pngDrawCallback(PNGDRAW* pDraw) {
        if (!targetSprite_) return 0;
        uint16_t* pfb = (uint16_t*)targetSprite_->getBuffer();
        if(pfb) {
            uint16_t* pLine = pfb + (pDraw->y * MAP_TILE_SIZE);
            sharedPNG->getLineAsRGB565(pDraw, pLine, PNG_RGB565_LITTLE_ENDIAN, 0xffffffff);
        }
        return 1;
    }

    // Raster renderers
    static bool renderJPGRaster(const char* path, LGFX_Sprite& map) {
        if (!sharedJPEG) return false;
        targetSprite_ = &map;
        bool success = false;
        if (xSemaphoreTakeRecursive(spiMutex, pdMS_TO_TICKS(1000)) == pdTRUE) {
            // JPEGDEC really does use 1 = success (unlike PNGdec), so this
            // comparison is correct. The close-on-failure handling is not:
            // a failed header parse still leaves rasterOpenFile's File open.
            if (sharedJPEG->open(path, rasterOpenFile, rasterCloseFile, rasterReadFileJPEG, rasterSeekFileJPEG, jpegDrawCallback) == 1) {
                sharedJPEG->setPixelType(RGB565_LITTLE_ENDIAN);
                if (sharedJPEG->decode(0, 0, 0) == 1) success = true;
                sharedJPEG->close();
            } else if (rasterFileOpened) {
                sharedJPEG->close();
            }
            xSemaphoreGiveRecursive(spiMutex);
        }
        targetSprite_ = nullptr;
        return success;
    }

    static bool renderPNGRaster(const char* path, LGFX_Sprite& map) {
        if (!sharedPNG) return false;
        targetSprite_ = &map;
        bool success = false;
        if (xSemaphoreTakeRecursive(spiMutex, pdMS_TO_TICKS(1000)) == pdTRUE) {
            // PNGdec reports success as PNG_SUCCESS (0) and failure as a
            // non-zero error code — the opposite of JPEGDEC's 1 = success.
            // Comparing against 1 here silently skipped every decode (map
            // always rendered empty) and, because png.close() lives inside
            // that branch, leaked the File/descriptor opened by
            // rasterOpenFile on every single tile.
            int rc = sharedPNG->open(path, rasterOpenFile, rasterCloseFile,
                              rasterReadFilePNG, rasterSeekFilePNG, pngDrawCallback);
            if (rc == PNG_SUCCESS && rasterFileOpened) {
                success = (sharedPNG->decode(nullptr, 0) == PNG_SUCCESS);
                sharedPNG->close();
            } else {
                // open() may have taken a File before failing in the header
                // parse; it never calls the close callback itself, so close
                // here or the descriptor is gone for the rest of the session.
                if (rasterFileOpened) sharedPNG->close();
                ESP_LOGE(TAG, "PNG open failed rc=%d for %s", rc, path);
            }
            xSemaphoreGiveRecursive(spiMutex);
        }
        targetSprite_ = nullptr;
        return success;
    }

    // Background task on Core 0: raster viewport compositing + single raster tile decoding
    static void mapRenderTask(void* param) {
        RenderRequest request;
        ViewportRenderRequest viewReq;
        ESP_LOGI(TAG, "Render task started on Core 0");
        esp_task_wdt_add(NULL);  // Subscribe this task to WDT (renderers call esp_task_wdt_reset())

        while (true) {
            esp_task_wdt_reset();

            // Priority: viewport requests (latest-wins — drain queue)
            if (viewportRenderQueue && xQueueReceive(viewportRenderQueue, &viewReq, 0) == pdTRUE) {
                ViewportRenderRequest latest = viewReq;
                while (xQueueReceive(viewportRenderQueue, &latest, 0) == pdTRUE) {}

                renderPending_ = false;

                // Process deferred clear BEFORE rendering (not after)
                if (deferredClearRequested) {
                    deferredClearRequested = false;
                    ESP_LOGI(TAG, "Processing deferred clearTileCache (pre-render)");
                    clearTileCache();
                }

                xEventGroupClearBits(mapEventGroup, MAP_EVENT_RENDER_DONE);

                ESP_LOGD(TAG, "Async raster render: Z%d (%.4f, %.4f)",
                              latest.zoom, latest.centerLat, latest.centerLon);
                SD_Logger::updateCrashContext("MAP_RASTER", latest.centerLat, latest.centerLon);
                renderRasterViewport(latest.centerLat, latest.centerLon, latest.zoom,
                                     *latest.targetSprite, latest.region);
                SD_Logger::updateCrashContext("MAP_IDLE", latest.centerLat, latest.centerLon);

                lastRenderedTileX = latest.centerTileX;
                lastRenderedTileY = latest.centerTileY;
                lastRenderedZoom = latest.zoom;
                xEventGroupSetBits(mapEventGroup, MAP_EVENT_RENDER_DONE);
                continue;
            }

            // Raster tile requests (50ms timeout to re-check the viewport queue promptly)
            if (xQueueReceive(mapRenderQueue, &request, pdMS_TO_TICKS(50)) == pdTRUE) {
                // Background loading for individual tiles (legacy path)
                CachedTile* slot = getRasterCacheSlot(request.zoom, request.tileX, request.tileY);
                if (slot && !slot->isValid) {
                    bool success = false;
                    if (xSemaphoreTake(spriteMutex, portMAX_DELAY) == pdTRUE) {
                        success = renderTile(request.path, 0, 0, *slot->sprite, (uint8_t)request.zoom);
                        xSemaphoreGive(spriteMutex);
                    }

                    if (success) {
                        strncpy(slot->filePath, request.path, sizeof(slot->filePath) - 1);
                        slot->filePath[sizeof(slot->filePath) - 1] = '\0';
                        slot->isValid = true;
                    }
                    lv_async_call(invalidate_map_canvas_cb, canvas_to_invalidate_);
                }
            }
        }
    }

    void stopRenderTask() {
        // Wait for any active render to finish before killing the task
        if (renderLock) {
            xSemaphoreTake(renderLock, pdMS_TO_TICKS(15000));
            xSemaphoreGive(renderLock);
        }
        renderPending_ = false;
        renderActive_ = false;

        if (mapRenderTaskHandle) {
            esp_task_wdt_delete(mapRenderTaskHandle);
            vTaskDeleteWithCaps(mapRenderTaskHandle);
            mapRenderTaskHandle = nullptr;
        }
        if (mapRenderQueue) {
            vQueueDelete(mapRenderQueue);
            mapRenderQueue = nullptr;
        }
        if (viewportRenderQueue) {
            vQueueDelete(viewportRenderQueue);
            viewportRenderQueue = nullptr;
        }
        if (mapEventGroup) {
            vEventGroupDelete(mapEventGroup);
            mapEventGroup = nullptr;
        }
        if (spriteMutex) {
            vSemaphoreDelete(spriteMutex);
            spriteMutex = nullptr;
        }
        canvas_to_invalidate_ = nullptr;
        ESP_LOGI(TAG, "Render task stopped.");
    }

    void enqueueViewportRender(const ViewportRenderRequest& req) {
        if (!viewportRenderQueue) return;
        renderPending_ = true;
        xQueueOverwrite(viewportRenderQueue, &req);
    }

    void startRenderTask(lv_obj_t* canvas_to_invalidate) {
        if (mapRenderTaskHandle) return;

        canvas_to_invalidate_ = canvas_to_invalidate;
        if (!renderLock) renderLock = xSemaphoreCreateMutex();
        spriteMutex = xSemaphoreCreateMutex();
        static uint8_t* mapRenderQBuf = nullptr;
        static StaticQueue_t mapRenderQStruct;
        if (!mapRenderQBuf) mapRenderQBuf = (uint8_t*)heap_caps_malloc(10 * sizeof(RenderRequest), MALLOC_CAP_SPIRAM);
        if (mapRenderQBuf) mapRenderQueue = xQueueCreateStatic(10, sizeof(RenderRequest), mapRenderQBuf, &mapRenderQStruct);
        else mapRenderQueue = xQueueCreate(10, sizeof(RenderRequest));

        static uint8_t* viewRenderQBuf = nullptr;
        static StaticQueue_t viewRenderQStruct;
        if (!viewRenderQBuf) viewRenderQBuf = (uint8_t*)heap_caps_malloc(sizeof(ViewportRenderRequest), MALLOC_CAP_SPIRAM);
        if (viewRenderQBuf) viewportRenderQueue = xQueueCreateStatic(1, sizeof(ViewportRenderRequest), viewRenderQBuf, &viewRenderQStruct);
        else viewportRenderQueue = xQueueCreate(1, sizeof(ViewportRenderRequest));
        mapEventGroup = xEventGroupCreate();

        xTaskCreatePinnedToCoreWithCaps(
            mapRenderTask,
            "MapRender",
            16384,  // PNG/JPEG decoding
            NULL,
            1, // Low priority
            &mapRenderTaskHandle,
            0,  // Core 0
            MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT
        );
    }

    // Initialize the raster tile cache (static sprite pool, allocated once)
    void initTileCache(LovyanGFX* gfx) {
        if (!_gfx) _gfx = gfx;

        // --- Raster Cache Pool Allocation (once) ---
        if (!_isRasterCacheInitialized) {
            ESP_LOGI(TAG, "Initializing static raster tile pool (%d sprites)...", RASTER_TILE_CACHE_SIZE);
            for (int i = 0; i < RASTER_TILE_CACHE_SIZE; ++i) {
                if (_tileSpritePool[i] == nullptr) {
                    _tileSpritePool[i] = psram_new<LGFX_Sprite>(gfx);
                    if (!_tileSpritePool[i]) {
                        ESP_LOGE(TAG, "Failed to allocate sprite %d in pool", i);
                        return; // Abort
                    }
                    _tileSpritePool[i]->setPsram(true);
                    _tileSpritePool[i]->setColorDepth(16);
                    if (!_tileSpritePool[i]->createSprite(MAP_TILE_SIZE, MAP_TILE_SIZE)) {
                        ESP_LOGE(TAG, "Failed to create sprite %d in pool (PSRAM)", i);
                        psram_delete(_tileSpritePool[i]);
                        _tileSpritePool[i] = nullptr;
                        return; // Abort
                    }
                }
            }

            _tileCache.resize(RASTER_TILE_CACHE_SIZE);
            for (int i = 0; i < RASTER_TILE_CACHE_SIZE; ++i) {
                _tileCache[i].sprite = _tileSpritePool[i];
                _tileCache[i].isValid = false;
            }
            _isRasterCacheInitialized = true;
            ESP_LOGI(TAG, "Raster tile pool initialized.");
        }

        // Create render lock once (persists for the entire session)
        if (!renderLock) {
            renderLock = xSemaphoreCreateMutex();
        }

        // Invalidate all raster tiles
        for (auto& cachedTile : _tileCache) {
            cachedTile.isValid = false;
        }
        _rasterCacheAccessCounter = 0;

        ESP_LOGI(TAG, "Cache %d raster tiles", RASTER_TILE_CACHE_SIZE);
    }

    void clearTileCache() {
        // Defer if render is active or queued on Core 0
        if (isRenderActive()) {
            deferredClearRequested = true;
            ESP_LOGW(TAG, "clearTileCache deferred (render active/pending)");
            return;
        }
        if (renderLock && xSemaphoreTake(renderLock, 0) != pdTRUE) {
            deferredClearRequested = true;
            ESP_LOGW(TAG, "clearTileCache deferred (render lock held)");
            return;
        }
        // Invalidate all raster tiles instead of deleting them
        if (_isRasterCacheInitialized) {
            for (auto& cachedTile : _tileCache) {
                cachedTile.isValid = false;
            }
            _rasterCacheAccessCounter = 0;
            ESP_LOGD(TAG, "Raster tile cache invalidated.");
        }

        if (renderLock) xSemaphoreGive(renderLock);
    }

    CachedTile* getRasterCacheSlot(int zoom, int tileX, int tileY) {
        if (!_isRasterCacheInitialized) {
            ESP_LOGE(TAG, "getRasterCacheSlot called before cache is initialized!");
            return nullptr;
        }
    
        uint64_t tileHash = (static_cast<uint64_t>(zoom) << 40) | (static_cast<uint64_t>(tileX) << 20) | static_cast<uint64_t>(tileY);

        // 1. Check for cache hit
        for (auto& tile : _tileCache) {
            if (tile.isValid && tile.tileHash == tileHash) {
                tile.lastAccess = ++_rasterCacheAccessCounter;
                return &tile;
            }
        }

        // 2. Cache miss, find a free slot
        for (auto& tile : _tileCache) {
            if (!tile.isValid) {
                tile.tileHash = tileHash;
                tile.lastAccess = ++_rasterCacheAccessCounter;
                tile.filePath[0] = '\0';
                // isValid is still false, caller must set it to true after loading
                return &tile;
            }
        }

        // 3. Cache full, evict LRU
        auto lruIt = std::min_element(_tileCache.begin(), _tileCache.end(),
            [](const CachedTile& a, const CachedTile& b) {
                return a.lastAccess < b.lastAccess;
        });

        ESP_LOGD(TAG, "Evicting raster tile: %s", lruIt->filePath);
        lruIt->isValid = false; // Mark as invalid for the caller to fill
        lruIt->tileHash = tileHash;
        lruIt->lastAccess = ++_rasterCacheAccessCounter;
        lruIt->filePath[0] = '\0';
        
        return &(*lruIt);
    }

    LGFX_Sprite* findCachedRasterTile(int zoom, int tileX, int tileY) {
        if (!_isRasterCacheInitialized) return nullptr;

        uint64_t tileHash = (static_cast<uint64_t>(zoom) << 40) | (static_cast<uint64_t>(tileX) << 20) | static_cast<uint64_t>(tileY);

        for (auto& tile : _tileCache) {
            if (tile.isValid && tile.tileHash == tileHash) {
                tile.lastAccess = ++_rasterCacheAccessCounter;
                return tile.sprite;
            }
        }
        return nullptr;
    }
    
    // Helper function to safely copy a sprite to the canvas with clipping
    void copySpriteToCanvasWithClip(lv_obj_t* canvas, LGFX_Sprite* sprite, int offsetX, int offsetY) {
        if (!canvas || !sprite || spriteMutex == NULL) return;

        if (xSemaphoreTake(spriteMutex, pdMS_TO_TICKS(50)) == pdTRUE) {
            if (sprite->getBuffer() == nullptr) {
                xSemaphoreGive(spriteMutex);
                return;
            }

            int src_x = 0;
            int src_y = 0;
            int dest_x = offsetX;
            int dest_y = offsetY;
            int copy_w = MAP_TILE_SIZE;
            int copy_h = MAP_TILE_SIZE;

            if (dest_x < 0) {
                src_x = -dest_x;
                copy_w += dest_x;
                dest_x = 0;
            }
            if (dest_y < 0) {
                src_y = -dest_y;
                copy_h += dest_y;
                dest_y = 0;
            }
            if (dest_x + copy_w > MAP_SPRITE_SIZE) {
                copy_w = MAP_SPRITE_SIZE - dest_x;
            }
            if (dest_y + copy_h > MAP_SPRITE_SIZE) {
                copy_h = MAP_SPRITE_SIZE - dest_y;
            }

            if (copy_w > 0 && copy_h > 0) {
                uint16_t* src_buf = (uint16_t*)sprite->getBuffer();
                lv_color_t* dest_buf = MapState::map_canvas_buf;

                for (int y = 0; y < copy_h; y++) {
                    uint16_t* src_ptr = src_buf + ((src_y + y) * MAP_TILE_SIZE) + src_x;
                    lv_color_t* dest_ptr = dest_buf + ((dest_y + y) * MAP_SPRITE_SIZE) + dest_x;
#if LV_COLOR_16_SWAP
                    // LGFX sprites are little-endian RGB565, LVGL canvas is big-endian
                    uint16_t* dp = (uint16_t*)dest_ptr;
                    for (int x = 0; x < copy_w; x++) {
                        uint16_t px = src_ptr[x];
                        dp[x] = (px >> 8) | (px << 8);
                    }
#else
                    memcpy(dest_ptr, src_ptr, copy_w * sizeof(lv_color_t));
#endif
                }
            }
            xSemaphoreGive(spriteMutex);
        }
    }

    // =========================================================================
    // Raster viewport compositing (runs on Core 0)
    // Loads 3×3 tile grid from cache/SD, composites into target sprite.
    // =========================================================================
    bool renderRasterViewport(float centerLat, float centerLon, uint8_t zoom,
                              LGFX_Sprite &map, const char* region) {
        if (!region) region = "";   // no region: archive and region folders skipped, Online still used

        // Acquire render lock — prevents clearTileCache during render
        if (renderLock) xSemaphoreTake(renderLock, portMAX_DELAY);
        renderActive_ = true;

        uint64_t startTime = esp_timer_get_time();
        int viewportW = map.width();
        int viewportH = map.height();

        // Calculate center tile and sub-tile offset (same as redraw_map_canvas)
        int n = 1 << zoom;
        float tileXf = (centerLon + 180.0f) / 360.0f * n;
        float latRad = centerLat * PI / 180.0f;
        float tileYf = (1.0f - log(tan(latRad) + 1.0f / cos(latRad)) / PI) / 2.0f * n;

        int centerTileX = (int)tileXf;
        int centerTileY = (int)tileYf;
        int subTileOffsetX = (int)((tileXf - centerTileX) * MAP_TILE_SIZE);
        int subTileOffsetY = (int)((tileYf - centerTileY) * MAP_TILE_SIZE);

        // Fill background (dark teal — same as raster canvas clear)
        map.fillSprite(map.color565(0x2F, 0x4F, 0x4F));

        int tilesLoaded = 0;

        // Direct sprite-to-sprite buffer copy with clipping (bypasses LGFX pipeline)
        auto blitTileToViewport = [&](LGFX_Sprite* src, int dstX, int dstY) {
            int sx = 0, sy = 0;
            int w = MAP_TILE_SIZE, h = MAP_TILE_SIZE;
            if (dstX < 0) { sx = -dstX; w += dstX; dstX = 0; }
            if (dstY < 0) { sy = -dstY; h += dstY; dstY = 0; }
            if (dstX + w > viewportW) w = viewportW - dstX;
            if (dstY + h > viewportH) h = viewportH - dstY;
            if (w <= 0 || h <= 0) return;
            uint16_t* srcBuf = (uint16_t*)src->getBuffer();
            uint16_t* dstBuf = (uint16_t*)map.getBuffer();
            for (int y = 0; y < h; y++) {
                memcpy(dstBuf + (dstY + y) * viewportW + dstX,
                       srcBuf + (sy + y) * MAP_TILE_SIZE + sx,
                       w * sizeof(uint16_t));
            }
        };

        // Load 3×3 grid around center tile
        for (int dy = -1; dy <= 1; dy++) {
            for (int dx = -1; dx <= 1; dx++) {
                esp_task_wdt_reset();
                vTaskDelay(1);  // Yield Core 0 for WiFi/BLE between tiles

                int tileX = centerTileX + dx;
                int tileY = centerTileY + dy;
                int offsetX = viewportW / 2 - subTileOffsetX + dx * MAP_TILE_SIZE;
                int offsetY = viewportH / 2 - subTileOffsetY + dy * MAP_TILE_SIZE;

                // Skip tiles completely outside viewport
                if (offsetX + MAP_TILE_SIZE <= 0 || offsetX >= viewportW) continue;
                if (offsetY + MAP_TILE_SIZE <= 0 || offsetY >= viewportH) continue;

                // Cache hit
                if (LGFX_Sprite* cached = findCachedRasterTile(zoom, tileX, tileY)) {
                    blitTileToViewport(cached, offsetX, offsetY);
                    tilesLoaded++;
                    continue;
                }

                // A cache slot is taken only when there is a tile to decode into
                // it: a tile still missing (being downloaded) never evicts one
                // already decoded. Caller holds spriteMutex.
                auto decodeIntoSlot = [&](const char* source, auto decode) -> bool {
                    MapEngine::CachedTile* slot = getRasterCacheSlot(zoom, tileX, tileY);
                    if (!slot) return false;
                    if (!decode(*slot->sprite)) {
                        slot->isValid = false;
                        return false;
                    }
                    blitTileToViewport(slot->sprite, offsetX, offsetY);
                    snprintf(slot->filePath, sizeof(slot->filePath), "%s", source);
                    slot->isValid = true;
                    tilesLoaded++;
                    return true;
                };
                char source[128];

                // --- Region PMTiles archive first ---
                if (MapPmTiles::isReady() &&
                    xSemaphoreTake(spriteMutex, pdMS_TO_TICKS(2000)) == pdTRUE) {
                    uint8_t* tileData = nullptr;
                    size_t tileLength = 0;
                    bool decoded = false;
                    if (MapPmTiles::readTile(zoom, tileX, tileY, &tileData, &tileLength)) {
                        snprintf(source, sizeof(source), "pmtiles %d/%d/%d", zoom, tileX, tileY);
                        decoded = decodeIntoSlot(source, [&](LGFX_Sprite& sprite) {
                            return renderTileFromMemory(tileData, tileLength, sprite);
                        });
                    }
                    xSemaphoreGive(spriteMutex);
                    if (decoded) continue;
                }

                // --- Then the tiles downloaded over Wi-Fi, still in memory ---
                if (xSemaphoreTake(spriteMutex, pdMS_TO_TICKS(2000)) == pdTRUE) {
                    uint8_t* tileData = nullptr;
                    size_t tileLength = 0;
                    bool decoded = false;
                    if (MapTileFetch::findInMemory(zoom, tileX, tileY, &tileData, &tileLength)) {
                        snprintf(source, sizeof(source), "download %d/%d/%d", zoom, tileX, tileY);
                        decoded = decodeIntoSlot(source, [&](LGFX_Sprite& sprite) {
                            return renderTileFromMemory(tileData, tileLength, sprite);
                        });
                        MapTileFetch::releaseMemoryTile();
                    }
                    xSemaphoreGive(spriteMutex);
                    if (decoded) continue;
                }

                // --- Then the z/x/y folders on SD ---
                char path[128];
                bool found = false;

                if (spiMutex && xSemaphoreTakeRecursive(spiMutex, pdMS_TO_TICKS(1000)) == pdTRUE) {
                    if (STORAGE_Utils::isSDAvailable()) {
                        struct stat _pst;
                        if (region[0]) {
                            snprintf(path, sizeof(path), SD_MOUNT_POINT "/LoRa_Tracker/Maps/%s/%d/%d/%d.png",
                                     region, zoom, tileX, tileY);
                            if (stat(path, &_pst) == 0) { found = true; }
                            else {
                                snprintf(path, sizeof(path), SD_MOUNT_POINT "/LoRa_Tracker/Maps/%s/%d/%d/%d.jpg",
                                         region, zoom, tileX, tileY);
                                if (stat(path, &_pst) == 0) { found = true; }
                            }
                        }
                        if (!found) {   // tiles downloaded over Wi-Fi
                            snprintf(path, sizeof(path), SD_MOUNT_POINT "/LoRa_Tracker/Maps/" MAP_ONLINE_DIR "/%d/%d/%d.png",
                                     zoom, tileX, tileY);
                            if (stat(path, &_pst) == 0) { found = true; }
                        }
                    }
                    xSemaphoreGiveRecursive(spiMutex);
                }

                if (!found) {
                    // Neither archive nor folders: download it if Wi-Fi is up
                    // Into the region only if it has an archive (fixed area), else Online
                    MapTileFetch::request(zoom, tileX, tileY,
                                          MapTiles::currentRegionWritable() ? region : nullptr);
                    continue;
                }

                if (xSemaphoreTake(spriteMutex, pdMS_TO_TICKS(2000)) == pdTRUE) {
                    decodeIntoSlot(path, [&](LGFX_Sprite& sprite) {
                        return renderTile(path, 0, 0, sprite, (uint8_t)zoom);
                    });
                    xSemaphoreGive(spriteMutex);
                }
            }
        }

        // Activity heat layer, under the traces and station symbols drawn later
        if (Config.display.heatMap) {   // also on the plain background (no tiles)
            MapHeat::paint((uint16_t*)map.getBuffer(), viewportW, viewportH,
                           centerLat, centerLon, zoom);
        }

        uint64_t endTime = esp_timer_get_time();
        ESP_LOGD(TAG, "Raster viewport: %llu ms, %d tiles loaded, Z%d",
                      (endTime - startTime) / 1000, tilesLoaded, zoom);

        // Release render lock
        renderActive_ = false;
        if (renderLock) xSemaphoreGive(renderLock);

        return tilesLoaded > 0;
    }

    // Decodes one raster tile file (PNG or JPG) into a tile sprite
    bool renderTile(const char* path, int16_t xOffset, int16_t yOffset, LGFX_Sprite &map, uint8_t zoom) {
        String pathStr(path);
        if (pathStr.endsWith(".png")) {
            return renderPNGRaster(path, map);
        } else if (pathStr.endsWith(".jpg")) {
            return renderJPGRaster(path, map);
        }
        return false;
    }

    // Decodes a PNG tile already in memory (PMTiles archive). No SD access, so
    // no spiMutex; the caller holds spriteMutex like for renderTile.
    bool renderTileFromMemory(uint8_t* data, size_t length, LGFX_Sprite &map) {
        if (!sharedPNG || !data || length == 0) return false;
        targetSprite_ = &map;
        bool success = false;
        int rc = sharedPNG->openRAM(data, (int)length, pngDrawCallback);
        if (rc == PNG_SUCCESS) {
            success = (sharedPNG->decode(nullptr, 0) == PNG_SUCCESS);
            sharedPNG->close();
        } else {
            ESP_LOGE(TAG, "PNG openRAM failed rc=%d (%u bytes)", rc, (unsigned)length);
        }
        targetSprite_ = nullptr;
        return success;
    }

}
#endif
