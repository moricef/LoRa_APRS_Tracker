/* Map rendering engine for T-Deck Plus
 * Raster tile decoding, viewport compositing and caching.
 */
#ifndef MAP_ENGINE_H
#define MAP_ENGINE_H

#ifdef USE_LVGL_UI

#include <lvgl.h>
#if defined(CROWPANEL_ADVANCE_35)
#include "LGFX_CrowPanel_35.h"
#else
#include "LGFX_TDeck.h"
#endif
#include <SD.h>
#include <freertos/task.h>
#include <freertos/semphr.h>
#include <freertos/event_groups.h>
#include <vector>

class PNG;
class JPEGDEC;

// Tile cache size (for raster tiles, 128 KB PSRAM each)
#define RASTER_TILE_CACHE_SIZE 20

namespace MapEngine {
    extern PNG* sharedPNG;
    extern JPEGDEC* sharedJPEG;
    void initDecoders();

    struct CachedTile
    {
        lgfx::LGFX_Sprite* sprite;
        uint64_t tileHash;   // zoom<<40 | x<<20 | y (Z20 max)
        uint32_t lastAccess;
        bool isValid;
        char filePath[64];
    };

    // Request for the background rendering task
    struct RenderRequest {
        char path[128];
        int16_t xOffset;
        int16_t yOffset;
        lgfx::LGFX_Sprite* targetSprite;
        int zoom;   // For caching
        int tileX;  // For caching
        int tileY;  // For caching
    };

    // Handles for the asynchronous rendering system
    extern QueueHandle_t mapRenderQueue;
    extern SemaphoreHandle_t spriteMutex;

    // Render lock: protects the entire render cycle.
    // Prevents clearTileCache from running during render.
    extern SemaphoreHandle_t renderLock;

    // True when renderRasterViewport is executing or queued (fast check without mutex)
    bool isRenderActive();

    // Async viewport rendering: EventGroup + request queue
    #define MAP_EVENT_RENDER_DONE  (1 << 0)
    extern EventGroupHandle_t mapEventGroup;
    extern QueueHandle_t viewportRenderQueue;

    // Viewport render request (Core 1 → Core 0), raster (PNG/JPG) compositing
    struct ViewportRenderRequest {
        int   centerTileX;       // integer tile reference
        int   centerTileY;
        float centerLat;
        float centerLon;
        uint8_t zoom;
        LGFX_Sprite* targetSprite;
        char region[64];
    };

    // Set by Core 0 before signaling MAP_EVENT_RENDER_DONE — tells Core 1 which tile was rendered
    extern volatile int lastRenderedTileX;
    extern volatile int lastRenderedTileY;
    extern volatile uint8_t lastRenderedZoom;

    void enqueueViewportRender(const ViewportRenderRequest& req);

    // Raster viewport compositing (runs on Core 0)
    bool renderRasterViewport(float centerLat, float centerLon, uint8_t zoom,
                              LGFX_Sprite &map, const char* region);

    // Function declarations
    void startRenderTask(lv_obj_t* canvas_to_invalidate);
    void stopRenderTask();
    void initTileCache(LovyanGFX* gfx);
    void clearTileCache();
    bool renderTile(const char* path, int16_t xOffset, int16_t yOffset, LGFX_Sprite &map, uint8_t zoom = 0);
    bool renderTileFromMemory(uint8_t* data, size_t length, LGFX_Sprite &map);

    // --- Static Raster Cache API ---
    CachedTile* getRasterCacheSlot(int zoom, int tileX, int tileY);
    LGFX_Sprite* findCachedRasterTile(int zoom, int tileX, int tileY);

    void copySpriteToCanvasWithClip(lv_obj_t* canvas, LGFX_Sprite* sprite, int offsetX, int offsetY);

    } // namespace MapEngine

#endif // USE_LVGL_UI
#endif // MAP_ENGINE_H
