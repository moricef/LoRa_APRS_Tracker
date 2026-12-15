#ifndef MAP_TILES_H
#define MAP_TILES_H

#include <lvgl.h>
#include <Arduino.h>
#include "map_state.h"  // For CachedSymbol, MapState variables

namespace MapTiles {

    // =========================================================================
    // Symbol cache management
    // =========================================================================

    void initSymbolCache();
    uint8_t* loadSymbolFromSD(char table, char symbol);
    MapState::CachedSymbol* getSymbolCacheEntry(char table, char symbol);

    // =========================================================================
    // Tile loading
    // =========================================================================

    bool loadTileFromSD(int tileX, int tileY, int zoom, lv_obj_t* canvas, int offsetX, int offsetY);
    bool preloadTileToCache(int tileX, int tileY, int zoom);

    // =========================================================================
    // Tile preload task
    // =========================================================================

    void startTilePreloadTask();
    void stopTilePreloadTask();

    // =========================================================================
    // Region discovery
    // =========================================================================

    void discoverDefaultPosition();
    // Region = the smallest folder of /LoRa_Tracker/Maps whose area (PMTiles
    // header bounds, else tile folder extent) contains lat/lon; "" when none.
    // Switches the archive and the zoom table when it changes; returns true
    // then. Called before each render.
    bool updateRegionForCenter(float lat, float lon);
    // True when the current region has a PMTiles archive: downloaded tiles go
    // into its folder. False: they go to Online.
    bool currentRegionWritable();
    // SD card changed: forget the scanned regions and the open archive.
    void forgetRegions();

    // =========================================================================
    // Zoom table switch (aussi utile depuis map_input/map_render)
    // =========================================================================

    void switchZoomTable(const int* newTable, int newCount);
    void switchToRasterZoomTable();
    void initCenterTileFromLatLon(float lat, float lon);

} // namespace MapTiles

#endif // MAP_TILES_H
