#ifndef MAP_TILE_FETCH_H
#define MAP_TILE_FETCH_H

#include <cstdint>

// Downloads map tiles that are neither in the region archive nor in its folders,
// while Wi-Fi is connected, from the Config.display.tileUrl template
// ({z}/{x}/{y}). Each tile is written to /LoRa_Tracker/Maps/<REGION>/z/x/y.png,
// where the raster renderer already looks. At most one request every 500 ms;
// a tile is asked for again only 2 minutes after its last attempt.
namespace MapTileFetch {

    // Queues z/x/y for download. Non-blocking; called from the render task.
    void request(const char* region, uint8_t zoom, int tileX, int tileY);

    // True once after one or more tiles were written since the last call.
    bool takeNewTiles();

} // namespace MapTileFetch

#endif // MAP_TILE_FETCH_H
