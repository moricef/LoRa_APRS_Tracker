#ifndef MAP_TILE_FETCH_H
#define MAP_TILE_FETCH_H

#include <cstddef>
#include <cstdint>

// Downloads map tiles that are neither in the region archive nor in its folders,
// while Wi-Fi is connected, from the Config.display.tileUrl template
// ({z}/{x}/{y}). The last tiles stay in PSRAM and are drawn from there; each
// tile is also written to /LoRa_Tracker/Maps/Online/z/x/y.png as the offline
// cache, whatever the region (there may be none). At most one request every 500 ms; a tile is asked for again only
// 2 minutes after its last attempt.
// Folder of the downloaded tiles under /LoRa_Tracker/Maps; never taken as a region.
#define MAP_ONLINE_DIR "Online"

namespace MapTileFetch {

    // Queues z/x/y for download. Non-blocking; called from the render task.
    void request(uint8_t zoom, int tileX, int tileY);

    // A tile downloaded recently, still in memory. On true the buffer is locked
    // until releaseMemoryTile(); call it right after decoding.
    bool findInMemory(uint8_t zoom, int tileX, int tileY, uint8_t** data, size_t* length);
    void releaseMemoryTile();

    // True once after one or more tiles were downloaded since the last call.
    bool takeNewTiles();
    // True once after a tile was missing while Wi-Fi was off (map may turn it on)
    bool takeWifiWanted();

} // namespace MapTileFetch

#endif // MAP_TILE_FETCH_H
