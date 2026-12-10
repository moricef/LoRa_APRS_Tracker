#ifndef MAP_TILE_FETCH_H
#define MAP_TILE_FETCH_H

#include <cstddef>
#include <cstdint>

// Downloads map tiles that are neither in the region archive nor in its folders,
// while Wi-Fi is connected, from the Config.display.tileUrl template
// ({z}/{x}/{y}). The last tiles stay in PSRAM and are drawn from there; each
// tile is also written to the SD card as the offline cache: in the region
// folder /LoRa_Tracker/Maps/<REGION>/z/x/y.png, or /LoRa_Tracker/Maps/Online/
// z/x/y.png when there is no region. At most one request every 500 ms.
// Folder of the downloaded tiles without a region; never taken as a region.
#define MAP_ONLINE_DIR "Online"

namespace MapTileFetch {

    // Queues z/x/y for download. Non-blocking; called from the render task.
    // region: folder under /LoRa_Tracker/Maps to save the tile in; empty or
    // null = MAP_ONLINE_DIR.
    void request(uint8_t zoom, int tileX, int tileY, const char* region);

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
