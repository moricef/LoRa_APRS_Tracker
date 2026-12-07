#ifndef MAP_PMTILES_H
#define MAP_PMTILES_H

#include <cstddef>
#include <cstdint>

// Raster PMTiles v3 archive of the map region:
//   /LoRa_Tracker/Maps/<REGION>/<REGION>.pmtiles
// PNG tiles, read through FatFs (PmTilesCard). Tiles missing from the archive
// still load from the /LoRa_Tracker/Maps/<REGION>/z/x/y folders.
namespace MapPmTiles {

    // Probes the region's archive once (header check, zoom range, center).
    // True when the archive is usable.
    bool open(const char* region);
    bool isReady();
    // Forgets the archive (SD card mounted or pulled out); open() probes again.
    // Caller holds MapEngine::spriteMutex (directory cache).
    void reset();

    // Zoom levels of the archive, min_zoom..max_zoom.
    const int* zoomTable(int* count);

    // Center position stored in the archive header.
    bool center(float* lat, float* lon);

    // Reads the PNG bytes of z/x/y into a buffer owned by this module, valid
    // until the next call. Takes spiMutex; the caller holds MapEngine::spriteMutex,
    // which also serializes the buffer and the directory cache.
    bool readTile(uint8_t zoom, int tileX, int tileY, uint8_t** data, size_t* length);

} // namespace MapPmTiles

#endif // MAP_PMTILES_H
