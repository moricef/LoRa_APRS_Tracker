/* Raster PMTiles archive of the map region.
 * Archive parsing and card access come from wadamesh (PmTiles, PmTilesCard).
 */

#ifdef USE_LVGL_UI

#include <Arduino.h>
#include <SD.h>
#include <esp_heap_caps.h>
#include <esp_log.h>
#include <cstring>

#include "map_pmtiles.h"
#include "PmTiles.h"
#include "PmTilesCard.h"
#include "shared_spi_guard.h"
#include "storage_utils.h"

static const char* TAG = "MapPmTiles";

// SDFS keeps its FatFs drive number protected; archives are opened by FatFs
// path ("<drive>:/...") because the VFS layer stops at 2 GB.
struct SdDriveAccess : fs::SDFS {
    static uint8_t of(const fs::SDFS& sd) { return sd.*(&SdDriveAccess::_pdrv); }
};

namespace {
    constexpr size_t kMaxTileBytes = 256 * 1024;   // same cap as wadamesh
    constexpr int    kMaxZoom      = 20;

    bool              checked   = false;
    bool              ready     = false;
    char              region_[64] = {0};
    char              path_[160]  = {0};
    PmTiles::Header   header_;
    PmTiles::DirCache dirs_;
    bool              corruptLogged = false;
    int               zooms_[kMaxZoom + 1];
    int               zoomCount_ = 0;
    bool              hasCenter_ = false;
    float             centerLat_ = 0.0f;
    float             centerLon_ = 0.0f;
    uint8_t*          tileBuf_  = nullptr;          // PSRAM, allocated once

    int32_t readI32(const uint8_t* p) {
        return (int32_t)((uint32_t)p[0] | ((uint32_t)p[1] << 8) |
                         ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24));
    }

    bool fileRead(void* ctx, uint64_t offset, uint8_t* dst, size_t length) {
        return PmTilesCard::read(static_cast<PmTilesCard::Archive*>(ctx), offset, dst, length);
    }
}

namespace MapPmTiles {

    bool open(const char* region) {
        if (!region || !region[0]) return false;
        if (checked && strcmp(region, region_) == 0) return ready;

        const uint8_t drive = SdDriveAccess::of(SD);
        if (drive >= 10) return false;   // SD not mounted: try again next time

        ready = false;
        dirs_.clear();
        corruptLogged = false;
        strncpy(region_, region, sizeof(region_) - 1);
        region_[sizeof(region_) - 1] = '\0';
        snprintf(path_, sizeof(path_), "%u:/LoRa_Tracker/Maps/%s/%s.pmtiles",
                 (unsigned)drive, region_, region_);

        uint8_t raw[PmTiles::kHeaderBytes];
        bool headerRead = false;
        uint64_t size = 0;
        {
            SharedSpiGuard spiGuard(pdMS_TO_TICKS(1000));
            if (!spiGuard.acquired() || !STORAGE_Utils::isSDAvailable()) return false;
            PmTilesCard::Archive* file = PmTilesCard::open(path_);
            if (file) {
                headerRead = PmTilesCard::read(file, 0, raw, sizeof(raw));
                size = PmTilesCard::size(file);
                PmTilesCard::close(file);
            }
        }
        checked = true;

        if (!headerRead) {
            ESP_LOGI(TAG, "No archive %s", path_);
            return false;
        }
        const PmTiles::Check check = PmTiles::checkArchive(raw, sizeof(raw), size, header_);
        if (check != PmTiles::kCheckOk) {
            ESP_LOGW(TAG, "Archive %s rejected (reason %u, %llu bytes)",
                     path_, (unsigned)check, (unsigned long long)size);
            return false;
        }

        if (!tileBuf_) tileBuf_ = (uint8_t*)heap_caps_malloc(kMaxTileBytes, MALLOC_CAP_SPIRAM);
        if (!tileBuf_) {
            ESP_LOGE(TAG, "No PSRAM for the tile buffer");
            return false;
        }

        zoomCount_ = 0;
        const int maxZoom = header_.max_zoom > kMaxZoom ? kMaxZoom : header_.max_zoom;
        for (int z = header_.min_zoom; z <= maxZoom; z++) zooms_[zoomCount_++] = z;
        if (zoomCount_ == 0) return false;

        // Header bytes 119..126: center longitude and latitude, int32 x 1e7.
        const int32_t lonE7 = readI32(raw + 119);
        const int32_t latE7 = readI32(raw + 123);
        hasCenter_ = (lonE7 != 0 || latE7 != 0);
        centerLon_ = lonE7 / 1e7f;
        centerLat_ = latE7 / 1e7f;

        ready = true;
        ESP_LOGI(TAG, "Archive %s: Z%u-Z%u, %llu bytes, center %.4f,%.4f",
                 path_, (unsigned)header_.min_zoom, (unsigned)header_.max_zoom,
                 (unsigned long long)size, centerLat_, centerLon_);
        return true;
    }

    bool isReady() { return ready; }

    void reset() {
        checked = false;
        ready = false;
        region_[0] = '\0';
        dirs_.clear();
        corruptLogged = false;
        zoomCount_ = 0;
        hasCenter_ = false;
    }

    const int* zoomTable(int* count) {
        if (count) *count = zoomCount_;
        return zooms_;
    }

    bool center(float* lat, float* lon) {
        if (!ready || !hasCenter_) return false;
        if (lat) *lat = centerLat_;
        if (lon) *lon = centerLon_;
        return true;
    }

    bool readTile(uint8_t zoom, int tileX, int tileY, uint8_t** data, size_t* length) {
        if (!ready || tileX < 0 || tileY < 0 || !data || !length) return false;

        SharedSpiGuard spiGuard(pdMS_TO_TICKS(1000));
        if (!spiGuard.acquired() || !STORAGE_Utils::isSDAvailable()) return false;

        PmTilesCard::Archive* file = PmTilesCard::open(path_);
        if (!file) return false;

        uint64_t offset = 0;
        uint32_t tileLength = 0;
        const PmTiles::Lookup r = PmTiles::locateTile(header_, fileRead, file, dirs_, zoom,
                                                      (uint32_t)tileX, (uint32_t)tileY,
                                                      offset, tileLength);
        bool ok = false;
        if (r == PmTiles::kFound && tileLength >= 8 && tileLength <= kMaxTileBytes) {
            ok = PmTilesCard::read(file, offset, tileBuf_, tileLength);
        } else if (r == PmTiles::kCorrupt && !corruptLogged) {
            corruptLogged = true;
            ESP_LOGW(TAG, "%s: corrupt directory, its tiles are skipped", path_);
        }
        PmTilesCard::close(file);

        if (!ok) return false;
        *data = tileBuf_;
        *length = tileLength;
        return true;
    }

} // namespace MapPmTiles

#endif // USE_LVGL_UI
