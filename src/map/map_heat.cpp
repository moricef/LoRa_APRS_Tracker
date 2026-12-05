/* Activity heat layer over the raster map.
 * Principle and colour ramp from platy-aprs by Michael A. Cojocari (oumike),
 * https://github.com/oumike/platy-aprs, GPL-3.0-or-later,
 * src/ui/map_view.cpp: buildKernel(), heatColor(), paintHeat().
 */

#ifdef USE_LVGL_UI

#include <Arduino.h>
#include <esp_heap_caps.h>
#include <cmath>
#include <cstring>

#include "map_heat.h"
#include "station_utils.h"

namespace {
    constexpr int     kScale      = 2;      // heat grid at half the viewport resolution
    // Radius on screen, always wider than the 24 px station symbol so the halo
    // shows around it: 30 px up to Z10, 35 px at Z11, 40 px from Z12.
    constexpr int     kMaxRadius  = 40 / kScale;          // grid cells
    constexpr int     kMaxSide    = 2 * kMaxRadius + 1;
    constexpr int     kMaxAlpha   = 190;    // never opaque: streets stay visible
    constexpr int     kHeardForRed = 50;    // packets heard for the top of the colour ramp

    uint8_t   kernel_[kMaxSide * kMaxSide]; // quartic disc, peak 255
    int       kRadius   = 0;                // current radius in grid cells
    int       kSide     = 0;

    int radiusPxForZoom(uint8_t zoom) {
        if (zoom <= 10) return 30;
        if (zoom == 11) return 35;
        return 40;
    }
    uint16_t* grid_      = nullptr;         // PSRAM, allocated once
    int       gridW_     = 0;
    int       gridH_     = 0;

    void buildKernel(int radius) {
        if (radius == kRadius) return;
        kRadius = radius;
        kSide = 2 * radius + 1;
        const float r2 = (float)(kRadius * kRadius);
        for (int y = -kRadius; y <= kRadius; y++) {
            for (int x = -kRadius; x <= kRadius; x++) {
                float f = 1.0f - (float)(x * x + y * y) / r2;
                f = f > 0 ? f * f : 0;   // quartic falloff: soft edge, no long tail
                kernel_[(y + kRadius) * kSide + (x + kRadius)] = (uint8_t)lroundf(f * 255.0f);
            }
        }
    }

    // Blue, cyan, green, yellow, red at 0, 64, 128, 192, 255.
    void heatColor(uint8_t v, int& r, int& g, int& b) {
        static constexpr uint8_t kStops[5][3] = {
            {48, 96, 255}, {0, 224, 255}, {64, 236, 72}, {255, 224, 0}, {255, 48, 32}};
        const int seg = v >= 255 ? 3 : v / 64;
        const int t = v >= 255 ? 64 : v - seg * 64;
        r = kStops[seg][0] + (kStops[seg + 1][0] - kStops[seg][0]) * t / 64;
        g = kStops[seg][1] + (kStops[seg + 1][1] - kStops[seg][1]) * t / 64;
        b = kStops[seg][2] + (kStops[seg + 1][2] - kStops[seg][2]) * t / 64;
    }

    // Each cell holds (level << 8) | fade: level is the station's activity
    // (0..255), fade the kernel value at that distance. Keeping the larger value
    // means the most active station wins where halos overlap; nothing adds up.
    void splat(int cx, int cy, uint8_t level, bool halfFade) {
        const int x0 = cx - kRadius < 0 ? 0 : cx - kRadius;
        const int x1 = cx + kRadius >= gridW_ ? gridW_ - 1 : cx + kRadius;
        const int y0 = cy - kRadius < 0 ? 0 : cy - kRadius;
        const int y1 = cy + kRadius >= gridH_ ? gridH_ - 1 : cy + kRadius;
        if (x0 > x1 || y0 > y1) return;
        for (int y = y0; y <= y1; y++) {
            uint16_t* row = grid_ + (size_t)y * gridW_;
            const uint8_t* k = kernel_ + (y - cy + kRadius) * kSide + (kRadius - cx);
            for (int x = x0; x <= x1; x++) {
                if (!k[x]) continue;
                const uint16_t v = (uint16_t)((level << 8) | (halfFade ? k[x] >> 1 : k[x]));
                if (v > row[x]) row[x] = v;
            }
        }
    }
}

namespace MapHeat {

    void paint(uint16_t* buf, int w, int h, double centerLat, double centerLon, uint8_t zoom) {
        if (!buf || w <= 0 || h <= 0) return;
        const int gw = (w + kScale - 1) / kScale;
        const int gh = (h + kScale - 1) / kScale;
        if (!grid_) {
            grid_ = (uint16_t*)heap_caps_malloc((size_t)gw * gh * sizeof(uint16_t), MALLOC_CAP_SPIRAM);
            if (!grid_) return;
            gridW_ = gw;
            gridH_ = gh;
        }
        if (gw != gridW_ || gh != gridH_) return;   // viewport size is fixed for the session
        buildKernel(radiusPxForZoom(zoom) / kScale);
        memset(grid_, 0, (size_t)gridW_ * gridH_ * sizeof(uint16_t));

        // Web Mercator, in pixels of this zoom
        const double world = 256.0 * (double)(1UL << zoom);
        auto toX = [&](double lon) { return (lon + 180.0) / 360.0 * world; };
        auto toY = [&](double lat) {
            const double r = lat * M_PI / 180.0;
            return (1.0 - log(tan(r) + 1.0 / cos(r)) / M_PI) / 2.0 * world;
        };
        const double left = toX(centerLon) - w / 2.0;
        const double top  = toY(centerLat) - h / 2.0;
        auto cell = [&](float lat, float lon, int& cx, int& cy) {
            cx = (int)lround((toX(lon) - left) / kScale);
            cy = (int)lround((toY(lat) - top) / kScale);
            return cx >= -kRadius && cx < gridW_ + kRadius && cy >= -kRadius && cy < gridH_ + kRadius;
        };

        // Station level: packets heard on an absolute log scale, 1 packet = blue,
        // kHeardForRed or more = red. A station's colour depends only on its own
        // packets, not on the other stations.
        const float logRed = logf((float)kHeardForRed);

        bool any = false;
        int cx, cy;
        for (int i = 0; i < MAP_STATIONS_MAX; i++) {
            const MapStation& s = mapStations[i];
            if (!s.valid) continue;
            const int n = s.traceCount > TRACE_MAX_POINTS ? TRACE_MAX_POINTS : s.traceCount;
            for (int p = 0; p < n; p++) {
                const TracePoint& t = s.trace[p];
                if (t.lat == 0.0f && t.lon == 0.0f) continue;
                if (cell(t.lat, t.lon, cx, cy)) { splat(cx, cy, 0, true); any = true; }
            }
            if (s.latitude == 0.0f && s.longitude == 0.0f) continue;
            const float heard = s.heardCount > 1 ? (float)s.heardCount : 1.0f;
            const float ratio = logf(heard) / logRed;
            const uint8_t level = (uint8_t)lroundf(255.0f * (ratio > 1.0f ? 1.0f : ratio));
            if (cell(s.latitude, s.longitude, cx, cy)) { splat(cx, cy, level, false); any = true; }
        }
        if (!any) return;

        // Viewport pixels are native RGB565: tiles are decoded little-endian and copied as is.
        for (int y = 0; y < h; y++) {
            const uint16_t* hrow = grid_ + (size_t)(y / kScale) * gridW_;
            uint16_t* prow = buf + (size_t)y * w;
            for (int x = 0; x < w; x++) {
                const uint16_t cellv = hrow[x / kScale];
                const uint8_t fade = cellv & 0xFF;
                if (!fade) continue;
                const int a = fade * kMaxAlpha / 255;
                int hr, hg, hb;
                heatColor((uint8_t)(cellv >> 8), hr, hg, hb);
                const uint16_t p = prow[x];
                const int r = ((p >> 11) & 0x1F) << 3, g = ((p >> 5) & 0x3F) << 2, b = (p & 0x1F) << 3;
                const int nr = r + (hr - r) * a / 255, ng = g + (hg - g) * a / 255, nb = b + (hb - b) * a / 255;
                prow[x] = (uint16_t)(((nr >> 3) << 11) | ((ng >> 2) << 5) | (nb >> 3));
            }
        }
    }

} // namespace MapHeat

#endif // USE_LVGL_UI
