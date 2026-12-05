#ifndef MAP_HEAT_H
#define MAP_HEAT_H

#include <cstdint>

// Activity heat layer over the raster map, after the principle of platy-aprs
// (src/ui/map_view.cpp, paintHeat): a soft disc around every heard position
// on a blue-cyan-green-yellow-red ramp, blended into the map
// with a capped opacity so streets stay visible. Uses each station's last
// position and its trace history. Each halo has one colour, its station's
// activity: packets heard, absolute log scale (1 = blue, 50+ = red); opacity fades
// with distance and the most active station wins where halos overlap.
// Computed at half resolution in a PSRAM
// buffer allocated once.
namespace MapHeat {

    // buf: RGB565 viewport (native byte order, as decoded raster tiles),
    // w x h pixels, centered on centerLat/centerLon at zoom.
    void paint(uint16_t* buf, int w, int h, double centerLat, double centerLon, uint8_t zoom);

} // namespace MapHeat

#endif // MAP_HEAT_H
