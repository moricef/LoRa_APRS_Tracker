/* Map rendering — stations, traces, sprite double-buffer, viewport apply
 * Extracted from ui_map_manager.cpp — Étape 3 of refactoring
 */

#ifdef USE_LVGL_UI

#include <Arduino.h>
#include <lvgl.h>
#include <LovyanGFX.hpp>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#include <freertos/event_groups.h>
#include <climits>
#include <cmath>
#include <algorithm>
#include <esp_log.h>
#include <esp_heap_caps.h>

#include "map_state.h"
#include "map_render.h"
#include "map_input.h"
#include "map_tiles.h"
#include "map_engine.h"
#include "map_coordinate_math.h"
#include "gps_math.h"
#include "station_utils.h"
#include "configuration.h"
#include "ui_map_manager.h"  // For MAP_TILE_SIZE, MAP_SPRITE_SIZE, MAP_MARGIN_X/Y, MAP_STATIONS_MAX, SYMBOL_SIZE, mapStationsCount
#include "trace_sd.h"

using namespace MapState;

static const char* TAG = "MapRender";

#define TRACE_TTL_MS (60 * 60 * 1000)  // 60 minutes TTL for station traces
#define SYMBOL_SIZE 24                  // APRS symbol size in pixels (24x24)

// External globals (defined in lvgl_ui.cpp / LoRa_APRS_Tracker.cpp)
extern Configuration Config;
extern uint8_t myBeaconsIndex;

// =============================================================================
// Internal helpers
// =============================================================================

// Helper: parse APRS symbol string and return cached symbol entry
static MapState::CachedSymbol* parseAndGetSymbol(const char* aprsSymbol) {
    char table = '/';
    char symbol = ' ';
    if (aprsSymbol && strlen(aprsSymbol) >= 2) {
        if (aprsSymbol[0] == '/' || aprsSymbol[0] == '\\') {
            table = aprsSymbol[0];
            symbol = aprsSymbol[1];
        } else {
            table = '\\';  // Overlay = alternate table
            symbol = aprsSymbol[1];
        }
    } else if (aprsSymbol && strlen(aprsSymbol) >= 1) {
        symbol = aprsSymbol[0];
    }
    return MapTiles::getSymbolCacheEntry(table, symbol);
}

// Draw a single station directly on the canvas (symbol + overlay letter + callsign).
// slot: 0 = me, 1..MAP_STATIONS_MAX = mapStations[slot - 1]; hitW: tap zone width.
static void drawStationOnCanvas(int canvasX, int canvasY,
                                const char* callsign, const char* aprsSymbol,
                                int8_t stationIdx, int8_t slot = -1, int hitW = 80,
                                double labelAngle = NAN) {
    if (!map_canvas) return;

    int symX = canvasX - SYMBOL_SIZE / 2;
    int symY = canvasY - SYMBOL_SIZE / 2;

    MapState::CachedSymbol* cache = parseAndGetSymbol(aprsSymbol);
    if (cache && cache->valid) {
        lv_draw_img_dsc_t img_dsc;
        lv_draw_img_dsc_init(&img_dsc);
        img_dsc.opa = LV_OPA_COVER;
        lv_canvas_draw_img(map_canvas, symX, symY, &cache->img_dsc, &img_dsc);
    } else {
        lv_draw_rect_dsc_t rect_dsc;
        lv_draw_rect_dsc_init(&rect_dsc);
        rect_dsc.bg_color = lv_color_hex(0xff0000);
        rect_dsc.bg_opa = LV_OPA_COVER;
        rect_dsc.radius = LV_RADIUS_CIRCLE;
        lv_canvas_draw_rect(map_canvas, canvasX - 8, canvasY - 8, 16, 16, &rect_dsc);
    }

    // Overlay letter (e.g., "L", "1") centered on the icon
    if (aprsSymbol && strlen(aprsSymbol) >= 2) {
        char overlay = aprsSymbol[0];
        if (overlay != '/' && overlay != '\\' && overlay != ' ') {
            char ovStr[2] = { overlay, '\0' };
            lv_draw_label_dsc_t ov_dsc;
            lv_draw_label_dsc_init(&ov_dsc);
            ov_dsc.color = lv_color_hex(0xffffff);
            ov_dsc.font = &lv_font_montserrat_14;
            lv_canvas_draw_text(map_canvas, canvasX - 5, symY + 4, 14, &ov_dsc, ovStr);
        }
    }

    // Callsign label: below the symbol, or, in an open group, on the outer
    // side along the spoke (labelAngle = direction from the group centre)
    const bool alongSpoke = !std::isnan(labelAngle);
    int boxX1 = canvasX - SYMBOL_SIZE / 2, boxY1 = canvasY - SYMBOL_SIZE / 2;
    int boxX2 = canvasX + SYMBOL_SIZE / 2, boxY2 = canvasY + SYMBOL_SIZE / 2;
    if (callsign) {
        lv_point_t text_size;
        lv_txt_get_size(&text_size, callsign, &lv_font_montserrat_12, 0, 0, LV_COORD_MAX, LV_TEXT_FLAG_NONE);

        int padding_x = 8;
        int padding_y = 4;
        int textW = text_size.x + padding_x;
        int textH = text_size.y + padding_y;
        int textX = canvasX - textW / 2;
        int textY = canvasY + SYMBOL_SIZE / 2 + 2;
        if (alongSpoke) {
            const double c = cos(labelAngle), sn = sin(labelAngle);
            if (fabs(c) >= 0.5) {          // spoke mostly horizontal: label left or right
                textX = c > 0 ? canvasX + SYMBOL_SIZE / 2 + 2 : canvasX - SYMBOL_SIZE / 2 - 2 - textW;
                textY = canvasY - textH / 2;
            } else if (sn < 0) {           // spoke pointing up: label above
                textY = canvasY - SYMBOL_SIZE / 2 - 2 - textH;
            }
        }
        textX = std::max(0, std::min(MAP_SPRITE_SIZE - textW, textX));
        textY = std::max(0, std::min(MAP_SPRITE_SIZE - textH, textY));

        lv_draw_rect_dsc_t bg_dsc;
        lv_draw_rect_dsc_init(&bg_dsc);
        bg_dsc.bg_color = lv_color_hex(0xDDDDDD);
        bg_dsc.bg_opa = LV_OPA_COVER;
        bg_dsc.radius = 2;
        lv_canvas_draw_rect(map_canvas, textX, textY, textW, textH, &bg_dsc);

        lv_draw_label_dsc_t label_dsc;
        lv_draw_label_dsc_init(&label_dsc);
        label_dsc.color = lv_color_hex(0x332221);
        label_dsc.font = &lv_font_montserrat_12;
        lv_canvas_draw_text(map_canvas, textX + (padding_x / 2), textY + (padding_y / 2), textW, &label_dsc, callsign);

        boxX1 = std::min(boxX1, textX); boxY1 = std::min(boxY1, textY);
        boxX2 = std::max(boxX2, textX + textW); boxY2 = std::max(boxY2, textY + textH);
    }

    // Store hit zone for tap detection
    if (stationIdx >= 0 && stationHitZoneCount < MAP_STATIONS_HIT_MAX) {
        if (alongSpoke) {   // open group: icon + label box, a little enlarged
            stationHitZones[stationHitZoneCount].x = (boxX1 + boxX2) / 2 - MAP_MARGIN_X;
            stationHitZones[stationHitZoneCount].y = (boxY1 + boxY2) / 2 - MAP_MARGIN_Y;
            stationHitZones[stationHitZoneCount].w = boxX2 - boxX1 + 8;
            stationHitZones[stationHitZoneCount].h = boxY2 - boxY1 + 8;
        } else {
            stationHitZones[stationHitZoneCount].x = canvasX - MAP_MARGIN_X;
            stationHitZones[stationHitZoneCount].y = canvasY - MAP_MARGIN_Y + 12;
            stationHitZones[stationHitZoneCount].w = hitW;
            stationHitZones[stationHitZoneCount].h = 50;
        }
        stationHitZones[stationHitZoneCount].stationIdx = stationIdx;
        stationHitZones[stationHitZoneCount].slot = slot;
        stationHitZones[stationHitZoneCount].group = false;
        stationHitZoneCount++;
    }
}

// A collapsed group: a round badge with the number of stations, at the group's
// centre, no symbol or call sign. A tap on it opens the group (slot: a member).
static void drawGroupBadge(int cx, int cy, int count, int8_t slot) {
    if (!map_canvas) return;
    char txt[12];
    snprintf(txt, sizeof(txt), "%d", count);
    lv_point_t ts;
    lv_txt_get_size(&ts, txt, &lv_font_montserrat_14, 0, 0, LV_COORD_MAX, LV_TEXT_FLAG_NONE);
    const int d = std::max(SYMBOL_SIZE, (int)ts.x + 10);
    lv_draw_rect_dsc_t bd;
    lv_draw_rect_dsc_init(&bd);
    bd.bg_color = lv_color_hex(0x000000);
    bd.bg_opa = LV_OPA_COVER;
    bd.radius = LV_RADIUS_CIRCLE;
    bd.border_color = lv_color_hex(0xffffff);
    bd.border_width = 2;
    bd.border_opa = LV_OPA_COVER;
    lv_canvas_draw_rect(map_canvas, cx - d / 2, cy - SYMBOL_SIZE / 2, d, SYMBOL_SIZE, &bd);
    lv_draw_label_dsc_t ld;
    lv_draw_label_dsc_init(&ld);
    ld.color = lv_color_hex(0xffffff);
    ld.font = &lv_font_montserrat_14;
    ld.align = LV_TEXT_ALIGN_CENTER;
    lv_canvas_draw_text(map_canvas, cx - d / 2, cy - ts.y / 2, d, &ld, txt);

    if (stationHitZoneCount < MAP_STATIONS_HIT_MAX) {
        stationHitZones[stationHitZoneCount].x = cx - MAP_MARGIN_X;
        stationHitZones[stationHitZoneCount].y = cy - MAP_MARGIN_Y;
        stationHitZones[stationHitZoneCount].w = std::max(60, d + 24);   // finger-sized
        stationHitZones[stationHitZoneCount].h = 60;
        stationHitZones[stationHitZoneCount].stationIdx = -1;
        stationHitZones[stationHitZoneCount].slot = slot;
        stationHitZones[stationHitZoneCount].group = true;
        stationHitZoneCount++;
    }
}

// =============================================================================
// Public API — namespace MapRender
// =============================================================================

namespace MapRender {

    void updateMapInfoLabel() {
        if (!map_info_label) return;

        // The rendered map may be shifted inside the viewport while panning.
        // Convert the pixel currently under the screen center, not merely the
        // last latitude/longitude used to render the backing sprite.
        int visualCenterX = MAP_SPRITE_SIZE / 2 + offsetX;
        int visualCenterY = MAP_SPRITE_SIZE / 2 + offsetY;
        float visualLat = map_center_lat;
        float visualLon = map_center_lon;
        MapMath::pixelToLatLon(visualCenterX, visualCenterY,
                               map_current_zoom,
                               map_center_lat, map_center_lon,
                               &visualLat, &visualLon);

        char info_text[64];
        snprintf(info_text, sizeof(info_text), "Lat:%.4f Lon:%.4f Stn:%d d:%.1fm a:%.2f",
                 visualLat, visualLon, mapStationsCount,
                 gpsFilter.getLastDeltaMeters(), gpsFilter.getLastAlpha());
        lv_label_set_text(map_info_label, info_text);
    }

    void copyBackToFront() {
        if (!backViewportSprite || !frontViewportSprite) return;
        uint16_t* src = (uint16_t*)backViewportSprite->getBuffer();
        uint16_t* dst = (uint16_t*)frontViewportSprite->getBuffer();
        if (!src || !dst) return;

        const int totalPixels = MAP_SPRITE_SIZE * MAP_SPRITE_SIZE;
#if LV_COLOR_16_SWAP
        for (int i = 0; i < totalPixels; i++) {
            uint16_t px = src[i];
            dst[i] = (px >> 8) | (px << 8);
        }
#else
        memcpy(dst, src, totalPixels * sizeof(uint16_t));
#endif
    }

    void applyRenderedViewport() {
        if (!backViewportSprite || !frontViewportSprite) return;

        if (MapEngine::renderLock) {
            if (xSemaphoreTake(MapEngine::renderLock, pdMS_TO_TICKS(50)) != pdTRUE) {
                ESP_LOGW(TAG, "applyRenderedViewport: renderLock busy, retry next tick");
                return;
            }
        }

        copyBackToFront();

        if (MapEngine::renderLock) {
            xSemaphoreGive(MapEngine::renderLock);
        }

        if (MapEngine::mapEventGroup) {
            xEventGroupClearBits(MapEngine::mapEventGroup, MAP_EVENT_RENDER_DONE);
        }

        viewportRenderPending = MapEngine::isRenderActive();
        redraw_in_progress = viewportRenderPending;
        mainThreadLoading = false;

        if (pendingResetPan) {
            offsetX = 0;
            offsetY = 0;
            velocityX = 0.0f;
            velocityY = 0.0f;
            pendingResetPan = false;
        } else {
            if (MapEngine::lastRenderedZoom == (uint8_t)map_current_zoom) {
                offsetX -= (MapEngine::lastRenderedTileX - centerTileX) * MAP_TILE_SIZE;
                offsetY -= (MapEngine::lastRenderedTileY - centerTileY) * MAP_TILE_SIZE;
            }
        }
        centerTileX = MapEngine::lastRenderedTileX;
        centerTileY = MapEngine::lastRenderedTileY;

        if (map_title_label) {
            char title_text[32];
            snprintf(title_text, sizeof(title_text), "MAP (Z%d)", map_current_zoom);
            lv_label_set_text(map_title_label, title_text);
        }
        if (btn_zoomin)   lv_obj_clear_state(btn_zoomin,   LV_STATE_PRESSED);
        if (btn_zoomout)  lv_obj_clear_state(btn_zoomout,  LV_STATE_PRESSED);
        if (btn_recenter) lv_obj_clear_state(btn_recenter, LV_STATE_PRESSED);

        // Consume queued zoom request (button pressed during render)
        if (pendingZoom != 0) {
            int8_t pz = pendingZoom;
            pendingZoom = 0;
            if (pz > 0)
                MapInput::btn_map_zoomin_clicked(nullptr);
            else
                MapInput::btn_map_zoomout_clicked(nullptr);
            return;  // skip rest — zoom callback triggers new render
        }

        cleanup_station_buttons();
        draw_station_traces();
        update_station_objects();

        updateMapInfoLabel();

        lv_obj_invalidate(map_canvas);
        if (viewportRenderPending) {
            ESP_LOGV(TAG, "Viewport applied (Z%d) sprTile(%d,%d) offset(%d,%d) — Core 0 still active, keeping pending",
                          map_current_zoom, centerTileX, centerTileY, offsetX, offsetY);
        } else {
            ESP_LOGV(TAG, "Viewport applied (Z%d) sprTile(%d,%d) offset(%d,%d)",
                          map_current_zoom, centerTileX, centerTileY, offsetX, offsetY);
        }
    }

    void refreshStationOverlay() {
        if (!map_canvas || !backViewportSprite || !frontViewportSprite) return;

        if (MapEngine::renderLock) {
            if (xSemaphoreTake(MapEngine::renderLock, pdMS_TO_TICKS(50)) != pdTRUE) {
                return;
            }
        }
        copyBackToFront();
        if (MapEngine::renderLock) {
            xSemaphoreGive(MapEngine::renderLock);
        }

        cleanup_station_buttons();
        draw_station_traces();
        update_station_objects();

        updateMapInfoLabel();

        lv_obj_invalidate(map_canvas);
    }

    void cleanup_station_buttons() {
        stationHitZoneCount = 0;
    }

    // Scale bar: an LVGL overlay fixed at the bottom left of the map area
    // (not drawn on the canvas, which stays shifted after a pan). A round
    // distance (1, 2 or 5 x 10^n m) about 60 to 120 px long.
    static lv_obj_t* scaleBox = nullptr;
    static lv_obj_t* scaleBar = nullptr;
    static lv_obj_t* scaleLabel = nullptr;

    static void updateScaleBar() {
        if (!map_container) return;
        if (!scaleBox || !lv_obj_is_valid(scaleBox) || lv_obj_get_parent(scaleBox) != map_container) {
            scaleBox = lv_obj_create(map_container);
            lv_obj_remove_style_all(scaleBox);
            lv_obj_set_size(scaleBox, LV_SIZE_CONTENT, LV_SIZE_CONTENT);
            lv_obj_clear_flag(scaleBox, LV_OBJ_FLAG_CLICKABLE | LV_OBJ_FLAG_SCROLLABLE);
            lv_obj_set_flex_flow(scaleBox, LV_FLEX_FLOW_ROW);
            lv_obj_set_flex_align(scaleBox, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
            lv_obj_set_style_pad_column(scaleBox, 5, 0);
            lv_obj_align(scaleBox, LV_ALIGN_BOTTOM_LEFT, 6, -6);

            scaleBar = lv_obj_create(scaleBox);
            lv_obj_remove_style_all(scaleBar);
            lv_obj_clear_flag(scaleBar, LV_OBJ_FLAG_CLICKABLE | LV_OBJ_FLAG_SCROLLABLE);
            lv_obj_set_style_bg_opa(scaleBar, LV_OPA_COVER, 0);
            lv_obj_set_style_bg_color(scaleBar, lv_color_hex(0x000000), 0);
            lv_obj_set_style_border_width(scaleBar, 1, 0);
            lv_obj_set_style_border_color(scaleBar, lv_color_hex(0xFFFFFF), 0);
            lv_obj_set_height(scaleBar, 5);

            scaleLabel = lv_label_create(scaleBox);
            lv_obj_set_style_text_font(scaleLabel, &lv_font_montserrat_12, 0);
            lv_obj_set_style_text_color(scaleLabel, lv_color_hex(0x000000), 0);
            lv_obj_set_style_bg_opa(scaleLabel, LV_OPA_COVER, 0);
            lv_obj_set_style_bg_color(scaleLabel, lv_color_hex(0xFFFFFF), 0);
            lv_obj_set_style_radius(scaleLabel, 2, 0);
            lv_obj_set_style_pad_hor(scaleLabel, 2, 0);
        }

        const double metresPerPx = 156543.03392 * cos(map_center_lat * M_PI / 180.0) /
                                   (double)(1UL << map_current_zoom) * 256.0 / MAP_TILE_SIZE;
        if (!(metresPerPx > 0)) return;
        const double target = metresPerPx * 90.0;
        double step = pow(10.0, floor(log10(target)));
        if (target / step >= 5) step *= 5;
        else if (target / step >= 2) step *= 2;
        char text[16];
        if (step >= 1000) snprintf(text, sizeof(text), "%g km", step / 1000.0);
        else snprintf(text, sizeof(text), "%g m", step);

        lv_obj_set_width(scaleBar, (lv_coord_t)lround(step / metresPerPx));
        lv_label_set_text(scaleLabel, text);
        lv_obj_move_foreground(scaleBox);
    }

    static void update_station_objects_impl();

    void update_station_objects() {
        update_station_objects_impl();
        updateScaleBar();
    }

    static void update_station_objects_impl() {
        if (!map_canvas || !map_canvas_buf) return;

        stationHitZoneCount = 0;

        // Draw traces FIRST (under icons)
        draw_station_traces();
        draw_own_trace();

        // Markers by slot: 0 = my position, i + 1 = mapStations[i]
        static_assert(MAP_STATIONS_HIT_MAX == MAP_STATIONS_MAX + 1, "one tap zone per station plus mine");
        // Work arrays kept static: off the LVGL task stack (this runs in LVGL context only)
        struct Mk { bool vis; int x, y; int8_t idx; const char* call; const char* sym; };
        static Mk mk[MAP_STATIONS_MAX + 1];
        for (auto& m : mk) m = Mk{};
        char mySymbol[32];
        double uiLat, uiLon;
        Beacon* currentBeacon = &Config.beacons[myBeaconsIndex];
        if (gpsFilter.getUiPosition(&uiLat, &uiLon)) {
            int myX, myY;
            MapMath::latLonToPixel(uiLat, uiLon,
                          map_center_lat, map_center_lon, map_current_zoom, &myX, &myY);
            if (myX >= 0 && myX < MAP_SPRITE_SIZE && myY >= 0 && myY < MAP_SPRITE_SIZE) {
                snprintf(mySymbol, sizeof(mySymbol), "%s%s",
                         currentBeacon->overlay.c_str(), currentBeacon->symbol.c_str());
                mk[0] = {true, myX, myY, -1, currentBeacon->callsign.c_str(), mySymbol};
            }
        }
        STATION_Utils::cleanOldMapStations();
        for (int i = 0; i < MAP_STATIONS_MAX; i++) {
            MapStation* station = STATION_Utils::getMapStation(i);
            if (station && station->valid && station->latitude != 0.0f && station->longitude != 0.0f) {
                int stX, stY;
                MapMath::latLonToPixel(station->latitude, station->longitude,
                              map_center_lat, map_center_lon, map_current_zoom, &stX, &stY);
                if (stX >= 0 && stX < MAP_SPRITE_SIZE && stY >= 0 && stY < MAP_SPRITE_SIZE) {
                    mk[i + 1] = {true, stX, stY, (int8_t)i,
                                 station->callsign.c_str(), station->symbol.c_str()};
                }
            }
        }

        // Groups: each marker not yet grouped founds a group (my position first),
        // and takes the ungrouped markers whose icon overlaps its own. No chaining
        // from neighbour to neighbour, so a group never stretches across the map.
        constexpr int N = MAP_STATIONS_MAX + 1;
        constexpr int overlapDistance = SYMBOL_SIZE;   // icons that really overlap on the T-Deck screen
        static int root[N];
        static int size[N];
        static long sumX[N], sumY[N];
        for (int i = 0; i < N; i++) { root[i] = -1; size[i] = 0; sumX[i] = 0; sumY[i] = 0; }
        for (int a = 0; a < N; a++) {
            if (!mk[a].vis || root[a] >= 0) continue;
            for (int b = a; b < N; b++) {
                if (!mk[b].vis || root[b] >= 0) continue;
                if (abs(mk[a].x - mk[b].x) < overlapDistance && abs(mk[a].y - mk[b].y) < overlapDistance) {
                    root[b] = a;
                    size[a]++;
                    sumX[a] += mk[b].x;
                    sumY[a] += mk[b].y;
                }
            }
        }

        if (spiderExpandedSlot < 0 || spiderExpandedSlot >= N || !mk[spiderExpandedSlot].vis
            || size[root[spiderExpandedSlot]] < 2)
            spiderExpandedSlot = -1;
        const int openRoot = spiderExpandedSlot >= 0 ? root[spiderExpandedSlot] : -1;

        // Outside the open group: single stations as usual, a collapsed group as
        // one badge with its number of stations, at the group's centre
        for (int i = 0; i < N; i++) {
            if (!mk[i].vis || root[i] == openRoot) continue;
            const int r = root[i];
            if (size[r] >= 2) {
                if (i == r) drawGroupBadge(sumX[r] / size[r], sumY[r] / size[r], size[r], (int8_t)r);
                continue;
            }
            drawStationOnCanvas(mk[i].x, mk[i].y, mk[i].call, mk[i].sym, mk[i].idx, (int8_t)i);
        }
        if (openRoot < 0) return;

        // Open group: centre dot, members on rings around it, each keeping its
        // true bearing from the centre as closely as possible
        static int members[N];
        static double bearings[N];
        int n = 0;
        long cxs = 0, cys = 0;
        for (int i = 0; i < N; i++) if (mk[i].vis && root[i] == openRoot) { cxs += mk[i].x; cys += mk[i].y; n++; }
        const int centerX = cxs / n, centerY = cys / n;
        n = 0;
        for (int i = 0; i < N; i++) {
            if (!mk[i].vis || root[i] != openRoot) continue;
            members[n] = i;
            bearings[n] = atan2((double)(mk[i].y - centerY), (double)(mk[i].x - centerX));
            n++;
        }
        for (int i = 1; i < n; i++) {   // sort by bearing
            const int m = members[i]; const double bb = bearings[i];
            int j = i;
            while (j > 0 && bearings[j - 1] > bb) { members[j] = members[j - 1]; bearings[j] = bearings[j - 1]; j--; }
            members[j] = m; bearings[j] = bb;
        }

        lv_draw_line_dsc_t line_dsc;
        lv_draw_line_dsc_init(&line_dsc);
        line_dsc.color = lv_color_hex(0x000000);
        line_dsc.width = 1;
        static int dispX[N], dispY[N];
        static double dispAngle[N];
        double ringOffset = -M_PI / 2.0;
        for (int m = 0; m < n; m++) {
            // Eight stations per ring; denser groups grow outwards ring by ring
            const int ring = m / 8, ringStart = ring * 8;
            const int ringCount = std::min(8, n - ringStart);
            const int ringIndex = m - ringStart;
            if (ringIndex == 0) {
                double sx = 0.0, sy = 0.0;
                for (int k = 0; k < ringCount; k++) {
                    const double dev = bearings[ringStart + k] - (2.0 * M_PI * k) / ringCount;
                    sx += cos(dev); sy += sin(dev);
                }
                if (sx != 0.0 || sy != 0.0) ringOffset = atan2(sy, sx);
            }
            const double angle = ringOffset + (2.0 * M_PI * ringIndex) / ringCount;
            // Radius just large enough for neighbouring call sign labels (~72 px) not to overlap
            const double fit = ringCount >= 2 ? 72.0 / (2.0 * sin(M_PI / ringCount)) : 32.0;
            const int radius = (int)lround(std::min(72.0, std::max(32.0, fit))) + ring * 28;
            const int i = members[m];
            dispAngle[i] = angle;
            dispX[i] = std::max(40, std::min(MAP_SPRITE_SIZE - 40, centerX + (int)lround(cos(angle) * radius)));
            dispY[i] = std::max(12, std::min(MAP_SPRITE_SIZE - 32, centerY + (int)lround(sin(angle) * radius)));
            lv_point_t pts[2] = {{(lv_coord_t)mk[i].x, (lv_coord_t)mk[i].y},
                                 {(lv_coord_t)dispX[i], (lv_coord_t)dispY[i]}};
            lv_canvas_draw_line(map_canvas, pts, 2, &line_dsc);
        }
        lv_draw_rect_dsc_t dot;
        lv_draw_rect_dsc_init(&dot);
        dot.radius = LV_RADIUS_CIRCLE;
        dot.bg_opa = LV_OPA_COVER;
        dot.bg_color = lv_color_hex(0x000000);
        lv_canvas_draw_rect(map_canvas, centerX - 3, centerY - 3, 7, 7, &dot);
        for (int m = 0; m < n; m++) {
            const int i = members[m];
            drawStationOnCanvas(dispX[i], dispY[i], mk[i].call, mk[i].sym, mk[i].idx, (int8_t)i, 64, dispAngle[i]);
        }
    }

    void draw_station_traces() {
        if (!map_canvas) return;

        uint32_t now = millis();
        lv_draw_line_dsc_t line_dsc;
        lv_draw_line_dsc_init(&line_dsc);
        line_dsc.color = lv_color_hex(0x0055FF);
        line_dsc.width = 2;
        line_dsc.opa   = LV_OPA_COVER;

        for (int s = 0; s < MAP_STATIONS_MAX; s++) {
            MapStation* station = STATION_Utils::getMapStation(s);
            if (!station || !station->valid || station->traceCount < 1) continue;

            static lv_point_t pts[TRACE_MAX_POINTS + 1];
            int validPts = 0;

            for (int i = 0; i < station->traceCount; i++) {
                int idx = (station->traceHead - station->traceCount + i + TRACE_MAX_POINTS) % TRACE_MAX_POINTS;
                if ((now - station->trace[idx].time) > TRACE_TTL_MS) continue;
                int px, py;
                MapMath::latLonToPixel(station->trace[idx].lat, station->trace[idx].lon,
                              map_center_lat, map_center_lon, map_current_zoom, &px, &py);
                if (px < -MAP_SPRITE_SIZE || px > 2 * MAP_SPRITE_SIZE ||
                    py < -MAP_SPRITE_SIZE || py > 2 * MAP_SPRITE_SIZE) continue;
                pts[validPts].x = px;
                pts[validPts].y = py;
                validPts++;
            }

            int cx, cy;
            MapMath::latLonToPixel(station->latitude, station->longitude,
                          map_center_lat, map_center_lon, map_current_zoom, &cx, &cy);
            pts[validPts].x = cx;
            pts[validPts].y = cy;
            validPts++;

            if (validPts >= 2)
                lv_canvas_draw_line(map_canvas, pts, validPts, &line_dsc);
        }
    }

    // Max points for combined SD + RAM trace rendering
    static constexpr int TRACE_RENDER_MAX = 1024;
    static lv_point_t* trace_points = nullptr;   // TRACE_RENDER_MAX points, PSRAM, allocated once

    void draw_own_trace() {
        if (!map_canvas || !map_canvas_buf) return;
        if (!trace_points) {
            trace_points = (lv_point_t*)heap_caps_malloc(TRACE_RENDER_MAX * sizeof(lv_point_t), MALLOC_CAP_SPIRAM);
            if (!trace_points) return;
        }

        // Pixel skip threshold based on zoom (avoid overdraw)
        int minPixDist2 = 0;
        if (map_current_zoom <= 10)      minPixDist2 = 144;
        else if (map_current_zoom <= 12) minPixDist2 = 36;
        else if (map_current_zoom <= 14) minPixDist2 = 9;

        int validPts = 0;
        int lastX = INT_MIN, lastY = INT_MIN;

        // Helper lambda: project + pixel-skip + append
        auto addPixelPoint = [&](float lat, float lon) {
            if (validPts >= TRACE_RENDER_MAX - 1) return;  // Reserve 1 for current pos
            int x, y;
            MapMath::latLonToPixel(lat, lon,
                          map_center_lat, map_center_lon, map_current_zoom,
                          &x, &y);
            if (minPixDist2 > 0 && validPts > 0) {
                int dx = x - lastX, dy = y - lastY;
                if (dx * dx + dy * dy < minPixDist2) return;
            }
            trace_points[validPts++] = { (lv_coord_t)x, (lv_coord_t)y };
            lastX = x;
            lastY = y;
        };

        // 1. SD points — viewport bounding box
        float cornerLat, cornerLon;
        float minLat = 90, maxLat = -90, minLon = 180, maxLon = -180;
        // Compute viewport bounds from sprite corners
        int corners[4][2] = { {0,0}, {MAP_SPRITE_SIZE,0}, {0,MAP_SPRITE_SIZE}, {MAP_SPRITE_SIZE,MAP_SPRITE_SIZE} };
        for (auto& c : corners) {
            MapMath::pixelToLatLon(c[0], c[1], map_current_zoom,
                          map_center_lat, map_center_lon,
                          &cornerLat, &cornerLon);
            if (cornerLat < minLat) minLat = cornerLat;
            if (cornerLat > maxLat) maxLat = cornerLat;
            if (cornerLon < minLon) minLon = cornerLon;
            if (cornerLon > maxLon) maxLon = cornerLon;
        }

        // Draw helper
        auto drawCurrentSegment = [&]() {
            if (validPts >= 2) {
                lv_draw_line_dsc_t line_dsc;
                lv_draw_line_dsc_init(&line_dsc);
                line_dsc.color = lv_color_hex(0x9933FF);
                line_dsc.width = 2;
                line_dsc.opa   = LV_OPA_COVER;
                lv_canvas_draw_line(map_canvas, trace_points, validPts, &line_dsc);
            }
            validPts = 0;
            lastX = INT_MIN;
            lastY = INT_MIN;
        };

        // 1. SD points
        // SD read buffers: PSRAM, allocated once
        static TraceRecord* sdBuf = nullptr;
        static int* sdIndices = nullptr;
        if (!sdBuf) sdBuf = (TraceRecord*)heap_caps_malloc(512 * sizeof(TraceRecord), MALLOC_CAP_SPIRAM);
        if (!sdIndices) sdIndices = (int*)heap_caps_malloc(512 * sizeof(int), MALLOC_CAP_SPIRAM);
        if (!sdBuf || !sdIndices) return;
        int sdCount = TraceSD::readViewport(minLat, maxLat, minLon, maxLon, sdBuf, 512, sdIndices);
        
        // Break the polyline when consecutive points are separated by a long
        // time gap AND a real distance (GPS lost while moving): prevents a
        // straight line across the map. A stop in place (same time gap, GPS
        // drift of a few metres) keeps the line continuous.
        static constexpr uint32_t TRACE_TIME_BREAK_MS = 2 * 60 * 1000;
        static constexpr float TRACE_DIST_BREAK_M = 50.0f;
        uint32_t lastPointTimeMs = 0;
        float lastPointLat = 0.0f, lastPointLon = 0.0f;

        for (int i = 0; i < sdCount; ++i) {
            // Break on topological skip (viewport-filtered gap) OR time + distance gap
            bool topoBreak = (i > 0 && sdIndices[i] != sdIndices[i - 1] + 1);
            bool timeBreak = (i > 0 &&
                              sdBuf[i].time_ms - sdBuf[i - 1].time_ms > TRACE_TIME_BREAK_MS &&
                              calcDist(sdBuf[i - 1].lat, sdBuf[i - 1].lon,
                                       sdBuf[i].lat, sdBuf[i].lon) > TRACE_DIST_BREAK_M);
            if (topoBreak || timeBreak) {
                drawCurrentSegment();
            }
            addPixelPoint(sdBuf[i].lat, sdBuf[i].lon);
            lastPointTimeMs = sdBuf[i].time_ms;
            lastPointLat = sdBuf[i].lat;
            lastPointLon = sdBuf[i].lon;
        }

        // 2. Current position (tip of the trace)
        double uiLat, uiLon;
        if (gpsFilter.getUiPosition(&uiLat, &uiLon) && validPts < TRACE_RENDER_MAX) {
            // Break if current position is far from the last SD point in time AND distance.
            if (sdCount > 0 && millis() - lastPointTimeMs > TRACE_TIME_BREAK_MS &&
                calcDist(lastPointLat, lastPointLon, (float)uiLat, (float)uiLon) > TRACE_DIST_BREAK_M) {
                drawCurrentSegment();
            }
            int cx, cy;
            MapMath::latLonToPixel(uiLat, uiLon,
                          map_center_lat, map_center_lon, map_current_zoom,
                          &cx, &cy);
            trace_points[validPts++] = { (lv_coord_t)cx, (lv_coord_t)cy };
        }

        // Draw final segment
        drawCurrentSegment();
    }

} // namespace MapRender

#endif // USE_LVGL_UI
