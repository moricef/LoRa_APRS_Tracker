# LoRa APRS Tracker - LVGL UI Edition

[Experimental LACF 3.0.0-dev.2 setup and tests](test/lacf_host/README.md)

![PlatformIO](https://img.shields.io/badge/PlatformIO-ready-orange)
![Version](https://img.shields.io/badge/version-2.11.3-blue)
![License](https://img.shields.io/badge/license-GPL-green)

**ESP32-S3 LoRa APRS tracker with modern touchscreen interface for Lilygo T-Deck Plus and CrowPanel Advance 3.5", plus classic OLED tracker for T-Beam V1.2**

This is a fork of [CA2RXU's LoRa APRS Tracker](https://github.com/richonguzman/LoRa_APRS_Tracker) (original README kept in [README_CA2RXU.md](README_CA2RXU.md)) featuring a complete LVGL-based touchscreen interface with a raster map (offline PMTiles archive or tile folders, online OpenStreetMap tiles over Wi-Fi), LovyanGFX graphics library for enhanced performance, advanced APRS messaging, and optimized memory management.

## Support this project

[<img src="https://github.com/richonguzman/LoRa_APRS_Tracker/blob/main/images/github-sponsors.png">](https://github.com/sponsors/moricef)     [<img src="https://github.com/richonguzman/LoRa_APRS_Tracker/blob/main/images/paypalme.png">](https://paypal.me/moricef09)

This fork is based on the work of [CA2RXU](https://github.com/richonguzman/LoRa_APRS_Tracker). Consider supporting the original project too: [GitHub Sponsors](https://github.com/sponsors/richonguzman) | [PayPal](http://paypal.me/richonguzman)

## Screenshots

|<img src="docs/t-deck_dashboard.png" width="220">|<img src="docs/tdeck_raster_map.png" width="220">|<img src="docs/tdeck_messaging_conversation.png" width="220">|
|:-:|:-:|:-:|
| **Dashboard** | **Map with activity halos** | **Messaging** |
|<img src="docs/tdeck_messaging_frames.png" width="220">|<img src="docs/tdeck_gnss.png" width="220">|<img src="docs/tdeck_lora_profiles.png" width="220">|
| **Frames** | **GNSS** | **LoRa Profiles** |

> *Screenshots taken on a T-Deck Plus.*

---
## What's New in v2.13.1+dev (development build)
- **Whole 16 MB flash on the T-Deck Plus** - 8 MB for the program and 7.9 MB for internal files (was 3 MB and 0.9 MB, 12 MB unused). The configuration stored in the T-Deck is erased by this update: export it from the web configuration first.
- **No SD card needed** - APRS symbols are built into the firmware. Without a card the map still shows stations, traces, halos and Wi-Fi tiles on a plain background. A card can be put in or pulled out while running.
- **Scale bar and every zoom level** - A scale bar at the bottom left of the map; without a PMTiles archive, every zoom level from 4 to 17.
- **Wi-Fi turns itself on for the map** - When tiles are missing the map connects to the configured network by itself (setting "Turn Wi-Fi on when the map needs tiles").
- **Screen really off when locked** - Panel, touch controller and drawing are stopped until Q then Space.
- **No more map freezes from the SD card** - A card failing writes could freeze the screen for seconds per downloaded tile; tile writes now stop after two failures.

## What's New in v2.13.0+dev (development build)
- **Raster map only** - Vector maps (VectMaps, NPK) are no longer read. The map code is about 2,000 lines smaller and the memory it used now goes to the raster tile cache.
- **PMTiles archive** - A whole region fits in one file, `/LoRa_Tracker/Maps/REGION/REGION.pmtiles`, with every zoom level it contains (for example Z4 to Z17).
- **Tiles over Wi-Fi** - Missing tiles are downloaded from OpenStreetMap when Wi-Fi is on, shown at once, then kept on the SD card in `/LoRa_Tracker/Maps/Online` for offline use. The tile server address is set in the web configuration (Display); leave it empty to disable downloads.
- **Activity halos** - Coloured halos show how active each heard station is (see [Activity halos](#activity-halos) below).
- **Wi-Fi switches itself off** - Station Wi-Fi turns off after 5 minutes without a network or 15 minutes unused, so a forgotten Wi-Fi does not drain the battery.
- **Start position** - Without a GPS fix the map opens on the last known position, then on the first heard station.

## What's New in v2.11.3
- **Readable "no map" message** - Without maps on the SD card, the map screen drew its message mostly off the left edge of the screen. It is now centred and gives both paths: `/LoRa_Tracker/VectMaps/REGION/` for vector maps and `/LoRa_Tracker/Maps/REGION/z/x/y.png` for raster tiles.
- **Wiki link** - The web flasher pages now link the user guide.

## What's New in v2.11.2
- **Unlock reminder** - On the locked T-Deck, a touch or any key lights the screen for 3 seconds with "Screen locked / Press Q then Space", then turns it off again. Before, the screen stayed black and ignored every input, so the lock looked like a freeze.

## What's New in v2.11.1
- **Trackball on the locked T-Deck** - Double and multiple trackball clicks no longer turn on the backlight of the locked screen, which left a lit but unresponsive display.

---
## What's New in v2.11.0
- **Batch message deletion** - Long press a message in a conversation to enter selection mode, select as many as needed, and the reply button becomes a trash button that deletes them in one pass.
- **Faster conversation list** - Listing conversations opened every file just to read its name and date. It now reads the directory directly: 7.3 s for 192 conversations before the change, measured on a user's device. Thanks to @n7uv for the logs.
- **Larger touch targets** - Title bar buttons (back, reply) were 25-28 px high in a 35 px bar, so taps on the last pixels of the bar hit nothing. Their sensitive area is extended without changing their look.
- **WiFi after switching networks** - Forcing public DNS servers also froze the IP address, so the tracker kept the address of the previous network after switching access points without a reboot. DHCP now stays active.
- **WiFi status** - The WiFi screen and APRS-IS uploads follow the real link state instead of a flag that stayed true for 30 s after the access point disappeared.
- **APRS reply-acks** - Outgoing messages use reply-ack numbers (`{MM}AA`), and an acknowledgement carried by an incoming message stops the retries.
- **BLE TNC2** - TNC2 frames are queued and sent over the standard Nordic UART Service.
- **Mic-E** - Encoding follows the active beacon profile, and decoded longitude offsets are normalized.
- **T-Deck SD card** - Accesses to the SD card, which shares its SPI bus with the LoRa radio and the display, are serialized.
- **T-Deck screen lock** - When ECO Mode turns the screen off, touch and keyboard are ignored until **Q** then **Space** are pressed within one second, so the device cannot wake up by accident in a pocket.
- **Quieter GPS log** - The "poor signal freeze" message is logged when the state changes, not once per second.
- **Idle power saving** - With the screen off, WiFi and BLE off and on battery, the main loop slows from about 880 to 16 iterations per second, letting the CPU sleep between ticks. LoRa reception, beacons and GPX recording are unaffected.
- **Log over HTTP** - `http://<tracker>/log` serves the SD card journal, `?grep=TEXT` filters it.

**In the devel build only:**
- **Native LoRa APRS frames** - Reception and optional transmission of the compact native format, selected by `loraConfig.txFormat`.

---
## What's New in v2.10.2
- **Much faster message navigation** - Building the conversation list re-read every conversation file in full, just to show the last line of each. With hundreds of correspondents this took close to a minute per screen change. Previews are now cached in PSRAM and validated by file mtime: an unchanged conversation is not read at all, and a changed one only has its last 256 bytes read. Thanks to @n7uv for the report.

---
## What's New in v2.10.1
- **Raster PNG tiles fixed** - PNG map tiles never rendered and every attempt permanently leaked an SD file descriptor, which eventually broke *all* SD access for the rest of the session (logs, statistics, GPX, station symbols). `renderPNGRaster()` was checking PNGdec's return value with JPEGDEC's convention — the two are opposite (`PNG_SUCCESS` is `0`). The same close-on-failure leak is fixed in the JPEG and symbol paths. Thanks to @cwb for the diagnosis and the fix (#2, #3).

---
## What's New in v2.10.0
- **Direct vs digipeated, everywhere** - The dashboard Last RX list is colour-coded again (green = heard directly, orange = via a digipeater), matching the Frames screen. The distinction had been lost when the dashboard moved to its RAM cache.
- **RF neighbourhood statistics** - Per-station RSSI/SNR averages are now computed from direct receptions only. On a digipeated frame those figures describe the digipeater, not the originating station, so a distant station used to inherit its relay's signal level. Stations never heard directly show `--` instead of a misleading value, and the 20-slot table evicts them before dropping a direct neighbour.
- **Delete APRS conversations** - Long press on a conversation to delete it.
- **Tracker WebConf SPA** - Web configuration is now organized as a sidebar/topbar SPA with Tracker-specific fields and visual identity, with a mobile layout so the whole configuration can be done from a phone.
- **LoRa profiles** - WebConf and LVGL settings share configurable LoRa profiles, including the default EU/WORLD, Poland, and UK profiles.
- **WiFi STA profiles** - Station WiFi settings support a multi-profile list instead of a single fixed configuration.
- **Messaging unread state** - APRS and Winlink unread counters are persisted, conversations with new messages are highlighted, and recent conversations move to the top when new traffic arrives.
- **Frames screen** - Frames and statistics are now opened from a dedicated dashboard button, leaving the Messages tabs focused on APRS, Winlink, and Contacts.
- **Stable web flasher** - T-Deck Plus 433MHz and CrowPanel Advance 3.5" stable builds are published as v2.10.0.

## What's New in v2.9.5
- **Digipeater fill-in mode** - New `digipeatAlias` setting (default `WIDE1-1`), separate from the beacon path, with a selector in the Repeater screen. The tracker relays stations not yet repeated by any digi, consuming `WIDE1-1` while preserving `WIDE2-1` for the next hop — useful to form a local tracker network when no digi/igate is in range
- **Digipeat safety guards** - Self-echo protection (never repeat our own beacon sent back by a neighbour) and refusal to repeat when the alias is already consumed (`ALIAS*`), which previously produced malformed `CALL**` paths
- **MAX17048 fuel gauge on CrowPanel** - Read through the LovyanGFX I2C driver, fixing the conflict with the GT911 touch controller sharing the same bus (battery monitoring was reported as "not found")
- **Touch wake-up fix** - The touch that wakes the screen from eco mode is now absorbed and no longer triggers the button underneath
- **Map station tap fix** - Station hit zones are converted to the live canvas position (pan and NAV sub-tile offsets), making taps reliable at any map offset

## What's New in v2.9.4
- **Web Flasher Multi-Board** - Single-page web installer with board selector: T-Deck Plus 433, CrowPanel 3.5", T-Beam V1.2
- **T-Beam V1.2 support** - Classic OLED tracker firmware with GNSS quality filtering and SmartBeacon advanced web config
- **Strict 3D Fix (PDOP)** - New configurable mode to enforce PDOP filtering for altitude reliability, with a visual indicator on the dashboard.
- **Persistent Map State** - Map's NAV memory pool and zoom/pan state are preserved across sessions to avoid PSRAM fragmentation and improve user experience.
- **NeoGPS migration** - Replaced TinyGPS++ (legacy 2013) with NeoGPS: coherent fix merging, HDOP from GGA, configurable sentence parsing
- **GPS Doppler cross-check filter** - New jitter rejection: when GPS reports low speed (< 8 km/h) but position barely moved (< 25m), the update is rejected. Fixes L76K Doppler noise at rest
- **HDOP quality indicator** - Satellite count on dashboard shows signal quality: `+` (≤ 2.0), `-` (2-5), `X` (> 5)
- **Trace z-order fix** - GPS traces now render under station icons
- **Map module refactoring** - `ui_map_manager.cpp` split into `map_state`, `map_tiles`, `map_render`, `map_input` modules (2247 → 655 lines)
- **PSRAM cache for GPS traces** - SD trace files are loaded into PSRAM at startup; viewport queries scan RAM instead of SD card, drastically improving map rendering performance
- **SmartBeacon-like trace compaction** - Replaced recursive Douglas-Peucker algorithm with speed/distance criteria similar to SmartBeacon for more natural trail preservation
- **mass_copy utility** - Python script for efficient bulk copying of map tiles to SD card (from IceNav-v3)

## What's New in v2.8.x
- **IceNav pan model** - Ported IceNav integer tile pan model: smooth inertia, no visual snap during async render, decoupled visual offset from render cycle
- **Async rendering Core 0** - Map tiles rendered on Core 0, UI runs on Core 1 without blocking. Double-buffered sprites for tear-free display
- **Fullscreen map** - Double-tap toggles fullscreen mode (hides title/info bars)
- **MapGPSFilter module** - GPS filtering as standalone KISS module with unit tests (GoogleTest)
- **Reliable GPS tracking** - HDOP-adaptive smoothing, stable at rest, responsive at speed, no km-scale jumps
- **Own GPS trace** - 500-point buffer with Douglas-Peucker auto-compaction and zoom-adaptive LOD rendering
- **SD logger** - GPS wall-clock timestamps, ESP_LOGW/E hook captures crash context automatically
- **+32KB DRAM recovered** - Removed useless DMA buffer in storage (PSRAM incompatible with SPI DMA on ESP32-S3)

## What's New in v2.7.x
- **ESP_LOG migration** - Replaced standard Serial.print with native ESP-IDF logging framework with colored terminal output
- **PSRAM LVGL Allocator** - Redirected UI memory to PSRAM to free up critical DRAM
- **NPK2 Multi-region support** - Support for "split packs" NPK2 map files with multi-region roaming
- **Wide Zoom Range** - Map support from Zoom 6 up to 17 with adaptive raster/vector switching
- **Vector map optimizations** - Increased NPK2 row buffer to 8KB in PSRAM for processing complex tiles
- **Web-Conf Stability** - Hardened against memory fragmentation and CPU starvation in configuration mode
- **GPX trace recorder** - Start/Stop button on map, saves tracks to SD card
- **Delta+ZigZag+VarInt NAV format** - 30-50% smaller tiles, compatible with IceNav-v3
- **Robust GPS filtering** - Advanced HDOP adaptive jitter filtering to prevent fake beacons and map spikes
- **NAV raw data cache** - PSRAM cache avoids SD re-reads after pan (30 tiles LRU)
- **Station traces with TTL** - 60-minute time-to-live for received station positions
- **Vector map rendering** - NAV format tiles with roads, paths, water bodies, buildings
- **Dual map modes** - Raster (JPEG/PNG) and Vector (NAV) with adaptive zoom
- **Statistics persistence** - LinkStats and per-station data saved to SD card
- **WiFi Station mode** - Connect to existing networks for internet access
- **APRS-IS Stability** - Extended logresp timeout to 10s with better connection cleanup
- **Display ECO slider** - Configurable timeout for screen dimming
- **Memory optimizations** - Fixed leaks, improved PSRAM usage
- **Stability and UI fixes** - BLE wake crash, SD logger infinite loop, dynamic callsign background width calculation

## Key Features

### Interface
- Full-color touchscreen UI (320x240) with LVGL 8.4
- **LovyanGFX** graphics library (replaces TFT_eSPI for better performance)
- Dashboard with real-time GPS, LoRa, WiFi, battery status
- Interactive raster map, offline or online
- APRS messaging with conversation view
- Touch-friendly configuration screens
- Physical QWERTY keyboard support

### Map System
- **Raster tiles** (OpenStreetMap layout), looked for in this order:
  1. a PMTiles archive `/LoRa_Tracker/Maps/REGION/REGION.pmtiles` (the archive must have the same name as its folder); every zoom level of the archive is available
  2. PNG or JPEG files `/LoRa_Tracker/Maps/REGION/z/x/y.png`
  3. tiles already downloaded, in `/LoRa_Tracker/Maps/Online/z/x/y.png`
  4. a download from the tile server when Wi-Fi is connected
- Without an archive, the zoom levels are 6, 7, 8, 10, 12 and 14
- APRS station display with symbols (primary/alternate tables)
- Activity halos around heard stations
- GPS tracking with auto-follow and manual pan

### Activity halos
Each station heard on the radio is drawn with a coloured halo around its symbol. The colour tells how many position packets were received from that station since the tracker was switched on:

| Colour | Packets heard |
|:-:|:-:|
| Blue | 1 |
| Cyan | about 3 |
| Green | about 7 |
| Yellow | about 20 |
| Red | 50 or more |

A red halo is therefore a station heard often (a fixed digipeater or iGate in range, for example), and a blue halo a station heard once. The halo does not show signal strength or distance. Small pale blue dots mark the earlier positions of moving stations. Where two halos overlap, the more active station is shown. The counters start again at zero at each power-on, so all halos are blue just after boot.

The halo is about one and a quarter times the size of the symbol (30 pixels up to zoom 10, 40 pixels from zoom 12). It can be switched off in the web configuration (Display, "Activity heat layer on the map"). The idea and colour ramp come from [platy-aprs](https://github.com/oumike/platy-aprs).

### APRS & Messaging
- Full LoRa APRS support (433MHz)
- Threaded message conversations
- Contact management (add/edit/delete)
- Quick reply from map or station list
- Message history on SD card
- LinkStats and per-station statistics (max 20 stations)

### Hardware
- **LVGL Boards (touchscreen)**: Lilygo T-Deck Plus 433MHz (ESP32-S3) · CrowPanel Advance 3.5" (ESP32-S3)
- **OLED Board (classic)**: Lilygo T-Beam V1.2 433MHz (ESP32)
- **Display (LVGL boards)**: 320x240 or 480x320 IPS touchscreen with brightness control
- **LoRa**: SX1262 module
- **GPS**: Internal GPS module
- **Storage**: SD card (A1 class recommended for fast tile loading)
- **Connectivity**: WiFi (AP + Station modes), Bluetooth LE

## Documentation & User Guide

**All instructions for installation, configuration, and usage can be found on the Wiki:**

📖 [**Read the Wiki / User Guide**](https://github.com/moricef/LoRa_APRS_Tracker/wiki)

You will find details about:
- Installation and first boot (Web Flasher / PlatformIO)
- SD card preparation and map tiles (the development build is described on the page [devel raster map](https://github.com/moricef/LoRa_APRS_Tracker/wiki/devel-raster-map))
- Messaging and UI operation
- Advanced settings

## Technical Details

**Memory**: ~88KB DRAM free during operation, PSRAM for tile/symbol cache and sprites

**Optimizations**:
- **PSRAM Asset Management**: UI allocator and tile/symbol cache redirected to PSRAM
- Synchronous tile rendering (decode + copy + cache)
- RGB565 byte-swap for correct LVGL colors
- Persistent viewport sprite (no fragmentation)
- LRU cache for decoded raster tiles, last downloaded tiles kept in PSRAM
- Negative cache to avoid repeated SD scans

**Power Management**:
- Display: configurable ECO timeout
- T-Deck screen lock: when ECO Mode turns the screen off, touch and keyboard are ignored until **Q** then **Space** are pressed within one second
- WiFi: off at boot, switches itself off after 5 min without network or 15 min unused
- BLE: auto-disable after 5 min
- GPS: sleep between beacons

## Credits

**Original firmware**: [CA2RXU - Ricardo](https://github.com/richonguzman/LoRa_APRS_Tracker)

**Libraries & inspiration**:
- [LVGL](https://lvgl.io/) - UI library
- [LovyanGFX](https://github.com/lovyan03/LovyanGFX) - Graphics library
- [IceNav-v3](https://github.com/jgauchia/IceNav-v3) - NAV format and vector rendering
- [platy-aprs](https://github.com/oumike/platy-aprs) by Michael A. Cojocari - activity heat layer on the map
- [wadamesh](https://github.com/ALLFATHER-BV/wadamesh) by ALLFATHER-BV - PMTiles archive reader for raster maps
- [aprs-symbols](https://github.com/hessu/aprs-symbols) by Heikki Hannikainen, OH7LZB - APRS symbol set built into the firmware (see its COPYRIGHT for each symbol's origin)

**Map data**: © [OpenStreetMap contributors](https://www.openstreetmap.org/copyright)

**LVGL UI development**: F4MLV

## Support This Project

If you find this project useful, please **star ⭐ the repo**!

[PayPal donation](https://paypal.me/moricef09) | [GitHub Sponsors](https://github.com/sponsors/moricef)

**Original project**: Support [CA2RXU](https://github.com/sponsors/richonguzman) too!

## License

Same license as original CA2RXU LoRa APRS Tracker.

## Issues & Support

**LVGL UI issues**: [Open issue on this fork](https://github.com/moricef/LoRa_APRS_Tracker/issues)

**General tracker issues**: See [original project](https://github.com/richonguzman/LoRa_APRS_Tracker)

---

73! F4MLV
