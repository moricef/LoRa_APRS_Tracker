/* LVGL UI for T-Deck Plus
 * Touchscreen-based user interface using LVGL library
 */

#ifdef USE_LVGL_UI

#include <esp_log.h>
#include <esp_heap_caps.h>
static const char *TAG = "LVGL";

#include <APRSPacketLib.h>
#include <Arduino.h>
#include <FS.h>
#if defined(CROWPANEL_ADVANCE_35)
#include "LGFX_CrowPanel_35.h"
#else
#include "LGFX_TDeck.h"
#endif
#include <NMEAGPS.h>
#include "gps_utils.h"
#include <Arduino.h>
#include <esp_wifi.h>
#include <lvgl.h>
#define TOUCH_MODULES_GT911
#include "battery_utils.h"
#include "display.h"
#include "ble_utils.h"
#include "board_pinout.h"
#include "configuration.h"
#include "custom_characters.h"
#include "lora_aprs_bg.h"
#include "lora_aprs_logo.h"
#include "lora_utils.h"
#include "lvgl_ui.h"
#include "msg_utils.h"
#include "notification_utils.h"
#include "sd_logger.h"
#include "station_utils.h"
#include "storage_utils.h"
#include "utils.h"
#include "wifi_utils.h"
#include <SD.h> // Added because used for sent messages
// Touch handled natively by LovyanGFX (GT911 in LGFX classes)
#include <Wire.h>
#include <algorithm> // For std::sort
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>

#include "ui_map_manager.h" // Include the new map manager
#include "ui_common.h"       // UI shared constants and accessors
#include "ui_popups.h"       // Popup notifications module
#include "ui_settings.h"     // Settings screens module
#include "ui_dashboard.h"    // Dashboard screen module
#include "ui_messaging.h"    // Messaging screens module

// Symbols shared with non-LVGL builds (defined in shared_symbols.cpp)
extern SemaphoreHandle_t spiMutex;
extern const char *symbolArray[];
extern const int symbolArraySize;
extern const uint8_t *symbolsAPRS[];

// Expose variables defined in shared_symbols.cpp to UIMapManager namespace
namespace UIMapManager {
// Definitions for externs in ui_map_manager.h
const char *const *symbolArray = ::symbolArray;
const int &symbolArraySize = ::symbolArraySize;
const uint8_t *const *symbolsAPRS = ::symbolsAPRS;
}

// External data sources
extern Configuration Config;
extern uint8_t myBeaconsIndex;
extern int myBeaconsSize;
extern gps_fix gpsFix;
extern bool WiFiConnected;
extern bool WiFiEcoMode;
extern bool WiFiUserDisabled;
extern bool bluetoothActive;
extern bool bluetoothConnected;
extern String batteryVoltage;
extern APRSPacket lastReceivedPacket;
extern bool sendUpdate; // Set to true to trigger beacon transmission
extern uint8_t loraIndex;
extern int loraIndexSize;
extern bool displayEcoMode;
extern uint8_t screenBrightness;
extern int mapStationsCount; // Station counter for the map
                             // information bar

// LVGL buffer size (use partial buffer to save memory, full buffer in PSRAM)
#define LVGL_BUF_SIZE (UI_SCREEN_WIDTH * UI_SCREEN_HEIGHT)


// Touch is read via tft.getTouch() — LovyanGFX handles GT911 natively

// LVGL display buffer (in PSRAM)
static lv_disp_draw_buf_t draw_buf;
static lv_color_t *buf1 = nullptr;
static lv_color_t *buf2 = nullptr;

// LVGL display and input drivers
static lv_disp_drv_t disp_drv;
static lv_indev_drv_t indev_drv;

// Display eco mode (screen dimming after inactivity)
// Timeout is configured via Config.display.timeout (in seconds)
uint32_t lastActivityTime = 0;        // Non-static: accessed by UISettings
bool screenDimmed = false;            // Non-static: accessed by UISettings
static bool screenLocked = false;
static bool lockQPending = false;
static uint32_t lockQTime = 0;
// While locked the screen stays dark and swallows every input, which users
// read as a freeze. Any touch or key lights it briefly with the unlock hint.
static const uint32_t LOCK_HINT_MS = 3000;
static bool lockHintRequested = false;
static uint32_t lockHintUntil = 0;
static lv_obj_t *lockHint = nullptr;
// While locked the screen is really off: panel asleep, touch controller
// asleep, LVGL refresh paused. Data keeps being updated in memory.
static bool displaySleeping = false;
#if defined(TTGO_T_DECK_PLUS) || defined(TTGO_T_DECK_GPS)
// GT911 interrupt line. Not declared to LovyanGFX (pin_int = -1 in
// LGFX_TDeck.h), so its Touch_GT911::sleep()/wakeup() cannot drive it:
// held low while asleep, and a high pulse wakes the controller up.
static const int TOUCH_INT_PIN = 16;
#endif

// Note: Dashboard screen and labels are now in UIDashboard module (ui_dashboard.cpp)

// Note: Messages screen is now in UIMessaging module (ui_messaging.cpp)

// Brightness range constants (PWM values)
static const uint8_t BRIGHT_MIN = 50;
static const uint8_t BRIGHT_MAX = 255;


// LVGL tick tracking
uint32_t last_tick = 0;  // Non-static: accessed by UISettings for blocking loops

// Track if LVGL display is already initialized
static bool lvgl_display_initialized = false;

// Display flush callback
// Note: pushImageDMA() cannot be used here because LVGL draw buffers are in PSRAM
// (ps_malloc), and ESP32 SPI DMA requires source buffers in internal SRAM.
static void disp_flush_cb(lv_disp_drv_t *drv, const lv_area_t *area,
                          lv_color_t *color_p) {
    uint32_t w = (area->x2 - area->x1 + 1);
    uint32_t h = (area->y2 - area->y1 + 1);
    if (spiMutex != NULL && xSemaphoreTakeRecursive(spiMutex, portMAX_DELAY) == pdTRUE) {
        tft.pushImage(area->x1, area->y1, w, h, (uint16_t *)color_p);
        xSemaphoreGiveRecursive(spiMutex);
    }
    lv_disp_flush_ready(drv);
}

// Touch read callback
static uint32_t lastTouchDebug = 0;
static bool absorbTouchUntilRelease = false;   // absorbe le toucher de réveil jusqu'au relâchement
static void touch_read_cb(lv_indev_drv_t *drv, lv_indev_data_t *data) {
  uint16_t x = 0, y = 0;
  if (screenLocked) {   // touch controller asleep: only Q then Space unlocks
    data->state = LV_INDEV_STATE_REL;
    return;
  }
  if (tft.getTouch(&x, &y)) {
    // Reset activity timer on touch
    lastActivityTime = millis();

    // Always reassert backlight on touch — guards against LEDC channel loss
    // (GPIO 42 shared between LovyanGFX Light_PWM and Arduino analogWrite)
    displaySetBrightness(screenBrightness);

    if (screenDimmed) {
      screenDimmed = false;
      absorbTouchUntilRelease = true;   // ce toucher réveille, il ne doit pas cliquer
      if (lv_scr_act() == MapState::screen_map) {
        setCpuFrequencyMhz(240);
        ESP_LOGI(TAG, "Screen woken up, CPU boosted to %d MHz (map)",
                      getCpuFrequencyMhz());
        UIMapManager::redraw_map_canvas();
      } else {
        ESP_LOGI(TAG, "Screen woken up by touch");
      }
      SD_Logger::logScreenState(false);
    }

    if (absorbTouchUntilRelease) {
      data->state = LV_INDEV_STATE_REL;   // tant que le doigt reste posé après réveil
    } else {
      data->state = LV_INDEV_STATE_PR;
      data->point.x = x;
      data->point.y = y;
    }

    if (millis() - lastTouchDebug > 500) {
      ESP_LOGD(TAG, "Touch x=%d y=%d", x, y);
      lastTouchDebug = millis();
    }
  } else {
    absorbTouchUntilRelease = false;   // doigt relâché → réarme pour le prochain vrai toucher
    data->state = LV_INDEV_STATE_REL;
  }
}

// Note: Setup, Freq, Speed, Callsign, Display, Sound, WiFi, Bluetooth screens
// are now in UISettings module (ui_settings.cpp)

// Note: drawAPRSSymbol and button callbacks are now in UIDashboard module (ui_dashboard.cpp)

// Create the main dashboard screen
// Note: create_dashboard is now in UIDashboard module (ui_dashboard.cpp)

// =============================================================================
// UIScreens namespace - Getters for other modules (ui_popups, etc.)
// Delegates to UIMessaging module
// =============================================================================

namespace UIScreens {
    lv_obj_t* getMainScreen() { return UIDashboard::getMainScreen(); }
    lv_obj_t* getMsgScreen() { return UIMessaging::getMsgScreen(); }
    lv_obj_t* getMsgTabview() { return UIMessaging::getMsgTabview(); }
    lv_obj_t* getContactsList() { return UIMessaging::getContactsList(); }
    bool isInitialized() { return UIDashboard::getMainScreen() != nullptr; }
    void populateContactsList() { UIMessaging::refreshContactsList(); }
}

// Open messages screen (called from UIDashboard) - delegates to UIMessaging
void LVGL_UI::openMessagesScreen() {
    UIMessaging::openMessagesScreen();
}

// Open compose screen with prefilled callsign - delegates to UIMessaging
void LVGL_UI::open_compose_with_callsign(const String &callsign) {
    UIMessaging::openComposeWithCallsign(callsign);
}

namespace LVGL_UI {
  // Screenshot for /screenshot. LVGL may only be used from loop(), so the web
  // server task posts a request and waits for loop() to render it. The buffer
  // is allocated once in PSRAM and reused (screen size never changes).
  static const uint32_t BMP_HEADER_BYTES = 14 + 40 + 12;   // file + info + RGB565 masks
  static SemaphoreHandle_t shotDone = nullptr;
  static volatile bool shotRequested = false;
  static bool shotOk = false;
  static uint8_t *shotBuf = nullptr;
  static size_t shotCapacity = 0;
  static size_t shotLength = 0;

  static void put16(uint8_t *p, uint16_t v) { p[0] = v; p[1] = v >> 8; }
  static void put32(uint8_t *p, uint32_t v) { put16(p, v); put16(p + 2, v >> 16); }

  static void serviceScreenshot() {
    if (!shotRequested) return;
    shotRequested = false;
    shotOk = false;

    lv_obj_t *scr = lv_scr_act();
    const uint32_t pixelBytes = lv_snapshot_buf_size_needed(scr, LV_IMG_CF_TRUE_COLOR);
    const size_t needed = BMP_HEADER_BYTES + pixelBytes;
    if (!shotBuf) {
      shotBuf = (uint8_t *)heap_caps_malloc(needed, MALLOC_CAP_SPIRAM);
      shotCapacity = shotBuf ? needed : 0;
    }

    lv_img_dsc_t dsc;
    if (needed <= shotCapacity &&
        lv_snapshot_take_to_buf(scr, LV_IMG_CF_TRUE_COLOR, &dsc,
                                shotBuf + BMP_HEADER_BYTES, pixelBytes) == LV_RES_OK &&
        (dsc.header.w * 2) % 4 == 0) {          // BMP rows must be 4-byte aligned
      const uint32_t w = dsc.header.w, h = dsc.header.h;
      const uint32_t imageBytes = w * h * 2;
      uint8_t *b = shotBuf;
      memset(b, 0, BMP_HEADER_BYTES);
      b[0] = 'B'; b[1] = 'M';
      put32(b + 2, BMP_HEADER_BYTES + imageBytes);
      put32(b + 10, BMP_HEADER_BYTES);
      put32(b + 14, 40);
      put32(b + 18, w);
      put32(b + 22, (uint32_t)(-(int32_t)h));   // negative height: rows top-down
      put16(b + 26, 1);
      put16(b + 28, 16);
      put32(b + 30, 3);                         // BI_BITFIELDS
      put32(b + 34, imageBytes);
      put32(b + 54, 0xF800);
      put32(b + 58, 0x07E0);
      put32(b + 62, 0x001F);
#if LV_COLOR_16_SWAP
      // The display wants big-endian RGB565, BMP little-endian.
      uint8_t *px = b + BMP_HEADER_BYTES;
      for (uint32_t i = 0; i < imageBytes; i += 2) std::swap(px[i], px[i + 1]);
#endif
      shotLength = BMP_HEADER_BYTES + imageBytes;
      shotOk = true;
      ESP_LOGI(TAG, "Screenshot %ux%u (%u bytes)", (unsigned)w, (unsigned)h, (unsigned)shotLength);
    } else {
      ESP_LOGW(TAG, "Screenshot failed (%u bytes needed)", (unsigned)needed);
    }
    xSemaphoreGive(shotDone);
  }

  bool takeScreenshot(const uint8_t **data, size_t *size, uint32_t timeoutMs) {
    if (!shotDone) shotDone = xSemaphoreCreateBinary();   // only the web task calls this
    if (!shotDone) return false;
    xSemaphoreTake(shotDone, 0);                // drop a give left by a timed-out request
    shotRequested = true;
    if (xSemaphoreTake(shotDone, pdMS_TO_TICKS(timeoutMs)) != pdTRUE) {
      shotRequested = false;
      return false;
    }
    if (!shotOk) return false;
    *data = shotBuf;
    *size = shotLength;
    return true;
  }

#if defined(TTGO_T_DECK_PLUS) || defined(TTGO_T_DECK_GPS)
  // Wakes the GT911 and checks that it did: high pulse on its interrupt line,
  // then its product ID ("911") read until it answers, 200 ms at most, at
  // either I2C address (0x14 / 0x5D; LovyanGFX probes both only at init);
  // up to three pulses. Then its status register is cleared, as
  // lora-aprs-pager does after its wake, and LovyanGFX gets the address that
  // answered. A pulse alone left touch dead after some unlocks.
  static void gt911Wake() {
    auto *touch = tft.touch();
    if (!touch) return;
    auto cfg = touch->config();
    const int current = cfg.i2c_addr;
    const int other = (current == 0x14) ? 0x5D : 0x14;
    const uint32_t start = millis();
    int found = -1;
    int pulses = 0;
    while (found < 0 && pulses < 3) {
      pulses++;
      pinMode(TOUCH_INT_PIN, OUTPUT);
      digitalWrite(TOUCH_INT_PIN, HIGH);
      delay(8);
      pinMode(TOUCH_INT_PIN, INPUT);
      const uint32_t t0 = millis();
      do {
        delay(20);
        for (int addr : {current, other}) {
          uint8_t reg[2] = {0x81, 0x40};
          uint8_t id[4] = {0};
          if (lgfx::i2c::transactionWriteRead(cfg.i2c_port, addr, reg, 2, id, 4, cfg.freq).has_value() &&
              id[0] == '9' && id[1] == '1' && id[2] == '1') {
            found = addr;
            break;
          }
        }
      } while (found < 0 && millis() - t0 < 200);
      if (found < 0) ESP_LOGW(TAG, "Touch wake: GT911 silent after pulse %d", pulses);
    }
    if (found < 0) {
      ESP_LOGE(TAG, "Touch wake failed after %d pulses", pulses);
      return;
    }
    if (found != current) {
      // The GT911 restarted (its address is latched at restart): let it
      // finish, then run LovyanGFX's touch init again at the new address.
      cfg.i2c_addr = found;
      touch->config(cfg);
      delay(100);
      const bool ok = tft.reinitTouch();
      ESP_LOGI(TAG, "Touch re-initialised at 0x%02X%s", (int)touch->config().i2c_addr, ok ? "" : " (failed)");
    } else {
      static const uint8_t clearStatus[3] = {0x81, 0x4E, 0x00};   // GT911 status register
      lgfx::i2c::transactionWrite(cfg.i2c_port, found, clearStatus, 3, cfg.freq);
    }
    ESP_LOGI(TAG, "Touch awake: GT911 at 0x%02X after %d pulse(s), %lu ms", found, pulses,
             (unsigned long)(millis() - start));
  }
#endif

  static void displaySleep() {
    if (displaySleeping) return;
    displaySleeping = true;
    lv_disp_t *disp = lv_disp_get_default();
    if (disp && disp->refr_timer) lv_timer_pause(disp->refr_timer);
    if (spiMutex != NULL && xSemaphoreTakeRecursive(spiMutex, portMAX_DELAY) == pdTRUE) {
      tft.sleep();
      xSemaphoreGiveRecursive(spiMutex);
    }
#if defined(TTGO_T_DECK_PLUS) || defined(TTGO_T_DECK_GPS)
    // The GT911 takes its sleep command with its interrupt line held low
    // (same order as lora-aprs-pager on the T-Deck): line low first.
    pinMode(TOUCH_INT_PIN, OUTPUT);
    digitalWrite(TOUCH_INT_PIN, LOW);
#endif
    if (auto *touch = tft.touch()) touch->sleep();
    ESP_LOGI(TAG, "Display asleep (panel, touch, refresh)");
  }

  static void displayWake() {
    if (!displaySleeping) return;
    displaySleeping = false;
#if defined(TTGO_T_DECK_PLUS) || defined(TTGO_T_DECK_GPS)
    gt911Wake();
#else
    if (auto *touch = tft.touch()) touch->wakeup();
#endif
    if (spiMutex != NULL && xSemaphoreTakeRecursive(spiMutex, portMAX_DELAY) == pdTRUE) {
      tft.wakeup();
      xSemaphoreGiveRecursive(spiMutex);
    }
    lv_disp_t *disp = lv_disp_get_default();
    if (disp && disp->refr_timer) lv_timer_resume(disp->refr_timer);
    lv_obj_invalidate(lv_scr_act());
    lv_obj_invalidate(lv_layer_top());
  }

  bool isDisplaySleeping() { return displaySleeping; }

  static void hideLockHint() {
    lockHintUntil = 0;
    if (lockHint) lv_obj_add_flag(lockHint, LV_OBJ_FLAG_HIDDEN);
  }

  // Called from loop(), not from the input callbacks: creating LVGL objects
  // inside an indev read callback would reenter lv_timer_handler().
  static void updateLockHint() {
    if (!screenLocked) {
      lockHintRequested = false;
      if (lockHintUntil) hideLockHint();
      return;
    }
    const uint32_t now = millis();
    if (lockHintRequested) {
      lockHintRequested = false;
      if (!lockHint) {
        lockHint = lv_label_create(lv_layer_top());
        lv_label_set_text(lockHint, LV_SYMBOL_EYE_CLOSE " Screen locked\nPress Q then Space");
        lv_obj_set_style_text_font(lockHint, &lv_font_montserrat_18, 0);
        lv_obj_set_style_text_align(lockHint, LV_TEXT_ALIGN_CENTER, 0);
        lv_obj_set_style_text_color(lockHint, lv_color_white(), 0);
        lv_obj_set_style_bg_color(lockHint, lv_color_black(), 0);
        lv_obj_set_style_bg_opa(lockHint, LV_OPA_80, 0);
        lv_obj_set_style_border_color(lockHint, lv_color_white(), 0);
        lv_obj_set_style_border_width(lockHint, 2, 0);
        lv_obj_set_style_radius(lockHint, 8, 0);
        lv_obj_set_style_pad_all(lockHint, 12, 0);
        lv_obj_center(lockHint);
      }
      lv_obj_clear_flag(lockHint, LV_OBJ_FLAG_HIDDEN);
      lv_obj_move_foreground(lockHint);
      if (!lockHintUntil) {
        displayWake();
        displaySetBrightness(screenBrightness);
      }
      lockHintUntil = now + LOCK_HINT_MS;
    } else if (lockHintUntil && (int32_t)(now - lockHintUntil) >= 0) {
      hideLockHint();
      tft.setBrightness(0);
      displaySleep();
    }
  }

  bool handleScreenLockKey(char key) {
    if (!screenLocked) {
      lockQPending = false;
      return false;
    }

    const uint32_t now = millis();
    lockHintRequested = true;
    if (key == 'q' || key == 'Q') {
      lockQPending = true;
      lockQTime = now;
      return true;
    }

    const bool unlock = key == ' ' && lockQPending && now - lockQTime <= 1000;
    lockQPending = false;
    if (unlock) {
      lockHintRequested = false;
      hideLockHint();
      screenLocked = false;
      screenDimmed = false;
      lastActivityTime = now;
      absorbTouchUntilRelease = true;
      displayWake();
      displaySetBrightness(screenBrightness);
      if (lv_scr_act() == MapState::screen_map) {
        setCpuFrequencyMhz(240);
        UIMapManager::redraw_map_canvas();
      }
      SD_Logger::logScreenState(false);
      ESP_LOGI(TAG, "Screen unlocked by Q then Space");
    }
    return true;
  }

  // Splash and init screens shown during boot
  static lv_obj_t *screen_splash = nullptr;
  static lv_obj_t *screen_init = nullptr;
  static lv_obj_t *init_status_label = nullptr;
#if LV_COLOR_16_SWAP
  static uint8_t *swapped_logo = nullptr;
  static lv_img_dsc_t swapped_dsc;
#endif

  void initLvglDisplay() {
    if (spiMutex == NULL) {
      spiMutex = xSemaphoreCreateRecursiveMutex();
    }
// Turn off backlight during init to avoid garbage display
#ifdef BOARD_BL_PIN
    pinMode(BOARD_BL_PIN, OUTPUT);
    digitalWrite(BOARD_BL_PIN, LOW);
#endif

    // Storage is not mounted yet (STORAGE_Utils::setup runs after the splash):
    // full brightness for the splash, the saved value is loaded once storage is up.
    screenBrightness = 255;
    // Ensure brightness is within valid range
    if (screenBrightness < BRIGHT_MIN)
      screenBrightness = BRIGHT_MIN;
    if (screenBrightness > BRIGHT_MAX)
      screenBrightness = BRIGHT_MAX;

    // Init TFT
    tft.init();
#if defined(CROWPANEL_ADVANCE_35)
    tft.setRotation(3); // Landscape 180°
#else
    tft.setRotation(1); // Standard landscape
#endif
    tft.fillScreen(TFT_BLACK); // Clear to black before showing anything

// Now turn on backlight with saved brightness
  displaySetBrightness(screenBrightness);

    // Initialize LVGL if not already done
    if (!lvgl_display_initialized) {
      lv_init();

// Allocate display buffers in PSRAM
#ifdef BOARD_HAS_PSRAM
      buf1 = (lv_color_t *)ps_malloc(LVGL_BUF_SIZE * sizeof(lv_color_t));
      buf2 = (lv_color_t *)ps_malloc(LVGL_BUF_SIZE * sizeof(lv_color_t));
#else
      buf1 = (lv_color_t *)malloc(LVGL_BUF_SIZE * sizeof(lv_color_t));
      buf2 = nullptr;
#endif

      if (buf1) {
        lv_disp_draw_buf_init(&draw_buf, buf1, buf2, LVGL_BUF_SIZE);
        lv_disp_drv_init(&disp_drv);
        disp_drv.hor_res = UI_SCREEN_WIDTH;
        disp_drv.ver_res = UI_SCREEN_HEIGHT;
        disp_drv.flush_cb = disp_flush_cb;
        disp_drv.draw_buf = &draw_buf;
        disp_drv.full_refresh = (buf2 != nullptr) ? 1 : 0;
        lv_disp_drv_register(&disp_drv);
      }
      lvgl_display_initialized = true;
    }
  }

  void showSplashScreen(uint8_t loraIndex, const char *version) {
    ESP_LOGD(TAG, "Showing splash screen");

    initLvglDisplay();

    // Create splash screen
    screen_splash = lv_obj_create(NULL);
    lv_obj_set_style_bg_color(screen_splash, lv_color_hex(0xffffff),
                              0); // White background for logo

    // LoRa APRS Logo image
    lv_obj_t *logo = lv_img_create(screen_splash);
#if LV_COLOR_16_SWAP
    // Logo data is little-endian RGB565 but LVGL expects big-endian:
    // swap the two color bytes of each pixel (3-byte triplets: color_lo, color_hi, alpha)
    if (!swapped_logo) {
      swapped_logo = (uint8_t *)ps_malloc(lora_aprs_logo.data_size);
      if (swapped_logo) {
        const uint8_t *src = lora_aprs_logo.data;
        for (uint32_t i = 0; i < lora_aprs_logo.data_size; i += 3) {
          swapped_logo[i]     = src[i + 1];  // color_hi → byte 0
          swapped_logo[i + 1] = src[i];      // color_lo → byte 1
          swapped_logo[i + 2] = src[i + 2];  // alpha unchanged
        }
        swapped_dsc = lora_aprs_logo;
        swapped_dsc.data = swapped_logo;
      }
    }
    lv_img_set_src(logo, swapped_logo ? &swapped_dsc : &lora_aprs_logo);
#else
    lv_img_set_src(logo, &lora_aprs_logo);
#endif
#if defined(CROWPANEL_ADVANCE_35)
    lv_img_set_zoom(logo, 384); // 256 is 1x, 384 is 1.5x
    lv_obj_align(logo, LV_ALIGN_TOP_MID, 0, 50);
#else
    lv_obj_align(logo, LV_ALIGN_TOP_MID, 0, 30);
#endif

    // Subtitle: (TRACKER)
    lv_obj_t *subtitle = lv_label_create(screen_splash);
    lv_label_set_text(subtitle, "(TRACKER)");
    lv_obj_set_style_text_color(subtitle, lv_color_hex(0x0066cc),
                                0); // Blue to match logo
    lv_obj_set_style_text_font(subtitle, &lv_font_montserrat_18, 0);
#if defined(CROWPANEL_ADVANCE_35)
    lv_obj_align(subtitle, LV_ALIGN_TOP_MID, 0, 160);
#else
    lv_obj_align(subtitle, LV_ALIGN_TOP_MID, 0, 115);
#endif

    // Active LoRa profile
    const char *profileName =
        (loraIndex < Config.loraTypes.size())
            ? Config.loraTypes[loraIndex].profileName.c_str()
            : "??";
    char freqBuf[40];
    snprintf(freqBuf, sizeof(freqBuf), "LoRa [%s]", profileName);
    lv_obj_t *freq_label = lv_label_create(screen_splash);
    lv_label_set_text(freq_label, freqBuf);
    lv_obj_set_style_text_color(freq_label, lv_color_hex(0x0033cc),
                                0); // Blue to match LoRa logo
#if defined(CROWPANEL_ADVANCE_35)
    lv_obj_align(freq_label, LV_ALIGN_CENTER, 0, 70);
#else
    lv_obj_align(freq_label, LV_ALIGN_CENTER, 0, 40);
#endif

    // Firmware version
    lv_obj_t *ver_label = lv_label_create(screen_splash);
    lv_label_set_text(ver_label, "v" UI_VERSION);
    lv_obj_set_style_text_color(ver_label, lv_color_hex(0xcc0000),
                                0); // Red to match APRS logo
#if defined(CROWPANEL_ADVANCE_35)
    lv_obj_align(ver_label, LV_ALIGN_BOTTOM_MID, 0, -60);
#else
    lv_obj_align(ver_label, LV_ALIGN_BOTTOM_MID, 0, -50);
#endif

    // Project maintainer
    lv_obj_t *ui_label = lv_label_create(screen_splash);
    lv_label_set_text(ui_label, "F4MLV LVGL UI Edition");
    lv_obj_set_style_text_color(ui_label, lv_color_hex(0x0066cc), 0); // Blue
    lv_obj_set_style_text_font(ui_label, &lv_font_montserrat_12, 0);
    lv_obj_align(ui_label, LV_ALIGN_BOTTOM_MID, 0, -32);

    // Load and display
    lv_scr_load(screen_splash);
    lv_refr_now(NULL);

    // Brief delay then switch to init screen
    delay(2400);

    ESP_LOGD(TAG, "Splash done, showing init screen");
  }

  void showInitScreen() {
    // Keep splash screen visible, just add init status label on it
    if (!screen_splash) {
      ESP_LOGE(TAG, "Splash screen not available for init");
      return;
    }

    // Add status label to splash screen (below the version info)
    init_status_label = lv_label_create(screen_splash);
    lv_label_set_text(init_status_label, "Initialisation...");
    lv_obj_set_style_text_color(init_status_label, lv_color_hex(0x0066cc),
                                0); // Blue to match logo
    lv_obj_set_style_text_font(init_status_label, &lv_font_montserrat_14, 0);
#if defined(CROWPANEL_ADVANCE_35)
    lv_obj_align(init_status_label, LV_ALIGN_BOTTOM_MID, 0, -15);
#else
    lv_obj_align(init_status_label, LV_ALIGN_BOTTOM_MID, 0, -10);
#endif

    lv_refr_now(NULL);
  }

  void updateInitStatus(const char *status) {
    if (init_status_label && lv_obj_is_valid(init_status_label)) {
      lv_label_set_text(init_status_label, status);
      lv_refr_now(NULL);
    }
    ESP_LOGI(TAG, "Init: %s", status);
  }

  void hideInitScreen() {
    // Delete splash screen (which now contains the init label)
    if (screen_splash) {
      lv_obj_del(screen_splash);
      screen_splash = nullptr;
      init_status_label = nullptr;
#if LV_COLOR_16_SWAP
      // Free the byte-swapped logo copy (no longer needed after splash)
      if (swapped_logo) { free(swapped_logo); swapped_logo = nullptr; }
#endif
    }
  }

  void setup() {
    ESP_LOGI(TAG, "Initializing...");

    // Initialize tick counter
    last_tick = millis();

    // Load saved settings from storage
    STATION_Utils::loadIndex(2); // Screen Brightness value
    STATION_Utils::loadIndex(3); // Display Eco Mode
    STATION_Utils::loadIndex(4); // ECO Timeout value
    STATION_Utils::loadIndex(5); // Sound Volume
    // Ensure brightness is within valid range for slider
    if (screenBrightness < BRIGHT_MIN)
      screenBrightness = BRIGHT_MIN;
    if (screenBrightness > BRIGHT_MAX)
      screenBrightness = BRIGHT_MAX;
    ESP_LOGI(TAG, "Loaded brightness: %d", screenBrightness);

    // Only initialize display if not already done by splash screen
    if (!lvgl_display_initialized) {
// Set backlight with saved brightness
      displaySetBrightness(screenBrightness);

      // Re-init TFT for LVGL
      tft.init();
#if defined(CROWPANEL_ADVANCE_35)
      tft.setRotation(3); // Landscape 180°
#else
      tft.setRotation(1); // Landscape, keyboard at bottom
#endif

      // Initialize LVGL
      lv_init();

// Allocate display buffers in PSRAM
#ifdef BOARD_HAS_PSRAM
      buf1 = (lv_color_t *)ps_malloc(LVGL_BUF_SIZE * sizeof(lv_color_t));
      buf2 = (lv_color_t *)ps_malloc(LVGL_BUF_SIZE * sizeof(lv_color_t));
      ESP_LOGI(TAG, "Using PSRAM for display buffers");
#else
      buf1 = (lv_color_t *)malloc(LVGL_BUF_SIZE * sizeof(lv_color_t));
      buf2 = nullptr;
      ESP_LOGI(TAG, "Using RAM for display buffer");
#endif

      if (!buf1) {
        ESP_LOGE(TAG, "Failed to allocate display buffer!");
        return;
      }

      // Initialize display buffer
      lv_disp_draw_buf_init(&draw_buf, buf1, buf2, LVGL_BUF_SIZE);

      // Initialize display driver
      lv_disp_drv_init(&disp_drv);
      disp_drv.hor_res = UI_SCREEN_WIDTH;
      disp_drv.ver_res = UI_SCREEN_HEIGHT;
      disp_drv.flush_cb = disp_flush_cb;
      disp_drv.draw_buf = &draw_buf;
      disp_drv.full_refresh =
          (buf2 != nullptr) ? 1 : 0; // Full refresh if double buffered
      lv_disp_drv_register(&disp_drv);
      lvgl_display_initialized = true;
    } else {
      ESP_LOGD(TAG, "Display already initialized by splash screen");
    }

    // Initialize touch input (GT911 managed natively by LovyanGFX)
    lv_indev_drv_init(&indev_drv);
    indev_drv.type = LV_INDEV_TYPE_POINTER;
    indev_drv.read_cb = touch_read_cb;
    lv_indev_drv_register(&indev_drv);
    ESP_LOGI(TAG, "Touch input registered (LGFX native GT911)");

    // Create the UI (dashboard module)
    UIDashboard::createDashboard();

    // Clean up any remaining init screens
    if (screen_splash) {
      lv_obj_del(screen_splash);
      screen_splash = nullptr;
    }
    if (screen_init) {
      lv_obj_del(screen_init);
      screen_init = nullptr;
      init_status_label = nullptr;
    }

    // Force initial refresh
    lv_obj_invalidate(lv_scr_act());
    lv_refr_now(NULL);
    ESP_LOGD(TAG, "Forced initial refresh");

    // Initialize activity timer for eco mode
    lastActivityTime = millis();

    ESP_LOGI(TAG, "UI Ready");
  }

  static uint32_t last_data_update = 0;
  static String last_callsign = "";

  void loop() {
    // Update LVGL tick
    uint32_t now = millis();
    uint32_t elapsed = now - last_tick;
    lv_tick_inc(elapsed);
    last_tick = now;

#ifdef DEBUG
    // Debug heartbeat every 5 seconds
    static uint32_t lastHeartbeat = 0;
    if (now - lastHeartbeat >= 5000) {
      lastHeartbeat = now;
      ESP_LOGD(TAG, "HB heap=%u eco=%d dimmed=%d bright=%d",
                    ESP.getFreeHeap(), displayEcoMode ? 1 : 0,
                    screenDimmed ? 1 : 0, screenBrightness);
    }
#endif

    // Handle LVGL tasks
    lv_timer_handler();
    updateLockHint();
    serviceScreenshot();

    // Check if Web-Conf was requested from Settings (deferred to avoid reentrancy)
    UISettings::checkPendingWebConf();

    // Display eco mode: dim screen after inactivity timeout
    // Use fresh millis() value since lastActivityTime may have been updated
    // during lv_timer_handler()
    if (displayEcoMode && !screenDimmed) {
      uint32_t currentTime = millis();
      uint32_t ecoTimeoutMs =
          Config.display.timeout * 1000; // Config is in seconds
      if (currentTime - lastActivityTime >= ecoTimeoutMs) {
        screenDimmed = true;
#if defined(TTGO_T_DECK_PLUS) || defined(TTGO_T_DECK_GPS)
        // Only boards with a keyboard can type the Q + Space unlock sequence.
        screenLocked = true;
        lockQPending = false;
#endif
        tft.setBrightness(0); // Turn off backlight
        if (screenLocked) displaySleep();
        // Reduce CPU to 80 MHz if on map screen
        if (lv_scr_act() == MapState::screen_map) {
          setCpuFrequencyMhz(80);
          ESP_LOGI(TAG,
              "Screen dimmed (eco mode), CPU reduced to %d MHz (map)",
              getCpuFrequencyMhz());
        } else {
          ESP_LOGI(TAG, "Screen locked (eco timeout)");
        }
        SD_Logger::logScreenState(true); // Log screen dimmed
      }
    }

    // Update data every second
    if (now - last_data_update >= 1000) {
      last_data_update = now;

      // Update callsign and symbol if changed
      Beacon *currentBeacon = &Config.beacons[myBeaconsIndex];
      if (currentBeacon->callsign != last_callsign) {
        last_callsign = currentBeacon->callsign;
        UIDashboard::updateCallsign(last_callsign.c_str());
        // Update APRS symbol when beacon changes (overlay + symbol)
        String fullSymbol = currentBeacon->overlay + currentBeacon->symbol;
        UIDashboard::drawAPRSSymbol(fullSymbol.c_str());
      }

      // Compact GNSS status and detailed settings page, including loss of fix.
      UIDashboard::updateGPS(gpsFix.satellites, gpsFix.valid.location);
      UISettings::updateGNSS(gpsFix.latitude(), gpsFix.longitude(), gpsFix.alt.whole,
                             gpsFix.speed_kph(), gpsFix.satellites, gpsHdop(),
                             gpsFix.valid.location);

      // Update date/time from GPS
      if (gpsFix.valid.time && gpsFix.valid.date) {
        UIDashboard::updateTime(gpsFix.dateTime.date, gpsFix.dateTime.month, 2000 + gpsFix.dateTime.year,
                   gpsFix.dateTime.hours, gpsFix.dateTime.minutes, gpsFix.dateTime.seconds);
      }

      // Update battery
      if (batteryVoltage.length() > 0) {
        float voltage = batteryVoltage.toFloat();
        int percent = BATTERY_Utils::getPercentVoltageBattery(voltage).toInt();
        UIDashboard::updateBattery(percent, voltage);
      }

      // Update WiFi status
      UIDashboard::updateWiFi(WiFiConnected, WiFiConnected ? WIFI_Utils::getRSSI() : 0);

      // Update Bluetooth status
      UIDashboard::updateBluetooth();

      // Update LoRa info and last RX stations
      UIDashboard::refreshLoRaInfo();
      UIDashboard::updateLastRx();

      // Update Stats tab if currently active
      UIMessaging::refreshStatsIfActive();
    }
  }

  // Update functions - delegated to UIDashboard module
  void updateGPS(double lat, double lng, double alt, double speed, int sats, double hdop) {
    UIDashboard::updateGPS(sats, gpsFix.valid.location);
    UISettings::updateGNSS(lat, lng, alt, speed, sats, hdop, gpsFix.valid.location);
  }

  void updateBattery(int percent, float voltage) {
    UIDashboard::updateBattery(percent, voltage);
  }

  void updateLoRa(const char *lastRx, int rssi) {
    UIDashboard::updateLoRa(lastRx, rssi);
  }

  void refreshLoRaInfo() {
    UIDashboard::refreshLoRaInfo();
  }

  void updateWiFi(bool connected, int rssi) {
    UIDashboard::updateWiFi(connected, rssi);
  }

  // RX Message popup - delegated to UIPopups module
  void showMessage(const char *from, const char *message) {
    UIPopups::showMessage(from, message);
  }

  void updateCallsign(const char *callsign) {
    UIDashboard::updateCallsign(callsign);
  }

  void updateTime(int day, int month, int year, int hour, int minute, int second) {
    UIDashboard::updateTime(day, month, year, hour, minute, second);
  }

  // Beacon pending popup - delegated to UIPopups module
  void showBeaconPending() {
    UIPopups::showBeaconPending();
  }

  void hideBeaconPending() {
    UIPopups::hideBeaconPending();
  }

  // Close all popups - delegated to UIPopups module
  void closeAllPopups() {
    UIPopups::closeAll();
  }

  // TX packet popup - delegated to UIPopups module
  void showTxPacket(const char *packet) {
    UIPopups::showTxPacket(packet);
  }

  // RX LoRa packet popup - delegated to UIPopups module
  void showRxPacket(const char *packet) {
    UIPopups::showRxPacket(packet);
  }

  // WiFi Eco Mode popup - delegated to UIPopups module
  void showWiFiEcoMode() {
    UIPopups::showWiFiEcoMode();
  }

  // Caps Lock popup - delegated to UIPopups module
  void showCapsLockPopup(bool active) {
    UIPopups::showCapsLockPopup(active);
  }

  // Add Contact prompt - delegated to UIPopups module
  void showAddContactPrompt(const char *callsign) {
    UIPopups::showAddContactPrompt(callsign);
  }

  // Handle physical keyboard for compose screen - delegates to UIMessaging
  void handleComposeKeyboard(char key) {
    UIMessaging::handleComposeKeyboard(key);
  }

  void showBootWebConfig() {
    UISettings::showBootWebConfig();
  }

  // Return to main dashboard screen - delegated to UIDashboard module
  void return_to_dashboard() {
    UIDashboard::returnToDashboard();
  }

  // Refresh frames list if visible - delegates to UIMessaging
  void refreshFramesList() {
    UIMessaging::refreshFramesList();
  }

  }

#endif // USE_LVGL_UI
