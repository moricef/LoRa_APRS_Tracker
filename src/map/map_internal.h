/* Internal shared declarations for map_engine modules.
 * Not part of the public API.
 */
#ifndef MAP_INTERNAL_H
#define MAP_INTERNAL_H

#ifdef USE_LVGL_UI

#include "map_engine.h"
#include "ui_map_manager.h"
#include <esp_log.h>
#include <esp_heap_caps.h>
#include <new>
#include <utility>

template <typename T, typename... Args>
inline T* psram_new(Args&&... args) {
    void* mem = heap_caps_malloc(sizeof(T), MALLOC_CAP_SPIRAM);
    if (!mem) return nullptr;
    return new (mem) T(std::forward<Args>(args)...);
}

template <typename T>
inline void psram_delete(T* ptr) {
    if (!ptr) return;
    ptr->~T();
    heap_caps_free(ptr);
}

namespace MapEngine {

    // --- Shared tag ---
    extern const char* TAG_ENGINE;

    extern volatile bool renderActive_;
    extern volatile bool deferredClearRequested;

} // namespace MapEngine

#endif // USE_LVGL_UI
#endif // MAP_INTERNAL_H
