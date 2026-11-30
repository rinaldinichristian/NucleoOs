// minimap_view — LovyanGFX renderer for the Wi-Fi Minimap app (compact 240x135, companion guide,
// and native 320x240 external display layout). Pure drawing, no ESP-IDF radio/framework calls.
#pragma once
#include <M5GFX.h>
#include <stdint.h>
#include "minimap_core.h"

typedef enum {
    MM_ST_OK = 0,
    MM_ST_NOWIFI,
    MM_ST_BUSY,
    MM_ST_NOCSI
} mm_status_t;

typedef struct {
    const mm_state_t *mm;
    const pd_state_t *pd;
    const pd_state_t *faro;    // NULL when no Faro beacon is heard
    mm_status_t status;
    uint32_t    now_ms;
    int         csi_rate;
    int         faro_rate;
    bool        scanning;      // async AP scan currently in flight
    bool        saved_flash;   // brief "SAVED" feedback indicator
    const char *ssid;
} mm_view_model_t;

// Compact Cardputer 240-wide content area [top, top+h).
void mm_draw_compact(LovyanGFX &g, int top, int h, const mm_view_model_t &m);

// Companion summary on Cardputer while the external 320x240 panel owns the map.
void mm_draw_guide(LovyanGFX &g, int top, int h, const mm_view_model_t &m);

// Native 320x240 external panel, composited in horizontal strips shifted up by `oy`.
void mm_draw_large(LovyanGFX &g, int oy, const mm_view_model_t &m);

// Touch layout constants on the 320x240 external panel (panel coordinates).
#define MM_LG_MAP_X   8
#define MM_LG_MAP_Y   40
#define MM_LG_CELL    9
#define MM_LG_MAP_W   (MM_GRID_W * MM_LG_CELL)
#define MM_LG_MAP_H   (MM_GRID_H * MM_LG_CELL)

#define MM_LG_MODE_X  186
#define MM_LG_MODE_Y  4
#define MM_LG_MODE_W  126
#define MM_LG_MODE_H  28

#define MM_LG_BTN_Y   194
#define MM_LG_BTN_H   38
#define MM_LG_BTN_W   72
#define MM_LG_BTN_X(i) (8 + (i) * 78)
