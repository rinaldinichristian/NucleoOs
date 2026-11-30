// minimap_view — Videogame-style 2D/3D tactical radar & Two-Screen companion renderer.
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
    const pd_state_t *faro;
    mm_status_t status;
    uint32_t    now_ms;
    int         csi_rate;
    bool        scanning;
    bool        saved_flash;
    bool        gyro_ok;
    const char *ssid;
} mm_view_model_t;

void mm_draw_compact(LovyanGFX &g, int top, int h, const mm_view_model_t &m);
void mm_draw_guide(LovyanGFX &g, int top, int h, const mm_view_model_t &m);
void mm_draw_large_body(LovyanGFX &g, int oy, const mm_view_model_t &m);

// External 320x240 layout (direct-touch viewport, zero shortcut button row)
#define MM_LG_MAP_X    6
#define MM_LG_MAP_Y    34
#define MM_LG_MAP_W    308
#define MM_LG_MAP_H    200

// Interactive header badges on the 320x240 panel
#define MM_LG_VIEW_X   152
#define MM_LG_VIEW_Y   4
#define MM_LG_VIEW_W   44
#define MM_LG_VIEW_H   24

#define MM_LG_FILT_X   200
#define MM_LG_FILT_Y   4
#define MM_LG_FILT_W   52
#define MM_LG_FILT_H   24

#define MM_LG_RNG_X    256
#define MM_LG_RNG_Y    4
#define MM_LG_RNG_W    58
#define MM_LG_RNG_H    24
