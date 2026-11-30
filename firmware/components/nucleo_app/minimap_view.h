// minimap_view — LovyanGFX renderer for Minimap (head-up 2D videogame radar, forward-looking 3D
// point cloud, always-visible micro-legend, and toggleable full legend overlay).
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
    bool        gyro_ok;       // BMI270 gyroscope actively tracking heading
    bool        mic_ok;
    const char *ssid;
} mm_view_model_t;

void mm_draw_compact(LovyanGFX &g, int top, int h, const mm_view_model_t &m);
void mm_draw_guide(LovyanGFX &g, int top, int h, const mm_view_model_t &m);
void mm_draw_large(LovyanGFX &g, int oy, const mm_view_model_t &m);

#define MM_LG_MAP_X    6
#define MM_LG_MAP_Y    36
#define MM_LG_MAP_W    216
#define MM_LG_MAP_H    148

#define MM_LG_VIEW_X   150
#define MM_LG_VIEW_Y   4
#define MM_LG_VIEW_W   58
#define MM_LG_VIEW_H   26

#define MM_LG_MODE_X   214
#define MM_LG_MODE_Y   4
#define MM_LG_MODE_W   100
#define MM_LG_MODE_H   26

#define MM_LG_BTN_Y    194
#define MM_LG_BTN_H    38
#define MM_LG_BTN_W    72
#define MM_LG_BTN_X(i) (8 + (i) * 78)
