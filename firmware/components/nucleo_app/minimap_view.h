// minimap_view — LovyanGFX renderer for Minimap (2D tactical videogame radar & 3D point-cloud view).
// Supports Cardputer 240x135 compact screen, companion guide, and native 320x240 external display.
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
    bool        scanning;      // async AP sweep in progress
    bool        saved_flash;   // brief "SAVED" feedback
    bool        imu_ok;        // BMI270 IMU active (Cardputer ADV)
    bool        mic_ok;        // microphone acoustic fusion active
    bool        ftm_ok;        // at least one FTM/RTT measurement received
    const char *ssid;
} mm_view_model_t;

void mm_draw_compact(LovyanGFX &g, int top, int h, const mm_view_model_t &m);
void mm_draw_guide(LovyanGFX &g, int top, int h, const mm_view_model_t &m);
void mm_draw_large(LovyanGFX &g, int oy, const mm_view_model_t &m);

// Touch layout constants on the 320x240 external panel (panel coordinates).
#define MM_LG_MAP_X    6
#define MM_LG_MAP_Y    38
#define MM_LG_CELL     9
#define MM_LG_MAP_W    (MM_GRID_W * MM_LG_CELL)
#define MM_LG_MAP_H    (MM_GRID_H * MM_LG_CELL)

#define MM_LG_VIEW_X   150
#define MM_LG_VIEW_Y   4
#define MM_LG_VIEW_W   58
#define MM_LG_VIEW_H   28

#define MM_LG_MODE_X   214
#define MM_LG_MODE_Y   4
#define MM_LG_MODE_W   100
#define MM_LG_MODE_H   28

#define MM_LG_BTN_Y    194
#define MM_LG_BTN_H    38
#define MM_LG_BTN_W    72
#define MM_LG_BTN_X(i) (8 + (i) * 78)
