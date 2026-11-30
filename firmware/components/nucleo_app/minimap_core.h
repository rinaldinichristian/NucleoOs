// minimap_core — 2D Wi-Fi wall & presence minimap engine (pure C, no ESP-IDF).
//
// Two selectable modes over one shared 2D occupancy grid:
//  - MM_MODE_SCAN: walk-scan mapping. At each visited cell, multi-AP RSSI observations update
//    estimated hotspot positions (signal-weighted centroids) and cast rays from each AP to the
//    scanner. Strong line-of-sight rays carve free space; rays with high excess attenuation
//    accumulate wall/obstacle confidence on unvisited barrier cells.
//  - MM_MODE_LIVE: real-time CSI presence overlay. Reuses presence_detect.c (52-tone L-LTF
//    Pearson-correlation motion detector) on the router link (and optional Faro ESP-NOW beacon)
//    to project live presence heat along the radio Fresnel corridors over the mapped floorplan.
#pragma once
#include <stdbool.h>
#include <stdint.h>
#include "presence_detect.h"
#ifdef __cplusplus
extern "C" {
#endif

#define MM_GRID_W      24       // 24 x 16 cells @ 0.5 m/cell = 12 m x 8 m
#define MM_GRID_H      16
#define MM_CELL_M      0.5f     // metres per grid cell
#define MM_MAX_APS     16       // tracked nearby Wi-Fi hotspots / APs
#define MM_WALL_THRESH 90       // wall_conf threshold to classify a cell as a wall

#define MM_CELL_VISITED     0x01
#define MM_CELL_MANUAL_WALL 0x02

typedef enum {
    MM_MODE_SCAN = 0,           // walk-scan: map walls & hotspots
    MM_MODE_LIVE = 1            // live: CSI presence overlay on the minimap
} mm_mode_t;

typedef struct {
    uint8_t free_conf;          // 0..255 open-floor confidence
    uint8_t wall_conf;          // 0..255 wall/obstacle attenuation confidence
    uint8_t heat;               // 0..255 live CSI presence heat
    uint8_t flags;              // MM_CELL_*
} mm_cell_t;

typedef struct {
    uint8_t  bssid[6];
    char     ssid[20];
    uint8_t  channel;
    int8_t   best_rssi;
    int8_t   last_rssi;
    float    est_x, est_y;      // estimated position in grid cell coordinates
    float    weight_sum;
    uint16_t samples;
    bool     is_router;
} mm_ap_t;

typedef struct {
    uint8_t bssid[6];
    char    ssid[20];
    uint8_t channel;
    int8_t  rssi;
} mm_scan_obs_t;

typedef struct {
    mm_mode_t mode;
    int       cur_x, cur_y;     // Cardputer position in grid cells
    mm_cell_t grid[MM_GRID_H][MM_GRID_W];
    mm_ap_t   aps[MM_MAX_APS];
    int       n_aps;
    int       router_ap_idx;    // index into aps[], or -1
    uint32_t  scan_count;
    float     faro_x, faro_y;   // optional second Cardputer (Faro) position on the map
    bool      has_faro;
    uint32_t  last_heat_ms;
    uint8_t   peak_heat;        // highest cell heat this step (0..255)
    int       hot_x, hot_y;     // coordinates of peak heat cell
} mm_state_t;

void mm_init(mm_state_t *m);
void mm_reset_map(mm_state_t *m);
void mm_set_mode(mm_state_t *m, mm_mode_t mode);
void mm_toggle_mode(mm_state_t *m);
bool mm_move(mm_state_t *m, int dx, int dy);
void mm_toggle_wall(mm_state_t *m, int x, int y);

// Ingest one multi-AP scan snapshot taken at (m->cur_x, m->cur_y).
// router_bssid may be NULL if not currently associated.
void mm_feed_scan(mm_state_t *m, const mm_scan_obs_t *obs, int count, const uint8_t *router_bssid);

// Step the live presence heatmap overlay (call at ~10-15 Hz in MM_MODE_LIVE).
// faro_pd may be NULL if no Faro beacon is active.
void mm_step_live(mm_state_t *m, const pd_state_t *router_pd, const pd_state_t *faro_pd, uint32_t now_ms);

bool mm_cell_is_wall(const mm_cell_t *c);
int  mm_wall_count(const mm_state_t *m);
int  mm_visited_count(const mm_state_t *m);

// Compact binary persistence (for /sd/system/config/minimap.bin).
// Returns bytes written (>0) or 0 on error.
int  mm_serialize(const mm_state_t *m, uint8_t *buf, int cap);
bool mm_deserialize(mm_state_t *m, const uint8_t *buf, int len);

#ifdef __cplusplus
}
#endif
