// minimap_core — 2D/3D LiDAR-style Wi-Fi & multi-sensor tactical minimap engine (pure C, no ESP-IDF).
//
// Combines:
//  - 32-sector (11.25 deg) 360-deg room perimeter & wall-distance profile driven by gyroscope + CSI
//    multipath selectivity + multi-node attenuation (maps walls 2..7.5 m away, not just next to you)
//  - 24x16 interior wall/obstacle grid updated by opportunistic multi-device ray-casting
//  - Strict sustained-trend filter so stationary devices never produce false moving targets
//  - Wi-Fi CSI 52-tone L-LTF human presence detection + Faro ESP-NOW + Microphone acoustic fusion
//  - Layer visibility filters (ALL / WALL / W+MV / DEV / MOVE) shared by 2D & 3D views
#pragma once
#include <stdbool.h>
#include <stdint.h>
#include "presence_detect.h"
#ifdef __cplusplus
extern "C" {
#endif

#define MM_GRID_W       24      // 24 x 16 cells @ 0.5 m/cell = 12 m x 8 m
#define MM_GRID_H       16
#define MM_CELL_M       0.5f
#define MM_MAX_NODES    12      // top 12 strongest/closest nodes (clean, no distant clutter)
#define MM_MAX_TARGETS  6       // verified moving targets (CSI humans + truly moving devices)
#define MM_TRAIL_LEN    6
#define MM_SECTORS      32      // 11.25 deg angular sectors for dense LiDAR 3D wall contours
#define MM_WALL_THRESH  55
#define MM_MIN_RSSI     -76     // ignore weak distant neighbor devices

#define MM_CELL_VISITED     0x01
#define MM_CELL_MANUAL_WALL 0x02

#define MM_LAY_WALLS        0x01
#define MM_LAY_DEVICES      0x02
#define MM_LAY_MOVERS       0x04
#define MM_LAY_ALL          0x07

typedef enum { MM_MODE_AUTO = 0, MM_MODE_SCAN = 1, MM_MODE_LIVE = 2 } mm_mode_t;
typedef enum { MM_VIEW_2D = 0, MM_VIEW_3D = 1 } mm_view_t;
typedef enum { MM_NODE_AP = 0, MM_NODE_ROUTER, MM_NODE_STA, MM_NODE_FARO } mm_node_kind_t;
typedef enum { MM_TGT_PRESENCE = 0, MM_TGT_DEVICE } mm_tgt_kind_t;

typedef struct {
    uint8_t free_conf;
    uint8_t wall_conf;
    uint8_t heat;
    uint8_t flags;
} mm_cell_t;

typedef struct {
    uint8_t  mac[6];
    uint8_t  kind;
    uint8_t  channel;
    int8_t   best_rssi;
    int8_t   last_rssi;
    int8_t   prev_rssi;
    int8_t   trend_dir;         // -1, 0, +1 sustained RSSI trend direction
    uint8_t  move_streak;       // consecutive sustained-delta samples required before moving=true
    float    est_x, est_y, est_z;
    float    weight_sum;
    uint16_t samples;
    uint32_t last_seen_ms;
    bool     moving;
} mm_node_t;

typedef struct {
    bool     active;
    uint8_t  kind;
    uint8_t  intensity;
    uint8_t  trail_n;
    char     tag[10];           // "HUMAN", "DEV:A4"
    float    x, y, z;
    float    trail_x[MM_TRAIL_LEN];
    float    trail_y[MM_TRAIL_LEN];
    uint32_t last_seen_ms;
    uint8_t  mac[6];
} mm_target_t;

typedef struct {
    uint8_t bssid[6];
    char    ssid[20];
    uint8_t channel;
    int8_t  rssi;
} mm_scan_obs_t;

typedef struct {
    mm_mode_t   mode;
    mm_view_t   view;
    uint8_t     layers;
    uint8_t     filter_idx;
    bool        show_legend;
    float       pos_x, pos_y;
    int         cur_x, cur_y;
    float       heading;        // radians (0 = +X, -PI/2 = -Y); driven live by BMI270 gyro
    float       cam_pitch;      // 3D vertical look pitch (radians)
    mm_cell_t   grid[MM_GRID_H][MM_GRID_W];
    mm_node_t   nodes[MM_MAX_NODES];
    int         n_nodes;
    int         router_idx;
    mm_target_t targets[MM_MAX_TARGETS];
    // 32-sector 360-deg room wall contour (cells from scan origin, 4..15 cells = 2..7.5 m)
    float       sec_dist[MM_SECTORS];
    uint8_t     sec_conf[MM_SECTORS];   // 0 = unscanned, 1..255 = confidence
    float       sec_ox, sec_oy;         // anchor origin of the sector ring
    float       base_spread;
    uint32_t    scan_count;
    uint32_t    pkt_count;
    float       faro_x, faro_y;
    bool        has_faro;
    uint8_t     mic_level;
    uint8_t     imu_moving;
    uint32_t    imu_steps;
    uint32_t    last_step_ms;
    uint8_t     peak_heat;
    int         hot_x, hot_y;
} mm_state_t;

void mm_init(mm_state_t *m);
void mm_reset_map(mm_state_t *m);
void mm_set_mode(mm_state_t *m, mm_mode_t mode);
void mm_cycle_mode(mm_state_t *m);
void mm_set_view(mm_state_t *m, mm_view_t view);
void mm_toggle_view(mm_state_t *m);
void mm_cycle_filter(mm_state_t *m);
const char *mm_filter_name(const mm_state_t *m);

bool mm_imu_step(mm_state_t *m, float stride_m);
void mm_steer(mm_state_t *m, float delta_rad);
void mm_toggle_wall(mm_state_t *m, int x, int y);

void mm_feed_scan(mm_state_t *m, const mm_scan_obs_t *obs, int count,
                  const uint8_t *router_bssid, uint32_t now_ms);
void mm_feed_radio_node(mm_state_t *m, const uint8_t mac[6], mm_node_kind_t kind,
                        int8_t rssi, uint8_t channel, uint32_t now_ms);
void mm_feed_csi_spread(mm_state_t *m, const uint8_t mac[6], float spread, int8_t rssi, uint32_t now_ms);
void mm_step(mm_state_t *m, const pd_state_t *router_pd, const pd_state_t *faro_pd,
             uint8_t mic_level, bool imu_moving, uint32_t now_ms);

bool mm_cell_is_wall(const mm_cell_t *c);
int  mm_wall_count(const mm_state_t *m);
int  mm_sector_count(const mm_state_t *m);
int  mm_active_targets(const mm_state_t *m);

int  mm_serialize(const mm_state_t *m, uint8_t *buf, int cap);
bool mm_deserialize(mm_state_t *m, const uint8_t *buf, int len);

#ifdef __cplusplus
}
#endif
