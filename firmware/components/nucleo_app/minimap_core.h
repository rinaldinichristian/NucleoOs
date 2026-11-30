// minimap_core — 2D/3D Wi-Fi & multi-sensor tactical minimap engine (pure C, no ESP-IDF).
//
// Builds a real-time 2D floorplan + 3D point cloud from:
//  - Directional RF/CSI scanning as the user turns (BMI270 gyroscope heading -> 16 angular sectors)
//  - Multi-AP attenuation ray-casting across all nearby hotspots
//  - Promiscuous Wi-Fi/LAN device discovery & movement tracking (moving STAs -> labeled blips + trails)
//  - Wi-Fi CSI 52-tone L-LTF human presence detection (router + optional Faro ESP-NOW beacon)
//  - Microphone acoustic fusion & IMU step dead-reckoning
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
#define MM_MAX_NODES    24
#define MM_MAX_TARGETS  8
#define MM_TRAIL_LEN    6
#define MM_MAX_POINTS   256
#define MM_SECTORS      16      // 22.5 deg directional scan sectors
#define MM_WALL_THRESH  55      // progressive wall threshold

#define MM_CELL_VISITED     0x01
#define MM_CELL_MANUAL_WALL 0x02

// Display layer bitmask (filter what is rendered in both 2D & 3D views)
#define MM_LAY_WALLS        0x01
#define MM_LAY_DEVICES      0x02
#define MM_LAY_MOVERS       0x04
#define MM_LAY_ALL          0x07

typedef enum {
    MM_MODE_AUTO = 0,
    MM_MODE_SCAN = 1,
    MM_MODE_LIVE = 2
} mm_mode_t;

typedef enum {
    MM_VIEW_2D = 0,             // head-up videogame tactical radar
    MM_VIEW_3D = 1              // forward-looking 3D point-cloud view
} mm_view_t;

typedef enum {
    MM_NODE_AP = 0,
    MM_NODE_ROUTER,
    MM_NODE_STA,
    MM_NODE_FARO
} mm_node_kind_t;

typedef enum {
    MM_TGT_PRESENCE = 0,        // human presence (CSI + Mic)
    MM_TGT_DEVICE               // moving Wi-Fi / LAN device
} mm_tgt_kind_t;

typedef enum {
    MM_PT_FLOOR = 0,
    MM_PT_WALL,
    MM_PT_OBSTACLE,
    MM_PT_AP,
    MM_PT_DEVICE,
    MM_PT_PRESENCE
} mm_pt_kind_t;

typedef struct {
    uint8_t free_conf;
    uint8_t wall_conf;
    uint8_t heat;
    uint8_t flags;
} mm_cell_t;

typedef struct {
    uint8_t  mac[6];
    char     label[16];
    uint8_t  kind;
    uint8_t  channel;
    int8_t   best_rssi;
    int8_t   last_rssi;
    int8_t   prev_rssi;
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
    char     tag[10];           // e.g. "HUMAN", "DEV:A4"
    float    x, y, z;
    float    vx, vy;
    float    trail_x[MM_TRAIL_LEN];
    float    trail_y[MM_TRAIL_LEN];
    uint32_t last_seen_ms;
    uint8_t  mac[6];
} mm_target_t;

typedef struct {
    int16_t x_q;                // x * 16
    int16_t y_q;                // y * 16
    int16_t z_q;                // z * 16 (elevation above floor, +Z = UP)
    uint8_t kind;
    uint8_t intensity;
} mm_point_t;

typedef struct {
    uint8_t bssid[6];
    char    ssid[20];
    uint8_t channel;
    int8_t  rssi;
} mm_scan_obs_t;

typedef struct {
    mm_mode_t   mode;
    mm_view_t   view;
    uint8_t     layers;         // MM_LAY_* visibility bitmask
    uint8_t     filter_idx;     // 0=ALL, 1=WALL, 2=W+MV, 3=DEV, 4=MOVE
    bool        show_legend;    // toggleable on-screen legend/help overlay
    float       pos_x, pos_y;
    int         cur_x, cur_y;
    float       heading;        // radians (0 = East +X, -PI/2 = North -Y); updated live by gyro!
    float       cam_pitch;      // 3D downward look pitch (radians, 0.15..0.95; default 0.35 = eye-level forward)
    mm_cell_t   grid[MM_GRID_H][MM_GRID_W];
    mm_node_t   nodes[MM_MAX_NODES];
    int         n_nodes;
    int         router_idx;
    mm_target_t targets[MM_MAX_TARGETS];
    mm_point_t  points[MM_MAX_POINTS];
    int         n_points;
    float       base_spread;                 // adaptive room baseline spread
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

bool mm_move(mm_state_t *m, int dx, int dy);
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

void mm_rebuild_cloud(mm_state_t *m);

bool mm_cell_is_wall(const mm_cell_t *c);
int  mm_wall_count(const mm_state_t *m);
int  mm_active_targets(const mm_state_t *m);

int  mm_serialize(const mm_state_t *m, uint8_t *buf, int cap);
bool mm_deserialize(mm_state_t *m, const uint8_t *buf, int len);

#ifdef __cplusplus
}
#endif
