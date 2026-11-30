// minimap_core — 2D/3D Wi-Fi & multi-sensor tactical minimap engine (pure C, no ESP-IDF).
//
// Fuses all available data sources into a unified 24x16 occupancy grid, a 3D point cloud
// (up to MM_MAX_POINTS voxels/points), a tracked radio-node table (APs, routers, overheard
// Wi-Fi clients, LAN hosts, Faro ESP-NOW beacons), and videogame-style moving targets with trails:
//  - MM_MODE_AUTO: automatic mapping + live presence tracking (default).
//  - MM_MODE_SCAN: dedicated multi-AP wall & obstacle walk-scan.
//  - MM_MODE_LIVE: dedicated high-rate CSI + acoustic presence radar.
// View mode switches seamlessly between MM_VIEW_2D (top-down videogame radar) and
// MM_VIEW_3D (rotatable 3D perspective point-cloud view).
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
#define MM_MAX_NODES    24      // tracked APs + overheard Wi-Fi STAs + LAN peers + Faro
#define MM_MAX_TARGETS  8       // moving videogame-style blips (CSI humans + moving devices)
#define MM_TRAIL_LEN    6       // trail history points per moving target
#define MM_MAX_POINTS   256     // 3D point cloud capacity (8 bytes/point = 2 KB)
#define MM_WALL_THRESH  85

#define MM_CELL_VISITED     0x01
#define MM_CELL_MANUAL_WALL 0x02

typedef enum {
    MM_MODE_AUTO = 0,           // automatic mapping + live presence tracking
    MM_MODE_SCAN = 1,           // dedicated wall & hotspot walk-scan
    MM_MODE_LIVE = 2            // dedicated CSI + acoustic presence radar
} mm_mode_t;

typedef enum {
    MM_VIEW_2D = 0,             // top-down videogame tactical minimap
    MM_VIEW_3D = 1              // rotatable 3D point-cloud view
} mm_view_t;

typedef enum {
    MM_NODE_AP = 0,             // nearby Wi-Fi hotspot / AP
    MM_NODE_ROUTER,             // associated router (primary CSI anchor)
    MM_NODE_STA,                // overheard Wi-Fi client / IoT device (promiscuous)
    MM_NODE_FARO                // second Cardputer Faro ESP-NOW beacon
} mm_node_kind_t;

typedef enum {
    MM_TGT_PRESENCE = 0,        // human presence sensed via CSI / acoustic fusion
    MM_TGT_DEVICE               // moving Wi-Fi device (shifting RSSI / active traffic)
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
    uint8_t free_conf;          // 0..255 open-floor confidence
    uint8_t wall_conf;          // 0..255 wall/obstacle attenuation confidence
    uint8_t heat;               // 0..255 live presence/motion heat
    uint8_t flags;              // MM_CELL_*
} mm_cell_t;

typedef struct {
    uint8_t  mac[6];
    char     label[16];
    uint8_t  kind;              // mm_node_kind_t
    uint8_t  channel;
    int8_t   best_rssi;
    int8_t   last_rssi;
    int8_t   prev_rssi;         // previous smoothed RSSI to detect device movement
    float    est_x, est_y;      // estimated grid position (cells)
    float    est_z;             // estimated elevation (cells, 1 cell = 0.5m)
    float    weight_sum;
    uint16_t samples;
    uint32_t last_seen_ms;
    bool     moving;            // true when RSSI delta indicates device is moving
} mm_node_t;

typedef struct {
    bool     active;
    uint8_t  kind;              // mm_tgt_kind_t
    uint8_t  intensity;         // 0..255 confidence / speed
    uint8_t  trail_n;
    float    x, y, z;           // current position in grid cells
    float    vx, vy;            // smoothed velocity (cells/s)
    float    trail_x[MM_TRAIL_LEN];
    float    trail_y[MM_TRAIL_LEN];
    uint32_t last_seen_ms;
    uint8_t  mac[6];            // for MM_TGT_DEVICE matching
} mm_target_t;

// Compact 8-byte 3D point (coordinates stored in 1/16-cell units -> ~3 cm precision)
typedef struct {
    int16_t x_q;                // x * 16
    int16_t y_q;                // y * 16
    int16_t z_q;                // z * 16 (elevation above floor)
    uint8_t kind;               // mm_pt_kind_t
    uint8_t intensity;          // 0..255 brightness / confidence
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
    float       pos_x, pos_y;   // continuous player position (grid cells)
    int         cur_x, cur_y;   // integer cell position
    float       heading;        // radians (0 = +X east, -PI/2 = -Y north)
    float       cam_yaw;        // 3D view camera orbit angle (radians)
    float       cam_pitch;      // 3D view camera pitch (radians, 0.25..1.15)
    bool        cam_auto_orbit;
    mm_cell_t   grid[MM_GRID_H][MM_GRID_W];
    mm_node_t   nodes[MM_MAX_NODES];
    int         n_nodes;
    int         router_idx;     // index into nodes[], or -1
    mm_target_t targets[MM_MAX_TARGETS];
    mm_point_t  points[MM_MAX_POINTS];
    int         n_points;
    uint32_t    scan_count;
    uint32_t    pkt_count;      // overheard promiscuous packets fused
    float       faro_x, faro_y;
    bool        has_faro;
    uint8_t     mic_level;      // 0..100 ambient acoustic level
    uint8_t     imu_moving;     // 1 if Cardputer itself is moving (suppresses false presence)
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

// Manual movement on the grid (updates heading too).
bool mm_move(mm_state_t *m, int dx, int dy);
// IMU dead-reckoning step along current heading (stride in metres, e.g. 0.65m).
bool mm_imu_step(mm_state_t *m, float stride_m);
void mm_steer(mm_state_t *m, float delta_rad);
void mm_toggle_wall(mm_state_t *m, int x, int y);

// Ingest multi-AP active scan results at current position.
void mm_feed_scan(mm_state_t *m, const mm_scan_obs_t *obs, int count,
                  const uint8_t *router_bssid, uint32_t now_ms);

// Ingest an overheard Wi-Fi packet (AP beacon, client STA, LAN host, or Faro) from promiscuous mode.
// Tracks all reachable devices, estimates distance/bearing, and flags moving devices as targets.
void mm_feed_radio_node(mm_state_t *m, const uint8_t mac[6], mm_node_kind_t kind,
                        int8_t rssi, uint8_t channel, uint32_t now_ms);

// Ingest a Wi-Fi FTM/RTT (802.11mc) Time-of-Flight distance measurement (in cm) for an AP.
void mm_feed_ftm(mm_state_t *m, const uint8_t mac[6], uint32_t dist_cm, uint32_t now_ms);

// Ingest a per-packet CSI multipath spread score (0..1, normalized std-dev of 52 L-LTF tones).
// High frequency selectivity on a link reveals nearby walls/clutter even while stationary.
void mm_feed_csi_spread(mm_state_t *m, const uint8_t mac[6], float spread, int8_t rssi, uint32_t now_ms);

// Step live sensor fusion: CSI (router + optional Faro), microphone acoustic level, IMU state,
// moving target trails, and rebuild the 3D point cloud.
void mm_step(mm_state_t *m, const pd_state_t *router_pd, const pd_state_t *faro_pd,
             uint8_t mic_level, bool imu_moving, uint32_t now_ms);

// Rebuild the 3D point cloud from the current grid, nodes, and live targets.
void mm_rebuild_cloud(mm_state_t *m);

bool mm_cell_is_wall(const mm_cell_t *c);
int  mm_wall_count(const mm_state_t *m);
int  mm_visited_count(const mm_state_t *m);
int  mm_active_targets(const mm_state_t *m);

// Compact binary persistence (NMAP v2) for /sd/system/config/minimap.bin.
int  mm_serialize(const mm_state_t *m, uint8_t *buf, int cap);
bool mm_deserialize(mm_state_t *m, const uint8_t *buf, int len);

#ifdef __cplusplus
}
#endif
