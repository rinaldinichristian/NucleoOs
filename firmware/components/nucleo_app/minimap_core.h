// minimap_core — Tactical 2D/3D videogame-style RF Minimap engine (pure C, zero ESP-IDF deps).
//
// Novel embedded RF sensing pipeline:
//  1. Gyro-Synchronous Synthetic Aperture (GS-SAR): couples BMI270 yaw with CSI multipath
//     selectivity & RSSI gradient to map 36 angular wall sectors (10 deg resolution) as you scan.
//  2. Fresnel-Shadow Multi-Anchor & Hotspot Relay Tomography: uses the connected AP/Hotspot
//     (and optional Faro ESP-NOW peer) as a secondary sensing anchor, triangulating LAN/relay
//     devices and excess path-loss shadows to extend wall & presence mapping up to 22 m.
//  3. Circular-Median Architectural Wall Regularizer: suppresses single-sector RF noise into
//     crisp, continuous videogame-grade room walls and interior obstacles.
//  4. Subcarrier Doppler-Variance Human Classifier (SDV-HC): fuses 52-tone L-LTF CSI variance,
//     bistatic Faro link disruption, sustained monotonic RF velocity, and hotspot-relayed client
//     activity while rejecting stationary device jitter.
#pragma once
#include <stdbool.h>
#include <stdint.h>
#include "presence_detect.h"
#ifdef __cplusplus
extern "C" {
#endif

#define MM_GRID_N       20      // 20 x 20 world grid @ 1.0 m/cell = 20 m x 20 m (400 B!)
#define MM_CELL_M       1.0f
#define MM_SECTORS      36      // 10 deg angular wall contour (1.2 m .. 22.0 m)
#define MM_MAX_NODES    14      // tracked APs, hotspots, Faro, and LAN relay clients
#define MM_MAX_PEOPLE   6       // verified humans / moving presences (zero static clutter)
#define MM_TRAIL_LEN    5

#define MM_LOCAL_RANGE_M  8.0f
#define MM_EXT_RANGE_M   22.0f
#define MM_WALL_CONF_MIN 45
#define MM_CELL_MANUAL   0x80
#define MM_CELL_CONF_MSK 0x7F

typedef enum { MM_MODE_AUTO = 0, MM_MODE_SCAN = 1, MM_MODE_LIVE = 2 } mm_mode_t;
typedef enum { MM_VIEW_2D = 0, MM_VIEW_3D = 1 } mm_view_t;
typedef enum {
    MM_FILT_TACTICAL = 0,   // Default: Walls + People only (clean videogame minimap)
    MM_FILT_WALLS    = 1,   // Architectural walls & room contour only
    MM_FILT_FULL     = 2,   // Walls + People + Relays/Devices (debug/extended topology)
} mm_filter_t;

typedef enum {
    MM_NODE_AP      = 0,    // Nearby Wi-Fi AP
    MM_NODE_HOTSPOT = 1,    // Connected AP / Hotspot (Extended-Range Relay Anchor)
    MM_NODE_LAN     = 2,    // Client discovered through Hotspot LAN (extended range)
    MM_NODE_STA     = 3,    // Overheard Wi-Fi client / phone
    MM_NODE_FARO    = 4,    // Second NucleoOS ESP-NOW bistatic peer
} mm_node_kind_t;

typedef enum {
    MM_P_HUMAN  = 0,        // Local CSI / Faro human presence
    MM_P_MOVER  = 1,        // Verified moving RF carrier (phone/person walking)
    MM_P_RELAY  = 2,        // Extended-range presence via Hotspot/LAN relay
} mm_person_kind_t;

typedef struct {
    uint8_t  mac[6];
    uint8_t  kind;          // mm_node_kind_t
    uint8_t  channel;
    int8_t   rssi;          // latest RSSI (or synthetic relay RSSI for LAN-only)
    int8_t   ema_rssi;      // smoothed baseline RSSI
    int8_t   trend_dir;     // -1, 0, +1 sustained trend
    uint8_t  move_streak;   // consecutive directional deltas above noise floor
    uint8_t  extended;      // 1 = beyond local range (mapped via Hotspot/LAN relay)
    float    x, y;          // world position in meters relative to origin
    uint16_t samples;
    uint32_t last_seen_ms;
    bool     moving;
} mm_node_t;

typedef struct {
    bool     active;
    uint8_t  kind;          // mm_person_kind_t
    uint8_t  conf;          // 0..100 confidence / intensity
    uint8_t  extended;      // 1 = detected beyond local range via Hotspot/Relay
    uint8_t  trail_n;
    char     tag[8];        // "HUM", "MOV", "EXT"
    float    x, y;          // world position in meters
    float    trail_x[MM_TRAIL_LEN];
    float    trail_y[MM_TRAIL_LEN];
    uint32_t last_seen_ms;
    uint8_t  mac[6];
} mm_person_t;

typedef struct {
    uint8_t bssid[6];
    char    ssid[20];
    uint8_t channel;
    int8_t  rssi;
} mm_scan_obs_t;

typedef struct {
    mm_mode_t   mode;
    mm_view_t   view;
    mm_filter_t filter;
    bool        show_legend;

    // Player pose in world meters + heading (radians: 0 = +X East, -PI/2 = -Y North)
    float       pos_x, pos_y;
    float       heading;
    float       cam_pitch;
    float       range_m;        // active display range: 8, 16, or 22 m

    // 36-sector world-anchored architectural wall contour
    float       sec_dist[MM_SECTORS];   // meters from sector anchor (1.2 .. 22.0)
    float       sec_wx[MM_SECTORS];     // world X of wall point (regularized)
    float       sec_wy[MM_SECTORS];     // world Y of wall point (regularized)
    uint8_t     sec_conf[MM_SECTORS];   // 0 = unscanned, 1..255 confidence
    uint8_t     sec_ext[MM_SECTORS];    // 1 = mapped via extended Hotspot/Relay range

    // 20x20 interior obstacle/wall grid (1.0 m/cell, origin at cell 10,10) — 400 B total
    uint8_t     grid[MM_GRID_N][MM_GRID_N];

    // Tracked RF anchors/devices & verified people
    mm_node_t   nodes[MM_MAX_NODES];
    int         n_nodes;
    int         hotspot_idx;            // index in nodes[] of connected AP/Hotspot, or -1
    mm_person_t people[MM_MAX_PEOPLE];

    // Connected Hotspot / Relay anchor telemetry
    bool        has_hotspot;
    float       hs_x, hs_y;             // Hotspot anchor world position (meters)
    bool        has_faro;
    float       faro_x, faro_y;

    // Sensing stats
    float       base_spread;
    uint32_t    scan_count;
    uint32_t    pkt_count;
    uint8_t     presence_score;         // 0..100 overall live human presence level
    uint8_t     imu_moving;
    uint32_t    imu_steps;
    uint32_t    last_step_ms;
    bool        dirty;                  // set when visual state changed (power-saving redraw)
} mm_state_t;

void mm_init(mm_state_t *m);
void mm_reset_map(mm_state_t *m);
void mm_set_mode(mm_state_t *m, mm_mode_t mode);
void mm_cycle_mode(mm_state_t *m);
void mm_set_view(mm_state_t *m, mm_view_t view);
void mm_toggle_view(mm_state_t *m);
void mm_cycle_filter(mm_state_t *m);
void mm_cycle_range(mm_state_t *m);
const char *mm_filter_name(const mm_state_t *m);

bool mm_imu_step(mm_state_t *m, float stride_m);
void mm_steer(mm_state_t *m, float delta_rad);
void mm_recenter_heading(mm_state_t *m);
void mm_toggle_wall_world(mm_state_t *m, float wx, float wy);

// Feeds from Wi-Fi scan, passive promiscuous RX, Hotspot LAN discovery, and CSI
void mm_feed_scan(mm_state_t *m, const mm_scan_obs_t *obs, int count,
                  const uint8_t *hotspot_bssid, uint32_t now_ms);
void mm_feed_radio_node(mm_state_t *m, const uint8_t mac[6], mm_node_kind_t kind,
                        int8_t rssi, uint8_t channel, uint32_t now_ms);
void mm_feed_lan_relay(mm_state_t *m, uint32_t ipv4_host, uint16_t rtt_ms, uint32_t now_ms);
void mm_feed_csi_spread(mm_state_t *m, const uint8_t mac[6], float spread, int8_t rssi, uint32_t now_ms);

// Periodic fusion & wall regularization tick (zero large stack buffers)
void mm_step(mm_state_t *m, const pd_state_t *router_pd, const pd_state_t *faro_pd,
             bool imu_moving, uint32_t now_ms);

bool mm_grid_is_wall(const mm_state_t *m, int gx, int gy);
int  mm_wall_count(const mm_state_t *m);
int  mm_sector_count(const mm_state_t *m);
int  mm_people_count(const mm_state_t *m);
int  mm_extended_count(const mm_state_t *m);

// Compact stack-free binary persistence (NMAP v4, ~300 B)
int  mm_serialize(const mm_state_t *m, uint8_t *buf, int cap);
bool mm_deserialize(mm_state_t *m, const uint8_t *buf, int len);

#ifdef __cplusplus
}
#endif
