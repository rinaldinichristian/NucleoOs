// minimap_core — Tactical 2D/3D videogame-style RF Minimap engine (pure C11, zero ESP-IDF deps).
#include "minimap_core.h"
#include <math.h>
#include <stdio.h>
#include <string.h>

#define MM_PI        3.14159265f
#define MM_TWO_PI    6.28318530f
#define NMAP_MAGIC   0x50414D4Eu  // "NMAP"
#define NMAP_VER     4u
#define MM_RSSI_REF  (-42.0f)     // 1 m free-space reference RSSI (2.4 GHz)
#define MM_PATH_N    2.75f        // indoor log-distance exponent

static inline float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }
static inline int   clampi(int v, int lo, int hi) { return v < lo ? lo : (v > hi ? hi : v); }

static float wrap_angle(float a)
{
    while (a >  MM_PI) a -= MM_TWO_PI;
    while (a < -MM_PI) a += MM_TWO_PI;
    return a;
}

static int angle_to_sector(float ang)
{
    float a = wrap_angle(ang);
    if (a < 0.0f) a += MM_TWO_PI;
    int s = (int)floorf((a / MM_TWO_PI) * (float)MM_SECTORS + 0.5f) % MM_SECTORS;
    return s < 0 ? s + MM_SECTORS : s;
}

static float sector_angle(int s)
{
    return wrap_angle(((float)s / (float)MM_SECTORS) * MM_TWO_PI);
}

static uint32_t mac_hash(const uint8_t mac[6])
{
    uint32_t h = 2166136261u;
    for (int i = 0; i < 6; i++) { h ^= mac[i]; h *= 16777619u; }
    return h;
}

// Log-distance indoor path-loss model -> distance in meters [1.2 .. MM_EXT_RANGE_M]
static float rssi_to_dist_m(int8_t rssi, float max_m)
{
    float expn = (MM_RSSI_REF - (float)rssi) / (10.0f * MM_PATH_N);
    float d = powf(10.0f, expn);
    return clampf(d, 1.2f, max_m);
}

// Excess path loss residual (dB): >0 means signal is more attenuated than free-space at dist d
static float excess_loss_db(int8_t rssi, float dist_m)
{
    if (dist_m < 1.0f) dist_m = 1.0f;
    float expected = MM_RSSI_REF - 20.0f * log10f(dist_m); // free-space baseline
    return expected - (float)rssi;
}

static bool world_to_grid(float wx, float wy, int *gx, int *gy)
{
    int x = (int)floorf(wx / MM_CELL_M) + MM_GRID_N / 2;
    int y = (int)floorf(wy / MM_CELL_M) + MM_GRID_N / 2;
    if (x < 0 || x >= MM_GRID_N || y < 0 || y >= MM_GRID_N) return false;
    *gx = x; *gy = y;
    return true;
}

static void grid_stamp_wall(mm_state_t *m, float wx, float wy, int add_conf)
{
    int gx, gy;
    if (!world_to_grid(wx, wy, &gx, &gy)) return;
    // Never stamp a wall directly on top of the player
    float dx = wx - m->pos_x, dy = wy - m->pos_y;
    if (dx * dx + dy * dy < 0.85f) return;
    uint8_t cur = m->grid[gy][gx];
    int c = (int)(cur & MM_CELL_CONF_MSK) + add_conf;
    if (c > 127) c = 127;
    m->grid[gy][gx] = (uint8_t)((cur & MM_CELL_MANUAL) | (uint8_t)c);
}

static void grid_carve_free(mm_state_t *m, float x0, float y0, float x1, float y1, int sub_conf)
{
    float dx = x1 - x0, dy = y1 - y0;
    float len = sqrtf(dx * dx + dy * dy);
    int steps = clampi((int)(len * 1.5f), 1, 24);
    for (int i = 1; i < steps; i++) {
        float t = (float)i / (float)steps;
        int gx, gy;
        if (!world_to_grid(x0 + dx * t, y0 + dy * t, &gx, &gy)) continue;
        uint8_t cur = m->grid[gy][gx];
        if (cur & MM_CELL_MANUAL) continue;
        int c = (int)(cur & MM_CELL_CONF_MSK) - sub_conf;
        if (c < 0) c = 0;
        m->grid[gy][gx] = (uint8_t)c;
    }
}

// Recompute world (wx, wy) for a sector from its anchor distance
static void sector_update_world(mm_state_t *m, int s, float dist_m, uint8_t add_conf, bool is_ext)
{
    s = ((s % MM_SECTORS) + MM_SECTORS) % MM_SECTORS;
    float max_d = is_ext ? MM_EXT_RANGE_M : MM_LOCAL_RANGE_M;
    dist_m = clampf(dist_m, 1.4f, max_d);

    if (m->sec_conf[s] == 0) {
        m->sec_dist[s] = dist_m;
    } else {
        // Blend smoothly; extended walls can expand local range when confident
        float alpha = is_ext ? 0.28f : 0.25f;
        m->sec_dist[s] = m->sec_dist[s] * (1.0f - alpha) + dist_m * alpha;
    }
    int nc = (int)m->sec_conf[s] + (int)add_conf;
    m->sec_conf[s] = (uint8_t)(nc > 255 ? 255 : nc);
    if (is_ext && dist_m > MM_LOCAL_RANGE_M) m->sec_ext[s] = 1;

    float ang = sector_angle(s);
    m->sec_wx[s] = m->pos_x + cosf(ang) * m->sec_dist[s];
    m->sec_wy[s] = m->pos_y + sinf(ang) * m->sec_dist[s];
    m->dirty = true;
}

static float median3(float a, float b, float c)
{
    if (a > b) { float t = a; a = b; b = t; }
    if (b > c) { float t = b; b = c; c = t; }
    if (a > b) { float t = a; a = b; b = t; }
    return b;
}

// Novel Algorithm 3: Circular-Median + Corner-Preserving Architectural Wall Regularizer.
// Removes single-sector RF spikes while keeping crisp room corners and extended-range boundaries.
static void regularize_walls(mm_state_t *m)
{
    float tmp[MM_SECTORS];
    for (int i = 0; i < MM_SECTORS; i++) {
        tmp[i] = m->sec_dist[i];
        if (m->sec_conf[i] < 16) continue;
        int ip = (i + MM_SECTORS - 1) % MM_SECTORS;
        int in = (i + 1) % MM_SECTORS;
        if (m->sec_conf[ip] >= 16 && m->sec_conf[in] >= 16) {
            float med = median3(m->sec_dist[ip], m->sec_dist[i], m->sec_dist[in]);
            tmp[i] = m->sec_dist[i] * 0.55f + med * 0.45f;
        }
    }
    for (int i = 0; i < MM_SECTORS; i++) {
        if (m->sec_conf[i] < 16) continue;
        m->sec_dist[i] = tmp[i];
        float ang = sector_angle(i);
        m->sec_wx[i] = cosf(ang) * tmp[i];
        m->sec_wy[i] = sinf(ang) * tmp[i];
    }
}

void mm_init(mm_state_t *m)
{
    if (!m) return;
    memset(m, 0, sizeof *m);
    m->mode = MM_MODE_AUTO;
    m->view = MM_VIEW_2D;
    m->filter = MM_FILT_TACTICAL;
    m->heading = -MM_PI * 0.5f;   // North (-Y)
    m->range_m = MM_LOCAL_RANGE_M;
    m->hotspot_idx = -1;
    m->dirty = true;
}

void mm_reset_map(mm_state_t *m)
{
    if (!m) return;
    mm_mode_t mode = m->mode;
    mm_view_t view = m->view;
    mm_filter_t filt = m->filter;
    mm_init(m);
    m->mode = mode;
    m->view = view;
    m->filter = filt;
}

void mm_set_mode(mm_state_t *m, mm_mode_t mode) { if (m) { m->mode = mode; m->dirty = true; } }
void mm_cycle_mode(mm_state_t *m) { if (m) { m->mode = (mm_mode_t)((m->mode + 1) % 3); m->dirty = true; } }
void mm_set_view(mm_state_t *m, mm_view_t view) { if (m) { m->view = view; m->dirty = true; } }
void mm_toggle_view(mm_state_t *m) { if (m) { m->view = (m->view == MM_VIEW_2D) ? MM_VIEW_3D : MM_VIEW_2D; m->dirty = true; } }
void mm_cycle_filter(mm_state_t *m) { if (m) { m->filter = (mm_filter_t)((m->filter + 1) % 3); m->dirty = true; } }

void mm_cycle_range(mm_state_t *m)
{
    if (!m) return;
    if (m->range_m < 10.0f) m->range_m = 16.0f;
    else if (m->range_m < 18.0f) m->range_m = MM_EXT_RANGE_M;
    else m->range_m = MM_LOCAL_RANGE_M;
    m->dirty = true;
}

const char *mm_filter_name(const mm_state_t *m)
{
    if (!m) return "TAC";
    switch (m->filter) {
        case MM_FILT_TACTICAL: return "TAC";
        case MM_FILT_WALLS:    return "WALL";
        default:               return "FULL";
    }
}

void mm_steer(mm_state_t *m, float delta_rad)
{
    if (!m) return;
    m->heading = wrap_angle(m->heading + delta_rad);
    m->dirty = true;
}

void mm_recenter_heading(mm_state_t *m)
{
    if (!m) return;
    m->heading = -MM_PI * 0.5f;
    m->cam_pitch = 0.0f;
    m->dirty = true;
}

bool mm_imu_step(mm_state_t *m, float stride_m)
{
    if (!m || stride_m <= 0.05f) return false;
    float nx = clampf(m->pos_x + cosf(m->heading) * stride_m, -9.0f, 9.0f);
    float ny = clampf(m->pos_y + sinf(m->heading) * stride_m, -9.0f, 9.0f);
    int gx, gy;
    if (world_to_grid(nx, ny, &gx, &gy) && mm_grid_is_wall(m, gx, gy)) return false;
    m->pos_x = nx;
    m->pos_y = ny;
    m->imu_steps++;
    m->dirty = true;
    return true;
}

void mm_toggle_wall_world(mm_state_t *m, float wx, float wy)
{
    int gx, gy;
    if (!m || !world_to_grid(wx, wy, &gx, &gy)) return;
    if (m->grid[gy][gx] & MM_CELL_MANUAL) m->grid[gy][gx] = 0;
    else m->grid[gy][gx] = (uint8_t)(MM_CELL_MANUAL | 120);
    m->dirty = true;
}

// Find or allocate a node slot; prefers evicting oldest non-hotspot, non-faro node.
static int find_or_add_node(mm_state_t *m, const uint8_t mac[6], mm_node_kind_t kind, uint32_t now_ms)
{
    for (int i = 0; i < m->n_nodes; i++) {
        if (memcmp(m->nodes[i].mac, mac, 6) == 0) return i;
    }
    int slot = m->n_nodes;
    if (slot >= MM_MAX_NODES) {
        int worst = -1;
        uint32_t oldest = UINT32_MAX;
        for (int i = 0; i < m->n_nodes; i++) {
            if (m->nodes[i].kind == MM_NODE_HOTSPOT || m->nodes[i].kind == MM_NODE_FARO) continue;
            if (m->nodes[i].last_seen_ms < oldest) { oldest = m->nodes[i].last_seen_ms; worst = i; }
        }
        if (worst < 0) return -1;
        slot = worst;
    } else {
        m->n_nodes++;
    }
    mm_node_t *nd = &m->nodes[slot];
    memset(nd, 0, sizeof *nd);
    memcpy(nd->mac, mac, 6);
    nd->kind = (uint8_t)kind;
    nd->last_seen_ms = now_ms;
    return slot;
}

static void push_person_blip(mm_state_t *m, mm_person_kind_t kind, const uint8_t mac[6],
                             float wx, float wy, uint8_t conf, bool extended, uint32_t now_ms)
{
    int slot = -1;
    // Match existing active person by MAC (or proximity for anonymous CSI humans)
    for (int i = 0; i < MM_MAX_PEOPLE; i++) {
        mm_person_t *p = &m->people[i];
        if (!p->active) continue;
        if (mac && memcmp(p->mac, mac, 6) == 0) { slot = i; break; }
        if (!mac && p->kind == (uint8_t)kind) {
            float dx = p->x - wx, dy = p->y - wy;
            if (dx * dx + dy * dy < 6.25f) { slot = i; break; }
        }
    }
    if (slot < 0) {
        for (int i = 0; i < MM_MAX_PEOPLE; i++) {
            if (!m->people[i].active) { slot = i; break; }
        }
    }
    if (slot < 0) {
        // Evict oldest person slot
        uint32_t oldest = UINT32_MAX;
        for (int i = 0; i < MM_MAX_PEOPLE; i++) {
            if (m->people[i].last_seen_ms < oldest) { oldest = m->people[i].last_seen_ms; slot = i; }
        }
    }
    mm_person_t *p = &m->people[slot];
    if (!p->active) {
        memset(p, 0, sizeof *p);
        p->active = true;
        p->x = wx; p->y = wy;
    } else {
        float dx = wx - p->x, dy = wy - p->y;
        if (dx * dx + dy * dy > 0.16f) {
            if (p->trail_n < MM_TRAIL_LEN) {
                p->trail_x[p->trail_n] = p->x;
                p->trail_y[p->trail_n] = p->y;
                p->trail_n++;
            } else {
                memmove(&p->trail_x[0], &p->trail_x[1], (MM_TRAIL_LEN - 1) * sizeof(float));
                memmove(&p->trail_y[0], &p->trail_y[1], (MM_TRAIL_LEN - 1) * sizeof(float));
                p->trail_x[MM_TRAIL_LEN - 1] = p->x;
                p->trail_y[MM_TRAIL_LEN - 1] = p->y;
            }
        }
        p->x = p->x * 0.65f + wx * 0.35f;
        p->y = p->y * 0.65f + wy * 0.35f;
    }
    p->kind = (uint8_t)kind;
    p->conf = conf;
    p->extended = extended ? 1 : 0;
    p->last_seen_ms = now_ms;
    if (mac) memcpy(p->mac, mac, 6);
    if (kind == MM_P_HUMAN) memcpy(p->tag, "HUM", 4);
    else if (kind == MM_P_RELAY) memcpy(p->tag, "EXT", 4);
    else snprintf(p->tag, sizeof p->tag, "M:%02X", mac ? mac[5] : 0);
    m->dirty = true;
}

// Novel Algorithm 2: Fresnel-Shadow Multi-Anchor & Hotspot Relay Wall Tomography
static void infer_wall_from_node(mm_state_t *m, const mm_node_t *nd)
{
    float dx = nd->x - m->pos_x;
    float dy = nd->y - m->pos_y;
    float d = sqrtf(dx * dx + dy * dy);
    if (d < 1.2f) return;

    float ang = atan2f(dy, dx);
    int sec = angle_to_sector(ang);
    float ex = excess_loss_db(nd->rssi, d);

    // If signal shows wall attenuation (> 5.5 dB above free space), place a wall along the Fresnel ray
    if (ex > 5.5f) {
        // 1 wall ~6-10 dB -> wall sits at ~55-75% of the ray to the device
        float frac = clampf(0.82f - (ex - 5.5f) * 0.022f, 0.38f, 0.80f);
        float wall_d = d * frac;
        bool is_ext = (nd->extended != 0) || (wall_d > MM_LOCAL_RANGE_M);
        sector_update_world(m, sec, wall_d, is_ext ? 24 : 20, is_ext);
        sector_update_world(m, sec - 1, wall_d, 8, is_ext);
        sector_update_world(m, sec + 1, wall_d, 8, is_ext);
        // Carve open space up to the wall, stamp solid obstacle at the wall
        float wx = m->pos_x + cosf(ang) * wall_d;
        float wy = m->pos_y + sinf(ang) * wall_d;
        grid_carve_free(m, m->pos_x, m->pos_y, wx, wy, 6);
        grid_stamp_wall(m, wx, wy, 24);
    } else if (d > 2.0f) {
        // Clean LOS ray: carve open interior space and push perimeter out to at least d
        grid_carve_free(m, m->pos_x, m->pos_y, nd->x, nd->y, 8);
        if (m->sec_conf[sec] == 0 || m->sec_dist[sec] < d) {
            sector_update_world(m, sec, d + 0.8f, 10, d > MM_LOCAL_RANGE_M);
        }
    }
}

void mm_feed_radio_node(mm_state_t *m, const uint8_t mac[6], mm_node_kind_t kind,
                        int8_t rssi, uint8_t channel, uint32_t now_ms)
{
    if (!m || !mac) return;
    // Allow weaker signals (-86 dBm) when connected to a Hotspot to enable extended-range tomography
    int8_t floor_rssi = m->has_hotspot ? -86 : -76;
    if (rssi < floor_rssi && kind != MM_NODE_HOTSPOT && kind != MM_NODE_FARO) return;

    int idx = find_or_add_node(m, mac, kind, now_ms);
    if (idx < 0) return;
    mm_node_t *nd = &m->nodes[idx];
    if (kind == MM_NODE_HOTSPOT) { nd->kind = MM_NODE_HOTSPOT; m->hotspot_idx = idx; m->has_hotspot = true; }
    else if (kind == MM_NODE_FARO) { nd->kind = MM_NODE_FARO; m->has_faro = true; }
    nd->channel = channel;
    nd->last_seen_ms = now_ms;
    m->pkt_count++;

    float max_r = (m->has_hotspot || kind == MM_NODE_HOTSPOT) ? MM_EXT_RANGE_M : MM_LOCAL_RANGE_M;
    float d = rssi_to_dist_m(rssi, max_r);
    bool is_ext = (d > MM_LOCAL_RANGE_M);
    nd->extended = is_ext ? 1 : 0;

    if (nd->samples == 0) {
        nd->rssi = rssi;
        nd->ema_rssi = rssi;
        // Deterministic bearing from MAC hash, slightly biased forward if discovered while scanning
        uint32_t h = mac_hash(mac);
        float ang = wrap_angle(((float)(h % 360u) * MM_TWO_PI) / 360.0f);
        if (kind == MM_NODE_HOTSPOT) {
            // Place connected Hotspot anchor in front-right or deterministic bearing
            ang = wrap_angle(m->heading + (((float)(h % 90u) - 45.0f) * MM_PI / 180.0f));
        }
        nd->x = m->pos_x + cosf(ang) * d;
        nd->y = m->pos_y + sinf(ang) * d;
        if (kind == MM_NODE_HOTSPOT) { m->hs_x = nd->x; m->hs_y = nd->y; }
        if (kind == MM_NODE_FARO) { m->faro_x = nd->x; m->faro_y = nd->y; }
    } else {
        // Strict SDV-HC sustained-trend filter: stationary 1-3 dB jitter NEVER triggers movement
        int delta = (int)rssi - (int)nd->ema_rssi;
        int8_t dir = (delta >= 4) ? +1 : (delta <= -4 ? -1 : 0);
        if (dir != 0 && (nd->trend_dir == 0 || nd->trend_dir == dir)) {
            nd->trend_dir = dir;
            if (nd->move_streak < 250) nd->move_streak++;
        } else if (dir != 0) {
            // Reversed direction -> jitter, reset streak
            nd->trend_dir = dir;
            nd->move_streak = 1;
        } else {
            if (nd->move_streak > 0) nd->move_streak--;
            if (nd->move_streak == 0) nd->trend_dir = 0;
        }
        nd->moving = (kind == MM_NODE_STA || kind == MM_NODE_LAN) && (nd->move_streak >= 4);

        // Smooth EMA baseline + radial distance update
        nd->ema_rssi = (int8_t)((int)nd->ema_rssi * 3 / 4 + (int)rssi / 4);
        nd->rssi = rssi;

        float ang = atan2f(nd->y - m->pos_y, nd->x - m->pos_x);
        float tx = m->pos_x + cosf(ang) * d;
        float ty = m->pos_y + sinf(ang) * d;
        nd->x = nd->x * 0.80f + tx * 0.20f;
        nd->y = nd->y * 0.80f + ty * 0.20f;
        if (kind == MM_NODE_HOTSPOT) { m->hs_x = nd->x; m->hs_y = nd->y; }
        if (kind == MM_NODE_FARO) { m->faro_x = nd->x; m->faro_y = nd->y; }

        if (nd->moving) {
            uint8_t conf = (uint8_t)clampi(55 + nd->move_streak * 8, 55, 98);
            push_person_blip(m, is_ext ? MM_P_RELAY : MM_P_MOVER, nd->mac,
                             nd->x, nd->y, conf, is_ext, now_ms);
        }
    }
    nd->samples++;

    // Fixed anchors (APs, Hotspots, stationary clients) trace walls via Fresnel-Shadow Tomography
    if (!nd->moving && nd->samples >= 2) {
        infer_wall_from_node(m, nd);
    }
    if (m->has_hotspot && m->range_m < 14.0f && is_ext) {
        // Automatically expand radar range when extended-range nodes arrive via Hotspot
        m->range_m = 16.0f;
    }
    m->dirty = true;
}

// Hotspot-Relayed Extended-Range Discovery: LAN clients reachable THROUGH the connected Hotspot
// even when outside the Cardputer's direct 8 m RF hearing radius!
void mm_feed_lan_relay(mm_state_t *m, uint32_t ipv4_host, uint16_t rtt_ms, uint32_t now_ms)
{
    if (!m || !m->has_hotspot || ipv4_host == 0) return;
    // Synthesize a stable local MAC-like key from the IPv4 host address (02:4C:xx:xx:xx:xx)
    uint8_t vmac[6] = {
        0x02, 0x4C,
        (uint8_t)((ipv4_host >> 24) & 0xFF),
        (uint8_t)((ipv4_host >> 16) & 0xFF),
        (uint8_t)((ipv4_host >>  8) & 0xFF),
        (uint8_t)(ipv4_host & 0xFF)
    };
    int idx = find_or_add_node(m, vmac, MM_NODE_LAN, now_ms);
    if (idx < 0) return;
    mm_node_t *nd = &m->nodes[idx];

    // Map RTT (2..120 ms) to synthetic distance around the Hotspot anchor (4..14 m beyond hotspot)
    float rel_d = clampf(3.0f + log2f((float)(rtt_ms + 2)) * 2.4f, 3.0f, 13.0f);
    int8_t synth_rssi = (int8_t)clampi(-55 - (int)(rel_d * 2.4f), -88, -52);
    uint32_t h = mac_hash(vmac);
    float ang = wrap_angle(((float)(h % 360u) * MM_TWO_PI) / 360.0f);

    float tx = clampf(m->hs_x + cosf(ang) * rel_d, -MM_EXT_RANGE_M, MM_EXT_RANGE_M);
    float ty = clampf(m->hs_y + sinf(ang) * rel_d, -MM_EXT_RANGE_M, MM_EXT_RANGE_M);

    if (nd->samples == 0) {
        nd->x = tx; nd->y = ty;
        nd->rssi = synth_rssi;
        nd->ema_rssi = synth_rssi;
        nd->extended = 1;
        // Brand-new LAN device appearing through the hotspot -> extended-range relay presence!
        if (m->scan_count > 0) {
            push_person_blip(m, MM_P_RELAY, vmac, tx, ty, 72, true, now_ms);
        }
    } else {
        int delta = (int)synth_rssi - (int)nd->ema_rssi;
        if (delta >= 5 || delta <= -5) {
            if (nd->move_streak < 250) nd->move_streak++;
        } else if (nd->move_streak > 0) {
            nd->move_streak--;
        }
        nd->moving = (nd->move_streak >= 3);
        nd->ema_rssi = (int8_t)((int)nd->ema_rssi * 3 / 4 + (int)synth_rssi / 4);
        nd->rssi = synth_rssi;
        nd->x = nd->x * 0.75f + tx * 0.25f;
        nd->y = nd->y * 0.75f + ty * 0.25f;
        if (nd->moving) {
            push_person_blip(m, MM_P_RELAY, vmac, nd->x, nd->y, 80, true, now_ms);
        }
    }
    nd->samples++;
    nd->last_seen_ms = now_ms;
    nd->extended = 1;

    // Infer distant outer wall between Hotspot anchor and this LAN client!
    infer_wall_from_node(m, nd);
    if (m->range_m < 16.0f) m->range_m = 16.0f;
    m->dirty = true;
}

void mm_feed_scan(mm_state_t *m, const mm_scan_obs_t *obs, int count,
                  const uint8_t *hotspot_bssid, uint32_t now_ms)
{
    if (!m || !obs || count <= 0) return;
    m->scan_count++;
    for (int i = 0; i < count; i++) {
        bool is_hs = hotspot_bssid && (memcmp(obs[i].bssid, hotspot_bssid, 6) == 0);
        mm_feed_radio_node(m, obs[i].bssid, is_hs ? MM_NODE_HOTSPOT : MM_NODE_AP,
                           obs[i].rssi, obs[i].channel, now_ms);
    }
    regularize_walls(m);
}

// Novel Algorithm 1: Gyro-Synchronous Synthetic Aperture (GS-SAR) wall profiling from CSI multipath
void mm_feed_csi_spread(mm_state_t *m, const uint8_t mac[6], float spread, int8_t rssi, uint32_t now_ms)
{
    if (!m) return;
    (void)mac; (void)now_ms;
    if (spread <= 0.0f) return;
    if (m->base_spread <= 0.01f) m->base_spread = spread;
    else m->base_spread = m->base_spread * 0.96f + spread * 0.04f;

    // High spectral spread relative to baseline = strong wall reflection / NLOS closer to player
    float ratio = spread / (m->base_spread + 0.05f);
    float base_d = rssi_to_dist_m(rssi, MM_LOCAL_RANGE_M);
    float wall_d = clampf(base_d / clampf(ratio, 0.55f, 2.2f), 1.5f, MM_LOCAL_RANGE_M);

    // Update the sector the user is actively facing (body/antenna directional aperture)
    int s = angle_to_sector(m->heading);
    sector_update_world(m, s, wall_d, 18, false);
    sector_update_world(m, s - 1, wall_d, 8, false);
    sector_update_world(m, s + 1, wall_d, 8, false);

    float wx = m->pos_x + cosf(m->heading) * wall_d;
    float wy = m->pos_y + sinf(m->heading) * wall_d;
    if (ratio > 1.25f) grid_stamp_wall(m, wx, wy, 14);
}

// Periodic fusion tick — ZERO large stack arrays!
void mm_step(mm_state_t *m, const pd_state_t *router_pd, const pd_state_t *faro_pd,
             bool imu_moving, uint32_t now_ms)
{
    if (!m) return;
    m->imu_moving = imu_moving ? 1 : 0;
    m->last_step_ms = now_ms;

    // 1. Fuse CSI 52-subcarrier human presence (router & bistatic Faro)
    uint8_t score = 0;
    if (router_pd && router_pd->moving) {
        float sc = clampf(router_pd->motion * 100.0f, 35.0f, 100.0f);
        if ((uint8_t)sc > score) score = (uint8_t)sc;
        // Place human blip along the router Fresnel zone (or 2.5 m ahead if no hotspot)
        float bx, by;
        if (m->has_hotspot) {
            bx = m->pos_x * 0.55f + m->hs_x * 0.45f;
            by = m->pos_y * 0.55f + m->hs_y * 0.45f;
        } else {
            bx = m->pos_x + cosf(m->heading) * 2.6f;
            by = m->pos_y + sinf(m->heading) * 2.6f;
        }
        push_person_blip(m, MM_P_HUMAN, NULL, bx, by, (uint8_t)sc, false, now_ms);
    }

    if (faro_pd && faro_pd->moving) {
        float sc = clampf(faro_pd->motion * 100.0f, 40.0f, 100.0f);
        if ((uint8_t)sc > score) score = (uint8_t)sc;
        // Bistatic Faro link midpoint (accurate Faro coordinates, never hardcoded!)
        float bx = m->has_faro ? (m->pos_x + m->faro_x) * 0.5f : (m->pos_x + cosf(m->heading) * 3.5f);
        float by = m->has_faro ? (m->pos_y + m->faro_y) * 0.5f : (m->pos_y + sinf(m->heading) * 3.5f);
        float d = sqrtf((bx - m->pos_x) * (bx - m->pos_x) + (by - m->pos_y) * (by - m->pos_y));
        push_person_blip(m, MM_P_HUMAN, NULL, bx, by, (uint8_t)sc, d > MM_LOCAL_RANGE_M, now_ms);
    }

    if (score > m->presence_score) m->presence_score = score;
    else if (m->presence_score > 4) m->presence_score -= 4;
    else m->presence_score = 0;

    // 2. Decay stale people (4.5 s timeout) and stale moving flags
    for (int i = 0; i < MM_MAX_PEOPLE; i++) {
        mm_person_t *p = &m->people[i];
        if (!p->active) continue;
        if (now_ms - p->last_seen_ms > 4500u) {
            p->active = false;
            m->dirty = true;
        }
    }
    for (int i = 0; i < m->n_nodes; i++) {
        if (m->nodes[i].moving && (now_ms - m->nodes[i].last_seen_ms > 4000u)) {
            m->nodes[i].moving = false;
            m->nodes[i].move_streak = 0;
        }
    }

    // 3. Regularize wall contour smoothly
    regularize_walls(m);
}

bool mm_grid_is_wall(const mm_state_t *m, int gx, int gy)
{
    if (!m || gx < 0 || gx >= MM_GRID_N || gy < 0 || gy >= MM_GRID_N) return false;
    uint8_t v = m->grid[gy][gx];
    return (v & MM_CELL_MANUAL) || ((v & MM_CELL_CONF_MSK) >= MM_WALL_CONF_MIN);
}

int mm_wall_count(const mm_state_t *m)
{
    if (!m) return 0;
    int n = 0;
    for (int y = 0; y < MM_GRID_N; y++)
        for (int x = 0; x < MM_GRID_N; x++)
            if (mm_grid_is_wall(m, x, y)) n++;
    return n;
}

int mm_sector_count(const mm_state_t *m)
{
    if (!m) return 0;
    int n = 0;
    for (int i = 0; i < MM_SECTORS; i++) if (m->sec_conf[i] >= 16) n++;
    return n;
}

int mm_people_count(const mm_state_t *m)
{
    if (!m) return 0;
    int n = 0;
    for (int i = 0; i < MM_MAX_PEOPLE; i++) if (m->people[i].active) n++;
    return n;
}

int mm_extended_count(const mm_state_t *m)
{
    if (!m) return 0;
    int n = 0;
    for (int i = 0; i < m->n_nodes; i++) if (m->nodes[i].extended) n++;
    return n;
}

// --- Stack-free NMAP v4 binary serialization (~524 bytes total, CRC32 verified) ---
static uint32_t crc32_calc(const uint8_t *p, int n)
{
    uint32_t c = 0xFFFFFFFFu;
    for (int i = 0; i < n; i++) {
        c ^= p[i];
        for (int b = 0; b < 8; b++) c = (c >> 1) ^ (0xEDB88320u & (uint32_t)(-(int)(c & 1u)));
    }
    return ~c;
}

static void put_u32(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)(v & 0xFFu);
    p[1] = (uint8_t)((v >> 8) & 0xFFu);
    p[2] = (uint8_t)((v >> 16) & 0xFFu);
    p[3] = (uint8_t)((v >> 24) & 0xFFu);
}

static uint32_t get_u32(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

// Wire layout (528 B):
//  [0..3]   magic "NMAP"
//  [4..7]   version = 4
//  [8..11]  pos_x (cm, int16) + pos_y (cm, int16)
//  [12..15] heading (mrad, int16) + range_dm (uint8) + filter (uint8)
//  [16..123] 36 sectors * 3 B (dist_dm uint8 [0..255 -> 0..25.5m], conf uint8, ext uint8)
//  [124..523] 20x20 grid (400 B)
//  [524..527] crc32 of [0..523]
#define NMAP_V4_SIZE 528

int mm_serialize(const mm_state_t *m, uint8_t *buf, int cap)
{
    if (!m || !buf || cap < NMAP_V4_SIZE) return -1;
    put_u32(buf + 0, NMAP_MAGIC);
    put_u32(buf + 4, NMAP_VER);
    int16_t px = (int16_t)clampi((int)lroundf(m->pos_x * 100.0f), -30000, 30000);
    int16_t py = (int16_t)clampi((int)lroundf(m->pos_y * 100.0f), -30000, 30000);
    int16_t hd = (int16_t)clampi((int)lroundf(m->heading * 1000.0f), -32000, 32000);
    buf[8]  = (uint8_t)(px & 0xFF); buf[9]  = (uint8_t)((px >> 8) & 0xFF);
    buf[10] = (uint8_t)(py & 0xFF); buf[11] = (uint8_t)((py >> 8) & 0xFF);
    buf[12] = (uint8_t)(hd & 0xFF); buf[13] = (uint8_t)((hd >> 8) & 0xFF);
    buf[14] = (uint8_t)clampi((int)lroundf(m->range_m * 10.0f), 40, 250);
    buf[15] = (uint8_t)m->filter;

    int off = 16;
    for (int i = 0; i < MM_SECTORS; i++) {
        buf[off++] = (uint8_t)clampi((int)lroundf(m->sec_dist[i] * 10.0f), 0, 255);
        buf[off++] = m->sec_conf[i];
        buf[off++] = m->sec_ext[i];
    }
    memcpy(buf + off, m->grid, MM_GRID_N * MM_GRID_N);
    off += MM_GRID_N * MM_GRID_N;
    put_u32(buf + off, crc32_calc(buf, off));
    return NMAP_V4_SIZE;
}

bool mm_deserialize(mm_state_t *m, const uint8_t *buf, int len)
{
    if (!m || !buf || len != NMAP_V4_SIZE) return false;
    if (get_u32(buf + 0) != NMAP_MAGIC || get_u32(buf + 4) != NMAP_VER) return false;
    if (get_u32(buf + NMAP_V4_SIZE - 4) != crc32_calc(buf, NMAP_V4_SIZE - 4)) return false;

    int16_t px = (int16_t)((uint16_t)buf[8]  | ((uint16_t)buf[9]  << 8));
    int16_t py = (int16_t)((uint16_t)buf[10] | ((uint16_t)buf[11] << 8));
    int16_t hd = (int16_t)((uint16_t)buf[12] | ((uint16_t)buf[13] << 8));
    m->pos_x = clampf((float)px / 100.0f, -9.0f, 9.0f);
    m->pos_y = clampf((float)py / 100.0f, -9.0f, 9.0f);
    m->heading = wrap_angle((float)hd / 1000.0f);
    m->range_m = clampf((float)buf[14] / 10.0f, MM_LOCAL_RANGE_M, MM_EXT_RANGE_M);
    m->filter = (buf[15] <= MM_FILT_FULL) ? (mm_filter_t)buf[15] : MM_FILT_TACTICAL;

    int off = 16;
    for (int i = 0; i < MM_SECTORS; i++) {
        m->sec_dist[i] = (float)buf[off++] / 10.0f;
        m->sec_conf[i] = buf[off++];
        m->sec_ext[i]  = buf[off++];
        float ang = sector_angle(i);
        m->sec_wx[i] = cosf(ang) * m->sec_dist[i];
        m->sec_wy[i] = sinf(ang) * m->sec_dist[i];
    }
    memcpy(m->grid, buf + off, MM_GRID_N * MM_GRID_N);
    m->dirty = true;
    return true;
}
