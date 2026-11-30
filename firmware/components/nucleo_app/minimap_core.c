// minimap_core.c — see minimap_core.h.
#include "minimap_core.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static const float MM_PI = 3.14159265f;

static uint8_t sat_add(uint8_t v, int d)
{
    int r = (int)v + d;
    return r < 0 ? 0 : r > 255 ? 255 : (uint8_t)r;
}

static float clampf(float v, float lo, float hi)
{
    return v < lo ? lo : v > hi ? hi : v;
}

static float wrap_angle(float a)
{
    while (a > MM_PI)  a -= 2.0f * MM_PI;
    while (a < -MM_PI) a += 2.0f * MM_PI;
    return a;
}

static float mac_seed_angle(const uint8_t mac[6])
{
    uint32_t h = 2166136261u;
    for (int i = 0; i < 6; i++) { h ^= mac[i]; h *= 16777619u; }
    return ((float)(h & 0xFFFF) / 65535.0f) * 2.0f * MM_PI - MM_PI;
}

void mm_init(mm_state_t *m)
{
    memset(m, 0, sizeof *m);
    m->mode = MM_MODE_AUTO;
    m->view = MM_VIEW_3D;   // start directly in LiDAR 3D view or switch to 2D anytime with V
    m->layers = MM_LAY_ALL;
    m->cam_pitch = 0.28f;
    m->router_idx = -1;
    mm_reset_map(m);
}

void mm_reset_map(mm_state_t *m)
{
    mm_mode_t km = m->mode;
    mm_view_t kv = m->view;
    uint8_t kf = m->filter_idx;
    uint8_t klays = m->layers ? m->layers : MM_LAY_ALL;
    float kp = m->cam_pitch;
    bool kl = m->show_legend;

    memset(m, 0, sizeof *m);
    m->mode = km; m->view = kv; m->filter_idx = kf; m->layers = klays;
    m->cam_pitch = kp; m->show_legend = kl;
    m->router_idx = -1;
    m->cur_x = MM_GRID_W / 2; m->cur_y = MM_GRID_H / 2;
    m->pos_x = (float)m->cur_x; m->pos_y = (float)m->cur_y;
    m->sec_ox = m->pos_x; m->sec_oy = m->pos_y;
    m->heading = -MM_PI * 0.5f;
    m->faro_x = (float)(MM_GRID_W - 3);
    m->faro_y = (float)(MM_GRID_H - 3);
    m->base_spread = 0.22f;
    m->hot_x = m->cur_x; m->hot_y = m->cur_y;
    for (int i = 0; i < MM_SECTORS; i++) m->sec_dist[i] = 8.0f;

    m->grid[m->cur_y][m->cur_x].flags |= MM_CELL_VISITED;
    m->grid[m->cur_y][m->cur_x].free_conf = 200;
}

void mm_set_mode(mm_state_t *m, mm_mode_t mode)
{
    if (mode > MM_MODE_LIVE) mode = MM_MODE_AUTO;
    m->mode = mode;
    if (m->mode == MM_MODE_SCAN) {
        for (int y = 0; y < MM_GRID_H; y++)
            for (int x = 0; x < MM_GRID_W; x++) m->grid[y][x].heat = 0;
        m->peak_heat = 0;
        for (int i = 0; i < MM_MAX_TARGETS; i++)
            if (m->targets[i].kind == MM_TGT_PRESENCE) m->targets[i].active = false;
    }
}

void mm_cycle_mode(mm_state_t *m) { mm_set_mode(m, (mm_mode_t)(((int)m->mode + 1) % 3)); }
void mm_set_view(mm_state_t *m, mm_view_t view) { m->view = (view == MM_VIEW_3D) ? MM_VIEW_3D : MM_VIEW_2D; }
void mm_toggle_view(mm_state_t *m) { mm_set_view(m, m->view == MM_VIEW_2D ? MM_VIEW_3D : MM_VIEW_2D); }

static const uint8_t s_fmask[5] = {
    MM_LAY_ALL, MM_LAY_WALLS, MM_LAY_WALLS | MM_LAY_MOVERS, MM_LAY_DEVICES, MM_LAY_MOVERS
};
static const char *const s_fname[5] = { "ALL", "WALL", "W+MV", "DEV", "MOVE" };

void mm_cycle_filter(mm_state_t *m)
{
    m->filter_idx = (uint8_t)((m->filter_idx + 1) % 5);
    m->layers = s_fmask[m->filter_idx];
}

const char *mm_filter_name(const mm_state_t *m)
{
    return s_fname[m && m->filter_idx < 5 ? m->filter_idx : 0];
}

static void mark_visited(mm_state_t *m, int x, int y)
{
    if (x < 0 || x >= MM_GRID_W || y < 0 || y >= MM_GRID_H) return;
    mm_cell_t *c = &m->grid[y][x];
    c->flags |= MM_CELL_VISITED;
    c->flags &= (uint8_t)~MM_CELL_MANUAL_WALL;
    c->free_conf = sat_add(c->free_conf, 90);
    c->wall_conf = sat_add(c->wall_conf, -70);
}

bool mm_imu_step(mm_state_t *m, float stride_m)
{
    float cells = stride_m / MM_CELL_M;
    float nx = clampf(m->pos_x + cosf(m->heading) * cells, 0.0f, (float)(MM_GRID_W - 1));
    float ny = clampf(m->pos_y + sinf(m->heading) * cells, 0.0f, (float)(MM_GRID_H - 1));
    int ix = (int)(nx + 0.5f), iy = (int)(ny + 0.5f);
    bool moved = (ix != m->cur_x) || (iy != m->cur_y);
    m->pos_x = nx; m->pos_y = ny;
    m->cur_x = ix; m->cur_y = iy;
    m->imu_steps++;
    mark_visited(m, ix, iy);
    return moved;
}

void mm_steer(mm_state_t *m, float delta_rad) { m->heading = wrap_angle(m->heading + delta_rad); }

void mm_toggle_wall(mm_state_t *m, int x, int y)
{
    if (x < 0 || x >= MM_GRID_W || y < 0 || y >= MM_GRID_H) return;
    mm_cell_t *c = &m->grid[y][x];
    if (c->flags & MM_CELL_MANUAL_WALL) {
        c->flags &= (uint8_t)~MM_CELL_MANUAL_WALL; c->wall_conf = 0;
    } else {
        c->flags |= MM_CELL_MANUAL_WALL; c->flags &= (uint8_t)~MM_CELL_VISITED;
        c->wall_conf = 255; c->free_conf = 0;
    }
}

static int find_or_add_node(mm_state_t *m, const uint8_t mac[6], mm_node_kind_t kind,
                            int8_t rssi, uint8_t ch, uint32_t now_ms)
{
    // Filter out weak distant neighbor devices unless it's our router or Faro
    if (kind != MM_NODE_ROUTER && kind != MM_NODE_FARO && rssi < MM_MIN_RSSI) return -1;

    for (int i = 0; i < m->n_nodes; i++) {
        if (!memcmp(m->nodes[i].mac, mac, 6)) {
            if (kind == MM_NODE_ROUTER) { m->nodes[i].kind = MM_NODE_ROUTER; m->router_idx = i; }
            else if (kind == MM_NODE_FARO) m->nodes[i].kind = MM_NODE_FARO;
            return i;
        }
    }
    int slot = m->n_nodes;
    if (slot >= MM_MAX_NODES) {
        int victim = -1;
        for (int i = 0; i < MM_MAX_NODES; i++) {
            if (m->nodes[i].kind == MM_NODE_ROUTER || m->nodes[i].kind == MM_NODE_FARO) continue;
            if (victim < 0 || m->nodes[i].best_rssi < m->nodes[victim].best_rssi) victim = i;
        }
        if (victim < 0 || (kind != MM_NODE_ROUTER && rssi <= m->nodes[victim].best_rssi)) return -1;
        slot = victim;
    } else {
        m->n_nodes++;
    }

    mm_node_t *nd = &m->nodes[slot];
    memset(nd, 0, sizeof *nd);
    memcpy(nd->mac, mac, 6);
    nd->kind = (uint8_t)kind;
    nd->channel = ch;
    nd->best_rssi = rssi; nd->last_rssi = rssi; nd->prev_rssi = rssi;
    nd->last_seen_ms = now_ms;

    // Place initial anchor at RSSI-estimated distance (3..11 cells = 1.5..5.5 m)
    float dist_cells = clampf(pd_distance_m(rssi) / MM_CELL_M, 3.0f, 11.0f);
    float ang = (kind == MM_NODE_ROUTER) ? m->heading
              : (kind == MM_NODE_FARO)   ? wrap_angle(m->heading + 1.4f)
              : mac_seed_angle(mac);
    nd->est_x = clampf(m->pos_x + cosf(ang) * dist_cells, 0.5f, (float)(MM_GRID_W - 1.5f));
    nd->est_y = clampf(m->pos_y + sinf(ang) * dist_cells, 0.5f, (float)(MM_GRID_H - 1.5f));
    nd->est_z = (kind == MM_NODE_ROUTER || kind == MM_NODE_AP) ? 2.4f : 1.6f;
    nd->weight_sum = 1.0f;
    if (kind == MM_NODE_ROUTER) m->router_idx = slot;
    return slot;
}

static void cast_ray(mm_state_t *m, int x0, int y0, int x1, int y1, float excess_db)
{
    int dx = abs(x1 - x0), sx = x0 < x1 ? 1 : -1;
    int dy = -abs(y1 - y0), sy = y0 < y1 ? 1 : -1;
    int err = dx + dy, x = x0, y = y0;
    int total_steps = dx > -dy ? dx : -dy;
    if (total_steps < 2) return;

    int step = 0;
    while (true) {
        if (x == x1 && y == y1) break;
        int e2 = 2 * err;
        if (e2 >= dy) { err += dy; x += sx; }
        if (e2 <= dx) { err += dx; y += sy; }
        step++;
        if (x == x1 && y == y1) break;
        if (x < 0 || x >= MM_GRID_W || y < 0 || y >= MM_GRID_H) continue;

        mm_cell_t *c = &m->grid[y][x];
        if (c->flags & MM_CELL_MANUAL_WALL) continue;
        if (excess_db >= 6.5f) {
            if (c->flags & MM_CELL_VISITED) continue;
            float frac = (float)step / (float)total_steps;
            float mid_w = 1.0f - fabsf(frac - 0.5f);
            int delta = (int)((excess_db - 4.0f) * 4.5f * mid_w);
            c->wall_conf = sat_add(c->wall_conf, delta < 10 ? 10 : delta > 52 ? 52 : delta);
        } else if (excess_db <= 4.0f) {
            c->free_conf = sat_add(c->free_conf, 22);
            c->wall_conf = sat_add(c->wall_conf, -14);
        }
    }
}

// Update the 32-sector 360-deg room perimeter contour AND stamp matching wall cells at true distance (4..14 cells = 2..7 m)
static void update_sector_wall(mm_state_t *m, float angle, float dist_cells, int conf_boost)
{
    dist_cells = clampf(dist_cells, 4.0f, 14.0f);
    float norm_a = (wrap_angle(angle) + MM_PI) / (2.0f * MM_PI);
    int sec = (int)(norm_a * (float)MM_SECTORS) & (MM_SECTORS - 1);

    if (m->sec_conf[sec] == 0) {
        m->sec_dist[sec] = dist_cells;
    } else {
        m->sec_dist[sec] = m->sec_dist[sec] * 0.72f + dist_cells * 0.28f;
    }
    m->sec_conf[sec] = sat_add(m->sec_conf[sec], conf_boost);

    // Gently blend immediate neighbors for smooth continuous LiDAR wall contours
    int prev = (sec + MM_SECTORS - 1) & (MM_SECTORS - 1);
    int next = (sec + 1) & (MM_SECTORS - 1);
    if (m->sec_conf[prev] == 0) { m->sec_dist[prev] = dist_cells; m->sec_conf[prev] = 20; }
    else m->sec_dist[prev] = m->sec_dist[prev] * 0.88f + m->sec_dist[sec] * 0.12f;
    if (m->sec_conf[next] == 0) { m->sec_dist[next] = dist_cells; m->sec_conf[next] = 20; }
    else m->sec_dist[next] = m->sec_dist[next] * 0.88f + m->sec_dist[sec] * 0.12f;

    // Also stamp the wall cell on the 24x16 grid at that distance
    int wx = (int)(m->sec_ox + cosf(angle) * m->sec_dist[sec] + 0.5f);
    int wy = (int)(m->sec_oy + sinf(angle) * m->sec_dist[sec] + 0.5f);
    if (wx >= 0 && wx < MM_GRID_W && wy >= 0 && wy < MM_GRID_H) {
        mm_cell_t *wc = &m->grid[wy][wx];
        if (!(wc->flags & (MM_CELL_VISITED | MM_CELL_MANUAL_WALL))) {
            wc->wall_conf = sat_add(wc->wall_conf, conf_boost);
        }
    }
}

static void target_push(mm_target_t *t, float nx, float ny, float nz, uint8_t intensity, uint32_t now_ms)
{
    if (t->active) {
        if (fabsf(nx - t->x) + fabsf(ny - t->y) >= 0.25f || t->trail_n == 0) {
            int k = t->trail_n < MM_TRAIL_LEN ? t->trail_n : MM_TRAIL_LEN - 1;
            for (int i = k; i > 0; i--) { t->trail_x[i] = t->trail_x[i - 1]; t->trail_y[i] = t->trail_y[i - 1]; }
            t->trail_x[0] = t->x; t->trail_y[0] = t->y;
            if (t->trail_n < MM_TRAIL_LEN) t->trail_n++;
        }
    } else {
        t->trail_n = 0;
    }
    t->active = true;
    t->x = clampf(nx, 0.0f, (float)(MM_GRID_W - 1));
    t->y = clampf(ny, 0.0f, (float)(MM_GRID_H - 1));
    t->z = nz;
    t->intensity = intensity;
    t->last_seen_ms = now_ms;
}

static void upsert_device_target(mm_state_t *m, const mm_node_t *nd, uint32_t now_ms)
{
    int slot = -1;
    for (int i = 1; i < MM_MAX_TARGETS; i++)
        if (m->targets[i].active && m->targets[i].kind == MM_TGT_DEVICE && !memcmp(m->targets[i].mac, nd->mac, 6)) { slot = i; break; }
    if (slot < 0)
        for (int i = 1; i < MM_MAX_TARGETS; i++) if (!m->targets[i].active) { slot = i; break; }
    if (slot < 0) {
        slot = 1;
        for (int i = 2; i < MM_MAX_TARGETS; i++)
            if (m->targets[i].last_seen_ms < m->targets[slot].last_seen_ms) slot = i;
    }
    mm_target_t *t = &m->targets[slot];
    t->kind = MM_TGT_DEVICE;
    memcpy(t->mac, nd->mac, 6);
    snprintf(t->tag, sizeof t->tag, "DEV:%02X", nd->mac[5]);
    target_push(t, nd->est_x, nd->est_y, nd->est_z, 210, now_ms);
}

static void eval_node_wall(mm_state_t *m, int idx, int8_t rssi, uint32_t now_ms)
{
    const mm_node_t *nd = &m->nodes[idx];
    if (nd->moving) return;
    float rx = nd->est_x - m->pos_x, ry = nd->est_y - m->pos_y;
    float dist_cells = sqrtf(rx * rx + ry * ry);
    if (dist_cells < 2.0f) return;
    float drop = (float)(nd->best_rssi - rssi);
    float excess = drop - dist_cells * 1.5f;
    if (drop >= 7.0f) {
        int sync = 0;
        for (int i = 0; i < m->n_nodes; i++) {
            if (i != idx && !m->nodes[i].moving && (now_ms - m->nodes[i].last_seen_ms) < 2500 &&
                (m->nodes[i].best_rssi - m->nodes[i].last_rssi) >= 7) sync++;
        }
        if (sync >= 1) excess += 4.5f;
    }
    if (excess >= 6.5f || drop >= 11.0f) {
        cast_ray(m, (int)(nd->est_x + 0.5f), (int)(nd->est_y + 0.5f), m->cur_x, m->cur_y, excess >= 6.5f ? excess : 8.5f);
        // Also refine the 32-sector perimeter along this node's bearing!
        float ang = atan2f(ry, rx);
        update_sector_wall(m, ang, clampf(dist_cells * 0.7f, 4.0f, 12.0f), 28);
    } else if (drop <= 3.0f) {
        cast_ray(m, (int)(nd->est_x + 0.5f), (int)(nd->est_y + 0.5f), m->cur_x, m->cur_y, 2.0f);
    }
}

void mm_feed_scan(mm_state_t *m, const mm_scan_obs_t *obs, int count,
                  const uint8_t *router_bssid, uint32_t now_ms)
{
    if (!m || !obs || count <= 0) return;
    mark_visited(m, m->cur_x, m->cur_y);
    m->scan_count++;
    for (int i = 0; i < count; i++) {
        const mm_scan_obs_t *o = &obs[i];
        bool is_router = router_bssid && !memcmp(o->bssid, router_bssid, 6);
        int idx = find_or_add_node(m, o->bssid, is_router ? MM_NODE_ROUTER : MM_NODE_AP, o->rssi, o->channel, now_ms);
        if (idx < 0) continue;
        mm_node_t *nd = &m->nodes[idx];
        nd->prev_rssi = nd->last_rssi; nd->last_rssi = o->rssi; nd->last_seen_ms = now_ms;
        if (o->rssi > nd->best_rssi) nd->best_rssi = o->rssi;
        nd->channel = o->channel; nd->samples++;
        if (o->rssi >= -50) {
            float w = (float)(o->rssi + 90);
            w = w * w * 0.01f;
            nd->est_x = clampf((nd->est_x * nd->weight_sum + m->pos_x * w) / (nd->weight_sum + w), 0.5f, (float)(MM_GRID_W - 1.5f));
            nd->est_y = clampf((nd->est_y * nd->weight_sum + m->pos_y * w) / (nd->weight_sum + w), 0.5f, (float)(MM_GRID_H - 1.5f));
            nd->weight_sum += w;
        }
        eval_node_wall(m, idx, o->rssi, now_ms);
    }
}

void mm_feed_radio_node(mm_state_t *m, const uint8_t mac[6], mm_node_kind_t kind,
                        int8_t rssi, uint8_t channel, uint32_t now_ms)
{
    if (!m || !mac) return;
    m->pkt_count++;
    int idx = find_or_add_node(m, mac, kind, rssi, channel, now_ms);
    if (idx < 0) return;

    mm_node_t *nd = &m->nodes[idx];
    int8_t prev = nd->last_rssi;
    int smoothed = ((int)prev * 3 + (int)rssi) / 4;
    nd->prev_rssi = prev; nd->last_rssi = (int8_t)smoothed; nd->last_seen_ms = now_ms;
    if (rssi > nd->best_rssi) nd->best_rssi = rssi;
    nd->samples++;

    float ang = atan2f(nd->est_y - m->pos_y, nd->est_x - m->pos_x);
    float target_d = clampf(pd_distance_m(smoothed) / MM_CELL_M, 2.5f, 11.0f);
    nd->est_x = nd->est_x * 0.82f + clampf(m->pos_x + cosf(ang) * target_d, 0.5f, (float)(MM_GRID_W - 1.5f)) * 0.18f;
    nd->est_y = nd->est_y * 0.82f + clampf(m->pos_y + sinf(ang) * target_d, 0.5f, (float)(MM_GRID_H - 1.5f)) * 0.18f;

    // Strict sustained-trend filter: require 3 consecutive same-direction RSSI shifts >= 5 dB
    // so stationary PCs/TVs/IoT devices NEVER falsely blink as moving targets!
    int diff = (int)rssi - (int)prev;
    if (kind == MM_NODE_STA && !m->imu_moving && nd->samples >= 4 && abs(diff) >= 5) {
        int8_t dir = diff > 0 ? 1 : -1;
        if (dir == nd->trend_dir) {
            if (nd->move_streak < 10) nd->move_streak++;
        } else {
            nd->trend_dir = dir;
            nd->move_streak = 1;
        }
        if (nd->move_streak >= 3) {
            nd->moving = true;
            upsert_device_target(m, nd, now_ms);
        }
    } else if (abs(diff) <= 2) {
        nd->move_streak = 0;
        nd->moving = false;
    }

    if (nd->samples >= 3) eval_node_wall(m, idx, (int8_t)smoothed, now_ms);
}

void mm_feed_csi_spread(mm_state_t *m, const uint8_t mac[6], float spread, int8_t rssi, uint32_t now_ms)
{
    if (!m || spread <= 0.01f) return;
    (void)mac; (void)now_ms;
    m->base_spread = m->base_spread * 0.96f + spread * 0.04f;
    // Map CSI multipath selectivity + RSSI onto true room wall distance (4..13 cells = 2.0..6.5 m)
    float rssi_d = clampf(pd_distance_m(rssi) / MM_CELL_M, 4.5f, 13.0f);
    float wall_d = clampf(12.0f - (spread - 0.15f) * 18.0f, 4.0f, rssi_d);
    int boost = (spread >= 0.24f) ? 34 : 18;
    update_sector_wall(m, m->heading, wall_d, boost);
}

static void project_corridor(float out[MM_GRID_H][MM_GRID_W], float ax, float ay, float bx, float by, float intensity)
{
    if (intensity <= 0.01f) return;
    float dx = bx - ax, dy = by - ay, len = sqrtf(dx * dx + dy * dy);
    if (len < 0.5f) { len = 0.5f; dx = 0.5f; dy = 0.0f; }
    float half_w = clampf(len * 0.28f, 1.4f, 3.0f), inv_len = 1.0f / len;
    float ux = dx * inv_len, uy = dy * inv_len;
    for (int y = 0; y < MM_GRID_H; y++) {
        for (int x = 0; x < MM_GRID_W; x++) {
            float px = (float)x - ax, py = (float)y - ay, along = px * ux + py * uy;
            if (along < -0.5f || along > len + 0.5f) continue;
            float perp = fabsf(-px * uy + py * ux);
            float t = clampf(along * inv_len, 0.0f, 1.0f);
            float w_here = half_w * sqrtf(0.15f + 3.4f * t * (1.0f - t));
            if (perp > w_here) continue;
            float v = intensity * (1.0f - (perp / w_here) * (perp / w_here));
            if (v > out[y][x]) out[y][x] = v;
        }
    }
}

void mm_step(mm_state_t *m, const pd_state_t *router_pd, const pd_state_t *faro_pd,
             uint8_t mic_level, bool imu_moving, uint32_t now_ms)
{
    if (!m) return;
    m->has_faro = (faro_pd != NULL);
    m->mic_level = mic_level;
    m->imu_moving = imu_moving ? 1 : 0;

    uint32_t dt = m->last_step_ms ? (now_ms - m->last_step_ms) : 80;
    if (dt > 500) dt = 500;
    m->last_step_ms = now_ms;

    for (int i = 0; i < MM_MAX_TARGETS; i++)
        if (m->targets[i].active && now_ms - m->targets[i].last_seen_ms > 5000) m->targets[i].active = false;

    if (m->mode == MM_MODE_SCAN) return;

    float decay = expf(-(float)dt / 450.0f);
    float h_router[MM_GRID_H][MM_GRID_W], h_faro[MM_GRID_H][MM_GRID_W];
    memset(h_router, 0, sizeof h_router);
    memset(h_faro, 0, sizeof h_faro);

    float self_damp = imu_moving ? 0.25f : 1.0f;
    float mic_boost = (mic_level >= 28) ? (1.0f + (float)(mic_level - 28) / 140.0f) : 1.0f;
    bool r_live = router_pd && router_pd->phase == PD_RUN && router_pd->shown > 0.01f;
    bool f_live = faro_pd && faro_pd->phase == PD_RUN && faro_pd->shown > 0.01f;

    float rx = m->pos_x, ry = clampf(m->pos_y - 5.0f, 0.0f, (float)(MM_GRID_H - 1));
    if (r_live) {
        if (m->router_idx >= 0 && m->router_idx < m->n_nodes) {
            rx = m->nodes[m->router_idx].est_x; ry = m->nodes[m->router_idx].est_y;
        } else {
            float d = clampf(pd_distance_m(router_pd->rssi) / MM_CELL_M, 3.0f, 9.0f);
            rx = clampf(m->pos_x + cosf(m->heading) * d, 0.5f, (float)(MM_GRID_W - 1.5f));
            ry = clampf(m->pos_y + sinf(m->heading) * d, 0.5f, (float)(MM_GRID_H - 1.5f));
        }
        project_corridor(h_router, m->pos_x, m->pos_y, rx, ry, clampf(router_pd->shown * self_damp * mic_boost, 0.0f, 1.0f));
    }
    if (f_live)
        project_corridor(h_faro, m->pos_x, m->pos_y, m->faro_x, m->faro_y, clampf(faro_pd->shown * self_damp * mic_boost, 0.0f, 1.0f));

    uint8_t peak = 0; int hx = m->cur_x, hy = m->cur_y;
    float sum_w = 0, sum_x = 0, sum_y = 0;
    for (int y = 0; y < MM_GRID_H; y++) {
        for (int x = 0; x < MM_GRID_W; x++) {
            float prev = ((float)m->grid[y][x].heat / 255.0f) * decay;
            float hr = h_router[y][x], hf = h_faro[y][x];
            float cur = hr > hf ? hr : hf;
            if (hr > 0.1f && hf > 0.1f) cur = clampf(0.55f * (hr + hf) + 0.45f * sqrtf(hr * hf), 0.0f, 1.0f);
            if (mm_cell_is_wall(&m->grid[y][x])) cur *= 0.40f;
            float out = cur > prev ? cur : prev;
            uint8_t hv = (uint8_t)(clampf(out, 0.0f, 1.0f) * 255.0f + 0.5f);
            m->grid[y][x].heat = hv;
            if (hv > peak) { peak = hv; hx = x; hy = y; }
            if (hv >= 75) { sum_w += (float)hv; sum_x += (float)hv * (float)x; sum_y += (float)hv * (float)y; }
        }
    }
    m->peak_heat = peak; m->hot_x = hx; m->hot_y = hy;

    bool present = ((router_pd && router_pd->phase == PD_RUN && router_pd->present) ||
                    (faro_pd && faro_pd->phase == PD_RUN && faro_pd->present)) && !imu_moving;
    if (present && sum_w > 0.1f) {
        float tx = sum_x / sum_w, ty = sum_y / sum_w;
        if ((router_pd && router_pd->moving) || (faro_pd && faro_pd->moving)) {
            float jit = sinf((float)now_ms * 0.004f) * 0.65f;
            float dx = rx - m->pos_x, dy = ry - m->pos_y, len = sqrtf(dx * dx + dy * dy);
            if (len > 0.5f) { tx += (dx / len) * jit; ty += (dy / len) * jit; }
        }
        m->targets[0].kind = MM_TGT_PRESENCE;
        strcpy(m->targets[0].tag, "HUMAN");
        target_push(&m->targets[0], tx, ty, 2.6f, peak, now_ms);
    } else if (!present && peak < 40) {
        m->targets[0].active = false;
    }
}

bool mm_cell_is_wall(const mm_cell_t *c)
{
    if (!c) return false;
    if (c->flags & MM_CELL_MANUAL_WALL) return true;
    if (c->flags & MM_CELL_VISITED) return false;
    return c->wall_conf >= MM_WALL_THRESH && c->wall_conf >= c->free_conf;
}

int mm_wall_count(const mm_state_t *m)
{
    int n = 0;
    for (int y = 0; y < MM_GRID_H; y++)
        for (int x = 0; x < MM_GRID_W; x++)
            if (mm_cell_is_wall(&m->grid[y][x])) n++;
    return n;
}

int mm_sector_count(const mm_state_t *m)
{
    int n = 0;
    for (int i = 0; i < MM_SECTORS; i++) if (m->sec_conf[i] >= 25) n++;
    return n;
}

int mm_active_targets(const mm_state_t *m)
{
    int n = 0;
    for (int i = 0; i < MM_MAX_TARGETS; i++) if (m->targets[i].active) n++;
    return n;
}

// ── Binary persistence (NMAP v3, compact direct snapshot) ─────────────────────
#define NMAP_MAGIC 0x50414D4Eu   // "NMAP"
#define NMAP_VER   3

typedef struct {
    uint32_t  magic;
    uint16_t  ver, n_nodes;
    uint8_t   cur_x, cur_y, mode, view;
    int8_t    router_idx;
    mm_cell_t grid[MM_GRID_H][MM_GRID_W];
    float     sec_dist[MM_SECTORS];
    uint8_t   sec_conf[MM_SECTORS];
    mm_node_t nodes[MM_MAX_NODES];
    uint32_t  crc;
} nmap_blob_t;

static uint32_t fnv1a(const uint8_t *p, int n)
{
    uint32_t h = 2166136261u;
    for (int i = 0; i < n; i++) { h ^= p[i]; h *= 16777619u; }
    return h;
}

int mm_serialize(const mm_state_t *m, uint8_t *buf, int cap)
{
    if (!m || !buf || cap < (int)sizeof(nmap_blob_t)) return 0;
    nmap_blob_t b;
    memset(&b, 0, sizeof b);
    b.magic = NMAP_MAGIC; b.ver = NMAP_VER; b.n_nodes = (uint16_t)m->n_nodes;
    b.cur_x = (uint8_t)m->cur_x; b.cur_y = (uint8_t)m->cur_y;
    b.mode = (uint8_t)m->mode; b.view = (uint8_t)m->view; b.router_idx = (int8_t)m->router_idx;
    memcpy(b.grid, m->grid, sizeof b.grid);
    memcpy(b.sec_dist, m->sec_dist, sizeof b.sec_dist);
    memcpy(b.sec_conf, m->sec_conf, sizeof b.sec_conf);
    memcpy(b.nodes, m->nodes, sizeof b.nodes);
    b.crc = fnv1a((const uint8_t *)&b, (int)(sizeof b - 4));
    memcpy(buf, &b, sizeof b);
    return (int)sizeof b;
}

bool mm_deserialize(mm_state_t *m, const uint8_t *buf, int len)
{
    if (!m || !buf || len < (int)sizeof(nmap_blob_t)) return false;
    nmap_blob_t b;
    memcpy(&b, buf, sizeof b);
    if (b.magic != NMAP_MAGIC || b.ver != NMAP_VER || b.n_nodes > MM_MAX_NODES) return false;
    if (fnv1a((const uint8_t *)&b, (int)(sizeof b - 4)) != b.crc) return false;
    mm_reset_map(m);
    m->mode = b.mode <= MM_MODE_LIVE ? (mm_mode_t)b.mode : MM_MODE_AUTO;
    m->view = b.view == MM_VIEW_3D ? MM_VIEW_3D : MM_VIEW_2D;
    m->cur_x = b.cur_x < MM_GRID_W ? b.cur_x : MM_GRID_W / 2;
    m->cur_y = b.cur_y < MM_GRID_H ? b.cur_y : MM_GRID_H / 2;
    m->pos_x = m->sec_ox = (float)m->cur_x;
    m->pos_y = m->sec_oy = (float)m->cur_y;
    m->router_idx = (b.router_idx >= -1 && b.router_idx < (int)b.n_nodes) ? b.router_idx : -1;
    m->n_nodes = b.n_nodes;
    memcpy(m->grid, b.grid, sizeof b.grid);
    memcpy(m->sec_dist, b.sec_dist, sizeof b.sec_dist);
    memcpy(m->sec_conf, b.sec_conf, sizeof b.sec_conf);
    memcpy(m->nodes, b.nodes, sizeof b.nodes);
    return true;
}
