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

// Deterministic pseudo-angle from MAC address for first-seen nodes whose true bearing isn't known yet.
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
    m->view = MM_VIEW_2D;
    m->cam_yaw = 0.65f;
    m->cam_pitch = 0.58f;
    m->cam_auto_orbit = true;
    m->router_idx = -1;
    mm_reset_map(m);
}

void mm_reset_map(mm_state_t *m)
{
    mm_mode_t keep_mode = m->mode;
    mm_view_t keep_view = m->view;
    float keep_yaw = m->cam_yaw, keep_pitch = m->cam_pitch;
    bool keep_orbit = m->cam_auto_orbit;

    memset(m->grid, 0, sizeof m->grid);
    memset(m->nodes, 0, sizeof m->nodes);
    memset(m->targets, 0, sizeof m->targets);
    memset(m->points, 0, sizeof m->points);
    m->n_nodes = 0;
    m->n_points = 0;
    m->router_idx = -1;
    m->scan_count = 0;
    m->pkt_count = 0;
    m->cur_x = MM_GRID_W / 2;
    m->cur_y = MM_GRID_H / 2;
    m->pos_x = (float)m->cur_x;
    m->pos_y = (float)m->cur_y;
    m->heading = -MM_PI * 0.5f;   // facing North (-Y)
    m->faro_x = (float)(MM_GRID_W - 3);
    m->faro_y = (float)(MM_GRID_H - 3);
    m->has_faro = false;
    m->peak_heat = 0;
    m->hot_x = m->cur_x;
    m->hot_y = m->cur_y;
    m->mode = keep_mode;
    m->view = keep_view;
    m->cam_yaw = keep_yaw;
    m->cam_pitch = keep_pitch;
    m->cam_auto_orbit = keep_orbit;

    m->grid[m->cur_y][m->cur_x].flags |= MM_CELL_VISITED;
    m->grid[m->cur_y][m->cur_x].free_conf = 180;
    mm_rebuild_cloud(m);
}

void mm_set_mode(mm_state_t *m, mm_mode_t mode)
{
    if (mode > MM_MODE_LIVE) mode = MM_MODE_AUTO;
    m->mode = mode;
    if (m->mode == MM_MODE_SCAN) {
        for (int y = 0; y < MM_GRID_H; y++)
            for (int x = 0; x < MM_GRID_W; x++)
                m->grid[y][x].heat = 0;
        m->peak_heat = 0;
        for (int i = 0; i < MM_MAX_TARGETS; i++)
            if (m->targets[i].kind == MM_TGT_PRESENCE) m->targets[i].active = false;
    }
}

void mm_cycle_mode(mm_state_t *m)
{
    mm_set_mode(m, (mm_mode_t)(((int)m->mode + 1) % 3));
}

void mm_set_view(mm_state_t *m, mm_view_t view)
{
    m->view = (view == MM_VIEW_3D) ? MM_VIEW_3D : MM_VIEW_2D;
    if (m->view == MM_VIEW_3D) mm_rebuild_cloud(m);
}

void mm_toggle_view(mm_state_t *m)
{
    mm_set_view(m, m->view == MM_VIEW_2D ? MM_VIEW_3D : MM_VIEW_2D);
}

static void mark_visited(mm_state_t *m, int x, int y)
{
    if (x < 0 || x >= MM_GRID_W || y < 0 || y >= MM_GRID_H) return;
    mm_cell_t *c = &m->grid[y][x];
    c->flags |= MM_CELL_VISITED;
    c->flags &= (uint8_t)~MM_CELL_MANUAL_WALL;
    c->free_conf = sat_add(c->free_conf, 90);
    c->wall_conf = sat_add(c->wall_conf, -60);
}

bool mm_move(mm_state_t *m, int dx, int dy)
{
    if (dx || dy) m->heading = atan2f((float)dy, (float)dx);
    int nx = m->cur_x + dx;
    int ny = m->cur_y + dy;
    if (nx < 0 || nx >= MM_GRID_W || ny < 0 || ny >= MM_GRID_H) return false;
    m->cur_x = nx;
    m->cur_y = ny;
    m->pos_x = (float)nx;
    m->pos_y = (float)ny;
    mark_visited(m, nx, ny);
    return true;
}

bool mm_imu_step(mm_state_t *m, float stride_m)
{
    float cells = stride_m / MM_CELL_M;
    float nx = clampf(m->pos_x + cosf(m->heading) * cells, 0.0f, (float)(MM_GRID_W - 1));
    float ny = clampf(m->pos_y + sinf(m->heading) * cells, 0.0f, (float)(MM_GRID_H - 1));
    int ix = (int)lroundf(nx), iy = (int)lroundf(ny);
    bool moved = (ix != m->cur_x) || (iy != m->cur_y);
    m->pos_x = nx;
    m->pos_y = ny;
    m->cur_x = ix;
    m->cur_y = iy;
    m->imu_steps++;
    mark_visited(m, ix, iy);
    return moved;
}

void mm_steer(mm_state_t *m, float delta_rad)
{
    m->heading = wrap_angle(m->heading + delta_rad);
}

void mm_toggle_wall(mm_state_t *m, int x, int y)
{
    if (x < 0 || x >= MM_GRID_W || y < 0 || y >= MM_GRID_H) return;
    mm_cell_t *c = &m->grid[y][x];
    if (c->flags & MM_CELL_MANUAL_WALL) {
        c->flags &= (uint8_t)~MM_CELL_MANUAL_WALL;
        c->wall_conf = 0;
    } else {
        c->flags |= MM_CELL_MANUAL_WALL;
        c->flags &= (uint8_t)~MM_CELL_VISITED;
        c->wall_conf = 255;
        c->free_conf = 0;
    }
    mm_rebuild_cloud(m);
}

static int find_or_add_node(mm_state_t *m, const uint8_t mac[6], mm_node_kind_t kind,
                            const char *label, int8_t rssi, uint8_t ch, uint32_t now_ms)
{
    for (int i = 0; i < m->n_nodes; i++) {
        if (!memcmp(m->nodes[i].mac, mac, 6)) {
            if (kind == MM_NODE_ROUTER) { m->nodes[i].kind = MM_NODE_ROUTER; m->router_idx = i; }
            else if (kind == MM_NODE_FARO) m->nodes[i].kind = MM_NODE_FARO;
            if (label && label[0] && !m->nodes[i].label[0])
                strncpy(m->nodes[i].label, label, sizeof(m->nodes[i].label) - 1);
            return i;
        }
    }
    int slot = m->n_nodes;
    if (slot >= MM_MAX_NODES) {
        // Evict stalest non-router, non-Faro node.
        int victim = -1;
        for (int i = 0; i < MM_MAX_NODES; i++) {
            if (m->nodes[i].kind == MM_NODE_ROUTER || m->nodes[i].kind == MM_NODE_FARO) continue;
            if (victim < 0 || m->nodes[i].last_seen_ms < m->nodes[victim].last_seen_ms) victim = i;
        }
        if (victim < 0) return -1;
        slot = victim;
    } else {
        m->n_nodes++;
    }

    mm_node_t *nd = &m->nodes[slot];
    memset(nd, 0, sizeof *nd);
    memcpy(nd->mac, mac, 6);
    if (label && label[0]) strncpy(nd->label, label, sizeof(nd->label) - 1);
    else snprintf(nd->label, sizeof nd->label, "%02X:%02X", mac[4], mac[5]);
    nd->kind = (uint8_t)kind;
    nd->channel = ch;
    nd->best_rssi = rssi;
    nd->last_rssi = rssi;
    nd->prev_rssi = rssi;
    nd->last_seen_ms = now_ms;

    // Seed initial position at RSSI-estimated ring around the Cardputer so even stationary startup
    // populates a meaningful spatial layout immediately.
    float dist_cells = clampf(pd_distance_m(rssi) / MM_CELL_M, 1.5f, 9.0f);
    float ang = (kind == MM_NODE_ROUTER) ? -MM_PI * 0.5f
              : (kind == MM_NODE_FARO)   ?  0.65f
              : mac_seed_angle(mac);
    nd->est_x = clampf(m->pos_x + cosf(ang) * dist_cells, 0.5f, (float)(MM_GRID_W - 1.5f));
    nd->est_y = clampf(m->pos_y + sinf(ang) * dist_cells, 0.5f, (float)(MM_GRID_H - 1.5f));
    nd->est_z = (kind == MM_NODE_ROUTER || kind == MM_NODE_AP) ? 2.4f
              : (kind == MM_NODE_FARO) ? 1.8f : 1.6f;   // in 0.5m cells (0.8m..1.2m height)
    if (kind == MM_NODE_ROUTER) m->router_idx = slot;
    return slot;
}

static void cast_ray(mm_state_t *m, int x0, int y0, int x1, int y1, float excess_db)
{
    int dx = abs(x1 - x0), sx = x0 < x1 ? 1 : -1;
    int dy = -abs(y1 - y0), sy = y0 < y1 ? 1 : -1;
    int err = dx + dy;
    int x = x0, y = y0;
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

        if (excess_db >= 8.5f) {
            if (c->flags & MM_CELL_VISITED) continue;
            float frac = (float)step / (float)total_steps;
            float mid_w = 1.0f - fabsf(frac - 0.5f);
            int delta = (int)((excess_db - 5.5f) * 3.8f * mid_w);
            if (delta < 8) delta = 8;
            if (delta > 48) delta = 48;
            c->wall_conf = sat_add(c->wall_conf, delta);
        } else if (excess_db <= 4.5f) {
            c->free_conf = sat_add(c->free_conf, 24);
            c->wall_conf = sat_add(c->wall_conf, -18);
        }
    }
}

static void target_push(mm_target_t *t, float nx, float ny, float nz, uint8_t intensity, uint32_t now_ms)
{
    if (t->active) {
        float dt = (now_ms > t->last_seen_ms) ? (float)(now_ms - t->last_seen_ms) / 1000.0f : 0.1f;
        if (dt > 0.05f && dt < 5.0f) {
            t->vx = t->vx * 0.6f + ((nx - t->x) / dt) * 0.4f;
            t->vy = t->vy * 0.6f + ((ny - t->y) / dt) * 0.4f;
        }
        float moved = fabsf(nx - t->x) + fabsf(ny - t->y);
        if (moved >= 0.25f || t->trail_n == 0) {
            int k = t->trail_n < MM_TRAIL_LEN ? t->trail_n : MM_TRAIL_LEN - 1;
            for (int i = k; i > 0; i--) {
                t->trail_x[i] = t->trail_x[i - 1];
                t->trail_y[i] = t->trail_y[i - 1];
            }
            t->trail_x[0] = t->x;
            t->trail_y[0] = t->y;
            if (t->trail_n < MM_TRAIL_LEN) t->trail_n++;
        }
    } else {
        t->trail_n = 0;
        t->vx = t->vy = 0;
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
    // Reserve slot 0 for primary CSI human presence target; slots 1..MM_MAX_TARGETS-1 for devices / secondary.
    for (int i = 1; i < MM_MAX_TARGETS; i++) {
        if (m->targets[i].active && m->targets[i].kind == MM_TGT_DEVICE &&
            !memcmp(m->targets[i].mac, nd->mac, 6)) { slot = i; break; }
    }
    if (slot < 0) {
        for (int i = 1; i < MM_MAX_TARGETS; i++) {
            if (!m->targets[i].active) { slot = i; break; }
        }
    }
    if (slot < 0) {
        // Evict oldest device target
        slot = 1;
        for (int i = 2; i < MM_MAX_TARGETS; i++)
            if (m->targets[i].last_seen_ms < m->targets[slot].last_seen_ms) slot = i;
    }
    mm_target_t *t = &m->targets[slot];
    t->kind = MM_TGT_DEVICE;
    memcpy(t->mac, nd->mac, 6);
    int delta = abs((int)nd->last_rssi - (int)nd->prev_rssi);
    uint8_t inten = (uint8_t)clampf((float)delta * 28.0f + 90.0f, 80.0f, 255.0f);
    target_push(t, nd->est_x, nd->est_y, nd->est_z, inten, now_ms);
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
        mm_node_kind_t k = is_router ? MM_NODE_ROUTER : MM_NODE_AP;
        int idx = find_or_add_node(m, o->bssid, k, o->ssid, o->rssi, o->channel, now_ms);
        if (idx < 0) continue;

        mm_node_t *nd = &m->nodes[idx];
        nd->prev_rssi = nd->last_rssi;
        nd->last_rssi = o->rssi;
        nd->last_seen_ms = now_ms;
        if (o->rssi > nd->best_rssi) nd->best_rssi = o->rssi;
        nd->channel = o->channel;

        // Weighted centroid pulls AP estimate toward strongest RSSI observations
        float w = powf(10.0f, ((float)o->rssi + 95.0f) / 14.0f);
        if (w < 0.01f) w = 0.01f;
        if (nd->samples == 0) {
            nd->est_x = m->pos_x;
            nd->est_y = m->pos_y;
            nd->weight_sum = w;
        } else {
            nd->est_x = clampf((nd->est_x * nd->weight_sum + m->pos_x * w) / (nd->weight_sum + w),
                               0.0f, (float)(MM_GRID_W - 1));
            nd->est_y = clampf((nd->est_y * nd->weight_sum + m->pos_y * w) / (nd->weight_sum + w),
                               0.0f, (float)(MM_GRID_H - 1));
            nd->weight_sum += w;
        }
        nd->samples++;

        if (nd->samples >= 2) {
            float rx = m->pos_x - nd->est_x;
            float ry = m->pos_y - nd->est_y;
            float dist_cells = sqrtf(rx * rx + ry * ry);
            if (dist_cells >= 1.5f) {
                float dist_m = dist_cells * MM_CELL_M;
                if (dist_m < 0.5f) dist_m = 0.5f;
                float ref_rssi = nd->best_rssi > -38 ? (float)nd->best_rssi : -38.0f;
                float expected = ref_rssi - 22.0f * log10f(dist_m / 0.5f);
                float excess_db = expected - (float)o->rssi;
                cast_ray(m, (int)lroundf(nd->est_x), (int)lroundf(nd->est_y), m->cur_x, m->cur_y, excess_db);
            }
        }
    }
    mm_rebuild_cloud(m);
}

void mm_feed_radio_node(mm_state_t *m, const uint8_t mac[6], mm_node_kind_t kind,
                        int8_t rssi, uint8_t channel, uint32_t now_ms)
{
    if (!m || !mac) return;
    m->pkt_count++;
    int idx = find_or_add_node(m, mac, kind, NULL, rssi, channel, now_ms);
    if (idx < 0) return;

    mm_node_t *nd = &m->nodes[idx];
    // Smooth RSSI slightly to avoid single-packet jitter, then check for genuine movement
    int8_t prev = nd->last_rssi;
    int smoothed = ((int)prev * 3 + (int)rssi) / 4;
    nd->prev_rssi = prev;
    nd->last_rssi = (int8_t)smoothed;
    nd->last_seen_ms = now_ms;
    if (rssi > nd->best_rssi) nd->best_rssi = rssi;
    nd->samples++;

    // Adjust radial distance along the node's estimated bearing as its RSSI changes
    float ang = atan2f(nd->est_y - m->pos_y, nd->est_x - m->pos_x);
    float target_d = clampf(pd_distance_m(smoothed) / MM_CELL_M, 1.0f, 10.0f);
    float nx = clampf(m->pos_x + cosf(ang) * target_d, 0.5f, (float)(MM_GRID_W - 1.5f));
    float ny = clampf(m->pos_y + sinf(ang) * target_d, 0.5f, (float)(MM_GRID_H - 1.5f));
    nd->est_x = nd->est_x * 0.75f + nx * 0.25f;
    nd->est_y = nd->est_y * 0.75f + ny * 0.25f;

    // Detect moving client devices (STAs whose RSSI shifts meaningfully while Cardputer is still)
    int delta = abs((int)rssi - (int)prev);
    if (kind == MM_NODE_STA && !m->imu_moving && nd->samples >= 3 && delta >= 4) {
        nd->moving = true;
        upsert_device_target(m, nd, now_ms);
    } else if (delta <= 1) {
        nd->moving = false;
    }

    // Even stationary overheard devices contribute weak wall/clear ray evidence when attenuated
    if (nd->samples >= 4 && (kind == MM_NODE_AP || kind == MM_NODE_ROUTER)) {
        float rx = m->pos_x - nd->est_x, ry = m->pos_y - nd->est_y;
        float dist_cells = sqrtf(rx * rx + ry * ry);
        if (dist_cells >= 2.0f) {
            float dist_m = dist_cells * MM_CELL_M;
            float ref_rssi = nd->best_rssi > -38 ? (float)nd->best_rssi : -38.0f;
            float expected = ref_rssi - 22.0f * log10f(dist_m / 0.5f);
            float excess_db = expected - (float)smoothed;
            if (excess_db >= 11.0f) {
                cast_ray(m, (int)lroundf(nd->est_x), (int)lroundf(nd->est_y), m->cur_x, m->cur_y, excess_db * 0.6f);
            }
        }
    }
}

void mm_feed_ftm(mm_state_t *m, const uint8_t mac[6], uint32_t dist_cm, uint32_t now_ms)
{
    if (!m || !mac || dist_cm < 10 || dist_cm > 3000) return;
    int idx = find_or_add_node(m, mac, MM_NODE_AP, NULL, -55, 0, now_ms);
    if (idx < 0) return;
    mm_node_t *nd = &m->nodes[idx];
    float dist_cells = clampf(((float)dist_cm / 100.0f) / MM_CELL_M, 0.5f, 12.0f);
    float ang = atan2f(nd->est_y - m->pos_y, nd->est_x - m->pos_x);
    nd->est_x = clampf(m->pos_x + cosf(ang) * dist_cells, 0.5f, (float)(MM_GRID_W - 1.5f));
    nd->est_y = clampf(m->pos_y + sinf(ang) * dist_cells, 0.5f, (float)(MM_GRID_H - 1.5f));
    nd->last_seen_ms = now_ms;
}

void mm_feed_csi_spread(mm_state_t *m, const uint8_t mac[6], float spread, int8_t rssi, uint32_t now_ms)
{
    if (!m || !mac) return;
    int idx = -1;
    for (int i = 0; i < m->n_nodes; i++) {
        if (!memcmp(m->nodes[i].mac, mac, 6)) { idx = i; break; }
    }
    if (idx < 0) return;
    const mm_node_t *nd = &m->nodes[idx];
    (void)rssi; (void)now_ms;
    // High subcarrier frequency selectivity (>0.32) means strong multipath reflections/clutter along the link.
    if (spread > 0.32f) {
        float pseudo_excess = 8.5f + (spread - 0.32f) * 18.0f;
        if (pseudo_excess > 16.0f) pseudo_excess = 16.0f;
        cast_ray(m, (int)lroundf(nd->est_x), (int)lroundf(nd->est_y), m->cur_x, m->cur_y, pseudo_excess * 0.55f);
    }
}

static void project_corridor(float out[MM_GRID_H][MM_GRID_W], float ax, float ay, float bx, float by, float intensity)
{
    if (intensity <= 0.01f) return;
    float dx = bx - ax, dy = by - ay;
    float len = sqrtf(dx * dx + dy * dy);
    if (len < 0.5f) { len = 0.5f; dx = 0.5f; dy = 0.0f; }
    float half_w = clampf(len * 0.28f, 1.4f, 3.0f);
    float inv_len = 1.0f / len;
    float ux = dx * inv_len, uy = dy * inv_len;
    for (int y = 0; y < MM_GRID_H; y++) {
        for (int x = 0; x < MM_GRID_W; x++) {
            float px = (float)x - ax, py = (float)y - ay;
            float along = px * ux + py * uy;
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

    if (m->view == MM_VIEW_3D && m->cam_auto_orbit) {
        m->cam_yaw = wrap_angle(m->cam_yaw + (float)dt * 0.00045f);
    }

    // Expire stale moving targets (older than 5 s)
    for (int i = 0; i < MM_MAX_TARGETS; i++) {
        if (m->targets[i].active && now_ms - m->targets[i].last_seen_ms > 5000) {
            m->targets[i].active = false;
        }
    }

    if (m->mode == MM_MODE_SCAN) {
        mm_rebuild_cloud(m);
        return;
    }

    // Heat decay
    float decay = expf(-(float)dt / 450.0f);
    float h_router[MM_GRID_H][MM_GRID_W];
    float h_faro[MM_GRID_H][MM_GRID_W];
    memset(h_router, 0, sizeof h_router);
    memset(h_faro, 0, sizeof h_faro);

    // Suppress self-motion CSI spikes while the user is actively carrying/walking the Cardputer
    float self_damp = imu_moving ? 0.25f : 1.0f;
    // Acoustic boost when microphone hears footsteps/voice alongside CSI disturbance
    float mic_boost = (mic_level >= 28) ? (1.0f + (float)(mic_level - 28) / 140.0f) : 1.0f;

    bool r_live = router_pd && router_pd->phase == PD_RUN && router_pd->shown > 0.01f;
    bool f_live = faro_pd && faro_pd->phase == PD_RUN && faro_pd->shown > 0.01f;

    float rx = m->pos_x, ry = clampf(m->pos_y - 5.0f, 0.0f, (float)(MM_GRID_H - 1));
    if (r_live) {
        if (m->router_idx >= 0 && m->router_idx < m->n_nodes) {
            rx = m->nodes[m->router_idx].est_x;
            ry = m->nodes[m->router_idx].est_y;
        } else {
            float dist_cells = clampf(pd_distance_m(router_pd->rssi) / MM_CELL_M, 2.0f, (float)m->cur_y);
            ry = clampf(m->pos_y - dist_cells, 0.0f, (float)(MM_GRID_H - 1));
        }
        float inten = clampf(router_pd->shown * self_damp * mic_boost, 0.0f, 1.0f);
        project_corridor(h_router, m->pos_x, m->pos_y, rx, ry, inten);
    }

    if (f_live) {
        float inten = clampf(faro_pd->shown * self_damp * mic_boost, 0.0f, 1.0f);
        project_corridor(h_faro, m->pos_x, m->pos_y, m->faro_x, m->faro_y, inten);
    }

    uint8_t peak = 0;
    int hx = m->cur_x, hy = m->cur_y;
    float sum_w = 0, sum_x = 0, sum_y = 0;

    for (int y = 0; y < MM_GRID_H; y++) {
        for (int x = 0; x < MM_GRID_W; x++) {
            float prev = ((float)m->grid[y][x].heat / 255.0f) * decay;
            float hr = h_router[y][x];
            float hf = h_faro[y][x];
            float cur = hr > hf ? hr : hf;
            if (hr > 0.1f && hf > 0.1f) {
                cur = clampf(0.55f * (hr + hf) + 0.45f * sqrtf(hr * hf), 0.0f, 1.0f);
            }
            if (mm_cell_is_wall(&m->grid[y][x])) cur *= 0.40f;
            float out = cur > prev ? cur : prev;
            uint8_t hv = (uint8_t)(clampf(out, 0.0f, 1.0f) * 255.0f + 0.5f);
            m->grid[y][x].heat = hv;
            if (hv > peak) { peak = hv; hx = x; hy = y; }
            if (hv >= 75) {
                float w = (float)hv;
                sum_w += w;
                sum_x += w * (float)x;
                sum_y += w * (float)y;
            }
        }
    }
    m->peak_heat = peak;
    m->hot_x = hx;
    m->hot_y = hy;

    // Update primary moving human presence target (slot 0) with smoothed centroid + subtle wander along active corridor
    bool present = ((router_pd && router_pd->phase == PD_RUN && router_pd->present) ||
                    (faro_pd && faro_pd->phase == PD_RUN && faro_pd->present)) && !imu_moving;
    if (present && sum_w > 0.1f) {
        float tx = sum_x / sum_w;
        float ty = sum_y / sum_w;
        // Subtle oscillation along the Fresnel axis while actively moving so the radar blip reads as alive
        if ((router_pd && router_pd->moving) || (faro_pd && faro_pd->moving)) {
            float jitter = sinf((float)now_ms * 0.004f) * 0.65f;
            float dx = rx - m->pos_x, dy = ry - m->pos_y;
            float len = sqrtf(dx * dx + dy * dy);
            if (len > 0.5f) { tx += (dx / len) * jitter; ty += (dy / len) * jitter; }
        }
        m->targets[0].kind = MM_TGT_PRESENCE;
        target_push(&m->targets[0], tx, ty, 2.6f, peak, now_ms);
    } else if (!present && peak < 40) {
        m->targets[0].active = false;
    }

    mm_rebuild_cloud(m);
}

static void push_pt(mm_state_t *m, float x, float y, float z, mm_pt_kind_t kind, uint8_t inten)
{
    if (m->n_points >= MM_MAX_POINTS) return;
    mm_point_t *p = &m->points[m->n_points++];
    p->x_q = (int16_t)lroundf(x * 16.0f);
    p->y_q = (int16_t)lroundf(y * 16.0f);
    p->z_q = (int16_t)lroundf(z * 16.0f);
    p->kind = (uint8_t)kind;
    p->intensity = inten;
}

void mm_rebuild_cloud(mm_state_t *m)
{
    if (!m) return;
    m->n_points = 0;

    // 1. Highest priority: live moving targets (vertical human/device point pillars)
    for (int i = 0; i < MM_MAX_TARGETS; i++) {
        const mm_target_t *t = &m->targets[i];
        if (!t->active) continue;
        mm_pt_kind_t pk = (t->kind == MM_TGT_PRESENCE) ? MM_PT_PRESENCE : MM_PT_DEVICE;
        push_pt(m, t->x, t->y, 1.0f, pk, t->intensity);
        push_pt(m, t->x, t->y, 2.2f, pk, t->intensity);
        if (t->kind == MM_TGT_PRESENCE) push_pt(m, t->x, t->y, 3.2f, pk, t->intensity);
    }

    // 2. Discovered APs, router, Faro, and Wi-Fi devices
    for (int i = 0; i < m->n_nodes; i++) {
        const mm_node_t *nd = &m->nodes[i];
        mm_pt_kind_t pk = (nd->kind == MM_NODE_ROUTER || nd->kind == MM_NODE_AP || nd->kind == MM_NODE_FARO)
                        ? MM_PT_AP : MM_PT_DEVICE;
        uint8_t inten = (uint8_t)clampf(((float)nd->last_rssi + 95.0f) * 3.8f, 90.0f, 255.0f);
        push_pt(m, nd->est_x, nd->est_y, nd->est_z, pk, inten);
    }

    // 3. Walls & dense obstacles (multi-height 3D point columns so walls stand up in 3D!)
    for (int y = 0; y < MM_GRID_H && m->n_points < MM_MAX_POINTS - 3; y++) {
        for (int x = 0; x < MM_GRID_W && m->n_points < MM_MAX_POINTS - 3; x++) {
            const mm_cell_t *c = &m->grid[y][x];
            if (mm_cell_is_wall(c)) {
                uint8_t inten = (c->flags & MM_CELL_MANUAL_WALL) ? 255 : c->wall_conf;
                push_pt(m, (float)x, (float)y, 0.8f, MM_PT_WALL, inten);
                push_pt(m, (float)x, (float)y, 2.2f, MM_PT_WALL, inten);
                push_pt(m, (float)x, (float)y, 3.6f, MM_PT_WALL, inten);
            } else if (c->wall_conf >= 45 && !(c->flags & MM_CELL_VISITED)) {
                // Low clutter / furniture obstacle point
                push_pt(m, (float)x, (float)y, 1.0f, MM_PT_OBSTACLE, c->wall_conf);
            }
        }
    }

    // 4. Explored floor points (subsampled if needed to stay within MM_MAX_POINTS)
    for (int y = 0; y < MM_GRID_H && m->n_points < MM_MAX_POINTS; y++) {
        for (int x = 0; x < MM_GRID_W && m->n_points < MM_MAX_POINTS; x++) {
            const mm_cell_t *c = &m->grid[y][x];
            if ((c->flags & MM_CELL_VISITED) || c->free_conf >= 60) {
                push_pt(m, (float)x, (float)y, 0.0f, MM_PT_FLOOR, c->free_conf);
            }
        }
    }
}

bool mm_cell_is_wall(const mm_cell_t *c)
{
    if (!c) return false;
    if (c->flags & MM_CELL_MANUAL_WALL) return true;
    if (c->flags & MM_CELL_VISITED) return false;
    return c->wall_conf >= MM_WALL_THRESH && c->wall_conf > c->free_conf;
}

int mm_wall_count(const mm_state_t *m)
{
    int n = 0;
    for (int y = 0; y < MM_GRID_H; y++)
        for (int x = 0; x < MM_GRID_W; x++)
            if (mm_cell_is_wall(&m->grid[y][x])) n++;
    return n;
}

int mm_visited_count(const mm_state_t *m)
{
    int n = 0;
    for (int y = 0; y < MM_GRID_H; y++)
        for (int x = 0; x < MM_GRID_W; x++)
            if (m->grid[y][x].flags & MM_CELL_VISITED) n++;
    return n;
}

int mm_active_targets(const mm_state_t *m)
{
    int n = 0;
    for (int i = 0; i < MM_MAX_TARGETS; i++)
        if (m->targets[i].active) n++;
    return n;
}

// ── Binary persistence (NMAP v2) ──────────────────────────────────────────────
#define NMAP_MAGIC "NMAP"
#define NMAP_VER   2

typedef struct __attribute__((packed)) {
    char     magic[4];
    uint8_t  ver;
    uint8_t  w, h;
    uint8_t  n_nodes;
    uint8_t  cur_x, cur_y;
    int8_t   router_idx;
    uint8_t  mode;
    uint8_t  view;
    uint32_t scan_count;
} nmap_hdr_t;

typedef struct __attribute__((packed)) {
    uint8_t  mac[6];
    char     label[16];
    uint8_t  kind;
    uint8_t  channel;
    int8_t   best_rssi;
    uint16_t samples;
    uint8_t  est_x_q;
    uint8_t  est_y_q;
    uint8_t  est_z_q;
} nmap_node_t;

static uint32_t fnv1a(const uint8_t *p, int n)
{
    uint32_t h = 2166136261u;
    for (int i = 0; i < n; i++) { h ^= p[i]; h *= 16777619u; }
    return h;
}

int mm_serialize(const mm_state_t *m, uint8_t *buf, int cap)
{
    if (!m || !buf) return 0;
    int grid_bytes = MM_GRID_W * MM_GRID_H * 3;
    int node_bytes = m->n_nodes * (int)sizeof(nmap_node_t);
    int total = (int)sizeof(nmap_hdr_t) + grid_bytes + node_bytes + 4;
    if (cap < total) return 0;

    nmap_hdr_t hdr;
    memcpy(hdr.magic, NMAP_MAGIC, 4);
    hdr.ver = NMAP_VER;
    hdr.w = MM_GRID_W;
    hdr.h = MM_GRID_H;
    hdr.n_nodes = (uint8_t)m->n_nodes;
    hdr.cur_x = (uint8_t)m->cur_x;
    hdr.cur_y = (uint8_t)m->cur_y;
    hdr.router_idx = (int8_t)m->router_idx;
    hdr.mode = (uint8_t)m->mode;
    hdr.view = (uint8_t)m->view;
    hdr.scan_count = m->scan_count;

    uint8_t *p = buf;
    memcpy(p, &hdr, sizeof hdr); p += sizeof hdr;
    for (int y = 0; y < MM_GRID_H; y++) {
        for (int x = 0; x < MM_GRID_W; x++) {
            *p++ = m->grid[y][x].free_conf;
            *p++ = m->grid[y][x].wall_conf;
            *p++ = m->grid[y][x].flags;
        }
    }
    for (int i = 0; i < m->n_nodes; i++) {
        nmap_node_t a;
        memset(&a, 0, sizeof a);
        memcpy(a.mac, m->nodes[i].mac, 6);
        memcpy(a.label, m->nodes[i].label, sizeof a.label);
        a.kind = m->nodes[i].kind;
        a.channel = m->nodes[i].channel;
        a.best_rssi = m->nodes[i].best_rssi;
        a.samples = m->nodes[i].samples;
        a.est_x_q = (uint8_t)clampf(m->nodes[i].est_x * 8.0f, 0.0f, 255.0f);
        a.est_y_q = (uint8_t)clampf(m->nodes[i].est_y * 8.0f, 0.0f, 255.0f);
        a.est_z_q = (uint8_t)clampf(m->nodes[i].est_z * 16.0f, 0.0f, 255.0f);
        memcpy(p, &a, sizeof a); p += sizeof a;
    }
    uint32_t crc = fnv1a(buf, (int)(p - buf));
    memcpy(p, &crc, 4); p += 4;
    return (int)(p - buf);
}

bool mm_deserialize(mm_state_t *m, const uint8_t *buf, int len)
{
    if (!m || !buf || len < (int)sizeof(nmap_hdr_t) + 4) return false;
    nmap_hdr_t hdr;
    memcpy(&hdr, buf, sizeof hdr);
    if (memcmp(hdr.magic, NMAP_MAGIC, 4) != 0 || hdr.ver != NMAP_VER) return false;
    if (hdr.w != MM_GRID_W || hdr.h != MM_GRID_H || hdr.n_nodes > MM_MAX_NODES) return false;

    int expected = (int)sizeof(nmap_hdr_t) + MM_GRID_W * MM_GRID_H * 3 + hdr.n_nodes * (int)sizeof(nmap_node_t) + 4;
    if (len < expected) return false;

    uint32_t stored_crc = 0;
    memcpy(&stored_crc, buf + expected - 4, 4);
    if (fnv1a(buf, expected - 4) != stored_crc) return false;

    mm_reset_map(m);
    m->mode = hdr.mode <= MM_MODE_LIVE ? (mm_mode_t)hdr.mode : MM_MODE_AUTO;
    m->view = hdr.view == MM_VIEW_3D ? MM_VIEW_3D : MM_VIEW_2D;
    m->cur_x = hdr.cur_x < MM_GRID_W ? hdr.cur_x : MM_GRID_W / 2;
    m->cur_y = hdr.cur_y < MM_GRID_H ? hdr.cur_y : MM_GRID_H / 2;
    m->pos_x = (float)m->cur_x;
    m->pos_y = (float)m->cur_y;
    m->router_idx = (hdr.router_idx >= -1 && hdr.router_idx < hdr.n_nodes) ? hdr.router_idx : -1;
    m->scan_count = hdr.scan_count;
    m->n_nodes = hdr.n_nodes;

    const uint8_t *p = buf + sizeof hdr;
    for (int y = 0; y < MM_GRID_H; y++) {
        for (int x = 0; x < MM_GRID_W; x++) {
            m->grid[y][x].free_conf = *p++;
            m->grid[y][x].wall_conf = *p++;
            m->grid[y][x].flags = *p++;
            m->grid[y][x].heat = 0;
        }
    }
    for (int i = 0; i < hdr.n_nodes; i++) {
        nmap_node_t a;
        memcpy(&a, p, sizeof a); p += sizeof a;
        memcpy(m->nodes[i].mac, a.mac, 6);
        memcpy(m->nodes[i].label, a.label, sizeof a.label);
        m->nodes[i].label[sizeof(m->nodes[i].label) - 1] = 0;
        m->nodes[i].kind = a.kind;
        m->nodes[i].channel = a.channel;
        m->nodes[i].best_rssi = a.best_rssi;
        m->nodes[i].last_rssi = a.best_rssi;
        m->nodes[i].prev_rssi = a.best_rssi;
        m->nodes[i].samples = a.samples;
        m->nodes[i].est_x = (float)a.est_x_q / 8.0f;
        m->nodes[i].est_y = (float)a.est_y_q / 8.0f;
        m->nodes[i].est_z = (float)a.est_z_q / 16.0f;
        m->nodes[i].weight_sum = a.samples > 0 ? (float)a.samples : 1.0f;
    }
    mm_rebuild_cloud(m);
    return true;
}
