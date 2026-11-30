// minimap_core.c — see minimap_core.h.
#include "minimap_core.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>

static uint8_t sat_add(uint8_t v, int d)
{
    int r = (int)v + d;
    return r < 0 ? 0 : r > 255 ? 255 : (uint8_t)r;
}

static float clampf(float v, float lo, float hi)
{
    return v < lo ? lo : v > hi ? hi : v;
}

void mm_init(mm_state_t *m)
{
    memset(m, 0, sizeof *m);
    m->mode = MM_MODE_SCAN;
    m->router_ap_idx = -1;
    mm_reset_map(m);
}

void mm_reset_map(mm_state_t *m)
{
    mm_mode_t keep_mode = m->mode;
    memset(m->grid, 0, sizeof m->grid);
    memset(m->aps, 0, sizeof m->aps);
    m->n_aps = 0;
    m->router_ap_idx = -1;
    m->scan_count = 0;
    m->cur_x = MM_GRID_W / 2;
    m->cur_y = MM_GRID_H / 2;
    m->faro_x = (float)(MM_GRID_W - 3);
    m->faro_y = (float)(MM_GRID_H - 3);
    m->has_faro = false;
    m->peak_heat = 0;
    m->hot_x = m->cur_x;
    m->hot_y = m->cur_y;
    m->mode = keep_mode;
    m->grid[m->cur_y][m->cur_x].flags |= MM_CELL_VISITED;
    m->grid[m->cur_y][m->cur_x].free_conf = 180;
}

void mm_set_mode(mm_state_t *m, mm_mode_t mode)
{
    m->mode = (mode == MM_MODE_LIVE) ? MM_MODE_LIVE : MM_MODE_SCAN;
    if (m->mode == MM_MODE_SCAN) {
        for (int y = 0; y < MM_GRID_H; y++)
            for (int x = 0; x < MM_GRID_W; x++)
                m->grid[y][x].heat = 0;
        m->peak_heat = 0;
    }
}

void mm_toggle_mode(mm_state_t *m)
{
    mm_set_mode(m, m->mode == MM_MODE_SCAN ? MM_MODE_LIVE : MM_MODE_SCAN);
}

bool mm_move(mm_state_t *m, int dx, int dy)
{
    int nx = m->cur_x + dx;
    int ny = m->cur_y + dy;
    if (nx < 0 || nx >= MM_GRID_W || ny < 0 || ny >= MM_GRID_H) return false;
    m->cur_x = nx;
    m->cur_y = ny;
    mm_cell_t *c = &m->grid[ny][nx];
    c->flags |= MM_CELL_VISITED;
    c->flags &= (uint8_t)~MM_CELL_MANUAL_WALL;
    c->free_conf = sat_add(c->free_conf, 90);
    c->wall_conf = sat_add(c->wall_conf, -60);
    return true;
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
}

static int find_or_add_ap(mm_state_t *m, const mm_scan_obs_t *o, bool is_router)
{
    for (int i = 0; i < m->n_aps; i++) {
        if (!memcmp(m->aps[i].bssid, o->bssid, 6)) {
            if (is_router) { m->aps[i].is_router = true; m->router_ap_idx = i; }
            return i;
        }
    }
    int slot = m->n_aps;
    if (slot >= MM_MAX_APS) {
        // Evict weakest non-router AP if the new one is stronger.
        int weak = -1;
        for (int i = 0; i < MM_MAX_APS; i++) {
            if (m->aps[i].is_router) continue;
            if (weak < 0 || m->aps[i].best_rssi < m->aps[weak].best_rssi) weak = i;
        }
        if (weak < 0 || (!is_router && o->rssi <= m->aps[weak].best_rssi)) return -1;
        slot = weak;
    } else {
        m->n_aps++;
    }
    mm_ap_t *ap = &m->aps[slot];
    memset(ap, 0, sizeof *ap);
    memcpy(ap->bssid, o->bssid, 6);
    strncpy(ap->ssid, o->ssid, sizeof(ap->ssid) - 1);
    ap->channel = o->channel;
    ap->best_rssi = o->rssi;
    ap->last_rssi = o->rssi;
    ap->est_x = (float)m->cur_x;
    ap->est_y = (float)m->cur_y;
    ap->is_router = is_router;
    if (is_router) m->router_ap_idx = slot;
    return slot;
}

// Cast a Bresenham ray from (x0, y0) to (x1, y1), updating interior cells based on excess path loss.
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

        if (excess_db >= 9.0f) {
            // Obstructed path: skip already-walked cells and accumulate wall likelihood on barriers.
            if (c->flags & MM_CELL_VISITED) continue;
            // Slightly higher weight near the middle of the ray where a partition wall typically sits.
            float frac = (float)step / (float)total_steps;
            float mid_w = 1.0f - fabsf(frac - 0.5f);   // 0.5..1.0
            int delta = (int)((excess_db - 6.0f) * 3.5f * mid_w);
            if (delta < 8) delta = 8;
            if (delta > 48) delta = 48;
            c->wall_conf = sat_add(c->wall_conf, delta);
        } else if (excess_db <= 4.5f) {
            // Clear line-of-sight: reinforce open space and erode stale wall ghosts.
            c->free_conf = sat_add(c->free_conf, 24);
            c->wall_conf = sat_add(c->wall_conf, -18);
        }
    }
}

void mm_feed_scan(mm_state_t *m, const mm_scan_obs_t *obs, int count, const uint8_t *router_bssid)
{
    if (!m || !obs || count <= 0) return;

    mm_cell_t *here = &m->grid[m->cur_y][m->cur_x];
    here->flags |= MM_CELL_VISITED;
    here->free_conf = sat_add(here->free_conf, 40);
    here->wall_conf = sat_add(here->wall_conf, -40);
    m->scan_count++;

    for (int i = 0; i < count; i++) {
        const mm_scan_obs_t *o = &obs[i];
        bool is_router = router_bssid && !memcmp(o->bssid, router_bssid, 6);
        int idx = find_or_add_ap(m, o, is_router);
        if (idx < 0) continue;

        mm_ap_t *ap = &m->aps[idx];
        ap->last_rssi = o->rssi;
        if (o->rssi > ap->best_rssi) ap->best_rssi = o->rssi;
        if (o->ssid[0] && !ap->ssid[0]) strncpy(ap->ssid, o->ssid, sizeof(ap->ssid) - 1);
        ap->channel = o->channel;

        // Exponential signal-power weight: strong RSSI pulls the AP estimate strongly toward its real cell.
        float w = powf(10.0f, ((float)o->rssi + 95.0f) / 14.0f);
        if (w < 0.01f) w = 0.01f;
        ap->est_x = (ap->est_x * ap->weight_sum + (float)m->cur_x * w) / (ap->weight_sum + w);
        ap->est_y = (ap->est_y * ap->weight_sum + (float)m->cur_y * w) / (ap->weight_sum + w);
        ap->est_x = clampf(ap->est_x, 0.0f, (float)(MM_GRID_W - 1));
        ap->est_y = clampf(ap->est_y, 0.0f, (float)(MM_GRID_H - 1));
        ap->weight_sum += w;
        ap->samples++;

        // Once we have seen an AP from at least two positions, evaluate ray attenuation.
        if (ap->samples >= 2) {
            float rx = (float)m->cur_x - ap->est_x;
            float ry = (float)m->cur_y - ap->est_y;
            float dist_cells = sqrtf(rx * rx + ry * ry);
            if (dist_cells >= 1.5f) {
                float dist_m = dist_cells * MM_CELL_M;
                if (dist_m < 0.5f) dist_m = 0.5f;
                // Anchor reference RSSI to the strongest signal observed for this AP (at ~0.5..1 m)
                float ref_rssi = ap->best_rssi > -38 ? (float)ap->best_rssi : -38.0f;
                float expected = ref_rssi - 22.0f * log10f(dist_m / 0.5f);
                float excess_db = expected - (float)o->rssi;
                cast_ray(m, (int)lroundf(ap->est_x), (int)lroundf(ap->est_y), m->cur_x, m->cur_y, excess_db);
            }
        }
    }
}

// Project an elliptical Fresnel corridor between (ax, ay) and (bx, by) onto a temporary heat buffer.
static void project_corridor(float out[MM_GRID_H][MM_GRID_W], float ax, float ay, float bx, float by, float intensity)
{
    if (intensity <= 0.01f) return;
    float dx = bx - ax, dy = by - ay;
    float len = sqrtf(dx * dx + dy * dy);
    if (len < 0.5f) {
        // Fallback: radial blob around (ax, ay)
        for (int y = 0; y < MM_GRID_H; y++) {
            for (int x = 0; x < MM_GRID_W; x++) {
                float d = sqrtf((x - ax) * (x - ax) + (y - ay) * (y - ay));
                if (d < 3.0f) {
                    float v = intensity * (1.0f - d / 3.0f);
                    if (v > out[y][x]) out[y][x] = v;
                }
            }
        }
        return;
    }
    // First Fresnel zone half-width in cells (~1.5..2.5 cells depending on link length)
    float half_w = clampf(len * 0.28f, 1.4f, 3.0f);
    float inv_len = 1.0f / len;
    float ux = dx * inv_len, uy = dy * inv_len;
    for (int y = 0; y < MM_GRID_H; y++) {
        for (int x = 0; x < MM_GRID_W; x++) {
            float px = (float)x - ax, py = (float)y - ay;
            float along = px * ux + py * uy;
            if (along < -0.5f || along > len + 0.5f) continue;
            float perp = fabsf(-px * uy + py * ux);
            // Taper width slightly toward the endpoints (ellipse)
            float t = clampf(along * inv_len, 0.0f, 1.0f);
            float w_here = half_w * sqrtf(0.15f + 3.4f * t * (1.0f - t));
            if (perp > w_here) continue;
            float v = intensity * (1.0f - (perp / w_here) * (perp / w_here));
            if (v > out[y][x]) out[y][x] = v;
        }
    }
}

void mm_step_live(mm_state_t *m, const pd_state_t *router_pd, const pd_state_t *faro_pd, uint32_t now_ms)
{
    if (!m) return;
    m->has_faro = (faro_pd != NULL);

    // Smooth decay of previous frame's heat
    uint32_t dt = m->last_heat_ms ? (now_ms - m->last_heat_ms) : 80;
    if (dt > 500) dt = 500;
    m->last_heat_ms = now_ms;
    float decay = expf(-(float)dt / 450.0f);

    float h_router[MM_GRID_H][MM_GRID_W];
    float h_faro[MM_GRID_H][MM_GRID_W];
    memset(h_router, 0, sizeof h_router);
    memset(h_faro, 0, sizeof h_faro);

    bool r_live = router_pd && router_pd->phase == PD_RUN && router_pd->shown > 0.01f;
    bool f_live = faro_pd && faro_pd->phase == PD_RUN && faro_pd->shown > 0.01f;

    if (r_live) {
        float rx, ry;
        if (m->router_ap_idx >= 0 && m->router_ap_idx < m->n_aps) {
            rx = m->aps[m->router_ap_idx].est_x;
            ry = m->aps[m->router_ap_idx].est_y;
        } else {
            // Default router placement directly above the Cardputer at RSSI-estimated distance
            float dist_cells = pd_distance_m(router_pd->rssi) / MM_CELL_M;
            dist_cells = clampf(dist_cells, 2.0f, (float)m->cur_y);
            rx = (float)m->cur_x;
            ry = clampf((float)m->cur_y - dist_cells, 0.0f, (float)(MM_GRID_H - 1));
        }
        project_corridor(h_router, (float)m->cur_x, (float)m->cur_y, rx, ry, router_pd->shown);
    }

    if (f_live) {
        project_corridor(h_faro, (float)m->cur_x, (float)m->cur_y, m->faro_x, m->faro_y, faro_pd->shown);
    }

    uint8_t peak = 0;
    int hx = m->cur_x, hy = m->cur_y;
    for (int y = 0; y < MM_GRID_H; y++) {
        for (int x = 0; x < MM_GRID_W; x++) {
            float prev = ((float)m->grid[y][x].heat / 255.0f) * decay;
            float hr = h_router[y][x];
            float hf = h_faro[y][x];
            float cur = hr > hf ? hr : hf;
            // Dual-link intersection boost: when both links fire at once, highlight their overlap
            if (hr > 0.1f && hf > 0.1f) {
                cur = clampf(0.55f * (hr + hf) + 0.45f * sqrtf(hr * hf), 0.0f, 1.0f);
            }
            // Walls slightly damp displayed heat so floorplan contours stay readable
            if (mm_cell_is_wall(&m->grid[y][x])) cur *= 0.45f;
            float out = cur > prev ? cur : prev;
            uint8_t hv = (uint8_t)(clampf(out, 0.0f, 1.0f) * 255.0f + 0.5f);
            m->grid[y][x].heat = hv;
            if (hv > peak) { peak = hv; hx = x; hy = y; }
        }
    }
    m->peak_heat = peak;
    m->hot_x = hx;
    m->hot_y = hy;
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

// ── Binary persistence (NMAP v1) ──────────────────────────────────────────────
#define NMAP_MAGIC "NMAP"
#define NMAP_VER   1

typedef struct __attribute__((packed)) {
    char     magic[4];
    uint8_t  ver;
    uint8_t  w, h;
    uint8_t  n_aps;
    uint8_t  cur_x, cur_y;
    int8_t   router_ap_idx;
    uint8_t  mode;
    uint32_t scan_count;
} nmap_hdr_t;

typedef struct __attribute__((packed)) {
    uint8_t  bssid[6];
    char     ssid[20];
    uint8_t  channel;
    int8_t   best_rssi;
    uint16_t samples;
    uint8_t  est_x_q;   // est_x * 8
    uint8_t  est_y_q;   // est_y * 8
    uint8_t  is_router;
} nmap_ap_t;

static uint32_t fnv1a(const uint8_t *p, int n)
{
    uint32_t h = 2166136261u;
    for (int i = 0; i < n; i++) { h ^= p[i]; h *= 16777619u; }
    return h;
}

int mm_serialize(const mm_state_t *m, uint8_t *buf, int cap)
{
    if (!m || !buf) return 0;
    int grid_bytes = MM_GRID_W * MM_GRID_H * 3;   // free_conf, wall_conf, flags
    int ap_bytes = m->n_aps * (int)sizeof(nmap_ap_t);
    int total = (int)sizeof(nmap_hdr_t) + grid_bytes + ap_bytes + 4;
    if (cap < total) return 0;

    nmap_hdr_t hdr;
    memcpy(hdr.magic, NMAP_MAGIC, 4);
    hdr.ver = NMAP_VER;
    hdr.w = MM_GRID_W;
    hdr.h = MM_GRID_H;
    hdr.n_aps = (uint8_t)m->n_aps;
    hdr.cur_x = (uint8_t)m->cur_x;
    hdr.cur_y = (uint8_t)m->cur_y;
    hdr.router_ap_idx = (int8_t)m->router_ap_idx;
    hdr.mode = (uint8_t)m->mode;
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
    for (int i = 0; i < m->n_aps; i++) {
        nmap_ap_t a;
        memset(&a, 0, sizeof a);
        memcpy(a.bssid, m->aps[i].bssid, 6);
        memcpy(a.ssid, m->aps[i].ssid, sizeof a.ssid);
        a.channel = m->aps[i].channel;
        a.best_rssi = m->aps[i].best_rssi;
        a.samples = m->aps[i].samples;
        a.est_x_q = (uint8_t)clampf(m->aps[i].est_x * 8.0f, 0.0f, 255.0f);
        a.est_y_q = (uint8_t)clampf(m->aps[i].est_y * 8.0f, 0.0f, 255.0f);
        a.is_router = m->aps[i].is_router ? 1 : 0;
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
    if (hdr.w != MM_GRID_W || hdr.h != MM_GRID_H || hdr.n_aps > MM_MAX_APS) return false;

    int expected = (int)sizeof(nmap_hdr_t) + MM_GRID_W * MM_GRID_H * 3 + hdr.n_aps * (int)sizeof(nmap_ap_t) + 4;
    if (len < expected) return false;

    uint32_t stored_crc = 0;
    memcpy(&stored_crc, buf + expected - 4, 4);
    if (fnv1a(buf, expected - 4) != stored_crc) return false;

    mm_reset_map(m);
    m->mode = (hdr.mode == MM_MODE_LIVE) ? MM_MODE_LIVE : MM_MODE_SCAN;
    m->cur_x = hdr.cur_x < MM_GRID_W ? hdr.cur_x : MM_GRID_W / 2;
    m->cur_y = hdr.cur_y < MM_GRID_H ? hdr.cur_y : MM_GRID_H / 2;
    m->router_ap_idx = (hdr.router_ap_idx >= -1 && hdr.router_ap_idx < hdr.n_aps) ? hdr.router_ap_idx : -1;
    m->scan_count = hdr.scan_count;
    m->n_aps = hdr.n_aps;

    const uint8_t *p = buf + sizeof hdr;
    for (int y = 0; y < MM_GRID_H; y++) {
        for (int x = 0; x < MM_GRID_W; x++) {
            m->grid[y][x].free_conf = *p++;
            m->grid[y][x].wall_conf = *p++;
            m->grid[y][x].flags = *p++;
            m->grid[y][x].heat = 0;
        }
    }
    for (int i = 0; i < hdr.n_aps; i++) {
        nmap_ap_t a;
        memcpy(&a, p, sizeof a); p += sizeof a;
        memcpy(m->aps[i].bssid, a.bssid, 6);
        memcpy(m->aps[i].ssid, a.ssid, sizeof a.ssid);
        m->aps[i].ssid[sizeof(m->aps[i].ssid) - 1] = 0;
        m->aps[i].channel = a.channel;
        m->aps[i].best_rssi = a.best_rssi;
        m->aps[i].last_rssi = a.best_rssi;
        m->aps[i].samples = a.samples;
        m->aps[i].est_x = (float)a.est_x_q / 8.0f;
        m->aps[i].est_y = (float)a.est_y_q / 8.0f;
        m->aps[i].weight_sum = a.samples > 0 ? (float)a.samples : 1.0f;
        m->aps[i].is_router = a.is_router != 0;
    }
    return true;
}
