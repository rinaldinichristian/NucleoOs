// minimap_view.cpp — Dense LiDAR-style 3D point-cloud contours + clean head-up 2D blueprint HUD.
#include "minimap_view.h"
#include "launcher_theme.h"
#include <math.h>
#include <stdio.h>
#include <string.h>

static const float MM_PI = 3.14159265f;

static const uint16_t MM_BG     = 0x0841;
static const uint16_t MM_PANEL  = 0x10A2;
static const uint16_t MM_GRID   = 0x1144;
static const uint16_t MM_RIM    = 0x2C48;
static const uint16_t MM_VISIT  = 0x1325;
static const uint16_t MM_WALL   = 0x07FF;   // bright cyan LiDAR wall
static const uint16_t MM_WALL_F = 0x1A9F;   // far LiDAR blue-indigo wall
static const uint16_t MM_MWALL  = 0xFFE0;   // yellow manual wall
static const uint16_t MM_HOT    = 0xF9E4;   // crimson human presence
static const uint16_t MM_WARM   = 0xFD00;   // amber moving device
static const uint16_t MM_ROUTER = 0x5DDF;   // blue router/AP
static const uint16_t MM_STA    = 0x37EA;   // green LAN/Wi-Fi device
static const uint16_t MM_FARO   = 0xFEA0;   // gold Faro beacon
static const uint16_t MM_YOU    = 0xFFFF;
static const uint16_t MM_FOV    = 0x1C68;
static const uint16_t MM_3D_C   = 0xB39F;

static uint16_t mix565(uint16_t a, uint16_t b, float t)
{
    if (t <= 0.0f) return a;
    if (t >= 1.0f) return b;
    int ar = a >> 11, ag = (a >> 5) & 63, ab = a & 31;
    int br = b >> 11, bg = (b >> 5) & 63, bb = b & 31;
    return (uint16_t)(((int)(ar + (br - ar) * t) << 11) |
                      ((int)(ag + (bg - ag) * t) << 5) |
                      (int)(ab + (bb - ab) * t));
}

static void draw_txt(LovyanGFX &g, int x, int y, const char *s, uint16_t fg, uint16_t bg)
{
    g.setTextColor(fg, bg);
    g.drawString(s, x, y);
}

static void draw_badge(LovyanGFX &g, int x, int y, int w, int h, const char *txt, uint16_t accent)
{
    uint16_t bg = mix565(MM_BG, accent, 0.25f);
    g.fillRoundRect(x, y, w, h, 3, bg);
    g.drawRoundRect(x, y, w, h, 3, accent);
    g.setTextDatum(textdatum_t::middle_center);
    g.setFont(&fonts::Font0);
    g.setTextSize(1);
    draw_txt(g, x + w / 2, y + h / 2, txt, 0xFFFF, bg);
}

static bool is_live_present(const mm_view_model_t &m)
{
    return (m.pd && m.pd->phase == PD_RUN && m.pd->present) ||
           (m.faro && m.faro->phase == PD_RUN && m.faro->present);
}

static bool is_live_calib(const mm_view_model_t &m)
{
    return m.mm && m.mm->mode != MM_MODE_SCAN && m.status == MM_ST_OK &&
           m.pd && m.pd->phase == PD_CALIB && !(m.faro && m.faro->phase == PD_RUN);
}

static float combined_shown(const mm_view_model_t &m)
{
    float a = m.pd ? m.pd->shown : 0.0f, b = m.faro ? m.faro->shown : 0.0f;
    return b > a ? b : a;
}

static const char *mode_short(mm_mode_t mode)
{
    return mode == MM_MODE_AUTO ? "AUTO" : mode == MM_MODE_SCAN ? "SCAN" : "LIVE";
}

static uint16_t mode_col(mm_mode_t mode)
{
    return mode == MM_MODE_AUTO ? MM_WALL : mode == MM_MODE_SCAN ? MM_ROUTER : MM_HOT;
}

static int heading_deg(float rad)
{
    int d = (int)(rad * 57.29578f + 90.0f + 360.0f) % 360;
    return d < 0 ? d + 360 : d;
}

static void sector_world_xy(const mm_state_t *mm, int s, float *wx, float *wy)
{
    float a = ((float)s / (float)MM_SECTORS) * 2.0f * MM_PI - MM_PI;
    *wx = mm->sec_ox + cosf(a) * mm->sec_dist[s];
    *wy = mm->sec_oy + sinf(a) * mm->sec_dist[s];
}

// ── Clean Head-Up 2D Blueprint Minimap ────────────────────────────────────────
static void world_to_2d(const mm_state_t *mm, float wx, float wy, int cx, int cy, float scale, int *sx, int *sy)
{
    float dx = wx - mm->pos_x, dy = wy - mm->pos_y;
    float ch = cosf(mm->heading), sh = sinf(mm->heading);
    float fwd   =  dx * ch + dy * sh;
    float right = -dx * sh + dy * ch;
    *sx = cx + (int)(right * scale);
    *sy = cy - (int)(fwd * scale);
}

static void draw_map_2d(LovyanGFX &g, int ox, int oy, int mw, int mh, const mm_view_model_t &m)
{
    const mm_state_t *mm = m.mm;
    g.fillRect(ox, oy, mw, mh, MM_BG);
    g.setClipRect(ox, oy, mw, mh);

    int cx = ox + mw / 2, cy = oy + mh / 2 + 4;
    float scale = (float)mh / 18.0f;
    int cell_px = (int)scale;
    if (cell_px < 4) cell_px = 4;

    bool show_w = (mm->layers & MM_LAY_WALLS) != 0;
    bool show_d = (mm->layers & MM_LAY_DEVICES) != 0;
    bool show_m = (mm->layers & MM_LAY_MOVERS) != 0;

    // 1. Clean range rings (2 m, 4 m, 6 m) & FOV wedge
    for (int r = 1; r <= 3; r++) g.drawCircle(cx, cy, (int)(r * 4.0f * scale * 0.65f), MM_GRID);
    int cone_l = (int)(6.0f * scale);
    g.drawLine(cx, cy, cx - cone_l / 2, cy - cone_l, MM_FOV);
    g.drawLine(cx, cy, cx + cone_l / 2, cy - cone_l, MM_FOV);

    // 2. Interior wall blocks + live presence heat
    for (int y = 0; y < MM_GRID_H; y++) {
        for (int x = 0; x < MM_GRID_W; x++) {
            const mm_cell_t *c = &mm->grid[y][x];
            uint16_t col = MM_BG;
            if (show_w) {
                if (c->flags & MM_CELL_MANUAL_WALL) col = MM_MWALL;
                else if (mm_cell_is_wall(c)) col = MM_WALL;
                else if (c->flags & MM_CELL_VISITED) col = MM_VISIT;
            }
            if (show_m && mm->mode != MM_MODE_SCAN && c->heat > 32) {
                float h = (float)c->heat / 255.0f;
                col = h > 0.55f ? mix565(MM_WARM, MM_HOT, (h - 0.55f) / 0.45f) : mix565(col, MM_WARM, h / 0.55f);
            }
            if (col == MM_BG) continue;
            int sx, sy;
            world_to_2d(mm, (float)x, (float)y, cx, cy, scale, &sx, &sy);
            g.fillRect(sx - cell_px / 2, sy - cell_px / 2, cell_px, cell_px, col);
        }
    }

    // 3. Connected 32-sector room-perimeter wall contour polygon!
    if (show_w) {
        for (int s = 0; s < MM_SECTORS; s++) {
            if (mm->sec_conf[s] < 15) continue;
            int ns = (s + 1) & (MM_SECTORS - 1);
            float x0, y0, x1, y1;
            sector_world_xy(mm, s, &x0, &y0);
            int sx0, sy0;
            world_to_2d(mm, x0, y0, cx, cy, scale, &sx0, &sy0);
            uint16_t wc = mix565(MM_WALL_F, MM_WALL, (float)mm->sec_conf[s] / 120.0f);
            g.fillCircle(sx0, sy0, 1, wc);
            if (mm->sec_conf[ns] >= 15) {
                sector_world_xy(mm, ns, &x1, &y1);
                int sx1, sy1;
                world_to_2d(mm, x1, y1, cx, cy, scale, &sx1, &sy1);
                g.drawLine(sx0, sy0, sx1, sy1, wc);
            }
        }
    }

    // 4. Clean top-12 radio nodes (APs / LAN devices)
    static const uint16_t ncol[4] = { MM_ROUTER, MM_ROUTER, MM_STA, MM_FARO };
    if (show_d) for (int i = 0; i < mm->n_nodes; i++) {
        const mm_node_t *nd = &mm->nodes[i];
        int sx, sy;
        world_to_2d(mm, nd->est_x, nd->est_y, cx, cy, scale, &sx, &sy);
        uint16_t nc = ncol[nd->kind & 3];
        bool big = (nd->kind == MM_NODE_ROUTER || nd->kind == MM_NODE_FARO);
        g.fillCircle(sx, sy, big ? 3 : 2, nc);
        if (big) g.drawCircle(sx, sy, 5, nc);
    }

    // 5. Verified moving targets with trails + identification tags
    int pulse = (int)((m.now_ms / 180) % 3);
    g.setTextDatum(textdatum_t::bottom_center);
    g.setFont(&fonts::Font0);
    if (show_m) for (int i = 0; i < MM_MAX_TARGETS; i++) {
        const mm_target_t *t = &mm->targets[i];
        if (!t->active) continue;
        uint16_t bcol = (t->kind == MM_TGT_PRESENCE) ? MM_HOT : MM_WARM;
        int tx, ty;
        world_to_2d(mm, t->x, t->y, cx, cy, scale, &tx, &ty);
        int px = tx, py = ty;
        for (int k = 0; k < t->trail_n; k++) {
            int nx, ny;
            world_to_2d(mm, t->trail_x[k], t->trail_y[k], cx, cy, scale, &nx, &ny);
            g.drawLine(px, py, nx, ny, mix565(MM_BG, bcol, 1.0f - (float)(k + 1) / (MM_TRAIL_LEN + 1)));
            px = nx; py = ny;
        }
        g.fillCircle(tx, ty, 3, bcol);
        g.drawCircle(tx, ty, 4 + pulse, bcol);
        if (t->tag[0]) draw_txt(g, tx, ty - 5, t->tag, bcol, MM_BG);
    }

    // 6. Player chevron ALWAYS pointing UP + rotating North marker
    g.fillTriangle(cx, cy - 5, cx - 4, cy + 4, cx + 4, cy + 4, MM_YOU);
    int nx, ny;
    world_to_2d(mm, mm->pos_x, mm->pos_y - 8.5f, cx, cy, scale, &nx, &ny);
    if (nx < ox + 6) nx = ox + 6;
    if (nx > ox + mw - 7) nx = ox + mw - 7;
    if (ny < oy + 6) ny = oy + 6;
    if (ny > oy + mh - 7) ny = oy + mh - 7;
    g.setTextDatum(textdatum_t::middle_center);
    draw_txt(g, nx, ny, "N", C_YELLOW, MM_BG);

    g.clearClipRect();
    g.drawRect(ox - 1, oy - 1, mw + 2, mh + 2, MM_RIM);
}

// ── Dense LiDAR-Style 3D Point-Cloud Scanner ──────────────────────────────────
struct cam3d_t {
    float ch, sh, cp, sp;
    float ox_w, oy_w;
    float cx, cy_s, scale;
};

static bool proj3d(const cam3d_t &c, float wx, float wy, float wz, int *sx, int *sy, float *depth)
{
    float dx = wx - c.ox_w, dy = wy - c.oy_w;
    float fwd   =  dx * c.ch + dy * c.sh;
    float right = -dx * c.sh + dy * c.ch;
    float up    =  wz - 2.2f;
    float z_cam = fwd * c.cp - up * c.sp + 1.8f;
    if (z_cam < 0.7f) return false;
    float y_cam = up * c.cp + fwd * c.sp;
    float inv = c.scale / z_cam;
    *sx = (int)(c.cx + right * inv);
    *sy = (int)(c.cy_s - y_cam * inv);
    *depth = z_cam;
    return true;
}

static void line3d(LovyanGFX &g, const cam3d_t &cam, float x0, float y0, float z0,
                   float x1, float y1, float z1, uint16_t col)
{
    int sx0, sy0, sx1, sy1; float d0, d1;
    if (proj3d(cam, x0, y0, z0, &sx0, &sy0, &d0) && proj3d(cam, x1, y1, z1, &sx1, &sy1, &d1))
        g.drawLine(sx0, sy0, sx1, sy1, col);
}

static void draw_map_3d(LovyanGFX &g, int ox, int oy, int mw, int mh, const mm_view_model_t &m)
{
    const mm_state_t *mm = m.mm;
    g.fillRect(ox, oy, mw, mh, MM_BG);
    g.setClipRect(ox, oy, mw, mh);

    cam3d_t cam = {
        cosf(mm->heading), sinf(mm->heading),
        cosf(mm->cam_pitch), sinf(mm->cam_pitch),
        mm->pos_x, mm->pos_y,
        (float)ox + (float)mw * 0.5f, (float)oy + (float)mh * 0.45f,
        (float)mw * 0.78f
    };

    bool show_w = (mm->layers & MM_LAY_WALLS) != 0;
    bool show_d = (mm->layers & MM_LAY_DEVICES) != 0;
    bool show_m = (mm->layers & MM_LAY_MOVERS) != 0;

    // 1. Perspective floor grid ahead of player
    float ch = cam.ch, sh = cam.sh;
    for (int f = 2; f <= 12; f += 4)
        line3d(g, cam, mm->pos_x + f * ch + 6.0f * sh, mm->pos_y + f * sh - 6.0f * ch, 0,
                       mm->pos_x + f * ch - 6.0f * sh, mm->pos_y + f * sh + 6.0f * ch, 0, MM_GRID);
    for (int r = -6; r <= 6; r += 3)
        line3d(g, cam, mm->pos_x + ch - r * sh, mm->pos_y + sh + r * ch, 0,
                       mm->pos_x + 12.0f * ch - r * sh, mm->pos_y + 12.0f * sh + r * ch, 0, MM_GRID);

    // 2. DENSE LiDAR 3D POINT-CLOUD WALL CONTOURS from 32-sector perimeter!
    if (show_w) {
        float sa = mm->heading + sinf((float)m.now_ms * 0.0025f) * 0.7f;
        line3d(g, cam, mm->pos_x, mm->pos_y, 0.2f, mm->pos_x + cosf(sa) * 8.0f, mm->pos_y + sinf(sa) * 8.0f, 0.2f, 0x03E0);

        for (int s = 0; s < MM_SECTORS; s++) {
            if (mm->sec_conf[s] < 15) continue;
            int ns = (s + 1) & (MM_SECTORS - 1);
            float x0, y0, x1, y1;
            sector_world_xy(mm, s, &x0, &y0);
            bool linked = (mm->sec_conf[ns] >= 15);
            if (linked) {
                sector_world_xy(mm, ns, &x1, &y1);
                line3d(g, cam, x0, y0, 0.0f, x1, y1, 0.0f, 0x1326);
                line3d(g, cam, x0, y0, 3.0f, x1, y1, 3.0f, 0x1A9F);
            } else { x1 = x0; y1 = y0; }

            int hsteps = linked ? 4 : 1;
            for (int hs = 0; hs < hsteps; hs++) {
                float u = (float)hs / (float)hsteps;
                float wx = x0 + (x1 - x0) * u, wy = y0 + (y1 - y0) * u;
                for (int zs = 0; zs <= 4; zs++) {
                    int sx, sy; float d;
                    if (!proj3d(cam, wx, wy, (float)zs * 0.72f, &sx, &sy, &d)) continue;
                    float df = 1.0f - (d - 2.0f) / 14.0f;
                    uint16_t col = mix565(MM_WALL_F, MM_WALL, df < 0.2f ? 0.2f : df > 1.0f ? 1.0f : df);
                    if (zs == 0 || zs == 4) col = mix565(col, 0xFFFF, 0.30f);
                    g.fillRect(sx, sy, d < 7.5f ? 2 : 1, d < 7.5f ? 2 : 1, col);
                }
            }
        }

        for (int y = 0; y < MM_GRID_H; y++)
            for (int x = 0; x < MM_GRID_W; x++) {
                const mm_cell_t *c = &mm->grid[y][x];
                if (!mm_cell_is_wall(c)) continue;
                uint16_t base = (c->flags & MM_CELL_MANUAL_WALL) ? MM_MWALL : MM_WALL;
                for (int zs = 0; zs < 4; zs++) {
                    int sx, sy; float d;
                    if (proj3d(cam, (float)x, (float)y, 0.4f + (float)zs * 0.75f, &sx, &sy, &d))
                        g.fillRect(sx, sy, d < 7.0f ? 2 : 1, 2, base);
                }
            }
    }

    // 3. Radio nodes (APs / LAN devices) with vertical stem to floor
    static const uint16_t ncol[4] = { MM_ROUTER, MM_ROUTER, MM_STA, MM_FARO };
    if (show_d) for (int i = 0; i < mm->n_nodes; i++) {
        const mm_node_t *nd = &mm->nodes[i];
        int sx, sy; float d;
        if (!proj3d(cam, nd->est_x, nd->est_y, nd->est_z, &sx, &sy, &d)) continue;
        uint16_t nc = ncol[nd->kind & 3];
        line3d(g, cam, nd->est_x, nd->est_y, 0.0f, nd->est_x, nd->est_y, nd->est_z, mix565(MM_BG, nc, 0.4f));
        g.fillCircle(sx, sy, 2, nc);
    }

    // 4. Verified moving targets: glowing 3D point cluster + floor trail + label
    int pulse = (int)((m.now_ms / 180) % 3);
    g.setTextDatum(textdatum_t::bottom_center);
    g.setFont(&fonts::Font0);
    if (show_m) for (int i = 0; i < MM_MAX_TARGETS; i++) {
        const mm_target_t *t = &mm->targets[i];
        if (!t->active) continue;
        uint16_t bcol = (t->kind == MM_TGT_PRESENCE) ? MM_HOT : MM_WARM;
        float lx = t->x, ly = t->y;
        for (int k = 0; k < t->trail_n; k++) {
            line3d(g, cam, lx, ly, 0.1f, t->trail_x[k], t->trail_y[k], 0.1f,
                   mix565(MM_BG, bcol, 1.0f - (float)(k + 1) / (MM_TRAIL_LEN + 1)));
            lx = t->trail_x[k]; ly = t->trail_y[k];
        }
        // Dense vertical point cluster for moving human/device
        for (int zs = 0; zs < 4; zs++) {
            int sx, sy; float d;
            if (proj3d(cam, t->x, t->y, 0.5f + (float)zs * 0.7f, &sx, &sy, &d))
                g.fillCircle(sx, sy, zs == 2 ? 3 : 2, bcol);
        }
        int sx, sy; float d;
        if (proj3d(cam, t->x, t->y, 3.4f, &sx, &sy, &d)) {
            g.drawCircle(sx, sy + 6, 4 + pulse, bcol);
            if (t->tag[0]) draw_txt(g, sx, sy, t->tag, bcol, MM_BG);
        }
    }

    // 5. Top-left 3D compass readout
    char hdr[18];
    snprintf(hdr, sizeof hdr, "LIDAR %03d%c", heading_deg(mm->heading), m.gyro_ok ? 'G' : ' ');
    g.setTextDatum(textdatum_t::top_left);
    draw_txt(g, ox + 3, oy + 2, hdr, MM_3D_C, MM_BG);

    g.clearClipRect();
    g.drawRect(ox - 1, oy - 1, mw + 2, mh + 2, MM_RIM);
}

// ── Legend & Shared HUD ───────────────────────────────────────────────────────
static void draw_legend_overlay(LovyanGFX &g, int x, int y, int w, int h)
{
    g.fillRect(x, y, w, h, MM_PANEL);
    g.drawRect(x, y, w, h, MM_WALL);
    g.setTextDatum(textdatum_t::top_left);
    g.setFont(&fonts::Font0);
    draw_txt(g, x + 6, y + 4, "MINIMAP LEGEND (H close)", MM_WALL, MM_PANEL);
    g.drawFastHLine(x + 4, y + 14, w - 8, MM_RIM);
    static const uint16_t sw[5] = { MM_WALL, MM_ROUTER, MM_STA, MM_HOT, MM_WARM };
    static const char *lbl[5] = { "Wall/Contour", "Wi-Fi AP", "LAN Device", "Human (CSI)", "Moving Dev" };
    int ry = y + 18;
    for (int i = 0; i < 5; i++) {
        g.fillRect(x + 6, ry + 1, 6, 6, sw[i]);
        draw_txt(g, x + 16, ry, lbl[i], 0xDEFB, MM_PANEL);
        ry += 11;
    }
    draw_txt(g, x + 6, ry + 2, "V:2D/3D F:Filter M:Mode", C_YELLOW, MM_PANEL);
    draw_txt(g, x + 6, ry + 12, "Gyro/Arr:Turn S:Save", 0x9CF3, MM_PANEL);
}

static void draw_legend_rows(LovyanGFX &g, int x, int y, int step, const mm_view_model_t &m)
{
    static const uint16_t lcol[4] = { MM_WALL, MM_ROUTER, MM_STA, MM_HOT };
    static const uint8_t  lbit[4] = { MM_LAY_WALLS, MM_LAY_DEVICES, MM_LAY_WALLS, MM_LAY_MOVERS };
    static const char *const lfmt[4] = { "Wall:%d", "Node:%d", "Sec:%d", "Move:%d" };
    int cnts[4] = { mm_wall_count(m.mm), m.mm->n_nodes, mm_sector_count(m.mm), mm_active_targets(m.mm) };
    char buf[18];
    for (int i = 0; i < 4; i++) {
        bool on = (m.mm->layers & lbit[i]) != 0;
        g.fillRect(x, y + 1, 5, 5, on ? lcol[i] : MM_RIM);
        snprintf(buf, sizeof buf, lfmt[i], cnts[i]);
        draw_txt(g, x + 8, y, buf, on ? 0xDEFB : 0x528A, MM_PANEL);
        y += step;
    }
}

void mm_draw_compact(LovyanGFX &g, int top, int h, const mm_view_model_t &m)
{
    g.fillRect(0, top, 240, h, MM_BG);
    if (!m.mm) return;
    if (m.mm->show_legend) { draw_legend_overlay(g, 4, top + 2, 232, h - 4); return; }

    int mw = 144, mh = h - 4;
    if (m.mm->view == MM_VIEW_3D) draw_map_3d(g, 2, top + 2, mw, mh, m);
    else draw_map_2d(g, 2, top + 2, mw, mh, m);

    int rx = 150, rw = 88;
    g.fillRect(rx - 2, top, rw + 4, h, MM_PANEL);
    g.drawFastVLine(rx - 2, top, h, MM_RIM);

    draw_badge(g, rx + 1, top + 2, 26, 13, m.mm->view == MM_VIEW_3D ? "3D" : "2D",
               m.mm->view == MM_VIEW_3D ? MM_3D_C : MM_WALL);
    draw_badge(g, rx + 30, top + 2, 38, 13, mode_short(m.mm->mode), mode_col(m.mm->mode));
    draw_badge(g, rx + 71, top + 2, 15, 13, m.gyro_ok ? "G" : "-", m.gyro_ok ? C_GREEN : MM_RIM);

    g.setTextDatum(textdatum_t::top_left);
    g.setFont(&fonts::Font0);
    char buf[22];
    int y = top + 18;

    if (m.saved_flash) draw_txt(g, rx + 2, y, "SAVED!", C_GREEN, MM_PANEL);
    else if (m.scanning) draw_txt(g, rx + 2, y, "SCANNING..", MM_WALL, MM_PANEL);
    else if (is_live_calib(m)) {
        snprintf(buf, sizeof buf, "CAL %d%%", (int)(pd_calib_progress(m.pd, m.now_ms) * 100.0f));
        draw_txt(g, rx + 2, y, buf, C_YELLOW, MM_PANEL);
    } else if (is_live_present(m)) draw_txt(g, rx + 2, y, "HUMAN!", MM_HOT, MM_PANEL);
    else { snprintf(buf, sizeof buf, "HDG %03d", heading_deg(m.mm->heading)); draw_txt(g, rx + 2, y, buf, C_GREEN, MM_PANEL); }
    y += 10;

    float sh = combined_shown(m);
    if (m.mic_ok && (float)m.mm->mic_level / 150.0f > sh) sh = (float)m.mm->mic_level / 150.0f;
    g.drawRect(rx + 2, y, rw - 5, 6, MM_RIM);
    int fl = (int)(sh * (rw - 7));
    if (fl > rw - 7) fl = rw - 7;
    if (fl > 0) g.fillRect(rx + 3, y + 1, fl, 4, is_live_present(m) ? MM_HOT : C_GREEN);
    y += 10;

    draw_legend_rows(g, rx + 2, y, 10, m);
    snprintf(buf, sizeof buf, "F:%s H:Leg", mm_filter_name(m.mm));
    draw_txt(g, rx + 2, top + h - 9, buf, 0x9CF3, MM_PANEL);
}

void mm_draw_guide(LovyanGFX &g, int top, int h, const mm_view_model_t &m)
{
    g.fillRect(0, top, 240, h, MM_PANEL);
    if (m.mm) draw_legend_overlay(g, 4, top + 2, 232, h - 4);
}

void mm_draw_large(LovyanGFX &g, int oy, const mm_view_model_t &m)
{
    g.fillRect(0, -oy, 320, 240, MM_BG);
    if (!m.mm) return;

    g.fillRect(0, -oy, 320, 32, MM_PANEL);
    g.drawFastHLine(0, 32 - oy, 320, MM_RIM);
    g.setTextDatum(textdatum_t::middle_left);
    g.setFont(&fonts::Font2);
    draw_txt(g, 10, 16 - oy, "< Minimap", 0xFFFF, MM_PANEL);

    draw_badge(g, MM_LG_VIEW_X, MM_LG_VIEW_Y - oy, MM_LG_VIEW_W, MM_LG_VIEW_H,
               m.mm->view == MM_VIEW_3D ? "3D" : "2D", m.mm->view == MM_VIEW_3D ? MM_3D_C : MM_WALL);
    draw_badge(g, MM_LG_MODE_X, MM_LG_MODE_Y - oy, MM_LG_MODE_W, MM_LG_MODE_H,
               mode_short(m.mm->mode), mode_col(m.mm->mode));

    if (m.mm->show_legend) draw_legend_overlay(g, MM_LG_MAP_X, MM_LG_MAP_Y - oy, MM_LG_MAP_W, MM_LG_MAP_H);
    else if (m.mm->view == MM_VIEW_3D) draw_map_3d(g, MM_LG_MAP_X, MM_LG_MAP_Y - oy, MM_LG_MAP_W, MM_LG_MAP_H, m);
    else draw_map_2d(g, MM_LG_MAP_X, MM_LG_MAP_Y - oy, MM_LG_MAP_W, MM_LG_MAP_H, m);

    int rx = 228, ry = 36 - oy;
    g.fillRoundRect(rx, ry, 86, 148, 4, MM_PANEL);
    g.drawRoundRect(rx, ry, 86, 148, 4, MM_RIM);
    g.setTextDatum(textdatum_t::top_left);
    g.setFont(&fonts::Font0);
    char buf[20];
    snprintf(buf, sizeof buf, "HDG %03d%c", heading_deg(m.mm->heading), m.gyro_ok ? 'G' : ' ');
    draw_txt(g, rx + 5, ry + 6, buf, C_GREEN, MM_PANEL);
    draw_legend_rows(g, rx + 5, ry + 20, 13, m);
    snprintf(buf, sizeof buf, "CSI:%d", m.csi_rate);
    draw_txt(g, rx + 5, ry + 74, buf, 0x9CF3, MM_PANEL);

    const char *blbl[4] = { m.mm->view == MM_VIEW_3D ? "-> 2D" : "-> 3D", mm_filter_name(m.mm), "LEGEND", "RESET" };
    uint16_t bacc[4] = { MM_3D_C, MM_WALL, MM_ROUTER, C_YELLOW };
    for (int i = 0; i < 4; i++) {
        int bx = MM_LG_BTN_X(i), by = MM_LG_BTN_Y - oy;
        g.fillRoundRect(bx, by, MM_LG_BTN_W, MM_LG_BTN_H, 5, MM_PANEL);
        g.drawRoundRect(bx, by, MM_LG_BTN_W, MM_LG_BTN_H, 5, bacc[i]);
        g.setTextDatum(textdatum_t::middle_center);
        draw_txt(g, bx + MM_LG_BTN_W / 2, by + MM_LG_BTN_H / 2, blbl[i], 0xFFFF, MM_PANEL);
    }
}
