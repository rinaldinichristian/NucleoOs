// minimap_view.cpp — see minimap_view.h.
#include "minimap_view.h"
#include "launcher_theme.h"
#include <math.h>
#include <stdio.h>
#include <string.h>

static const uint16_t MM_BG     = 0x0841;
static const uint16_t MM_PANEL  = 0x10A2;
static const uint16_t MM_GRID   = 0x1A85;
static const uint16_t MM_RIM    = 0x2C48;
static const uint16_t MM_FREE   = 0x0B24;
static const uint16_t MM_VISIT  = 0x1446;
static const uint16_t MM_WALL   = 0x07FF;   // bright cyan wall
static const uint16_t MM_OBS    = 0x254A;   // dim teal obstacle/clutter
static const uint16_t MM_MWALL  = 0xFFE0;   // yellow manual wall
static const uint16_t MM_HOT    = 0xF9E4;   // red moving human presence
static const uint16_t MM_WARM   = 0xFD00;   // amber moving device
static const uint16_t MM_ROUTER = 0x5DDF;   // blue router/AP
static const uint16_t MM_STA    = 0x37EA;   // green LAN/Wi-Fi device
static const uint16_t MM_FARO   = 0xFEA0;   // gold Faro beacon
static const uint16_t MM_YOU    = 0xFFFF;   // white player
static const uint16_t MM_FOV    = 0x24AA;   // forward view wedge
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

// ── Head-Up 2D Videogame Radar (what is in front of you is ALWAYS UP!) ────────
static void world_to_2d(const mm_state_t *mm, float wx, float wy, int cx, int cy, float scale, int *sx, int *sy)
{
    float dx = wx - mm->pos_x, dy = wy - mm->pos_y;
    float ch = cosf(mm->heading), sh = sinf(mm->heading);
    // Forward = along heading -> UP (-sy); Right = heading + 90 deg -> RIGHT (+sx)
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
    float scale = (float)mh / 15.0f;   // ~7.5 cells forward/back visible
    int cell_px = (int)scale;
    if (cell_px < 4) cell_px = 4;

    // 1. Radar range rings (2 m, 4 m, 6 m) & forward FOV wedge
    for (int r = 1; r <= 3; r++) g.drawCircle(cx, cy, (int)(r * 4.0f * scale * 0.5f), MM_GRID);
    int cone_l = (int)(5.5f * scale);
    g.drawLine(cx, cy, cx - cone_l / 2, cy - cone_l, MM_FOV);
    g.drawLine(cx, cy, cx + cone_l / 2, cy - cone_l, MM_FOV);

    // 2. Rotated occupancy cells (open floor, obstacles, walls, live presence heat)
    bool show_w = (mm->layers & MM_LAY_WALLS) != 0;
    bool show_d = (mm->layers & MM_LAY_DEVICES) != 0;
    bool show_m = (mm->layers & MM_LAY_MOVERS) != 0;
    for (int y = 0; y < MM_GRID_H; y++) {
        for (int x = 0; x < MM_GRID_W; x++) {
            const mm_cell_t *c = &mm->grid[y][x];
            uint16_t col = MM_BG;
            if (show_w) {
                if (c->flags & MM_CELL_MANUAL_WALL) col = MM_MWALL;
                else if (mm_cell_is_wall(c)) col = mix565(MM_OBS, MM_WALL, (float)(c->wall_conf - MM_WALL_THRESH) / 140.0f + 0.45f);
                else if (c->wall_conf >= 30 && !(c->flags & MM_CELL_VISITED)) col = MM_OBS;
                else if (c->flags & MM_CELL_VISITED) col = MM_VISIT;
                else if (c->free_conf >= 40) col = MM_FREE;
            }
            if (show_m && mm->mode != MM_MODE_SCAN && c->heat > 22) {
                float h = (float)c->heat / 255.0f;
                col = h > 0.55f ? mix565(MM_WARM, MM_HOT, (h - 0.55f) / 0.45f) : mix565(col, MM_WARM, h / 0.55f);
            }
            if (col == MM_BG) continue;
            int sx, sy;
            world_to_2d(mm, (float)x, (float)y, cx, cy, scale, &sx, &sy);
            g.fillRect(sx - cell_px / 2, sy - cell_px / 2, cell_px, cell_px, col);
        }
    }

    // 3. Acoustic sonar ripple
    if (show_m && m.mic_ok && mm->mic_level >= 28) {
        int rad = 6 + (int)(((m.now_ms / 80) % 14) * 2);
        g.drawCircle(cx, cy, rad, MM_WALL);
    }

    // 4. Radio nodes (router, APs, LAN/Wi-Fi STAs, Faro)
    static const uint16_t ncol[4] = { MM_ROUTER, MM_ROUTER, MM_STA, MM_FARO };
    if (show_d) for (int i = 0; i < mm->n_nodes; i++) {
        const mm_node_t *nd = &mm->nodes[i];
        int sx, sy;
        world_to_2d(mm, nd->est_x, nd->est_y, cx, cy, scale, &sx, &sy);
        uint16_t nc = (nd->kind == MM_NODE_STA && nd->moving) ? MM_WARM : ncol[nd->kind & 3];
        bool big = (nd->kind == MM_NODE_ROUTER || nd->kind == MM_NODE_FARO);
        g.fillCircle(sx, sy, big ? 3 : 2, nc);
        if (big) g.drawCircle(sx, sy, 5, nc);
    }

    // 5. Moving videogame targets with trails + identification tags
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

    // 6. Player chevron at center ALWAYS pointing UP (ahead!)
    g.fillTriangle(cx, cy - 5, cx - 4, cy + 4, cx + 4, cy + 4, MM_YOU);

    // 7. North compass marker rotating on radar rim
    int nx, ny;
    world_to_2d(mm, mm->pos_x, mm->pos_y - 7.0f, cx, cy, scale, &nx, &ny);
    if (nx < ox + 6) nx = ox + 6;
    if (nx > ox + mw - 7) nx = ox + mw - 7;
    if (ny < oy + 6) ny = oy + 6;
    if (ny > oy + mh - 7) ny = oy + mh - 7;
    g.setTextDatum(textdatum_t::middle_center);
    draw_txt(g, nx, ny, "N", C_YELLOW, MM_BG);

    g.clearClipRect();
    g.drawRect(ox - 1, oy - 1, mw + 2, mh + 2, MM_RIM);
}

// ── Forward-Looking Right-Side-Up 3D Point-Cloud Scanner ──────────────────────
// Eye sits at (pos_x, pos_y, eye_z=2.6) looking FORWARD along mm->heading with downward pitch.
// Floor is at BOTTOM, horizon is near TOP, walls rise UPWARD from floor toward ceiling!
struct cam3d_t {
    float ch, sh, cp, sp;
    float ox_w, oy_w;
    float cx, cy_s, scale;
};

static bool proj3d(const cam3d_t &c, float wx, float wy, float wz, int *sx, int *sy, float *depth)
{
    float dx = wx - c.ox_w, dy = wy - c.oy_w;
    float fwd   =  dx * c.ch + dy * c.sh;   // + = in front of player
    float right = -dx * c.sh + dy * c.ch;   // + = right of player
    float up    =  wz - 2.6f;               // + = above eye, - = floor below eye

    // Downward pitch moves floor points UP toward horizon while keeping +Z rising UP on screen!
    float z_cam = fwd * c.cp - up * c.sp + 2.2f;
    if (z_cam < 0.8f) return false;
    float y_cam = up * c.cp + fwd * c.sp;

    float inv = c.scale / z_cam;
    *sx = (int)(c.cx + right * inv);
    *sy = (int)(c.cy_s - y_cam * inv);      // MINUS because screen Y grows downward!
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
        (float)ox + (float)mw * 0.5f, (float)oy + (float)mh * 0.44f,
        (float)mw * 0.72f
    };

    // 1. Subtle horizon bar
    int hy = oy + (int)((float)mh * (0.44f - mm->cam_pitch * 0.35f));
    if (hy > oy + 8 && hy < oy + mh - 12) g.drawFastHLine(ox, hy, mw, 0x1143);

    // 2. Forward 3D floor grid (directly in front of you: 2..10 cells ahead, -6..+6 wide)
    float ch = cam.ch, sh = cam.sh;
    for (int f = 2; f <= 10; f += 4)
        line3d(g, cam, mm->pos_x + f * ch + 6.0f * sh, mm->pos_y + f * sh - 6.0f * ch, 0,
                       mm->pos_x + f * ch - 6.0f * sh, mm->pos_y + f * sh + 6.0f * ch, 0, MM_GRID);
    for (int r = -6; r <= 6; r += 3)
        line3d(g, cam, mm->pos_x + ch - r * sh, mm->pos_y + sh + r * ch, 0,
                       mm->pos_x + 10.0f * ch - r * sh, mm->pos_y + 10.0f * sh + r * ch, 0, MM_GRID);

    // 3. Render 3D point cloud (filtered by mm->layers)
    static const uint16_t kcol[6] = { MM_VISIT, MM_WALL, MM_OBS, MM_ROUTER, MM_STA, MM_HOT };
    static const uint8_t  klay[6] = { MM_LAY_WALLS, MM_LAY_WALLS, MM_LAY_WALLS, MM_LAY_DEVICES, MM_LAY_DEVICES, MM_LAY_MOVERS };
    int pulse = (int)((m.now_ms / 180) % 3);

    for (int pass = 0; pass < 3; pass++) {
        for (int i = 0; i < mm->n_points; i++) {
            const mm_point_t *pt = &mm->points[i];
            if (pt->kind < 6 && !(mm->layers & klay[pt->kind])) continue;
            int bucket = (pt->kind == MM_PT_FLOOR) ? 0
                       : (pt->kind == MM_PT_WALL || pt->kind == MM_PT_OBSTACLE) ? 1 : 2;
            if (bucket != pass) continue;

            float wx = (float)pt->x_q / 16.0f, wy = (float)pt->y_q / 16.0f, wz = (float)pt->z_q / 16.0f;
            int sx, sy; float depth;
            if (!proj3d(cam, wx, wy, wz, &sx, &sy, &depth)) continue;
            if (sx < ox || sx >= ox + mw || sy < oy || sy >= oy + mh) continue;

            float df = 1.0f - (depth - 2.0f) / 14.0f;
            if (df < 0.28f) df = 0.28f;
            if (df > 1.0f) df = 1.0f;
            uint16_t base = pt->kind < 6 ? kcol[pt->kind] : MM_FREE;
            uint16_t col = mix565(MM_BG, base, df);

            if (pt->kind == MM_PT_WALL) {
                // Draw crisp vertical wall point + faint pillar stem to floor
                if (wz > 2.8f) line3d(g, cam, wx, wy, 0.0f, wx, wy, wz, mix565(MM_BG, MM_WALL, df * 0.45f));
                int sz = depth < 7.0f ? 3 : 2;
                g.fillRect(sx - sz / 2, sy - sz / 2, sz, sz, col);
            } else if (pt->kind >= MM_PT_AP) {
                line3d(g, cam, wx, wy, 0.0f, wx, wy, wz, mix565(MM_BG, base, 0.38f));
                int r = (pt->kind == MM_PT_PRESENCE) ? 3 : 2;
                g.fillCircle(sx, sy, r, col);
                if (pt->kind == MM_PT_PRESENCE) g.drawCircle(sx, sy, r + 2 + pulse, MM_HOT);
            } else {
                g.fillRect(sx, sy, depth < 7.0f ? 2 : 1, 1, col);
            }
        }
    }

    // 4. 3D moving target labels & floor trails
    g.setTextDatum(textdatum_t::bottom_center);
    g.setFont(&fonts::Font0);
    if (mm->layers & MM_LAY_MOVERS) for (int i = 0; i < MM_MAX_TARGETS; i++) {
        const mm_target_t *t = &mm->targets[i];
        if (!t->active) continue;
        uint16_t bcol = (t->kind == MM_TGT_PRESENCE) ? MM_HOT : MM_WARM;
        float lx = t->x, ly = t->y;
        for (int k = 0; k < t->trail_n; k++) {
            line3d(g, cam, lx, ly, 0.1f, t->trail_x[k], t->trail_y[k], 0.1f,
                   mix565(MM_BG, bcol, 1.0f - (float)(k + 1) / (MM_TRAIL_LEN + 1)));
            lx = t->trail_x[k]; ly = t->trail_y[k];
        }
        int sx, sy; float d;
        if (proj3d(cam, t->x, t->y, t->z + 0.8f, &sx, &sy, &d) && t->tag[0])
            draw_txt(g, sx, sy, t->tag, bcol, MM_BG);
    }

    // 5. Top-left 3D compass readout
    char hdr[20];
    snprintf(hdr, sizeof hdr, "3D %03d%c", heading_deg(mm->heading), m.gyro_ok ? 'G' : ' ');
    g.setTextDatum(textdatum_t::top_left);
    draw_txt(g, ox + 3, oy + 2, hdr, MM_3D_C, MM_BG);

    g.clearClipRect();
    g.drawRect(ox - 1, oy - 1, mw + 2, mh + 2, MM_RIM);
}

// ── Full Legend / Help Overlay (toggled with H / ?) ───────────────────────────
static void draw_legend_overlay(LovyanGFX &g, int x, int y, int w, int h)
{
    g.fillRect(x, y, w, h, MM_PANEL);
    g.drawRect(x, y, w, h, MM_WALL);
    g.setTextDatum(textdatum_t::top_left);
    g.setFont(&fonts::Font0);
    draw_txt(g, x + 6, y + 4, "MINIMAP LEGEND (H to close)", MM_WALL, MM_PANEL);
    g.drawFastHLine(x + 4, y + 14, w - 8, MM_RIM);

    static const uint16_t sw[5] = { MM_WALL, MM_ROUTER, MM_STA, MM_HOT, MM_WARM };
    static const char *lbl[5] = {
        "Wall/Obstacle", "Wi-Fi AP", "LAN Device", "Human (CSI)", "Moving Dev"
    };
    int ry = y + 18;
    for (int i = 0; i < 5; i++) {
        g.fillRect(x + 6, ry + 1, 6, 6, sw[i]);
        draw_txt(g, x + 16, ry, lbl[i], 0xDEFB, MM_PANEL);
        ry += 11;
    }
    draw_txt(g, x + 6, ry + 2, "V:2D/3D F:Filter M:Mode", C_YELLOW, MM_PANEL);
    draw_txt(g, x + 6, ry + 12, "Gyro:Turn X:Wall S:Save", 0x9CF3, MM_PANEL);
}

static void draw_legend_rows(LovyanGFX &g, int x, int y, int step, const mm_view_model_t &m)
{
    static const uint16_t lcol[4] = { MM_WALL, MM_ROUTER, MM_STA, MM_HOT };
    static const uint8_t  lbit[4] = { MM_LAY_WALLS, MM_LAY_DEVICES, MM_LAY_ALL, MM_LAY_MOVERS };
    static const char *const lfmt[4] = { "Wall:%d", "Node:%d", "Pts:%d", "Move:%d" };
    int cnts[4] = { mm_wall_count(m.mm), m.mm->n_nodes, m.mm->n_points, mm_active_targets(m.mm) };
    char buf[18];
    for (int i = 0; i < 4; i++) {
        bool on = (m.mm->layers & lbit[i]) != 0;
        g.fillRect(x, y + 1, 5, 5, on ? lcol[i] : MM_RIM);
        snprintf(buf, sizeof buf, lfmt[i], cnts[i]);
        draw_txt(g, x + 8, y, buf, on ? 0xDEFB : 0x528A, MM_PANEL);
        y += step;
    }
}

// ── Compact 240x135 View (Cardputer screen) ───────────────────────────────────
void mm_draw_compact(LovyanGFX &g, int top, int h, const mm_view_model_t &m)
{
    g.fillRect(0, top, 240, h, MM_BG);
    if (!m.mm) return;

    if (m.mm->show_legend) {
        draw_legend_overlay(g, 4, top + 2, 232, h - 4);
        return;
    }

    // Left viewport: 146 x (h-2)
    int mw = 144, mh = h - 4;
    if (m.mm->view == MM_VIEW_3D) draw_map_3d(g, 2, top + 2, mw, mh, m);
    else draw_map_2d(g, 2, top + 2, mw, mh, m);

    // Right HUD + always-visible micro-legend (x = 150..238)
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

    // Status line
    if (m.saved_flash) draw_txt(g, rx + 2, y, "SAVED!", C_GREEN, MM_PANEL);
    else if (m.scanning) draw_txt(g, rx + 2, y, "SCANNING..", MM_WALL, MM_PANEL);
    else if (is_live_calib(m)) {
        snprintf(buf, sizeof buf, "CAL %d%%", (int)(pd_calib_progress(m.pd, m.now_ms) * 100.0f));
        draw_txt(g, rx + 2, y, buf, C_YELLOW, MM_PANEL);
    } else if (is_live_present(m)) {
        draw_txt(g, rx + 2, y, "HUMAN!", MM_HOT, MM_PANEL);
    } else {
        snprintf(buf, sizeof buf, "HDG %03d", heading_deg(m.mm->heading));
        draw_txt(g, rx + 2, y, buf, C_GREEN, MM_PANEL);
    }
    y += 10;

    // Motion bar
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
    if (!m.mm) return;
    draw_legend_overlay(g, 4, top + 2, 232, h - 4);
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

    if (m.mm->show_legend) {
        draw_legend_overlay(g, MM_LG_MAP_X, MM_LG_MAP_Y - oy, MM_LG_MAP_W, MM_LG_MAP_H);
    } else if (m.mm->view == MM_VIEW_3D) {
        draw_map_3d(g, MM_LG_MAP_X, MM_LG_MAP_Y - oy, MM_LG_MAP_W, MM_LG_MAP_H, m);
    } else {
        draw_map_2d(g, MM_LG_MAP_X, MM_LG_MAP_Y - oy, MM_LG_MAP_W, MM_LG_MAP_H, m);
    }

    int rx = 228, ry = 36 - oy;
    g.fillRoundRect(rx, ry, 86, 148, 4, MM_PANEL);
    g.drawRoundRect(rx, ry, 86, 148, 4, MM_RIM);
    g.setTextDatum(textdatum_t::top_left);
    g.setFont(&fonts::Font0);
    char buf[20];
    int ty = ry + 6;
    snprintf(buf, sizeof buf, "HDG %03d%c", heading_deg(m.mm->heading), m.gyro_ok ? 'G' : ' ');
    draw_txt(g, rx + 5, ty, buf, C_GREEN, MM_PANEL);
    draw_legend_rows(g, rx + 5, ty + 14, 13, m);
    snprintf(buf, sizeof buf, "CSI:%d", m.csi_rate);
    draw_txt(g, rx + 5, ty + 68, buf, 0x9CF3, MM_PANEL);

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
