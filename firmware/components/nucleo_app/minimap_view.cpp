// minimap_view.cpp — see minimap_view.h.
#include "minimap_view.h"
#include "launcher_theme.h"
#include <math.h>
#include <stdio.h>
#include <string.h>
extern "C" {
#include "nucleo_i18n.h"
}

// Tactical videogame radar palette
static const uint16_t MM_BG      = 0x0841;
static const uint16_t MM_PANEL   = 0x10A2;
static const uint16_t MM_GRID    = 0x1A85;
static const uint16_t MM_RIM     = 0x2C48;
static const uint16_t MM_FREE    = 0x0B24;
static const uint16_t MM_VISIT   = 0x1446;
static const uint16_t MM_WALL    = 0x5FEB;   // phosphor cyan-green wall
static const uint16_t MM_OBS     = 0x2D8A;   // lower clutter / furniture
static const uint16_t MM_MWALL   = 0xFFE0;   // manual wall (yellow)
static const uint16_t MM_HOT     = 0xF9E4;   // human presence (crimson)
static const uint16_t MM_WARM    = 0xFD00;   // warm motion / moving device (amber)
static const uint16_t MM_ROUTER  = 0x5DDF;   // associated router (bright blue)
static const uint16_t MM_AP      = 0x3C9F;   // nearby hotspot
static const uint16_t MM_STA     = 0x37EA;   // overheard Wi-Fi / LAN device (mint)
static const uint16_t MM_FARO    = 0xFEA0;   // Faro beacon (gold)
static const uint16_t MM_YOU     = 0xFFFF;   // player avatar
static const uint16_t MM_FOV     = 0x1D8A;   // player view cone
static const uint16_t MM_AUTO_C  = 0x5FEB;
static const uint16_t MM_SCAN_C  = 0x07FF;
static const uint16_t MM_LIVE_C  = 0xF9E4;
static const uint16_t MM_3D_C    = 0xB39F;   // purple-cyan 3D badge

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

static bool is_live_present(const mm_view_model_t &m)
{
    bool a = m.pd && m.pd->phase == PD_RUN && m.pd->present;
    bool b = m.faro && m.faro->phase == PD_RUN && m.faro->present;
    return a || b;
}

static bool is_live_calib(const mm_view_model_t &m)
{
    return m.mm && m.mm->mode != MM_MODE_SCAN && m.status == MM_ST_OK &&
           m.pd && m.pd->phase == PD_CALIB && !(m.faro && m.faro->phase == PD_RUN);
}

static float combined_shown(const mm_view_model_t &m)
{
    float a = m.pd ? m.pd->shown : 0.0f;
    float b = m.faro ? m.faro->shown : 0.0f;
    return b > a ? b : a;
}

static const char *mode_short(mm_mode_t mode)
{
    return mode == MM_MODE_AUTO ? "AUTO" : mode == MM_MODE_SCAN ? "SCAN" : "LIVE";
}

static uint16_t mode_col(mm_mode_t mode)
{
    return mode == MM_MODE_AUTO ? MM_AUTO_C : mode == MM_MODE_SCAN ? MM_SCAN_C : MM_LIVE_C;
}

// ── 2D Videogame Tactical Minimap ─────────────────────────────────────────────
static void draw_map_2d(LovyanGFX &g, int ox, int oy, int cs, const mm_view_model_t &m)
{
    const mm_state_t *mm = m.mm;
    int mw = MM_GRID_W * cs, mh = MM_GRID_H * cs;
    g.fillRect(ox, oy, mw, mh, MM_BG);

    // 1. Occupancy / wall / heat cells
    for (int y = 0; y < MM_GRID_H; y++) {
        for (int x = 0; x < MM_GRID_W; x++) {
            const mm_cell_t *c = &mm->grid[y][x];
            int px = ox + x * cs, py = oy + y * cs;
            uint16_t col = MM_BG;

            if (c->flags & MM_CELL_MANUAL_WALL) {
                col = MM_MWALL;
            } else if (mm_cell_is_wall(c)) {
                float k = (float)(c->wall_conf - MM_WALL_THRESH) / (255.0f - MM_WALL_THRESH);
                col = mix565(MM_RIM, MM_WALL, 0.45f + 0.55f * k);
            } else if (c->flags & MM_CELL_VISITED) {
                col = MM_VISIT;
            } else if (c->free_conf >= 30) {
                col = mix565(MM_BG, MM_FREE, (float)c->free_conf / 255.0f);
            } else if (c->wall_conf >= 45) {
                col = mix565(MM_BG, MM_OBS, (float)c->wall_conf / 120.0f);
            }

            if (mm->mode != MM_MODE_SCAN && c->heat > 16) {
                float h = (float)c->heat / 255.0f;
                col = h > 0.55f ? mix565(MM_WARM, MM_HOT, (h - 0.55f) / 0.45f)
                                : mix565(col, MM_WARM, h / 0.55f);
            }

            if (col != MM_BG) {
                g.fillRect(px, py, cs, cs, col);
            } else if ((x % 2 == 0) && (y % 2 == 0)) {
                g.drawPixel(px + cs / 2, py + cs / 2, MM_GRID);
            }
        }
    }

    // 2. Subtle videogame radar range rings around player
    int ux = ox + (int)(mm->pos_x * cs) + cs / 2;
    int uy = oy + (int)(mm->pos_y * cs) + cs / 2;
    g.setClipRect(ox, oy, mw, mh);
    g.drawCircle(ux, uy, cs * 3, MM_GRID);
    g.drawCircle(ux, uy, cs * 6, MM_GRID);

    // 3. Player FOV cone (heading wedge)
    float cone_r = cs * 3.4f;
    for (int s = -1; s <= 1; s += 2) {
        float a = mm->heading + (float)s * 0.42f;
        g.drawLine(ux, uy, ux + (int)(cosf(a) * cone_r), uy + (int)(sinf(a) * cone_r), MM_FOV);
    }

    // 4. Acoustic sonar ripple when microphone picks up ambient sound
    if (m.mic_ok && mm->mic_level >= 28) {
        int rad = cs + (int)(((m.now_ms / 80) % 16) * (cs * 0.25f));
        g.drawCircle(ux, uy, rad, MM_SCAN_C);
    }

    // 5. All discovered radio nodes (router, APs, LAN/Wi-Fi STAs, Faro)
    static const uint16_t ncol[4] = { MM_AP, MM_ROUTER, MM_STA, MM_FARO };
    for (int i = 0; i < mm->n_nodes; i++) {
        const mm_node_t *nd = &mm->nodes[i];
        int ax = ox + (int)(nd->est_x * cs) + cs / 2;
        int ay = oy + (int)(nd->est_y * cs) + cs / 2;
        uint16_t nc = (nd->kind == MM_NODE_STA && nd->moving) ? MM_WARM : ncol[nd->kind & 3];
        bool big = (nd->kind == MM_NODE_ROUTER || nd->kind == MM_NODE_FARO);
        int r = big ? (cs >= 8 ? 4 : 3) : 2;
        g.fillCircle(ax, ay, r, nc);
        if (big) g.drawCircle(ax, ay, r + 2, nc);
    }

    // 6. Videogame moving targets with motion trails + pulsing radar blips
    int pulse = (int)((m.now_ms / 180) % 3);
    for (int i = 0; i < MM_MAX_TARGETS; i++) {
        const mm_target_t *t = &mm->targets[i];
        if (!t->active) continue;
        uint16_t bcol = (t->kind == MM_TGT_PRESENCE) ? MM_HOT : MM_WARM;
        int tx = ox + (int)(t->x * cs) + cs / 2;
        int ty = oy + (int)(t->y * cs) + cs / 2;

        // Motion trail
        int px = tx, py = ty;
        for (int k = 0; k < t->trail_n; k++) {
            int nx = ox + (int)(t->trail_x[k] * cs) + cs / 2;
            int ny = oy + (int)(t->trail_y[k] * cs) + cs / 2;
            float fade = 1.0f - (float)(k + 1) / (float)(MM_TRAIL_LEN + 1);
            g.drawLine(px, py, nx, ny, mix565(MM_BG, bcol, fade));
            px = nx; py = ny;
        }
        // Pulsing blip
        g.fillCircle(tx, ty, cs >= 8 ? 4 : 3, bcol);
        g.drawCircle(tx, ty, (cs >= 8 ? 5 : 4) + pulse, bcol);
    }

    // 7. Player directional arrow
    float h = mm->heading;
    int tip_x = ux + (int)(cosf(h) * (cs * 0.85f));
    int tip_y = uy + (int)(sinf(h) * (cs * 0.85f));
    int l_x   = ux + (int)(cosf(h + 2.4f) * (cs * 0.65f));
    int l_y   = uy + (int)(sinf(h + 2.4f) * (cs * 0.65f));
    int r_x   = ux + (int)(cosf(h - 2.4f) * (cs * 0.65f));
    int r_y   = uy + (int)(sinf(h - 2.4f) * (cs * 0.65f));
    g.fillTriangle(tip_x, tip_y, l_x, l_y, r_x, r_y, MM_YOU);

    g.clearClipRect();
    g.drawRect(ox - 1, oy - 1, mw + 2, mh + 2, MM_RIM);
}

// ── 3D Point-Cloud Perspective View ───────────────────────────────────────────
struct cam3d_t {
    float cy, sy, cp, sp;
    float ox_w, oy_w;
    float cx, cy_s, scale;
};

static bool proj3d(const cam3d_t &c, float wx, float wy, float wz, int *sx, int *sy, float *depth)
{
    float dx = wx - c.ox_w;
    float dy = wy - c.oy_w;
    float rx = dx * c.cy - dy * c.sy;
    float ry = dx * c.sy + dy * c.cy;
    float rz = wz;

    // Tilt camera by pitch
    float vy = ry * c.sp - rz * c.cp;
    float vz = ry * c.cp + rz * c.sp + 15.5f;   // camera distance in cells
    if (vz < 2.2f) return false;
    float inv = c.scale / vz;
    *sx = (int)(c.cx + rx * inv);
    *sy = (int)(c.cy_s + vy * inv);
    *depth = vz;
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
        cosf(mm->cam_yaw), sinf(mm->cam_yaw),
        cosf(mm->cam_pitch), sinf(mm->cam_pitch),
        mm->pos_x, mm->pos_y,
        (float)ox + (float)mw * 0.5f, (float)oy + (float)mh * 0.58f,
        (float)mw * 0.92f
    };

    // 1. 3D perspective floor grid around the player (-8..+8 cells, step 4)
    for (int i = -8; i <= 8; i += 4) {
        line3d(g, cam, mm->pos_x + (float)i, mm->pos_y - 8.0f, 0.0f, mm->pos_x + (float)i, mm->pos_y + 8.0f, 0.0f, MM_GRID);
        line3d(g, cam, mm->pos_x - 8.0f, mm->pos_y + (float)i, 0.0f, mm->pos_x + 8.0f, mm->pos_y + (float)i, 0.0f, MM_GRID);
    }

    // 2. Render 3D point cloud (floor first, then obstacles/walls, then APs/devices, then live presence)
    int pulse = (int)((m.now_ms / 180) % 3);
    for (int pass = 0; pass < 3; pass++) {
        for (int i = 0; i < mm->n_points; i++) {
            const mm_point_t *pt = &mm->points[i];
            int bucket = (pt->kind == MM_PT_FLOOR) ? 0
                       : (pt->kind == MM_PT_WALL || pt->kind == MM_PT_OBSTACLE) ? 1 : 2;
            if (bucket != pass) continue;

            float wx = (float)pt->x_q / 16.0f;
            float wy = (float)pt->y_q / 16.0f;
            float wz = (float)pt->z_q / 16.0f;
            int sx, sy; float depth;
            if (!proj3d(cam, wx, wy, wz, &sx, &sy, &depth)) continue;
            if (sx < ox || sx >= ox + mw || sy < oy || sy >= oy + mh) continue;

            // Depth attenuation (closer = brighter & larger)
            float df = 1.0f - (depth - 6.0f) / 22.0f;
            if (df < 0.25f) df = 0.25f;
            if (df > 1.0f) df = 1.0f;
            int sz = (depth < 14.0f) ? 2 : 1;

            static const uint16_t kcol[6] = { MM_VISIT, MM_WALL, MM_OBS, MM_ROUTER, MM_STA, MM_HOT };
            uint16_t base = pt->kind < 6 ? kcol[pt->kind] : MM_FREE;
            uint16_t col = mix565(MM_BG, base, df);

            if (pt->kind == MM_PT_AP || pt->kind == MM_PT_DEVICE || pt->kind == MM_PT_PRESENCE) {
                // Draw subtle drop-line to floor z=0 so 3D elevation is immediately legible
                int fx, fy; float fd;
                if (proj3d(cam, wx, wy, 0.0f, &fx, &fy, &fd)) {
                    g.drawLine(sx, sy, fx, fy, mix565(MM_BG, base, 0.35f));
                }
                int r = (pt->kind == MM_PT_PRESENCE) ? (sz + 1) : sz;
                g.fillCircle(sx, sy, r, col);
                if (pt->kind == MM_PT_PRESENCE) g.drawCircle(sx, sy, r + 2 + pulse, MM_HOT);
            } else if (sz > 1) {
                g.fillRect(sx - 1, sy - 1, 2, 2, col);
            } else {
                g.drawPixel(sx, sy, col);
            }
        }
    }

    // 3. 3D motion trails for active moving targets on the floor plane
    for (int i = 0; i < MM_MAX_TARGETS; i++) {
        const mm_target_t *t = &mm->targets[i];
        if (!t->active || t->trail_n == 0) continue;
        uint16_t bcol = (t->kind == MM_TGT_PRESENCE) ? MM_HOT : MM_WARM;
        int px, py; float pd;
        if (!proj3d(cam, t->x, t->y, 0.2f, &px, &py, &pd)) continue;
        for (int k = 0; k < t->trail_n; k++) {
            int nx, ny; float nd;
            if (!proj3d(cam, t->trail_x[k], t->trail_y[k], 0.2f, &nx, &ny, &nd)) break;
            float fade = 1.0f - (float)(k + 1) / (float)(MM_TRAIL_LEN + 1);
            g.drawLine(px, py, nx, ny, mix565(MM_BG, bcol, fade));
            px = nx; py = ny;
        }
    }

    // 4. Player avatar + heading vector at (pos_x, pos_y, 0)
    int ux, uy; float ud;
    if (proj3d(cam, mm->pos_x, mm->pos_y, 0.2f, &ux, &uy, &ud)) {
        line3d(g, cam, mm->pos_x, mm->pos_y, 0.2f,
               mm->pos_x + cosf(mm->heading) * 2.2f, mm->pos_y + sinf(mm->heading) * 2.2f, 0.2f, MM_YOU);
        g.fillCircle(ux, uy, 3, MM_YOU);
    }

    // Subtle 3D compass tag
    g.setTextDatum(textdatum_t::top_left);
    g.setFont(&fonts::Font0);
    g.setTextColor(MM_3D_C, MM_BG);
    g.drawString("3D CLOUD", ox + 3, oy + 2);

    g.clearClipRect();
    g.drawRect(ox - 1, oy - 1, mw + 2, mh + 2, MM_RIM);
}

// ── Shared HUD widgets ────────────────────────────────────────────────────────
static void draw_txt(LovyanGFX &g, int x, int y, const char *s, uint16_t fg, uint16_t bg)
{
    g.setTextColor(fg, bg);
    g.drawString(s, x, y);
}

static void draw_bar(LovyanGFX &g, int x, int y, int w, int h, float val, uint16_t fill_col)
{
    g.drawRect(x, y, w, h, MM_RIM);
    int f = (int)(val * (w - 2));
    if (f > w - 2) f = w - 2;
    if (f > 0) g.fillRect(x + 1, y + 1, f, h - 2, fill_col);
}

static void draw_badge(LovyanGFX &g, int x, int y, int w, int h, const char *txt, uint16_t accent)
{
    uint16_t bg = mix565(MM_BG, accent, 0.25f);
    g.fillRoundRect(x, y, w, h, 3, bg);
    g.drawRoundRect(x, y, w, h, 3, accent);
    g.setTextDatum(textdatum_t::middle_center);
    g.setFont(&fonts::Font0);
    g.setTextSize(1);
    g.setTextColor(0xFFFF, bg);
    g.drawString(txt, x + w / 2, y + h / 2);
}

static void draw_sensor_bar(LovyanGFX &g, int x, int y, const mm_view_model_t &m)
{
    const char *letters = "WIMFL";
    bool on[5] = {
        m.status == MM_ST_OK,
        m.imu_ok,
        m.mic_ok,
        m.faro != nullptr,
        m.ftm_ok
    };
    uint16_t cols[5] = { MM_SCAN_C, C_GREEN, MM_3D_C, MM_FARO, MM_ROUTER };
    g.setTextDatum(textdatum_t::middle_center);
    g.setFont(&fonts::Font0);
    for (int i = 0; i < 5; i++) {
        int bx = x + i * 16;
        uint16_t bg = on[i] ? mix565(MM_PANEL, cols[i], 0.35f) : MM_BG;
        uint16_t fg = on[i] ? 0xFFFF : 0x4208;
        g.fillRoundRect(bx, y, 14, 11, 2, bg);
        g.drawRoundRect(bx, y, 14, 11, 2, on[i] ? cols[i] : MM_RIM);
        char s[2] = { letters[i], 0 };
        g.setTextColor(fg, bg);
        g.drawString(s, bx + 7, y + 6);
    }
}

void mm_draw_compact(LovyanGFX &g, int top, int h, const mm_view_model_t &m)
{
    g.fillRect(0, top, 240, h, MM_BG);
    if (!m.mm) return;

    int cs = (h >= 98) ? 6 : 5;
    int mw = MM_GRID_W * cs, mh = MM_GRID_H * cs;
    int oy = top + (h - mh) / 2;
    if (oy < top + 1) oy = top + 1;

    if (m.mm->view == MM_VIEW_3D) draw_map_3d(g, 2, oy, mw, mh, m);
    else draw_map_2d(g, 2, oy, cs, m);

    // Right HUD column (x = 150..238)
    int rx = 150, rw = 88;
    g.fillRect(rx - 2, top, rw + 4, h, MM_PANEL);
    g.drawFastVLine(rx - 2, top, h, MM_RIM);

    // View (2D/3D) + Mode (AUTO/SCAN/LIVE) pills
    draw_badge(g, rx + 2, top + 3, 28, 14, m.mm->view == MM_VIEW_3D ? "3D" : "2D",
               m.mm->view == MM_VIEW_3D ? MM_3D_C : MM_SCAN_C);
    draw_badge(g, rx + 33, top + 3, 52, 14, mode_short(m.mm->mode), mode_col(m.mm->mode));

    // Active sensors row: W(WiFi/CSI) I(IMU) M(Mic) F(Faro) R(FTM RTT)
    draw_sensor_bar(g, rx + 2, top + 20, m);

    g.setTextDatum(textdatum_t::top_left);
    g.setFont(&fonts::Font0);
    char buf[24];
    int y = top + 35;

    if (m.saved_flash) draw_txt(g, rx + 2, y, "SAVED!", C_GREEN, MM_PANEL);
    else if (m.status == MM_ST_BUSY) draw_txt(g, rx + 2, y, "BUSY", C_YELLOW, MM_PANEL);
    else if (m.scanning) draw_txt(g, rx + 2, y, "SWEEP...", MM_SCAN_C, MM_PANEL);
    else if (is_live_calib(m)) {
        snprintf(buf, sizeof buf, "CAL %d%%", (int)(pd_calib_progress(m.pd, m.now_ms) * 100.0f));
        draw_txt(g, rx + 2, y, buf, C_YELLOW, MM_PANEL);
    } else if (is_live_present(m)) {
        draw_txt(g, rx + 2, y, "PRESENCE!", MM_HOT, MM_PANEL);
    } else {
        snprintf(buf, sizeof buf, "OK %d/s", m.csi_rate);
        draw_txt(g, rx + 2, y, buf, C_GREEN, MM_PANEL);
    }
    y += 11;

    float sh = combined_shown(m);
    if (m.mic_ok && (float)m.mm->mic_level / 150.0f > sh) sh = (float)m.mm->mic_level / 150.0f;
    draw_bar(g, rx + 2, y, rw - 6, 7, sh, is_live_present(m) ? MM_HOT : C_GREEN);
    y += 11;

    snprintf(buf, sizeof buf, "N:%d W:%d", m.mm->n_nodes, mm_wall_count(m.mm));
    draw_txt(g, rx + 2, y, buf, 0xDEFB, MM_PANEL); y += 10;
    snprintf(buf, sizeof buf, "T:%d P:%d", mm_active_targets(m.mm), m.mm->n_points);
    draw_txt(g, rx + 2, y, buf, 0xDEFB, MM_PANEL);

    draw_txt(g, rx + 2, top + h - 10, "V:2D/3D M:Mod", 0x7BEF, MM_PANEL);
}

void mm_draw_guide(LovyanGFX &g, int top, int h, const mm_view_model_t &m)
{
    g.fillRect(0, top, 240, h, MM_PANEL);
    if (!m.mm) return;

    draw_badge(g, 8, top + 6, 44, 18, m.mm->view == MM_VIEW_3D ? "3D" : "2D",
               m.mm->view == MM_VIEW_3D ? MM_3D_C : MM_SCAN_C);
    draw_badge(g, 58, top + 6, 62, 18, mode_short(m.mm->mode), mode_col(m.mm->mode));
    draw_sensor_bar(g, 130, top + 9, m);

    g.setTextDatum(textdatum_t::top_left);
    g.setFont(&fonts::Font0);
    g.setTextColor(0xDEFB, MM_PANEL);
    char line[56];
    snprintf(line, sizeof line, "Nodes:%d  Walls:%d  Targets:%d  Pts:%d",
             m.mm->n_nodes, mm_wall_count(m.mm), mm_active_targets(m.mm), m.mm->n_points);
    g.drawString(line, 8, top + 32);

    static const char *hints[3] = {
        "V/2/3: 2D <-> 3D point cloud",
        "M/TAB: AUTO / SCAN / LIVE",
        "Arrows: move(2D)/orbit(3D) S:save"
    };
    for (int i = 0; i < 3; i++) draw_txt(g, 8, top + 48 + i * 12, hints[i], 0x9CF3, MM_PANEL);
}

void mm_draw_large(LovyanGFX &g, int oy, const mm_view_model_t &m)
{
    g.fillRect(0, -oy, 320, 240, MM_BG);
    if (!m.mm) return;

    // Header bar
    g.fillRect(0, -oy, 320, 34, MM_PANEL);
    g.drawFastHLine(0, 34 - oy, 320, MM_RIM);
    g.setTextDatum(textdatum_t::middle_left);
    g.setFont(&fonts::Font2);
    g.setTextColor(0xFFFF, MM_PANEL);
    g.drawString("<", 10, 17 - oy);
    g.drawString("Minimap", 28, 17 - oy);

    draw_badge(g, MM_LG_VIEW_X, MM_LG_VIEW_Y - oy, MM_LG_VIEW_W, MM_LG_VIEW_H,
               m.mm->view == MM_VIEW_3D ? "3D" : "2D",
               m.mm->view == MM_VIEW_3D ? MM_3D_C : MM_SCAN_C);
    draw_badge(g, MM_LG_MODE_X, MM_LG_MODE_Y - oy, MM_LG_MODE_W, MM_LG_MODE_H,
               mode_short(m.mm->mode), mode_col(m.mm->mode));

    // Main map viewport (216x144)
    if (m.mm->view == MM_VIEW_3D) draw_map_3d(g, MM_LG_MAP_X, MM_LG_MAP_Y - oy, MM_LG_MAP_W, MM_LG_MAP_H, m);
    else draw_map_2d(g, MM_LG_MAP_X, MM_LG_MAP_Y - oy, MM_LG_CELL, m);

    // Right telemetry column
    int rx = 228, ry = 38 - oy;
    g.fillRoundRect(rx, ry, 86, 144, 4, MM_PANEL);
    g.drawRoundRect(rx, ry, 86, 144, 4, MM_RIM);

    draw_sensor_bar(g, rx + 4, ry + 6, m);

    g.setTextDatum(textdatum_t::top_left);
    g.setFont(&fonts::Font0);
    char buf[24];
    int ty = ry + 22;

    bool p = is_live_present(m);
    draw_txt(g, rx + 6, ty, is_live_calib(m) ? "CALIB" : p ? "PRESENCE!" : "ACTIVE",
             is_live_calib(m) ? C_YELLOW : p ? MM_HOT : C_GREEN, MM_PANEL); ty += 12;
    draw_bar(g, rx + 6, ty, 74, 9, combined_shown(m), p ? MM_HOT : C_GREEN); ty += 14;

    const char *fmt[5] = { "Nodes:%d", "Walls:%d", "Move:%d", "3D:%d", "CSI:%d" };
    int vals[5] = { m.mm->n_nodes, mm_wall_count(m.mm), mm_active_targets(m.mm), m.mm->n_points, m.csi_rate };
    for (int i = 0; i < 5; i++) {
        snprintf(buf, sizeof buf, fmt[i], vals[i]);
        draw_txt(g, rx + 6, ty, buf, 0xDEFB, MM_PANEL); ty += 11;
    }
    if (m.mic_ok) { snprintf(buf, sizeof buf, "Mic:%d%%", (int)m.mm->mic_level); draw_txt(g, rx + 6, ty, buf, 0xDEFB, MM_PANEL); ty += 11; }
    if (m.imu_ok) { snprintf(buf, sizeof buf, "Step:%lu", (unsigned long)m.mm->imu_steps); draw_txt(g, rx + 6, ty, buf, 0xDEFB, MM_PANEL); }

    // Bottom 4 direct-action cards
    const char *labels[4] = {
        m.mm->view == MM_VIEW_3D ? "-> 2D" : "-> 3D",
        mode_short(m.mm->mode),
        m.saved_flash ? "SAVED!" : "SAVE",
        "RESET"
    };
    uint16_t accents[4] = { MM_3D_C, mode_col(m.mm->mode), C_GREEN, C_YELLOW };
    for (int i = 0; i < 4; i++) {
        int bx = MM_LG_BTN_X(i), by = MM_LG_BTN_Y - oy;
        g.fillRoundRect(bx, by, MM_LG_BTN_W, MM_LG_BTN_H, 5, MM_PANEL);
        g.drawRoundRect(bx, by, MM_LG_BTN_W, MM_LG_BTN_H, 5, accents[i]);
        g.setTextDatum(textdatum_t::middle_center);
        g.setTextColor(0xFFFF, MM_PANEL);
        g.drawString(labels[i], bx + MM_LG_BTN_W / 2, by + MM_LG_BTN_H / 2);
    }
}
