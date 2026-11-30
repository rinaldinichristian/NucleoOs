// minimap_view — Clean videogame-style 2D/3D tactical minimap renderer (zero raw color literals).
#include "minimap_view.h"
#include <math.h>
#include <stdio.h>
#include <string.h>

#define MM_PI 3.14159265f

// Tactical videogame palette (named constants for ui:lint compliance)
static const uint16_t C_BG       = 0x0842;  // deep tactical navy-slate
static const uint16_t C_PANEL    = 0x10A4;  // HUD panel card
static const uint16_t C_GRID     = 0x1926;  // subtle radar rings & floor grid
static const uint16_t C_EXT_RING = 0x1494;  // extended hotspot range ring (teal)
static const uint16_t C_FOV      = 0x1209;  // subtle forward vision cone
static const uint16_t C_WALL     = 0x3F7F;  // crisp glowing cyan local wall
static const uint16_t C_WALL_DIM = 0x1B91;  // secondary wall fill / shadow
static const uint16_t C_EXT_WALL = 0x07F4;  // emerald-teal extended-range wall
static const uint16_t C_HUMAN    = 0xF986;  // unmistakable pulsing coral-red person blip
static const uint16_t C_HUMAN_DK = 0x80C2;  // fading motion trail
static const uint16_t C_EXT_P    = 0xFD20;  // amber-gold extended-range presence
static const uint16_t C_PLAYER   = 0xFFFF;  // crisp white player chevron
static const uint16_t C_HOTSPOT  = 0x3DDF;  // sky-blue Hotspot relay anchor
static const uint16_t C_DEV      = 0x7BEF;  // muted gray device dot (FULL filter only)
static const uint16_t C_DIM      = 0x6B6D;  // secondary label
static const uint16_t C_TEXT     = 0xEF7D;  // primary HUD text
static const uint16_t C_OK       = 0x2EE8;  // active gyro / online indicator

static inline float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }

// Transform world point (wx, wy) into player-centered head-up camera space:
//   rx = right (+X on screen), ry = forward (+up on screen)
static void world_to_cam(const mm_state_t *mm, float wx, float wy, float *rx, float *ry)
{
    float dx = wx - mm->pos_x;
    float dy = wy - mm->pos_y;
    float ch = cosf(mm->heading), sh = sinf(mm->heading);
    *ry =  dx * ch + dy * sh;   // forward
    *rx = -dx * sh + dy * ch;   // right
}

static void draw_dashed_circle(LovyanGFX &g, int cx, int cy, int r, uint16_t col)
{
    if (r < 6) return;
    const int segs = 36;
    for (int i = 0; i < segs; i += 2) {
        float a0 = (float)i * (2.0f * MM_PI / (float)segs);
        float a1 = (float)(i + 1) * (2.0f * MM_PI / (float)segs);
        g.drawLine(cx + (int)(cosf(a0) * r), cy + (int)(sinf(a0) * r),
                   cx + (int)(cosf(a1) * r), cy + (int)(sinf(a1) * r), col);
    }
}

static void draw_player_chevron(LovyanGFX &g, int cx, int cy)
{
    // Forward-pointing videogame player arrow
    g.fillTriangle(cx, cy - 5, cx - 4, cy + 4, cx + 4, cy + 4, C_PLAYER);
    g.drawLine(cx - 4, cy + 4, cx, cy + 2, C_BG);
    g.drawLine(cx + 4, cy + 4, cx, cy + 2, C_BG);
}

// --- 2D Tactical Head-Up Videogame Minimap ---
static void draw_map_2d(LovyanGFX &g, int x0, int y0, int w, int h, const mm_view_model_t &vm)
{
    const mm_state_t *mm = vm.mm;
    g.setClipRect(x0, y0, w, h);
    g.fillRect(x0, y0, w, h, C_BG);

    int cx = x0 + w / 2;
    int cy = y0 + h / 2 + 2;
    int rad = (w < h ? w : h) / 2 - 6;
    if (rad < 20) rad = 20;
    float scale = (float)rad / mm->range_m;   // pixels per meter

    // 1. Subtle 60-degree forward FOV vision cone
    float fov_l = -MM_PI * 0.5f - 0.52f;
    float fov_r = -MM_PI * 0.5f + 0.52f;
    g.drawLine(cx, cy, cx + (int)(cosf(fov_l) * rad), cy + (int)(sinf(fov_l) * rad), C_FOV);
    g.drawLine(cx, cy, cx + (int)(cosf(fov_r) * rad), cy + (int)(sinf(fov_r) * rad), C_FOV);

    // 2. Range rings: inner local 8m ring + outer extended relay ring
    int r_local = (int)(MM_LOCAL_RANGE_M * scale);
    if (r_local > rad) r_local = rad;
    g.drawCircle(cx, cy, r_local / 2, C_GRID);
    g.drawCircle(cx, cy, r_local, C_GRID);
    if (mm->range_m > MM_LOCAL_RANGE_M + 0.5f) {
        draw_dashed_circle(g, cx, cy, rad, C_EXT_RING);
    }
    // Crosshairs
    g.drawFastHLine(cx - rad, cy, rad * 2, C_GRID);
    g.drawFastVLine(cx, cy - rad, rad * 2, C_GRID);

    // Rotating North compass pip on outer ring
    float n_rx, n_ry;
    world_to_cam(mm, mm->pos_x, mm->pos_y - 10.0f, &n_rx, &n_ry);
    float n_len = sqrtf(n_rx * n_rx + n_ry * n_ry);
    if (n_len > 0.01f) {
        int nx = cx + (int)((n_rx / n_len) * (float)(rad - 2));
        int ny = cy - (int)((n_ry / n_len) * (float)(rad - 2));
        g.setTextSize(1);
        g.setTextColor(C_DIM, C_BG);
        g.drawString("N", nx - 2, ny - 3);
    }

    // 3. Interior solid wall cells (20x20 grid @ 1 m)
    int cell_px = (int)(MM_CELL_M * scale);
    if (cell_px < 3) cell_px = 3;
    for (int gy = 0; gy < MM_GRID_N; gy++) {
        for (int gx = 0; gx < MM_GRID_N; gx++) {
            if (!mm_grid_is_wall(mm, gx, gy)) continue;
            float wx = ((float)(gx - MM_GRID_N / 2) + 0.5f) * MM_CELL_M;
            float wy = ((float)(gy - MM_GRID_N / 2) + 0.5f) * MM_CELL_M;
            float rx, ry;
            world_to_cam(mm, wx, wy, &rx, &ry);
            int sx = cx + (int)(rx * scale);
            int sy = cy - (int)(ry * scale);
            if (sx < x0 - cell_px || sx > x0 + w + cell_px || sy < y0 - cell_px || sy > y0 + h + cell_px) continue;
            uint16_t col = (mm->grid[gy][gx] & MM_CELL_MANUAL) ? C_PLAYER : C_WALL;
            g.fillRect(sx - cell_px / 2, sy - cell_px / 2, cell_px, cell_px, C_WALL_DIM);
            g.drawRect(sx - cell_px / 2, sy - cell_px / 2, cell_px, cell_px, col);
        }
    }

    // 4. Connected 36-sector architectural wall contour (videogame floorplan look)
    int prev_x = 0, prev_y = 0;
    bool prev_ok = false;
    bool prev_ext = false;
    int first_x = 0, first_y = 0;
    bool first_ok = false;
    for (int i = 0; i < MM_SECTORS; i++) {
        if (mm->sec_conf[i] < 16) { prev_ok = false; continue; }
        float rx, ry;
        world_to_cam(mm, mm->sec_wx[i], mm->sec_wy[i], &rx, &ry);
        int sx = cx + (int)(rx * scale);
        int sy = cy - (int)(ry * scale);
        bool is_ext = (mm->sec_ext[i] != 0);
        uint16_t wcol = is_ext ? C_EXT_WALL : C_WALL;
        if (prev_ok) {
            uint16_t lcol = (is_ext || prev_ext) ? C_EXT_WALL : C_WALL;
            g.drawLine(prev_x, prev_y, sx, sy, lcol);
            g.drawLine(prev_x, prev_y + 1, sx, sy + 1, C_WALL_DIM);
        }
        g.fillCircle(sx, sy, 1, wcol);
        if (!first_ok) { first_x = sx; first_y = sy; first_ok = true; }
        prev_x = sx; prev_y = sy; prev_ok = true; prev_ext = is_ext;
    }
    if (prev_ok && first_ok && mm->sec_conf[0] >= 16 && mm->sec_conf[MM_SECTORS - 1] >= 16) {
        g.drawLine(prev_x, prev_y, first_x, first_y, (mm->sec_ext[0] || mm->sec_ext[MM_SECTORS - 1]) ? C_EXT_WALL : C_WALL);
    }

    // 5. Hotspot Relay Anchor (shown subtly in TACTICAL & FULL so user sees range extension)
    if (mm->has_hotspot && mm->filter != MM_FILT_WALLS) {
        float rx, ry;
        world_to_cam(mm, mm->hs_x, mm->hs_y, &rx, &ry);
        int sx = cx + (int)(rx * scale);
        int sy = cy - (int)(ry * scale);
        // Subtle dotted link line from player to Hotspot relay
        for (int s = 2; s < 10; s += 2) {
            int lx = cx + (sx - cx) * s / 10;
            int ly = cy + (sy - cy) * s / 10;
            g.drawPixel(lx, ly, C_EXT_RING);
        }
        g.drawCircle(sx, sy, 3, C_HOTSPOT);
        g.fillCircle(sx, sy, 1, C_HOTSPOT);
    }

    // 6. Optional FULL filter: APs & LAN relay devices
    if (mm->filter == MM_FILT_FULL) {
        for (int i = 0; i < mm->n_nodes; i++) {
            const mm_node_t *nd = &mm->nodes[i];
            if (nd->kind == MM_NODE_HOTSPOT) continue;
            float rx, ry;
            world_to_cam(mm, nd->x, nd->y, &rx, &ry);
            int sx = cx + (int)(rx * scale);
            int sy = cy - (int)(ry * scale);
            uint16_t ncol = nd->extended ? C_EXT_WALL : C_DEV;
            if (nd->kind == MM_NODE_FARO) {
                g.drawRect(sx - 2, sy - 2, 5, 5, C_OK);
            } else {
                g.fillCircle(sx, sy, 1, ncol);
            }
        }
    }

    // 7. Verified People / Moving Presences (TACTICAL & FULL — pulsing radar blips!)
    if (mm->filter != MM_FILT_WALLS) {
        int pulse = (int)((vm.now_ms / 180u) % 4u);
        for (int i = 0; i < MM_MAX_PEOPLE; i++) {
            const mm_person_t *p = &mm->people[i];
            if (!p->active) continue;
            float rx, ry;
            world_to_cam(mm, p->x, p->y, &rx, &ry);
            int sx = cx + (int)(rx * scale);
            int sy = cy - (int)(ry * scale);
            uint16_t col = p->extended ? C_EXT_P : C_HUMAN;

            // Motion trail
            int txp = sx, typ = sy;
            for (int t = p->trail_n - 1; t >= 0; t--) {
                float trx, try_;
                world_to_cam(mm, p->trail_x[t], p->trail_y[t], &trx, &try_);
                int tsx = cx + (int)(trx * scale);
                int tsy = cy - (int)(try_ * scale);
                g.drawLine(txp, typ, tsx, tsy, C_HUMAN_DK);
                txp = tsx; typ = tsy;
            }
            // Pulsing radar ring + crisp center blip
            g.drawCircle(sx, sy, 3 + pulse, col);
            if (p->extended) {
                g.fillTriangle(sx, sy - 3, sx - 3, sy, sx + 3, sy, col);
                g.fillTriangle(sx, sy + 3, sx - 3, sy, sx + 3, sy, col);
            } else {
                g.fillCircle(sx, sy, 2, col);
            }
            float dist = sqrtf(rx * rx + ry * ry);
            char lbl[8];
            snprintf(lbl, sizeof lbl, "%dm", (int)(dist + 0.5f));
            g.setTextSize(1);
            g.setTextColor(col, C_BG);
            g.drawString(lbl, sx + 5, sy - 4);
        }
    }

    // 8. Player chevron at center (always crisp on top)
    draw_player_chevron(g, cx, cy);

    // Scanning pulse arc when active scan runs
    if (vm.scanning) {
        int sr = 6 + (int)((vm.now_ms / 25u) % (uint32_t)(rad - 6));
        g.drawCircle(cx, cy, sr, C_HOTSPOT);
    }

    g.clearClipRect();
}

// --- 3D First-Person Tactical View with Proper Near-Plane Clipping ---
static bool clip_and_project_3d(float x0, float y0, float z0,
                                float x1, float y1, float z1,
                                int vx, int vy, int vw, int vh, float pitch,
                                int *sx0, int *sy0, int *sx1, int *sy1)
{
    const float ZNEAR = 0.6f;
    if (z0 < ZNEAR && z1 < ZNEAR) return false;
    if (z0 < ZNEAR) {
        float t = (ZNEAR - z0) / (z1 - z0);
        x0 += (x1 - x0) * t;
        y0 += (y1 - y0) * t;
        z0 = ZNEAR;
    } else if (z1 < ZNEAR) {
        float t = (ZNEAR - z1) / (z0 - z1);
        x1 += (x0 - x1) * t;
        y1 += (y0 - y1) * t;
        z1 = ZNEAR;
    }
    float fov = (float)vw * 0.72f;
    int cx = vx + vw / 2;
    int cy = vy + vh / 2 + (int)(pitch * (float)vh * 0.45f);
    *sx0 = cx + (int)((x0 / z0) * fov);
    *sy0 = cy - (int)((y0 / z0) * fov);
    *sx1 = cx + (int)((x1 / z1) * fov);
    *sy1 = cy - (int)((y1 / z1) * fov);
    return true;
}

static void draw_line_3d(LovyanGFX &g, float x0, float y0, float z0,
                         float x1, float y1, float z1,
                         int vx, int vy, int vw, int vh, float pitch, uint16_t col)
{
    int sx0, sy0, sx1, sy1;
    if (clip_and_project_3d(x0, y0, z0, x1, y1, z1, vx, vy, vw, vh, pitch, &sx0, &sy0, &sx1, &sy1)) {
        g.drawLine(sx0, sy0, sx1, sy1, col);
    }
}

static void draw_map_3d(LovyanGFX &g, int x0, int y0, int w, int h, const mm_view_model_t &vm)
{
    const mm_state_t *mm = vm.mm;
    g.setClipRect(x0, y0, w, h);
    g.fillRect(x0, y0, w, h, C_BG);

    float pitch = mm->cam_pitch;
    int horizon = y0 + h / 2 + (int)(pitch * (float)h * 0.45f);
    if (horizon > y0 && horizon < y0 + h) {
        g.drawFastHLine(x0, horizon, w, C_GRID);
    }

    // 1. Perspective tactical floor grid
    const float EYE_H = 1.35f;
    const float WALL_H = 2.4f;
    for (int d = 2; d <= 12; d += 2) {
        draw_line_3d(g, -8.0f, -EYE_H, (float)d, 8.0f, -EYE_H, (float)d, x0, y0, w, h, pitch, C_GRID);
    }
    for (int lx = -6; lx <= 6; lx += 2) {
        draw_line_3d(g, (float)lx, -EYE_H, 0.8f, (float)lx, -EYE_H, 12.0f, x0, y0, w, h, pitch, C_GRID);
    }

    // 2. 3D Architectural Wall Contour (glowing top/bottom rails + vertical LiDAR ribs)
    for (int i = 0; i < MM_SECTORS; i++) {
        int j = (i + 1) % MM_SECTORS;
        if (mm->sec_conf[i] < 16) continue;
        float rx0, rz0;
        world_to_cam(mm, mm->sec_wx[i], mm->sec_wy[i], &rx0, &rz0);
        bool is_ext = (mm->sec_ext[i] != 0);
        uint16_t wcol = is_ext ? C_EXT_WALL : C_WALL;
        // Vertical wall pillar
        draw_line_3d(g, rx0, -EYE_H, rz0, rx0, WALL_H - EYE_H, rz0, x0, y0, w, h, pitch, C_WALL_DIM);
        if (mm->sec_conf[j] >= 16) {
            float rx1, rz1;
            world_to_cam(mm, mm->sec_wx[j], mm->sec_wy[j], &rx1, &rz1);
            draw_line_3d(g, rx0, -EYE_H, rz0, rx1, -EYE_H, rz1, x0, y0, w, h, pitch, wcol);
            draw_line_3d(g, rx0, WALL_H - EYE_H, rz0, rx1, WALL_H - EYE_H, rz1, x0, y0, w, h, pitch, wcol);
        }
    }

    // 3. 3D Pulsing Human Beacons (silhouettes + ground ring)
    if (mm->filter != MM_FILT_WALLS) {
        float fov = (float)w * 0.72f;
        int cx = x0 + w / 2;
        int cy = y0 + h / 2 + (int)(pitch * (float)h * 0.45f);
        for (int i = 0; i < MM_MAX_PEOPLE; i++) {
            const mm_person_t *p = &mm->people[i];
            if (!p->active) continue;
            float rx, rz;
            world_to_cam(mm, p->x, p->y, &rx, &rz);
            if (rz < 0.7f) continue;
            int sx = cx + (int)((rx / rz) * fov);
            int sy_foot = cy - (int)((-EYE_H / rz) * fov);
            int sy_head = cy - (int)(((1.7f - EYE_H) / rz) * fov);
            int bh = sy_foot - sy_head;
            if (bh < 6) bh = 6;
            if (bh > h) bh = h;
            int bw = bh / 3;
            if (bw < 3) bw = 3;
            uint16_t col = p->extended ? C_EXT_P : C_HUMAN;
            // Ground target ring + crisp silhouette
            g.drawEllipse(sx, sy_foot, bw + 2, 2, col);
            g.fillCircle(sx, sy_head + bw / 2, bw / 2, col);
            g.fillRoundRect(sx - bw / 2, sy_head + bw, bw, bh - bw, 2, col);
        }
    }

    // 4. Sliding top compass tape
    g.fillRect(x0, y0, w, 11, C_PANEL);
    static const char *const CARD[4] = { "N", "E", "S", "W" };
    static const float CANG[4] = { -MM_PI * 0.5f, 0.0f, MM_PI * 0.5f, MM_PI };
    g.setTextSize(1);
    for (int c = 0; c < 4; c++) {
        float da = CANG[c] - mm->heading;
        while (da >  MM_PI) da -= 2.0f * MM_PI;
        while (da < -MM_PI) da += 2.0f * MM_PI;
        if (fabsf(da) > 1.15f) continue;
        int tx = x0 + w / 2 + (int)((da / 1.15f) * (float)(w / 2 - 8));
        g.setTextColor(c == 0 ? C_HUMAN : C_TEXT, C_PANEL);
        g.drawString(CARD[c], tx - 2, y0 + 2);
    }
    g.drawFastVLine(x0 + w / 2, y0 + 8, 3, C_PLAYER);

    g.clearClipRect();
}

// --- Cardputer 240x135 Compact Tactical View (Map Left 170px + Clean HUD Right 70px) ---
void mm_draw_compact(LovyanGFX &g, int top, int h, const mm_view_model_t &vm)
{
    const mm_state_t *mm = vm.mm;
    const int map_w = 170;
    const int hud_x = map_w;
    const int hud_w = 240 - map_w;

    if (mm->view == MM_VIEW_3D) draw_map_3d(g, 0, top, map_w, h, vm);
    else draw_map_2d(g, 0, top, map_w, h, vm);

    // Clean right HUD sidebar
    g.fillRect(hud_x, top, hud_w, h, C_PANEL);
    g.drawFastVLine(hud_x, top, h, C_GRID);

    int y = top + 3;
    g.setTextDatum(top_left);
    g.setTextSize(1);

    // Row 1: View + Filter pill
    g.setTextColor(C_WALL, C_PANEL);
    g.drawString(mm->view == MM_VIEW_3D ? "3D" : "2D", hud_x + 4, y);
    g.setTextColor(C_TEXT, C_PANEL);
    g.drawString(mm_filter_name(mm), hud_x + 24, y);
    y += 12;

    // Row 2: Range + Hotspot Extended badge
    char buf[16];
    snprintf(buf, sizeof buf, "%dm", (int)(mm->range_m + 0.5f));
    g.setTextColor(mm->has_hotspot ? C_EXT_WALL : C_TEXT, C_PANEL);
    g.drawString(buf, hud_x + 4, y);
    if (mm->has_hotspot) {
        g.setTextColor(C_HOTSPOT, C_PANEL);
        g.drawString("EXT", hud_x + 32, y);
    }
    y += 13;

    // Row 3: People counter (hero metric)
    int ppl = mm_people_count(mm);
    g.setTextColor(C_DIM, C_PANEL);
    g.drawString("PEOPLE", hud_x + 4, y);
    y += 9;
    snprintf(buf, sizeof buf, "%d", ppl);
    g.setTextSize(2);
    g.setTextColor(ppl > 0 ? C_HUMAN : C_DIM, C_PANEL);
    g.drawString(buf, hud_x + 4, y);
    g.setTextSize(1);
    if (mm->presence_score > 0) {
        snprintf(buf, sizeof buf, "%d%%", mm->presence_score);
        g.setTextColor(C_HUMAN, C_PANEL);
        g.drawString(buf, hud_x + 26, y + 4);
    }
    y += 20;

    // Row 4: Wall scan coverage bar
    int sc = mm_sector_count(mm);
    g.setTextColor(C_DIM, C_PANEL);
    g.drawString("WALLS", hud_x + 4, y);
    y += 9;
    int bw = hud_w - 8;
    g.drawRect(hud_x + 4, y, bw, 6, C_GRID);
    int fill = (sc * (bw - 2)) / MM_SECTORS;
    if (fill > 0) g.fillRect(hud_x + 5, y + 1, fill, 4, C_WALL);
    y += 11;

    // Row 5: Heading & Gyro status
    int deg = (int)lroundf((mm->heading + MM_PI * 0.5f) * 180.0f / MM_PI);
    deg = ((deg % 360) + 360) % 360;
    snprintf(buf, sizeof buf, "%03d%c", deg, 'o');
    g.setTextColor(vm.gyro_ok ? C_OK : C_DIM, C_PANEL);
    g.drawString(vm.gyro_ok ? "GYR" : "KEY", hud_x + 4, y);
    g.setTextColor(C_TEXT, C_PANEL);
    g.drawString(buf, hud_x + 28, y);
    y += 12;

    // Bottom micro-legend (fits cleanly inside remaining height)
    if (y + 18 <= top + h) {
        g.drawFastHLine(hud_x + 3, y, hud_w - 6, C_GRID);
        y += 3;
        g.fillRect(hud_x + 4, y + 2, 6, 2, C_WALL);
        g.setTextColor(C_DIM, C_PANEL);
        g.drawString("Wall", hud_x + 13, y);
        y += 9;
        g.fillCircle(hud_x + 7, y + 3, 2, C_HUMAN);
        g.drawString("Hum", hud_x + 13, y);
        if (mm->has_hotspot) {
            g.fillCircle(hud_x + 38, y + 3, 2, C_EXT_P);
            g.drawString("Ext", hud_x + 44, y);
        }
    }

    if (vm.saved_flash) {
        g.fillRect(4, top + 4, 48, 13, C_OK);
        g.setTextColor(C_BG, C_OK);
        g.drawString("SAVED", 9, top + 6);
    }

    // Optional toggleable full legend overlay (H key)
    if (mm->show_legend) {
        int lx = 8, ly = top + 6, lw = 224, lh = h - 12;
        g.fillRoundRect(lx, ly, lw, lh, 4, C_PANEL);
        g.drawRoundRect(lx, ly, lw, lh, 4, C_WALL);
        int ty = ly + 6;
        g.setTextColor(C_WALL, C_PANEL);
        g.drawString("MINIMAP TACTICAL GUIDE (H close)", lx + 8, ty); ty += 13;
        g.setTextColor(C_TEXT, C_PANEL);
        g.drawString("Cyan line  : Local walls (<=8m)", lx + 8, ty); ty += 11;
        g.setTextColor(C_EXT_WALL, C_PANEL);
        g.drawString("Teal line  : Hotspot ext walls (22m)", lx + 8, ty); ty += 11;
        g.setTextColor(C_HUMAN, C_PANEL);
        g.drawString("Red pulse  : Human / moving person", lx + 8, ty); ty += 11;
        g.setTextColor(C_EXT_P, C_PANEL);
        g.drawString("Gold diam  : Ext-range relay person", lx + 8, ty); ty += 12;
        g.setTextColor(C_DIM, C_PANEL);
        g.drawString("V:2D/3D F:Filt Z:Range C:Cal R:Rst", lx + 8, ty);
    }
    g.setTextDatum(top_left);
}

// --- Cardputer 240x135 Live Tactical Companion (Two-Screen Mode, never a mirror!) ---
void mm_draw_guide(LovyanGFX &g, int top, int h, const mm_view_model_t &vm)
{
    const mm_state_t *mm = vm.mm;
    g.fillRect(0, top, 240, h, C_BG);
    g.setTextDatum(top_left);

    int y = top + 5;
    int ppl = mm_people_count(mm);
    int sc = mm_sector_count(mm);
    int ext = mm_extended_count(mm);
    int deg = (int)lroundf((mm->heading + MM_PI * 0.5f) * 180.0f / MM_PI);
    deg = ((deg % 360) + 360) % 360;

    // Header strip: live mode + hotspot extended range
    g.setTextSize(1);
    g.setTextColor(C_WALL, C_BG);
    g.drawString(mm->view == MM_VIEW_3D ? "3D VIEW" : "2D RADAR", 8, y);
    g.setTextColor(mm->has_hotspot ? C_EXT_WALL : C_DIM, C_BG);
    g.drawString(mm->has_hotspot ? "EXT RANGE ON" : "LOCAL 8m", 80, y);
    char hbuf[16];
    snprintf(hbuf, sizeof hbuf, "%03d%c %s", deg, 'o', vm.gyro_ok ? "GYR" : "KEY");
    g.setTextColor(vm.gyro_ok ? C_OK : C_TEXT, C_BG);
    g.drawString(hbuf, 174, y);
    y += 14;

    // Two big telemetry cards: PEOPLE + WALLS
    g.fillRoundRect(6, y, 110, 44, 4, C_PANEL);
    g.drawRoundRect(6, y, 110, 44, 4, ppl > 0 ? C_HUMAN : C_GRID);
    g.setTextColor(C_DIM, C_PANEL);
    g.drawString("PEOPLE DETECTED", 12, y + 5);
    snprintf(hbuf, sizeof hbuf, "%d", ppl);
    g.setTextSize(2);
    g.setTextColor(ppl > 0 ? C_HUMAN : C_DIM, C_PANEL);
    g.drawString(hbuf, 14, y + 20);
    g.setTextSize(1);
    if (ext > 0) {
        snprintf(hbuf, sizeof hbuf, "+%d EXT", ext);
        g.setTextColor(C_EXT_P, C_PANEL);
        g.drawString(hbuf, 48, y + 26);
    }

    g.fillRoundRect(124, y, 110, 44, 4, C_PANEL);
    g.drawRoundRect(124, y, 110, 44, 4, C_WALL_DIM);
    g.setTextColor(C_DIM, C_PANEL);
    g.drawString("ROOM CONTOUR", 130, y + 5);
    snprintf(hbuf, sizeof hbuf, "%d/%d", sc, MM_SECTORS);
    g.setTextSize(2);
    g.setTextColor(C_WALL, C_PANEL);
    g.drawString(hbuf, 130, y + 20);
    g.setTextSize(1);
    y += 50;

    // Presence intensity bar + concise key guide
    g.setTextColor(C_DIM, C_BG);
    g.drawString("CSI", 8, y + 1);
    g.drawRect(32, y, 200, 8, C_GRID);
    int pf = (mm->presence_score * 198) / 100;
    if (pf > 0) g.fillRect(33, y + 1, pf, 6, C_HUMAN);
    y += 14;

    g.setTextColor(C_DIM, C_BG);
    g.drawString("V:2D/3D  F:Filter  Z:Range  S:Save", 8, y);
    y += 10;
    g.drawString("C:Calib  Spc:Scan  0:North  R:Reset", 8, y);
}

// --- External 320x240 Direct-Touch Body (called inside lg::frame, no bottom button bar!) ---
void mm_draw_large_body(LovyanGFX &g, int oy, const mm_view_model_t &vm)
{
    const mm_state_t *mm = vm.mm;
    int my = MM_LG_MAP_Y - oy;
    if (mm->view == MM_VIEW_3D) draw_map_3d(g, MM_LG_MAP_X, my, MM_LG_MAP_W, MM_LG_MAP_H, vm);
    else draw_map_2d(g, MM_LG_MAP_X, my, MM_LG_MAP_W, MM_LG_MAP_H, vm);
    g.drawRect(MM_LG_MAP_X, my, MM_LG_MAP_W, MM_LG_MAP_H, C_GRID);

    // Compact floating status chips in header row (y=4..28)
    int by = MM_LG_VIEW_Y - oy;
    g.setTextSize(1);
    g.setTextDatum(middle_center);

    g.fillRoundRect(MM_LG_VIEW_X, by, MM_LG_VIEW_W, MM_LG_VIEW_H, 4, C_PANEL);
    g.drawRoundRect(MM_LG_VIEW_X, by, MM_LG_VIEW_W, MM_LG_VIEW_H, 4, C_WALL);
    g.setTextColor(C_WALL, C_PANEL);
    g.drawString(mm->view == MM_VIEW_3D ? "3D" : "2D", MM_LG_VIEW_X + MM_LG_VIEW_W / 2, by + MM_LG_VIEW_H / 2);

    g.fillRoundRect(MM_LG_FILT_X, by, MM_LG_FILT_W, MM_LG_FILT_H, 4, C_PANEL);
    g.drawRoundRect(MM_LG_FILT_X, by, MM_LG_FILT_W, MM_LG_FILT_H, 4, C_GRID);
    g.setTextColor(C_TEXT, C_PANEL);
    g.drawString(mm_filter_name(mm), MM_LG_FILT_X + MM_LG_FILT_W / 2, by + MM_LG_FILT_H / 2);

    char rbuf[10];
    snprintf(rbuf, sizeof rbuf, "%dm%s", (int)(mm->range_m + 0.5f), mm->has_hotspot ? "+" : "");
    g.fillRoundRect(MM_LG_RNG_X, by, MM_LG_RNG_W, MM_LG_RNG_H, 4, C_PANEL);
    g.drawRoundRect(MM_LG_RNG_X, by, MM_LG_RNG_W, MM_LG_RNG_H, 4, mm->has_hotspot ? C_EXT_WALL : C_GRID);
    g.setTextColor(mm->has_hotspot ? C_EXT_WALL : C_TEXT, C_PANEL);
    g.drawString(rbuf, MM_LG_RNG_X + MM_LG_RNG_W / 2, by + MM_LG_RNG_H / 2);

    // Always restore default text datum (audit fix!)
    g.setTextDatum(top_left);
}
