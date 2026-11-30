// minimap_view.cpp — see minimap_view.h.
#include "minimap_view.h"
#include "launcher_theme.h"
#include <math.h>
#include <stdio.h>
#include <string.h>
extern "C" {
#include "nucleo_i18n.h"
}

// Dark tactical radar palette (consistent with presence_view.cpp).
static const uint16_t MM_BG     = 0x0861;
static const uint16_t MM_PANEL  = 0x10A2;
static const uint16_t MM_GRID   = 0x1A85;
static const uint16_t MM_RIM    = 0x2C48;
static const uint16_t MM_FREE   = 0x0B24;
static const uint16_t MM_VISIT  = 0x1426;
static const uint16_t MM_WALL   = 0x5FEB;   // Wi-Fi-inferred wall (bright phosphor cyan-green)
static const uint16_t MM_MWALL  = 0xFFE0;   // manual wall (yellow)
static const uint16_t MM_HOT    = 0xF9E4;   // presence peak (crimson)
static const uint16_t MM_WARM   = 0xFD00;   // presence warm (amber)
static const uint16_t MM_ROUTER = 0x8DDF;   // associated router
static const uint16_t MM_AP     = 0x3C9F;   // other discovered hotspot
static const uint16_t MM_FARO   = 0xFEA0;   // second Cardputer Faro beacon
static const uint16_t MM_YOU    = 0xFFFF;   // Cardputer cursor
static const uint16_t MM_SCAN_C = 0x07FF;   // SCAN mode badge accent
static const uint16_t MM_LIVE_C = 0xF9E4;   // LIVE mode badge accent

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
    return m.mm && m.mm->mode == MM_MODE_LIVE && m.status == MM_ST_OK &&
           m.pd && m.pd->phase == PD_CALIB && !(m.faro && m.faro->phase == PD_RUN);
}

static float combined_shown(const mm_view_model_t &m)
{
    float a = m.pd ? m.pd->shown : 0.0f;
    float b = m.faro ? m.faro->shown : 0.0f;
    return b > a ? b : a;
}

// Render the 24x16 minimap grid at (ox, oy) with square cell size `cs`.
static void draw_grid(LovyanGFX &g, int ox, int oy, int cs, const mm_view_model_t &m)
{
    const mm_state_t *mm = m.mm;
    int mw = MM_GRID_W * cs, mh = MM_GRID_H * cs;
    g.fillRect(ox, oy, mw, mh, MM_BG);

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
            } else if (c->wall_conf >= 35) {
                col = mix565(MM_BG, MM_RIM, (float)c->wall_conf / 120.0f);
            }

            // In LIVE mode, blend real-time CSI presence heat over floor cells.
            if (mm->mode == MM_MODE_LIVE && c->heat > 16) {
                float h = (float)c->heat / 255.0f;
                uint16_t hcol = h > 0.55f ? mix565(MM_WARM, MM_HOT, (h - 0.55f) / 0.45f)
                                          : mix565(col, MM_WARM, h / 0.55f);
                col = hcol;
            }

            if (col != MM_BG) {
                g.fillRect(px, py, cs, cs, col);
            } else if ((x % 2 == 0) && (y % 2 == 0)) {
                g.drawPixel(px + cs / 2, py + cs / 2, MM_GRID);
            }
        }
    }

    // Draw discovered APs / hotspots
    for (int i = 0; i < mm->n_aps; i++) {
        const mm_ap_t *ap = &mm->aps[i];
        int ax = ox + (int)(ap->est_x * cs) + cs / 2;
        int ay = oy + (int)(ap->est_y * cs) + cs / 2;
        uint16_t acol = ap->is_router ? MM_ROUTER : MM_AP;
        int r = ap->is_router ? (cs >= 8 ? 4 : 3) : 2;
        g.fillCircle(ax, ay, r, acol);
        if (ap->is_router) g.drawCircle(ax, ay, r + 2, MM_ROUTER);
    }

    // Draw Faro beacon marker if heard in LIVE mode
    if (mm->mode == MM_MODE_LIVE && m.faro) {
        int fx = ox + (int)(mm->faro_x * cs) + cs / 2;
        int fy = oy + (int)(mm->faro_y * cs) + cs / 2;
        g.fillCircle(fx, fy, cs >= 8 ? 4 : 3, MM_FARO);
        g.drawCircle(fx, fy, cs >= 8 ? 6 : 4, MM_FARO);
    }

    // Pulsing presence target ring at peak heat cell
    if (mm->mode == MM_MODE_LIVE && mm->peak_heat >= 80 && is_live_present(m)) {
        int hx = ox + mm->hot_x * cs + cs / 2;
        int hy = oy + mm->hot_y * cs + cs / 2;
        int pulse = (int)((m.now_ms / 180) % 3);
        g.drawCircle(hx, hy, cs / 2 + 2 + pulse, MM_HOT);
    }

    // Draw Cardputer (user) cursor
    int ux = ox + mm->cur_x * cs + cs / 2;
    int uy = oy + mm->cur_y * cs + cs / 2;
    g.drawRect(ox + mm->cur_x * cs, oy + mm->cur_y * cs, cs, cs, MM_YOU);
    g.fillCircle(ux, uy, cs >= 8 ? 2 : 1, MM_YOU);

    g.drawRect(ox - 1, oy - 1, mw + 2, mh + 2, MM_RIM);
}

static void draw_mode_pill(LovyanGFX &g, int x, int y, int w, int h, mm_mode_t mode)
{
    uint16_t bg = (mode == MM_MODE_SCAN) ? 0x0355 : 0x8002;
    uint16_t bd = (mode == MM_MODE_SCAN) ? MM_SCAN_C : MM_LIVE_C;
    g.fillRoundRect(x, y, w, h, 4, bg);
    g.drawRoundRect(x, y, w, h, 4, bd);
    g.setTextDatum(textdatum_t::middle_center);
    g.setTextColor(0xFFFF, bg);
    g.setFont(&fonts::Font0);
    g.setTextSize(1);
    const char *lbl = (mode == MM_MODE_SCAN)
        ? TR5("MOD: SCAN", "MODE: SCAN", "MOD: SCAN", "MODE: SCAN", "MOD: SCAN")
        : TR5("MOD: LIVE", "MODE: LIVE", "MOD: LIVE", "MODE: LIVE", "MOD: LIVE");
    g.drawString(lbl, x + w / 2, y + h / 2);
}

void mm_draw_compact(LovyanGFX &g, int top, int h, const mm_view_model_t &m)
{
    g.fillRect(0, top, 240, h, MM_BG);
    if (!m.mm) return;

    // 24x16 grid @ 6 px/cell = 144x96 px (fits inside h>=98 cleanly)
    int cs = (h >= 98) ? 6 : 5;
    int map_h = MM_GRID_H * cs;
    int oy = top + (h - map_h) / 2;
    if (oy < top + 1) oy = top + 1;
    draw_grid(g, 2, oy, cs, m);

    // Right-hand telemetry column (x = 150..238)
    int rx = 150, rw = 88;
    g.fillRect(rx - 2, top, rw + 4, h, MM_PANEL);
    g.drawFastVLine(rx - 2, top, h, MM_RIM);

    draw_mode_pill(g, rx + 2, top + 3, rw - 4, 15, m.mm->mode);

    g.setTextDatum(textdatum_t::top_left);
    g.setFont(&fonts::Font0);
    g.setTextSize(1);
    char buf[28];

    int y = top + 22;
    if (m.saved_flash) {
        g.setTextColor(C_GREEN, MM_PANEL);
        g.drawString(TR5("MAPPA SALVATA", "MAP SAVED", "MAPA GUARDADO", "CARTE SAUVEE", "GESPEICHERT"), rx + 2, y);
        y += 12;
    } else if (m.mm->mode == MM_MODE_SCAN) {
        if (m.status == MM_ST_BUSY) {
            g.setTextColor(C_YELLOW, MM_PANEL);
            g.drawString(TR5("RADIO OCC.", "RADIO BUSY", "RADIO OCUP.", "RADIO OCC.", "RADIO BEL."), rx + 2, y);
        } else if (m.scanning) {
            g.setTextColor(MM_SCAN_C, MM_PANEL);
            g.drawString(TR5("SCANSIONE...", "SCANNING...", "ESCANEANDO..", "SCAN...", "SCANNE..."), rx + 2, y);
        } else {
            g.setTextColor(C_GREEN, MM_PANEL);
            g.drawString(TR5("CAMMINA+SCAN", "WALK & SCAN", "CAMINA+SCAN", "MARCHE+SCAN", "GEH & SCAN"), rx + 2, y);
        }
        y += 12;
        g.setTextColor(0xDEFb, MM_PANEL);
        snprintf(buf, sizeof buf, "AP: %d  #%lu", m.mm->n_aps, (unsigned long)m.mm->scan_count);
        g.drawString(buf, rx + 2, y); y += 11;
        snprintf(buf, sizeof buf, "%s: %d", TR5("Muri", "Walls", "Muros", "Murs", "Waende"), mm_wall_count(m.mm));
        g.drawString(buf, rx + 2, y); y += 11;
        snprintf(buf, sizeof buf, "Pos: %d,%d", m.mm->cur_x, m.mm->cur_y);
        g.drawString(buf, rx + 2, y); y += 12;

        // Compact legend
        g.fillRect(rx + 2, y + 1, 5, 5, MM_WALL);
        g.setTextColor(0x9CF3, MM_PANEL);
        g.drawString(TR5("Muro", "Wall", "Muro", "Mur", "Wand"), rx + 10, y);
        g.fillCircle(rx + 48, y + 3, 2, MM_ROUTER);
        g.drawString("AP", rx + 54, y);
    } else {
        // MM_MODE_LIVE
        if (m.status == MM_ST_NOWIFI) {
            g.setTextColor(C_YELLOW, MM_PANEL);
            g.drawString("NO WI-FI", rx + 2, y); y += 12;
        } else if (m.status == MM_ST_BUSY) {
            g.setTextColor(C_YELLOW, MM_PANEL);
            g.drawString("RADIO BUSY", rx + 2, y); y += 12;
        } else if (m.status == MM_ST_NOCSI) {
            g.setTextColor(C_YELLOW, MM_PANEL);
            g.drawString("NO CSI", rx + 2, y); y += 12;
        } else if (is_live_calib(m)) {
            int pct = (int)(pd_calib_progress(m.pd, m.now_ms) * 100.0f);
            g.setTextColor(C_YELLOW, MM_PANEL);
            snprintf(buf, sizeof buf, "CALIB %d%%", pct);
            g.drawString(buf, rx + 2, y); y += 12;
        } else if (is_live_present(m)) {
            g.setTextColor(MM_HOT, MM_PANEL);
            g.drawString(TR5("PRESENZA!", "PRESENCE!", "PRESENCIA!", "PRESENCE!", "PRAESENZ!"), rx + 2, y); y += 12;
        } else {
            g.setTextColor(C_GREEN, MM_PANEL);
            g.drawString(TR5("LIBERO", "CLEAR", "LIBRE", "LIBRE", "FREI"), rx + 2, y); y += 12;
        }

        // Motion bar
        float sh = combined_shown(m);
        int bw = rw - 6;
        g.drawRect(rx + 2, y, bw, 8, MM_RIM);
        int fill = (int)(sh * (bw - 2));
        if (fill > 0) g.fillRect(rx + 3, y + 1, fill, 6, is_live_present(m) ? MM_HOT : C_GREEN);
        y += 12;

        g.setTextColor(0xDEFB, MM_PANEL);
        snprintf(buf, sizeof buf, "CSI: %d/s", m.csi_rate);
        g.drawString(buf, rx + 2, y); y += 11;
        int sens = m.pd ? (int)((1.0f - m.pd->thr) * 100.0f + 0.5f) : 65;
        snprintf(buf, sizeof buf, "S:%d%% %ddB", sens, m.pd ? (int)m.pd->rssi : -90);
        g.drawString(buf, rx + 2, y); y += 11;
        if (m.faro) {
            g.setTextColor(MM_FARO, MM_PANEL);
            snprintf(buf, sizeof buf, "+FARO %d/s", m.faro_rate);
            g.drawString(buf, rx + 2, y);
        } else {
            g.setTextColor(0x9CF3, MM_PANEL);
            snprintf(buf, sizeof buf, "%s: %d", TR5("Muri", "Walls", "Muros", "Murs", "Waende"), mm_wall_count(m.mm));
            g.drawString(buf, rx + 2, y);
        }
    }

    // Bottom shortcut strip inside right column
    g.setTextColor(0x7BEF, MM_PANEL);
    g.drawString("M:Mode S:Save", rx + 2, top + h - 10);
}

void mm_draw_guide(LovyanGFX &g, int top, int h, const mm_view_model_t &m)
{
    g.fillRect(0, top, 240, h, MM_PANEL);
    if (!m.mm) return;

    draw_mode_pill(g, 8, top + 6, 110, 20, m.mm->mode);

    g.setTextDatum(textdatum_t::top_left);
    g.setFont(&fonts::Font2);
    g.setTextSize(1);
    if (m.mm->mode == MM_MODE_SCAN) {
        g.setTextColor(MM_SCAN_C, MM_PANEL);
        g.drawString(TR5("Mappa muri & AP", "Wall & AP Scan", "Mapa muros/AP", "Carte murs/AP", "Wand- & AP-Scan"), 126, top + 8);
    } else {
        bool p = is_live_present(m);
        g.setTextColor(p ? MM_HOT : C_GREEN, MM_PANEL);
        g.drawString(p ? TR5("PRESENZA", "PRESENCE", "PRESENCIA", "PRESENCE", "PRAESENZ")
                       : TR5("LIBERO", "CLEAR", "LIBRE", "LIBRE", "FREI"), 126, top + 8);
    }

    g.setFont(&fonts::Font0);
    g.setTextColor(0xDEFB, MM_PANEL);
    char line[48];
    snprintf(line, sizeof line, "AP: %d   %s: %d   CSI: %d/s",
             m.mm->n_aps, TR5("Muri", "Walls", "Muros", "Murs", "Waende"),
             mm_wall_count(m.mm), m.csi_rate);
    g.drawString(line, 8, top + 36);

    g.setTextColor(0x9CF3, MM_PANEL);
    g.drawString(TR5("M / TAB : cambia modalita SCAN <-> LIVE",
                     "M / TAB : toggle SCAN <-> LIVE mode",
                     "M / TAB : cambia modo SCAN <-> LIVE",
                     "M / TAB : bascule SCAN <-> LIVE",
                     "M / TAB : wechsle SCAN <-> LIVE"), 8, top + 54);
    if (m.mm->mode == MM_MODE_SCAN) {
        g.drawString(TR5("Frecce/WASD: muovi  OK: scan  X: muro",
                         "Arrows/WASD: move  OK: scan  X: wall",
                         "Flechas: mover  OK: scan  X: muro",
                         "Fleches: bouger  OK: scan  X: mur",
                         "Pfeile: geh  OK: Scan  X: Wand"), 8, top + 68);
    } else {
        g.drawString(TR5("Su/Giu: sensib.  C/OK: calibra  S: salva",
                         "Up/Dn: sens.  C/OK: calibrate  S: save",
                         "Ar/Ab: sens.  C/OK: calibrar  S: guardar",
                         "H/B: sens.  C/OK: calibrer  S: sauver",
                         "Auf/Ab: Empf.  C/OK: kalib.  S: speich."), 8, top + 68);
    }
}

void mm_draw_large(LovyanGFX &g, int oy, const mm_view_model_t &m)
{
    g.fillRect(0, -oy, 320, 240, MM_BG);
    if (!m.mm) return;

    // Header bar (0..36)
    g.fillRect(0, -oy, 320, 36, MM_PANEL);
    g.drawFastHLine(0, 36 - oy, 320, MM_RIM);
    g.setTextDatum(textdatum_t::middle_left);
    g.setFont(&fonts::Font2);
    g.setTextColor(0xFFFF, MM_PANEL);
    g.drawString("<", 10, 18 - oy);
    g.drawString(TR5("Minimappa Wi-Fi", "Wi-Fi Minimap", "Minimapa Wi-Fi", "Minicarte Wi-Fi", "WLAN-Minimap"), 28, 18 - oy);

    draw_mode_pill(g, MM_LG_MODE_X, MM_LG_MODE_Y - oy, MM_LG_MODE_W, MM_LG_MODE_H, m.mm->mode);

    // 24x16 grid @ 9 px/cell = 216x144 px
    draw_grid(g, MM_LG_MAP_X, MM_LG_MAP_Y - oy, MM_LG_CELL, m);

    // Right telemetry panel (230..314, y=40..184)
    int rx = 230, ry = 40 - oy;
    g.fillRoundRect(rx, ry, 84, 144, 4, MM_PANEL);
    g.drawRoundRect(rx, ry, 84, 144, 4, MM_RIM);

    g.setTextDatum(textdatum_t::top_left);
    g.setFont(&fonts::Font0);
    char buf[24];
    int ty = ry + 8;

    if (m.mm->mode == MM_MODE_LIVE) {
        bool p = is_live_present(m);
        g.setTextColor(is_live_calib(m) ? C_YELLOW : p ? MM_HOT : C_GREEN, MM_PANEL);
        g.drawString(is_live_calib(m) ? "CALIB" : p ? "PRESENCE" : "CLEAR", rx + 6, ty); ty += 14;
        int bw = 72;
        g.drawRect(rx + 6, ty, bw, 10, MM_RIM);
        int fill = (int)(combined_shown(m) * (bw - 2));
        if (fill > 0) g.fillRect(rx + 7, ty + 1, fill, 8, p ? MM_HOT : C_GREEN);
        ty += 16;
        g.setTextColor(0xDEFB, MM_PANEL);
        snprintf(buf, sizeof buf, "CSI %d/s", m.csi_rate);
        g.drawString(buf, rx + 6, ty); ty += 12;
        if (m.pd) {
            snprintf(buf, sizeof buf, "RSSI %d", (int)m.pd->rssi);
            g.drawString(buf, rx + 6, ty); ty += 12;
            snprintf(buf, sizeof buf, "~%.1fm", pd_distance_m(m.pd->rssi));
            g.drawString(buf, rx + 6, ty); ty += 12;
        }
        if (m.faro) {
            g.setTextColor(MM_FARO, MM_PANEL);
            snprintf(buf, sizeof buf, "FARO %d/s", m.faro_rate);
            g.drawString(buf, rx + 6, ty); ty += 12;
        }
    } else {
        g.setTextColor(m.scanning ? MM_SCAN_C : C_GREEN, MM_PANEL);
        g.drawString(m.scanning ? "SCANNING" : "READY", rx + 6, ty); ty += 14;
        g.setTextColor(0xDEFB, MM_PANEL);
        snprintf(buf, sizeof buf, "Scans:%lu", (unsigned long)m.mm->scan_count);
        g.drawString(buf, rx + 6, ty); ty += 12;
        snprintf(buf, sizeof buf, "Pos:%d,%d", m.mm->cur_x, m.mm->cur_y);
        g.drawString(buf, rx + 6, ty); ty += 12;
    }

    g.setTextColor(0xDEFB, MM_PANEL);
    snprintf(buf, sizeof buf, "APs: %d", m.mm->n_aps);
    g.drawString(buf, rx + 6, ty); ty += 12;
    snprintf(buf, sizeof buf, "%s: %d", TR5("Muri", "Walls", "Muros", "Murs", "Waende"), mm_wall_count(m.mm));
    g.drawString(buf, rx + 6, ty);

    // Bottom 4 direct-action cards (y = 194..232)
    const char *labels[4] = {
        m.mm->mode == MM_MODE_SCAN ? "-> LIVE" : "-> SCAN",
        m.mm->mode == MM_MODE_SCAN ? "SCAN NOW" : "CALIB",
        m.saved_flash ? "SAVED!" : "SAVE",
        "RESET"
    };
    uint16_t accents[4] = {
        m.mm->mode == MM_MODE_SCAN ? MM_LIVE_C : MM_SCAN_C,
        MM_WALL,
        C_GREEN,
        C_YELLOW
    };
    for (int i = 0; i < 4; i++) {
        int bx = MM_LG_BTN_X(i), by = MM_LG_BTN_Y - oy;
        g.fillRoundRect(bx, by, MM_LG_BTN_W, MM_LG_BTN_H, 5, MM_PANEL);
        g.drawRoundRect(bx, by, MM_LG_BTN_W, MM_LG_BTN_H, 5, accents[i]);
        g.setTextDatum(textdatum_t::middle_center);
        g.setTextColor(0xFFFF, MM_PANEL);
        g.drawString(labels[i], bx + MM_LG_BTN_W / 2, by + MM_LG_BTN_H / 2);
    }
}
