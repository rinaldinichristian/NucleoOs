// app_minimap.cpp — Security > Wi-Fi Minimap: maps walls/hotspots (SCAN mode) and overlays
// real-time Wi-Fi CSI presence (LIVE mode) on a shared 24x16 minimap.
//
// Reuses presence_detect.c (52-tone L-LTF CSI Pearson-correlation detector) and the Faro
// ESP-NOW beacon protocol ("NCSI") from app_presence.cpp. Both modes are selectable at any
// time via M / TAB (or the mode pill on the external 320x240 touch panel).
#include "nucleo_app.h"
#include "launcher_theme.h"
#include "app_gfx.h"
#include "minimap_core.h"
#include "minimap_view.h"
#include "presence_detect.h"
#include <M5GFX.h>
#include <string.h>
#include <stdio.h>
#include <sys/stat.h>
#include "esp_timer.h"
#include "esp_log.h"
#include "esp_wifi.h"
#include "esp_netif.h"
#include "lwip/sockets.h"
#include "lwip/inet_chksum.h"
extern "C" {
#include "nucleo_wifiatk.h"
#include "nucleo_i18n.h"
#include "nucleo_touch.h"
#include "nucleo_audio.h"
}

M5Canvas *nucleo_screen_wide(int w);   // nucleo_ui.cpp

#define MM_SAVE_PATH "/sd/system/config/minimap.bin"
#define MM_FARO_MAGIC "NCSI"
#define MM_FARO_TTL_MS 3000

// Working map buffer allocated by framework on open, freed on close (0 static RAM while closed).
static mm_state_t *s_mm = nullptr;
static const nucleo_app_ram_t s_ram[] = {
    { (void **)&s_mm, sizeof(mm_state_t) },
    { nullptr, 0 }
};

// CSI detectors stay static so the Wi-Fi task callback never touches dynamically freed RAM.
static pd_state_t s_pd, s_faro;
static uint8_t    s_bssid[6], s_faro_mac[6], s_my_mac[6];
static volatile bool s_bssid_ok, s_faro_ready, s_faro_new;
static volatile uint32_t s_faro_seen_ms;
static bool       s_csi_on, s_promisc, s_ps_saved;
static wifi_ps_type_t s_ps_prev = WIFI_PS_MIN_MODEM;
static mm_status_t s_status = MM_ST_NOWIFI;
static char       s_ssid[33];
static float      s_thr = 0.35f;
static int64_t    s_last_us, s_rate_us, s_retry_us, s_ping_us, s_scan_us, s_saved_until_us;
static uint32_t   s_rate_frames, s_faro_frames;
static int        s_rate, s_faro_rate;
static int        s_sock = -1;
static uint32_t   s_gw;
static uint16_t   s_ping_seq;
static bool       s_scanning;

static uint32_t now_ms(void) { return (uint32_t)(esp_timer_get_time() / 1000); }
static bool faro_fresh(void) { return s_faro_ready && (now_ms() - s_faro_seen_ms < MM_FARO_TTL_MS); }

// ── CSI receiver (LIVE mode) ──────────────────────────────────────────────────
static bool has_magic(const uint8_t *p, int n)
{
    if (!p) return false;
    if (n > 48) n = 48;
    for (int i = 0; i + 4 <= n; i++) if (!memcmp(p + i, MM_FARO_MAGIC, 4)) return true;
    return false;
}

static void IRAM_ATTR csi_cb(void *, wifi_csi_info_t *info)
{
    if (!info || !info->buf) return;
    if (s_bssid_ok && !memcmp(info->mac, s_bssid, 6) && !memcmp(info->dmac, s_my_mac, 6)) {
        pd_feed(&s_pd, info->buf, info->len, info->rx_ctrl.rssi, info->first_word_invalid);
    } else if (s_faro_ready && !memcmp(info->mac, s_faro_mac, 6)) {
        s_faro_seen_ms = now_ms();
        pd_feed(&s_faro, info->buf, info->len, info->rx_ctrl.rssi, info->first_word_invalid);
    } else if (!s_faro_new && has_magic(info->payload, info->payload_len)) {
        memcpy(s_faro_mac, info->mac, 6);
        s_faro_seen_ms = now_ms();
        s_faro_new = true;
    }
}

static void IRAM_ATTR promisc_cb(void *, wifi_promiscuous_pkt_type_t) {}

static bool csi_enable(void)
{
    esp_wifi_get_mac(WIFI_IF_STA, s_my_mac);
    if (!s_ps_saved && esp_wifi_get_ps(&s_ps_prev) == ESP_OK) s_ps_saved = true;
    esp_wifi_set_ps(WIFI_PS_NONE);
    wifi_promiscuous_filter_t pf = {};
    pf.filter_mask = WIFI_PROMIS_FILTER_MASK_MGMT | WIFI_PROMIS_FILTER_MASK_DATA;
    s_promisc = esp_wifi_set_promiscuous_rx_cb(promisc_cb) == ESP_OK
             && esp_wifi_set_promiscuous_filter(&pf) == ESP_OK
             && esp_wifi_set_promiscuous(true) == ESP_OK;
    wifi_csi_config_t cfg = {};
    cfg.lltf_en = true; cfg.htltf_en = true; cfg.stbc_htltf2_en = true;
    cfg.ltf_merge_en = true; cfg.channel_filter_en = true;
    return esp_wifi_set_csi_config(&cfg) == ESP_OK
        && esp_wifi_set_csi_rx_cb(csi_cb, nullptr) == ESP_OK
        && esp_wifi_set_csi(true) == ESP_OK;
}

static void csi_disable(void)
{
    if (s_csi_on) { esp_wifi_set_csi(false); esp_wifi_set_csi_rx_cb(nullptr, nullptr); s_csi_on = false; }
    if (s_promisc) { esp_wifi_set_promiscuous(false); esp_wifi_set_promiscuous_rx_cb(nullptr); s_promisc = false; }
    if (s_ps_saved) { esp_wifi_set_ps(s_ps_prev); s_ps_saved = false; }
    s_faro_ready = false; s_faro_new = false;
}

static void pump_close(void)
{
    if (s_sock >= 0) { close(s_sock); s_sock = -1; }
}

static void pump_open(void)
{
    pump_close();
    esp_netif_ip_info_t ip;
    esp_netif_t *sta = esp_netif_get_handle_from_ifkey("WIFI_STA_DEF");
    if (!sta || esp_netif_get_ip_info(sta, &ip) != ESP_OK || !ip.gw.addr) return;
    s_gw = ip.gw.addr;
    s_sock = socket(AF_INET, SOCK_RAW, IPPROTO_ICMP);
    if (s_sock < 0) return;
    int fl = fcntl(s_sock, F_GETFL, 0);
    fcntl(s_sock, F_SETFL, fl | O_NONBLOCK);
}

static void pump_tick(int64_t now)
{
    if (s_sock < 0 || now - s_ping_us < 20000) return;   // 50 Hz ICMP echo for steady CSI
    s_ping_us = now;
    struct { uint8_t type, code; uint16_t sum, id, seq; uint8_t pad[28]; } pkt = {};
    pkt.type = 8;
    pkt.id = htons(0x4E4D);
    pkt.seq = htons(++s_ping_seq);
    pkt.sum = inet_chksum(&pkt, sizeof pkt);
    struct sockaddr_in to = {};
    to.sin_family = AF_INET;
    to.sin_addr.s_addr = s_gw;
    sendto(s_sock, &pkt, sizeof pkt, 0, (struct sockaddr *)&to, sizeof to);
    uint8_t rx[96];
    while (recv(s_sock, rx, sizeof rx, 0) > 0) {}
}

// ── Multi-AP active scan (SCAN mode) ──────────────────────────────────────────
static void scan_abort(void)
{
    if (s_scanning) { esp_wifi_scan_stop(); s_scanning = false; }
}

static void scan_start(int64_t now)
{
    if (s_scanning || nucleo_wifiatk_sniffer_running()) return;
    wifi_scan_config_t sc = {};
    sc.show_hidden = true;
    sc.scan_type = WIFI_SCAN_TYPE_ACTIVE;
    sc.scan_time.active.min = 35;
    sc.scan_time.active.max = 80;
    if (esp_wifi_scan_start(&sc, false) == ESP_OK) {
        s_scanning = true;
        s_scan_us = now;
    }
}

static void scan_harvest(int64_t now)
{
    if (!s_scanning || !s_mm) return;
    // Wait at least ~900 ms before checking results so an active all-channel sweep completes.
    if (now - s_scan_us < 900000) return;
    uint16_t num = 0;
    if (esp_wifi_scan_get_ap_num(&num) != ESP_OK) { s_scanning = false; return; }
    if (num == 0 && now - s_scan_us < 2600000) return;   // still sweeping
    uint16_t cap = num > MM_MAX_APS ? MM_MAX_APS : num;
    wifi_ap_record_t recs[MM_MAX_APS];
    mm_scan_obs_t obs[MM_MAX_APS];
    if (cap > 0 && esp_wifi_scan_get_ap_records(&cap, recs) == ESP_OK) {
        for (int i = 0; i < (int)cap; i++) {
            memcpy(obs[i].bssid, recs[i].bssid, 6);
            snprintf(obs[i].ssid, sizeof obs[i].ssid, "%s", (const char *)recs[i].ssid);
            obs[i].channel = recs[i].primary;
            obs[i].rssi = recs[i].rssi;
        }
        mm_feed_scan(s_mm, obs, (int)cap, s_bssid_ok ? s_bssid : nullptr);
    }
    s_scanning = false;
    s_scan_us = now;
    nucleo_app_request_draw();
}

// ── SD persistence ────────────────────────────────────────────────────────────
static void map_save(void)
{
    if (!s_mm) return;
    uint8_t buf[2048];
    int n = mm_serialize(s_mm, buf, (int)sizeof buf);
    if (n <= 0) return;
    mkdir("/sd/system", 0775);
    mkdir("/sd/system/config", 0775);
    FILE *f = fopen(MM_SAVE_PATH, "wb");
    if (!f) return;
    fwrite(buf, 1, (size_t)n, f);
    fclose(f);
    s_saved_until_us = esp_timer_get_time() + 1500000;
    nucleo_audio_tone(2400, 50, 50);
}

static void map_load(void)
{
    if (!s_mm) return;
    FILE *f = fopen(MM_SAVE_PATH, "rb");
    if (!f) return;
    uint8_t buf[2048];
    int n = (int)fread(buf, 1, sizeof buf, f);
    fclose(f);
    if (n > 0) mm_deserialize(s_mm, buf, n);
}

// ── Mode & radio management ───────────────────────────────────────────────────
static void set_hint(void)
{
    if (!s_mm) return;
    if (nucleo_app_two_screens()) {
        nucleo_app_set_hint(TR5("mappa sullo schermo grande  M:modo",
                                "map on big screen  M:mode",
                                "mapa en pantalla grande  M:modo",
                                "carte sur grand ecran  M:mode",
                                "Karte auf grossem Schirm  M:Mod"));
    } else if (s_mm->mode == MM_MODE_SCAN) {
        nucleo_app_set_hint(TR5("frecce muovi  OK scan  X muro  M live",
                                "arrows move  OK scan  X wall  M live",
                                "flechas mov.  OK scan  X muro  M live",
                                "fleches boug. OK scan  X mur  M live",
                                "Pfeile geh  OK Scan  X Wand  M Live"));
    } else {
        nucleo_app_set_hint(TR5("M scan  su/giu sens.  OK cal  S salva",
                                "M scan  up/dn sens.  OK cal  S save",
                                "M scan  ar/ab sens.  OK cal  S guard",
                                "M scan  h/b sens.  OK cal  S sauv",
                                "M Scan  auf/ab Empf.  OK Kal  S sp."));
    }
}

static void apply_mode_radio(int64_t now)
{
    if (!s_mm) return;
    if (s_mm->mode == MM_MODE_SCAN) {
        csi_disable();
        pump_close();
        scan_start(now);
    } else {
        scan_abort();
        s_retry_us = 0;   // arm CSI immediately on next link_check
    }
    set_hint();
    nucleo_app_request_draw();
}

static void link_check(int64_t now)
{
    if (!s_mm) return;
    if (now - s_retry_us < 1000000 && s_status == MM_ST_OK) return;
    s_retry_us = now;

    if (nucleo_wifiatk_sniffer_running()) {
        s_ps_saved = false;
        scan_abort();
        csi_disable();
        pump_close();
        s_status = MM_ST_BUSY;
        return;
    }

    wifi_ap_record_t ap;
    if (esp_wifi_sta_get_ap_info(&ap) == ESP_OK) {
        snprintf(s_ssid, sizeof s_ssid, "%s", (const char *)ap.ssid);
        if (!s_bssid_ok || memcmp(ap.bssid, s_bssid, 6) != 0) {
            memcpy(s_bssid, ap.bssid, 6);
            s_bssid_ok = true;
            pd_calibrate(&s_pd, now_ms());
        }
    } else {
        s_bssid_ok = false;
        s_ssid[0] = 0;
    }

    if (s_mm->mode == MM_MODE_SCAN) {
        // SCAN mode works even without being joined to a router (active sweep sees all nearby APs).
        s_status = MM_ST_OK;
        return;
    }

    // LIVE mode requires an associated router for CSI echo traffic.
    if (!s_bssid_ok) { pump_close(); s_status = MM_ST_NOWIFI; return; }
    if (!s_csi_on && !(s_csi_on = csi_enable())) { s_status = MM_ST_NOCSI; return; }
    if (s_sock < 0) pump_open();
    s_status = MM_ST_OK;
}

static bool poll(void)
{
    if (!s_mm) return false;
    int64_t now = esp_timer_get_time();
    if (now - s_last_us < 80000) {
        if (s_mm->mode == MM_MODE_LIVE && s_status == MM_ST_OK) pump_tick(now);
        return false;
    }
    s_last_us = now;
    link_check(now);

    if (s_mm->mode == MM_MODE_SCAN) {
        scan_harvest(now);
        if (!s_scanning && s_status == MM_ST_OK && now - s_scan_us >= 3000000) {
            scan_start(now);
        }
        return true;
    }

    // MM_MODE_LIVE
    if (s_faro_new) {
        s_faro_ready = false;
        pd_init(&s_faro, s_thr, now_ms());
        s_faro_frames = 0;
        s_faro_ready = true;
        s_faro_new = false;
    }
    if (s_status == MM_ST_OK) pump_tick(now);

    if (now - s_rate_us >= 1000000) {
        s_rate = (int)(s_pd.frames - s_rate_frames);
        s_rate_frames = s_pd.frames;
        s_faro_rate = faro_fresh() ? (int)(s_faro.frames - s_faro_frames) : 0;
        s_faro_frames = s_faro.frames;
        s_rate_us = now;
    }

    if (s_status == MM_ST_OK) {
        uint32_t t = now_ms();
        pd_step(&s_pd, t);
        if (faro_fresh()) pd_step(&s_faro, t);
        mm_step_live(s_mm, &s_pd, faro_fresh() ? &s_faro : nullptr, t);
    }
    return true;
}

// ── Input ─────────────────────────────────────────────────────────────────────
static void toggle_mode(void)
{
    if (!s_mm) return;
    mm_toggle_mode(s_mm);
    nucleo_audio_tone(s_mm->mode == MM_MODE_LIVE ? 2000 : 1400, 40, 45);
    apply_mode_radio(esp_timer_get_time());
}

static void on_tab(void) { toggle_mode(); }

static void on_key(int key, char ch)
{
    if (!s_mm) return;
    int64_t now = esp_timer_get_time();

    if (key == NK_CHAR && (ch == 'm' || ch == 'M')) { toggle_mode(); return; }
    if (key == NK_CHAR && (ch == 's' || ch == 'S')) { map_save(); nucleo_app_request_draw(); return; }
    if (key == NK_CHAR && (ch == 'r' || ch == 'R')) {
        mm_reset_map(s_mm);
        nucleo_audio_tone(900, 60, 45);
        nucleo_app_request_draw();
        return;
    }

    if (s_mm->mode == MM_MODE_SCAN) {
        int dx = 0, dy = 0;
        if (key == NK_UP    || (key == NK_CHAR && (ch == 'i' || ch == 'I'))) dy = -1;
        else if (key == NK_DOWN  || (key == NK_CHAR && (ch == 'k' || ch == 'K'))) dy = +1;
        else if (key == NK_LEFT  || (key == NK_CHAR && (ch == 'j' || ch == 'J'))) dx = -1;
        else if (key == NK_RIGHT || (key == NK_CHAR && (ch == 'l' || ch == 'L'))) dx = +1;
        if (dx || dy) {
            if (mm_move(s_mm, dx, dy)) scan_start(now);
        } else if (key == NK_ENTER) {
            scan_start(now);
        } else if (key == NK_CHAR && (ch == 'x' || ch == 'X')) {
            mm_toggle_wall(s_mm, s_mm->cur_x, s_mm->cur_y);
        }
    } else {
        // MM_MODE_LIVE
        bool plus  = (key == NK_UP)   || (key == NK_CHAR && ch == '+');
        bool minus = (key == NK_DOWN) || (key == NK_CHAR && ch == '-');
        if (plus || minus) {
            float t = s_thr - (plus ? 0.05f : -0.05f);
            s_thr = t < 0.05f ? 0.05f : t > 0.95f ? 0.95f : t;
            s_pd.thr = s_faro.thr = s_thr;
        } else if (key == NK_ENTER || (key == NK_CHAR && (ch == 'c' || ch == 'C'))) {
            uint32_t t = now_ms();
            pd_calibrate(&s_pd, t);
            if (s_faro_ready) pd_calibrate(&s_faro, t);
        }
    }
    nucleo_app_request_draw();
}

// ── Lifecycle & Rendering ─────────────────────────────────────────────────────
static mm_view_model_t make_model(void)
{
    mm_view_model_t vm = {};
    vm.mm = s_mm;
    vm.pd = &s_pd;
    vm.faro = faro_fresh() ? &s_faro : nullptr;
    vm.status = s_status;
    vm.now_ms = now_ms();
    vm.csi_rate = s_rate;
    vm.faro_rate = s_faro_rate;
    vm.scanning = s_scanning;
    vm.saved_flash = esp_timer_get_time() < s_saved_until_us;
    vm.ssid = s_ssid;
    return vm;
}

static void on_enter(void)
{
    mm_init(s_mm);
    map_load();
    pd_init(&s_pd, s_thr, now_ms());
    s_bssid_ok = false; s_csi_on = false; s_scanning = false;
    s_faro_ready = false; s_faro_new = false; s_faro_rate = 0;
    s_rate = 0; s_rate_frames = 0; s_saved_until_us = 0;
    s_last_us = s_rate_us = s_scan_us = esp_timer_get_time();
    s_retry_us = 0;
    link_check(s_last_us);
    apply_mode_radio(s_last_us);
    nucleo_app_set_tab_handler(on_tab);
    nucleo_app_set_keep_awake(true);
    nucleo_app_set_poll_handler(poll);
    nucleo_app_request_draw();
}

static void on_exit(void)
{
    scan_abort();
    csi_disable();
    pump_close();
    s_bssid_ok = false;
}

static void on_draw(void)
{
    static int s_two = -1;
    if (s_two != (int)nucleo_app_two_screens()) {
        s_two = nucleo_app_two_screens();
        set_hint();
    }
    mm_view_model_t vm = make_model();
    int top = nucleo_app_content_top(), h = nucleo_app_content_height();
    if (s_two) mm_draw_guide(d, top, h, vm);
    else mm_draw_compact(d, top, h, vm);
}

static void on_draw_large(void)
{
    static int64_t s_next_us;
    static unsigned s_gen;
    int64_t now = esp_timer_get_time();
    if (now < s_next_us && s_gen == nucleo_app_repaint_gen()) return;
    s_next_us = now + 160000;
    s_gen = nucleo_app_repaint_gen();

    mm_view_model_t vm = make_model();
    M5Canvas *c = nucleo_screen_wide(320);
    if (c) {
        for (int oy = 0; oy < 240; oy += c->height()) {
            mm_draw_large(*c, oy, vm);
            int h = 240 - oy < c->height() ? 240 - oy : c->height();
            d.setClipRect(0, oy, 320, h);
            c->pushSprite(0, oy);
            d.clearClipRect();
        }
    } else {
        mm_draw_large(d, 0, vm);
    }

    nucleo_touch_clear();
    nucleo_touch_add(0, 0, 50, 36, NK_BACK, 0);
    nucleo_touch_add(MM_LG_MODE_X, MM_LG_MODE_Y, MM_LG_MODE_W, MM_LG_MODE_H, NK_CHAR, 'm');
    nucleo_touch_add(MM_LG_BTN_X(0), MM_LG_BTN_Y, MM_LG_BTN_W, MM_LG_BTN_H, NK_CHAR, 'm');
    nucleo_touch_add(MM_LG_BTN_X(1), MM_LG_BTN_Y, MM_LG_BTN_W, MM_LG_BTN_H, NK_ENTER, 0);
    nucleo_touch_add(MM_LG_BTN_X(2), MM_LG_BTN_Y, MM_LG_BTN_W, MM_LG_BTN_H, NK_CHAR, 's');
    nucleo_touch_add(MM_LG_BTN_X(3), MM_LG_BTN_Y, MM_LG_BTN_W, MM_LG_BTN_H, NK_CHAR, 'r');
    nucleo_touch_commit();
}

extern "C" void nucleo_register_minimap(void)
{
    static const nucleo_app_def_t app = {
        "minimap", "Minimap", "Security",
        "Wi-Fi wall/hotspot scanner & live CSI presence minimap",
        'M', 0x5FEB, on_enter, on_key, nullptr, on_draw, on_exit, 0, s_ram, on_draw_large
    };
    nucleo_app_register(&app);
}
