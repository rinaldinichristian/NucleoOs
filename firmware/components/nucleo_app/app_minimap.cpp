// app_minimap.cpp — Security > Minimap: gyro-steered 2D videogame radar & forward 3D point cloud.
//
// Fuses ALL Cardputer hardware & reachable network nodes:
//  - BMI270 3-axis gyroscope (opt-in while open) -> live 360-deg heading rotation in 2D & 3D!
//  - BMI270 accelerometer -> automatic step dead-reckoning, self-motion gating & 3D pitch tilt
//  - Wi-Fi CSI 52 L-LTF tones -> human presence detection + directional multipath wall scanning
//  - Promiscuous multi-node listener + mDNS/SSDP/subnet LAN probes -> all APs & moving devices
//  - Faro ESP-NOW beacon ("NCSI") -> second-angle CSI triangulation
//  - Microphone -> ambient acoustic presence fusion & sonar ripple
#include "nucleo_app.h"
#include "launcher_theme.h"
#include "app_gfx.h"
#include "minimap_core.h"
#include "minimap_view.h"
#include "presence_detect.h"
#include <M5GFX.h>
#include <math.h>
#include <string.h>
#include <stdio.h>
#include <sys/stat.h>
#include "esp_timer.h"
#include "esp_wifi.h"
#include "esp_netif.h"
#include "lwip/sockets.h"
#include "lwip/inet_chksum.h"
extern "C" {
#include "nucleo_wifiatk.h"
#include "nucleo_i18n.h"
#include "nucleo_touch.h"
#include "nucleo_audio.h"
#include "nucleo_imu.h"
#include "nucleo_mic.h"
}

M5Canvas *nucleo_screen_wide(int w);

#define MM_SAVE_PATH   "/sd/system/config/minimap.bin"
#define MM_FARO_MAGIC  "NCSI"
#define MM_FARO_TTL_MS 3000
#define MM_RXQ_LEN     16

static mm_state_t *s_mm = nullptr;
static const nucleo_app_ram_t s_ram[] = {
    { (void **)&s_mm, sizeof(mm_state_t) },
    { nullptr, 0 }
};

typedef struct {
    uint8_t mac[6];
    uint8_t kind;
    int8_t  rssi;
    uint8_t ch;
    uint8_t spread_q;
} mm_rx_item_t;

static volatile mm_rx_item_t s_rxq[MM_RXQ_LEN];
static volatile uint32_t     s_rx_wr, s_rx_rd;

static pd_state_t s_pd, s_faro;
static uint8_t    s_bssid[6], s_faro_mac[6], s_my_mac[6];
static volatile bool s_bssid_ok, s_faro_ready, s_faro_new;
static volatile uint32_t s_faro_seen_ms;
static bool       s_csi_on, s_promisc, s_ps_saved, s_scanning;
static wifi_ps_type_t s_ps_prev = WIFI_PS_MIN_MODEM;
static mm_status_t s_status = MM_ST_NOWIFI;
static float      s_thr = 0.35f;
static int64_t    s_last_us, s_gyro_us, s_rate_us, s_retry_us, s_ping_us, s_scan_us, s_probe_us, s_saved_until_us;
static uint32_t   s_rate_frames;
static int        s_rate;
static int        s_sock_icmp = -1, s_sock_udp = -1;
static uint32_t   s_gw, s_my_ip, s_my_mask;
static uint16_t   s_ping_seq;
static uint8_t    s_sweep_host = 1;
static bool       s_imu_ok, s_gyro_ok, s_mic_ok;
static unsigned   s_last_steps;

static uint32_t now_ms(void) { return (uint32_t)(esp_timer_get_time() / 1000); }
static bool faro_fresh(void) { return s_faro_ready && (now_ms() - s_faro_seen_ms < MM_FARO_TTL_MS); }

static void IRAM_ATTR rxq_push(const uint8_t mac[6], uint8_t kind, int8_t rssi, uint8_t ch, uint8_t spread_q)
{
    uint32_t w = s_rx_wr;
    if (w - s_rx_rd >= MM_RXQ_LEN) return;
    volatile mm_rx_item_t *it = &s_rxq[w & (MM_RXQ_LEN - 1)];
    for (int i = 0; i < 6; i++) it->mac[i] = mac[i];
    it->kind = kind; it->rssi = rssi; it->ch = ch; it->spread_q = spread_q;
    s_rx_wr = w + 1;
}

static uint8_t IRAM_ATTR csi_spread_q(const int8_t *b, int len, bool first_word_invalid)
{
    int n = len / 2 < 64 ? len / 2 : 64;
    if (n < 16) return 0;
    float sum = 0, sum2 = 0;
    int cnt = 0;
    for (int i = first_word_invalid ? 2 : 0; i < n; i += 2) {
        int k = i < 32 ? i : i - 64;
        if (k == 0 || k > 26 || k < -26) continue;
        float im = b[2 * i], re = b[2 * i + 1];
        float a = sqrtf(re * re + im * im);
        sum += a; sum2 += a * a; cnt++;
    }
    if (cnt < 6 || sum < 1e-2f) return 0;
    float mean = sum / (float)cnt;
    float var = sum2 / (float)cnt - mean * mean;
    if (var < 0) var = 0;
    int q = (int)((sqrtf(var) / mean) * 255.0f);
    return q < 0 ? 0 : q > 255 ? 255 : (uint8_t)q;
}

static bool IRAM_ATTR has_magic(const uint8_t *p, int n)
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
        if ((s_pd.frames & 7u) == 0) {
            rxq_push(info->mac, MM_NODE_ROUTER, info->rx_ctrl.rssi, info->rx_ctrl.channel,
                     csi_spread_q(info->buf, info->len, info->first_word_invalid));
        }
    } else if (s_faro_ready && !memcmp(info->mac, s_faro_mac, 6)) {
        s_faro_seen_ms = now_ms();
        pd_feed(&s_faro, info->buf, info->len, info->rx_ctrl.rssi, info->first_word_invalid);
    } else if (!s_faro_new && has_magic(info->payload, info->payload_len)) {
        memcpy(s_faro_mac, info->mac, 6);
        s_faro_seen_ms = now_ms();
        s_faro_new = true;
    } else if (memcmp(info->mac, s_my_mac, 6) != 0) {
        uint8_t kind = (s_bssid_ok && !memcmp(info->mac, s_bssid, 6)) ? MM_NODE_ROUTER : MM_NODE_STA;
        rxq_push(info->mac, kind, info->rx_ctrl.rssi, info->rx_ctrl.channel,
                 csi_spread_q(info->buf, info->len, info->first_word_invalid));
    }
}

static void IRAM_ATTR promisc_cb(void *buf, wifi_promiscuous_pkt_type_t type)
{
    if (!buf || (type != WIFI_PKT_MGMT && type != WIFI_PKT_DATA)) return;
    const wifi_promiscuous_pkt_t *pkt = (const wifi_promiscuous_pkt_t *)buf;
    if (pkt->rx_ctrl.sig_len < 24) return;
    const uint8_t *hdr = pkt->payload;
    const uint8_t *sa = hdr + 10;
    if ((sa[0] & 0x01) || !memcmp(sa, s_my_mac, 6)) return;
    uint8_t fc_sub = (hdr[0] >> 4) & 0x0F;
    uint8_t kind = (s_bssid_ok && !memcmp(sa, s_bssid, 6)) ? MM_NODE_ROUTER
                 : (type == WIFI_PKT_MGMT && (fc_sub == 8 || fc_sub == 5)) ? MM_NODE_AP : MM_NODE_STA;
    rxq_push(sa, kind, pkt->rx_ctrl.rssi, pkt->rx_ctrl.channel, 0);
}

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

static void net_close(void)
{
    if (s_sock_icmp >= 0) { close(s_sock_icmp); s_sock_icmp = -1; }
    if (s_sock_udp >= 0)  { close(s_sock_udp);  s_sock_udp = -1; }
}

static void net_open(void)
{
    net_close();
    esp_netif_ip_info_t ip;
    esp_netif_t *sta = esp_netif_get_handle_from_ifkey("WIFI_STA_DEF");
    if (!sta || esp_netif_get_ip_info(sta, &ip) != ESP_OK || !ip.gw.addr) return;
    s_gw = ip.gw.addr; s_my_ip = ip.ip.addr; s_my_mask = ip.netmask.addr;
    s_sock_icmp = socket(AF_INET, SOCK_RAW, IPPROTO_ICMP);
    if (s_sock_icmp >= 0) fcntl(s_sock_icmp, F_SETFL, fcntl(s_sock_icmp, F_GETFL, 0) | O_NONBLOCK);
    s_sock_udp = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    if (s_sock_udp >= 0) fcntl(s_sock_udp, F_SETFL, fcntl(s_sock_udp, F_GETFL, 0) | O_NONBLOCK);
}

static void send_icmp(uint32_t dst_ip)
{
    if (s_sock_icmp < 0 || !dst_ip) return;
    struct { uint8_t type, code; uint16_t sum, id, seq; uint8_t pad[28]; } pkt = {};
    pkt.type = 8; pkt.id = htons(0x4E4D); pkt.seq = htons(++s_ping_seq);
    pkt.sum = inet_chksum(&pkt, sizeof pkt);
    struct sockaddr_in to = {};
    to.sin_family = AF_INET; to.sin_addr.s_addr = dst_ip;
    sendto(s_sock_icmp, &pkt, sizeof pkt, 0, (struct sockaddr *)&to, sizeof to);
}

static void pump_tick(int64_t now)
{
    if (s_sock_icmp < 0 || now - s_ping_us < 20000) return;
    s_ping_us = now;
    send_icmp(s_gw);
    uint8_t rx[96];
    while (recv(s_sock_icmp, rx, sizeof rx, 0) > 0) {}
}

static void lan_probe_tick(int64_t now)
{
    if (now - s_probe_us < 500000) return;
    s_probe_us = now;
    if (s_sock_icmp >= 0 && s_my_ip && s_my_mask) {
        uint32_t host = htonl(ntohl(s_my_ip & s_my_mask) | (uint32_t)s_sweep_host);
        if (host != s_my_ip && host != s_gw) send_icmp(host);
        s_sweep_host = (s_sweep_host >= 254) ? 1 : (uint8_t)(s_sweep_host + 1);
    }
    if (s_sock_udp >= 0 && (s_sweep_host & 7) == 0) {
        static const uint8_t mdns_q[] = {
            0,0, 0,0, 0,1, 0,0, 0,0, 0,0,
            9,'_','s','e','r','v','i','c','e','s',
            7,'_','d','n','s','-','s','d', 4,'_','u','d','p', 5,'l','o','c','a','l', 0,
            0,12, 0,1
        };
        struct sockaddr_in m = {};
        m.sin_family = AF_INET; m.sin_port = htons(5353); m.sin_addr.s_addr = htonl(0xE00000FB);
        sendto(s_sock_udp, mdns_q, sizeof mdns_q, 0, (struct sockaddr *)&m, sizeof m);
    }
}

static void scan_abort(void) { if (s_scanning) { esp_wifi_scan_stop(); s_scanning = false; } }

static void scan_start(int64_t now)
{
    if (s_scanning || nucleo_wifiatk_sniffer_running()) return;
    if (s_csi_on) csi_disable();
    wifi_scan_config_t sc = {};
    sc.show_hidden = true; sc.scan_type = WIFI_SCAN_TYPE_ACTIVE;
    sc.scan_time.active.min = 30; sc.scan_time.active.max = 70;
    if (esp_wifi_scan_start(&sc, false) == ESP_OK) { s_scanning = true; s_scan_us = now; }
}

static void scan_harvest(int64_t now)
{
    if (!s_scanning || !s_mm || now - s_scan_us < 850000) return;
    uint16_t num = 0;
    if (esp_wifi_scan_get_ap_num(&num) != ESP_OK) { s_scanning = false; return; }
    if (num == 0 && now - s_scan_us < 2400000) return;
    uint16_t cap = num > MM_MAX_NODES ? MM_MAX_NODES : num;
    wifi_ap_record_t recs[MM_MAX_NODES];
    mm_scan_obs_t obs[MM_MAX_NODES];
    if (cap > 0 && esp_wifi_scan_get_ap_records(&cap, recs) == ESP_OK) {
        for (int i = 0; i < (int)cap; i++) {
            memcpy(obs[i].bssid, recs[i].bssid, 6);
            obs[i].ssid[0] = 0;
            obs[i].channel = recs[i].primary; obs[i].rssi = recs[i].rssi;
        }
        mm_feed_scan(s_mm, obs, (int)cap, s_bssid_ok ? s_bssid : nullptr, now_ms());
    }
    s_scanning = false; s_scan_us = now;
    if (s_mm->mode == MM_MODE_AUTO) s_retry_us = 0;
    nucleo_app_request_draw();
}

static void map_save(void)
{
    if (!s_mm) return;
    uint8_t buf[2560];
    int n = mm_serialize(s_mm, buf, (int)sizeof buf);
    if (n <= 0) return;
    mkdir("/sd/system", 0775); mkdir("/sd/system/config", 0775);
    FILE *f = fopen(MM_SAVE_PATH, "wb");
    if (!f) return;
    fwrite(buf, 1, (size_t)n, f); fclose(f);
    s_saved_until_us = esp_timer_get_time() + 1500000;
    nucleo_audio_tone(2400, 50, 50);
}

static void map_load(void)
{
    if (!s_mm) return;
    FILE *f = fopen(MM_SAVE_PATH, "rb");
    if (!f) return;
    uint8_t buf[2560];
    int n = (int)fread(buf, 1, sizeof buf, f); fclose(f);
    if (n > 0) mm_deserialize(s_mm, buf, n);
}

static void set_hint(void)
{
    if (!s_mm) return;
    nucleo_app_set_hint(s_mm->show_legend ? "H:close  ESC:exit"
                      : s_mm->view == MM_VIEW_3D ? "V:2D F:filter H:leg M:mode"
                      : "V:3D F:filter H:leg M:mode");
}

static void apply_mode_radio(int64_t now)
{
    if (!s_mm) return;
    if (s_mm->mode == MM_MODE_SCAN) { csi_disable(); net_close(); scan_start(now); }
    else { scan_abort(); s_retry_us = 0; }
    set_hint();
    nucleo_app_request_draw();
}

static void link_check(int64_t now)
{
    if (!s_mm) return;
    if (now - s_retry_us < 1000000 && s_status == MM_ST_OK && (s_mm->mode == MM_MODE_SCAN || s_csi_on || s_scanning)) return;
    s_retry_us = now;
    if (nucleo_wifiatk_sniffer_running()) {
        s_ps_saved = false; scan_abort(); csi_disable(); net_close(); s_status = MM_ST_BUSY; return;
    }
    wifi_ap_record_t ap;
    if (esp_wifi_sta_get_ap_info(&ap) == ESP_OK) {
        if (!s_bssid_ok || memcmp(ap.bssid, s_bssid, 6) != 0) {
            memcpy(s_bssid, ap.bssid, 6); s_bssid_ok = true; pd_calibrate(&s_pd, now_ms());
        }
    } else { s_bssid_ok = false; }
    if (s_mm->mode == MM_MODE_SCAN || s_scanning) { s_status = MM_ST_OK; return; }
    if (!s_csi_on && !(s_csi_on = csi_enable())) { s_status = MM_ST_NOCSI; return; }
    if (s_bssid_ok && s_sock_icmp < 0) net_open();
    s_status = s_bssid_ok ? MM_ST_OK : MM_ST_NOWIFI;
}

static bool poll(void)
{
    if (!s_mm) return false;
    int64_t now = esp_timer_get_time();

    // High-rate (~30 Hz) BMI270 gyroscope heading integration for smooth real-time turning!
    if (s_gyro_ok && now - s_gyro_us >= 30000) {
        float dt_s = (float)(now - s_gyro_us) / 1e6f;
        if (dt_s > 0.25f) dt_s = 0.03f;
        s_gyro_us = now;
        float yaw_dps = 0;
        if (nucleo_imu_yaw_rate_dps(&yaw_dps) && fabsf(yaw_dps) > 0.1f) {
            mm_steer(s_mm, yaw_dps * dt_s * 0.01745329f);
        }
    }

    if (now - s_last_us < 80000) {
        if (s_mm->mode != MM_MODE_SCAN && !s_scanning && s_status == MM_ST_OK) pump_tick(now);
        return false;
    }
    s_last_us = now;
    uint32_t t = now_ms();
    link_check(now);

    while (s_rx_rd != s_rx_wr) {
        volatile mm_rx_item_t *it = &s_rxq[s_rx_rd & (MM_RXQ_LEN - 1)];
        uint8_t mac[6]; for (int i = 0; i < 6; i++) mac[i] = it->mac[i];
        uint8_t kind = it->kind, ch = it->ch, sq = it->spread_q;
        int8_t rssi = it->rssi;
        s_rx_rd = s_rx_rd + 1;
        mm_feed_radio_node(s_mm, mac, (mm_node_kind_t)kind, rssi, ch, t);
        if (sq > 0) mm_feed_csi_spread(s_mm, mac, (float)sq / 255.0f, rssi, t);
    }

    bool imu_moving = false;
    if (s_imu_ok) {
        nucleo_imu_sample();
        imu_moving = nucleo_imu_energy() > 0.16f;
        unsigned st = nucleo_imu_steps();
        if (st > s_last_steps) {
            unsigned delta = st - s_last_steps;
            if (delta > 4) delta = 4;
            for (unsigned i = 0; i < delta; i++) mm_imu_step(s_mm, 0.65f);
            s_last_steps = st;
            if (s_mm->mode == MM_MODE_SCAN) scan_start(now);
        }
        // In 3D view, tilting the Cardputer up/down adjusts vertical look pitch naturally!
        float tx = 0, ty = 0;
        if (s_mm->view == MM_VIEW_3D && nucleo_imu_tilt(&tx, &ty) && fabsf(ty) > 0.12f) {
            float p = 0.34f + ty * 0.45f;
            s_mm->cam_pitch = p < 0.12f ? 0.12f : p > 0.90f ? 0.90f : p;
        }
    }

    uint8_t mic_lvl = 0;
    if (s_mic_ok) {
        int16_t pcm[64];
        if (nucleo_mic_read(pcm, 64, 2) > 0) mic_lvl = (uint8_t)nucleo_mic_level();
    }

    if (s_scanning) scan_harvest(now);
    else if (s_mm->mode == MM_MODE_SCAN && s_status == MM_ST_OK && now - s_scan_us >= 3000000) scan_start(now);
    else if (s_mm->mode == MM_MODE_AUTO && s_status == MM_ST_OK && now - s_scan_us >= 10000000) scan_start(now);

    if (s_mm->mode != MM_MODE_SCAN && !s_scanning) {
        if (s_faro_new) {
            s_faro_ready = false; pd_init(&s_faro, s_thr, t); s_faro_ready = true; s_faro_new = false;
        }
        if (s_status == MM_ST_OK) { pump_tick(now); lan_probe_tick(now); }
        if (now - s_rate_us >= 1000000) {
            s_rate = (int)(s_pd.frames - s_rate_frames);
            s_rate_frames = s_pd.frames;
            s_rate_us = now;
        }
        if (s_status == MM_ST_OK) {
            pd_step(&s_pd, t);
            if (faro_fresh()) pd_step(&s_faro, t);
        }
    }

    mm_step(s_mm, (s_status == MM_ST_OK) ? &s_pd : nullptr,
            faro_fresh() ? &s_faro : nullptr, mic_lvl, imu_moving, t);
    return true;
}

static void cycle_mode(void)
{
    if (!s_mm) return;
    mm_cycle_mode(s_mm);
    nucleo_audio_tone(1400 + (int)s_mm->mode * 350, 40, 45);
    apply_mode_radio(esp_timer_get_time());
}

static void toggle_view(void)
{
    if (!s_mm) return;
    mm_toggle_view(s_mm);
    nucleo_audio_tone(s_mm->view == MM_VIEW_3D ? 2200 : 1600, 35, 40);
    set_hint();
    nucleo_app_request_draw();
}

static void on_tab(void) { cycle_mode(); }

// Intercept NK_LEFT so the left arrow steers left instead of closing the app!
static bool on_back(int key)
{
    if (!s_mm) return false;
    if (key == NK_LEFT) {
        mm_steer(s_mm, -0.22f);
        nucleo_app_request_draw();
        return true;
    }
    if (s_mm->show_legend) {
        s_mm->show_legend = false;
        set_hint();
        nucleo_app_request_draw();
        return true;
    }
    return false;
}

static void on_key(int key, char ch)
{
    if (!s_mm) return;
    int64_t now = esp_timer_get_time();

    if (key == NK_CHAR && (ch == 'h' || ch == 'H' || ch == '?')) {
        s_mm->show_legend = !s_mm->show_legend;
        set_hint(); nucleo_app_request_draw(); return;
    }
    if (s_mm->show_legend) { s_mm->show_legend = false; set_hint(); nucleo_app_request_draw(); return; }
    if (key == NK_CHAR && (ch == 'v' || ch == 'V' || ch == '2' || ch == '3')) {
        if (ch == '2') mm_set_view(s_mm, MM_VIEW_2D);
        else if (ch == '3') mm_set_view(s_mm, MM_VIEW_3D);
        else toggle_view();
        set_hint(); nucleo_app_request_draw(); return;
    }
    if (key == NK_CHAR && (ch == 'f' || ch == 'F')) {
        mm_cycle_filter(s_mm);
        nucleo_audio_tone(1800, 30, 40);
        nucleo_app_request_draw();
        return;
    }
    if (key == NK_CHAR && (ch == 'm' || ch == 'M')) { cycle_mode(); return; }
    if (key == NK_CHAR && (ch == 's' || ch == 'S')) { map_save(); nucleo_app_request_draw(); return; }
    if (key == NK_CHAR && (ch == 'r' || ch == 'R')) { mm_reset_map(s_mm); nucleo_audio_tone(900, 60, 45); nucleo_app_request_draw(); return; }
    if (key == NK_CHAR && (ch == 'c' || ch == 'C')) {
        uint32_t t = now_ms(); pd_calibrate(&s_pd, t); if (s_faro_ready) pd_calibrate(&s_faro, t);
        nucleo_app_request_draw(); return;
    }
    if (key == NK_CHAR && (ch == 'x' || ch == 'X')) { mm_toggle_wall(s_mm, s_mm->cur_x, s_mm->cur_y); nucleo_app_request_draw(); return; }

    if (key == NK_CHAR && (ch == 'j' || ch == 'J')) mm_steer(s_mm, -0.22f);
    else if (key == NK_RIGHT || (key == NK_CHAR && (ch == 'l' || ch == 'L'))) mm_steer(s_mm, +0.22f);
    else if (key == NK_UP    || (key == NK_CHAR && (ch == 'i' || ch == 'I'))) {
        if (mm_imu_step(s_mm, 0.5f) && s_mm->mode != MM_MODE_LIVE) scan_start(now);
    } else if (key == NK_DOWN || (key == NK_CHAR && (ch == 'k' || ch == 'K'))) {
        if (mm_imu_step(s_mm, -0.5f) && s_mm->mode != MM_MODE_LIVE) scan_start(now);
    } else if (key == NK_ENTER) {
        if (s_mm->mode == MM_MODE_LIVE) pd_calibrate(&s_pd, now_ms());
        else scan_start(now);
    }
    nucleo_app_request_draw();
}

static mm_view_model_t make_model(void)
{
    mm_view_model_t vm = {};
    vm.mm = s_mm; vm.pd = &s_pd; vm.faro = faro_fresh() ? &s_faro : nullptr;
    vm.status = s_status; vm.now_ms = now_ms(); vm.csi_rate = s_rate;
    vm.scanning = s_scanning; vm.saved_flash = esp_timer_get_time() < s_saved_until_us;
    vm.gyro_ok = s_gyro_ok; vm.mic_ok = s_mic_ok; vm.ssid = "";
    return vm;
}

static void on_enter(void)
{
    mm_init(s_mm);
    map_load();
    pd_init(&s_pd, s_thr, now_ms());
    s_rx_wr = 0; s_rx_rd = 0;
    s_bssid_ok = false; s_csi_on = false; s_scanning = false;
    s_faro_ready = false; s_faro_new = false;
    s_rate = 0; s_rate_frames = 0; s_saved_until_us = 0;
    s_last_us = s_gyro_us = s_rate_us = s_scan_us = s_probe_us = esp_timer_get_time();
    s_retry_us = 0;

    s_imu_ok = nucleo_imu_present();
    s_gyro_ok = s_imu_ok && nucleo_imu_gyro_enable(true);
    if (s_imu_ok) { nucleo_imu_recenter(); s_last_steps = nucleo_imu_steps(); }
    s_mic_ok = (nucleo_mic_open(NUCLEO_MIC_RATE) == 0);

    link_check(s_last_us);
    if (s_mm->mode != MM_MODE_LIVE) scan_start(s_last_us);
    else apply_mode_radio(s_last_us);

    set_hint();
    nucleo_app_set_tab_handler(on_tab);
    nucleo_app_set_back_handler(on_back);
    nucleo_app_set_keep_awake(true);
    nucleo_app_set_poll_handler(poll);
    nucleo_app_request_draw();
}

static void on_exit(void)
{
    scan_abort();
    csi_disable();
    net_close();
    if (s_gyro_ok) { nucleo_imu_gyro_enable(false); s_gyro_ok = false; }
    if (s_mic_ok) { nucleo_mic_close(); s_mic_ok = false; }
    s_bssid_ok = false;
}

static void on_draw(void)
{
    static int s_two = -1;
    if (s_two != (int)nucleo_app_two_screens()) { s_two = nucleo_app_two_screens(); set_hint(); }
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
    s_next_us = now + 140000;
    s_gen = nucleo_app_repaint_gen();

    mm_view_model_t vm = make_model();
    M5Canvas *c = nucleo_screen_wide(320);
    if (c) {
        for (int oy = 0; oy < 240; oy += c->height()) {
            mm_draw_large(*c, oy, vm);
            int h = 240 - oy < c->height() ? 240 - oy : c->height();
            d.setClipRect(0, oy, 320, h); c->pushSprite(0, oy); d.clearClipRect();
        }
    } else mm_draw_large(d, 0, vm);

    nucleo_touch_clear();
    nucleo_touch_add(0, 0, 50, 32, NK_BACK, 0);
    nucleo_touch_add(MM_LG_VIEW_X, MM_LG_VIEW_Y, MM_LG_VIEW_W, MM_LG_VIEW_H, NK_CHAR, 'v');
    nucleo_touch_add(MM_LG_MODE_X, MM_LG_MODE_Y, MM_LG_MODE_W, MM_LG_MODE_H, NK_CHAR, 'm');
    static const char bk[4] = { 'v', 'f', 'h', 'r' };
    for (int i = 0; i < 4; i++) nucleo_touch_add(MM_LG_BTN_X(i), MM_LG_BTN_Y, MM_LG_BTN_W, MM_LG_BTN_H, NK_CHAR, bk[i]);
    nucleo_touch_commit();
}

extern "C" void nucleo_register_minimap(void)
{
    static const nucleo_app_def_t app = {
        "minimap", "Minimap", "Security",
        "Gyro-steered 2D/3D Wi-Fi & multi-sensor minimap for walls, devices & moving presences",
        'M', 0x07FF, on_enter, on_key, nullptr, on_draw, on_exit, 0, s_ram, on_draw_large
    };
    nucleo_app_register(&app);
}
