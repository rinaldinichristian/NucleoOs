// app_minimap.cpp — Security > Minimap: 2D tactical videogame minimap & 3D point-cloud scanner.
//
// Automatically fuses ALL available Cardputer sensors and reachable network devices:
//  - Wi-Fi CSI (52 L-LTF tones via presence_detect.c) on router + optional Faro ESP-NOW beacon
//  - Promiscuous multi-node listener (all nearby APs, Wi-Fi clients/STAs & LAN devices)
//  - Active LAN discovery probes (mDNS, SSDP, rotating /24 subnet ICMP sweep) to wake silent devices
//  - Wi-Fi FTM/RTT (802.11mc) Time-of-Flight ranging to any FTM-capable hotspot
//  - Multi-AP active scans for wall/obstacle attenuation ray-casting
//  - BMI270 IMU (Cardputer ADV): automatic step dead-reckoning, self-motion gating & 3D tilt orbit
//  - Microphone (nucleo_mic): ambient acoustic presence fusion & sonar ripple
//
// Keys:
//  - V / 2 / 3 : switch 2D <-> 3D point-cloud view
//  - M / TAB   : cycle AUTO -> SCAN -> LIVE
//  - Arrows    : move on map (2D) / orbit & pitch camera (3D)
//  - OK        : force AP scan (SCAN/AUTO) or recalibrate CSI (LIVE)
//  - X         : toggle manual wall at cursor    S : save to SD    R : reset map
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

M5Canvas *nucleo_screen_wide(int w);   // nucleo_ui.cpp

#define MM_SAVE_PATH   "/sd/system/config/minimap.bin"
#define MM_FARO_MAGIC  "NCSI"
#define MM_FARO_TTL_MS 3000
#define MM_RXQ_LEN     16

// Working map + 3D cloud buffer: 0 static RAM when app is closed.
static mm_state_t *s_mm = nullptr;
static const nucleo_app_ram_t s_ram[] = {
    { (void **)&s_mm, sizeof(mm_state_t) },
    { nullptr, 0 }
};

// Lock-free ISR -> UI ring for overheard radio nodes & CSI multipath spread
typedef struct {
    uint8_t mac[6];
    uint8_t kind;
    int8_t  rssi;
    uint8_t ch;
    uint8_t spread_q;   // 0..255 (0 = no CSI spread attached)
} mm_rx_item_t;

static volatile mm_rx_item_t s_rxq[MM_RXQ_LEN];
static volatile uint32_t     s_rx_wr, s_rx_rd;

// Static CSI detectors (safe for Wi-Fi ISR)
static pd_state_t s_pd, s_faro;
static uint8_t    s_bssid[6], s_faro_mac[6], s_my_mac[6];
static volatile bool s_bssid_ok, s_faro_ready, s_faro_new;
static volatile uint32_t s_faro_seen_ms;
static bool       s_csi_on, s_promisc, s_ps_saved;
static wifi_ps_type_t s_ps_prev = WIFI_PS_MIN_MODEM;
static mm_status_t s_status = MM_ST_NOWIFI;
static char       s_ssid[33];
static float      s_thr = 0.35f;
static int64_t    s_last_us, s_rate_us, s_retry_us, s_ping_us, s_scan_us, s_probe_us, s_saved_until_us;
static uint32_t   s_rate_frames, s_faro_frames;
static int        s_rate, s_faro_rate;
static int        s_sock_icmp = -1, s_sock_udp = -1;
static uint32_t   s_gw, s_my_ip, s_my_mask;
static uint16_t   s_ping_seq;
static uint8_t    s_sweep_host = 1;
static bool       s_scanning;

// FTM/LAN probe indicator
static bool s_lan_active;

// Cardputer hardware sensors (IMU + Mic)
static bool     s_imu_ok, s_mic_ok;
static unsigned s_last_steps;

static uint32_t now_ms(void) { return (uint32_t)(esp_timer_get_time() / 1000); }
static bool faro_fresh(void) { return s_faro_ready && (now_ms() - s_faro_seen_ms < MM_FARO_TTL_MS); }

static void IRAM_ATTR rxq_push(const uint8_t mac[6], uint8_t kind, int8_t rssi, uint8_t ch, uint8_t spread_q)
{
    uint32_t w = s_rx_wr;
    if (w - s_rx_rd >= MM_RXQ_LEN) return;
    volatile mm_rx_item_t *it = &s_rxq[w & (MM_RXQ_LEN - 1)];
    for (int i = 0; i < 6; i++) it->mac[i] = mac[i];
    it->kind = kind;
    it->rssi = rssi;
    it->ch = ch;
    it->spread_q = spread_q;
    s_rx_wr = w + 1;
}

// Fast normalized amplitude spread across L-LTF tones (0..255) for multipath clutter sensing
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
    float cv = sqrtf(var) / mean;   // coefficient of variation (~0.1 open, ~0.45+ heavy multipath)
    int q = (int)(cv * 255.0f);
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
        if ((s_pd.frames & 15u) == 0) {
            uint8_t sq = csi_spread_q(info->buf, info->len, info->first_word_invalid);
            rxq_push(info->mac, MM_NODE_ROUTER, info->rx_ctrl.rssi, info->rx_ctrl.channel, sq);
        }
    } else if (s_faro_ready && !memcmp(info->mac, s_faro_mac, 6)) {
        s_faro_seen_ms = now_ms();
        pd_feed(&s_faro, info->buf, info->len, info->rx_ctrl.rssi, info->first_word_invalid);
    } else if (!s_faro_new && has_magic(info->payload, info->payload_len)) {
        memcpy(s_faro_mac, info->mac, 6);
        s_faro_seen_ms = now_ms();
        s_faro_new = true;
    } else if (memcmp(info->mac, s_my_mac, 6) != 0) {
        // Any other Wi-Fi device / LAN host sending OFDM frames on our channel!
        uint8_t sq = csi_spread_q(info->buf, info->len, info->first_word_invalid);
        uint8_t kind = (s_bssid_ok && !memcmp(info->mac, s_bssid, 6)) ? MM_NODE_ROUTER : MM_NODE_STA;
        rxq_push(info->mac, kind, info->rx_ctrl.rssi, info->rx_ctrl.channel, sq);
    }
}

static void IRAM_ATTR promisc_cb(void *buf, wifi_promiscuous_pkt_type_t type)
{
    if (!buf || (type != WIFI_PKT_MGMT && type != WIFI_PKT_DATA)) return;
    const wifi_promiscuous_pkt_t *pkt = (const wifi_promiscuous_pkt_t *)buf;
    if (pkt->rx_ctrl.sig_len < 24) return;
    const uint8_t *hdr = pkt->payload;
    const uint8_t *sa = hdr + 10;   // 802.11 addr2 = transmitter / source MAC
    if (sa[0] & 0x01) return;       // ignore multicast/broadcast source
    if (!memcmp(sa, s_my_mac, 6)) return;
    uint8_t fc_sub = (hdr[0] >> 4) & 0x0F;
    uint8_t kind = MM_NODE_STA;
    if (s_bssid_ok && !memcmp(sa, s_bssid, 6)) kind = MM_NODE_ROUTER;
    else if (type == WIFI_PKT_MGMT && (fc_sub == 8 || fc_sub == 5)) kind = MM_NODE_AP;   // beacon / probe-resp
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

// ── Network sockets: ICMP router CSI pump + LAN device discovery (mDNS/SSDP/subnet) ─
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
    s_gw = ip.gw.addr;
    s_my_ip = ip.ip.addr;
    s_my_mask = ip.netmask.addr;

    s_sock_icmp = socket(AF_INET, SOCK_RAW, IPPROTO_ICMP);
    if (s_sock_icmp >= 0) {
        int fl = fcntl(s_sock_icmp, F_GETFL, 0);
        fcntl(s_sock_icmp, F_SETFL, fl | O_NONBLOCK);
    }
    s_sock_udp = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    if (s_sock_udp >= 0) {
        int fl = fcntl(s_sock_udp, F_GETFL, 0);
        fcntl(s_sock_udp, F_SETFL, fl | O_NONBLOCK);
    }
}

static void send_icmp(uint32_t dst_ip)
{
    if (s_sock_icmp < 0 || !dst_ip) return;
    struct { uint8_t type, code; uint16_t sum, id, seq; uint8_t pad[28]; } pkt = {};
    pkt.type = 8;
    pkt.id = htons(0x4E4D);
    pkt.seq = htons(++s_ping_seq);
    pkt.sum = inet_chksum(&pkt, sizeof pkt);
    struct sockaddr_in to = {};
    to.sin_family = AF_INET;
    to.sin_addr.s_addr = dst_ip;
    sendto(s_sock_icmp, &pkt, sizeof pkt, 0, (struct sockaddr *)&to, sizeof to);
}

static void pump_tick(int64_t now)
{
    if (s_sock_icmp < 0 || now - s_ping_us < 20000) return;   // 50 Hz gateway echo -> steady CSI
    s_ping_us = now;
    send_icmp(s_gw);
    uint8_t rx[96];
    while (recv(s_sock_icmp, rx, sizeof rx, 0) > 0) {}
}

// Wake silent LAN devices (phones, PCs, TVs, IoT) via mDNS, SSDP & gentle /24 ICMP sweep
static void lan_probe_tick(int64_t now)
{
    if (now - s_probe_us < 500000) return;   // 2 Hz gentle probe
    s_probe_us = now;

    // 1. Rotating subnet ICMP ping (1 host per 0.5 s -> full /24 sweep without congestion)
    if (s_sock_icmp >= 0 && s_my_ip && s_my_mask) {
        uint32_t net = ntohl(s_my_ip & s_my_mask);
        uint32_t host = htonl(net | (uint32_t)s_sweep_host);
        if (host != s_my_ip && host != s_gw) send_icmp(host);
        s_sweep_host = (s_sweep_host >= 254) ? 1 : (uint8_t)(s_sweep_host + 1);
        s_lan_active = true;
    }

    // 2. Every ~4 s send mDNS + SSDP multicast discovery probes
    if (s_sock_udp >= 0 && (s_sweep_host & 7) == 0) {
        // Minimal DNS query for _services._dns-sd._udp.local PTR
        static const uint8_t mdns_q[] = {
            0x00,0x00, 0x00,0x00, 0x00,0x01, 0x00,0x00, 0x00,0x00, 0x00,0x00,
            9,'_','s','e','r','v','i','c','e','s',
            7,'_','d','n','s','-','s','d',
            4,'_','u','d','p', 5,'l','o','c','a','l', 0x00,
            0x00,0x0C, 0x00,0x01
        };
        struct sockaddr_in m = {};
        m.sin_family = AF_INET;
        m.sin_port = htons(5353);
        m.sin_addr.s_addr = htonl(0xE00000FB);   // 224.0.0.251
        sendto(s_sock_udp, mdns_q, sizeof mdns_q, 0, (struct sockaddr *)&m, sizeof m);

        static const char ssdp[] =
            "M-SEARCH * HTTP/1.1\r\nHOST: 239.255.255.250:1900\r\nMAN: \"ssdp:discover\"\r\nMX: 1\r\nST: ssdp:all\r\n\r\n";
        struct sockaddr_in ss = {};
        ss.sin_family = AF_INET;
        ss.sin_port = htons(1900);
        ss.sin_addr.s_addr = htonl(0xEFFFFFFA);  // 239.255.255.250
        sendto(s_sock_udp, ssdp, sizeof(ssdp) - 1, 0, (struct sockaddr *)&ss, sizeof ss);
    }
}

// ── Active multi-AP sweep ─────────────────────────────────────────────────────
static void scan_abort(void)
{
    if (s_scanning) { esp_wifi_scan_stop(); s_scanning = false; }
}

static void scan_start(int64_t now)
{
    if (s_scanning || nucleo_wifiatk_sniffer_running()) return;
    // Pause CSI/promiscuous briefly so active all-channel scan works reliably
    if (s_csi_on) csi_disable();
    wifi_scan_config_t sc = {};
    sc.show_hidden = true;
    sc.scan_type = WIFI_SCAN_TYPE_ACTIVE;
    sc.scan_time.active.min = 30;
    sc.scan_time.active.max = 70;
    if (esp_wifi_scan_start(&sc, false) == ESP_OK) {
        s_scanning = true;
        s_scan_us = now;
    }
}

static void scan_harvest(int64_t now)
{
    if (!s_scanning || !s_mm) return;
    if (now - s_scan_us < 850000) return;
    uint16_t num = 0;
    if (esp_wifi_scan_get_ap_num(&num) != ESP_OK) { s_scanning = false; return; }
    if (num == 0 && now - s_scan_us < 2400000) return;
    uint16_t cap = num > MM_MAX_NODES ? MM_MAX_NODES : num;
    wifi_ap_record_t recs[MM_MAX_NODES];
    mm_scan_obs_t obs[MM_MAX_NODES];
    if (cap > 0 && esp_wifi_scan_get_ap_records(&cap, recs) == ESP_OK) {
        for (int i = 0; i < (int)cap; i++) {
            memcpy(obs[i].bssid, recs[i].bssid, 6);
            snprintf(obs[i].ssid, sizeof obs[i].ssid, "%s", (const char *)recs[i].ssid);
            obs[i].channel = recs[i].primary;
            obs[i].rssi = recs[i].rssi;
        }
        mm_feed_scan(s_mm, obs, (int)cap, s_bssid_ok ? s_bssid : nullptr, now_ms());
    }
    s_scanning = false;
    s_scan_us = now;
    // In AUTO mode, immediately re-arm CSI + promiscuous after the sweep finishes
    if (s_mm->mode == MM_MODE_AUTO) {
        s_retry_us = 0;
    }
    nucleo_app_request_draw();
}

// ── SD persistence ────────────────────────────────────────────────────────────
static void map_save(void)
{
    if (!s_mm) return;
    uint8_t buf[2560];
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
    uint8_t buf[2560];
    int n = (int)fread(buf, 1, sizeof buf, f);
    fclose(f);
    if (n > 0) mm_deserialize(s_mm, buf, n);
}

// ── Hint & mode management ────────────────────────────────────────────────────
static void set_hint(void)
{
    if (!s_mm) return;
    if (nucleo_app_two_screens()) {
        nucleo_app_set_hint("Minimap big screen  V:2D/3D  M:mode");
    } else if (s_mm->view == MM_VIEW_3D) {
        nucleo_app_set_hint("V:2D  arrows:orbit  M:mode  S:save");
    } else {
        nucleo_app_set_hint("V:3D  arrows:move  M:mode  X:wall");
    }
}

static void apply_mode_radio(int64_t now)
{
    if (!s_mm) return;
    if (s_mm->mode == MM_MODE_SCAN) {
        csi_disable();
        net_close();
        scan_start(now);
    } else {
        scan_abort();
        s_retry_us = 0;
    }
    set_hint();
    nucleo_app_request_draw();
}

static void link_check(int64_t now)
{
    if (!s_mm) return;
    if (now - s_retry_us < 1000000 && s_status == MM_ST_OK && (s_mm->mode == MM_MODE_SCAN || s_csi_on || s_scanning)) return;
    s_retry_us = now;

    if (nucleo_wifiatk_sniffer_running()) {
        s_ps_saved = false;
        scan_abort();
        csi_disable();
        net_close();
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

    if (s_mm->mode == MM_MODE_SCAN || s_scanning) {
        s_status = MM_ST_OK;
        return;
    }

    if (!s_csi_on && !(s_csi_on = csi_enable())) { s_status = MM_ST_NOCSI; return; }
    if (s_bssid_ok && s_sock_icmp < 0) net_open();
    s_status = s_bssid_ok ? MM_ST_OK : MM_ST_NOWIFI;
}

static bool poll(void)
{
    if (!s_mm) return false;
    int64_t now = esp_timer_get_time();
    if (now - s_last_us < 80000) {
        if (s_mm->mode != MM_MODE_SCAN && !s_scanning && s_status == MM_ST_OK) pump_tick(now);
        return false;
    }
    s_last_us = now;
    uint32_t t = now_ms();
    link_check(now);

    // 1. Drain overheard promiscuous/CSI nodes from lock-free ring buffer
    while (s_rx_rd != s_rx_wr) {
        volatile mm_rx_item_t *it = &s_rxq[s_rx_rd & (MM_RXQ_LEN - 1)];
        uint8_t mac[6];
        for (int i = 0; i < 6; i++) mac[i] = it->mac[i];
        uint8_t kind = it->kind, ch = it->ch, sq = it->spread_q;
        int8_t rssi = it->rssi;
        s_rx_rd = s_rx_rd + 1;
        mm_feed_radio_node(s_mm, mac, (mm_node_kind_t)kind, rssi, ch, t);
        if (sq > 0) mm_feed_csi_spread(s_mm, mac, (float)sq / 255.0f, rssi, t);
    }

    // 2. Poll BMI270 IMU (step dead-reckoning + self-motion gating + 3D tilt orbit)
    bool imu_moving = false;
    if (s_imu_ok) {
        nucleo_imu_sample();
        imu_moving = nucleo_imu_energy() > 0.14f;
        unsigned st = nucleo_imu_steps();
        if (st > s_last_steps) {
            unsigned delta = st - s_last_steps;
            if (delta > 4) delta = 4;
            for (unsigned i = 0; i < delta; i++) mm_imu_step(s_mm, 0.65f);
            s_last_steps = st;
            if (s_mm->mode == MM_MODE_SCAN) scan_start(now);
        }
        float tx = 0, ty = 0;
        if (nucleo_imu_tilt(&tx, &ty)) {
            if (s_mm->view == MM_VIEW_3D && (fabsf(tx) > 0.18f || fabsf(ty) > 0.18f)) {
                s_mm->cam_auto_orbit = false;
                s_mm->cam_yaw += tx * 0.10f;
                s_mm->cam_pitch += ty * 0.06f;
                if (s_mm->cam_pitch < 0.25f) s_mm->cam_pitch = 0.25f;
                if (s_mm->cam_pitch > 1.15f) s_mm->cam_pitch = 1.15f;
            } else if (s_mm->view == MM_VIEW_2D && fabsf(tx) > 0.35f) {
                mm_steer(s_mm, tx * 0.08f);
            }
        }
    }

    // 4. Poll microphone acoustic energy (non-blocking tiny slice)
    uint8_t mic_lvl = 0;
    if (s_mic_ok) {
        int16_t pcm[64];
        if (nucleo_mic_read(pcm, 64, 2) > 0) mic_lvl = (uint8_t)nucleo_mic_level();
    }

    // 5. Handle active multi-AP sweep in SCAN or periodic AUTO
    if (s_scanning) {
        scan_harvest(now);
    } else if (s_mm->mode == MM_MODE_SCAN && s_status == MM_ST_OK && now - s_scan_us >= 3000000) {
        scan_start(now);
    } else if (s_mm->mode == MM_MODE_AUTO && s_status == MM_ST_OK && now - s_scan_us >= 10000000) {
        scan_start(now);
    }

    // 6. Step CSI presence + LAN device discovery probes
    if (s_mm->mode != MM_MODE_SCAN && !s_scanning) {
        if (s_faro_new) {
            s_faro_ready = false;
            pd_init(&s_faro, s_thr, t);
            s_faro_frames = 0;
            s_faro_ready = true;
            s_faro_new = false;
        }
        if (s_status == MM_ST_OK) {
            pump_tick(now);
            lan_probe_tick(now);
        }
        if (now - s_rate_us >= 1000000) {
            s_rate = (int)(s_pd.frames - s_rate_frames);
            s_rate_frames = s_pd.frames;
            s_faro_rate = faro_fresh() ? (int)(s_faro.frames - s_faro_frames) : 0;
            s_faro_frames = s_faro.frames;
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

// ── Input ─────────────────────────────────────────────────────────────────────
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
    if (s_mm->view == MM_VIEW_3D) s_mm->cam_auto_orbit = true;
    nucleo_audio_tone(s_mm->view == MM_VIEW_3D ? 2200 : 1600, 35, 40);
    set_hint();
    nucleo_app_request_draw();
}

static void on_tab(void) { cycle_mode(); }

static void on_key(int key, char ch)
{
    if (!s_mm) return;
    int64_t now = esp_timer_get_time();

    if (key == NK_CHAR && (ch == 'v' || ch == 'V')) { toggle_view(); return; }
    if (key == NK_CHAR && ch == '2') { mm_set_view(s_mm, MM_VIEW_2D); set_hint(); nucleo_app_request_draw(); return; }
    if (key == NK_CHAR && ch == '3') { mm_set_view(s_mm, MM_VIEW_3D); s_mm->cam_auto_orbit = true; set_hint(); nucleo_app_request_draw(); return; }
    if (key == NK_CHAR && (ch == 'm' || ch == 'M')) { cycle_mode(); return; }
    if (key == NK_CHAR && (ch == 's' || ch == 'S')) { map_save(); nucleo_app_request_draw(); return; }
    if (key == NK_CHAR && (ch == 'r' || ch == 'R')) {
        mm_reset_map(s_mm);
        nucleo_audio_tone(900, 60, 45);
        nucleo_app_request_draw();
        return;
    }
    if (key == NK_CHAR && (ch == 'c' || ch == 'C')) {
        uint32_t t = now_ms();
        pd_calibrate(&s_pd, t);
        if (s_faro_ready) pd_calibrate(&s_faro, t);
        nucleo_app_request_draw();
        return;
    }
    if (key == NK_CHAR && (ch == '+' || ch == '-')) {
        float t = s_thr - (ch == '+' ? 0.05f : -0.05f);
        s_thr = t < 0.05f ? 0.05f : t > 0.95f ? 0.95f : t;
        s_pd.thr = s_faro.thr = s_thr;
        nucleo_app_request_draw();
        return;
    }

    if (s_mm->view == MM_VIEW_3D) {
        // In 3D view, arrows manually orbit & tilt the 3D point cloud; ENTER resumes auto-orbit
        if (key == NK_LEFT  || (key == NK_CHAR && (ch == 'j' || ch == 'J'))) { s_mm->cam_auto_orbit = false; s_mm->cam_yaw -= 0.18f; }
        else if (key == NK_RIGHT || (key == NK_CHAR && (ch == 'l' || ch == 'L'))) { s_mm->cam_auto_orbit = false; s_mm->cam_yaw += 0.18f; }
        else if (key == NK_UP    || (key == NK_CHAR && (ch == 'i' || ch == 'I'))) { s_mm->cam_pitch = s_mm->cam_pitch + 0.10f > 1.15f ? 1.15f : s_mm->cam_pitch + 0.10f; }
        else if (key == NK_DOWN  || (key == NK_CHAR && (ch == 'k' || ch == 'K'))) { s_mm->cam_pitch = s_mm->cam_pitch - 0.10f < 0.25f ? 0.25f : s_mm->cam_pitch - 0.10f; }
        else if (key == NK_ENTER) { s_mm->cam_auto_orbit = !s_mm->cam_auto_orbit; }
    } else {
        // In 2D view, arrows move player on the grid, X toggles manual wall, ENTER scans/calibrates
        int dx = 0, dy = 0;
        if (key == NK_UP    || (key == NK_CHAR && (ch == 'i' || ch == 'I'))) dy = -1;
        else if (key == NK_DOWN  || (key == NK_CHAR && (ch == 'k' || ch == 'K'))) dy = +1;
        else if (key == NK_LEFT  || (key == NK_CHAR && (ch == 'j' || ch == 'J'))) dx = -1;
        else if (key == NK_RIGHT || (key == NK_CHAR && (ch == 'l' || ch == 'L'))) dx = +1;
        if (dx || dy) {
            if (mm_move(s_mm, dx, dy) && s_mm->mode != MM_MODE_LIVE) scan_start(now);
        } else if (key == NK_CHAR && (ch == 'x' || ch == 'X')) {
            mm_toggle_wall(s_mm, s_mm->cur_x, s_mm->cur_y);
        } else if (key == NK_ENTER) {
            if (s_mm->mode == MM_MODE_LIVE) {
                uint32_t t = now_ms();
                pd_calibrate(&s_pd, t);
                if (s_faro_ready) pd_calibrate(&s_faro, t);
            } else {
                scan_start(now);
            }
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
    vm.imu_ok = s_imu_ok;
    vm.mic_ok = s_mic_ok;
    vm.ftm_ok = s_lan_active;
    vm.ssid = s_ssid;
    return vm;
}

static void on_enter(void)
{
    mm_init(s_mm);
    map_load();
    pd_init(&s_pd, s_thr, now_ms());
    s_rx_wr = 0; s_rx_rd = 0;
    s_bssid_ok = false; s_csi_on = false; s_scanning = false;
    s_faro_ready = false; s_faro_new = false; s_faro_rate = 0;
    s_lan_active = false;
    s_rate = 0; s_rate_frames = 0; s_saved_until_us = 0;
    s_last_us = s_rate_us = s_scan_us = s_probe_us = esp_timer_get_time();
    s_retry_us = 0;

    // Activate onboard Cardputer hardware sensors (BMI270 IMU on ADV + Microphone on all boards)
    s_imu_ok = nucleo_imu_present();
    if (s_imu_ok) {
        nucleo_imu_recenter();
        s_last_steps = nucleo_imu_steps();
    }
    s_mic_ok = (nucleo_mic_open(NUCLEO_MIC_RATE) == 0);

    link_check(s_last_us);
    // Start with one quick multi-AP sweep in AUTO so hotspots & FTM candidates populate immediately
    if (s_mm->mode != MM_MODE_LIVE) scan_start(s_last_us);
    else apply_mode_radio(s_last_us);

    set_hint();
    nucleo_app_set_tab_handler(on_tab);
    nucleo_app_set_keep_awake(true);
    nucleo_app_set_poll_handler(poll);
    nucleo_app_request_draw();
}

static void on_exit(void)
{
    scan_abort();
    csi_disable();
    net_close();
    if (s_mic_ok) { nucleo_mic_close(); s_mic_ok = false; }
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
    s_next_us = now + 140000;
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
    nucleo_touch_add(0, 0, 50, 34, NK_BACK, 0);
    nucleo_touch_add(MM_LG_VIEW_X, MM_LG_VIEW_Y, MM_LG_VIEW_W, MM_LG_VIEW_H, NK_CHAR, 'v');
    nucleo_touch_add(MM_LG_MODE_X, MM_LG_MODE_Y, MM_LG_MODE_W, MM_LG_MODE_H, NK_CHAR, 'm');
    static const char bk[4] = { 'v', 'm', 's', 'r' };
    for (int i = 0; i < 4; i++) nucleo_touch_add(MM_LG_BTN_X(i), MM_LG_BTN_Y, MM_LG_BTN_W, MM_LG_BTN_H, NK_CHAR, bk[i]);
    nucleo_touch_commit();
}

extern "C" void nucleo_register_minimap(void)
{
    static const nucleo_app_def_t app = {
        "minimap", "Minimap", "Security",
        "2D/3D Wi-Fi & multi-sensor minimap for walls, devices & moving presences",
        'M', 0x5FEB, on_enter, on_key, nullptr, on_draw, on_exit, 0, s_ram, on_draw_large
    };
    nucleo_app_register(&app);
}
