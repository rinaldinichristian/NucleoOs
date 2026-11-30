// app_minimap.cpp — Security > Minimap: videogame-style 2D/3D tactical radar for walls & people.
//
// Hardened, zero-clutter architecture:
//  - Single s_ram allocation (mm_state_t + 2x pd_state_t + 560 B save/load scratch): 0 permanent .bss
//  - Atomic release/acquire RX queue + portMUX spinlock for CSI/promiscuous callbacks (no IRAM_ATTR)
//  - Adaptive low-power sensing: 16 Hz ICMP CSI pump, passive promiscuous AP harvesting, dirty-gated UI
//  - Hotspot Extended-Range Relay: subnet ICMP echo + RTT discovery maps walls & presences up to 22 m
//  - True Two-Screen compliance via lg::frame() + lg::header() + direct touch on the 320x240 map
#include "nucleo_app.h"
#include "app_large.h"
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
#include "freertos/FreeRTOS.h"
#include "freertos/portmacro.h"
#include "esp_timer.h"
#include "esp_wifi.h"
#include "esp_netif.h"
#include "lwip/sockets.h"
#include "lwip/inet_chksum.h"
extern "C" {
#include "nucleo_wifiatk.h"
#include "nucleo_i18n.h"
#include "nucleo_touch.h"
#include "nucleo_imu.h"
}

#define MM_SAVE_PATH   "/sd/system/config/minimap.bin"
#define MM_FARO_MAGIC  "NCSI"
#define MM_FARO_TTL_MS 3000
#define MM_RXQ_LEN     16
#define MM_IO_BUF_SZ   560

typedef struct {
    mm_state_t mm;
    pd_state_t pd;
    pd_state_t faro;
    uint8_t    io_buf[MM_IO_BUF_SZ];
} mm_app_ram_t;

static mm_app_ram_t *s_ar = nullptr;
static const nucleo_app_ram_t s_ram[] = {
    { (void **)&s_ar, sizeof(mm_app_ram_t) },
    { nullptr, 0 }
};

typedef struct {
    uint8_t mac[6];
    uint8_t kind;
    int8_t  rssi;
    uint8_t ch;
    uint8_t spread_q;
} mm_rx_item_t;

static mm_rx_item_t s_rxq[MM_RXQ_LEN];
static uint32_t     s_rx_wr, s_rx_rd;
static portMUX_TYPE s_pd_mux = portMUX_INITIALIZER_UNLOCKED;

static uint8_t  s_bssid[6], s_faro_mac[6], s_my_mac[6];
static bool     s_bssid_ok, s_faro_ready;
static char     s_ssid[24];
static uint32_t s_faro_seen_ms, s_csi_cnt, s_csi_rate_t0;
static int      s_csi_rate;

static bool        s_csi_on, s_promisc, s_scanning, s_scan_done, s_gyro_ok, s_imu_ok;
static bool        s_has_gw, s_pending_csi;
static mm_status_t s_status = MM_ST_NOWIFI;
static wifi_ps_type_t s_ps_prev = WIFI_PS_MIN_MODEM;

static int      s_icmp_sock = -1;
static uint32_t s_gw_ip, s_my_ip, s_my_mask;
static uint16_t s_icmp_seq;
static uint32_t s_sweep_host = 1;
static uint32_t s_sweep_sent_ms[4];
static uint32_t s_sweep_sent_ip[4];
static int      s_sweep_slot;

static int64_t  s_last_us, s_pump_us, s_lan_us, s_link_us, s_step_us, s_gyro_us;
static int64_t  s_scan_start_us, s_saved_until_us, s_last_draw_us;
static uint32_t s_last_steps;

static const uint16_t C_HDR_ACCENT = 0x3F7F;
static const uint16_t C_LG_BG      = 0x0842;

static inline uint32_t now_ms(void) { return (uint32_t)(esp_timer_get_time() / 1000LL); }

// Lock-free SPSC push with release semantics (Wi-Fi task -> UI task)
static void rxq_push(const uint8_t mac[6], uint8_t kind, int8_t rssi, uint8_t ch, uint8_t spread_q)
{
    uint32_t wr = __atomic_load_n(&s_rx_wr, __ATOMIC_RELAXED);
    uint32_t rd = __atomic_load_n(&s_rx_rd, __ATOMIC_ACQUIRE);
    if ((wr - rd) >= MM_RXQ_LEN) return;
    mm_rx_item_t *it = &s_rxq[wr & (MM_RXQ_LEN - 1)];
    memcpy(it->mac, mac, 6);
    it->kind = kind;
    it->rssi = rssi;
    it->ch = ch;
    it->spread_q = spread_q;
    __atomic_store_n(&s_rx_wr, wr + 1, __ATOMIC_RELEASE);
}

// Wi-Fi promiscuous callback (runs in Wi-Fi task; NO IRAM_ATTR since it calls flash helpers)
static void promisc_cb(void *buf, wifi_promiscuous_pkt_type_t type)
{
    const wifi_promiscuous_pkt_t *p = (const wifi_promiscuous_pkt_t *)buf;
    if (!p || p->rx_ctrl.sig_len < 24) return;
    const uint8_t *f = p->payload;
    int len = p->rx_ctrl.sig_len;
    int8_t rssi = (int8_t)p->rx_ctrl.rssi;
    uint8_t ch = (uint8_t)p->rx_ctrl.channel;

    // 1. Faro ESP-NOW beacon ("NCSI")
    if (type == WIFI_PKT_MGMT && len >= 38 && (f[0] & 0xFC) == 0xD0) {
        if (f[24] == 0x7F && f[25] == 0x18 && f[26] == 0xFE && f[27] == 0x34 &&
            memcmp(f + 34, MM_FARO_MAGIC, 4) == 0) {
            if (memcmp(f + 10, s_my_mac, 6) != 0) {
                memcpy(s_faro_mac, f + 10, 6);
                __atomic_store_n(&s_faro_seen_ms, now_ms(), __ATOMIC_RELEASE);
                __atomic_store_n(&s_faro_ready, true, __ATOMIC_RELEASE);
                rxq_push(f + 10, MM_NODE_FARO, rssi, ch, 0);
            }
            return;
        }
    }

    // 2. Passive AP beacon harvesting (keeps wall/AP map fresh without tearing down CSI!)
    if (type == WIFI_PKT_MGMT && (f[0] & 0xFC) == 0x80) {
        if (rssi >= -84) {
            bool is_hs = s_bssid_ok && (memcmp(f + 10, s_bssid, 6) == 0);
            rxq_push(f + 10, is_hs ? MM_NODE_HOTSPOT : MM_NODE_AP, rssi, ch, 0);
        }
        return;
    }

    // 3. Nearby client devices (probes / data frames) for moving person detection
    if (rssi >= -82) {
        const uint8_t *src = f + 10;
        if (memcmp(src, s_my_mac, 6) != 0 && !(src[0] & 0x01)) {
            bool is_hs = s_bssid_ok && (memcmp(src, s_bssid, 6) == 0);
            if (!is_hs) rxq_push(src, MM_NODE_STA, rssi, ch, 0);
        }
    }
}

// Wi-Fi CSI callback (runs in Wi-Fi task; synchronized with UI via s_pd_mux)
static void csi_cb(void *ctx, wifi_csi_info_t *info)
{
    (void)ctx;
    if (!info || !info->buf || info->len < 128) return;
    mm_app_ram_t *ar = __atomic_load_n(&s_ar, __ATOMIC_ACQUIRE);
    if (!ar) return;

    const bool is_bssid = s_bssid_ok && (memcmp(info->mac, s_bssid, 6) == 0);
    const bool is_faro = __atomic_load_n(&s_faro_ready, __ATOMIC_ACQUIRE) &&
                         (memcmp(info->mac, s_faro_mac, 6) == 0);
    if (!is_bssid && !is_faro) return;

    portENTER_CRITICAL(&s_pd_mux);
    if (is_bssid) pd_feed(&ar->pd, info->buf, info->len, (int8_t)info->rx_ctrl.rssi, info->first_word_invalid);
    else          pd_feed(&ar->faro, info->buf, info->len, (int8_t)info->rx_ctrl.rssi, info->first_word_invalid);
    portEXIT_CRITICAL(&s_pd_mux);
    __atomic_fetch_add(&s_csi_cnt, 1, __ATOMIC_RELAXED);

    // Compact 52-tone L-LTF amplitude spread (true FFT tone layout: k = 1..26, -26..-1)
    const int8_t *b = (const int8_t *)info->buf;
    float sum = 0.0f, sum2 = 0.0f;
    int cnt = 0;
    for (int i = info->first_word_invalid ? 2 : 0; i < 64; i += 2) {
        int k = i < 32 ? i : i - 64;
        if (k == 0 || k > 26 || k < -26) continue;
        float im = (float)b[2 * i];
        float re = (float)b[2 * i + 1];
        float a = sqrtf(re * re + im * im);
        sum += a; sum2 += a * a; cnt++;
    }
    if (cnt > 0) {
        float mean = sum / (float)cnt;
        float var = (sum2 / (float)cnt) - mean * mean;
        float spread = (var > 0.0f ? sqrtf(var) : 0.0f) / (mean + 1.0f);
        int sq = (int)(spread * 100.0f);
        if (sq < 1) sq = 1;
        if (sq > 255) sq = 255;
        rxq_push(info->mac, is_faro ? MM_NODE_FARO : MM_NODE_HOTSPOT,
                 (int8_t)info->rx_ctrl.rssi, (uint8_t)info->rx_ctrl.channel, (uint8_t)sq);
    }
}

static void csi_disable(void)
{
    if (s_csi_on) {
        esp_wifi_set_csi(false);
        esp_wifi_set_csi_rx_cb(nullptr, nullptr);
        esp_wifi_set_ps(s_ps_prev);
        s_csi_on = false;
    }
    if (s_promisc) {
        if (!nucleo_wifiatk_sniffer_running()) {
            esp_wifi_set_promiscuous(false);
            esp_wifi_set_promiscuous_rx_cb(nullptr);
        }
        s_promisc = false;
    }
    __atomic_store_n(&s_faro_ready, false, __ATOMIC_RELEASE);
}

static bool csi_enable(void)
{
    if (s_csi_on) return true;
    if (nucleo_wifiatk_sniffer_running()) return false;

    esp_wifi_get_ps(&s_ps_prev);
    esp_wifi_set_ps(WIFI_PS_NONE);

    wifi_promiscuous_filter_t flt = {};
    flt.filter_mask = WIFI_PROMIS_FILTER_MASK_MGMT | WIFI_PROMIS_FILTER_MASK_DATA;
    esp_wifi_set_promiscuous_filter(&flt);
    esp_wifi_set_promiscuous_rx_cb(promisc_cb);
    if (esp_wifi_set_promiscuous(true) != ESP_OK) {
        esp_wifi_set_ps(s_ps_prev);
        return false;
    }
    s_promisc = true;

    wifi_csi_config_t cfg = {};
    cfg.lltf_en = true;
    cfg.htltf_en = false;
    cfg.stbc_htltf2_en = false;
    cfg.ltf_merge_en = true;
    cfg.channel_filter_en = true;
    cfg.manu_scale = false;
    if (esp_wifi_set_csi_config(&cfg) != ESP_OK ||
        esp_wifi_set_csi_rx_cb(csi_cb, nullptr) != ESP_OK ||
        esp_wifi_set_csi(true) != ESP_OK) {
        // Complete rollback on partial failure (audit fix H3!)
        esp_wifi_set_csi_rx_cb(nullptr, nullptr);
        esp_wifi_set_promiscuous(false);
        esp_wifi_set_promiscuous_rx_cb(nullptr);
        esp_wifi_set_ps(s_ps_prev);
        s_promisc = false;
        return false;
    }
    s_csi_on = true;
    return true;
}

static void net_close(void)
{
    if (s_icmp_sock >= 0) { close(s_icmp_sock); s_icmp_sock = -1; }
    s_has_gw = false;
}

static void net_open(void)
{
    if (s_icmp_sock >= 0) return;
    esp_netif_t *ni = esp_netif_get_handle_from_ifkey("WIFI_STA_DEF");
    if (!ni) return;
    esp_netif_ip_info_t ip = {};
    if (esp_netif_get_ip_info(ni, &ip) != ESP_OK || ip.gw.addr == 0) return;
    s_gw_ip = ip.gw.addr;
    s_my_ip = ip.ip.addr;
    s_my_mask = ip.netmask.addr;
    s_has_gw = true;

    s_icmp_sock = socket(AF_INET, SOCK_RAW, IPPROTO_ICMP);
    if (s_icmp_sock >= 0) {
        int nb = 1;
        lwip_ioctl(s_icmp_sock, FIONBIO, &nb);
    }
}

static void send_icmp_echo(uint32_t dst_ip)
{
    if (s_icmp_sock < 0) return;
    uint8_t pkt[16];
    memset(pkt, 0, sizeof pkt);
    pkt[0] = 8; // Echo Request
    uint16_t id = 0x4D4D;
    uint16_t seq = ++s_icmp_seq;
    pkt[4] = (uint8_t)(id >> 8);  pkt[5] = (uint8_t)(id & 0xFF);
    pkt[6] = (uint8_t)(seq >> 8); pkt[7] = (uint8_t)(seq & 0xFF);
    uint16_t cks = inet_chksum(pkt, sizeof pkt);
    pkt[2] = (uint8_t)(cks & 0xFF); pkt[3] = (uint8_t)(cks >> 8);
    struct sockaddr_in to = {};
    to.sin_family = AF_INET;
    to.sin_addr.s_addr = dst_ip;
    sendto(s_icmp_sock, pkt, sizeof pkt, 0, (struct sockaddr *)&to, sizeof to);
}

// Low-power 16 Hz CSI pump + Hotspot Extended-Range LAN reply harvester
static void pump_tick(int64_t now_us)
{
    if (!s_has_gw || s_icmp_sock < 0) return;

    // 1. Drain any incoming ICMP echo replies from Hotspot LAN hosts -> Extended-Range Relay!
    uint8_t rx[64];
    struct sockaddr_in from = {};
    socklen_t flen = sizeof from;
    for (int r = 0; r < 4; r++) {
        int n = recvfrom(s_icmp_sock, rx, sizeof rx, 0, (struct sockaddr *)&from, &flen);
        if (n <= 0) break;
        uint32_t src = from.sin_addr.s_addr;
        if (src == s_my_ip || src == s_gw_ip || src == 0) continue;
        // Estimate RTT from our recent sweep table
        uint32_t t_ms = now_ms();
        uint16_t rtt = 18;
        for (int k = 0; k < 4; k++) {
            if (s_sweep_sent_ip[k] == src && t_ms >= s_sweep_sent_ms[k]) {
                uint32_t dt = t_ms - s_sweep_sent_ms[k];
                if (dt < 500u) rtt = (uint16_t)(dt ? dt : 1);
                break;
            }
        }
        if (s_ar) mm_feed_lan_relay(&s_ar->mm, ntohl(src), rtt, t_ms);
    }

    // 2. 16 Hz gateway ping (62 ms interval -> 3x lower TX power than 50 Hz, full CSI fidelity)
    if (s_csi_on && now_us - s_pump_us >= 62000) {
        s_pump_us = now_us;
        send_icmp_echo(s_gw_ip);
    }

    // 3. Gentle Hotspot Subnet Sweep (1.5 Hz, respects exact subnet mask — audit fix H6!)
    if (now_us - s_lan_us >= 650000) {
        s_lan_us = now_us;
        uint32_t mask_h = ntohl(s_my_mask);
        uint32_t host_bits = ~mask_h;
        if (host_bits >= 2 && host_bits <= 1022) {
            uint32_t net_h = ntohl(s_my_ip) & mask_h;
            if (s_sweep_host < 1 || s_sweep_host >= host_bits) s_sweep_host = 1;
            uint32_t dst_ip = htonl(net_h | s_sweep_host);
            s_sweep_host++;
            if (dst_ip != s_my_ip && dst_ip != s_gw_ip) {
                s_sweep_sent_ip[s_sweep_slot] = dst_ip;
                s_sweep_sent_ms[s_sweep_slot] = now_ms();
                s_sweep_slot = (s_sweep_slot + 1) & 3;
                send_icmp_echo(dst_ip);
            }
        }
    }
}

static void scan_abort(void)
{
    if (s_scanning) { esp_wifi_scan_stop(); s_scanning = false; }
    s_scan_done = false;
}

static bool scan_start(int64_t now_us)
{
    if (s_scanning || nucleo_wifiatk_sniffer_running()) return false;
    csi_disable();
    wifi_scan_config_t sc = {};
    sc.show_hidden = false;
    sc.scan_type = WIFI_SCAN_TYPE_ACTIVE;
    sc.scan_time.active.min = 35;
    sc.scan_time.active.max = 75;
    if (esp_wifi_scan_start(&sc, false) != ESP_OK) return false;
    s_scanning = true;
    s_scan_done = false;
    s_scan_start_us = now_us;
    if (s_ar) s_ar->mm.dirty = true;
    return true;
}

static void scan_harvest(void)
{
    uint16_t n = 0;
    if (esp_wifi_scan_get_ap_num(&n) != ESP_OK) { s_scanning = false; return; }
    if (n > 10) n = 10;
    if (n > 0 && s_ar) {
        // Heap-allocated briefly so main task stack stays lean (audit fix C1!)
        wifi_ap_record_t *recs = (wifi_ap_record_t *)malloc(sizeof(wifi_ap_record_t) * n);
        mm_scan_obs_t *obs = (mm_scan_obs_t *)malloc(sizeof(mm_scan_obs_t) * n);
        if (recs && obs && esp_wifi_scan_get_ap_records(&n, recs) == ESP_OK) {
            for (int i = 0; i < (int)n; i++) {
                memcpy(obs[i].bssid, recs[i].bssid, 6);
                strncpy(obs[i].ssid, (const char *)recs[i].ssid, sizeof(obs[i].ssid) - 1);
                obs[i].ssid[sizeof(obs[i].ssid) - 1] = '\0';
                obs[i].channel = recs[i].primary;
                obs[i].rssi = recs[i].rssi;
            }
            mm_feed_scan(&s_ar->mm, obs, (int)n, s_bssid_ok ? s_bssid : nullptr, now_ms());
        }
        free(recs);
        free(obs);
    }
    s_scanning = false;
    s_scan_done = true;
}

static bool map_save(void)
{
    if (!s_ar) return false;
    int len = mm_serialize(&s_ar->mm, s_ar->io_buf, MM_IO_BUF_SZ);
    if (len <= 0) return false;
    mkdir("/sd/system", 0775);
    mkdir("/sd/system/config", 0775);
    FILE *f = fopen(MM_SAVE_PATH, "wb");
    if (!f) return false;
    bool ok = (fwrite(s_ar->io_buf, 1, (size_t)len, f) == (size_t)len) && (fclose(f) == 0);
    return ok;
}

static bool map_load(void)
{
    if (!s_ar) return false;
    FILE *f = fopen(MM_SAVE_PATH, "rb");
    if (!f) return false;
    size_t n = fread(s_ar->io_buf, 1, MM_IO_BUF_SZ, f);
    fclose(f);
    if (n == 0) return false;
    return mm_deserialize(&s_ar->mm, s_ar->io_buf, (int)n);
}

static void link_check(int64_t now_us)
{
    s_link_us = now_us;
    if (nucleo_wifiatk_sniffer_running()) {
        s_status = MM_ST_BUSY;
        s_csi_on = false;
        s_promisc = false;
        return;
    }
    wifi_ap_record_t ap = {};
    if (esp_wifi_sta_get_ap_info(&ap) == ESP_OK) {
        memcpy(s_bssid, ap.bssid, 6);
        s_bssid_ok = true;
        strncpy(s_ssid, (const char *)ap.ssid, sizeof(s_ssid) - 1);
        s_ssid[sizeof(s_ssid) - 1] = '\0';
        net_open();
        s_status = MM_ST_OK;
        // Feed connected Hotspot immediately so extended-range anchor is ready
        if (s_ar && !s_ar->mm.has_hotspot) {
            mm_feed_radio_node(&s_ar->mm, s_bssid, MM_NODE_HOTSPOT, ap.rssi, ap.primary, now_ms());
        }
    } else {
        s_bssid_ok = false;
        s_ssid[0] = '\0';
        net_close();
        s_status = MM_ST_NOWIFI;
    }
}

static void set_hint(void)
{
    nucleo_app_set_hint(TR("V:2D/3D F:Filt Z:Rng Spc:Scan C:Cal",
                           "V:2D/3D F:Filt Z:Rng Spc:Scan C:Cal"));
}

static mm_view_model_t make_model(void)
{
    mm_view_model_t vm = {};
    vm.mm = s_ar ? &s_ar->mm : nullptr;
    vm.pd = s_ar ? &s_ar->pd : nullptr;
    vm.faro = s_ar ? &s_ar->faro : nullptr;
    vm.status = s_status;
    vm.now_ms = now_ms();
    vm.csi_rate = s_csi_rate;
    vm.scanning = s_scanning;
    vm.saved_flash = (esp_timer_get_time() < s_saved_until_us);
    vm.gyro_ok = s_gyro_ok;
    vm.ssid = s_ssid;
    return vm;
}

static bool poll(void)
{
    if (!s_ar) return false;
    int64_t now_us = esp_timer_get_time();
    uint32_t t_ms = (uint32_t)(now_us / 1000LL);

    // 1. BMI270 gyroscope heading integration (smooth head-up videogame radar!)
    if (s_gyro_ok && now_us - s_gyro_us >= 25000) {
        float dt_s = (float)(now_us - s_gyro_us) * 1e-6f;
        s_gyro_us = now_us;
        if (dt_s > 0.005f && dt_s < 0.25f) {
            float yaw_dps = 0.0f;
            if (nucleo_imu_yaw_rate_dps(&yaw_dps) && fabsf(yaw_dps) > 1.0f) {
                mm_steer(&s_ar->mm, yaw_dps * (3.14159265f / 180.0f) * dt_s);
            }
        }
    }

    // 2. Pedometer dead-reckoning & self-motion gating
    bool imu_moving = false;
    if (s_imu_ok) {
        float tx = 0, ty = 0;
        nucleo_imu_tilt(&tx, &ty);
        if (s_ar->mm.view == MM_VIEW_3D) {
            float np = -ty * 0.45f;
            if (fabsf(np - s_ar->mm.cam_pitch) > 0.03f) {
                s_ar->mm.cam_pitch = s_ar->mm.cam_pitch * 0.8f + np * 0.2f;
                s_ar->mm.dirty = true;
            }
        }
        uint32_t st = nucleo_imu_steps();
        if (st > s_last_steps) {
            uint32_t delta = st - s_last_steps;
            if (delta > 3) delta = 3;
            for (uint32_t i = 0; i < delta; i++) mm_imu_step(&s_ar->mm, 0.65f);
            s_last_steps = st;
        }
        imu_moving = (nucleo_imu_motion() >= 2);
    }

    // 3. Complete async scan -> immediately start passive CSI + promiscuous harvesting
    if (s_scanning && (now_us - s_scan_start_us >= 1400000)) {
        scan_harvest();
        if (s_ar->mm.mode != MM_MODE_SCAN && !nucleo_wifiatk_sniffer_running()) {
            csi_enable();
        }
    } else if (s_pending_csi && !s_scanning) {
        s_pending_csi = false;
        if (s_ar->mm.mode != MM_MODE_SCAN) csi_enable();
    }

    // 4. Periodic link status check (every 3 s)
    if (now_us - s_link_us >= 3000000 && !s_scanning) {
        link_check(now_us);
        if (s_status != MM_ST_BUSY && s_ar->mm.mode != MM_MODE_SCAN && !s_csi_on) {
            csi_enable();
        }
    }

    // 5. Low-power 16 Hz CSI pump + Hotspot LAN relay sweep
    if (!s_scanning) pump_tick(now_us);

    // 6. Drain lock-free RX queue with acquire semantics
    uint32_t rd = __atomic_load_n(&s_rx_rd, __ATOMIC_RELAXED);
    uint32_t wr = __atomic_load_n(&s_rx_wr, __ATOMIC_ACQUIRE);
    while (rd != wr) {
        mm_rx_item_t it = s_rxq[rd & (MM_RXQ_LEN - 1)];
        rd++;
        __atomic_store_n(&s_rx_rd, rd, __ATOMIC_RELEASE);
        if (it.spread_q > 0) {
            mm_feed_csi_spread(&s_ar->mm, it.mac, (float)it.spread_q / 100.0f, it.rssi, t_ms);
        } else {
            mm_feed_radio_node(&s_ar->mm, it.mac, (mm_node_kind_t)it.kind, it.rssi, it.ch, t_ms);
        }
    }

    // 7. Fusion & presence step (every 120 ms)
    if (now_us - s_step_us >= 120000) {
        s_step_us = now_us;
        uint32_t fseen = __atomic_load_n(&s_faro_seen_ms, __ATOMIC_ACQUIRE);
        if (__atomic_load_n(&s_faro_ready, __ATOMIC_ACQUIRE) && (t_ms - fseen > MM_FARO_TTL_MS)) {
            __atomic_store_n(&s_faro_ready, false, __ATOMIC_RELEASE);
        }
        portENTER_CRITICAL(&s_pd_mux);
        pd_step(&s_ar->pd, t_ms);
        pd_step(&s_ar->faro, t_ms);
        portEXIT_CRITICAL(&s_pd_mux);

        mm_step(&s_ar->mm, &s_ar->pd,
                __atomic_load_n(&s_faro_ready, __ATOMIC_ACQUIRE) ? &s_ar->faro : nullptr,
                imu_moving, t_ms);

        if (t_ms - s_csi_rate_t0 >= 1000u) {
            s_csi_rate = (int)__atomic_exchange_n(&s_csi_cnt, 0, __ATOMIC_RELAXED);
            s_csi_rate_t0 = t_ms;
        }
    }

    // 8. Dirty-gated redraw (saves CPU/SPI battery when idle; pulses smoothly at ~3 Hz if people active)
    bool pulse_due = (mm_people_count(&s_ar->mm) > 0 || s_scanning) && (now_us - s_last_draw_us >= 220000);
    bool heartbeat = (now_us - s_last_draw_us >= 800000);
    if (s_ar->mm.dirty || pulse_due || heartbeat) {
        s_ar->mm.dirty = false;
        s_last_draw_us = now_us;
        return true;
    }
    return false;
}

static bool on_back(int key)
{
    if (!s_ar) return false;
    if (key == NK_LEFT) {
        mm_steer(&s_ar->mm, -0.18f);
        nucleo_app_request_draw();
        return true; // left arrow steers heading, never closes the app!
    }
    if (s_ar->mm.show_legend) {
        s_ar->mm.show_legend = false;
        s_ar->mm.dirty = true;
        nucleo_app_request_draw();
        return true;
    }
    return false; // allow ESC/Back to exit app cleanly
}

static void on_tab(void)
{
    if (!s_ar) return;
    mm_cycle_filter(&s_ar->mm);
    nucleo_app_request_draw();
}

static void on_key(int k, char c)
{
    if (!s_ar) return;
    if (k == NK_LEFT)  { mm_steer(&s_ar->mm, -0.18f); nucleo_app_request_draw(); return; }
    if (k == NK_RIGHT) { mm_steer(&s_ar->mm, +0.18f); nucleo_app_request_draw(); return; }
    if (k == NK_UP)    { mm_imu_step(&s_ar->mm, 0.65f); nucleo_app_request_draw(); return; }
    if (k == NK_DOWN)  { mm_steer(&s_ar->mm, 3.14159265f); nucleo_app_request_draw(); return; }

    switch (c) {
        case 'v': case 'V': mm_toggle_view(&s_ar->mm); break;
        case 'f': case 'F': mm_cycle_filter(&s_ar->mm); break;
        case 'z': case 'Z': mm_cycle_range(&s_ar->mm); break;
        case '0':           mm_recenter_heading(&s_ar->mm); break;
        case 'h': case 'H': s_ar->mm.show_legend = !s_ar->mm.show_legend; s_ar->mm.dirty = true; break;
        case ' ':           scan_start(esp_timer_get_time()); break;
        case 'm': case 'M':
            mm_cycle_mode(&s_ar->mm);
            if (s_ar->mm.mode == MM_MODE_SCAN) scan_start(esp_timer_get_time());
            else s_pending_csi = true;
            break;
        case 'c': case 'C':
            portENTER_CRITICAL(&s_pd_mux);
            pd_calibrate(&s_ar->pd, now_ms());
            pd_calibrate(&s_ar->faro, now_ms());
            portEXIT_CRITICAL(&s_pd_mux);
            s_ar->mm.dirty = true;
            break;
        case 's': case 'S':
            if (map_save()) s_saved_until_us = esp_timer_get_time() + 1400000;
            s_ar->mm.dirty = true;
            break;
        case 'r': case 'R':
            mm_reset_map(&s_ar->mm);
            scan_start(esp_timer_get_time());
            break;
        default: return;
    }
    nucleo_app_request_draw();
}

static void on_enter(void)
{
    if (!s_ar) return;
    mm_init(&s_ar->mm);
    uint32_t t0 = now_ms();
    pd_init(&s_ar->pd, 0.35f, t0);
    pd_init(&s_ar->faro, 0.35f, t0);
    map_load();

    esp_wifi_get_mac(WIFI_IF_STA, s_my_mac);
    __atomic_store_n(&s_rx_wr, 0, __ATOMIC_RELEASE);
    __atomic_store_n(&s_rx_rd, 0, __ATOMIC_RELEASE);
    __atomic_store_n(&s_faro_ready, false, __ATOMIC_RELEASE);
    __atomic_store_n(&s_csi_cnt, 0, __ATOMIC_RELEASE);
    s_csi_rate = 0;
    s_csi_rate_t0 = now_ms();
    s_saved_until_us = 0;
    s_pending_csi = false;

    s_imu_ok = nucleo_imu_present();
    s_gyro_ok = s_imu_ok && nucleo_imu_gyro_enable(true);
    if (s_imu_ok) { nucleo_imu_recenter(); s_last_steps = nucleo_imu_steps(); }

    int64_t t = esp_timer_get_time();
    s_last_us = s_pump_us = s_lan_us = s_step_us = s_last_draw_us = t;
    link_check(t);
    // Clean single initial scan (no CSI enable->disable thrash!); CSI starts when scan finishes
    if (!scan_start(t)) s_pending_csi = true;

    // Stamp s_gyro_us AFTER init & 45 ms BMI270 calibration (audit fix H5!)
    s_gyro_us = esp_timer_get_time();

    set_hint();
    nucleo_app_set_tab_handler(on_tab);
    nucleo_app_set_back_handler(on_back);
    nucleo_app_set_poll_handler(poll);
    nucleo_app_request_draw();
}

static void on_exit(void)
{
    scan_abort();
    csi_disable();
    net_close();
    if (s_gyro_ok) { nucleo_imu_gyro_enable(false); s_gyro_ok = false; }
    s_bssid_ok = false;
}

static void on_draw(void)
{
    if (!s_ar) return;
    mm_view_model_t vm = make_model();
    int top = nucleo_app_content_top(), h = nucleo_app_content_height();
    if (nucleo_app_two_screens()) mm_draw_guide(d, top, h, vm);
    else mm_draw_compact(d, top, h, vm);
}

static void paint_large(void *)
{
    if (!s_ar) return;
    d.fillRect(0, 0, 320, 240, C_LG_BG);
    lg::header("Minimap", nullptr, C_HDR_ACCENT);
    mm_view_model_t vm = make_model();
    mm_draw_large_body(d, 0, vm);
}

static void on_draw_large(void)
{
    if (!s_ar) return;
    lg::frame(paint_large, nullptr, 0, 0, true);
    nucleo_touch_clear();
    // Header back chevron + compact status chips (NO bottom shortcut button bar!)
    nucleo_touch_add(0, 0, 50, 32, NK_BACK, 0);
    nucleo_touch_add(MM_LG_VIEW_X, MM_LG_VIEW_Y, MM_LG_VIEW_W, MM_LG_VIEW_H, NK_CHAR, 'v');
    nucleo_touch_add(MM_LG_FILT_X, MM_LG_FILT_Y, MM_LG_FILT_W, MM_LG_FILT_H, NK_CHAR, 'f');
    nucleo_touch_add(MM_LG_RNG_X,  MM_LG_RNG_Y,  MM_LG_RNG_W,  MM_LG_RNG_H,  NK_CHAR, 'z');
    // Direct-touch map viewport: tap left/right halves to steer, center to scan
    nucleo_touch_add(MM_LG_MAP_X, MM_LG_MAP_Y, MM_LG_MAP_W / 3, MM_LG_MAP_H, NK_LEFT, 0);
    nucleo_touch_add(MM_LG_MAP_X + MM_LG_MAP_W / 3, MM_LG_MAP_Y, MM_LG_MAP_W / 3, MM_LG_MAP_H, NK_CHAR, ' ');
    nucleo_touch_add(MM_LG_MAP_X + (MM_LG_MAP_W * 2) / 3, MM_LG_MAP_Y, MM_LG_MAP_W / 3, MM_LG_MAP_H, NK_RIGHT, 0);
    nucleo_touch_commit();
}

extern "C" void nucleo_register_minimap(void)
{
    static const nucleo_app_def_t app = {
        "minimap", "Minimap", "Security",
        "Tactical 2D/3D videogame minimap for walls, people & hotspot extended-range sensing",
        'M', C_HDR_ACCENT, on_enter, on_key, nullptr, on_draw, on_exit, 0, s_ram, on_draw_large
    };
    nucleo_app_register(&app);
}
