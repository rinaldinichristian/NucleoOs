// Host regression test suite for Minimap v4 (npm run minimap:test).
// Compiles the REAL firmware C (minimap_core.c + presence_detect.c) on the PC.
#include "minimap_core.h"
#include "presence_detect.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

static void make_csi(int8_t *buf, float amp, float ripple, float phase)
{
    memset(buf, 0, 128);
    for (int i = 0; i < 64; i++) {
        int k = i < 32 ? i : i - 64;
        if (k == 0 || k > 26 || k < -26) continue;
        float a = amp + ripple * sinf((float)k * 0.35f + phase);
        if (a < 4.0f) a = 4.0f;
        buf[2 * i]     = (int8_t)(a * 0.6f);
        buf[2 * i + 1] = (int8_t)(a * 0.8f);
    }
}

static void test_stationary_no_false_people(void)
{
    mm_state_t m;
    mm_init(&m);
    const uint8_t mac[6] = { 0xAA, 0xBB, 0xCC, 0x11, 0x22, 0x33 };
    int8_t jitter[10] = { -60, -62, -59, -61, -60, -63, -59, -61, -60, -62 };
    for (int i = 0; i < 10; i++) {
        mm_feed_radio_node(&m, mac, MM_NODE_STA, jitter[i], 6, (uint32_t)(1000 + i * 250));
    }
    assert(mm_people_count(&m) == 0);
    printf("  ok: stationary RF jitter produces ZERO false people\n");
}

static void test_moving_person_detected(void)
{
    mm_state_t m;
    mm_init(&m);
    const uint8_t mac[6] = { 0xDE, 0xAD, 0xBE, 0xEF, 0x01, 0xA4 };
    // Sustained approach: -74 -> -48 dBm
    for (int i = 0; i < 8; i++) {
        mm_feed_radio_node(&m, mac, MM_NODE_STA, (int8_t)(-74 + i * 4), 1, (uint32_t)(2000 + i * 300));
    }
    assert(mm_people_count(&m) >= 1);
    printf("  ok: sustained directional RF trend detects moving person\n");
}

static void test_hotspot_extended_range_walls_and_people(void)
{
    mm_state_t m;
    mm_init(&m);
    const uint8_t hs_mac[6] = { 0x10, 0x20, 0x30, 0x40, 0x50, 0x60 };
    mm_scan_obs_t obs[2] = {
        { {0x10,0x20,0x30,0x40,0x50,0x60}, "HotspotExt", 6, -58 },
        { {0x22,0x33,0x44,0x55,0x66,0x77}, "FarWallAP",  1, -78 },
    };
    mm_feed_scan(&m, obs, 2, hs_mac, 1000);
    mm_feed_scan(&m, obs, 2, hs_mac, 1500);
    assert(m.has_hotspot);

    // Feed a LAN client reachable ONLY via the Hotspot (extended range beyond 8m!)
    mm_feed_lan_relay(&m, 0xC0A8012Au, 42, 2000);
    mm_feed_lan_relay(&m, 0xC0A8012Au, 45, 2500);
    assert(m.range_m >= 16.0f);
    assert(mm_extended_count(&m) >= 1);
    assert(mm_sector_count(&m) >= 2);
    assert(mm_people_count(&m) >= 1); // new LAN arrival via hotspot flagged as EXT presence
    printf("  ok: Hotspot extended-range relay maps walls & presences beyond 8 m\n");
}

static void test_gs_sar_gyro_wall_contour(void)
{
    mm_state_t m;
    mm_init(&m);
    const uint8_t hs[6] = { 1, 2, 3, 4, 5, 6 };
    for (int s = 0; s < 12; s++) {
        mm_steer(&m, 0.52f);
        mm_feed_csi_spread(&m, hs, 0.35f + 0.05f * (float)(s % 3), -62, (uint32_t)(1000 + s * 100));
    }
    mm_step(&m, NULL, NULL, false, 3000);
    assert(mm_sector_count(&m) >= 8);
    printf("  ok: GS-SAR gyro + CSI multipath builds 36-sector wall contour\n");
}

static void test_csi_human_fusion(void)
{
    mm_state_t m;
    pd_state_t pd;
    mm_init(&m);
    pd_init(&pd, 0.35f, 1000);

    int8_t csi[128];
    // Still calibration baseline (PD_CALIB_MS = 6000 ms, tiny realistic thermal noise)
    for (int i = 0; i < 140; i++) {
        make_csi(csi, 42.0f, 3.0f, 0.2f + 0.04f * (float)(i % 3));
        pd_feed(&pd, csi, 128, -58, false);
        pd_step(&pd, (uint32_t)(1000 + i * 50));
    }
    assert(pd.phase == PD_RUN);
    mm_step(&m, &pd, NULL, false, 8000);
    assert(mm_people_count(&m) == 0);
    printf("  ok: still room CSI produces ZERO false human blips\n");

    // Human walking across Fresnel zone (strong subcarrier amplitude shape distortion)
    for (int i = 0; i < 60; i++) {
        make_csi(csi, 42.0f, 24.0f, (float)i * 0.45f);
        pd_feed(&pd, csi, 128, -60, false);
        pd_step(&pd, (uint32_t)(8100 + i * 50));
    }
    mm_step(&m, &pd, NULL, false, 11200);
    assert(mm_people_count(&m) >= 1);
    assert(m.presence_score > 0);
    printf("  ok: CSI 52-tone fusion detects live human presence blip\n");
}

static void test_nmap_v4_persistence(void)
{
    mm_state_t a, b;
    mm_init(&a);
    mm_toggle_wall_world(&a, 2.5f, -3.5f);
    const uint8_t hs[6] = { 9, 8, 7, 6, 5, 4 };
    mm_feed_csi_spread(&a, hs, 0.42f, -60, 1000);

    uint8_t buf[560];
    int len = mm_serialize(&a, buf, sizeof buf);
    assert(len == 528);

    mm_init(&b);
    assert(mm_deserialize(&b, buf, len));
    assert(mm_sector_count(&b) == mm_sector_count(&a));
    assert(mm_wall_count(&b) == mm_wall_count(&a));

    // Corrupt a byte -> CRC32 must reject
    buf[100] ^= 0x55;
    assert(!mm_deserialize(&b, buf, len));
    printf("  ok: stack-free NMAP v4 persistence round-trip & CRC32 rejection\n");
}

int main(void)
{
    test_stationary_no_false_people();
    test_moving_person_detected();
    test_hotspot_extended_range_walls_and_people();
    test_gs_sar_gyro_wall_contour();
    test_csi_human_fusion();
    test_nmap_v4_persistence();
    printf("minimap-host: all checks passed\n");
    return 0;
}
