// test_minimap.c — host verification of 32-sector LiDAR minimap_core.c + presence_detect.c.
#include "minimap_core.h"
#include "presence_detect.h"
#include <math.h>
#include <stdio.h>
#include <string.h>

static int s_fail = 0;
#define CHECK(cond, msg) do { \
    if (!(cond)) { fprintf(stderr, "FAIL: %s\n", msg); s_fail++; } \
    else { printf("  ok: %s\n", msg); } \
} while (0)

static uint32_t s_rng = 0xC0FFEE42u;
static float randf(void)
{
    s_rng = s_rng * 1664525u + 1013904223u;
    return (float)(s_rng >> 8) / (float)(1u << 24);
}

static void feed_csi_burst(pd_state_t *pd, float noise_amp, float motion_amp, int frames, int8_t rssi, uint32_t *t_ms)
{
    int8_t buf[128];
    for (int f = 0; f < frames; f++) {
        memset(buf, 0, sizeof buf);
        float ph = (float)f * 0.25f;
        for (int i = 1; i < 64; i++) {
            int k = i < 32 ? i : i - 64;
            if (k == 0 || k > 26 || k < -26) continue;
            float base = 40.0f + 12.0f * sinf((float)k * 0.35f);
            float perturb = (randf() - 0.5f) * 2.0f * noise_amp
                          + motion_amp * sinf((float)k * 0.7f + ph) * (0.5f + randf());
            float amp = base + perturb;
            if (amp < 4.0f) amp = 4.0f;
            if (amp > 110.0f) amp = 110.0f;
            float angle = randf() * 6.2832f;
            buf[2 * i]     = (int8_t)(amp * sinf(angle));
            buf[2 * i + 1] = (int8_t)(amp * cosf(angle));
        }
        pd_feed(pd, buf, (int)sizeof buf, rssi, false);
        if ((f % 4) == 3) { *t_ms += 80; pd_step(pd, *t_ms); }
    }
}

static int8_t sim_rssi(float ax, float ay, int ux, int uy)
{
    float dx = (float)ux - ax, dy = (float)uy - ay;
    float d_m = sqrtf(dx * dx + dy * dy) * MM_CELL_M;
    if (d_m < 0.5f) d_m = 0.5f;
    float rssi = -36.0f - 22.0f * log10f(d_m / 0.5f);
    if ((ax < 12.0f && ux > 12) || (ax > 12.0f && ux < 12)) {
        float t = (12.0f - ax) / ((float)ux - ax);
        float y_hit = ay + t * ((float)uy - ay);
        if (y_hit >= 2.0f && y_hit <= 13.0f) rssi -= 16.0f;
    }
    return (int8_t)lroundf(rssi < -95.0f ? -95.0f : rssi > -25.0f ? -25.0f : rssi);
}

int main(void)
{
    printf("minimap-host: testing 32-sector LiDAR minimap_core.c + presence_detect.c\n");

    mm_state_t mm;
    mm_init(&mm);

    // 1. Modes, views & 5 layer filter presets
    CHECK(mm.mode == MM_MODE_AUTO && mm.view == MM_VIEW_3D, "starts in AUTO mode + 3D LiDAR view");
    mm_cycle_mode(&mm); CHECK(mm.mode == MM_MODE_SCAN, "AUTO -> SCAN");
    mm_cycle_mode(&mm); CHECK(mm.mode == MM_MODE_LIVE, "SCAN -> LIVE");
    mm_cycle_mode(&mm); CHECK(mm.mode == MM_MODE_AUTO, "LIVE -> AUTO");
    mm_toggle_view(&mm); CHECK(mm.view == MM_VIEW_2D, "toggle 3D -> 2D");
    mm_toggle_view(&mm); CHECK(mm.view == MM_VIEW_3D, "toggle 2D -> 3D");
    CHECK(mm.layers == MM_LAY_ALL, "default filter = ALL");
    mm_cycle_filter(&mm); CHECK(mm.layers == MM_LAY_WALLS && !strcmp(mm_filter_name(&mm), "WALL"), "filter WALL");
    mm_cycle_filter(&mm); CHECK(mm.layers == (MM_LAY_WALLS | MM_LAY_MOVERS), "filter W+MV");
    mm_cycle_filter(&mm); CHECK(mm.layers == MM_LAY_DEVICES, "filter DEV");
    mm_cycle_filter(&mm); CHECK(mm.layers == MM_LAY_MOVERS, "filter MOVE");
    mm_cycle_filter(&mm); CHECK(mm.layers == MM_LAY_ALL, "filter wraps to ALL");

    // 2. IMU step dead-reckoning
    int prev_y = mm.cur_y;
    mm_imu_step(&mm, 0.75f);
    CHECK(mm.cur_y < prev_y && mm.imu_steps == 1, "IMU step advances position north");

    // 3. Multi-AP walk-scan wall mapping
    const uint8_t bssid_r[6] = { 0xAA, 0xBB, 0xCC, 0x00, 0x00, 0x01 };
    const int waypoints[][2] = {
        {6, 5}, {6, 8}, {6, 10}, {9, 6}, {9, 9},
        {15, 5}, {15, 8}, {15, 10}, {18, 6}, {18, 9},
        {5, 7}, {16, 7}, {14, 6}, {14, 9}, {10, 7}
    };
    uint32_t now = 1000;
    for (int pass = 0; pass < 3; pass++) {
        for (size_t i = 0; i < sizeof(waypoints) / sizeof(waypoints[0]); i++) {
            mm.cur_x = waypoints[i][0]; mm.cur_y = waypoints[i][1];
            mm.pos_x = (float)mm.cur_x; mm.pos_y = (float)mm.cur_y;
            mm_scan_obs_t obs[3] = {
                { {0xAA,0xBB,0xCC,0,0,1}, "HomeRouter", 6,  sim_rssi(6.0f, 7.0f,  mm.cur_x, mm.cur_y) },
                { {0xAA,0xBB,0xCC,0,0,2}, "MeshEast",   11, sim_rssi(18.0f, 7.0f, mm.cur_x, mm.cur_y) },
                { {0xAA,0xBB,0xCC,0,0,3}, "GuestNorth", 1,  sim_rssi(6.0f, 4.0f,  mm.cur_x, mm.cur_y) }
            };
            now += 200;
            mm_feed_scan(&mm, obs, 3, bssid_r, now);
        }
    }
    CHECK(mm.n_nodes == 3 && mm.router_idx == 0, "tracked 3 strong hotspots & identified router");
    int walls_on_partition = 0;
    for (int y = 3; y <= 12; y++)
        if (mm_cell_is_wall(&mm.grid[y][11]) || mm_cell_is_wall(&mm.grid[y][12]) || mm_cell_is_wall(&mm.grid[y][13]))
            walls_on_partition++;
    CHECK(walls_on_partition >= 3, "detected wall attenuation along x=12 partition");

    // 4. 32-sector 360-deg LiDAR perimeter scanning at room scale (2..7 m, not clustered at 0 m)
    mm_state_t dir_mm;
    mm_init(&dir_mm);
    for (int s = 0; s < 8; s++) {
        mm_steer(&dir_mm, 0.785f);
        for (int k = 0; k < 4; k++) mm_feed_csi_spread(&dir_mm, NULL, 0.38f, -60, now + (uint32_t)(s * 4 + k) * 50);
    }
    CHECK(mm_sector_count(&dir_mm) >= 8, "32-sector LiDAR contour populated across 360-deg sweep");

    // 5. Distant weak device rejection (-85 dBm ignored) & strict sustained-trend mover filter
    const uint8_t far_mac[6] = { 0x99, 0x99, 0x99, 0x00, 0x00, 0x01 };
    mm_feed_radio_node(&mm, far_mac, MM_NODE_STA, -85, 6, now + 100);
    CHECK(mm.n_nodes == 3, "weak distant neighbor (-85 dBm) filtered out");

    // Single-packet jitter on a stationary laptop must NOT create a false moving target!
    const uint8_t laptop_mac[6] = { 0x11, 0x22, 0x33, 0x44, 0x55, 0x66 };
    mm_feed_radio_node(&mm, laptop_mac, MM_NODE_STA, -58, 6, now + 200);
    mm_feed_radio_node(&mm, laptop_mac, MM_NODE_STA, -58, 6, now + 300);
    mm_feed_radio_node(&mm, laptop_mac, MM_NODE_STA, -58, 6, now + 400);
    mm_feed_radio_node(&mm, laptop_mac, MM_NODE_STA, -64, 6, now + 500);   // 1-packet dip
    mm_feed_radio_node(&mm, laptop_mac, MM_NODE_STA, -58, 6, now + 600);   // back to normal
    CHECK(mm_active_targets(&mm) == 0, "stationary device 1-packet jitter produces ZERO false movers");

    // Sustained directional RSSI trend (moving phone walking closer) DOES trigger moving target
    const uint8_t phone_mac[6] = { 0xDE, 0xAD, 0xBE, 0xEF, 0x11, 0x22 };
    int8_t walk_rssi[8] = { -74, -74, -74, -67, -60, -52, -45, -39 };
    for (int i = 0; i < 8; i++) mm_feed_radio_node(&mm, phone_mac, MM_NODE_STA, walk_rssi[i], 6, now + 700 + (uint32_t)i * 150);
    CHECK(mm_active_targets(&mm) >= 1, "sustained directional trend promotes moving phone to target");

    // 6. Fixed LAN/Wi-Fi devices trace walls via synchronized attenuation
    mm_state_t dev_mm;
    mm_init(&dev_mm);
    const uint8_t tv_mac[6]  = { 0x10, 0x22, 0x33, 0x44, 0x55, 0x01 };
    const uint8_t spk_mac[6] = { 0x10, 0x22, 0x33, 0x44, 0x55, 0x02 };
    mm_feed_radio_node(&dev_mm, tv_mac,  MM_NODE_STA, -46, 6, 1000);
    mm_feed_radio_node(&dev_mm, spk_mac, MM_NODE_STA, -48, 6, 1000);
    dev_mm.imu_moving = 1;
    dev_mm.cur_x = 18; dev_mm.cur_y = 8; dev_mm.pos_x = 18.0f; dev_mm.pos_y = 8.0f;
    for (int k = 0; k < 6; k++) {
        mm_feed_radio_node(&dev_mm, tv_mac,  MM_NODE_STA, -70, 6, 1500 + (uint32_t)k * 100);
        mm_feed_radio_node(&dev_mm, spk_mac, MM_NODE_STA, -72, 6, 1500 + (uint32_t)k * 100);
    }
    CHECK(mm_wall_count(&dev_mm) >= 1, "fixed LAN/Wi-Fi devices trace walls via synchronized attenuation");

    // 7. Binary save/load round-trip (NMAP v3 with 32-sector contour)
    uint8_t blob[2560];
    int n = mm_serialize(&dir_mm, blob, (int)sizeof blob);
    CHECK(n > 0, "mm_serialize v3 succeeds");
    mm_state_t restored; mm_init(&restored);
    CHECK(mm_deserialize(&restored, blob, n), "mm_deserialize v3 succeeds");
    CHECK(mm_sector_count(&restored) == mm_sector_count(&dir_mm), "restored 32-sector contour matches");
    blob[12] ^= 0xAA;
    CHECK(!mm_deserialize(&restored, blob, n), "corrupted NMAP v3 rejected");

    // 8. Live CSI + Mic human presence blip
    pd_state_t pd_router, pd_faro;
    uint32_t t_ms = 10000, t_faro = 10000;
    pd_init(&pd_router, 0.35f, t_ms); pd_init(&pd_faro, 0.35f, t_faro);
    feed_csi_burst(&pd_router, 1.5f, 0.0f, 360, -52, &t_ms);
    feed_csi_burst(&pd_faro, 1.5f, 0.0f, 360, -56, &t_faro);
    mm_step(&mm, &pd_router, &pd_faro, 10, false, t_ms);
    CHECK(mm.peak_heat < 40 && !mm.targets[0].active, "still room: no false human blip");
    feed_csi_burst(&pd_router, 1.5f, 22.0f, 120, -52, &t_ms);
    feed_csi_burst(&pd_faro, 1.5f, 20.0f, 120, -56, &t_faro);
    mm_step(&mm, &pd_router, &pd_faro, 55, false, t_ms);
    mm_step(&mm, &pd_router, &pd_faro, 55, false, t_ms + 160);
    CHECK(mm.peak_heat >= 140 && mm.targets[0].active, "LIVE fusion detects human presence blip");

    printf(s_fail ? "minimap-host: %d FAILED\n" : "minimap-host: all checks passed\n", s_fail);
    return s_fail ? 1 : 0;
}
