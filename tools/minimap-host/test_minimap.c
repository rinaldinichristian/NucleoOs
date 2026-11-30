// test_minimap.c — host verification of minimap_core.c + presence_detect.c.
// Exercises both selectable modes (MM_MODE_SCAN and MM_MODE_LIVE), multi-AP wall detection,
// live CSI presence heat projection (single-link router + dual-link Faro), and binary persistence.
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

// Deterministic PRNG for synthetic CSI frames
static uint32_t s_rng = 0xC0FFEE42u;
static float randf(void)
{
    s_rng = s_rng * 1664525u + 1013904223u;
    return (float)(s_rng >> 8) / (float)(1u << 24);
}

// Feed synthetic 52-tone L-LTF CSI frames (calm room vs moving person)
static void feed_csi_burst(pd_state_t *pd, float noise_amp, float motion_amp, int frames, int8_t rssi, uint32_t *t_ms)
{
    int8_t buf[128];
    for (int f = 0; f < frames; f++) {
        memset(buf, 0, sizeof buf);
        float ph = (float)f * 0.25f;
        for (int i = 1; i < 64; i++) {
            int k = i < 32 ? i : i - 64;
            if (k == 0 || k > 26 || k < -26) continue;
            // Base static room multipath profile + small noise + optional moving-body modulation
            float base = 40.0f + 12.0f * sinf((float)k * 0.35f);
            float perturb = (randf() - 0.5f) * 2.0f * noise_amp
                          + motion_amp * sinf((float)k * 0.7f + ph) * (0.5f + randf());
            float amp = base + perturb;
            if (amp < 4.0f) amp = 4.0f;
            if (amp > 110.0f) amp = 110.0f;
            float angle = randf() * 6.2832f;   // random per-packet phase (CFO)
            buf[2 * i]     = (int8_t)(amp * sinf(angle));
            buf[2 * i + 1] = (int8_t)(amp * cosf(angle));
        }
        pd_feed(pd, buf, (int)sizeof buf, rssi, false);
        if ((f % 4) == 3) {
            *t_ms += 80;
            pd_step(pd, *t_ms);
        }
    }
}

// Simulate RSSI from an AP at (ax, ay) to (ux, uy) with a concrete vertical wall at x = 12 (y = 2..13).
static int8_t sim_rssi(float ax, float ay, int ux, int uy)
{
    float dx = (float)ux - ax, dy = (float)uy - ay;
    float d_m = sqrtf(dx * dx + dy * dy) * MM_CELL_M;
    if (d_m < 0.5f) d_m = 0.5f;
    float rssi = -36.0f - 22.0f * log10f(d_m / 0.5f);
    // If segment crosses vertical wall at x = 12 between y=2..13, add 16 dB concrete attenuation.
    if ((ax < 12.0f && ux > 12) || (ax > 12.0f && ux < 12)) {
        float t = (12.0f - ax) / ((float)ux - ax);
        float y_hit = ay + t * ((float)uy - ay);
        if (y_hit >= 2.0f && y_hit <= 13.0f) rssi -= 16.0f;
    }
    if (rssi < -95.0f) rssi = -95.0f;
    if (rssi > -25.0f) rssi = -25.0f;
    return (int8_t)lroundf(rssi);
}

int main(void)
{
    printf("minimap-host: testing minimap_core.c + presence_detect.c\n");

    mm_state_t mm;
    mm_init(&mm);

    // 1. Mode selection
    CHECK(mm.mode == MM_MODE_SCAN, "starts in MM_MODE_SCAN");
    mm_toggle_mode(&mm);
    CHECK(mm.mode == MM_MODE_LIVE, "toggle switches to MM_MODE_LIVE");
    mm_toggle_mode(&mm);
    CHECK(mm.mode == MM_MODE_SCAN, "toggle switches back to MM_MODE_SCAN");

    // 2. Multi-AP walk-scan wall mapping (simulated 2-room apartment with wall at x=12)
    const uint8_t bssid_r[6] = { 0xAA, 0xBB, 0xCC, 0x00, 0x00, 0x01 };
    const uint8_t bssid_2[6] = { 0xAA, 0xBB, 0xCC, 0x00, 0x00, 0x02 };
    const uint8_t bssid_3[6] = { 0xAA, 0xBB, 0xCC, 0x00, 0x00, 0x03 };

    // Walk left room (x=4..10, y=4..11) and right room (x=14..19, y=4..11), never stepping on x=12
    const int waypoints[][2] = {
        {6, 5}, {6, 8}, {6, 10}, {9, 6}, {9, 9},
        {15, 5}, {15, 8}, {15, 10}, {18, 6}, {18, 9},
        {5, 7}, {16, 7}, {14, 6}, {14, 9}, {10, 7}
    };
    for (int pass = 0; pass < 3; pass++) {
        for (size_t i = 0; i < sizeof(waypoints) / sizeof(waypoints[0]); i++) {
            mm.cur_x = waypoints[i][0];
            mm.cur_y = waypoints[i][1];
            mm_scan_obs_t obs[3] = {
                { {0xAA,0xBB,0xCC,0,0,1}, "HomeRouter", 6,  sim_rssi(6.0f, 7.0f,  mm.cur_x, mm.cur_y) },
                { {0xAA,0xBB,0xCC,0,0,2}, "MeshEast",   11, sim_rssi(18.0f, 7.0f, mm.cur_x, mm.cur_y) },
                { {0xAA,0xBB,0xCC,0,0,3}, "GuestNorth", 1,  sim_rssi(6.0f, 4.0f,  mm.cur_x, mm.cur_y) }
            };
            mm_feed_scan(&mm, obs, 3, bssid_r);
        }
    }
    (void)bssid_2; (void)bssid_3;

    CHECK(mm.n_aps == 3, "tracked all 3 nearby hotspots");
    CHECK(mm.router_ap_idx == 0 && mm.aps[0].is_router, "identified associated router");
    int walls_on_partition = 0;
    for (int y = 3; y <= 12; y++) {
        if (mm_cell_is_wall(&mm.grid[y][11]) || mm_cell_is_wall(&mm.grid[y][12]) || mm_cell_is_wall(&mm.grid[y][13]))
            walls_on_partition++;
    }
    CHECK(walls_on_partition >= 3, "detected wall attenuation along x=12 partition");
    CHECK(!mm_cell_is_wall(&mm.grid[7][6]), "visited room interior stays open floor");

    // 3. Manual wall toggle
    mm_toggle_wall(&mm, 2, 2);
    CHECK(mm_cell_is_wall(&mm.grid[2][2]), "manual wall toggle sets wall");
    mm_toggle_wall(&mm, 2, 2);
    CHECK(!mm_cell_is_wall(&mm.grid[2][2]), "second toggle clears manual wall");

    // 4. Binary save/load round-trip
    uint8_t blob[2048];
    int n = mm_serialize(&mm, blob, (int)sizeof blob);
    CHECK(n > 0, "mm_serialize succeeds");
    mm_state_t restored;
    mm_init(&restored);
    CHECK(mm_deserialize(&restored, blob, n), "mm_deserialize succeeds");
    CHECK(restored.n_aps == mm.n_aps && mm_wall_count(&restored) == mm_wall_count(&mm),
          "restored map matches APs and wall count");
    blob[10] ^= 0xFF;   // corrupt payload
    CHECK(!mm_deserialize(&restored, blob, n), "corrupted map rejected by FNV-1a checksum");

    // 5. Switch to LIVE mode: CSI presence detection + Fresnel corridor heat projection
    mm_set_mode(&mm, MM_MODE_LIVE);
    mm.cur_x = 15;
    mm.cur_y = 8;

    pd_state_t pd_router, pd_faro;
    uint32_t t_ms = 1000;
    pd_init(&pd_router, 0.35f, t_ms);
    pd_init(&pd_faro, 0.35f, t_ms);

    // Calibrate both detectors for 7 seconds in a still room
    feed_csi_burst(&pd_router, 1.5f, 0.0f, 360, -52, &t_ms);
    uint32_t t_faro = 1000;
    feed_csi_burst(&pd_faro, 1.5f, 0.0f, 360, -56, &t_faro);
    CHECK(pd_router.phase == PD_RUN && !pd_router.present, "router CSI calibrated & clear in still room");

    mm_step_live(&mm, &pd_router, &pd_faro, t_ms);
    CHECK(mm.peak_heat < 40, "minimap heat stays low when room is clear");

    // Inject walking motion on both router and Faro links
    feed_csi_burst(&pd_router, 1.5f, 22.0f, 120, -52, &t_ms);
    feed_csi_burst(&pd_faro, 1.5f, 20.0f, 120, -56, &t_faro);
    mm_step_live(&mm, &pd_router, &pd_faro, t_ms);
    CHECK(pd_router.present && pd_faro.present, "both CSI links detect walking person");
    CHECK(mm.peak_heat >= 140, "LIVE mode projects strong presence heat onto minimap");

    // Switching back to SCAN clears live heat while preserving mapped walls & APs
    int walls_before = mm_wall_count(&mm);
    mm_set_mode(&mm, MM_MODE_SCAN);
    CHECK(mm.peak_heat == 0 && mm_wall_count(&mm) == walls_before,
          "switching back to SCAN clears live heat and keeps mapped walls");

    printf(s_fail ? "minimap-host: %d FAILED\n" : "minimap-host: all checks passed\n", s_fail);
    return s_fail ? 1 : 0;
}
