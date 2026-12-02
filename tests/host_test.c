/*
 * host_test.c — host tests for gov_scan_logic.c (gcc only, no SDK).
 *
 *   gcc -Wall -Wextra -I.. -o /tmp/gov_scan_logic_test tests/host_test.c ../gov_scan_logic.c
 *   /tmp/gov_scan_logic_test
 */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "gov_scan_logic.h"

static int failures = 0;

#define CHECK(cond, msg)                                   \
    do {                                                   \
        if(!(cond)) {                                      \
            printf("FAIL: %s (line %d)\n", msg, __LINE__); \
            failures++;                                    \
        }                                                  \
    } while(0)

static bool accept_all(uint32_t freq_hz, void* ctx) {
    (void)freq_hz;
    (void)ctx;
    return true;
}

static bool reject_below_387(uint32_t freq_hz, void* ctx) {
    (void)ctx;
    return freq_hz >= 387000000u;
}

static int cmp_u32(const void* a, const void* b) {
    uint32_t x = *(const uint32_t*)a;
    uint32_t y = *(const uint32_t*)b;
    return (x > y) - (x < y);
}

int main(void) {
    /* Band table: 9 entries, ascending. */
    size_t count = 0;
    const GovBand* bands = gov_bands(&count);
    CHECK(count == 9, "9 bands in table");
    for(size_t i = 1; i < count; i++) {
        CHECK(bands[i].start_hz > bands[i - 1].start_hz, "bands ascending");
    }

    /* Mode labels. */
    CHECK(strcmp(gov_mode_label(GovScanModeSweep), "SWEEP") == 0, "sweep label");
    CHECK(strcmp(gov_mode_label(GovScanModeHop), "HOP") == 0, "hop label");

    /* Band lookup. */
    CHECK(gov_band_for_freq(315000000u) != NULL, "315 in a band");
    CHECK(strcmp(gov_band_for_freq(315000000u)->short_name, "315MHz") == 0, "315 short name");
    CHECK(gov_band_for_freq(385000000u) != NULL, "385 in DoD band");
    CHECK(strcmp(gov_band_for_freq(385000000u)->short_name, "DoD P25") == 0, "385 band name");
    CHECK(gov_band_for_freq(410000000u) != NULL, "410 in Federal band");
    CHECK(gov_band_for_freq(433920000u) != NULL, "433.92 in a band");
    CHECK(gov_band_for_freq(460000000u) != NULL, "460 in UHF band");
    CHECK(strcmp(gov_band_for_freq(460000000u)->short_name, "UHF 450") == 0, "460 band name");
    CHECK(gov_band_for_freq(500000000u) != NULL, "500 in UHF band");
    CHECK(gov_band_for_freq(770000000u) != NULL, "770 in 700 PS band");
    CHECK(gov_band_for_freq(800000000u) != NULL, "800 in 700 PS band");
    CHECK(gov_band_for_freq(860000000u) != NULL, "860 in 800 Trk band");
    CHECK(gov_band_for_freq(915000000u) != NULL, "915 in ISM band");
    /* Gaps and out-of-range return NULL. */
    CHECK(gov_band_for_freq(200000000u) == NULL, "200 MHz (VHF) not in any band");
    CHECK(gov_band_for_freq(150000000u) == NULL, "150 MHz VHF gov not in any band");
    CHECK(gov_band_for_freq(600000000u) == NULL, "600 MHz gap is NULL");
    CHECK(gov_band_for_freq(2400000000u) == NULL, "2.4 GHz not in any band");

    /* Proximity levels, incl. boundaries. */
    CHECK(gov_proximity_level(-120.0f) == GovLevelCold, "-120 cold");
    CHECK(gov_proximity_level(-91.0f) == GovLevelCold, "-91 cold");
    CHECK(gov_proximity_level(-90.0f) == GovLevelSignal, "-90 signal");
    CHECK(gov_proximity_level(-75.0f) == GovLevelWarm, "-75 warm");
    CHECK(gov_proximity_level(-60.0f) == GovLevelHot, "-60 hot");
    CHECK(gov_proximity_level(-45.0f) == GovLevelHot, "-45 hot");
    CHECK(gov_proximity_level(-44.0f) == GovLevelVeryClose, "-44 very close");
    CHECK(gov_proximity_level(-30.0f) == GovLevelVeryClose, "-30 very close");
    CHECK(strcmp(gov_level_label(GovLevelVeryClose), "VERY CLOSE") == 0, "label very close");
    CHECK(strcmp(gov_level_label(GovLevelCold), "FAR / COLD") == 0, "label cold");

    /* Beep intervals get faster as the signal gets stronger. */
    CHECK(gov_beep_interval_ms(GovLevelCold) == 0, "cold silent");
    CHECK(gov_beep_interval_ms(GovLevelSignal) == 1000, "signal 1000 ms");
    CHECK(gov_beep_interval_ms(GovLevelWarm) == 500, "warm 500 ms");
    CHECK(gov_beep_interval_ms(GovLevelHot) == 250, "hot 250 ms");
    CHECK(gov_beep_interval_ms(GovLevelVeryClose) == 120, "very close 120 ms");

    /* Bar mapping. */
    CHECK(gov_rssi_to_bar(-120.0f, 122) == 0, "bar empty below floor");
    CHECK(gov_rssi_to_bar(-100.0f, 122) == 0, "bar empty at floor");
    CHECK(gov_rssi_to_bar(-30.0f, 122) == 122, "bar full at ceiling");
    CHECK(gov_rssi_to_bar(-20.0f, 122) == 122, "bar full above ceiling");
    uint8_t mid = gov_rssi_to_bar(-65.0f, 122);
    CHECK(mid == 61, "bar half at -65 dBm");

    /* Formatting (no %f — integer math only). */
    char buf[32];
    gov_fmt_freq(buf, sizeof(buf), 385125000u);
    CHECK(strcmp(buf, "385.125 MHz") == 0, "fmt 385.125");
    gov_fmt_freq(buf, sizeof(buf), 315000000u);
    CHECK(strcmp(buf, "315.000 MHz") == 0, "fmt 315.000");
    gov_fmt_freq(buf, sizeof(buf), 433920000u);
    CHECK(strcmp(buf, "433.920 MHz") == 0, "fmt 433.920");
    gov_fmt_rssi(buf, sizeof(buf), -72.4f);
    CHECK(strcmp(buf, "-72 dBm") == 0, "fmt -72 dBm");
    gov_fmt_rssi(buf, sizeof(buf), -45.0f);
    CHECK(strcmp(buf, "-45 dBm") == 0, "fmt -45 dBm");

    /* Step list, all bands, UHF on, no filter: 517 + 311 UHF = 828. */
    uint32_t steps[GOV_MAX_STEPS];
    size_t skipped = 0;
    size_t n =
        gov_build_steps(GovGroupAll, true, steps, GOV_MAX_STEPS, accept_all, NULL, &skipped);
    CHECK(n == 828, "all-bands step count 828 (517 + 311 UHF)");
    CHECK(skipped == 0, "no skips with accept-all");
    CHECK(steps[0] == 315000000u, "first step 315 MHz");
    CHECK(steps[n - 1] == 928000000u, "last step 928 MHz");
    for(size_t i = 1; i < n; i++) {
        CHECK(steps[i] > steps[i - 1], "steps ascending");
    }

    /* UHF toggle OFF: the 450-512 steps drop out of ALL and PUBSAFE. */
    n = gov_build_steps(GovGroupAll, false, steps, GOV_MAX_STEPS, accept_all, NULL, &skipped);
    CHECK(n == 517, "all-bands UHF off 517 steps");
    for(size_t i = 0; i < n; i++) {
        CHECK(steps[i] < 450000000u || steps[i] > 512000000u, "no UHF step when off");
    }
    n = gov_build_steps(GovGroupPubSafe, true, steps, GOV_MAX_STEPS, accept_all, NULL, &skipped);
    CHECK(n == 524, "pubsafe UHF on 524 steps (213 + 311)");
    n = gov_build_steps(GovGroupPubSafe, false, steps, GOV_MAX_STEPS, accept_all, NULL, &skipped);
    CHECK(n == 213, "pubsafe UHF off 213 steps");

    /* Group filters. */
    n = gov_build_steps(GovGroupFed, true, steps, GOV_MAX_STEPS, accept_all, NULL, &skipped);
    CHECK(n == 171, "fed group 171 steps (101 + 70)");
    n = gov_build_steps(GovGroupIsm, true, steps, GOV_MAX_STEPS, accept_all, NULL, &skipped);
    CHECK(n == 133, "ism group 133 steps (2 spots + 131)");
    CHECK(steps[0] == 315000000u, "ism first step 315");
    CHECK(steps[1] == 433920000u, "ism second step 433.92");

    /* Region-lock simulation: reject below 387 MHz (stock firmware
     * refuses 380-386). 380-386.8 is 35 steps of the 380-400 band,
     * plus the 315 MHz spot also falls below 387. */
    n = gov_build_steps(GovGroupAll, true, steps, GOV_MAX_STEPS, reject_below_387, NULL, &skipped);
    CHECK(n == 828 - 36, "region lock drops 36 steps");
    CHECK(skipped == 36, "36 skipped reported");
    CHECK(steps[0] == 387000000u, "first step after lock is 387 MHz");

    /* NULL predicate = accept everything. */
    n = gov_build_steps(GovGroupAll, true, steps, GOV_MAX_STEPS, NULL, NULL, &skipped);
    CHECK(n == 828, "NULL predicate accepts all");

    /* Hop mode: shuffle visits every step exactly once, in a
     * different order than sequential, deterministically per seed. */
    uint32_t seq[GOV_MAX_STEPS];
    uint32_t hop1[GOV_MAX_STEPS];
    uint32_t hop2[GOV_MAX_STEPS];
    size_t hn = gov_build_steps(GovGroupAll, true, seq, GOV_MAX_STEPS, accept_all, NULL, &skipped);
    memcpy(hop1, seq, hn * sizeof(uint32_t));
    memcpy(hop2, seq, hn * sizeof(uint32_t));
    gov_shuffle_steps(hop1, hn, 12345u);
    gov_shuffle_steps(hop2, hn, 12345u);
    CHECK(memcmp(hop1, hop2, hn * sizeof(uint32_t)) == 0, "same seed, same hop order");
    CHECK(memcmp(hop1, seq, hn * sizeof(uint32_t)) != 0, "hop order differs from sweep");
    /* Same multiset: sort a copy and compare against sequential. */
    uint32_t sorted[GOV_MAX_STEPS];
    memcpy(sorted, hop1, hn * sizeof(uint32_t));
    qsort(sorted, hn, sizeof(uint32_t), cmp_u32);
    CHECK(memcmp(sorted, seq, hn * sizeof(uint32_t)) == 0, "hop is a permutation of sweep");
    gov_shuffle_steps(hop2, hn, 999u);
    CHECK(memcmp(hop1, hop2, hn * sizeof(uint32_t)) != 0, "different seed, different order");
    /* Edge cases: NULL/0 steps and seed 0 must not crash, and a
     * seed-0 shuffle is still a permutation. */
    gov_shuffle_steps(NULL, 0, 1u);
    uint32_t one = seq[0];
    gov_shuffle_steps(&one, 1, 0u);
    CHECK(one == seq[0], "single-step shuffle leaves the step alone");
    memcpy(hop2, seq, hn * sizeof(uint32_t));
    gov_shuffle_steps(hop2, hn, 0u);
    memcpy(sorted, hop2, hn * sizeof(uint32_t));
    qsort(sorted, hn, sizeof(uint32_t), cmp_u32);
    CHECK(memcmp(sorted, seq, hn * sizeof(uint32_t)) == 0, "seed-0 shuffle is a permutation");

    if(failures == 0) {
        printf("All GovScan logic tests passed.\n");
        return 0;
    }
    printf("%d test(s) FAILED.\n", failures);
    return 1;
}
