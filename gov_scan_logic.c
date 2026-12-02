/*
 * gov_scan_logic.c — pure logic for GovScan. See gov_scan_logic.h
 * for the honest-limits note: CC1101 range is ~300-928 MHz only.
 */
#include "gov_scan_logic.h"

#include <stdio.h>
#include <string.h>

/* Band table. Order matters: gov_build_steps emits in table order,
 * which is ascending frequency. Keep it sorted. */
static const GovBand gov_band_table[] = {
    /* 315 MHz — generic sub-GHz activity check (key fobs, sensors). */
    {315000000u, 315000000u, 0, "315 MHz sub-GHz", "315MHz", GovGroupIsm, false},
    /* 380-400 MHz — DoD / federal P25 trunking. */
    {380000000u,
     400000000u,
     GOV_SCAN_STEP_HZ,
     "DoD / Fed P25 380-400",
     "DoD P25",
     GovGroupFed,
     false},
    /* 406.1-420 MHz — federal. */
    {406100000u, 420000000u, GOV_SCAN_STEP_HZ, "Federal 406-420", "Federal", GovGroupFed, false},
    /* 433.92 MHz — generic sub-GHz activity check. */
    {433920000u, 433920000u, 0, "433.92 MHz sub-GHz", "433MHz", GovGroupIsm, false},
    /* 450-512 MHz — UHF public safety / federal (incl. T-band).
     * One band, 311 steps at 200 kHz. Toggleable from the menu.
     * NOTE: stock firmware's HAL only accepts 450-464 of this
     * (its RF-path ranges are 300-348 / 387-464 / 779-928 MHz),
     * so on stock the rest is skipped at runtime by the `valid`
     * predicate; Unleashed may accept more. The step list is
     * built through that predicate either way, never assumed. */
    {450000000u,
     512000000u,
     GOV_SCAN_STEP_HZ,
     "UHF PubSafe/Fed 450-512",
     "UHF 450",
     GovGroupPubSafe,
     true},
    /* 764-776 MHz — 700 MHz public safety. NOTE: also outside
     * the stock HAL path ranges (779-928 starts at 779), so on
     * stock this whole band is skipped at runtime. */
    {764000000u,
     776000000u,
     GOV_SCAN_STEP_HZ,
     "700MHz PubSafe 764-776",
     "700 PS",
     GovGroupPubSafe,
     false},
    /* 794-806 MHz — 700 MHz public safety. */
    {794000000u,
     806000000u,
     GOV_SCAN_STEP_HZ,
     "700MHz PubSafe 794-806",
     "700 PS",
     GovGroupPubSafe,
     false},
    /* 851-869 MHz — 800 MHz public safety trunking. */
    {851000000u,
     869000000u,
     GOV_SCAN_STEP_HZ,
     "800MHz Trunk 851-869",
     "800 Trk",
     GovGroupPubSafe,
     false},
    /* 902-928 MHz — ISM / sub-GHz activity. */
    {902000000u, 928000000u, GOV_SCAN_STEP_HZ, "ISM 900 902-928", "ISM 900", GovGroupIsm, false},
};
#define GOV_BAND_COUNT (sizeof(gov_band_table) / sizeof(gov_band_table[0]))

const GovBand* gov_bands(size_t* count) {
    if(count) *count = GOV_BAND_COUNT;
    return gov_band_table;
}

const GovBand* gov_band_for_freq(uint32_t freq_hz) {
    for(size_t i = 0; i < GOV_BAND_COUNT; i++) {
        if(freq_hz >= gov_band_table[i].start_hz && freq_hz <= gov_band_table[i].stop_hz) {
            return &gov_band_table[i];
        }
    }
    return NULL;
}

const char* gov_group_label(GovGroup group) {
    switch(group) {
    case GovGroupAll:
        return "ALL";
    case GovGroupFed:
        return "FED";
    case GovGroupPubSafe:
        return "PUBSAFE";
    case GovGroupIsm:
        return "ISM";
    default:
        return "ALL";
    }
}

const char* gov_mode_label(GovScanMode mode) {
    switch(mode) {
    case GovScanModeSweep:
        return "SWEEP";
    case GovScanModeHop:
        return "HOP";
    default:
        return "SWEEP";
    }
}

GovLevel gov_proximity_level(float rssi_dbm) {
    if(rssi_dbm > -45.0f) return GovLevelVeryClose;
    if(rssi_dbm >= -60.0f) return GovLevelHot;
    if(rssi_dbm >= -75.0f) return GovLevelWarm;
    if(rssi_dbm >= -90.0f) return GovLevelSignal;
    return GovLevelCold;
}

const char* gov_level_label(GovLevel level) {
    switch(level) {
    case GovLevelCold:
        return "FAR / COLD";
    case GovLevelSignal:
        return "SIGNAL";
    case GovLevelWarm:
        return "WARM";
    case GovLevelHot:
        return "HOT";
    case GovLevelVeryClose:
        return "VERY CLOSE";
    default:
        return "FAR / COLD";
    }
}

uint32_t gov_beep_interval_ms(GovLevel level) {
    switch(level) {
    case GovLevelSignal:
        return 1000;
    case GovLevelWarm:
        return 500;
    case GovLevelHot:
        return 250;
    case GovLevelVeryClose:
        return 120;
    case GovLevelCold:
    default:
        return 0;
    }
}

uint8_t gov_rssi_to_bar(float rssi_dbm, uint8_t width) {
    if(rssi_dbm <= GOV_RSSI_FLOOR_DBM) return 0;
    if(rssi_dbm >= GOV_RSSI_CEIL_DBM) return width;
    float frac = (rssi_dbm - GOV_RSSI_FLOOR_DBM) / (GOV_RSSI_CEIL_DBM - GOV_RSSI_FLOOR_DBM);
    return (uint8_t)(frac * (float)width);
}

void gov_fmt_freq(char* dst, size_t size, uint32_t freq_hz) {
    if(dst == NULL || size == 0) return;
    uint32_t mhz = freq_hz / 1000000u;
    uint32_t khz = (freq_hz % 1000000u) / 1000u;
    snprintf(dst, size, "%lu.%03lu MHz", (unsigned long)mhz, (unsigned long)khz);
}

void gov_fmt_rssi(char* dst, size_t size, float rssi_dbm) {
    if(dst == NULL || size == 0) return;
    int v = (int)(rssi_dbm < 0.0f ? rssi_dbm - 0.5f : rssi_dbm + 0.5f);
    snprintf(dst, size, "%d dBm", v);
}

size_t gov_build_steps(
    GovGroup group,
    bool uhf_enabled,
    uint32_t* out,
    size_t max,
    bool (*valid)(uint32_t freq_hz, void* ctx),
    void* ctx,
    size_t* skipped) {
    size_t count = 0;
    size_t skip = 0;
    if(out == NULL || max == 0) {
        if(skipped) *skipped = 0;
        return 0;
    }
    for(size_t b = 0; b < GOV_BAND_COUNT; b++) {
        const GovBand* band = &gov_band_table[b];
        if(group != GovGroupAll && band->group != group) continue;
        if(band->uhf_band && !uhf_enabled) continue;
        if(band->step_hz == 0) {
            /* Spot frequency. */
            if(valid && !valid(band->start_hz, ctx)) {
                skip++;
                continue;
            }
            if(count < max) out[count++] = band->start_hz;
        } else {
            for(uint32_t f = band->start_hz; f <= band->stop_hz; f += band->step_hz) {
                if(valid && !valid(f, ctx)) {
                    skip++;
                    continue;
                }
                if(count < max) {
                    out[count++] = f;
                } else {
                    break;
                }
                /* Guard against overflow on the last step. */
                if(f > band->stop_hz - band->step_hz) break;
            }
        }
    }
    if(skipped) *skipped = skip;
    return count;
}

/* xorshift32 — small, deterministic, no libc rand() state. */
static uint32_t gov_prng_next(uint32_t* state) {
    uint32_t x = *state;
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    *state = x;
    return x;
}

void gov_shuffle_steps(uint32_t* steps, size_t count, uint32_t seed) {
    if(steps == NULL || count < 2) return;
    uint32_t state = (seed != 0) ? seed : 0x9E3779B9u;
    /* Fisher-Yates: for i from the end down, swap steps[i] with a
     * random earlier-or-equal entry. Every permutation is equally
     * likely and every step appears exactly once. */
    for(size_t i = count - 1; i > 0; i--) {
        size_t j = (size_t)(gov_prng_next(&state) % (uint32_t)(i + 1));
        uint32_t tmp = steps[i];
        steps[i] = steps[j];
        steps[j] = tmp;
    }
}
