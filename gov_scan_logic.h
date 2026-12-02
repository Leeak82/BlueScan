/*
 * gov_scan_logic.h — pure logic for GovScan (no Flipper includes).
 *
 * Kept separate from gov_scan.c so it can be host-tested with plain
 * gcc (see tests/host_test.c). Frequencies are in Hz, RSSI in dBm.
 *
 * HONEST LIMITS, baked into the band table itself:
 *  - The stock CC1101 in the Flipper Zero only covers ~300-928 MHz.
 *    The VHF government band (138-174 MHz) is OUT OF RANGE for this
 *    radio and is NOT in the table — this app cannot see it, and it
 *    does not pretend to.
 *  - 2.4 GHz is also out of range for the CC1101 (needs the WiFi
 *    devboard, which this app does not use).
 *  - RSSI measures received energy at one frequency. It says
 *    "something is transmitting here, roughly this strong". It does
 *    NOT identify who is transmitting, what they are saying, or
 *    which direction they are in. Walls, terrain, antennas and
 *    transmit power all move the numbers.
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Coarse sweep step. 200 kHz keeps a full sweep of all bands fast
 * enough to be useful (~15 s) while still catching any signal wider
 * than a couple hundred kHz. Narrowband signals between steps can
 * be missed — that is the speed/coverage trade-off, stated here. */
#define GOV_SCAN_STEP_HZ 200000u

/* Hit threshold: RSSI at/above this counts as a signal worth
 * showing and logging. Default -85 dBm; adjustable on the Flipper
 * with Up/Down in 5 dB steps. */
#define GOV_THRESHOLD_DEFAULT_DBM (-85)
#define GOV_THRESHOLD_MIN_DBM     (-95)
#define GOV_THRESHOLD_MAX_DBM     (-55)

/* RSSI at/above this auto-holds the sweep (Hot and above). */
#define GOV_HOLD_RSSI_DBM (-60.0f)

/* Bar mapping: -100 dBm = empty, -30 dBm = full. */
#define GOV_RSSI_FLOOR_DBM (-100.0f)
#define GOV_RSSI_CEIL_DBM  (-30.0f)

#define GOV_MAX_STEPS 900 /* 828 steps with UHF 450-512 on, 517 with it off */
#define GOV_MAX_HITS  10

typedef enum {
    GovGroupAll, /* sweep every band */
    GovGroupFed, /* 380-420 MHz federal */
    GovGroupPubSafe, /* 450-512 UHF + 700/800 MHz public safety */
    GovGroupIsm, /* 315 / 433 / 902-928 MHz */
    GovGroupCount,
} GovGroup;

/* Visit order for a pass. Sweep walks the steps in ascending
 * frequency; Hop visits the same steps in a shuffled order. */
typedef enum {
    GovScanModeSweep,
    GovScanModeHop,
    GovScanModeCount,
} GovScanMode;

typedef enum {
    GovLevelCold, /* < -90 dBm: nothing / far */
    GovLevelSignal, /* -90..-75 dBm */
    GovLevelWarm, /* -75..-60 dBm */
    GovLevelHot, /* -60..-45 dBm */
    GovLevelVeryClose, /* > -45 dBm */
    GovLevelCount,
} GovLevel;

/* One scannable band. step_hz == 0 means a single spot frequency
 * (start_hz == stop_hz). */
typedef struct {
    uint32_t start_hz;
    uint32_t stop_hz;
    uint32_t step_hz;
    const char* name; /* full name, for the log + Hits screen */
    const char* short_name; /* short name, fits the scan screen */
    GovGroup group;
    bool uhf_band; /* true only for the 450-512 MHz band: it can be
                     * toggled off from the menu without rebuilding */
} GovBand;

/* The full band table. */
const GovBand* gov_bands(size_t* count);

/* Band containing freq_hz, or NULL if none (e.g. a gap between
 * bands, or a frequency the radio cannot reach). */
const GovBand* gov_band_for_freq(uint32_t freq_hz);

/* Short label for a band group, for the status line. */
const char* gov_group_label(GovGroup group);

/* "SWEEP" / "HOP" — label for a scan mode, for the menu + scan screen. */
const char* gov_mode_label(GovScanMode mode);

/* Radar-detector proximity level for an RSSI reading. */
GovLevel gov_proximity_level(float rssi_dbm);

/* Big display label for a level. */
const char* gov_level_label(GovLevel level);

/* Beep interval for a level in ms. 0 = silent (Cold). Faster beep
 * = stronger signal, like a radar detector. */
uint32_t gov_beep_interval_ms(GovLevel level);

/* Bar fill, 0..width, for an RSSI reading. */
uint8_t gov_rssi_to_bar(float rssi_dbm, uint8_t width);

/* "385.125 MHz" — integer math only, no %f (the firmware build
 * rejects float in variadic calls). */
void gov_fmt_freq(char* dst, size_t size, uint32_t freq_hz);

/* "-72 dBm" — integer math only. */
void gov_fmt_rssi(char* dst, size_t size, float rssi_dbm);

/* Build the flat sweep list for a group, in ascending frequency
 * order. `valid` is a predicate for frequencies the radio/region
 * actually allows (pass NULL to accept everything — the host test
 * does this; the app passes subghz_devices_is_frequency_valid).
 * When `uhf_enabled` is false the 450-512 MHz band is left out.
 * Returns the step count; *skipped counts frequencies rejected by
 * `valid` (e.g. stock-HAL path ranges: only 450-464 of the UHF
 * band, and no 764-776, pass is_frequency_valid on stock).
 * Never writes more than max entries. */
size_t gov_build_steps(
    GovGroup group,
    bool uhf_enabled,
    uint32_t* out,
    size_t max,
    bool (*valid)(uint32_t freq_hz, void* ctx),
    void* ctx,
    size_t* skipped);

/* Fisher-Yates shuffle of a step list, in place, driven by a
 * xorshift32 PRNG seeded with `seed` (seed 0 is replaced with a
 * fixed non-zero value, so the shuffle is still defined). Same
 * seed + same input = same output, so Hop mode is host-testable.
 * Every step appears exactly once — only the order changes. */
void gov_shuffle_steps(uint32_t* steps, size_t count, uint32_t seed);

#ifdef __cplusplus
}
#endif
