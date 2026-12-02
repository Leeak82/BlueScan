/*
 * gov_scan.c — "GovScan" Flipper Zero app (.fap, uFBT).
 *
 * A PASSIVE radar-detector-style scanner for government / sub-GHz
 * radio activity. It sweeps the CC1101 across the bands in
 * gov_scan_logic.h, reads RSSI (received signal strength) at each
 * step, and shows how strong the signal is — FAR / SIGNAL / WARM /
 * HOT / VERY CLOSE — with a bar, a beep rate that rises with
 * strength, and vibration on HOT and above.
 *
 * PASSIVE ONLY. Receive / RSSI only. This app NEVER transmits:
 * no TX call exists anywhere in it, no jamming, no decryption,
 * no P25 decode, no demodulation of any content. It cannot tell
 * you WHO is transmitting or WHAT they are saying — only that
 * energy is present on a frequency, and roughly how strong it is.
 *
 * HONEST LIMITS (also in the README and the About screen):
 *  - Stock CC1101 covers ~300-928 MHz. The VHF government band
 *    (138-174 MHz) is OUT OF RANGE and is not scanned.
 *  - No 2.4 GHz (that needs the WiFi devboard, not used here).
 *  - RSSI is NOT distance. A weak nearby transmitter and a strong
 *    distant one read the same. Walls, terrain, antennas and
 *    transmit power all move the numbers.
 *  - Stock firmware region lock may refuse some frequencies
 *    (notably 380-386 MHz); skipped steps are counted and shown.
 *  - 200 kHz steps: a narrowband signal sitting between steps can
 *    be missed. Speed/coverage trade-off, stated, not hidden.
 *
 * NOT TESTED ON REAL HARDWARE. Built and app-checked on the VM;
 * Anthony runs it on his Flipper first.
 *
 * Radio path: the SDK's subghz device layer against the internal
 * CC1101 (subghz_device_cc1101_int), OOK 650 kHz preset (wide
 * bandwidth = good energy detector), RX mode only.
 *
 * v1.1 RADIO FIX — why v1.0 always said RADIO BUSY on first scan:
 * subghz_devices_begin() ALWAYS returns false for the internal
 * CC1101, because its interconnect has .begin = NULL (stock 1.5.1:
 * lib/subghz/devices/cc1101_int/cc1101_int_interconnect.c) and
 * devices.c only calls begin when it is non-NULL, otherwise it
 * returns false (lib/subghz/devices/devices.c). v1.0 treated that
 * false as "another app holds the radio". It was never held — the
 * check itself was wrong. The stock SubGHz app never checks
 * begin's return for the internal device: its radio_device_set()
 * calls begin() only on the external path, and the TxRx worker
 * (lib/subghz/subghz_tx_rx_worker.c) calls begin() and ignores
 * the return. v1.1 does the same: begin is called and its return
 * is ignored for the internal device. Only a missing device, or
 * a failed begin on an external device, is an error.
 * Start order follows the stock worker: reset, idle, load
 * preset, then per step idle -> set frequency -> flush RX ->
 * enter RX. Stop order: idle, sleep, end. Never leaves the
 * device begun after a failed start.
 *
 * v1.1 also fixes a second bug found while tracing the first:
 * the menu navigation callback returned true, and the dispatcher
 * only stops when it returns false — so Back from the menu never
 * exited the app at all. It now returns false, and the menu has
 * an explicit Exit item. Both paths run the same free path,
 * which stops the timer and releases the radio.
 */
#include <furi.h>
#include <furi_hal_rtc.h>
#include <gui/gui.h>
#include <gui/view_dispatcher.h>
#include <gui/modules/submenu.h>
#include <gui/modules/text_box.h>
#include <gui/canvas.h>
#include <lib/datetime/datetime.h>
#include <lib/subghz/devices/cc1101_int/cc1101_int_interconnect.h>
#include <lib/subghz/devices/devices.h>
#include <lib/subghz/devices/preset.h>
#include <notification/notification.h>
#include <notification/notification_messages.h>
#include <power/power_service/power.h>
#include <storage/storage.h>
#include <string.h>

#include "gov_scan_logic.h"

#define TAG             "GovScan"
#define GOV_TIMER_MS    30
#define GOV_LOG_DIR     "/ext/apps_data/gov_scan"
#define GOV_LOG_PATH    "/ext/apps_data/gov_scan/hits.log"
/* Re-log the same frequency if it is still the strongest hit and
 * at least this many timer ticks (~60 s) have passed. */
#define GOV_RELOG_TICKS (60 * 1000 / GOV_TIMER_MS)

typedef enum {
    GovViewMenu,
    GovViewScan,
    GovViewInfo,
} GovView;

/* Distinct radio failures — v1.0 collapsed all of these into one
 * "RADIO BUSY" screen, which is how a begin() quirk (see the file
 * header) got reported as "another app holds the radio". */
typedef enum {
    GovRadioOk,
    GovRadioNoDevice, /* no CC1101 in the device registry */
    GovRadioBeginFailed, /* begin failed (external device only) */
    GovRadioNoFrequencies, /* region/HAL refused every step */
} GovRadioError;

/* Main-menu item indices — keep in sync with the submenu setup in
 * gov_scan_app_alloc() and gov_update_menu_labels(). */
#define GOV_MENU_SCAN  0
#define GOV_MENU_UHF   1
#define GOV_MENU_MODE  2
#define GOV_MENU_HITS  3
#define GOV_MENU_ABOUT 4
#define GOV_MENU_EXIT  5

typedef struct {
    uint32_t freq_hz;
    float peak_dbm;
    char time_str[20]; /* "12-01 18:52:33" */
    char band_name[24];
} GovHit;

typedef struct {
    Gui* gui;
    ViewDispatcher* view_dispatcher;
    Submenu* submenu;
    TextBox* text_box;
    View* scan_view;
    FuriTimer* timer;
    NotificationApp* notification;
    Storage* storage;

    GovGroup group;
    int8_t threshold_dbm;
    bool muted;
    bool hold;
    bool radio_on;
    bool radio_ok;
    GovRadioError radio_error;
    bool uhf_enabled; /* 450-512 MHz band in the sweep, default ON */
    GovScanMode scan_mode; /* Sweep (sequential) or Hop (shuffled) */
    bool ext_detected; /* an external CC1101 answered the probe */
    char device_name[16]; /* "cc1101_int" — what we are scanning with */
    const SubGhzDevice* radio_dev; /* internal CC1101, via registry */

    uint32_t steps[GOV_MAX_STEPS];
    size_t step_count;
    size_t step_idx;
    size_t skipped;
    uint32_t sweep_count;

    uint32_t cur_freq_hz;
    float cur_rssi;
    float peak_rssi;
    uint32_t hold_freq_hz;
    GovLevel level;
    GovLevel prev_level;

    uint32_t tick;
    uint32_t last_beep_tick;
    uint32_t last_vibro_tick;

    GovHit hits[GOV_MAX_HITS];
    uint8_t hit_count;
    uint8_t hit_next;
    uint32_t last_hit_freq;
    float last_hit_peak;
    uint32_t last_hit_tick;

    char hits_text[1800];
    GovView info_return_view;
} GovScanApp;

/* Scan view model (locking: written by the timer, drawn by GUI). */
typedef struct {
    GovScanApp* app;
    uint32_t freq_hz;
    float rssi;
    float peak;
    GovLevel level;
    bool hold;
    bool muted;
    bool radio_ok;
    GovRadioError radio_error;
    bool uhf_enabled;
    GovScanMode scan_mode;
    bool ext_detected;
    int8_t threshold;
    GovGroup group;
    uint32_t sweeps;
} GovScanModel;

/* Short beep, radar-detector style. Rate (not pitch) carries the
 * proximity info — faster beep = stronger signal. */
static const NotificationSequence gov_seq_beep = {
    &message_note_c6,
    &message_delay_50,
    &message_sound_off,
    NULL,
};

/* ------------------------------------------------------------------ */
/* Radio helpers                                                       */
/* ------------------------------------------------------------------ */

static bool gov_freq_valid(uint32_t freq_hz, void* ctx) {
    GovScanApp* app = ctx;
    if(app == NULL || app->radio_dev == NULL) return false;
    return subghz_devices_is_frequency_valid(app->radio_dev, freq_hz);
}

/* Probe for an external CC1101 the stock way: the external module
 * is powered from the 5V OTG rail, so OTG is enabled just for the
 * probe and restored to its previous state afterwards (this is
 * exactly what subghz_txrx_radio_device_is_external_connected()
 * does in the stock SubGHz app). GovScan still scans with the
 * INTERNAL radio either way — the probe only reports what is
 * attached, so a HotSwap board / expansion board can be ruled in
 * or out on the scan screen instead of guessed at. */
static void gov_probe_external(GovScanApp* app) {
    app->ext_detected = false;
    Power* power = furi_record_open(RECORD_POWER);
    bool was_otg = power_is_otg_enabled(power);
    if(!was_otg) power_enable_otg(power, true);
    const SubGhzDevice* ext = subghz_devices_get_by_name("cc1101_ext");
    if(ext != NULL) {
        app->ext_detected = subghz_devices_is_connect(ext);
    }
    if(!was_otg) power_enable_otg(power, false);
    furi_record_close(RECORD_POWER);
    if(app->ext_detected) {
        FURI_LOG_I(TAG, "External CC1101 detected (using internal anyway)");
    }
}

static bool gov_radio_start(GovScanApp* app) {
    /* The device variable itself is not linkable from external apps;
     * the supported path is the runtime registry lookup. */
    app->radio_error = GovRadioOk;
    app->radio_dev = NULL;
    gov_probe_external(app);
    app->radio_dev = subghz_devices_get_by_name(SUBGHZ_DEVICE_CC1101_INT_NAME);
    if(app->radio_dev == NULL) {
        FURI_LOG_W(TAG, "No internal CC1101 in device registry");
        app->radio_error = GovRadioNoDevice;
        return false;
    }
    snprintf(
        app->device_name, sizeof(app->device_name), "%s", subghz_devices_get_name(app->radio_dev));
    const SubGhzDevice* dev = app->radio_dev;
    /* DO NOT treat begin()'s return as a failure for the internal
     * device: its interconnect .begin is NULL, so begin() ALWAYS
     * returns false for it (see the file header). The stock TxRx
     * worker calls begin() and ignores the return; the stock
     * SubGHz app only calls begin() on the external path. v1.0
     * treated that false as RADIO BUSY — that was the whole bug. */
    (void)subghz_devices_begin(dev);
    /* Stock worker order: reset, idle, load preset. The frequency
     * is set per step by gov_set_freq(), before entering RX. */
    subghz_devices_reset(dev);
    subghz_devices_idle(dev);
    /* Wide-bandwidth OOK preset: we only care about energy (RSSI),
     * not demodulating anything. RX only — no TX call, ever. */
    subghz_devices_load_preset(dev, FuriHalSubGhzPresetOok650Async, NULL);
    app->radio_on = true;
    return true;
}

static void gov_radio_stop(GovScanApp* app) {
    if(app->radio_on && app->radio_dev != NULL) {
        /* Stock worker stop order: idle, sleep, end. */
        subghz_devices_idle(app->radio_dev);
        subghz_devices_sleep(app->radio_dev);
        subghz_devices_end(app->radio_dev);
        app->radio_on = false;
    }
    /* Drop the stale pointer: a later start re-looks it up, and
     * gov_freq_valid() refuses everything while it is NULL. */
    app->radio_dev = NULL;
}

static void gov_set_freq(GovScanApp* app, uint32_t freq_hz) {
    /* Frequency change goes through IDLE: the HAL's set_frequency
     * calibrates the chip and waits for IDLE, and the stock worker
     * sets the frequency while idle, then flushes and re-enters
     * RX. v1.0 set the frequency while already in RX. */
    subghz_devices_idle(app->radio_dev);
    uint32_t actual = subghz_devices_set_frequency(app->radio_dev, freq_hz);
    subghz_devices_flush_rx(app->radio_dev);
    subghz_devices_set_rx(app->radio_dev);
    app->cur_freq_hz = actual;
    app->peak_rssi = -120.0f;
}

static uint32_t gov_hop_seed(GovScanApp* app) {
    DateTime dt;
    furi_hal_rtc_get_datetime(&dt);
    uint32_t seed = ((uint32_t)dt.hour * 3600u + (uint32_t)dt.minute * 60u + (uint32_t)dt.second);
    seed ^= (app->tick << 7) ^ 0x9E3779B9u;
    return (seed != 0) ? seed : 0x85EBCA6Bu;
}

static void gov_rebuild_steps(GovScanApp* app) {
    app->step_count = gov_build_steps(
        app->group,
        app->uhf_enabled,
        app->steps,
        GOV_MAX_STEPS,
        gov_freq_valid,
        app,
        &app->skipped);
    app->step_idx = 0;
    app->sweep_count = 0;
    if(app->scan_mode == GovScanModeHop && app->step_count > 1) {
        gov_shuffle_steps(app->steps, app->step_count, gov_hop_seed(app));
    }
    if(app->step_count > 0) {
        gov_set_freq(app, app->steps[0]);
    }
}

static void gov_advance(GovScanApp* app) {
    if(app->step_count == 0) return;
    app->step_idx++;
    if(app->step_idx >= app->step_count) {
        app->step_idx = 0;
        app->sweep_count++;
        /* Hop mode: a fresh shuffle every pass, so the visit order
         * never settles into a pattern a hopper could dodge. */
        if(app->scan_mode == GovScanModeHop && app->step_count > 1) {
            gov_shuffle_steps(app->steps, app->step_count, gov_hop_seed(app));
        }
    }
    gov_set_freq(app, app->steps[app->step_idx]);
}

/* ------------------------------------------------------------------ */
/* Hit recording + SD log                                              */
/* ------------------------------------------------------------------ */

static void gov_log_hit(GovScanApp* app, uint32_t freq_hz, float peak_dbm) {
    const GovBand* band = gov_band_for_freq(freq_hz);
    DateTime dt;
    furi_hal_rtc_get_datetime(&dt);

    /* In-memory ring, newest overwrites oldest after 10. */
    GovHit* hit = &app->hits[app->hit_next];
    hit->freq_hz = freq_hz;
    hit->peak_dbm = peak_dbm;
    snprintf(
        hit->time_str,
        sizeof(hit->time_str),
        "%02u-%02u %02u:%02u:%02u",
        dt.month,
        dt.day,
        dt.hour,
        dt.minute,
        dt.second);
    snprintf(hit->band_name, sizeof(hit->band_name), "%s", band ? band->name : "unknown");
    app->hit_next = (uint8_t)((app->hit_next + 1) % GOV_MAX_HITS);
    if(app->hit_count < GOV_MAX_HITS) app->hit_count++;

    /* SD log: one line per detection event. Best effort — a missing
     * SD card must never break the scan. */
    if(app->storage == NULL) return;
    storage_simply_mkdir(app->storage, GOV_LOG_DIR);
    File* file = storage_file_alloc(app->storage);
    if(storage_file_open(file, GOV_LOG_PATH, FSAM_WRITE, FSOM_OPEN_APPEND)) {
        char freq_buf[24];
        char rssi_buf[16];
        gov_fmt_freq(freq_buf, sizeof(freq_buf), freq_hz);
        gov_fmt_rssi(rssi_buf, sizeof(rssi_buf), peak_dbm);
        char line[128];
        snprintf(
            line,
            sizeof(line),
            "%s, %s, %s, peak %s\n",
            hit->time_str,
            freq_buf,
            hit->band_name,
            rssi_buf);
        storage_file_write(file, line, strlen(line));
        storage_file_close(file);
    }
    storage_file_free(file);
}

static void gov_register_hit(GovScanApp* app, uint32_t freq_hz, float rssi) {
    bool new_freq = (freq_hz != app->last_hit_freq);
    bool peak_better = (rssi >= app->last_hit_peak + 3.0f);
    bool stale = (app->tick - app->last_hit_tick >= GOV_RELOG_TICKS);
    if(new_freq || peak_better || stale) {
        gov_log_hit(app, freq_hz, rssi);
        app->last_hit_freq = freq_hz;
        app->last_hit_peak = rssi;
        app->last_hit_tick = app->tick;
    } else if(rssi > app->last_hit_peak) {
        app->last_hit_peak = rssi;
    }
    if(rssi > app->peak_rssi) app->peak_rssi = rssi;
}

/* ------------------------------------------------------------------ */
/* Sweep timer (30 ms): sample RSSI, step, beep, vibrate              */
/* ------------------------------------------------------------------ */

static void gov_beep_and_vibro(GovScanApp* app) {
    if(app->level >= GovLevelSignal) {
        uint32_t interval_ms = gov_beep_interval_ms(app->level);
        uint32_t interval_ticks = interval_ms / GOV_TIMER_MS;
        if(interval_ticks == 0) interval_ticks = 1;
        if(app->tick - app->last_beep_tick >= interval_ticks) {
            app->last_beep_tick = app->tick;
            if(!app->muted) {
                notification_message(app->notification, &gov_seq_beep);
            }
        }
    }
    if(app->level >= GovLevelHot) {
        if(app->level > app->prev_level) {
            notification_message(app->notification, &sequence_single_vibro);
            app->last_vibro_tick = app->tick;
        } else if(
            app->level == GovLevelVeryClose &&
            app->tick - app->last_vibro_tick >= (1000 / GOV_TIMER_MS)) {
            notification_message(app->notification, &sequence_single_vibro);
            app->last_vibro_tick = app->tick;
        }
    }
    app->prev_level = app->level;
}

/* Push app state into the scan view model. Called every timer
 * tick AND right after a (failed) start attempt, so the error
 * screen shows the real failure immediately — the timer only runs
 * while the radio is up, so the error path would otherwise never
 * refresh the model. */
static void gov_push_model(GovScanApp* app) {
    with_view_model(
        app->scan_view,
        GovScanModel * model,
        {
            model->freq_hz = app->cur_freq_hz;
            model->rssi = app->cur_rssi;
            model->peak = app->peak_rssi;
            model->level = app->level;
            model->hold = app->hold;
            model->muted = app->muted;
            model->radio_ok = app->radio_ok;
            model->radio_error = app->radio_error;
            model->uhf_enabled = app->uhf_enabled;
            model->scan_mode = app->scan_mode;
            model->ext_detected = app->ext_detected;
            model->threshold = app->threshold_dbm;
            model->group = app->group;
            model->sweeps = app->sweep_count;
        },
        true);
}

static void gov_timer_callback(void* context) {
    GovScanApp* app = context;
    app->tick++;
    if(!app->radio_ok || !app->radio_on) {
        gov_push_model(app);
        return;
    }

    /* The frequency was set on the previous tick, so this RSSI has
     * had a full 30 ms to settle. */
    float rssi = subghz_devices_get_rssi(app->radio_dev);
    app->cur_rssi = rssi;
    app->level = gov_proximity_level(rssi);

    if(app->hold) {
        /* Parked on one frequency: keep sampling it. */
        if(rssi > app->peak_rssi) app->peak_rssi = rssi;
        if(rssi >= (float)app->threshold_dbm) {
            gov_register_hit(app, app->hold_freq_hz, rssi);
        }
    } else {
        if(rssi >= (float)app->threshold_dbm) {
            gov_register_hit(app, app->cur_freq_hz, rssi);
        }
        if(rssi >= GOV_HOLD_RSSI_DBM) {
            /* Strong hit: auto-hold, like a radar detector
             * locking onto a signal. Any key resumes the sweep. */
            app->hold = true;
            app->hold_freq_hz = app->cur_freq_hz;
            app->peak_rssi = rssi;
            notification_message(app->notification, &sequence_single_vibro);
            app->last_vibro_tick = app->tick;
        } else {
            gov_advance(app);
        }
    }

    gov_beep_and_vibro(app);

    gov_push_model(app);
}

/* ------------------------------------------------------------------ */
/* Scan view                                                           */
/* ------------------------------------------------------------------ */

static void gov_scan_draw(Canvas* canvas, void* context) {
    GovScanModel* model = context;
    canvas_clear(canvas);
    canvas_set_color(canvas, ColorBlack);

    if(!model->radio_ok) {
        /* One screen per failure — v1.0 showed RADIO BUSY for all
         * of these, including a begin() quirk that had nothing to
         * do with another app. OK retries the start. */
        switch(model->radio_error) {
        case GovRadioNoDevice:
            canvas_set_font(canvas, FontPrimary);
            canvas_draw_str(canvas, 2, 14, "NO RADIO");
            canvas_set_font(canvas, FontSecondary);
            canvas_draw_str(canvas, 2, 26, "No CC1101 found in");
            canvas_draw_str(canvas, 2, 36, "the radio registry.");
            canvas_draw_str(canvas, 2, 46, "Reboot the Flipper,");
            canvas_draw_str(canvas, 2, 56, "then try again.");
            break;
        case GovRadioNoFrequencies:
            canvas_set_font(canvas, FontPrimary);
            canvas_draw_str(canvas, 2, 14, "NO FREQUENCIES");
            canvas_set_font(canvas, FontSecondary);
            canvas_draw_str(canvas, 2, 26, "Region / HAL refused");
            canvas_draw_str(canvas, 2, 36, "every step in this");
            canvas_draw_str(canvas, 2, 46, "group. Try another");
            canvas_draw_str(canvas, 2, 56, "group, or enable UHF.");
            break;
        case GovRadioBeginFailed:
        case GovRadioOk:
        default:
            canvas_set_font(canvas, FontPrimary);
            canvas_draw_str(canvas, 2, 14, "RADIO BUSY");
            canvas_set_font(canvas, FontSecondary);
            canvas_draw_str(canvas, 2, 26, "Another app holds the");
            canvas_draw_str(canvas, 2, 36, "Sub-GHz radio. Back");
            canvas_draw_str(canvas, 2, 46, "out, close SubGHz");
            canvas_draw_str(canvas, 2, 56, "apps, then retry.");
            break;
        }
        canvas_draw_str(canvas, 2, 64, "OK = retry");
        return;
    }

    /* Line 1: frequency + band. */
    canvas_set_font(canvas, FontSecondary);
    char buf[64];
    char freq_buf[24];
    gov_fmt_freq(freq_buf, sizeof(freq_buf), model->freq_hz);
    const GovBand* band = gov_band_for_freq(model->freq_hz);
    snprintf(buf, sizeof(buf), "%s %s", freq_buf, band ? band->short_name : "?");
    canvas_draw_str(canvas, 2, 9, buf);
    if(model->muted) {
        canvas_draw_str(canvas, 104, 9, "MUTE");
    } else if(model->ext_detected) {
        /* External CC1101 attached (GovScan still uses internal). */
        canvas_draw_str(canvas, 104, 9, "EXT");
    }

    /* Line 2: big proximity label. */
    canvas_set_font(canvas, FontPrimary);
    canvas_draw_str(canvas, 2, 23, gov_level_label(model->level));

    /* Bar: RSSI -100..-30 dBm mapped to 0..122 px. */
    canvas_draw_frame(canvas, 2, 27, 124, 7);
    uint8_t fill = gov_rssi_to_bar(model->rssi, 122);
    if(fill > 0) canvas_draw_box(canvas, 3, 28, fill, 5);

    /* Line 3: RSSI + peak. */
    canvas_set_font(canvas, FontSecondary);
    char rssi_buf[16], peak_buf[16];
    gov_fmt_rssi(rssi_buf, sizeof(rssi_buf), model->rssi);
    gov_fmt_rssi(peak_buf, sizeof(peak_buf), model->peak);
    snprintf(buf, sizeof(buf), "RSSI %s   Pk %s", rssi_buf, peak_buf);
    canvas_draw_str(canvas, 2, 45, buf);

    /* Line 4: status — HOLD, or the current visit order. */
    snprintf(
        buf,
        sizeof(buf),
        "%s %s thr %d  #%lu",
        model->hold ? "HOLD" : gov_mode_label(model->scan_mode),
        gov_group_label(model->group),
        model->threshold,
        (unsigned long)model->sweeps);
    canvas_draw_str(canvas, 2, 55, buf);

    /* Line 5: key hints + whether the UHF 450-512 band is in. */
    if(model->hold) {
        canvas_draw_str(canvas, 2, 64, "Any key resumes sweep");
    } else {
        snprintf(buf, sizeof(buf), "UHF %s L/R band U/D thr", model->uhf_enabled ? "ON" : "OFF");
        canvas_draw_str(canvas, 2, 64, buf);
    }
}

static void gov_hold_here(GovScanApp* app) {
    app->hold = true;
    app->hold_freq_hz = app->cur_freq_hz;
    app->peak_rssi = app->cur_rssi;
}

static void gov_resume(GovScanApp* app) {
    app->hold = false;
}

/* Forward declaration: the OK key on the error screen retries the
 * start, and entering the scan view starts it the same way. */
static bool gov_scan_start(GovScanApp* app);

static bool gov_scan_input(InputEvent* event, void* context) {
    GovScanApp* app = context;

    /* Radio failed to start: the only useful key is OK = retry.
     * Back still leaves via the view's previous callback. */
    if(!app->radio_ok) {
        bool press = (event->type == InputTypeShort || event->type == InputTypeRepeat);
        if(press && event->key == InputKeyOk) {
            gov_scan_start(app);
            return true;
        }
        return false;
    }

    /* Long OK = mute toggle. */
    if(event->type == InputTypeLong && event->key == InputKeyOk) {
        app->muted = !app->muted;
        return true;
    }

    bool press = (event->type == InputTypeShort || event->type == InputTypeRepeat);
    if(!press) return false;

    if(event->key == InputKeyOk) {
        if(app->hold) {
            gov_resume(app);
        } else {
            gov_hold_here(app);
        }
        return true;
    }

    /* Any other key resumes a hold first, then applies. */
    if(event->key == InputKeyLeft || event->key == InputKeyRight) {
        if(app->hold) gov_resume(app);
        if(event->key == InputKeyRight) {
            app->group = (GovGroup)((app->group + 1) % GovGroupCount);
        } else {
            app->group = (GovGroup)((app->group + GovGroupCount - 1) % GovGroupCount);
        }
        gov_rebuild_steps(app);
        return true;
    }
    if(event->key == InputKeyUp || event->key == InputKeyDown) {
        if(app->hold) gov_resume(app);
        if(event->key == InputKeyUp) {
            app->threshold_dbm += 5;
        } else {
            app->threshold_dbm -= 5;
        }
        if(app->threshold_dbm > GOV_THRESHOLD_MAX_DBM) {
            app->threshold_dbm = GOV_THRESHOLD_MAX_DBM;
        }
        if(app->threshold_dbm < GOV_THRESHOLD_MIN_DBM) {
            app->threshold_dbm = GOV_THRESHOLD_MIN_DBM;
        }
        return true;
    }
    return false;
}

static bool gov_scan_start(GovScanApp* app) {
    app->hold = false;
    app->level = GovLevelCold;
    app->prev_level = GovLevelCold;
    app->cur_rssi = -120.0f;
    app->peak_rssi = -120.0f;
    app->radio_ok = false;
    /* One retry after a short delay: a previous app may still be
     * releasing the radio when the view is entered. For the
     * internal device the start itself cannot fail on begin (see
     * gov_radio_start), so a retry here only helps a genuinely
     * busy or not-yet-ready radio. */
    for(int attempt = 0; attempt < 2 && !app->radio_ok; attempt++) {
        if(attempt > 0) furi_delay_ms(200);
        if(gov_radio_start(app)) {
            gov_rebuild_steps(app);
            if(app->step_count == 0) {
                /* Region / HAL refused every frequency in this group. */
                app->radio_error = GovRadioNoFrequencies;
                gov_radio_stop(app);
                app->radio_ok = false;
            } else {
                app->radio_ok = true;
            }
        }
    }
    /* Push the model even on failure, so the error screen shows
     * the real failure (the timer never runs while the radio is
     * down, so nothing else would refresh it). */
    gov_push_model(app);
    if(app->radio_ok) {
        furi_timer_start(app->timer, furi_ms_to_ticks(GOV_TIMER_MS));
    }
    return app->radio_ok;
}

static void gov_scan_enter(void* context) {
    gov_scan_start((GovScanApp*)context);
}

static void gov_scan_exit(void* context) {
    GovScanApp* app = context;
    furi_timer_stop(app->timer);
    gov_radio_stop(app);
}

static uint32_t gov_scan_previous(void* context) {
    (void)context;
    return GovViewMenu;
}

/* ------------------------------------------------------------------ */
/* Hits + About text                                                   */
/* ------------------------------------------------------------------ */

static void gov_show_hits(GovScanApp* app) {
    char* p = app->hits_text;
    size_t left = sizeof(app->hits_text);
    int n = snprintf(p, left, "Recent hits (last %d)\n\n", GOV_MAX_HITS);
    p += n;
    left -= (size_t)n;

    if(app->hit_count == 0) {
        snprintf(
            p,
            left,
            "No hits yet.\n"
            "Start a scan and wait\n"
            "for a signal above\n"
            "threshold. Hits are\n"
            "also logged to SD:\n"
            "/ext/apps_data/\n"
            "gov_scan/hits.log\n");
        text_box_reset(app->text_box);
        text_box_set_text(app->text_box, app->hits_text);
        text_box_set_focus(app->text_box, TextBoxFocusStart);
        view_dispatcher_switch_to_view(app->view_dispatcher, GovViewInfo);
        return;
    }

    /* Newest first: walk the ring backwards from hit_next. */
    for(uint8_t i = 0; i < app->hit_count && left > 40; i++) {
        uint8_t idx = (uint8_t)((app->hit_next + GOV_MAX_HITS - 1 - i) % GOV_MAX_HITS);
        GovHit* hit = &app->hits[idx];
        char freq_buf[24];
        char rssi_buf[16];
        gov_fmt_freq(freq_buf, sizeof(freq_buf), hit->freq_hz);
        gov_fmt_rssi(rssi_buf, sizeof(rssi_buf), hit->peak_dbm);
        n = snprintf(
            p, left, "%s\n%s\n%s  peak %s\n\n", hit->time_str, freq_buf, hit->band_name, rssi_buf);
        if(n < 0) break;
        p += n;
        left -= (size_t)n;
    }

    text_box_reset(app->text_box);
    text_box_set_text(app->text_box, app->hits_text);
    text_box_set_focus(app->text_box, TextBoxFocusStart);
    view_dispatcher_switch_to_view(app->view_dispatcher, GovViewInfo);
}

static const char* gov_about_text = "GovScan v1.1\n"
                                    "\n"
                                    "PASSIVE ONLY. Receive\n"
                                    "/ RSSI only. This app\n"
                                    "NEVER transmits. No\n"
                                    "jamming, no decryption,\n"
                                    "no P25 decode, no\n"
                                    "content. It only shows\n"
                                    "that energy is present\n"
                                    "on a frequency, and how\n"
                                    "strong it is.\n"
                                    "\n"
                                    "BANDS SCANNED\n"
                                    "315 MHz spot\n"
                                    "380-400 DoD / Fed P25\n"
                                    "406-420 Federal\n"
                                    "433.92 MHz spot\n"
                                    "450-512 UHF PubSafe\n"
                                    "  / Fed (menu toggle)\n"
                                    "764-776 700MHz PubSafe\n"
                                    "794-806 700MHz PubSafe\n"
                                    "851-869 800MHz Trunk\n"
                                    "902-928 ISM 900\n"
                                    "\n"
                                    "SCAN MODES (menu)\n"
                                    "SWEEP: steps in order.\n"
                                    "HOP: shuffled order,\n"
                                    "reshuffled every pass\n"
                                    "— catches hoppers a\n"
                                    "sequential sweep can\n"
                                    "miss. Same 30 ms/step.\n"
                                    "\n"
                                    "WHAT IT CANNOT DO\n"
                                    "VHF gov 138-174 MHz:\n"
                                    "out of range for the\n"
                                    "CC1101, not scanned.\n"
                                    "2.4 GHz: needs the\n"
                                    "WiFi devboard, not\n"
                                    "used here.\n"
                                    "RSSI is NOT distance,\n"
                                    "NOT identity, NOT\n"
                                    "direction, NOT content.\n"
                                    "Walls, terrain,\n"
                                    "antennas and transmit\n"
                                    "power move the numbers.\n"
                                    "Stock HAL only allows\n"
                                    "450-464 of UHF and no\n"
                                    "764-776; those steps\n"
                                    "are skipped at runtime.\n"
                                    "200 kHz steps can miss\n"
                                    "a narrow signal sitting\n"
                                    "between steps.\n"
                                    "\n"
                                    "CONTROLS\n"
                                    "OK: hold / resume\n"
                                    "Long OK: mute beeps\n"
                                    "Left/Right: band group\n"
                                    "Up/Down: threshold\n"
                                    "  -95..-55 dBm, def -85\n"
                                    "Auto-hold at -60 dBm\n"
                                    "(HOT) and above.\n"
                                    "Beep speeds up as the\n"
                                    "signal gets stronger.\n"
                                    "Vibration on HOT and\n"
                                    "VERY CLOSE.\n"
                                    "Menu: Exit releases\n"
                                    "the radio cleanly.\n"
                                    "EXT tag = external\n"
                                    "CC1101 attached; app\n"
                                    "still uses internal.\n"
                                    "\n"
                                    "IF IT SAYS BUSY\n"
                                    "v1.0 always said this\n"
                                    "by mistake (begin() is\n"
                                    "a no-op for internal).\n"
                                    "Fixed in v1.1. If it\n"
                                    "still says so: close\n"
                                    "SubGHz apps, remove\n"
                                    "external modules,\n"
                                    "reboot the Flipper.\n"
                                    "\n"
                                    "LOG\n"
                                    "Hits go to SD:\n"
                                    "/ext/apps_data/\n"
                                    "gov_scan/hits.log\n"
                                    "\n"
                                    "NOT TESTED on real\n"
                                    "hardware yet. Built\n"
                                    "and app-checked on a\n"
                                    "VM. Run it on your\n"
                                    "Flipper first.\n";

static void gov_show_about(GovScanApp* app) {
    app->info_return_view = GovViewMenu;
    text_box_reset(app->text_box);
    text_box_set_text(app->text_box, gov_about_text);
    text_box_set_focus(app->text_box, TextBoxFocusStart);
    view_dispatcher_switch_to_view(app->view_dispatcher, GovViewInfo);
}

static uint32_t gov_info_previous(void* context) {
    GovScanApp* app = context;
    return app->info_return_view;
}

/* ------------------------------------------------------------------ */
/* Menu + dispatcher                                                   */
/* ------------------------------------------------------------------ */

/* Keep the toggle items' labels in step with the state, so the
 * menu itself shows what is on: "450-512 MHz: ON" / "Scan: HOP". */
static void gov_update_menu_labels(GovScanApp* app) {
    char buf[32];
    snprintf(buf, sizeof(buf), "450-512 MHz: %s", app->uhf_enabled ? "ON" : "OFF");
    submenu_change_item_label(app->submenu, GOV_MENU_UHF, buf);
    snprintf(buf, sizeof(buf), "Scan: %s", gov_mode_label(app->scan_mode));
    submenu_change_item_label(app->submenu, GOV_MENU_MODE, buf);
}

static void gov_submenu_callback(void* context, uint32_t index) {
    GovScanApp* app = context;
    if(index == GOV_MENU_SCAN) {
        view_dispatcher_switch_to_view(app->view_dispatcher, GovViewScan);
    } else if(index == GOV_MENU_UHF) {
        app->uhf_enabled = !app->uhf_enabled;
        gov_update_menu_labels(app);
    } else if(index == GOV_MENU_MODE) {
        app->scan_mode = (GovScanMode)((app->scan_mode + 1) % GovScanModeCount);
        gov_update_menu_labels(app);
    } else if(index == GOV_MENU_HITS) {
        gov_show_hits(app);
    } else if(index == GOV_MENU_ABOUT) {
        gov_show_about(app);
    } else if(index == GOV_MENU_EXIT) {
        /* Ends view_dispatcher_run(); gov_scan_app_free() then
         * stops the timer and releases the radio. */
        view_dispatcher_stop(app->view_dispatcher);
    }
}

static bool gov_navigation_callback(void* context) {
    (void)context;
    /* Returning false is what makes the dispatcher stop: v1.0
     * returned true here, so Back from the menu never exited
     * the app at all. With false, Back from the menu runs the
     * same free path as the Exit item. */
    return false;
}

/* ------------------------------------------------------------------ */
/* Alloc / free / entry point                                          */
/* ------------------------------------------------------------------ */

static GovScanApp* gov_scan_app_alloc(void) {
    GovScanApp* app = malloc(sizeof(GovScanApp));
    memset(app, 0, sizeof(GovScanApp));
    app->group = GovGroupAll;
    app->threshold_dbm = GOV_THRESHOLD_DEFAULT_DBM;
    app->muted = false;
    app->uhf_enabled = true; /* 450-512 MHz in the sweep by default */
    app->scan_mode = GovScanModeSweep;
    app->radio_error = GovRadioOk;
    app->cur_rssi = -120.0f;
    app->peak_rssi = -120.0f;
    app->last_hit_freq = 0;
    app->last_hit_peak = -120.0f;
    app->info_return_view = GovViewMenu;

    app->gui = furi_record_open(RECORD_GUI);
    app->notification = furi_record_open(RECORD_NOTIFICATION);
    app->storage = furi_record_open(RECORD_STORAGE);

    subghz_devices_init();

    app->view_dispatcher = view_dispatcher_alloc();
    view_dispatcher_set_event_callback_context(app->view_dispatcher, app);
    view_dispatcher_set_navigation_event_callback(app->view_dispatcher, gov_navigation_callback);
    view_dispatcher_attach_to_gui(app->view_dispatcher, app->gui, ViewDispatcherTypeFullscreen);

    app->submenu = submenu_alloc();
    submenu_add_item(app->submenu, "Start Scan", GOV_MENU_SCAN, gov_submenu_callback, app);
    submenu_add_item(app->submenu, "450-512 MHz: ON", GOV_MENU_UHF, gov_submenu_callback, app);
    submenu_add_item(app->submenu, "Scan: SWEEP", GOV_MENU_MODE, gov_submenu_callback, app);
    submenu_add_item(app->submenu, "Recent Hits", GOV_MENU_HITS, gov_submenu_callback, app);
    submenu_add_item(app->submenu, "About & Limits", GOV_MENU_ABOUT, gov_submenu_callback, app);
    submenu_add_item(app->submenu, "Exit", GOV_MENU_EXIT, gov_submenu_callback, app);
    submenu_set_header(app->submenu, "GovScan");
    view_dispatcher_add_view(app->view_dispatcher, GovViewMenu, submenu_get_view(app->submenu));

    /* Scan view. */
    app->scan_view = view_alloc();
    view_allocate_model(app->scan_view, ViewModelTypeLocking, sizeof(GovScanModel));
    with_view_model(app->scan_view, GovScanModel * model, { model->app = app; }, false);
    view_set_context(app->scan_view, app);
    view_set_draw_callback(app->scan_view, gov_scan_draw);
    view_set_input_callback(app->scan_view, gov_scan_input);
    view_set_previous_callback(app->scan_view, gov_scan_previous);
    view_set_enter_callback(app->scan_view, gov_scan_enter);
    view_set_exit_callback(app->scan_view, gov_scan_exit);
    view_dispatcher_add_view(app->view_dispatcher, GovViewScan, app->scan_view);

    /* Text box view, shared by Hits and About. */
    app->text_box = text_box_alloc();
    text_box_set_font(app->text_box, TextBoxFontText);
    view_set_previous_callback(text_box_get_view(app->text_box), gov_info_previous);
    view_dispatcher_add_view(app->view_dispatcher, GovViewInfo, text_box_get_view(app->text_box));

    app->timer = furi_timer_alloc(gov_timer_callback, FuriTimerTypePeriodic, app);

    return app;
}

static void gov_scan_app_free(GovScanApp* app) {
    furi_timer_stop(app->timer);
    furi_timer_free(app->timer);
    gov_radio_stop(app);
    subghz_devices_deinit();

    view_dispatcher_remove_view(app->view_dispatcher, GovViewMenu);
    view_dispatcher_remove_view(app->view_dispatcher, GovViewScan);
    view_dispatcher_remove_view(app->view_dispatcher, GovViewInfo);
    submenu_free(app->submenu);
    view_free(app->scan_view);
    text_box_free(app->text_box);
    view_dispatcher_free(app->view_dispatcher);
    furi_record_close(RECORD_STORAGE);
    furi_record_close(RECORD_NOTIFICATION);
    furi_record_close(RECORD_GUI);
    free(app);
}

int32_t gov_scan_app(void* p) {
    (void)p;
    GovScanApp* app = gov_scan_app_alloc();
    view_dispatcher_switch_to_view(app->view_dispatcher, GovViewMenu);
    view_dispatcher_run(app->view_dispatcher);
    gov_scan_app_free(app);
    return 0;
}
