# GovScan — passive gov / sub-GHz signal radar detector for Flipper Zero

A radar-detector-style scanner: it sweeps the Flipper's CC1101 radio
across government and sub-GHz bands, reads RSSI (received signal
strength) at each step, and shows how strong the signal is — FAR /
SIGNAL / WARM / HOT / VERY CLOSE — with a big bar, a beep rate that
speeds up as the signal gets stronger, and vibration on HOT and above.

> **NOT TESTED ON REAL HARDWARE.** Built with uFBT (SDK 1.5.1 /
> API 88.2) and passed APPCHK on the VM. Run it on your Flipper
> first — that is the real test.

## What's new in v1.1

- **RADIO BUSY fixed.** v1.0 said "RADIO BUSY / Another app holds
  the Sub-GHz radio" on the very first scan, with no other app
  running. Root cause: `subghz_devices_begin()` *always* returns
  false for the internal CC1101, because its interconnect has
  `.begin = NULL` (stock 1.5.1:
  `lib/subghz/devices/cc1101_int/cc1101_int_interconnect.c`) and
  `devices.c` only calls `begin` when it is non-NULL. v1.0 treated
  that false as "radio busy". It was never busy — the check was
  wrong. The stock SubGHz app only calls `begin()` on the external
  path, and the stock TxRx worker calls it and ignores the return.
  v1.1 does the same. Start order now follows the stock worker
  (reset, idle, load preset, then per step idle → set frequency →
  flush RX → enter RX) and stop order is idle, sleep, end.
- **Second bug found while tracing the first:** v1.0's menu
  navigation callback returned `true`, and the dispatcher only
  stops when it returns `false` — so Back from the menu never
  exited the app at all. It now returns `false`, and the menu has
  an explicit **Exit** item. Both paths run the same free path,
  which stops the timer and releases the radio.
- **450–512 MHz UHF band added**, menu-toggleable (default ON).
- **Hop mode added**: menu toggle Sweep / Hop. Hop shuffles the
  step list (Fisher-Yates) and reshuffles every pass.
- **Error screens are honest now:** NO RADIO (no CC1101 found),
  RADIO BUSY (genuinely held), and NO FREQUENCIES (region/HAL
  refused every step) are three different screens. OK retries
  the start from any of them.

## Passive only

Receive / RSSI only. This app **never transmits**: there is no TX
call anywhere in it. No jamming, no decryption, no P25 decode, no
demodulation of any content. It cannot tell you **who** is
transmitting or **what** they are saying — only that energy is
present on a frequency, and roughly how strong it is.

## Bands scanned

| Frequency | Label | What lives there |
|---|---|---|
| 315 MHz (spot) | 315MHz | Generic sub-GHz activity (key fobs, sensors) |
| 380–400 MHz | DoD P25 | DoD / federal P25 trunking |
| 406.1–420 MHz | Federal | Federal band |
| 433.92 MHz (spot) | 433MHz | Generic sub-GHz activity |
| **450–512 MHz** | UHF 450 | **UHF public safety / federal (incl. T-band)** |
| 764–776 MHz | 700 PS | 700 MHz public safety |
| 794–806 MHz | 700 PS | 700 MHz public safety |
| 851–869 MHz | 800 Trk | 800 MHz public safety trunking |
| 902–928 MHz | ISM 900 | ISM / sub-GHz activity |

### 450–512 MHz toggle

Menu → **450-512 MHz: ON/OFF**. Default ON. When OFF, the UHF
steps are excluded from the ALL and PUBSAFE sweeps; when ON,
they're included. No rebuild needed — the menu label always shows
the current state, and the scan screen's bottom line shows
`UHF ON` / `UHF OFF`. The band is in the PUBSAFE group as well as
ALL, so Left/Right to PUBSAFE still includes it while it's on.

### Pass times (30 ms/step, 200 kHz steps)

| Sweep | Steps | Time per pass |
|---|---|---|
| ALL, UHF on (default) | 828 | ~25 s |
| ALL, UHF off | 517 | ~15 s |
| PUBSAFE, UHF on | 524 | ~16 s |
| PUBSAFE, UHF off | 213 | ~6 s |
| FED 380–420 | 171 | ~5 s |
| ISM 315/433/900 | 133 | ~4 s |

### Hop mode

Menu → **Scan: SWEEP / HOP**. Default SWEEP.

- **Sweep** walks the steps in ascending frequency order.
- **Hop** visits the *same* steps in a shuffled order
  (Fisher-Yates, seeded from the RTC clock + tick counter) and
  reshuffles on every full pass and whenever the band group or
  UHF toggle changes. Same 30 ms/step, same RSSI / hold / beep
  logic — only the visit order changes. A frequency-hopping
  transmitter that a sequential sweep steps past can be caught
  by a hop landing on it mid-burst. The scan screen shows `HOP`
  or `SWEEP` (or `HOLD`) on the status line.

## Proximity meter (RSSI → distance feel)

| RSSI | Level | Beep | Vibration |
|---|---|---|---|
| < −90 dBm | FAR / COLD | silent | — |
| −90 to −75 dBm | SIGNAL | every 1000 ms | — |
| −75 to −60 dBm | WARM | every 500 ms | — |
| −60 to −45 dBm | HOT | every 250 ms | on entering HOT |
| > −45 dBm | VERY CLOSE | every 120 ms | on entering + every 1 s while there |

Auto-hold: at −60 dBm (HOT) and above the sweep locks onto that
frequency and keeps sampling it. Any key resumes the sweep.

## What it can and cannot detect — read this first

- **RSSI is NOT distance.** A weak nearby transmitter and a strong
  distant one read the same. Walls, terrain, antennas, and transmit
  power all move the numbers. The meter is a "getting warmer /
  colder" feel, not a rangefinder.
- **RSSI is NOT identity, NOT direction, NOT content.** A hit at
  385 MHz means energy on 385 MHz. It does not say it is police,
  federal, or a garage door — only the band label tells you what
  *usually* lives there.
- **VHF government band (138–174 MHz) is NOT scanned.** The stock
  CC1101 only covers ~300–928 MHz. This app cannot see VHF, and
  does not pretend to.
- **No 2.4 GHz.** That needs the WiFi devboard, which this app does
  not use.
- **Stock HAL path ranges filter some steps at runtime.** The
  stock firmware's `is_frequency_valid` only accepts 300–348,
  387–464, and 779–928 MHz, so on stock firmware only 450–464 of
  the UHF band is scannable and the whole 764–776 band is skipped
  (the app asks the radio per step, so whatever your firmware
  allows is what gets scanned — Unleashed may allow more). The
  same filter drops 380–386.9 MHz on stock.
- **200 kHz steps can miss a narrowband signal** sitting between
  steps. That is the speed/coverage trade-off, stated, not hidden.
  Hop mode helps with hoppers, not with narrowband signals
  sitting between steps.
- **External CC1101:** GovScan scans with the *internal* radio.
  On entering a scan it probes for an external CC1101 the stock
  way (OTG rail on, check, OTG restored) and shows `EXT` on the
  scan screen if one answers. An attached HotSwap / expansion
  board does not block the internal radio. For a first test,
  remove external modules anyway to rule them out.

## Controls

### Main menu

| Item | Action |
|---|---|
| Start Scan | Enter the scan view |
| 450-512 MHz: ON/OFF | Toggle the UHF band in/out of ALL + PUBSAFE |
| Scan: SWEEP / HOP | Toggle sequential vs shuffled visit order |
| Recent Hits | Last 10 hits |
| About & Limits | Bands, modes, limits, troubleshooting |
| Exit | Clean exit — stops the timer, releases the radio |
| Back (from menu) | Same as Exit |

### Scan screen

| Key | Action |
|---|---|
| OK | Hold on current frequency / resume sweep |
| OK (on an error screen) | Retry starting the radio |
| Long OK | Mute / unmute beeps |
| Left / Right | Cycle band group (ALL → FED → PUBSAFE → ISM) |
| Up / Down | Threshold ±5 dB (−95 to −55 dBm, default −85) |
| Back | Back to menu |

## Troubleshooting

### It still says RADIO BUSY / NO RADIO / NO FREQUENCIES

v1.0's RADIO BUSY was a bug in the app (see "What's new in
v1.1") and should be gone. If v1.1 still shows an error:

1. **Read which screen it is.** NO RADIO = no CC1101 found at
   all. RADIO BUSY = genuinely held by another app. NO
   FREQUENCIES = every step in the selected group was refused —
   try another band group, or turn UHF on.
2. **Close any other radio app first** — SubGHz, Frequency
   Analyzer, any app that uses the radio — then press OK on the
   error screen to retry. The app retries once by itself on
   entering the scan, and OK retries again.
3. **Remove external modules** (HotSwap board / CC1101 expansion
   board) for the first test, then re-add them one at a time.
4. **Reboot the Flipper.** A previous app that crashed or never
   released the radio leaves the lock stuck until reboot.
5. **Exit cleanly** — use menu → Exit, or Back from the menu.
   That path stops the timer and releases the radio
   (idle → sleep → end, then registry deinit), so the next launch
   starts clean.

### What to send back if it still fails

- The exact error screen title (NO RADIO / RADIO BUSY /
  NO FREQUENCIES).
- Firmware name + version (Settings → System → About, e.g.
  Unleashed + version number).
- Whether an external CC1101 / HotSwap board was attached
  (the scan screen shows `EXT` if one was detected).
- Which band group was selected, and whether UHF was ON or OFF.
- Whether a reboot fixed it, and whether OK-retry fixed it.

## Hits log

Detections are kept in a last-10 list (menu → Recent Hits) and
appended to the SD card:

```
/ext/apps_data/gov_scan/hits.log
```

One line per detection event: timestamp, frequency, band, peak
RSSI. A missing SD card never breaks the scan — logging is
best-effort.

## Build

Requires uFBT with the Flipper 1.5.1 SDK (same setup as Volt Probe):

```sh
cd gov-scanner
PYTHONPATH=$HOME/.local/lib/python3.12/site-packages python3.12 -m ufbt build
```

Output: `dist/gov_scan.fap` (17,692 bytes, APPCHK passed, API 88.2,
Target 7). Copy the fresh build into `dist/` — uFBT leaves it in
`~/.ufbt/build/gov_scan.fap`.

Host tests for the pure logic (band table, levels, beep rates,
step list, UHF toggle, hop permutation, formatting) — no SDK needed:

```sh
gcc -Wall -Wextra -I. -o /tmp/gov_scan_logic_test tests/host_test.c gov_scan_logic.c
/tmp/gov_scan_logic_test
# All GovScan logic tests passed.
```

Lint (clang-format) is clean: `ufbt lint` (run `ufbt format`
first if it complains).

## Install (qFlipper)

1. Connect the Flipper over USB and open qFlipper.
2. Copy `dist/gov_scan.fap` to the Flipper SD card at
   `/ext/apps/Sub-GHz/gov_scan.fap` (create the folder if needed).
   If an old `gov_scan.fap` is already there, overwrite it —
   v1.0's file is 13,892 bytes, v1.1's is 17,692 bytes.
3. On the Flipper: Apps → Sub-GHz → GovScan.
4. Menu → Start Scan. Hold the Flipper upright; the stock antenna
   is the PCB trace, so orientation matters — rotate it if a
   signal reads weak.
5. First test: UHF ON, Sweep, ALL group, no external module
   attached. Then try Hop, and re-attach the external module to
   confirm the `EXT` tag shows.

## Files

| File | What it is |
|---|---|
| `gov_scan.c` | App: UI, sweep timer, radio, beeps, vibration, SD log |
| `gov_scan_logic.h` / `.c` | Pure logic: band table, levels, bar, formatting, step list, hop shuffle |
| `tests/host_test.c` | Host tests for the logic (gcc, no SDK) |
| `application.fam` | uFBT manifest (appid `gov_scan`, v1.1) |
| `gov_scan_10px.png` | App icon |
| `dist/gov_scan.fap` | Built app, APPCHK passed |
