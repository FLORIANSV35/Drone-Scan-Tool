# Signal identification in C5MK: analog / HDZero / DJI

Adds one command to the lap timer's ESP32-C5 firmware, so the same board scans, times laps and says what kind of
video signal is on a frequency. Nothing else changes.

## Licence and credit

This folder is a modification of **[FPVGate C5MK](https://github.com/LouisHitchcock/FPVGateC5MK) by Louis Hitchcock**
(release v1.2.6), and is licensed like it, **[CC BY-NC-SA 4.0](https://creativecommons.org/licenses/by-nc-sa/4.0/):
non-commercial use only**. It is not covered by this repository's GPL-3.0. Changes: `ident.cpp`, `ident.h`,
`sigid_rhythm.h` (new) and `c5mk.patch` (the `I` link command and the `id` console command).

The 2.5 ms DJI frame figure comes from FPVDesktopWiFiReceiver / fpvDROID; no code from them is used.

## Use

In the app, Scanner tab, **🔍 Type**:

- **Manuel** (default): tap a signal on the graph, then **Identifier**.
- **Auto**: tap or drag on the graph to set a threshold; every signal above it is identified in turn and re-checked
  every 20 s. A label is erased when its signal drops below the threshold.

Underneath:

- From the app side, to the S3: `C5:ID:5769` → `ID,5769,DJI,5,5,-56` (frequency, type, votes, shots, rough dBm).
  Refused (`BUSY`) while lap-timer pilots are active. Takes about half a second; the sweep waits.
- Link command to the C5: `I,5769` → `i,5769,DJI,5,5,-56`.
- C5 USB console, with each measurement and its raw envelope printed: `id 5769`.

Types: `ANALOG`, `HDZERO`, `DJI`, `NONE`, `OTHER`, `TOO_STRONG`.

## How it decides

Five times, it records the power around the frequency every 50 µs for 80 ms.

| Observation | Answer |
|---|---|
| bursts whose spacing is always a multiple of 2.5 ms, or a clear 2.5 ms rhythm (O4) | `DJI` |
| a pattern repeating every 10 ms, after smoothing over 250 µs if needed (O3) | `DJI` |
| nothing above -80 dBm | `NONE` |
| continuous, constant amplitude | `ANALOG` |
| continuous, amplitude varying like noise | `HDZERO` |
| anything else | `OTHER` |

## Measured on real transmitters (2026-12-09)

| Transmitter | Right answers | Level |
|---|---|---|
| Analog, on R2 | 5 / 5 | -39 dBm |
| HDZero, on R2 | 5 / 5 | -55 to -50 dBm |
| DJI O4, race mode, on R2 | 5 / 5 | -53 to -47 dBm |
| DJI O4, auto mode, 5750-5780 MHz | 12 / 12 | around -55 dBm |
| DJI O3 Air Unit, 40 MHz CH2, sending video, 5775-5815 MHz (2026-12-10) | 10 / 10 | -40 to -35 dBm |

The first three were measured before the last two changes (50 µs step, frame-spacing rule), which only affect bursty
signals. With the O3 rules added, analog and HDZero on R2
were rechecked (7 / 7 each, 2026-12-10), and O4 in auto mode
(6 / 6, 5751-5760 MHz); O4 race mode was not. A DJI transmitter also answers `DJI` far from its centre, at a much
lower level (-85 to -90 dBm). Not tested: weak signals, several transmitters at once, Wi-Fi, Walksnail.

Host test of the frame rule:
`cc -std=c11 -Wall -I firmware/c5mk_ident firmware/tests/c5mk_framed_test.c -o /tmp/framedtest && /tmp/framedtest`.

## Build and flash

```sh
git clone https://github.com/LouisHitchcock/FPVGateC5MK && cd FPVGateC5MK && git checkout v1.2.6
git apply <repo>/firmware/c5mk_ident/c5mk.patch
cp <repo>/firmware/c5mk_ident/{ident.cpp,ident.h,sigid_rhythm.h} multipilot/src/
cd multipilot && pio run -e c5zero -t upload --upload-port <port>
```

Use PlatformIO Core **6.1.18** with Python 3.10-3.13 (6.2 fails to link with this platform).

To go back to the official firmware, flash C5MK's `release/c5zero/` files as its `release/README.md` describes.
