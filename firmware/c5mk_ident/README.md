# Signal identification and analog pictures in C5MK

Adds two commands to the lap timer's ESP32-C5 firmware, so the same board scans, times laps, says what kind of
video signal is on a frequency (analog / HDZero / DJI) and takes a still picture of an analog one.

## Licence and credit

This folder is a modification of **[FPVGate C5MK](https://github.com/LouisHitchcock/FPVGateC5MK) by Louis Hitchcock**
(release v1.2.6), and is licensed like it, **[CC BY-NC-SA 4.0](https://creativecommons.org/licenses/by-nc-sa/4.0/):
non-commercial use only**. It is not covered by this repository's GPL-3.0. Changes: `ident.cpp`, `ident.h`,
`sigid_rhythm.h`, `picture.cpp`, `picture.h`, `vpic.h` (new) and `c5mk.patch` (the `I` and `V` link commands, the `id`
and `pic` console commands, a quicker capture in `dump.cpp`).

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

## Picture of an analog signal

In the app, Scanner tab, **🔍 Type** → **Manuel**: tap the signal, then **📷 Get picture**. The sweep stops and a
240×180 black-and-white picture appears. Analog only: HDZero and DJI are digital and proprietary. Two kinds:

- **⚡ Image** (what Get picture takes, about 0.5 s): one video field, so nothing moves in it, but it is coarse and the
  on-screen text is hard to read.
- **🔤 OSD** (about 1 s): a long exposure. The on-screen text, which doesn't move, comes out sharp; the rest is smeared.

Over Bluetooth the whole picture is on the phone in about 3 s (Image) and 3.5 s (OSD), 2 s of which is the transfer.
A picture asked over Bluetooth is sent over Bluetooth only: the USB port, at 115200 baud, would slow it down.

- App to S3: `C5:PIC:5658` (or `C5:PIC:5658,OSD`) → `PIC,5658,B,240,180`, one `PIC,5658,R,<row>,<pixels>` per row, `PIC,5658,E`
  (or `PIC,5658,NONE`: no analog video there). A pixel is one character, `'0' + grey / 4`.
- Link to the C5: `V,5658` (long exposure: `W,5658`) → `v,5658,B,240,180`, `d,<n>,<80 pixels>`, `v,5658,E` (or `v,5658,NONE`).
- C5 USB console: `pic 5658` or `pic 5658 osd` prints the picture in hexadecimal.

**How it works** (`vpic.h`). The radio can only record 102 µs at a time, about 1.6 video lines. Both pictures take
two steps:

1. **Find the timing** (0.1 to 1 s): captures at random moments are FM-demodulated; the line period is fitted over all
   the sync pulses seen, and the vertical sync gives the top of the picture. NTSC or PAL is detected.
2. **Take the picture** from **one video field** (1/60 s), so that nothing in it has time to move: a capture is aimed at
   a line, painted, then the next one at the first line still to come. To keep up, the painting is coarse (a lookup
   table instead of arctangents, 3 samples per pixel). It gets about 80 of the 240 lines; the others are interpolated.
   Large shapes are clean, small on-screen text is hard to read.

The long exposure repeats step 2 until a second has passed (at least 12 fields), starting each field on a different
line, and averages: every line gets caught many times over. Between fields the timing is nudged to stay on the
transmitter's.

The 53 KB of buffers sit in the unused half of the SRAM bank reserved for the radio, which the console command
`sramtest` checks.

Tried on a real transmitter on R1 (NTSC, a few metres away) on 2026-12-10, with the camera being waved around.
Earlier versions: random captures over 3 s for the long exposure (more stripes, three times longer); for the snapshot,
one aimed capture per line over 6 fields (0.1 s), which gave a comb effect on movement. Not tested: PAL on real
hardware, weak signals.

Host test on a simulated transmitter:
`cc -O2 -Wall -I firmware/c5mk_ident firmware/tests/c5mk_picture_test.c -lm -o /tmp/pictest && /tmp/pictest`.

## Build and flash

```sh
git clone https://github.com/LouisHitchcock/FPVGateC5MK && cd FPVGateC5MK && git checkout v1.2.6
git apply <repo>/firmware/c5mk_ident/c5mk.patch
cp <repo>/firmware/c5mk_ident/{ident.cpp,ident.h,sigid_rhythm.h,picture.cpp,picture.h,vpic.h} multipilot/src/
cd multipilot && pio run -e c5zero -t upload --upload-port <port>
```

Use PlatformIO Core **6.1.18** with Python 3.10-3.13 (6.2 fails to link with this platform).

**Antenna:** this build uses the **external antenna** of the Waveshare ESP32-C5-Zero (IPEX connector): it drives the
board's antenna switch (GPIO26 high). Plug an antenna in, or the C5 will hardly hear anything. Signal levels differ
from the on-board antenna, so the lap-timer and localization calibrations have to be redone.

To go back to the official firmware, flash C5MK's `release/c5zero/` files as its `release/README.md` describes.

## Update from the app

Once a C5 runs this firmware (the first flash has to go through its USB port), it can be updated through the timer, over
the two link wires: in the app, connection panel, **⬆ Mettre à jour le C5**. The app downloads `c5/firmware.bin` from
its website, sends it to the S3 (`C5FW:` commands, see `C5Update.h`), which checks it and writes it into the C5
(C5MK's "firmware update" link protocol). The C5 goes back to the old firmware by itself if the new one doesn't start.

To offer a new build: copy `multipilot/.pio/build/c5zero/firmware.bin` to `web/c5/` and upload it with the app.
