# Signal-type detector: analog / HDZero / DJI (experimental)

A spare **Waveshare ESP32-C5-Zero** plugged in over USB. Not the lap-timing C5, which keeps its own firmware.

## Credit

Built on **C5VRX by Twotoz and the C5VRX contributors**: <https://github.com/Twotoz/C5VRX>, website
<https://twotoz.github.io/C5VRX/> (their Discord invite is there). C5VRX is GPL-3.0-only. It provides the radio
setup, the raw I/Q ring buffer and the analog video detection. Our changes, against commit `8fd2055`:

- `c5vrx.patch`: 4 MB flash layout (smaller flight-log partition), a continuous envelope capture in
  `transport.c`, a received-level accessor in `receiver.c`, the console key `K`, the new source file.
- `sigid.c`, `sigid.h`, `sigid_rhythm.h`: the measurement and the decision.

The idea of telling DJI apart by its 2.5 ms TDD frame, and that figure, come from
[fpvDROID](https://github.com/Auburn/fpvDROID) and
[FPVDesktopWiFiReceiver](https://github.com/Pwn3dP4nd4/fpvdesktopwifireceiver). No code from them is used.

## How it decides

On the tuned channel it records the signal's power every ~25 µs for ~40 ms.

| Observation | Answer |
|---|---|
| clear bursts repeating every ~2.46 ms, whatever the level reads | `DJI` |
| nothing above -80 dBm | `NONE` |
| analog video lines found | `ANALOG` |
| on/off pattern repeating every 2.5 ms | `DJI` |
| continuous, amplitude varying like noise | `HDZERO` |
| continuous, constant amplitude, no video lines | `ANALOG?` |
| bursts without rhythm (Wi-Fi…) | `OTHER` |
| receiver saturated | `TOO_STRONG` (move the transmitter away) |

`level_dbm=-1` means the receiver clips too much to estimate the level: a strong signal is there.

The decision rules have a host test on simulated signals:
`cc -std=c11 -Wall -I firmware/c5_sigid firmware/tests/c5_rhythm_test.c -o /tmp/rhytest && /tmp/rhytest`.

## Measured on real transmitters (2026-12-09)

All on R2 (5695 MHz), one transmitter of each kind, a few metres away.

| Transmitter | Right answers | Level | Video lines | Amplitude variation (`cv`) | On-air time (`duty`) | Period |
|---|---|---|---|---|---|---|
| Analog (NTSC) | 8 / 8 | -47 to -44 dBm | 33-39 | 14-19 % | 100 % | none |
| HDZero | 15 / 15 | -54 to -46 dBm | 0 | 87-157 % | 100 % | none |
| DJI, race mode | 15 / 15 | -68 to -66 dBm | 0 | 182-226 % | 14-17 % | 2453-2461 µs |

Later the same day, with the rules adjusted for DJI's auto mode:

| Transmitter | Right answers | Level | Notes |
|---|---|---|---|
| DJI, auto mode, low power (5780 MHz) | 26 / 30 | -68 to -66 dBm | 51-66 % on air, period 2454-2461 µs; measured just before the last threshold change |
| Analog on R2 | 20 / 20 | -51 dBm | |
| HDZero on R2, very close | 30 / 30 | saturated (-1) | |
| DJI, race mode, on R2 | 30 / 30 | -68 dBm | |

DJI's auto mode is wide: one transmitter answered `DJI` on 11 channels between 5733 and 5809 MHz.

Not tested: weak signals, several transmitters at once, Wi-Fi, Walksnail.

## Build and flash

ESP-IDF **6.0.2**.

```sh
git clone https://github.com/Twotoz/C5VRX && cd C5VRX && git checkout 8fd2055
patch -p1 < <repo>/firmware/c5_sigid/c5vrx.patch
cp <repo>/firmware/c5_sigid/*.c <repo>/firmware/c5_sigid/*.h main/
idf.py build
python -m esptool --chip esp32c5 -p <port> write-flash --flash-size 4MB \
  0x2000 build/bootloader/bootloader.bin 0x8000 build/partition_table/partition-table.bin 0x10000 build/c5vrx5.bin
```

## Use

Serial console at 115200.

**One frequency** — `q` followed by the frequency in MHz (about 2 s), e.g. `q5695`:

```
ID freq=5695 kind=DJI votes=5/5 level_dbm=-68
```

**All channels** — `k` sweeps bands R, A, B, E and F (about 70 s) and groups neighbouring channels into one line per
transmitter:

```
SCAN found kind=DJI ch=R2 freq=5695 lo=5685 hi=5705 channels=3
SCAN done found=1
```

The sweep is less reliable than asking about a known frequency: in one run out of two, the edge of a DJI signal was
also reported as HDZero before the grouping rule that now drops it, and that rule has only been checked on the host.
Grouping test: `cc -std=c11 -Wall -I firmware/c5_sigid firmware/tests/c5_scan_test.c -o /tmp/scantest && /tmp/scantest`.

**One raw measurement** on the current channel (`b` next band, `c` next channel) — `K`:

```
SIGID freq=5695 kind=HDZERO level_dbm=-46 lines=0 duty=100 period_us=0 corr=0 cv=95 clip=3 lo=11 hi=26 lost=0
```

To flash a board that already runs this firmware, use C5VRX's `python tools/flash.py <port>`: esptool's own USB reset
freezes it. If the tool reports no acknowledgement, send the `` ` `` key from a serial terminal, then run it with
`--no-key`.
