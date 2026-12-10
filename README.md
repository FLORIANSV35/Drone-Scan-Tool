# Drone Scan Tool

A 5.8 GHz FPV race-timing and drone beacon (Remote ID) tool, built on an **ESP32-S3**, an **ESP32-C5** receiver and an **ESP32-C3** backpack.

The ESP32-S3 does two things:

- **Drone beacon sniffer**: it listens for the 2.4 GHz Wi-Fi frames that carry drone identification and forwards them as JSON.
- **5.8 GHz gateway**: it reads an **ESP32-C5 receiver** over UART (see [below](#esp32-c5-receiver)) and relays it to the web app over Bluetooth, either as a **band sweep** (the Scanner view) or as the **signal of up to 8 pilots** (the Laptimer). The RX5808 module is no longer used.

A web app (Web Serial / Web Bluetooth) shows the spectrum, the drone map and the Laptimer, and can flash the firmware from the browser.

Race timing (the Laptimer tab of the web app) uses a **separate ESP32-C3 backpack**: it pushes lap info to the pilots' goggles OSD over ESP-NOW and relays the radio's `DVR Rec` switch — see [below](#timer-backpack-firmware-esp32-c3). The ESP32-S3 stays a pure scanner/sniffer; the web app talks to both over Bluetooth.

## Repository layout

```
firmware/drone_scan_tool/   ESP32-S3: drone beacon sniffer + C5 receiver gateway
  drone_scan_tool.ino   Arduino firmware
  config.h              C5 UART pins, sniffer settings
  C5Parser.h            Reader for the C5's UART protocol (pure C++, host-testable)
  C5Link.h/.cpp         UART task, reduction, `C5:` commands
  BleUart.h/.cpp        Bluetooth (Nordic UART service) transport, shared with the C3 firmware
firmware/tests/             Host-side tests (c5parser_test.cpp, lapengine_test.cpp, ridframes_test.cpp)
firmware/backpack_c3/       ESP32-C3: Timer Backpack (ESP-NOW <-> MSP/Bluetooth)
  backpack_c3.ino       Arduino firmware
  config.h              LED/button pins, default phrase placeholder
  TimerBackpack.h/.cpp  ESP-NOW <-> serial MSP bridge, OSD push, DVR-REC relay
  bp_config.h/.cpp      Backpack settings storage (EEPROM)
  msp.h/.cpp, msptypes.h, crc.h/.cpp, elrs_eeprom.h/.cpp
                        Small helpers the backpack is built on, adapted from
                        the ExpressLRS Backpack project (GPL-3.0)
  BleUart.*             Symlinks to the S3 sketch's copies
web/
  index.html            Web app (single file, no build step)
```

## Hardware

- ESP32-S3 DevKit
- ESP32-C5 board (tested here: Waveshare ESP32-C5-Zero) running the [C5MK](https://github.com/LouisHitchcock/FPVGateC5MK) receiver firmware
- (optional) ESP32-C3 board for the [timer backpack](#timer-backpack-firmware-esp32-c3)

### Wiring (S3 ⇄ C5)

| ESP32-S3         | | ESP32-C5 (Waveshare) |
|------------------|-|----------------------|
| GPIO17 (TX)      | → | GPIO4 (RX)         |
| GPIO18 (RX)      | ← | GPIO5 (TX)         |
| GND              | — | GND                |
| 5 V              | → | 5 V                |

921600 baud, 8N1, 3.3 V logic. Power the C5 from 5 V, not from the S3's 3V3 pin (the C5 radio's start-up current can exceed what the S3's regulator supplies). GPIO 19/20 are reserved for USB CDC.

## Flashing the firmware

1. Install ESP32 support in the Arduino IDE (or `arduino-cli`).
2. Open `firmware/drone_scan_tool/drone_scan_tool.ino`.
3. Select board **ESP32S3 Dev Module**, with these board options (Tools menu in the Arduino IDE):
   - **USB CDC On Boot: Disabled** (the default — this board's USB port is wired through a UART bridge chip, not native USB; enabling CDC-on-boot silently redirects `Serial` to the unused native-USB peripheral and nothing comes out)
   - **PSRAM: OPI PSRAM** (this board has 8 MB of embedded octal PSRAM; leaving PSRAM disabled or set to QSPI silently crashes very early in boot, before anything is printed)
   - **Flash Size: 16MB**
   - **Partition Scheme: Huge APP (3MB No OTA/1MB SPIFFS)** — the default dual-OTA scheme only leaves ~1.3MB per app slot, which the BLE stack alone eats a third of; this sketch never uses OTA (always reflashed over USB), so there's nothing lost by giving up that second slot for the extra room.
4. Upload. **The first time**, or after flashing anything else to this board, also tick **Erase All Flash Before Sketch Upload: Enabled** once — a leftover NVS partition from a different flash layout can crash boot (again silently, before any serial output) the same way a PSRAM mismatch does. Once it's booted cleanly once, you can leave erase disabled for later uploads.

These settings match the **diymore ESP32-S3 DevKitC-1 N16R8** this project was built against; a different ESP32-S3 board may need different Flash Size/PSRAM values — check its exact chip variant (N*R* suffix) if serial output stays silent after flashing.

Settings (pins, frequency range, sniffer Wi-Fi channel, delays) are in `config.h`.

## Web app

Open `web/index.html` in a Chromium-based browser (Chrome, Edge), since Web Serial is not available in Firefox or Safari. Connect the ESP32-S3, pick the baud rate (115200 by default) and connect.

The app loads Leaflet, CryptoJS and esptool-js from CDNs, so it needs an Internet connection.

### Bluetooth

Both ESP32s (the S3 scanner `DroneScanTool` and the C3 backpack `DST-Backpack`) run a BLE "UART" service (Nordic UART Service UUIDs — `BleUart.h`/`.cpp`), mirroring the same text protocol as the serial connection. This exists mainly for Android, which has no Web Serial (only WebUSB, which this board's UART bridge chip can't speak) — Bluetooth is the only realistic wireless path there, in particular for [the Android APK](#android-app). Desktop browsers can keep using Web Serial over USB as before for the scanner.

The page can hold **two Bluetooth links at once** (⚙ Connexion → "⚡ BLUETOOTH" for the scanner, "⚡ BACKPACK BT" for the backpack): scan and beacons come from the S3, while the Laptimer's OSD messages, the backpack commands and the `DVR Rec` switch go through the C3. The device name is in the advertising packet (the 128-bit service UUID goes in the scan response), so Chrome on Android shows names instead of bare MAC addresses.

**BLE PHY.** The dropdown next to the Bluetooth buttons asks for **Normal (1M)**, **Rapide (2M)** or **Long Range (Coded)**. It is negotiated by the firmware with the phone's controller after the connection (LE PHY Update — Web Bluetooth itself has no API for it, but doesn't need one), and the PHY actually obtained is reported next to the dropdown (`ACK:BLEPHY=…`): it can differ from the request, e.g. a Mac stays on 2M whatever is asked, while some Android phones accept Coded. Discovery and the initial connection are always 1M, so you need to be close at first; Coded only applies once connected. Coded is much slower — fine for commands and lap data, it may lag the scan stream at long range.

## ESP32-C5 receiver

The C5 runs the open **C5MK** firmware ([LouisHitchcock/FPVGateC5MK](https://github.com/LouisHitchcock/FPVGateC5MK), release v1.2.6, `c5zero` build, flashed unchanged): it uses the C5's own 5 GHz radio as a receiver, hops between up to 8 pilot frequencies (5180–5917 MHz) and measures the band power of each ~1000 times a second from raw I/Q, each reading stamped by the C5's clock. First flash over USB (their `release/README.md`: bootloader, partition table, OTA data and firmware at `0x2000`, `0x8000`, `0xf000`, `0x20000`; check `SHA256SUMS.txt`).

> **Licence.** C5MK is CC BY-NC-SA 4.0 (non-commercial), which can't be mixed with this project's GPL-3.0. No C5MK code is used here: the S3 side (`C5Parser.h`, `C5Link.*`) was written from the protocol document (`docs/LINK_PROTOCOL.md`), and the C5 firmware stays a separate, unmodified binary. This is not legal advice; for anything commercial, ask the C5MK author.
>
> **Optional signal identification** (analog / HDZero / DJI): [`firmware/c5mk_ident/`](firmware/c5mk_ident/README.md) is a patch to C5MK, under C5MK's CC BY-NC-SA 4.0 licence, not this project's GPL-3.0.

The S3 reduces the ~1 kHz stream to one line per window (20 ms by default): `R,<ms of the C5 clock>,<v0>,…,<v7>` — the peak reading of each slot (0…1023, ~16 counts per dB, noise floor ≈ 116), so a short pass is still visible and the Bluetooth rate stays reasonable. Commands: `C5:PILOTS:<f0>,…,<f7>` (MHz, 0 = slot off; 5180–5917), `C5:OFF`, `C5:GAIN:<n>`, `C5:RATE:<ms>` (5–200), `C5:STATUS?` (last C5 status and link counters). The parser has a host test: `g++ -std=c++11 -Wall -I firmware/drone_scan_tool firmware/tests/c5parser_test.cpp -o /tmp/c5test && /tmp/c5test`.

**Signal scale.** The 0–100 level of each pilot is relative to the noise floor: 100 = *N* dB above it, with N adjustable in ⚙ Réglages (**45 dB** by default, 15–60) to suit the timer's antennas — a sensitive antenna saturates, so widen the scale; a weak one, tighten it. The Entry/Exit thresholds are in this scale, and the app sends it to the S3 (`LAP:SPAN:<dB>`, sent before the thresholds and re-sent if the S3's `L,T` line reports another value). Changing it converts the thresholds (and the displayed history) so the detection doesn't change; it can't be changed during a race. Thresholds saved when the scale was fixed at 30 dB are converted once (70 → 47).

**Pilot frequencies are checked down to the C5.** Each pilot's channel is remembered by the app (with their settings) and shown under their name with the state of the chain. The C5 doesn't report its frequency list, but every record it sends says which slots it measures, so every 500 ms the S3 compares the slots it asked for with the ones that come back and sends `V,<state>,<slots seen, hex>,<f0>,…,<f7>` (state: 0 no pilot · 1 OK · 2 settling · 3 the C5 misses some slots · 4 the C5 is silent; `f` is the list the S3 holds). If the C5 doesn't follow, the S3 re-sends it the list; if the S3 doesn't hold the app's list (reboot, lost command), the app re-sends it. `C5:SYNC?` returns the last `V,…` line. This proves *which slots* are measured, not the exact MHz inside the C5 — the C5 can't be asked for that.

**Lap detection on the S3.** The S3 itself applies the Entry/Exit thresholds to those windows (`LapEngine.h`: noise-floor tracking, 0–100 scale, hysteresis) and keeps the passes of the current race in PSRAM, timestamped with the C5 clock. A lost Bluetooth/USB link therefore loses nothing: the web app receives passes live (`L,P,…` / `L,E,…`) and, after a reconnection, reads back what it missed (`LAP:DUMP`, `LAP:HIST`). The thresholds are sent by the app (`LAP:CFG:<e0>,<x0>,…` — on every change, on connection and at the start); `LAP:START:<t0>` / `LAP:STOP` / `LAP:STATE?` control the race: just before the beep the app sends the exact instant of the beep converted to the C5 clock (`t0`, including the phone's audio output latency), so the race's zero is the beep itself whatever the time the command takes to arrive (a plain `LAP:START` anchors on the command's arrival instead). The S3 keeps the *raw* list of passes — the minimum hole-shot time, the minimum lap time (both set per track) and the passes removed by hand are applied by the app, so they can still be changed afterwards. **Hole shot and laps:** the first pass after the beep is the *hole shot* (beep → first pass), shown apart; lap 1 runs from the first to the second pass, lap 2 from the second to the third, and so on (in Race mode, "laps" doesn't count the hole shot). The web app falls back to detecting locally if the S3 firmware has no `LAP:` support. The passes live in RAM: they survive a link loss, not a reset or power cut of the S3. The engine has a host test: `g++ -std=c++11 -Wall -I firmware/drone_scan_tool firmware/tests/lapengine_test.cpp -o /tmp/laptest && /tmp/laptest`. Protocol details are in `firmware/drone_scan_tool/C5Link.h`.

**Band sweep (Scanner view).** Unless a pilot is active, the S3 sweeps the range by groups of 8 frequencies (`P` command), waits for the new list to take effect, drops the first readings, then averages ~10 ms per frequency, and prints the historical stream `<MHz>:<value>` + `EOS`. `STEP:`, `RANGE:`, `FOCUS:` and `SCALE:` work as before (`CAL:` is stored but has no effect: it was a per-channel RX5808 calibration). The C5 only covers **5180–5917 MHz**, so Boscam E7/E8 (5925/5945) and anything above 5917 are not swept. Active pilots (`C5:PILOTS`) take priority and suspend the sweep.

**Status:** the C5 firmware was verified alone over USB, and the parser against synthetic frames. The UART link between the S3 and the C5, the sweep, and real signals from a video transmitter are not verified on hardware yet.

## Serial protocol

Output, 115200 baud, one message per line:

| Line                                 | Meaning                                |
|--------------------------------------|----------------------------------------|
| `5658:123`                           | Sweep reading (MHz:value), `EOS` ends a sweep |
| `R,<ms>,<v0>,…,<v7>`                 | Pilot signal peaks (see above)         |
| `BOOT:...`                           | Boot information                       |
| `ACK:...`                            | Command acknowledgement                |
| `{"id":...}`                         | Drone beacon detected or updated       |
| `{"event":"timeout","id":"..."}`     | Beacon expired (30 s without a frame)  |

Supported commands:

| Command         | Effect                                 |
|-----------------|----------------------------------------|
| `STEP:1/2/5`, `RANGE:min,max`, `FOCUS:XXXX` / `FOCUS:OFF`, `SCALE:min,max`, `CAL:...` | Band sweep settings |
| `C5:PILOTS:...`, `C5:OFF`, `C5:GAIN:n`, `C5:RATE:ms`, `C5:STATUS?` | C5 receiver, see above |
| `BLE:PHY:1M` / `2M` / `CODED` | Ask for a Bluetooth PHY (answer: `ACK:BLEPHY=<1M|2M|CODED>`) |
| `BLE:PHY?`      | Current Bluetooth PHY                  |

## Supported drone protocols

- DGAC France (order of 27/12/2019, OUI `6A:5C:35`)
- EU Remote ID ASTM F3411-22a: Wi-Fi **beacons** (vendor element OUI `FA:0B:BC`, type `0x0D`, then a one-byte message counter, then the message pack) and Wi-Fi **NAN action frames** (to `51:6F:9A:01:00:00`, service `org.opendroneid.remoteid`) — parsed in `RidFrames.h`
- EU Remote ID ASTM F3411-19, legacy version (OUI `5F:04:01`)

> ⚠️ **EU Remote ID detection has not been checked against a real drone yet.** Three defects found by comparing with the OpenDroneID reference library were fixed: the beacon's message counter byte was taken for the pack header (so packs were only decoded by luck), packs longer than 128 bytes were dropped (buffer now 240), and NAN action frames were ignored. The frame extraction has a host test (`firmware/tests/ridframes_test.cpp`); the DGAC format has not been reviewed.

The sniffer listens on a single Wi-Fi channel at a time (channel 6 by default, configurable via `WIFI_SNIFFER_CHANNEL`), so it only sees frames transmitted on that channel.

## Backpack built into the S3 (alternative to the C3)

The web app's connection window offers three choices: **built into the timer (S3)**, **ESP32-C3 over Bluetooth**, or **none** (stored on the S3: `BACKPACK:MODE=INT|EXT|NONE`). In built-in mode the S3 talks to the goggles itself over ESP-NOW (`IntBackpack.cpp`): same text commands as the C3 (`LAPTIMER:OSD:<pilot phrase>|<text>`, `BACKPACK:PHRASE:…`, `BACKPACK:BIND`) plus `BACKPACK:VTX:<pilot phrase>|<index>`; radio events come back as `BP,DVR,<0|1>` and `BP,VTX,<hex>`. Each frame is sent once at the normal 1 Mb/s rate (receivers without LR) and once in Wi-Fi Long Range. When sending to a pilot, the S3 temporarily takes the pilot's UID as its own MAC address, as the official backpack does (goggles only accept frames coming from their UID).

The S3 has a single Wi-Fi radio: the drone-beacon sniffer listens on channel 6 and the backpack uses channel 1. The radio moves to channel 1 while pilots are active (Laptimer tab open) or for a few seconds after a backpack command, so **beacons are not received during a Laptimer session**. `BACKPACK:STATUS?` reports the radio state, channel and MAC. Not yet checked on hardware.

## Standalone race on the S3 (no phone needed)

With the built-in backpack the S3 can run a whole race by itself (`RaceCore.h` = the rules, `RaceCtl.cpp` = the controller; the rules have a host test: `g++ -std=c++11 -Wall -I firmware/drone_scan_tool firmware/tests/racecore_test.cpp -o /tmp/racetest && /tmp/racetest`). The web app sends the configuration once and the S3 keeps it in flash: pilots (name, frequency, bind phrase, Entry/Exit, OSD on/off), the race settings of the active track (practice/race, laps, minimum hole-shot time, minimum lap time, track name). Then:

- **Start**: the radio's DVR *Rec* switch (`BP,DVR`) or `RACE:START`. The S3 shows `<TRACK>  RACE n` on every OSD with a 5 s countdown, waits a random 1–5 s, anchors the race's zero on the "GO" (OSD `GO`, optional buzzer on `PIN_BUZZER` in `config.h`) and starts the detection engine at that instant. DVR off or `RACE:STOP` ends it.
- **Channel**: when the pilot changes VTx channel on the radio, the S3 moves that pilot to the new frequency and confirms it on their OSD (`TIMER SET TO R3`). It only hears the radio while pilots are active (they are after power-on, and on the Laptimer tab).
- **Rules**: the first pass after the minimum hole-shot time is the *hole shot*; each later pass at least *minimum lap time* after the last counted one ends a lap; in Race mode the race ends when a pilot has done the number of laps (OSD, ranking). Each pass is announced on that pilot's OSD (`HOLE SHOT 2.51`, `TOUR 3  2.51`, then `RACE n  MEILLEUR x.xx`).
- **Memory**: the raw passes of the **last 2 races** are kept in flash (`RACE:RESULTS?`), so the app can fetch them later; it recomputes everything from them.

| Command (app → S3) | Meaning |
|---|---|
| `RACE:N:<n>` | number of pilots |
| `RACE:PILOT:<slot>\|<MHz>\|<entry>\|<exit>\|<options>\|<name>\|<bind phrase>` | one pilot; options: +1 OSD on, +2 don't follow the radio's channel |
| `RACE:SET:<0 practice/1 race>\|<laps>\|<min hole shot ms>\|<min lap ms>\|<track>` | race settings |
| `RACE:AUTO:<0/1>` | ignored: the S3 always starts/stops on the DVR switch by itself |
| `RACE:TIME:<unix s>` | clock, to date the stored races |
| `RACE:START` / `RACE:STOP` / `RACE:STATE?` / `RACE:CFG?` / `RACE:RESULTS?` | control and read-back |
| `RACE:DEL:<race n>` | the app has stored that race: the S3 frees it (answer `RC,A,DEL,<n>,<0/1>`) |

Events (S3 → app): `RC,T,<state>,<race n>,<auto>,<pilots>`, `RC,A,STAGING|START|STOP|ERR,…`, `RC,H`/`RC,L` (hole shot / lap), `RC,F` (winner), and for the stored races `RC,R` / `RC,P` / `RC,Q` / `RC,REND`. The S3 always runs the race; a connected app sits on top: it mirrors the race (passes still come as `L,P,…`), shows the countdown, beeps, speaks, records, and imports the races it missed. The app only runs a race itself with a timer that cannot.

## Timer Backpack firmware (ESP32-C3)

`firmware/backpack_c3/` is a **Timer Backpack** for an ESP32-C3 board: a bridge between the pilots' VRx backpacks (goggles) and either the Laptimer web app (Bluetooth) or RotorHazard (USB serial, MSP). It:

- Pushes text into a pilot's goggles OSD over ESP-NOW (lap times, race number, `GO`…), exactly as RotorHazard's [VRxC_ELRS plugin](https://github.com/i-am-grub/VRxC_ELRS) does (`MSP_ELRS_SET_OSD`: clear / write string / draw). A message can have several lines separated by `~`, from top to bottom.
- Relays the race director's `DVR Rec` switch and the VTx channel changes from the transmitter's backpack **as MSP frames, on both USB (RotorHazard) and Bluetooth (the web app)** — Bluetooth is a second MSP link, equivalent to USB. The web app starts/stops the Laptimer on `DVR Rec` and shows the VTx channel in the status bar. Not tested with a real radio here.
- Accepts MSP frames on Bluetooth exactly like on USB (`$X<…`, mixed with the text commands below), so the web app can do what RotorHazard's plugin does: `MSP_ELRS_SET_SEND_UID` to target a pilot, then `MSP_SET_VTX_CONFIG` (one byte: channel index 0–47 in the standard A,B,E,F,R,L table, from the ELRS Backpack source) to set the channel of that pilot's goggles. In the Laptimer, choosing a pilot's channel sends it to their goggles when the backpack is connected and the pilot has a bind phrase. The index → channel mapping is taken from the Backpack source comment and not yet checked against real goggles.
- Speaks the ExpressLRS [MSP backpack protocol](https://github.com/ExpressLRS/Backpack) over USB at 460800 baud, like an official Timer Backpack (RotorHazard v4.1.0+). The USB link to RotorHazard has not been verified against a live RotorHazard here; the version request (`1.5.5`) and the OSD path were checked with a script.

It's **adapted from the official [ExpressLRS Backpack](https://github.com/ExpressLRS/Backpack) firmware** (`src/Timer_main.cpp` and its small device/LED/button/MSP helpers), trimmed to just this bridge — the Wi-Fi OTA update/captive-portal path and the ESP8266 targets were dropped. That's also why this project is GPL-3.0, not MIT: see [LICENSE](LICENSE).

### Flashing

```
cd firmware/backpack_c3
arduino-cli compile --fqbn esp32:esp32:esp32c3:CDCOnBoot=cdc .
arduino-cli upload  -p <port> --fqbn esp32:esp32:esp32c3:CDCOnBoot=cdc .
```

`USB CDC On Boot` must be enabled: the USB port is the MSP link. The status LED and the bind button default to GPIO 8 and GPIO 9 (usual on small C3 boards — adjust in `config.h`). The sketch uses ~91 % of the default partition. If the board doesn't show up over Bluetooth right after flashing, reset it once (unplug/replug).

### Pairing

Real ExpressLRS/RotorHazard backpacks pair by sharing a **binding phrase**: both ends hash it into the same ESP-NOW group address, computed here the same way as the ExpressLRS Configurator (so it pairs with any officially-built backpack, e.g. HDZero goggles, given the same phrase). The phrase is stored on the ESP only (never in this repository — `config.h` only has a placeholder).

Set it from the web app (connection window → "Réglages du backpack" while the backpack is connected over Bluetooth), or with `BACKPACK:PHRASE:<phrase>`; the device answers `ACK:PHRASE=<phrase>,UID=<12 hex digits>` so both ends can be compared, `BACKPACK:PHRASE?` reads it back, and **the backpack restarts** when it changes — the VRx only accepts packets whose *source* address is its own UID, and the radio's source address is fixed at boot.

Alternatively, pair interactively without a phrase: put both devices into binding mode (`BACKPACK:BIND`, the BOOT/bind button, or `MSP_ELRS_BACKPACK_SET_MODE 'B'` from RotorHazard). The device replies `ACK:BIND=OK,UID=...` once paired, or `ACK:BIND=TIMEOUT` after 2 minutes with no peer.

### Bluetooth commands

| Command | Effect |
|---------|--------|
| `SCANAPP:HELLO` | Handshake sent by the web app (answer `ACK:HELLO=BACKPACK`) |
| `BACKPACK:PHRASE:<text>` / `BACKPACK:PHRASE?` | Set / read the binding phrase |
| `BACKPACK:BIND` | Enter binding mode |
| MSP frames (`$X<…`) | Same as on USB: forwarded to the goggles (`SET_SEND_UID`, `SET_OSD`, `SET_VTX_CONFIG`, …); answers (version, DVR Rec, VTx) come back as MSP frames |
| `LAPTIMER:OSD:<pilot phrase>\|<text>` | Show text on that pilot's OSD (`~` = new line); answer `ACK:OSD=SENT` (all packets acknowledged by the goggles' radio) or `ESPNOW_FAIL` |
| `BLE:PHY:1M` / `2M` / `CODED`, `BLE:PHY?` | Bluetooth PHY, see above |

Only the characters the goggles' font can draw are safe (the web app sends upper-case letters, digits, space, `.`, `:`, `-`); anything else shows as a cross.

## Signal-type detector (experimental, second ESP32-C5)

`firmware/c5_sigid/` turns a spare Waveshare ESP32-C5-Zero into a detector that says whether a 5.8 GHz signal is analog, HDZero or DJI: see [its README](firmware/c5_sigid/README.md). It is built on **[C5VRX](https://github.com/Twotoz/C5VRX) by Twotoz and the C5VRX contributors** ([website](https://twotoz.github.io/C5VRX/), where their Discord invite is; GPL-3.0-only).

## Disclaimer

This tool is passive: it only listens. Check your local regulations on receiving and using this data before using it.

## License

GPL-3.0-only — see [LICENSE](LICENSE). (Changed from MIT when the [Timer Backpack firmware](#timer-backpack-firmware-esp32-c3) brought in GPL-3.0 code adapted from the ExpressLRS Backpack project.)
