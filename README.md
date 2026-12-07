# Anchored

**Anchored** is a bow sight add-on: automatic UV illumination, cant indicator and shot counter for a compound bow hunting sight. **Nocked** is its companion app, as a web app in this repository and as a native Android app in [uv-sight-android](https://github.com/NoDiskNoFun/uv-sight-android). The repositories keep their original name `uv-sight`.

> **Disclaimer: AI-generated project**
>
> The firmware, the web app, this README and the hardware design (part selection and wiring) were created with **Claude**, an AI assistant by Anthropic, in a conversation with the project owner.
>
> | | |
> |---|---|
> | Model | Claude Opus 5.5 (Anthropic) |
> | Interface | claude.ai, chat with code execution and web search |
> | Period | 23 September 2026, finished on 25 September 2026; reviewed and extended on 30 September 2026 |
> | Human role | Requirements and feature decisions, choice and purchase of parts, soldering and assembly, compiling and flashing, testing on the real bow, bug reports |
> | AI role | Part selection and wiring, all firmware and app code, protocol design, research of datasheets and pinouts, documentation |
> | Testing by the AI | Syntax and type checks of the firmware against mock libraries, JSON validity checks, and an end-to-end test of the app in Chromium against the firmware running natively with mocked IMU, flash and Bluetooth. The AI never ran the code on real hardware. |
> | Firmware / protocol / app | Firmware 7.11, protocol 28, app 5.23 |
>
> Several values in this project are estimates or were only checked in the field by the owner (runtimes, thresholds, shot detection). Treat them as starting points, not as guarantees. LiPo batteries can be dangerous if handled wrongly. Build and use this at your own risk.

---

## Contents

1. [Features](#features)
2. [Hardware](#hardware)
3. [Wiring](#wiring)
4. [Assembly and mounting](#assembly-and-mounting)
5. [Firmware: build and flash](#firmware-build-and-flash)
6. [Operation](#operation)
7. [Battery and charging](#battery-and-charging)
8. [Bluetooth commands](#bluetooth-commands)
9. [Settings reference](#settings-reference)
10. [Compile-time constants](#compile-time-constants)
11. [Web app](#web-app)
12. [JSON protocol (version 4)](#json-protocol-version-4)
13. [Troubleshooting](#troubleshooting)
14. [Known limitations](#known-limitations)

---

## Features

- **Automatic illumination:** The UV LED lights the sight's fluorescent fibre when it is dark and the bow is in use. Brightness is set in percent, either fixed or fading in with the dusk. It is held steady over the whole battery discharge via PWM.
- **Motion-based power management:** When the bow lies still, LED, light sensor and Bluetooth switch off, the accelerometer drops to 12.5 Hz and the board sleeps until the IMU reports motion on its interrupt line. Picking the bow up wakes it at once.
- **Cant indicator:** The LED blinks when the bow is canted sideways, faster the more it is tilted, or inverted: faster the closer to level. Aiming up or down does not count. Modes: off, auto (during a session) and on (always).
- **Shot counter:** Detects every shot through the impact on the riser (IMU tap detection via hardware interrupt). Shots are grouped into ends and training sessions.
- **Scoring:** Enter the scores of each end (0–10, X, M). Each end is checked against the counted shots. Sessions and their ends are stored on the board's 2 MB flash (room for about 32,000 records).
- **Battery:** USB-C charging at a fixed 50 mA, charge status with the time left, a percentage whose 100 % is learned from the battery itself, charge cycles, measured capacity and health, and a deep-discharge cutoff for the LED.
- **Bluetooth:** Everything can be read and configured over Bluetooth LE (Nordic UART Service), either with a serial terminal app or with the included web app.
- **Web app (PWA):** Status, training keypad, history with chart, CSV export, backup and import, settings with guided calibration, automatic sync of sessions in both directions. Works offline once installed.
- **Aiming range (optional):** With the distance set per end, the sight learns which aiming angle belongs to which distance and can warn when the aim does not fit the distance. Several arrow/bow setups can be kept.
- **Updates:** GitHub Actions compiles every push to `main` and publishes `anchored.uf2` as the rolling release `beta`. The Nocked app notices a newer firmware and installs it over a USB-C cable between the sight and the phone, step by step; by hand, copy the file onto the sight's UF2 drive.

---

## Hardware

### Bill of materials

| # | Part | Type / value | Qty | Purpose |
|---|---|---|---|---|
| 1 | Microcontroller | Seeed Studio XIAO nRF52840 **Sense** | 1 | Control, Bluetooth, built-in LiPo charger (BQ25101), USB-C, 6-axis IMU (LSM6DS3TR-C) |
| 2 | LiPo battery | 3.7 V, 85 mAh, about 4 × 12 × 25 mm, with protection circuit | 1 | Power supply |
| 3 | UV LED | 5 mm, 390–405 nm (the owner reused the LED of the sight's original light, forward voltage measured 2.873 V at about 1 mA) | 1 | Lights the sight fibre, cant indicator |
| 4 | Resistor | 68 Ω, 1/4 W | 1 | LED current limit (about 16 mA peak at 4.2 V) |
| 5 | NPN transistor | BC547 (or BC337) | 1 | Switches the LED from the battery |
| 6 | Resistor | 2.2 kΩ, 1/4 W | 1 | Transistor base resistor |
| 7 | Photoresistor (LDR) | GL5528, 5 mm | 1 | Ambient light sensor |
| 8 | Resistor | 10 kΩ, 1/4 W | 1 | Voltage divider for the LDR |
| 9 | Wire | Thin flexible silicone wire, 2 cores, about 15–20 cm | 1 | Housing to LED in the sight |
| 10 | Heat shrink | Assorted sizes | – | Insulation, strain relief |
| 11 | Housing | Rigid, screwed to the riser | 1 | See [assembly](#assembly-and-mounting) |

No separate battery voltage divider, charger module or switch is needed: the XIAO board has a battery divider, charger and USB-C on board. Power management is done entirely in software.

### Why a transistor for the LED

A GPIO pin only delivers the regulated 3.3 V of the board. A UV LED needs about 3.0–3.4 V, which leaves nearly nothing for current regulation. The LED is therefore powered directly from the battery (3.4–4.2 V) and the GPIO only switches the transistor.

### Battery notes

- The battery used here has **three wires**. The third one is a temperature sensor (NTC). The XIAO has no pad for it: **cut it short and insulate it**, only plus and minus are connected.
- Use a cell with a built-in protection circuit. It is the last line of defence against deep discharge.

---

## Wiring

### Pin assignment

| Function | XIAO pin | nRF52840 | Notes |
|---|---|---|---|
| UV LED (PWM, via transistor) | D6 | P1.11 | Base of BC547 via 2.2 kΩ |
| LDR supply | D2 | P0.28 | Only HIGH during a measurement (saves power) |
| LDR measurement | D0 / A0 | P0.02 | Midpoint of the LDR divider |
| Battery voltage | internal | P0.31 | On-board divider 1 MΩ / 510 kΩ |
| Battery measurement enable | internal | P0.14 | Kept LOW permanently (must not be HIGH while charging) |
| Charge current select | internal | P0.13 | High-impedance input = 50 mA (set in code) |
| Charge status | internal | P0.17 | LOW = charging (board charge LED) |
| IMU interrupt INT1 | internal | P0.11 | Shot detection |
| IMU power | internal | P1.08 | Switched on by the firmware |

D1, D3–D5 and D7–D10 remain free.

### UV LED

```
BAT+ ---[68 Ω]--- LED anode (+, long leg) --- LED cathode (-, short leg) --- collector (C)
                                                                             BC547
D6 -----[2.2 kΩ]------------------------------------------------------------ base (B)

GND ------------------------------------------------------------------------ emitter (E)
```

BC547 pinout, flat side facing you, legs down: **C – B – E** from left to right. Check against the datasheet of your part.

### Light sensor

```
D2 ---[LDR GL5528]---+---[10 kΩ]--- GND
                     |
                     A0
```

The LDR has no polarity. Bright light means a high reading, darkness a low reading.

### Battery

```
Battery (+) --- BAT+ pad (bottom of the XIAO)
Battery (-) --- BAT- pad
Battery NTC (3rd wire) --- not connected, insulated
```

### Overview

```
                 +--------------------------------------+
   USB-C ------> |  XIAO nRF52840 Sense                 |
                 |   (charger, IMU, Bluetooth on board) |
                 |                                      |
   LiPo 85 mAh --| BAT+ / BAT-                          |
                 |                                      |
                 | D6 ---[2.2k]--- BC547 --- UV LED ----+---- to the sight (2-core wire)
                 | D2 ---[LDR]---+                      |
                 | A0 -----------+---[10k]--- GND       |
                 +--------------------------------------+
```

---

## Assembly and mounting

- **Mount the housing rigidly.** Shot detection relies on the impact travelling through the riser. Screw the housing on, ideally to an existing accessory thread. Foam double-sided tape and magnets dampen the impact and cause missed shots. Thin structural acrylic tape without a foam core is the fallback if screwing is impossible.
- **Orientation does not matter.** All three IMU axes are evaluated for shots, and the cant indicator is calibrated in place.
- **The LED sits in the sight,** the electronics in the housing, connected by thin silicone wire with strain relief. Mark the LED polarity before desoldering an original light.
- **Place the LDR so that no UV light from the sight falls on it,** otherwise the light could switch itself off.
- **Keep the transistor and the 68 Ω resistor in the housing,** not in the sight.

---

## Firmware: build and flash

### Setup (Arduino IDE)

1. Add this boards manager URL in the preferences:
   `https://files.seeedstudio.com/arduino/package_seeeduino_boards_index.json`
2. Install the board package **"Seeed nRF52 Boards"** (not the "mbed-enabled" variant).
3. Select the board **"Seeed XIAO nRF52840 Sense"**.
4. Install the library **"Seeed Arduino LSM6DS3"** via the library manager. Bluefruit and LittleFS are part of the board package.

### Setup (arduino-cli)

```sh
arduino-cli config add board_manager.additional_urls \
  https://files.seeedstudio.com/arduino/package_seeeduino_boards_index.json
arduino-cli core update-index
arduino-cli core install Seeeduino:nrf52
arduino-cli lib install "Seeed Arduino LSM6DS3"

arduino-cli compile --fqbn Seeeduino:nrf52:xiaonRF52840Sense path/to/uv_visier/
arduino-cli upload  --fqbn Seeeduino:nrf52:xiaonRF52840Sense -p /dev/ttyACM0 path/to/uv_visier/
```

The sketch file must have the same name as its folder, for example `uv_visier/uv_visier.ino`.

### Ready-built firmware and updates

The workflow `.github/workflows/firmware.yml` compiles `sketch.ino` with `arduino-cli` (Seeed nRF52 core, board XIAO nRF52840 Sense) on every push and pull request and keeps the UF2 as the artifact `anchored-uf2`. A push to `main` also replaces the rolling GitHub release **beta**, so <https://github.com/NoDiskNoFun/uv-sight/releases/latest/download/anchored.uf2> is always the newest firmware; next to it lie `anchored-<version>.uf2` and `version.json` (`firmware`, `proto`, `sha256`, `commit`, `built`), which the Nocked app reads to notice a new version. Beta testers and the final version receive the firmware the same way.

Installing with the app: *Settings → App and firmware → Firmware … is available → Update*. A window leads through six steps: the app downloads the file, you plug a USB-C cable into the sight and the phone (the phone powers the sight and acts as USB host), the app sends `dfu` over Bluetooth so the sight reboots into its UF2 bootloader, Android asks once whether the app may use the sight's USB drive, the app copies `anchored.uf2` onto that drive directly (no file manager), and the sight restarts with the new firmware and connects again.

Installing by hand: plug the sight into a computer, send `dfu` from a terminal or the app's console (or double-click the reset button), and copy the `.uf2` onto the drive that appears. `dfu` is refused without a USB cable, since the board would sit in the bootloader and drain the battery.

### What is stored in flash

| File | Where | Content | Saved |
|---|---|---|---|
| `/uvcfg.bin` | internal | Settings | With `save` |
| `/shotstate.bin` | internal | Shot counter on/off, log epoch, last session number | Automatically |
| `/level.bin` | internal | Cant indicator mode, calibration, LED switch, signals | Automatically |
| `/setups.bin` | internal | Arrow/bow setups (32 since 7.0, with their owner on a shared sight; the 8 of older firmware are taken over) | Automatically |
| `/group.bin` | internal | Shared sight: salted password hash, trainers, trainer requests | Automatically |
| `/badges.bin` | internal | Play-mode badges a trainer stored (rules only, up to 16) | Automatically |
| `/sightname.txt` | internal | Name of this sight (`name <text>`) | Automatically |
| `/sightid.bin` | internal | The sight's id after a factory reset (random; without the file the chip's own id is used) | At the factory reset |
| `/shotmodel.bin` | internal | Shot matching model per setup and its on/off switch (8 setups of older firmware are taken over) | Automatically |
| `/bathist.bin` | internal | Battery history for the runtime estimate | Automatically |
| `/crash.bin` | internal | Unexpected restarts: count, kind, reset reason, battery and firmware of the last one, whether an app has shown it | At a start after an unexpected restart or an update |
| `/batlong.bin` | internal | Full voltage (the 100 % mark), measured capacity with its baseline, charge cycles | Automatically |
| session log | external 2 MB QSPI flash | Sessions and ends as 64-byte records with CRC, ring buffer | Automatically |
| `/shots.old` | internal | Backup of the log format of firmware 1.2 to 2.1 after the migration | Once |

`factory confirm` (asked for with `factory` first; in the apps under *Settings → Advanced settings → Factory reset*) erases all of it, the session log included, draws a new random id and restarts the sight: it is then as freshly flashed, and to the apps it is a new sight, so nothing the app holds about the old one (sessions, settings) is copied back. When a firmware update changes the layout of an internal file, that file starts over with defaults. The session log on the external flash keeps its format. Export a backup from the app before updating anyway.

---

## Operation

### Active and idle

- **Active:** The bow was moved within the timeout (default 5 min). LED logic, light sensor and Bluetooth run.
- **Idle:** The bow lies still. Everything is off. The IMU's interrupt line wakes the board when the bow moves; without motion it only wakes every 5 s for housekeeping. A Bluetooth connection is dropped when the board goes idle; a connection alone does not keep it awake. USB power or an `awake` hold from the app keep Bluetooth reachable without movement.
- A running session survives idle phases. It is only ended by `session_end` minutes without a shot, by `shots stop`, or by a restart of the board.

### Illumination

- In the normal mode (`mode auto`) the LED lights only while a session is running and it is dark. A session starts with the first shot the sight registers, or earlier with `shots start` (the app's *Start session*); so the first arrow of a session shot without starting it in the app is unlit. The cant blinking and the distance warning work with or without a session.
- Every 2 s the light sensor is read (0 = dark, 4095 = bright).
- `confirm` readings in a row are needed to switch. Right after picking up the bow the decision is immediate.
- **Brightness in percent** on a perceptual scale: 50 % looks about half as bright as 100 %. 100 % is 15 mA average, the former default of 5 mA is 61 %.
- **Fixed** (`bright_mode 0`): below `dark_on` the LED switches on with `bright`, above `dark_off` it switches off. The gap prevents flicker.
- **Auto** (`bright_mode 1`): getting darker, the LED comes on at `dark_off` with `bright_min` and gets brighter until it reaches `bright` at `dark_on`; below that it stays at `bright`. Getting brighter, it dims the same way and goes off above `dark_off`. The blend follows the light sensor logarithmically and glides over `fade` seconds instead of jumping.
- The brightness is kept steady by PWM (12 bit) as the battery voltage drops.
- Modes: `mode auto` (normal: dark and session), `mode on` (always on), `mode off` (always off). The mode is kept over restarts.

### Cant indicator

| | level | canted |
|---|---|---|
| bright | LED off | LED blinks |
| dark | LED on | LED blinks |

- Blinking uses `bright` minus `tilt_offset` percentage points (0 = same brightness), independent of the current auto brightness.
- **Style normal:** just outside the tolerance `blink_min` (1 Hz), from `tilt_full` (10°) on `blink_max` (8 Hz), in between the rate rises linearly.
- **Style inverted** (`level style inverted`): just outside the tolerance `blink_max`, from `tilt_full` on `blink_min`, so fast blinking means you are close to level. Within the tolerance the LED behaves as in normal style (on when dark, off when bright).
- The cant reading is smoothed over `tilt_smooth` against hand tremor. Leaving the tolerance switches at `level_tol`, returning at 70 % of it, so the edge does not flicker.
- A new rate takes effect at the start of the next blink cycle.
- Only sideways cant counts. Aiming up or down is ignored thanks to the two-step calibration.
- After a shot the indicator pauses for `lockout` (default 1.5 s).

| Mode | Command | Behaviour |
|---|---|---|
| Off | `level off` | No blinking |
| Auto | `level auto` | Only during a running session (needs `shots on`) |
| On | `level on` | Always while the bow is active |

**Calibration (once, saved immediately):**

1. Put the bow in a stand, level it with the bubble and aim horizontally. Send `level cal`.
2. Keep the bow level, but aim clearly up or down, at least 20°. Send `level cal2`.

Each step waits 3 s, then measures for about 0.6 s. If the two positions differ by less than 15°, step 2 has to be repeated.

### Shot counter, sessions and ends

- Turn the counter on with `shots on` (saved immediately).
- **Session start:** automatically with the first detected shot, or manually with `shots start`.
- **Shot detection:** The IMU's tap detection decides: it reports impacts above `tap_ths` via interrupt. It works per axis on the change of the acceleration (the slope between two samples at 416 Hz, halved), so the value is a different measure than the peak acceleration. After a shot further impacts are ignored for `lockout`. Setting the bow down at the end often counts as a shot; this is handled below. Each shot is reported with its strength in the same measure (read from the IMU's FIFO), so it compares directly with the threshold. (Firmware 7.8 to 7.10 decided by the total strength from the FIFO, setting `shot_g`; 7.11 went back to `tap_ths`. A stored `tap_ths` from before 7.8 is used again, and the calibration starts over, because its values were in the other measure.)
- **Shot threshold calibration:** The sight finds `tap_ths` itself within the first 36 shots. While it runs, the tap detection is set to 1 g, so every impact from 1 g on is seen and noted with its strength; whether it counts as a shot meanwhile the sketch decides in the same measure against the current `tap_ths`. When an end is scored with N arrows, the N strongest impacts of that end were the shots and the rest something else (nocking, the clicker, setting the bow down). As soon as 36 shots from at least 6 usable ends (3 arrows or more, scored normally, misses entered as M) are in, the threshold is placed between the two groups: 70 % of the weak shots (5th percentile), but clearly above the strong other impacts (95th percentile, else the middle between the two), put on the nearest 0.5 g step the IMU can apply (one step higher if that is not above the other impacts), and saved as `tap_ths`. The new threshold counts from the next end on. If the groups overlap, nothing changes and the sight says so. If the session ends earlier, the calibration goes on in the next session. It runs by itself in the first session (counting uses the current threshold meanwhile) and again on `shot cal start`; `shot cal` shows the state, `shot cal cancel` switches it off.
- **Ends:** Each `score` line closes an end and is compared with the shots counted since the last entry.
  - Match: the end is saved.
  - Mismatch: the device asks `save anyway? (yes/no/split)`. `yes` saves your values and your arrow count wins over the sensor count. `split` (offered when fewer values than shots were entered) saves the values as one end and keeps the remaining shots for the next end. `no` discards the input and the end stays open. Any command that changes the session or a setting also discards the input; commands that only read (`status`, `log …`, `level`, …) and the sync commands of the app leave the question open.
  - `score skip` closes an end without scores: it is stored as invalid, the sensor's arrow count is used, all arrows count 0 points and are left out of the average.
- **Scores:** `0`–`10` and `x` (inner ten: 10 points, counted separately). Several values per line, for example `score x 10 9 9 8 7`. If one value is invalid, the whole line is rejected. The app shows 0 as M (miss).
- **Session end:** automatically after `session_end` minutes (default 60) without a shot, or with `shots stop`. An open last end with exactly 1 shot is ignored (bow set down); with more shots it is stored as invalid. Sessions without any end are discarded.
- **Stored per session:** ends, shots, scored arrows, average, X count, duration in minutes, invalid ends and arrows, flags (corrected by hand, ended by hand). There is no clock on the board; the app derives the date.
- The log lives on the external flash and holds about 32,000 records; the oldest are overwritten when it is full. The app can delete single sessions or the whole log on the sight.

---

## Shot matching

With the shot counter running, the sight also records how the bow moved at each release and tells the app, per shot, where it expects the arrow relative to the end's mean: the height from the aiming angle, the sideways position from the bow's rotation in the last 30 ms before the impact (gyroscope, read from the IMU FIFO, shot mode only). The app matches these predictions to the arrow positions it sees on the photo and reports the sure pairs back (`shot teach`). From them, each setup learns its own factors and the remaining spread, so the predictions and the app's confidence improve with every end. Everything is stored per setup in `/shotmodel.bin`; `shot model` shows the state, `shot reset` starts over, `shot off` turns matching and the gyro off. The gyro adds about 0.5 mA while the bow is active.

## Shared sight (several archers, trainers)

A sight can be used by several archers in turn, for example in youth training, and watched by trainers. Nothing of this is active until an app names itself or a password is set; a sight used as before behaves as before.

- **Owner per session.** An app that greets with `app on <id> <name>` (a 16-digit hex id and a name of up to 12 characters) is the archer: every session that starts while it is connected carries that id and name (in the reserved bytes of the session record, `owner` / `ownerName` in `slot` and `session`). Sessions started without such an app have no owner.
- **Two links at once.** The sight accepts two Bluetooth connections. The archer's link is the primary one: it gets every live line (shots, status, events). A second link, a trainer looking in or a second archer, only gets the answers to its own commands, may only read (`status`, `shots`, `log …`, `setup`, `range`, `name`), end the session (`shots stop`) and, as a trainer, manage the group; anything that would disturb the archer answers `{"t":"err","code":"busy"}`. The second archer is told so in the greeting (`primary:false`). While a link is free the sight keeps advertising, so a trainer can always look in.
- **Password.** `group set <password>` (at least 4 characters) locks the sight: until a link sends `auth <password>` it answers only the greeting, `auth`, `group` and `time`, everything else with `{"t":"err","code":"auth"}`. The password is stored as a salted SHA-256 hash, never in clear; the link itself is not encrypted (no pairing), the password keeps strangers from reading the sessions. `group set -` removes it. Whoever sets the first password becomes the first trainer, provided the app named itself; a single-mode app (plain `app on`) may set a password too, and on a sight without trainers whoever gave the current password may change or remove it.
- **Roles.** `hello` and `auth` report the link's `role`: `none` (no id, as before), `open` (id, no password on the sight), `locked` (password not given yet), `user` (password given) or `trainer`. Users see their own sessions and those without an owner in `log since`, `log ends` and the setup list; trainers and single-mode apps see everything.
- **Trainers.** `group trainers` lists them (`trainersStart` / `trainer` / `trainersEnd`, `pending:true` for requests). A further trainer sends `group request` after `auth`; an existing trainer approves with `group approve <id>` or removes with `group remove <id>` (the last trainer only over USB). `group clear` wipes password and trainers and works over the USB console only, so nobody can take a sight over by radio.
- **Setups per archer.** On a shared sight every archer gets their own setup (named after them, created on the first greeting) and the sight switches to it when they connect, so the speed model and the shot matching learn per bow. There are 32 setups since 7.0.
- **Board data in the advertisement.** While it advertises, the sight puts manufacturer data (company id `0xFFFF`) into the packet: `"UV"`, version 1, flags (bit 0 session running, bit 1 password set, bit 2 session has an owner, bit 3 counter on, bit 4 a link is connected, bits 5..6 the bow type), battery %, end number, shots in the end, session points (16 bit), scored arrows, X count, the low 4 bytes of the chip id and the archer's name (8 bytes). A trainer's phone shows a whole range of sights from this without connecting. The 128-bit service UUID is no longer advertised (no room): apps find the sight by name and by this data.
- **Copying sessions in** (`log put …`) takes the owner as two optional trailing tokens, `<id> <name>`.
- **Badges.** A trainer stores the play-mode badges of the group on the sight: `badge set <id> <metric> <scope> <min|max> <l1>[,<l2>[,<l3>]] <emoji> <title>` (up to 16; id 8 characters, metric and scope as the app names them, one to three thresholds for bronze, silver and gold), `badge del <id>`, `badge clear`, `badge list` (`badgesStart` / `badgeItem` / `badgesEnd`). On a shared sight only a trainer writes. The sight stores the rules only; every archer's app fetches them on connecting and works out what it earned from its own history, and keeps what it earned even when a badge is removed again.

## Battery and charging

| Item | Value |
|---|---|
| Charge current | Fixed 50 mA (about 0.6 C for 85 mAh), about 2 h for a full charge |
| Charge termination | 4.2 V (charger chip) |
| LED cutoff | `cutoff`, default 3.40 V; released again at cutoff + 0.25 V |
| Percentage | 0 % = `cutoff`, 100 % = the voltage the battery settles at after a full charge (4.2 V until the first one was measured), following a typical LiPo curve |
| Charge status | `charging`, `full` (USB connected, the charger finished and the battery has settled for 10 minutes), `no USB` |

- While charging the voltage reads higher than at rest, so the percentage says nothing then; the sight estimates the state of charge from the time instead (see *Charging, 100 % and battery health*). After charging a full cell settles to about 4.10–4.18 V; the sight measures that and takes it as 100 %.
- The ADC uses a 40 µs acquisition time because the on-board battery divider has a very high impedance. With the default 3 µs the voltage read about 0.1 V too low.
- The microcontroller keeps running below the cutoff; the battery's own protection circuit disconnects at roughly 2.5–3.0 V. The cutoff is what protects the cell from the LED.

### Charging, 100 % and battery health

- **The sight stays awake on the charger** (reachable over Bluetooth; light, shot detection and cant indicator rest).
- **"Full" comes 10 minutes after the charger finished.** The charger (BQ25101) reports the end of the charge on its status pin; the battery's voltage then still sinks for a few minutes. The sight keeps reporting `charging` (with `settling` in the `bat` message) and only after 10 minutes reports `full` and sends the `charge` event the app turns into its notification. If the charger starts again in between, the wait starts anew.
- **100 % is what this battery settles at.** At the end of those 10 minutes the sight measures the battery voltage and takes it as the 100 % mark (the first time as measured, later gliding; only readings between 4.05 and 4.25 V count). Until the first finished charge 4.20 V is assumed. If the cable is pulled after the charger finished but before the 10 minutes are over, the voltage is taken right then. Only the display changes: the cutoff that protects the battery stays a fixed voltage. A sight left on the cable for days uses a little itself until the charger tops up at about 4.1 V, so it can read a few percent less after unplugging.
- **While charging** the voltage says nothing about the state of charge, so the sight estimates it from the state at plug-in and the time since (`chgPct`), and the minutes left (`full`, the 10 minutes included). Both are unknown when the sight restarted with the cable already in.
- **Charge cycles:** every charge adds what it charged, counted in full charges.
- **Capacity and health:** the charge current is fixed (50 mA, about 1 mA of it feeds the sight). A charge that adds at least 40 % of the curve gives a capacity: current × time on the charger (less 10 minutes for the tapering end) ÷ the share charged. The first three such charges make the baseline; later ones glide in. Health is the capacity now in percent of that baseline (never above 100: a better measurement raises the baseline). The current has a tolerance of about 10 %, so the mAh figure is approximate; the trend is what counts. `bat reset` starts all of this over, as after fitting a new battery.

### Runtime estimates

These are estimates, not measurements.

| Mode | Current (approx.) | Runtime with 85 mAh |
|---|---|---|
| Idle (bow lies still) | 0.04–0.08 mA | several weeks up to about 2 months |
| Active at night, LED at 61 % (5 mA) | about 6 mA | about 14 h |
| Active in daylight, training, no LED | 0.5–1 mA | several days |

Measurements taken with a USB power meter are not meaningful for battery runtime: with USB connected, the USB interface of the chip is active and the LED draws from the battery, not from USB.

---

## Bluetooth commands

Connect with any Nordic UART terminal (for example the Android app "Serial Bluetooth Terminal", line ending LF or CR+LF), with `ble-serial` on Linux, or with the web app. The board advertises as **Anchored** (**UV-Sight** before firmware 7.3) only while it is active.

| Command | Effect | Saved |
|---|---|---|
| `help` or `h` | List of commands | – |
| `status` or `?` | Current readings | – |
| `get` or `config` | All settings with range | – |
| `set <name> <value>` | Change a setting, active immediately | Only with `save` |
| `save` | Save settings to flash | Yes |
| `defaults` | Load default settings | Only with `save` |
| `factory`, then `factory confirm` within 30 s | Factory reset: erases every file above and the session log, gives the sight a new id and restarts. The sight is then as freshly flashed: no name, no password, defaults, and a new sight to the apps. On a shared sight trainers only. | – |
| `live on` / `live off` | Status every 2 s | No |
| `mode auto` / `on` / `off` | LED mode: on when dark during a session / always on / off | Yes |
| `shots` | Counter status and running session | – |
| `shots on` / `shots off` | Shot counter on/off (off only without a running session) | Immediately |
| `shots start` / `shots stop` | Start / end a session manually | Slot on end |
| `score 9 x 7 0` | Score an end | With the session |
| `score skip` | Close the end without scores (invalid) | With the session |
| `yes` / `no` | Answer a mismatch question | – |
| `log` | Stored sessions, 1 = newest | – |
| `level` | Cant indicator status | – |
| `level off` / `auto` / `on` | Cant indicator mode | Immediately |
| `level style normal` / `inverted` | Blink faster when tilted / when close to level | Immediately |
| `level cal` / `level cal2` | Calibration step 1 / 2 | After step 2 |
| `level signal on` / `off` | Blink when canted (measuring continues) | Immediately |
| `angle off` / `auto` / `on` | Measure the aiming angle at every shot | Immediately |
| `dist <m>` | Distance of the running session (0 = unknown); `score … @50` also sets it | With the session |
| `range`, `range signal on` / `off` | Learned distances and arrow speed; warning when the aim does not fit | Immediately |
| `setup`, `setup use` / `new` / `name` / `del` | Arrow/bow setups, each learns its own speed | Immediately |
| `log all`, `log since <n>`, `log ends <e> <id>`, `log info`, `log test` | Whole log, records after #n, ends of a session, flash status, flash self-test | – |
| `log put …`, `log putend …` | Write a session / end from a backup (used by the app); `log put` takes the owner as two trailing tokens | Yes |
| `log del <e> <id>`, `log clear confirm` | Delete one session / all sessions on the sight | Yes |
| `bat`, `bat reset` | Runtime estimate, measured current draw, full voltage, charge cycles, capacity and health; clear all of it (after fitting a new battery) | – / Yes |
| `time <unix> [tz]` | Set the clock (the app does this on every connect) | Until reboot |
| `awake <s>` | Stay reachable without movement, max 900 s | No |
| `app on` / `app off` | JSON output for the app / human-readable output | No (off on disconnect) |
| `app on <id> <name>` | As `app on`, naming the archer (16 hex digits, up to 12 characters); their sessions get this owner | No |
| `badge list`, `badge set …`, `badge del <id>`, `badge clear` | Play-mode badges stored on the sight, see above | Yes |
| `auth <password>` | Unlock a shared sight for this link | No |
| `group`, `group set <password>` / `-`, `group trainers`, `group request`, `group approve <id>`, `group remove <id>`, `group clear` (USB only) | Shared sight: password and trainers, see above | Yes |
| `name [text]`, `name -` | Name this sight (max. 16 characters); it appears in the app and behind "Anchored" in the Bluetooth name. `-` removes the name. The app also receives the sight's id (the chip's own, a new random one after a factory reset), so two sights are told apart even without a name | Yes |
| `shot list [m]` | Shots of the open end, one line each (`shotsStart`, `shotItem`…, `shotsEnd`): time, aiming angle, hold spread and duration, sinking before release, cant, bow rotation at release and the model's predicted position. The same lines follow every closed end | – |
| `shot cal` / `shot cal start` / `shot cal cancel` | Shot threshold calibration: state (`shotcal`: `state` none/running/done/failed/off, `ends`, `need` (ends), `needShots`, `shots`, `noise`, `thr`, `shotLo`, `noiseHi`, `cur`), start anew, switch off | Yes |
| `crash` / `crash ok` | The last restart nobody asked for (`crashinfo`: `boot` = reset reason of this start, plus the `crash` object of `hello`); `ok`: an app has shown it, it is no longer `new` | No |
| `shot trace [last] <i>` | Aim trace of one shot: angle and cant over the 1.9 s before the release, sent as `trace` lines of 8 samples each (`k` = index of the first, `n` = total) | – |
| `shot teach <end> <i>:<dx>:<dy> …` | Confirmed arrow positions (mm from the group's mean) for shots of the last closed end: the model learns from them | Yes |
| `shot model`, `shot reset [id]`, `shot on`/`shot off` | Shot matching model of the active setup: state, reset, switch (off also turns the gyro off) | Yes |
| `dfu` | Reboot into update mode (USB needed) | – |

Range is about 10 m at the default `tx_power` of 0 dBm; +8 dBm roughly doubles it. A cheap USB adapter without antenna, a metal PC case or a nearby USB 3 port can reduce the range a lot. Anyone within range can connect; there is no PIN.

---

## Settings reference

Change with `set <name> <value>`, keep with `save`. Out-of-range values are rejected. Settings saved by firmware before 1.8 in mA (`ma`, `tilt_ma`) are converted to percent automatically on the first start.

| Name | Meaning | Unit | Default | Min | Max |
|---|---|---|---|---|---|
| `dark_on` | Fixed: light on below. Auto: full brightness from here down | 0–4095 | 900 | 0 | 4095 |
| `dark_off` | Fixed: light off above. Auto: light starts here with `bright_min` | 0–4095 | 1200 | 0 | 4095 |
| `confirm` | Consecutive readings (2 s each) before switching | count | 2 | 1 | 10 |
| `bright_mode` | 0 = fixed, 1 = auto (fades with the light sensor) | – | 0 | 0 | 1 |
| `bright` | Brightness (fixed), or at `dark_on` and darker (auto) | % | 61 | 1 | 100 |
| `bright_min` | Auto: brightness at `dark_off`, where the light starts | % | 25 | 1 | 100 |
| `tilt_offset` | Cant blinking: percentage points below `bright` | % | 32 | 0 | 99 |
| `fade` | Auto: time to follow a change in darkness, 0 = instant | s | 5 | 0 | 30 |
| `tilt_full` | Cant at which the blink rate reaches its end value | degrees | 10.0 | 1 | 30 |
| `blink_min` | Slow blink rate (normal: just outside the tolerance) | Hz | 1.0 | 0.5 | 12 |
| `blink_max` | Fast blink rate (normal: from `tilt_full` on); above ~10 Hz it looks steady | Hz | 8.0 | 0.5 | 12 |
| `tilt_smooth` | Smoothing of the cant reading against hand tremor | ms | 400 | 50 | 2000 |
| `session_end` | Minutes without a shot until the session ends | min | 60 | 5 | 480 |
| `vf` | Forward voltage of the UV LED (for the brightness control) | V | 3.00 | 2.50 | 3.60 |
| `cutoff` | Battery cutoff for the LED, equals 0 % | V | 3.40 | 3.00 | 3.70 |
| `level_tol` | Cant tolerance | degrees | 1.0 | 0.2 | 10 |
| `tap_ths` | Shot threshold of the IMU's tap detection, per axis, applied in 0.5 g steps | × 0.25 g | 20 (5 g) | 1 | 62 |
| `ths` | Wake-up motion threshold | × 125 mg | 1 | 1 | 63 |
| `lockout` | After a shot: no counting, cant indicator paused | ms | 1500 | 200 | 5000 |
| `timeout` | Time without movement until idle | s | 300 | 10 | 3600 |
| `report` | Automatic status while connected, 0 = off. A status the app asks for restarts this timer, so polling and reports do not double up | s | 10 | 0 or 2 | 600 |
| `tx_power` | Bluetooth transmit power, rounded to −20, −16, −12, −8, −4, 0, 2…8 | dBm | 0 | −20 | 8 |
| `bat_mah` | Battery capacity, for the runtime estimate | mAh | 85 | 10 | 5000 |
| `bow` | The bow this sight is on: 0 compound, 1 recurve with sight, 2 barebow, 3 traditional (hunting bow, longbow). The app's hints and its suggested settings follow it; the sight itself behaves the same | – | 0 | 0 | 3 |

**Calibrating the light thresholds:** at dusk send `live on`, watch the `Light=` value, set `dark_on` where the fibre no longer glows by itself and `dark_off` about 300 higher. Then `live off` and `save`.

**Calibrating the shot threshold:** the sight does it during a training session, see *Shot threshold calibration* above (`shot cal`). By hand: every detected shot is reported with its strength. Shoot a few arrows and carry the bow around. Lower `tap_ths` if shots are missed, raise it if carrying counts as a shot. Then `save`.

---

## Compile-time constants

`UV_HAS_LED` (default 2): whether the UV LED stage (BC547, resistors, LED, light sensor) is fitted. 0 = no, for a sight on a bow without a pin, e.g. a hunting bow, that only counts shots and measures angles; 1 = yes; 2 = find out at boot. The check charges the LED pin and lets it float for a moment: with the transistor and its base resistor fitted the pin falls to the base-emitter voltage, without them it stays high. Without the LED stage the light settings default to off, the light sensor is not read, `mode on`, `level signal on` and `range signal on` are refused, and the app hides all light options (the `hello` message carries `"led":false`). Set it on the command line with `--build-property compiler.cpp.extra_flags=-DUV_HAS_LED=0`.

These are set at the top of the sketch and need a rebuild.

| Constant | Value | Meaning |
|---|---|---|
| `BRIGHT_MAX_MA` | 15 mA | LED current at 100 % |
| `BRIGHT_GAMMA` | 2.2 | Perceptual curve from percent to current |
| `PWM_BITS` | 12 | PWM resolution for fine steps at low brightness |
| `MAX_SCORES_LINE` | 40 | Maximum values per `score` line |
| `TILT_HYST_FRAC` | 0.3 | Hysteresis at the tolerance edge as a share of `level_tol` |
| `CAL_MIN_ANGLE_DEG` | 15° | Minimum angle between the calibration steps |
| `CAL_COUNTDOWN_MS` | 3000 ms | Wait before a calibration measurement |
| `SENSOR_INTERVAL_MS` | 2000 ms | Light and battery reading interval |
| `ACTIVE_POLL_MS` / `LEVEL_LOOP_MS` | 250 / 30 ms | Loop interval active / with cant indicator or aiming angle |
| `IDLE_WAKE_MAX_MS` / `IDLE_POLL_MS` | 5000 / 500 ms | Idle: longest sleep between housekeeping passes (the IMU interrupt ends it earlier) / poll interval if the board package has no INT1 pin |
| `TWIM_ANOMALY_89` | 1 | nRF52840 erratum 89 workaround (I2C peripheral off between loop passes): 0 = never, 1 = automatic (the firmware asks the Nordic MDK whether the chip revision is affected; only Engineering A is), 2 = always. `bat` shows whether it is active |
| `ADV_FAST_INTERVAL` / `ADV_SLOW_INTERVAL` | 100 ms / ~1 s | Advertising for the first 10 s / afterwards |
| `CONN_INT_MIN` / `CONN_INT_MAX` | 200 / 400 ms | Requested connection interval |
| `BLE_NAME` | `Anchored` | Bluetooth name |

---

## Web app

### Files

All six files belong in one folder:

```
index.html
sw.js
manifest.webmanifest
icon-192.png
icon-512.png
icon-maskable-512.png
```

The main file must be named exactly `index.html`.

### Hosting and installing

Web Bluetooth only works in **Chrome** and only on pages loaded via **https** or **localhost**. Opening the file directly from storage does not work.

- **Online Version**: [https://nodisknofun.github.io/uv-sight/](https://nodisknofun.github.io/uv-sight/)
- **Local server on the phone:** serve the folder with a local web server app and open `http://localhost:8080/`.
- **GitHub Pages:** create a repository, upload the six files, enable *Settings → Pages* for the `main` branch. The app is then at `https://<user>.github.io/<repo>/`.
- **Own server:** any static https web server.

Open the app once completely, then install it via *Settings → Install app* or the Chrome menu. After that it starts from the home screen without internet. When the server is reachable it loads updates automatically (network first, cached copy after 2.5 s).

If the device chooser stays empty, give Chrome the permission *Nearby devices* (Android 12 and later) or *Location* (older Android).

### Tabs

- **Status:** battery ring with percentage and voltage, session, UV light with brightness and mode (fixed/auto), ambient light, cant with mode and style, charging, and runtime estimates with light and resting. Refreshes every 5 s while open.
- **Runtime estimate:** remaining capacity (battery capacity × percentage) divided by an estimated current: LED at `bright` plus about 0.6 mA for the awake board, 0.2 mA each for shot detection and the cant indicator when switched on; resting about 0.06 mA. In auto mode the estimate assumes full brightness. Set the battery capacity under *Settings → Firmware and app* (default 85 mAh, stored on the phone).
- **Training:** current end with live shot count, session statistics, keypad in target ring colours (`1 2 3 / 4 5 6 / 7 8 9 / 10 X M`, undo), save end, skip end, end session. Scoring works without a connection; Save, Skip and End reconnect automatically (up to 10 s) and keep your entries if the sight is out of range. Entries survive an app restart. Mismatch questions appear as a dialog; *Edit scores* keeps your entries for correction.
- **History:** sessions from the device are archived on the phone without duplicates, with date, chart of the average and CSV export. Removing an entry only affects the phone.
- **Dates:** the sight has no clock. The app takes the date from the phone: when a session ends while connected, from `ago` when fetched later, or from the start time it remembered while it saw the session running. Only if the app was never connected during a session and the sight restarted before the session was fetched, the list shows "Before <fetch time>".
- **Settings:** battery capacity for the estimate, shot counter, cant indicator (off/auto/on) and blink style (normal/inverted), LED test, brightness mode (fixed/auto), all settings grouped with slider, number field, description, default and range, save bar, restore defaults, guided cant calibration, update mode, install button, versions.
- **Console:** raw lines and free command input for troubleshooting.

The archive is stored in Chrome's site data. Clearing Chrome's site data deletes it; export CSV now and then as a backup.

---

## JSON protocol (version 28)

After `app on` the device sends **only JSON, one object per line**, until `app off` or disconnect. Commands stay the same text commands. Every object has a type field `t`. Lines that do not start with `{` (for example the greeting before `app on`) can be ignored.

On `app on` the device sends `hello`, the settings (`cfgStart`, `cfgItem` …, `cfgEnd`), `status`, `session`, `level`, `loginfo`, `range` and the setups (`setupsStart`, `setupItem` …, `setupsEnd`).

| Type | Fields | Sent |
|---|---|---|
| `hello` | `proto`, `fw`, `name`, `imu`, `log`, `twim89`, `id`, `sname`, `led`, `pw` (password set), `role`, `pending`, `primary`, `bow` (0..3, see `bow` setting), `crash` (only after an unexpected restart: `n` count, `kind` fault/lockup/watchdog/power, `new` not shown in an app yet, `rr` the chip's reset reason, `mv` battery at that start, `session` a running session was closed by it) | On `app on`; a locked link gets nothing else until `auth` |
| `auth` | `ok`, `role`, `pending` | Answer to `auth` |
| `group` | `pw`, `trainers`, `waiting`, `role`, `pending` | On `group`, after a change |
| `trainersStart` / `trainer` / `trainersEnd` | `n`; per trainer `id`, `name`, `pending` | On `group trainers`, after a change |
| `badgesStart` / `badgeItem` / `badgesEnd` | `n`; per badge `id`, `emoji`, `title`, `metric`, `scope`, `op`, `levels` | On `badge list`, after a change |
| `status` | `light`, `dark`, `vbat`, `pct`, `chg` (`charging`/`full`/`no USB`), `led` (`on`/`off`/`blinking`/`warning`/`pulsing`), `duty` (0–4095), `bright` (%), `mode`, `lowbat`, `tilt` (degrees or `null`), `session`, `awake`, `rwarn`, `lastShotG`, `lastShotClip`, `end`, `endShots` | On `status`, with `live on` every 2 s, every `report` s |
| `bat` | `light`, `rest` (hours), `full` (minutes until "full" is reported, or `null`), `src` (`measured`/`estimate`), `idleMa`, `activeMa`, `ledK`, `cap`; while charging `chgPct` (estimated percent, or `null`) and `settling` (the charger finished, the battery settles); long-term `fullMv` (the 100 % mark, or `null`), `cycles`, `capMah` and `health` (% of the first measurements, `null` until 3 deep charges), `capN` | With every status |
| `cfgStart` | `n` | Start of the settings list |
| `cfgItem` | `k`, `v`, `def`, `min`, `max`, `dec`, `zero`, `unit`, `d` | One per setting |
| `cfgEnd` | – | End of the settings list |
| `session` | `counter`, `active`; if active also `epoch`, `nextId`, `dist`, `distSrc`, `end`, `endShots`, `ends`, `invalidEnds`, `shots`, `scored`, `sum`, `x`, `avg`, `min`, `pending`, `owner`, `ownerName` | On `shots`, after every change |
| `shot` | `end`, `endShots`, `total`, `g`, `clip`, `ang`, `cant` | Every detected shot |
| `end` | `n`, `valid`, `arrows`, `dist`, `distSrc`, `setup`, `ang`, `angSd`, `angN`, `cant`, `cantMax`, `canted`, `cantN`, `stored`; valid: `sum`, `x`, `avg`; invalid: `reason` | An end was closed |
| `confirm` | `end`, `counted`, `entered`, `split` | Mismatch, answer with `yes`, `no` or `split` |
| `discarded` | `end` | Input discarded, end still open |
| `sessionEnd` | `manual`, `stored`, `epoch`, `id`, `seq` (0 if not stored), `error` | Session ended (`stored:false` for empty sessions or a flash error); a `slot` line with the details follows |
| `logStart` | `since`, `last`, `total`, `epoch` | Start of a log answer |
| `slot` | `seq`, `epoch`, `id`, `start`, `ago`, `ends`, `shots`, `scored`, `avg`, `x`, `min`, `invalidEnds`, `invalidArrows`, `mismatch`, `manual`; `owner`, `ownerName` when the session has an archer | One per stored session |
| `endrec` | `seq`, `epoch`, `id`, `n`, `valid`, `arrows`, `skipped`, `sum`, `x`, `dist`, `auto`, `setup`, `ang`, `angSd`, `angN`, `cant`, `cantMax`, `canted`, `cantN`, `scores` | One per stored end |
| `logEnd` | `last`, `n` (records sent in this answer) | End of a log answer. The app compares `n` with what it received and asks again if a line was lost |
| `loginfo` | `ok`, `jedec`, `count`, `capacity`, `last`, `clock`, `migrated`, `error`, `initErr`, `resets` | On `log info` and `app on` |
| `range` | `setup`, `name`, `state` (`learning`/`anchor`/`ready`), `ends`, `dists`, `min`, `max`, `speed`, `kmh`, `drag`, `dist`, `distSrc`, `estimated`, `signal`, `warn`, `ok` | On `range`, after changes |
| `setupsStart` / `setupItem` / `setupsEnd` | `active`; per item `id`, `name`, `owner` (shared sight), `deleted`, `state`, `ends`, `kmh`, `min`, `max` | On `setup`, after changes |
| `logtest` | `step`, `ok`, `detail` | During `log test` |
| `level` | `mode` (`off`/`auto`/`on`), `style` (`normal`/`inverted`), `cal`, `angle` (`off`/`auto`/`on`), `cantSignal`, `rangeSignal` | On `level`, after changes |
| `cal` | `step`, `state` (`countdown`/`ok`/`error`), `text` | During calibration |
| `crashinfo` | `boot`, and `crash` as in `hello` | On `crash` |
| `event` | `e`: `idle`, `lowbat`, `charge` (+`state`), `light` (+`dark`), `range` (+`warn`: `low`/`high`/empty, `ok`) | Device events. `range` is sent whenever the aiming-range signal changes, so an app can mirror the LED (e.g. by vibrating) |
| `ack` | `cmd`: `set` (+`k`, `v`), `save`, `live` (+`on`), `mode` (+`mode`), `dfu`, `dist`, `awake`, `time`, `batreset`, `setup` (+`ok`, `id`), `put` / `putend` (+`result`), `del` (+`result`), `clear` (+`ok`, `count`), `factory` (+`armed` / `ok`, `id`, `newId`), `group` (+`what`, `pw` / `id` / `pending`), `badge` (+`what`, `id`) | Confirmation of a command |
| `err` | `text` | Error |
| `msg` | `text` | Any other human-readable message |

**Session identity:** `epoch` is a random number of the log, newly created whenever the log starts empty. `id` is a running session number. `epoch` + `id` identify a session uniquely. A running session already reports the key it will get (`epoch` + `nextId`). `seq` is the write number of a record on the flash; the app remembers the newest `seq` it has and asks for `log since <seq>`. `start` is the unix time of the session start if the app had set the clock, `ago` the number of minutes since the session was saved, or `null` after a reboot of the board.

**Why short lines:** long lines (about 1,500 characters) were lost or corrupted over Bluetooth in practice. The settings are therefore sent as one short line per item. No line is longer than about 350 characters.

---

## Troubleshooting

| Problem | Cause and fix |
|---|---|
| App or terminal does not find `Anchored` | The board is idle. Move the bow, then search within 10 s. |
| PC finds the sight only briefly or not at all | Weak adapter: use a USB extension cable, avoid USB 3 ports, or raise `tx_power`. On Linux connect directly with `ble-serial -d <MAC> -t 15`; pairing is not needed. |
| Connection drops | After `timeout` without movement the board disconnects on purpose. Move the bow or raise `timeout`. |
| Settings tab says "Loading settings…" for long | Lines got lost. The app retries three times; move closer and tap *Try again*. |
| Protocol warning in the app | Firmware and app versions do not match. Update both (the app offers both updates under *Settings → App and firmware*). |
| Status reports keep coming after `live off` | That is the periodic `report`. Set `report 0` to switch it off. |
| Linker error about `GPIOTE_IRQHandler` | The sketch owns the GPIOTE interrupt for the IMU line. Nothing else in the sketch may call `attachInterrupt`. |
| LED switches nervously at dusk | Raise `confirm` or widen the gap between `dark_on` and `dark_off`. |
| Fibre too bright in full darkness | Lower `bright`; in auto mode it applies from `dark_on` down. |
| Shots are not counted | Check `shots` is on and the housing is screwed rigidly. Run `shot cal start` and shoot 36 arrows (after moving the sight on the bow, too), or lower `tap_ths`. |
| Carrying the bow counts as a shot | Run `shot cal start` and shoot 36 arrows, or raise `tap_ths`. Setting the bow down at the end of a session is handled automatically. |
| The sight ended a session by itself and was gone for a moment | It restarted. The app shows a report (also `crash`): *fault*, *lockup* or *watchdog* point to a firmware error, please send the report; *power* means the supply was cut while the battery still had charge (loose battery plug or switch, unplugging the battery). |
| Cant indicator never blinks | Check `level`: mode, calibration, and in auto mode a running session. |
| Cant blinks although the bubble is centred | Repeat the calibration or raise `level_tol`. |
| Battery percentage too high while charging | The voltage on the charger is the charging voltage. The app shows a charging display with the time left instead; in a terminal, read the percentage some minutes after unplugging. |
| LED stays off, "BATTERY EMPTY" | Deep-discharge protection. Charge the battery. |
| Settings lost after restart | `save` was missing, or the settings layout changed with a firmware update. |
| Compile error "does not name a type" | Arduino generates function prototypes before the first function; all types must be defined above it. Keep the order of the sketch. |
| Warning "PIN_LSM6DS3TR_C_INT1 not defined" | Board package without the interrupt pin; shot detection falls back to polling and may miss shots. |

---

## Known limitations

- **No clock:** sessions have no timestamp on the device. Dates come from the phone and are only approximate ("Before …") if the app never saw the session running and the sight restarted before it was fetched.
- **Shot detection by impact threshold:** setting the bow down hard can count as a shot. The threshold has to be tuned per bow and mounting position.
- **No Bluetooth security:** anyone in range can connect and change settings while the bow is active.
- **Cold:** below 0 °C LiPo capacity drops noticeably; runtime will be shorter than estimated.
- **Estimates:** runtimes and some thresholds are estimates and were not measured by the author of the code.
- **Web Bluetooth:** only Chrome on Android is supported; iPhone browsers do not support Web Bluetooth.
- **Erratum 89 of the chip:** the nRF52840 erratum that adds up to about 0.4 mA while the I2C peripheral stays enabled next to GPIOTE only affects the revision Engineering A, which no XIAO board carries. The firmware checks the revision at start and applies the workaround only there (`TWIM_ANOMALY_89`).
