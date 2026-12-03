# Thenar Walker — project brief for Claude

Techfest IIT Bombay **RoboReach 2026-27** rover (finals 15-18 Dec 2026). A 4-wheel skid-steer base carrying the team's
**thenar-arms** 6-DoF arm (github.com/nickthelegend/thenar-arms, SO-ARM100 derived), now using six 25 kg·cm digital PWM servos and a Robonine parallel gripper at J6. Owner: nickthelegend
(India, builds with a friend; local parts; Bambu P1S + Creality SparkX i7 printers). Reusable methods and pitfalls for
new projects: [docs/PLAYBOOK.md](docs/PLAYBOOK.md).

## Rules that drive the design
Start inside 300 × 200 × 300 mm (L × W × H) · ground clearance ≥ 50 mm · grasp at 450 mm reach · wireless Wi-Fi/BT
**with authentication**, SSID `<TeamName>_TF`, one operator, phones allowed, no internet · on link loss: wheels stop,
arm stops, gripper keeps holding, stays disabled until a new valid command · hardware kill switch · ≤ 24 V DC.

## The robot as built (Oct 2026)
| Part | What it is |
|---|---|
| Chassis | **Base v3 (Dec 2026, `cad/tools/base_v3.py`, audit `docs/BASE_V3_AUDIT.md`)**: printed tub 240 × 138 with a motor pod (sleeve + 4 mm face plate, slotted 6 × M3 on Ø31) on each side, logos engraved. Deck unchanged = 3 mm wood 250 × 138, top at z 103. Battery in a screwed tray + 2 straps on the deck front-right; 300 W buck (60 × 45 × 28) zip-tied in the tub. Old v2 tub: `tub_v2.py` |
| Wheels | v3: Ø140, **straight axles** (x ±77, wheelbase 154), dished printed hub that clears the motor pod, rubber inner-tube strip clamped between two bolted tyre rings (TPU slipped on the 15° ramp). D-bore clamp hub: shaft cut to 24 mm from the gearbox face, 0.6 mm flat filed from 8 mm to the end, one M3×16 clamp bolt. A staggered layout (no shaft cutting) was rejected: one wheel lifted up to 18 mm on the breakers |
| Drive motors | 4 × **Tauren MGB37-3851218000-180K** (12 V, 100 rpm, 180:1, RS-385). Owner-measured: 72.8 mm face→tabs, gearbox Ø37 × 28.5, round Ø6 shaft 38.5 long with a Ø2 cross-hole at 27.8 (cut off in v3); 6 × M3 on Ø31, 7 mm shaft offset (sheet + Pololu 37D drawing). Mounted back to back, shaft DOWN (body 7 mm above the axle): lowest point 55.5 mm (pod), 58.5 under the gearbox. Can Ø, shaft Ø, thread depth still to confirm. (Before: local 370 plastic-gearbox motors, `tub_v2.py`) |
| Motor driver | **Cytron MDD10A** Rev2, sign-magnitude PWM + DIR, 20 kHz. Ch1 = both left motors in parallel, ch2 = both right |
| Arm | 6 × 25 kg·cm digital positional PWM servos (DS3225-class, 180°/270° unknown) on a **PCA9685** (0x40, 50 Hz, OE active-low). Channels: 0 base pan, 1 shoulder lift, 2 elbow, 3 wrist flex, 4 wrist roll, 5 [Robonine parallel rack-and-pinion gripper](https://github.com/roboninecom/SO-ARM100-101-102-Parallel-Gripper/blob/main/docs/specifications.md) (= J1..J6). The pinion's STS3215 disc fit on the DS3225 horn is untested. |
| Brain | **Raspberry Pi** (moving from the ESP32, Oct 26): `pi/` runs the same protocol and rules in Python and adds a camera for the Hasami brain. The ESP32 build stays in `firmware/` — but the board on COM5 is a **classic ESP32, not an S3** (see below) |
| Kill switch | KCD4 rocker (`cad/tools/make_kill_switch.py`), cuts all power |

**Raspberry Pi pins (BCM, planned — confirm on the real wiring):** PCA9685 on I2C-1 (SDA GPIO2, SCL GPIO3), OE GPIO17 ·
MDD10A PWM1 GPIO12, PWM2 GPIO13 (hardware PWM, 20 kHz, `dtoverlay=pwm-2chan`), DIR1 GPIO5, DIR2 GPIO6 · LED GPIO27 ·
battery sense needs an ADS1115 (0x48), optional. Full table: `docs/WIRING_PI.md`. The Pi needs its own 5 V 5 A buck.

**The board on COM5 is a classic ESP32, not an S3 (checked 29 Nov 2026).** `esptool flash_id` says
**ESP32-D0WD-V3**, rev v3.1, 4 MB flash, MAC `3c:8a:1f:af:1e:1c`, features "Wi-Fi, BT, Dual Core + LP Core, 240 MHz".
An `esp32s3` build refuses to upload to it (*"This chip is ESP32, not ESP32-S3"*); correct FQBN `esp32:esp32:esp32`.
It therefore has **Bluetooth Classic (BR/EDR) as well as BLE** — see Gamepad below.

On a classic ESP32 **GPIO 6–11 are wired to the internal SPI flash and cannot be used**, so the S3 pin list below is
impossible on this board.

**Confirmed on the real hardware (29 Nov 2026): the PCA9685 is on SDA GPIO 22 / SCL GPIO 21**, scanned with
`firmware/i2c_find` — 0x40 answers, with 0x70 (the PCA9685 All-Call address) alongside it, and the 21/22 pairing the
other way round finds nothing. Note this is **crossed** relative to `docs/WIRING.md`. OE is wired to GPIO 13 but has
not been verified (it is an output, so it cannot be probed safely); with OE unconnected the breakout's pulldown
leaves outputs enabled. These are saved in NVS "tw-armpins" (`pins 22 21 13` in `firmware/arm_calib`), which
`thenar_phone` reads at boot, so the S3 defaults in the source are overridden at runtime rather than edited.
The MDD10A pins are still unconfirmed.

**ESP32-S3 pins (as the firmware has them):** PCA9685 SDA 8, SCL 9, OE 10 (confirmed) · MDD10A PWM1 4, DIR1 5,
PWM2 6, DIR2 7 (**assumed — not yet confirmed by the team; verify before trusting wheel directions**) · battery sense
GPIO1 (100k/27k) · LED 2. `docs/WIRING.md` shows classic-ESP32 pins (21/22/13, 25/26/16/17).

**Historical MG996R rotary calibration only** (saved in the ESP32's NVS `tw-armcal` and in `firmware/thenar_walker_bot/calibration.h`; invalid for the current Pi arm):
pulse_us = zero + q_deg · us_per_deg · sign, clamped to the safe ends.

| Joint | zero µs | µs/° | sign | safe ends µs | allowed q |
|---|---|---|---|---|---|
| J1 pan | 2360.0 | 10.000 | −1 | 1250–2500 | −14 … 111° |
| J2 shoulder | 755.7 | 8.222 | −1 | 500–1920 | −142 … 31° |
| J3 elbow | 1669.2 | 11.778 | +1 | 500–1860 | −99 … 16° |
| J4 wrist flex | 796.2 | 14.889 | +1 | 500–1660 | −20 … 58° |
| J5 wrist roll | 1920.0 | 10.556 | −1 | 500–2450 | −50 … 134° |
| J6 gripper | 1460.0 | 10.000 | −1 | 500–1640 | −18 … 96° |

Joint angle meaning (reference poses from MuJoCo): pan 0 = arm forward, + = clockwise from above · shoulder −13.9 =
upper arm vertical, + leans forward · elbow −73.8 = straight, + bends down · wrist −2.3 = in line, + down ·
roll 0 = jaws one above the other · old rotary gripper 0 = tips 20 mm apart, ~1.35 mm/°. On the Pi with `THENAR_GRIPPER=parallel` (default), **J6 is jaw gap in mm**, 0 = closed, calibrated to 20 and 60 mm with calipers; safe range lies within 0–84 mm and motion is capped at 14 mm/s. `THENAR_GRIPPER=rotary` retains the old angular meaning. The record layout and CRC are unchanged; `seed-known` refuses the old numbers in parallel mode. The PWM servo has no torque limit/feedback, so grip to measured item width minus a capped squeeze, never fully closed on an item. Known issue: J2, J4, J6 (odd PCA
channels) jumped/oscillated on small steps — do the servo-swap test (good servo on a bad channel) before blaming code.

## Control: phone and Hasami brain on the Pi
On the Pi: `python -m thenar_pi` (folder `pi/`, see `pi/README.md`), a line-for-line port of the firmware below:
same page, same port-81 WebSocket, same rules except J6 units/speed; the calibrator talks to it over a WebSocket on port 82 (**Connect Pi
(Wi-Fi)**), `GET /snap.jpg` serves a camera frame, and the Hasami brain drives through port 83 at lower priority than
the phone (phone input takes control for 2 s, phone STOP pauses the brain until a human resumes it). `pi/tools/extract_page.py` regenerates its pages from the .ino
and `docs/calibrator`, so there is one source for each.

`firmware/thenar_phone/thenar_phone.ino` is the ESP32 robot firmware. Robot = Wi-Fi AP `ThenarWalker_TF` (WPA2, one client);
phone opens `http://192.168.4.1` (page is inside the firmware), then everything runs over one **WebSocket on port 81**:
- phone → robot: `D thr turn` (−100..100, turn > 0 = left) · `S 0..2` speed · `X` STOP · `A 1|0` arm on/limp ·
  `M mask` · `Q joint deg` target · `V joint dps` hold-to-move speed (0 = stop) · `P n` ping · `G` config
- robot → phone: `C{json}` config · `T bat on speed latch q0..q5` at 10 Hz · `P n` pong
- Latency: no polling, sent on touch (≤ 1 per frame) + 40 ms heartbeat, Nagle off, `esp_wifi_set_ps(WIFI_PS_NONE)`,
  100 Hz loop. Page shows the round trip in ms. Phone tip: mobile data OFF.
- Safety: 300 ms without a message → wheels stop, hold-moves stop, arm holds (PWM stays on). STOP latches the wheels
  until the stick is centred (the latch must keep the last stick input — never zero it, or it clears itself).
  Joints start limp; ARM ON jumps each joint to its target; targets clamped to the calibrated ends.
- The same firmware answers the calibrator's serial protocol (`HELLO P REL OFF RATE STATE CAL CALSAVE CALGET`), so
  `docs/calibrator` (Web Serial, Chrome/Edge, served from localhost) works without reflashing.

Build + flash (standard core, NOT Bluepad32):
```
F:\Projects\thenar-bin\tools\arduino-cli\arduino-cli.exe compile --fqbn esp32:esp32:esp32s3 --libraries firmware/libraries -u -p COM5 firmware/thenar_phone
```
Secrets: `firmware/libraries/ThenarLink/src/team_config.h` (Wi-Fi password + link key) is git-ignored — make it with
`python firmware/tools/new_key.py "Thenar Walker" <password>`. Never commit it or paste the password into tracked files.

## Gamepad: WORKING on the classic ESP32 (29 Nov 2026) — the pad must be in **Switch mode**
The COM5 board is a classic ESP32, so it has Bluetooth Classic and **Bluepad32 4.1.0 drives the owner's EvoFox One S
fully**. The whole difficulty was the pad's *mode*, not the board, the battery or the code.

**The rule: put the pad in Switch mode with `Y` + `Home`.** Then it pairs as a Nintendo Pro Controller and everything
works — verified over 663 change events: all 10 buttons, all 4 d-pad directions plus diagonals, Home / − / +, and both
sticks across their full range.

| Pad mode (EvoFox combo) | Presents as | Bluepad32 result |
|---|---|---|
| `Y` + `Home` **Switch** | "Switch Pro", vid/pid **057E:2009**, model 38 | **works, use this** |
| `X` + `Home` Android/iOS MFI | "XBox One", vid/pid **045E:02E0**, model 32 | **dead** — see below |
| `A` + `Home` Android HID | "EvoFox One S" (green LED) | untested, generic-HID parser |
| `LB` + `Home` 2.4 GHz dongle | — | **cannot work**: USB device, the ESP32 has no USB host |
| `Start` + `Select` | D-Input (red LED) | untested |

**Why MFI mode is dead.** The pad claims vid/pid 045E:02E0 (a real Microsoft Xbox One S), so Bluepad32 loads its Xbox
driver, which expects the Xbox BLE/GIP handshake. The clone speaks plain BT-Classic HID and never answers it, so it
sends **one** all-zero report at connect and then nothing: `hasData=0` on every heartbeat for 90 s, 338 identical
zero samples, `isGamepad=0`, plus `on_l2cap_data_packet: invalid cid: 0x0042, ignoring packet`. Zeros here mean *no
reports at all*, not a bad bit mapping — Bluepad32 picks the Xbox parser by **name match**
(`uni_hid_parser_xboxone_does_name_match`), and 4.1.0 is the newest core there is, so there is nothing to upgrade to.
This is the grain of truth in the old "Xbox One S needs fw 5.x" note.

**Trap that cost an hour: after changing the pad's mode you must wipe the bond.** Bluepad32 caches each bonded
address's name and vid/pid next to its keys, so a re-paired pad comes back with its **old identity and old parser** —
`Y`+`Home` still arrived as "XBox One" until the keys were cleared. `firmware/pad_test` has `#define WIPE_KEYS` for
exactly this: set it to 1, flash, re-pair, then set it back to 0 so the pad reconnects by itself. (Note the address
also shifts between modes: `98:B6:E7:…` in MFI, `98:B6:E9:…` in Switch.)

**Design note for the firmware: L2/R2 are digital in Switch mode.** A real Pro Controller's ZL/ZR are buttons, so
`brake()`/`throttle()` stay 0 — read **buttons bits 6 and 7** instead. Don't design an analog-trigger throttle.

`firmware/pad_test/` is the diagnostic (Bluepad32 core, **not** the standard one; no motors or servos driven). It
prints a line only when a value changes, plus a 1 Hz heartbeat carrying `hasData`/`everHadData`/`everMoved` — that
flag is what separates "no reports arriving" from "reports arriving but mis-parsed":
```
F:\Projects	henar-bin	oolsrduino-clirduino-cli.exe compile --fqbn esp32-bluepad32:esp32:esp32 -u -p COM5 firmware/pad_test
```
`firmware/bt_inquiry/` is the raw BR/EDR scanner; it found the pad at COD `0x000508` (major 0x05 Peripheral, minor
0x02 gamepad). COD decode: `major = (cod>>8)&0x1F`, `minor = (cod>>2)&0x3F`.

Bluepad32 bit layout (`uni_gamepad.h`): dpad UP/DOWN/RIGHT/LEFT = bits 0–3 · buttons A,B,X,Y,L1,R1,L2,R2,ThumbL,ThumbR
= bits 0–9 · misc SYSTEM,SELECT,START,CAPTURE = bits 0–3 · axes −512..511 · `brake()`/`throttle()` 0..1023.
`enableBLEService()` is for a phone app to configure Bluepad32 — it is **not** gamepad BLE scanning.

**`firmware/thenar_pad/` is the gamepad robot firmware** (Bluepad32 core; 30 Nov 2026). It drives the six PCA9685
joints from the calibration in NVS and the MDD10A from the same pad. `−` (SELECT) toggles ARM ↔ DRIVE; in ARM mode
left stick = J1 pan / J2 shoulder, right stick = J4 wrist flex / J3 elbow, d-pad ←→ = J5 roll; in DRIVE mode the left
stick is throttle/turn. L1/R1 are the gripper in **both** modes, d-pad ↑↓ picks precise/normal/fast, X = arm ON/limp,
B = STOP (latches until the sticks are seen centred), A = home to base. **Kept free for the rover: `Y`, `+`, `Home`,
ThumbL, ThumbR, L2, R2, and the right stick in DRIVE mode.** Wheels are **disabled until `drive on`** because the
MDD10A pins are still unconfirmed; `drvpins` sets them and refuses flash pins, input-only pins, and the arm's I2C
pins. `watch` prints the conditioned inputs and the commands they produce while driving nothing — use it to check the
mapping before anything is energised. Serial also has `show arm home stop speed pins wipe`.

**Smooth arm motion: command velocity, not a moving target.** The obvious design — move a target at the stick's rate
and let the S-curve chase it — puts two lags in series: `firmware/tests/test_smooth.cpp` measures **100 µs ≈ 9° of
standing lag** behind the stick, plus coasting after release. `tw::Smooth::stepVel(vcmd, dt, lo, hi)` takes the
velocity instead, so the S-curve shapes only the start and stop. Supporting pieces: per-joint limits (J2 shoulder
slowest — it fights gravity with the whole arm on it; J5 roll fastest), `tw::Stick` deadzone/expo/one-pole filtering so
the pad's ~4-count steps never reach a servo, and a **fixed** timestep (a `millis()` loop hands out 20-or-21 ms and
ripples the integrator). Run the tests with `firmware/tests/run_tests.ps1`'s compiler on `test_smooth.cpp`.

**The arm rocked at ~1 Hz after the stick was released (owner's video, 1 Dec 2026) — that was this code, fixed
2 Dec.** The first `stepVel()` stopped with `ades = (vcmd − vel)/dt` ("kill the speed error in one tick"); under a
jerk limit acceleration can't turn round that fast, so every stop overshot through zero speed and corrected back,
forever: a ±15 µs (~1.3°) swing at ~1.1 Hz, matching J1 in the video. The stop now aims for the acceleration from
which a jerk-limited ramp lands exactly: `a = √(2·j·|e|)`, judged one tick ahead. Lessons that each cost a round:
- **Test the stop in mid-air, through the real input path, judged on the 12-bit PCA count.** Every earlier check
  passed (limits held, end-stop arrival fine) because none looked at a release away from an end stop.
- **Acceleration bleeding to zero at the jerk limit contributes `a·t/2` to speed and `a·t²/3` to position**, not
  `a·t` and `a·t²/2`. The wrong form was in `step()` too and caused its old 3–8 µs overshoots; fixed, every position
  move now overshoots 0.000 µs.
- **The `alag` acceleration lag did nothing useful** (chatter at rest was zero with or without it) and delayed
  braking into end stops; it defaults to 0 now.
- **End stops: simulate, don't predict.** A speed cap alone, then a handover to `step()`, both let joints hit the stop
  at 115–380 µs/s, because two different laws disagreed about what was stoppable. Now each tick runs the speed law on
  a copy, runs the real stopping law forward to rest, and brakes instead if that ends past a limit — the same code
  checks and then executes the stop, so they can't disagree. Result over 288 release cases (6 joints × 3 presets ×
  4 hold times × 2 deflections × 2 start points): pulse never reverses, jerk ≤ 1.00× the limit, end stop reached at
  ≤ 1 % of max speed.
- `thenar_pad` now writes a PCA channel **only when its 12-bit count changes**, and `watch` prints `PULSE` lines for
  every change: with the arm ON and hands off the pad it must print nothing, which separates firmware motion from a
  servo hunting by itself. `show` lists pulse changes per joint. Also fixed: the pose was marked dirty every tick, so
  NVS was rewritten every 3 s forever while the arm sat still.

**On the Pi it would be simpler still** — `bluetoothctl` pairs the pad and the kernel exposes it at
`/dev/input/event*`, so `pi/` can read it with evdev, no Bluepad32 and no parser matching. `pi/` has no gamepad code
yet; `thenar_phone` has none either (it is the standard core, not Bluepad32).

## Repo map
| Path | Status | What |
|---|---|---|
| `pi/` | **active** | Raspberry Pi runtime `thenar_pi` (robot rules, server, camera, calibration record, brain channel, AP setup, systemd unit), 38 tests collected |
| `firmware/thenar_phone/` | **active** | phone control firmware for the ESP32-S3 (above) |
| `firmware/thenar_pad/` | **active** | gamepad control of the arm + rover (Bluepad32 core; velocity-mode smoothing, buttons spared for the rover) |
| `firmware/pad_test/`, `firmware/bt_inquiry/` | active | BT-Classic gamepad diagnostics (Bluepad32 live dump; raw inquiry with Class-of-Device decoding) |
| `firmware/tools/mon.py`, `mon2.py` | active | log COM5 without resetting the board / with a reset first |
| `docs/calibrator/` | **active** | Web Serial arm calibrator (two-reference method, safe ends, Save to robot) |
| `firmware/libraries/ThenarLink/` | active | shared headers: `tw_armcal.h` (NVS calibration record, CRC, validation), `tw_robot.h` (drive mixing constants, failsafe state machine), `tw_link.h`/`tw_sha256.h` (HMAC UDP link) |
| `firmware/arm_calibration/` | superseded | standalone calibration bridge (thenar_phone now speaks the same protocol) |
| `firmware/thenar_walker_bot/`, `thenar_walker_controller/`, `firmware/tests/` | dormant | original leader-arm + authenticated UDP design (classic ESP32 pins), host unit tests |
| `mobile/` | **stale** | Expo Android app; speaks the OLD HTTP `/c` protocol — won't work with the WebSocket firmware until ported |
| `docs/gamepad-tester/` | stale for driving | "Pad Check" controller tester + 3D rover sim; its robot link uses the old HTTP protocol |
| `cad/tools/` | active | `tub_v2.py` (mesh CAD + fit checks), `make_plates.py` (print plates), `engrave_logos.py`, `make_flat_tyres.py`, `make_kill_switch.py`, `design.py` (all dimensions); older SolidWorks COM scripts (`build_*.py`, `swlib.py`) built v1 |
| `cad/print/` | active | sliced plates for Bambu P1S (+ `creality/`), `PRINT.md` |
| `analysis/` | reference | arm FK, stow search (why the deck is low), drive sizing, gripper gap |
| `sim/` | reference | MuJoCo model + firmware-in-the-loop bridge, missions |
| `videos/thenar-assembly/` | done | HyperFrames assembly film (render in GitHub release v1) |
| `docs/` | mixed | BOM, ASSEMBLY, DESIGN, VERIFICATION, build book PDF; `WIRING_PI.md` is the Pi wiring; WIRING is out of date (classic ESP32 pins) |

## Owner's machine (Windows 11)
arduino-cli + cores `esp32:esp32` 3.3.10 (plus `esp32-bluepad32` 4.1.0, now in use for the gamepad) · JDK 17 in
`F:\Projects\thenar-bin\tools\jdk17` · Android SDK in `%LOCALAPPDATA%\Android\Sdk` · Python 3.13 with trimesh,
manifold3d, mujoco, pyserial, cryptography · SolidWorks 2026 (the owner keeps other projects open, e.g. THENAR_Hexapod —
never close or kill it; close only our own docs with `cad/tools/close_mine.py`) · browser: Brave (use Chrome/Edge for
Web Serial and gamepads).

## Working with this owner
- Wants fast, end-to-end results: build it, test it, flash it, push it, then report in plain words. Commit + push
  to `main` of the public repo is expected; GitHub releases for big files (videos).
- Short casual messages; often a screenshot. Answer the actual question first.
- Never show fake/demo motion where real input is expected. When asked for a local server, don't publish an artifact.
- Ask before opening a COM port only if nothing in the request implies flashing/testing; a Web Serial tab holding
  COM5 blocks uploads ("port busy") — ask them to Disconnect it.
- India: suggest parts sold locally (Robu, The Engineer Store, Kitsguru), prices in ₹.

## Hard-won lessons (details in docs/PLAYBOOK.md)
- Git Bash on this machine mangles backslashes in heredocs (`\n` becomes a real newline): write source files with the
  editor tool, not shell heredocs. Windows "Restrictions" policy blocks `.bat` launchers: give `python ...` commands.
- Flashing keeps NVS (calibration survives). Browser localStorage is per origin **including the port** — the
  calibrator state was once recovered from Brave's LevelDB (`localhost:8790`) when the owner thought it was lost.
- **"The S3 is BLE-only so classic-BT pads are impossible" was wrong for the board on COM5** — it is a classic ESP32
  and the EvoFox pairs fine (Gamepad section above). Run `esptool flash_id` before trusting a chip label.
- A clone pad's **mode** decides which driver you get, and one mode can be unusable: in MFI mode the EvoFox claims
  to be an Xbox pad and never streams; in Switch mode it just works. Change the mode before suspecting the code.
- After changing a pad's mode, **wipe the bonding keys** — Bluepad32 caches name/vid/pid with the keys and otherwise
  hands the pad back its old identity and old parser.
- A pad with a flat battery still advertises, bonds and streams all-zero reports, then drops the link. Zeros alone do
  not prove a mapping bug — charge it, then re-test. (Here they turned out *not* to be the battery.)
- The pad's 2.4 GHz **dongle can never reach the ESP32**: it is a USB device and the board has no USB host, only a
  CP210x serial chip. Don't chase it.
- A pad holds **one** link at a time. Bonded to the phone or laptop, it steals itself back — "forget" it there first.
- `BluetoothSerial` does **not** hang the classic ESP32: it prints its banner then goes quiet because `discover()`
  blocks for 10 s a round. That inquiry is what found the pad. Let a round finish before calling it dead.
- Text "seen from outside" a wall: check reading direction with a camera projection; logos shipped mirrored once.
- Bambu Studio CLI exit −64 = parts in the P1S front-left exclusion zone (keep x ≥ 20). Don't promise print times
  without slicing; more walls made a Creality print slower.
- Mesh CAD (trimesh + manifold) replaced SolidWorks for the tub because SolidWorks hung on text sketches; the
  SolidWorks model/assembly is still v1 and needs resyncing.

## Open items
0. **Base v3** (all 32 audit checks pass): confirm can Ø (27.7), shaft Ø (6.0), M3 thread depth, inner-tube wall (1.2) before printing;
   test rubber grip on a 15° board; redo the bottle test with the Tauren motor; re-check the arm (25 kg servos + Robonine
   gripper) against the deck battery tray and the 300 mm start height — the audit used the old MG996R arm model.
   Deck needs 4 new Ø3.4 holes + one Ø12 cable hole for the tray (positions in `base_v3.py`).
1. Bring up the Pi build on the robot: Raspberry Pi OS Bookworm, I2C on, `pwm-2chan` overlay, `i2cdetect` shows 40,
   calibrate all six new servos (never `seed-known` for the parallel gripper), wheels off the ground, then the phone. Confirm the Pi model and the camera.
2. Confirm the MDD10A pins and wheel directions on the real robot (wheels off the ground).
3. Confirm 180°/270° labels and supply/horn fit for all new servos; test J6 pinion and rack fit, guide test plate D6.0–D6.3, actual open stroke and gripping without crushing. The old J2/J4/J6 jitter was on MG996R clones.
4. Update `docs/WIRING.md`, and settle whether the robot is wired to a real S3 or to the classic ESP32 on COM5
   (GPIO 6-11 are unusable there, so the firmware's current pins cannot be right for that board).
5. Gamepad **works** and is wired into `firmware/thenar_pad` (above). Still untested on real servos: the arm has
   never been driven from the pad. **All six joints are calibrated and saved**, but J1–J4 were recorded with min/max
   at the absolute 500/2500 µs rails rather than mechanical safe ends (J5 527.6–2168.8 and J6 1411.2–2000 look
   measured) — holding a stick over will stall those four against their stops, so pull a margin in before driving.
6. Port `mobile/` (or delete it) and Pad Check's robot link to the WebSocket protocol, if still wanted.
7. Resync the SolidWorks model to tub v2; re-check arm vs kill switch clearance.
8. COM5 currently runs `firmware/thenar_pad` — reflash `thenar_phone` if the phone link is wanted instead.
9. **The board went silent after the thenar_pad flash of 30 Nov 2026**: the CP210x still enumerates on COM5 and the
   port opens, but the ESP32 answers nothing, not even `esptool flash_id` in bootloader mode ("No serial data
   received"). The bridge runs off USB 5 V while the chip runs off the board's 3V3, so that pattern points at the
   chip's power or EN, not at the firmware (which had just run for ~40 s with the pad connected). Check the kill
   switch, the 3V3/EN wiring and the servo supply before reflashing. **It happened again on 2 Dec**: the owner had
   run the arm on 1 Dec, and the next upload failed the same way. The oscillation fix (above) is committed but **not
   yet flashed**.
