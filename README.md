# TrashTalk — Phase 1 (+1.5A web remote) + Phase 2 vision + Phase 3 shm/audio + Phase 4 lid + Phase 5 ESP32

Simplified interactive toy robot: detects a demo object (Phase 2), stops and
"mocks" it with a pre-recorded clip (PRDs in `prd/`). Phase 1 implements
behavior **entirely in simulation**: console FSM, no Python, no camera, no
audio. Phase 1.5A adds the optional web remote (QR pairing + phone control
page, toggle direction buttons + explicit CONNECT/DISCONNECT). Phase 2 adds
the standalone OpenCV detector (`python/vision_service.py`). Phase 3 wires
both sides together through `/dev/shm/trashtalk_v1`: the vision flag
(Milestone A) and audio clip playback via `python/audio_service.py`
(Milestone B). Phase 4 adds the lid-only expression (no face). Phase 5 adds
the `Esp32Hardware` serial bridge selected with `--serial`.

The working ESP32 firmware lives in `TrashTalk_esp32/`; see
[Hardware](#hardware-phase-5-esp32).

## Build

Requires g++ (C++17) and, for the Python services, the project venv at
`.env/` (OpenCV + numpy; the audio service itself is stdlib-only):

```sh
g++ -std=c++17 -O2 -Wall -Wextra -pthread -Iinclude -o build/trashtalk \
    src/main.cpp src/robot_controller.cpp src/mock_hardware.cpp \
    src/serial_hardware.cpp src/web_server.cpp src/controller_session.cpp \
    src/shared_memory.cpp src/robot_config.cpp src/motion_control.cpp
g++ -std=c++17 -O2 -Wall -Wextra -pthread -Iinclude -o build/fsm_tests \
    tests/fsm_tests.cpp src/robot_controller.cpp src/mock_hardware.cpp \
    src/serial_hardware.cpp src/controller_session.cpp src/shared_memory.cpp \
    src/robot_config.cpp src/motion_control.cpp
g++ -std=c++17 -O2 -Iinclude -o build/motion_control_tests \
    tests/motion_control_tests.cpp src/motion_control.cpp src/robot_controller.cpp
```

`build/motion_control_tests` runs the closed loop against a simulated robot (no
hardware needed). With CMake: `cmake -S . -B build && cmake --build build -j2`.

**Raspberry Pi** (4 cores, ~1 GB RAM): build on the Pi itself and never copy the
PC's binary over (`file build/trashtalk` must say `ARM aarch64`; an x86-64 file
dies with "Exec format error"). Do not use a bare `-j`, it can run the Pi out of
memory; use `-j2` or the g++ lines above. `build/` is not tracked in git.

## Run

```sh
./build/trashtalk                   # Phase 1 interactive console (stdin events)
./build/trashtalk --web --port 8080 # Phase 1.5A web remote + FSM (same robot)
./build/trashtalk --shm             # Phase 3 integration over shared memory
./build/trashtalk --shm --serial /dev/ttyUSB0  # real ESP32 + vision + audio
./build/trashtalk --config config/robot_settings.json  # explicit runtime config
./build/trashtalk --serial /dev/ttyUSB0 --calibrate    # servo/motor calibration
./build/fsm_tests                   # P1/P4 FSM + P3 shuffle-bag/timeout tests
```

`--serial <dev>` selects the ESP32 bridge and overrides `serial.device` from
the config; without it the mock hardware remains active. `--config <path>`
defaults to `config/robot_settings.json`; a missing default file falls back to
built-in defaults, but an explicitly named missing or malformed file is fatal.

## One-command demo

`tools/demo.sh` supervises the C++ FSM/web/shm owner plus the Python vision
and audio workers. It starts everything, keeps the robot idle/patrolling until
a phone connects, and stops every child on exit or Ctrl+C:

```sh
./tools/demo.sh                 # web + vision + audio; ESP32 on serial.device from the config
SERIAL=/dev/ttyUSB0 ./tools/demo.sh   # override the config device
./tools/demo.sh --mock --mock-audio --clip tests/vision_data/target_floor.mp4
./tools/demo.sh --no-web --no-vision --no-audio   # FSM + shm only
./tools/demo.sh --check         # print resolved commands without starting
```

Everything (device, speeds, lid angles, IMU, avoidance, mouth animation) comes from
`config/robot_settings.json`; `--serial` on the command line would override the
config device, so the launcher reads `serial.device` from it. Defaults: web on port 8080, camera input, preview off (headless-safe), and the
ESP32 bridge only when the serial device exists. `--help` lists `--clip`,
`--camera`, `--port`, `--serial`, `--config`, and the `--no-*`/`--mock`
switches. For a USB speaker, set `AUDIO_DEVICE=plughw:1,0 ./tools/demo.sh`.

The Python services remain separate processes; the launcher only supervises
them. The bare `./build/trashtalk` command still means the Phase 1 console.

## Calibration (`--calibrate`)

Tune the real robot without recompiling or running the autonomous FSM. The
mode keeps motors stopped except for explicit test pulses and accepts:

```text
show                     print current settings
set <key> <value>        update a validated setting (e.g. set lid_open_deg 75)
lid closed|open|<deg>    command the servo, clamped to the safe range
turn_test [ms]           timed turn pulse (default turn_duration_ms)
pulse <left> <right> <ms> timed motor pulse (-255..255, 50..3000 ms)
stop                     stop motors immediately
sonar | status           show link, distance, lid, and motor state
mouth [ms]               run the mouth-mimic lid animation (default 3000 ms)
imu                      live IMU readout (heading, yaw rate, accel, still/stall)
imu_zero                 zero yaw + re-learn IMU bias (robot must be still)
save [path]              persist settings (default config/robot_settings.json)
quit                     stop motors, close lid, exit
```

`config/robot_settings.json` is comment-tolerant JSON (`//` and `#`) covering
the controller, serial bridge, and lid calibration constants. `save` rewrites
the file atomically and drops comments.

Commands: `connect` `disconnect` `forward/back/left/right/stop` `object 1|0`
`distance <cm>` `tts_done [<id>]` `tts_error [<id>]` `say <clip_id>|recorded`
`status` `quit`. A bare `tts_done` completes the active request; `tts_done 7`
simulates a stale one. `say` is the manual audio request (TELEOP only):
`say <clip_id>` leaves the shuffle bag untouched, while `say recorded` draws
from the bag (returned if canceled).

Scripted demo:

```sh
printf '%s\n' 'object 1' 'tts_done' status quit | ./build/trashtalk
```

## States

`IDLE` (patrol/avoidance) ↔ `TELEOP` (manual, priority over autonomy),
`IDLE → MOCKING → COOLDOWN → IDLE`. Mock speech has configurable 12 s timeout,
cooldown is 5 s (steady clock), object trigger is latched and re-arms after a
confirmed absence. Simulated ultrasonic threshold: **25 cm** (20 cm minimum),
with patrol resuming only above **35 cm**. The avoidance turn is timer-driven,
not re-issued every update tick.

## Lid (Phase 4)

The face/LCD output is removed; the lid is the only expressive output.

- One servo on ESP32 GPIO32, driven through the `LidMode` hardware interface.
  The C++ FSM opens the lid when `MOCKING` starts and toggles CLOSED/OPEN every
  300 ms **only after** the audio worker reports `PLAYING` for the active
  request. Every exit (done/error/cancel/timeout/takeover) explicitly sends
  CLOSED.
- **Mouth mimic.** While audio is `PLAYING` (FSM `MOCKING` and manual `say`),
  the lid does not just flip open/closed: each "syllable" opens to a random
  amount and dips back, with a short closed pause every few syllables. Angles
  are percentages of the calibrated `lid_closed_deg`..`lid_open_deg` travel.
  It is a rhythm pattern, not synced to loudness. Test it without audio with
  `mouth 3000` in `--calibrate`. Set `mouth.enabled false` for the old
  `lid_toggle_ms` toggle.
- `lid_mode` in shm is `0` CLOSED / `1` OPEN. Offset 44 (the legacy `face_mode`)
  stays reserved and is always 0; the block version remains 1.
- Calibrate `serial.lid_closed_deg` (default 20), `serial.lid_open_deg`
  (default 80) and the safe range (default 0–120) in
  `config/robot_settings.json`. The firmware boot angle of 90° is corrected by
  the bridge on every link-up, even after a previous `OPEN` command.

## Web remote (Phase 1.5A)

- `--web` serves `web/` and the API: `POST /api/session|heartbeat|control|release`,
  `GET /api/status`. Pair token is random per startup; the QR helper is
  `tools/show_pair_qr.sh` (optional `qrencode`).
- Pair QR needs `qrencode` installed (`sudo pacman -S qrencode` on Arch,
  `sudo apt install qrencode` on Debian/Ubuntu); without it the helper prints
  the URLs only — every LAN interface is listed, use the address matching your
  demo Wi-Fi (e.g. the `ens33` router address, not `docker0`/`tailscale0`).
- Watchdogs on the FSM side: motion lease 350 ms (held direction must refresh),
  session lease 2000 ms (heartbeat or accepted input). Expiry → STOP, disconnect
  → IDLE. Single active controller; console yields while a web session owns the slot.
- Results: `tests/web_controller_tests.md`. BLE route (1.5B) is deferred.

## Vision (Phase 2)

Standalone detector; run it with the project venv at `.env/` (OpenCV + numpy):

```sh
.env/bin/python python/vision_service.py                    # camera + MJPEG preview
.env/bin/python python/vision_service.py --clip tests/vision_data/target_floor.mp4
.env/bin/python python/vision_service.py --emit-console --no-http | ./build/trashtalk
.env/bin/python python/vision_service.py --calibrate        # HSV/ROI tuning view
```

- Config: `config/vision_settings.json` (HSV bounds, floor ROI, contour area,
  debounce 3/5, preview flags). CLI flags override (`--clip`, `--camera`,
  `--calibrate`, `--emit-console`, `--no-preview`, `--no-http`, `--http-port`).
- Robust capture (P2-R14): a dedicated thread keeps the latest frame, drops
  truncated frames (flat-band integrity check), and auto-reopens the camera
  with backoff (2 s → 10 s) after a bad stretch. `camera_fps` caps the
  negotiated rate if the USB link needs it; `process_width`/`process_height`
  decouple processing size from capture size (Pi 3 budget, P2-R15).
- Browser preview: `http://<host>:8081/` is the **pipeline progression page** —
  three live panels Input → Process → Output (`/raw`, `/mask`, `/stream`) plus
  `GET /state` JSON. The **web remote embeds the raw stream** (`:8081/raw`) in a
  collapsible Vision panel with an `object_present` status line; it shows
  "Vision offline" when the detector isn't running.
- The console bridge prints the Phase 1 grammar (`object 0|1`); diagnostics go
  to stderr. Detection logic is sink-independent.
- Deterministic test clips: `.env/bin/python tools/make_test_clips.py` →
  `tests/vision_data/` (empty floor, target entry, 2-frame occlusion, removal,
  persistent target). Clip-test results so far: empty stays 0; entry latches 1
  after 3 frames; occlusion does not drop the level; removal re-arms after 5
  frames; persistent target triggers the FSM exactly once (timeout → COOLDOWN
  → IDLE, no re-trigger).

## Shared memory + audio (Phase 3)

Three independent processes share `/dev/shm/trashtalk_v1` (512 B, flock,
single-writer fields per `include/shared_contract.hpp` / `python/ipc.py`):

```sh
./build/trashtalk --shm                                    # FSM owner
.env/bin/python python/vision_service.py --shm             # detector flag
.env/bin/python python/audio_service.py                    # clip playback
```

- The C++ owner initializes the block (magic `0x4B4C5454`, version 1, fresh
  session nonce); Python services attach late and re-baseline on a nonce
  change instead of replaying old requests.
- FSM requests a clip: shuffle bag (no repeat before exhaustion, no
  back-to-back across reshuffle, cancel returns the clip, error/timeout
  consumes it, manual `say` never draws). Per-clip timeout is
  `duration_ms + 3 s`; missing audio worker just times out.
- Takeover to TELEOP publishes `audio_cancel_id`; the worker answers
  `status=4 canceled`; stale completions are ignored (request-ID check).
- A vision heartbeat silence of > 2 s reports `VISION_STALE` and treats
  detection as unavailable; a stale `object_present=1` never re-triggers.
- End-to-end checks: `python3 tests/ipc_smoke_test.py` (plays both worker
  roles over the real block).
- Clip manifest `config/clips.csv` (id,file,duration_ms) is loaded by both
  sides. Convert recordings: put mp3/mp4/m4a files in `assets/recordings/`
  and run `python3 tools/convert_audio.py` (needs ffmpeg; produces 16-bit
  PCM mono 44.1 kHz WAVs in `assets/clips/`, keeps stable ids on re-runs,
  fails loudly without touching the manifest). Every clip is normalised to
  -16 LUFS so quiet recordings are as loud as the rest (`--no-normalize` to
  skip). Clips already converted (WAV newer than the recording) are skipped;
  `--force` redoes them, e.g. to normalise old clips. `assets/clips/*.wav` are
  sine-beep placeholders until real recordings replace them.
- Backends: `aplay` (default; WAV via ALSA) or `mock` (sleeps
  `duration_ms` — speaker-free tests/CI). `--backend auto` falls back to
  mock when `aplay` is not installed. Use `--device plughw:1,0` (or the card
  from `aplay -l`) to target a specific ALSA output.
- The demo speaker is a **USB speaker connected to the Raspberry Pi**. Without
  `--device`, `aplay` uses the system default and may pick HDMI or the
  headphone jack. A USB speaker plus the ESP32 may need a powered hub to avoid
  brownout.
- Live interface view: `python3 tools/node_graph.py` → http://localhost:8082/
  (rqt_graph-style page: the three nodes with heartbeat-based liveness colors,
  arrows labeled with the live field values; read-only spectator).

## Hardware (Phase 5, ESP32)

The real robot uses the firmware in `TrashTalk_esp32/` (separate repository, not
built by this CMake/g++ project):

- ESP32 + L298N differential drive: `ENA=13, IN1=12, IN2=14, IN3=26, IN4=25,
  ENB=33`. Motor speed is −255…255; `0` means **coast**, not brake, and the
  firmware stops the motors after a 500 ms command timeout.
- One lid servo on GPIO32 (50 Hz, 500–2400 µs). The firmware starts at 90°;
  the Pi bridge must command the calibrated CLOSED angle once the link is up.
  The servo has no position feedback and no firmware failsafe.
- HC-SR04 mounted at the **centre of the front face**, plus an MPU6050 IMU.
- Pi ↔ ESP32 link: USB serial at 115200 baud using the binary `AA 55` frame,
  CRC16-CCITT, and ~20 Hz telemetry (distance, yaw, motor/servo state).

Robot envelope: **40 cm long × 20 cm wide × 22 cm high**. Use a **25 cm**
default obstacle threshold (20 cm minimum) and resume patrol above **35 cm**.
The single front sonar cannot see the sides or rear; the demo area must stay
controlled.

The Pi-side `Esp32Hardware` bridge is selected with `--serial <dev>`
(`MockHardware` remains the default when `--serial` is omitted). Do not run
`robot_teleop.c` and the C++ bridge on the same serial port. Speaker: USB
speaker plugged into the Raspberry Pi (not the ESP32).

Use `--serial <dev> --calibrate` to verify the link, tune lid angles, and
measure one timed turn on the real floor. `turn_test` uses
`turn_duration_ms`; `pulse` accepts signed duties so both motor directions can
be checked.

## IMU closed-loop motion (Phase 5)

With `--serial`, the Pi uses the MPU6050 yaw/gyro/accel from the ESP32's 20 Hz
telemetry to correct the motors. The ESP32 only applies the duty it receives.
Without `--serial` (mock hardware) none of this runs.

| FSM motion | Control | What it does |
|---|---|---|
| FORWARD, BACK, PATROL | heading hold | locks the heading at the start of the move; a PID trims left/right duty so the robot goes straight |
| LEFT, RIGHT, TURN | turn-rate PI | holds `turn_rate_dps` regardless of battery or load |
| STOP | none | motors cut immediately, no ramp |

**Safety.** A hard bump (deceleration > `bump_decel_mps2`) or a stall (duty on,
IMU says not moving for `stall_time_s`) cuts the motors and reports
"distance 0" to the FSM for `obstacle_hold_ms`, so the normal obstacle rule
(STOP then TURN) runs. A blocked pivot only stops. If the IMU flag is missing,
or the yaw and gyro signs disagree, the robot falls back to plain open-loop
duty and logs an `[IMU]` warning. Link loss still stops the motors.

### Bring-up (first time on the robot)

1. `./build/trashtalk --serial /dev/ttyUSB0 --calibrate`, wait for `link up`.
   Type `imu` repeatedly while moving the robot by hand: turning it left must
   raise `heading` and make `rate` positive; `still=1` when it rests.
2. **Zeroing.** Every time the ESP32 link comes up (and after an ESP32 reset)
   the Pi zeroes yaw and averages `imu_zero_ms` (1 s) of gyro/accel readings
   as the sensor bias, so **keep the robot still while it boots**. If it moves
   (or a drive command arrives) the zeroing is skipped and logged; run
   `imu_zero` once it rests. `imu_zero_ms 0` turns this off.
3. **Axes and signs.** `imu_fwd_axis` / `imu_fwd_sign` say which MPU6050 axis
   points to the robot front; `imu_yaw_axis` the one pointing up. Defaults:
   X forward, Z up. Wrong axes only break bump/stall detection.
4. **Yaw sign.** If FORWARD makes the robot spin, or the log shows
   `WARN DMP yaw and gyro disagree`, run `set yaw_sign 1` (default `-1`).
5. **Straight line.** Run FORWARD on the floor with `set closed_loop false`
   and note which way it pulls, then `set closed_loop true` and compare.
6. `save` when it behaves.

### Tuning

All keys live in the `motion` section of `config/robot_settings.json`. In
`--calibrate`, use `set <key> <value>` (bare or `motion.<key>`), `show` to list
them, `save` to keep them. Out-of-range values are rejected. Base speeds are
not here: they are `serial.drive_speed`, `turn_speed`, `patrol_speed`.

| Symptom | Change |
|---|---|
| wobbles left-right while driving | lower `heading_kp`, or raise `heading_kd` |
| steady pull to one side that never corrects | raise `heading_ki` |
| still pulls with `closed_loop false` | lower the stronger side with `trim_left` / `trim_right` (50..100 %) |
| turns too fast or slow | `turn_rate_dps`; raise `turn_speed` if it never reaches it |
| motors hum but do not move at low duty | set `min_duty` (duty where the wheels start; default 0 = off) |
| jerky start/stop | lower `slew_per_s` |
| false BUMP while cruising | raise `bump_decel_mps2` |
| false STALL while cruising | lower `stall_acc_dev` (it must sit between the accel noise while cruising and while pushing a wall) |
| no STALL when pushed against a wall | raise `stall_acc_dev`, or lower `stall_time_s` |
| want it off entirely | `set closed_loop false` (plain duty, IMU ignored) |

Other keys: `heading_corr_max` / `heading_i_max` (correction limits),
`rate_kp` / `rate_ki` / `rate_i_max` (turn PI), `stall_detect`,
`stall_pwm_frac`, and the `est_*` speed-estimator values (no wheel encoders, so
the model of duty to speed is only used for stall/bump; measure `est_v_max_mps`
on your floor). Gains apply at once; speed changes apply from the next motion command.

Heading hold lines up with where the robot faced when the move started, so it
corrects drift, not a wrong starting direction. Turns are rate-controlled, not
angle-controlled: the FSM still times them with `turn_duration_ms`.

### Mouth mimic keys (`mouth` section)

| Key | Default | Meaning |
|---|---|---|
| `enabled` | true | false = fixed OPEN/CLOSED toggle every `lid_toggle_ms` |
| `open_min_pct` / `open_max_pct` | 35 / 100 | each syllable opens to a random value in this range |
| `syllable_min_ms` / `syllable_max_ms` | 150 / 320 | length of one syllable (open + dip) |
| `pause_every` | 5 | closed breath after 1..N syllables |
| `pause_ms` | 250 | length of that breath |
| `max_pct_per_s` | 250 | lid speed limit, % of travel per second (0 = no limit); lower = smoother, less slamming |

Lid jitters or never reaches its angles: raise `syllable_min_ms` (the servo
needs about 100 ms per 60°). Opens too wide: lower `open_max_pct`. Looks too
robotic: widen the `open_*_pct` and `syllable_*_ms` ranges. Edit with
`set <key> <value>` in `--calibrate`, then `save`.

### Yaw rate source and obstacle turns

- `rate_from_yaw` (default true): the turn rate comes from the derivative of the
  DMP yaw. On this robot the telemetry gyro z read about 30x too small while the
  DMP yaw was right, so the gyro is not trusted for control. Set it false to use
  `gz * gyro_scale` once `gyro_scale` is measured (`imu` shows both).
- **Avoidance (IDLE only, TELEOP just blocks FORWARD):** STOP, then TURN
  `avoid_turn_deg` (135°) clockwise measured by the yaw (slows down near the end,
  then reports done), settle `avoid_settle_ms`, read the sonar. Clear (> 35 cm):
  patrol. Still blocked: back up `avoid_back_ms` (no rear sensor, keep it short)
  and turn again, up to `max_turn_attempts`, then wait for a clear reading.
  A patrolling robot keeps driving through the 25-35 cm band (the band only
  delays resuming a stopped robot); sonar readings during the turn do not
  interrupt it. Without IMU the turn is timed. If done never comes, `avoid_turn_timeout_ms`
  ends it. `turn_duration_ms` is only the mock/timed fallback.
- **Bench mode:** `serial.sonar_to_fsm false` (wheels lifted) hides sonar and
  bump/stall obstacles from the FSM: no patrol, no avoidance. It logs a warning
  at startup; set it back to true for the floor.

### Troubleshooting: no audio, lid only opens

Look for `[IPC] ERROR: clip manifest unusable` in the startup log. Without a
readable `config/clips.csv` the FSM never requests a clip, so nothing plays and
the mouth animation (which runs only while audio is `PLAYING`) never starts.
Quoted names with commas (as `tools/convert_audio.py` writes them) are
supported. If the manifest loads but it is still silent, try
`AUDIO_DEVICE=plughw:0,0 ./tools/demo.sh` (headphone jack) or `plughw:1,0` (HDMI);
`aplay -l` lists the cards.
