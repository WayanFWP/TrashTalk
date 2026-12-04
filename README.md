# TrashTalk — Phase 1 (+1.5A web remote) + Phase 2 vision + Phase 3 shm/audio

Simplified interactive toy robot: detects a demo object (Phase 2), stops and
"mocks" it with a pre-recorded clip (PRDs in `prd/`). Phase 1 implements
behavior **entirely in simulation**: console FSM, no Python, no camera, no
audio. Phase 1.5A adds the optional web remote (QR pairing + phone control
page, toggle direction buttons + explicit CONNECT/DISCONNECT). Phase 2 adds
the standalone OpenCV detector (`python/vision_service.py`). Phase 3 wires
both sides together through `/dev/shm/trashtalk_v1`: the vision flag
(Milestone A) and audio clip playback via `python/audio_service.py`
(Milestone B).

Phase 4 (lid animation, no face) is specified but not implemented yet. Phase 5
(`--serial`) drives the real robot through the `TrashTalk_esp32/` firmware, with
the **closed-loop motor control (IMU heading hold, turn rate, stall/bump) running
here on the Pi**; see [Hardware](#hardware-phase-5-esp32).

## Build

Requires g++ (C++17) and, for the Python services, the project venv at
`.env/` (OpenCV + numpy; the audio service itself is stdlib-only):

```sh
g++ -std=c++17 -O2 -Wall -Wextra -pthread -Iinclude -o build/trashtalk \
    src/main.cpp src/robot_controller.cpp src/mock_hardware.cpp \
    src/web_server.cpp src/controller_session.cpp src/shared_memory.cpp \
    src/motion_control.cpp src/esp32_hardware.cpp src/motion_settings.cpp
g++ -std=c++17 -O2 -Wall -Wextra -pthread -Iinclude -o build/fsm_tests \
    tests/fsm_tests.cpp src/robot_controller.cpp src/mock_hardware.cpp
g++ -std=c++17 -O2 -Wall -Wextra -Iinclude -o build/motion_control_tests \
    tests/motion_control_tests.cpp src/motion_control.cpp src/robot_controller.cpp
```

(or `cmake -B build && cmake --build build`)

## Run

```sh
./build/trashtalk                   # Phase 1 interactive console (stdin events)
./build/trashtalk --web --port 8080 # Phase 1.5A web remote + FSM (same robot)
./build/trashtalk --shm             # Phase 3 integration over shared memory
./build/trashtalk --serial /dev/ttyACM0          # Phase 5 real robot (ESP32)
./build/trashtalk --serial /dev/ttyACM0 --web --shm   # full demo
./build/fsm_tests                   # P1-T01..T10 + P3 shuffle-bag/timeout tests
./build/motion_control_tests        # Phase 5 closed loop vs. a physics model
```

Commands: `connect` `disconnect` `forward/back/left/right/stop` `object 1|0`
`distance <cm>` `tts_done [<id>]` `tts_error [<id>]` `say <clip_id>` `status`
`quit`. A bare `tts_done` completes the active request; `tts_done 7` simulates
a stale one. `say` is the Phase 3 manual audio request (TELEOP only, does not
consume the shuffle bag).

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
  fails loudly without touching the manifest). `assets/clips/*.wav` are
  sine-beep placeholders until real recordings replace them.
- Backends: `aplay` (default; WAV via ALSA) or `mock` (sleeps
  `duration_ms` — speaker-free tests/CI). `--backend auto` falls back to
  mock when `aplay` is not installed.
- The demo speaker is a **USB speaker connected to the Raspberry Pi**. The
  audio service currently calls `aplay -q <file>` without an explicit device;
  a configurable `--device`/ALSA setting is specified in the Phase 3 PRD and
  still needs implementation so audio does not go to HDMI or the headphone
  jack. A USB speaker plus the ESP32 may need a powered hub to avoid brownout.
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

Speaker: USB speaker plugged into the Raspberry Pi (not the ESP32). Do not run
`robot_teleop.c` and `trashtalk --serial` on the same serial port.

### Motor control on the Pi (`--serial`)

The ESP32 firmware does **no** control: it streams telemetry (~20 Hz: DMP yaw,
gyro, linear accel, sonar, motor/servo state) and applies the duty it receives
in `CMD_MOTOR`. The control loop that used to live on the ESP32
(`program2_esp32_locomotion_imu`) now runs in `Esp32Hardware`
(`src/esp32_hardware.cpp`) + `MotionController` (`src/motion_control.cpp`):

```
FSM SetMotion(PATROL) -> MotionController.Step(telemetry)  [per telemetry frame]
                      -> CMD_MOTOR left/right (already-computed PWM) -> ESP32
ESP32 telemetry       -> sonar distance / bump / stall / link loss -> FSM events
```

| FSM motion | Pi controller | What is sent |
|---|---|---|
| `FORWARD` / `BACK` / `PATROL` | **Heading hold**: heading locked at start, PID on the DMP yaw error | `base ± correction`, per side |
| `LEFT` / `RIGHT` / `TURN` | **Turn rate**: feedforward + PI on gyro z, target 90°/s | `∓pivot`, `±pivot` |
| `STOP` | ramp to 0 (slew 900/s) | `CMD_STOP` (coast) |
| IMU flag off / sign fault | open loop, same PWM as the old firmware | `base`, per side |

All PWM shaping that the old ESP sketch did is on the Pi too: base speed per
motion (180 / 170 / 140), minimum-duty mapping (1..255 → 60..255), slew limit,
per-side trim. A `CMD_MOTOR`/`CMD_STOP` goes out on every telemetry frame and
at least every 100 ms; the firmware's 500 ms failsafe stays as the last resort
if the Pi program dies.

Back to the FSM (no FSM changes needed):

- **Sonar:** `distance <cm>` events on a change of ≥2 cm (max 10/s) or every 1 s.
- **Bump / stall:** motors are cut and the FSM receives `distance 0` for 1.5 s,
  so its own obstacle rule (STOP + TURN) does the escape, as before.
  A stalled *pivot* just stops.
- **Link lost** (no telemetry for 500 ms, USB unplug, ESP32 reset): STOP and
  `distance -1` (invalid → FSM safety STOP). The port is reopened every 1 s;
  telemetry resuming restores normal operation.
- **Lid:** `SetLid` → `CMD_SERVO` (closed 90°, open/speaking 160°, see
  `Esp32Config`; calibrate on the real lid). The angle is re-sent whenever the
  telemetry shows a different servo position (e.g. after an ESP32 reset).

**Bring-up (wheels lifted first).** Keep the robot still while the ESP32
calibrates after the port opens. Then `ctl status` while turning the robot
**left** by hand: `rate` must be positive and `heading` must increase. The
DMP yaw is clockwise-positive, so the default is `yaw_sign -1`, `gyro_sign 1`.
If heading and gyro disagree, the controller detects it (`sign_fault=1`),
falls back to open loop, and prints how to fix it (`ctl yaw_sign …`, `ctl reset`).

**Tuning file: `config/motion_control.json`** (same style as
`vision_settings.json`: `#` full-line and trailing `//` comments, flat keys).
It holds every gain, speed, threshold, IMU sign and the serial device; each
key has a comment explaining it. It is loaded at startup (`--motion-config
<file>` for another file) and **re-read while running with `ctl reload`**, so
the usual loop is: edit the JSON → `ctl reload` → drive → repeat. Missing keys
fall back to the built-in defaults. Typos (`unknown key`), wrong types and
out-of-range values print a `[CONFIG]` line and only that key is skipped. A
JSON syntax error (e.g. a missing comma) rejects the whole file with its line
number and keeps the current settings. `serial_device` only applies at
startup; `--serial <dev>` overrides it.

**Quick experiments from the console** (not saved; `ctl reload` replaces them
with the file values, so copy good values into the JSON):

| Command | Function |
|---|---|
| `ctl` / `ctl status` | controller + link status |
| `ctl cl 0\|1` | closed loop off/on (off = old open-loop PWM) |
| `ctl heading kp ki kd` | heading gains (default `4 1 0.25`; oscillating → lower kp / raise kd) |
| `ctl rate kp ki` | turn-rate gains (default `1 6`) |
| `ctl turn_dps N` | pivot speed target |
| `ctl speed D T P` | base PWM for drive / turn / patrol |
| `ctl trim L R` | per-side % (feedforward for a weak motor) |
| `ctl min_duty N` | duty where the gearmotors start to turn |
| `ctl stall 0\|1`, `ctl stall_dev X` | stall detection, threshold (accel std-dev while driving) |
| `ctl bump X` | bump deceleration threshold, m/s² |
| `ctl yaw_sign ±1`, `ctl gyro_sign ±1`, `ctl reset` | IMU sign fix, zero yaw + reset controller |
| `ctl reload [file]` | re-read `config/motion_control.json` (or the given file) |
| `ctl log file.csv` / `ctl log off` | CSV per telemetry frame (heading, rate, PWM, acc_dev, v, stall, dist) |

Tune the stall threshold once on the real floor: `ctl log run.csv`, drive straight
for a few seconds, then hold the robot against a wall; set `ctl stall_dev`
between the two `acc_dev` levels and write it as `stall_acc_dev` in the JSON.
If it stops by itself on a smooth floor, raise it or set `"stall_detect": false`.

**Notes / limits.**

- The loop runs at the telemetry rate (20 Hz, was 200 Hz on the ESP32). The
  simulation (`motion_control_tests`, 15 % weaker right motor, 10 ms command
  latency) holds 1.6° heading over 4 s (open loop drifted 51°) and 90°/s turns
  with a heavier bin. A hard wall is mostly caught as STALL rather than BUMP,
  because short deceleration spikes fall between 50 ms samples. For a faster
  loop, set `SEND_PERIOD_MS 20` (50 Hz) in `TrashTalk_esp32/src/main.cpp`.
  This side adapts automatically, since dt comes from the ESP32 timestamp.
- `include/esp32/protocol.h` and `include/esp32/serial_port.h` are copies of the
  firmware repository's files, and `include/velocity_estimator.h` is the Program 1
  estimator (plus a const `config()` accessor). Keep them in sync.
- These are simulation and fake-serial results, not a real robot. Re-check gains
  and thresholds on the floor.
