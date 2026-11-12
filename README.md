# TrashTalk — Phase 1 (+1.5A web remote) + Phase 2 vision

Simplified interactive toy robot: detects a demo object (Phase 2), stops and
"mocks" it with a predefined phrase (PRDs in `prd/`). Phase 1 implements
behavior **entirely in simulation**: console FSM, no Python, no camera, no audio.
Phase 1.5A adds the optional web remote (QR pairing + phone control page,
toggle direction buttons + explicit CONNECT/DISCONNECT). Phase 2 adds the
standalone OpenCV detector (`python/vision_service.py`).

## Build

Requires only g++ (CMake optional, see `CMakeLists.txt`):

```sh
g++ -std=c++17 -O2 -Wall -Wextra -pthread -Iinclude -o build/trashtalk \
    src/main.cpp src/robot_controller.cpp src/mock_hardware.cpp \
    src/web_server.cpp src/controller_session.cpp
g++ -std=c++17 -O2 -Wall -Wextra -pthread -Iinclude -o build/fsm_tests \
    tests/fsm_tests.cpp src/robot_controller.cpp src/mock_hardware.cpp
```

## Run

```sh
./build/trashtalk                   # Phase 1 interactive console (stdin events)
./build/trashtalk --web --port 8080 # Phase 1.5A web remote + FSM (same robot)
./build/fsm_tests                   # P1-T01..T10 acceptance tests
```

Commands: `connect` `disconnect` `forward/back/left/right/stop` `object 1|0`
`distance <cm>` `tts_done [<id>]` `tts_error [<id>]` `status` `quit`.
A bare `tts_done` completes the active request; `tts_done 7` simulates a stale one.

Scripted demo:

```sh
printf '%s\n' 'object 1' 'tts_done' status quit | ./build/trashtalk
```

## States

`IDLE` (patrol/avoidance) ↔ `TELEOP` (manual, priority over autonomy),
`IDLE → MOCKING → COOLDOWN → IDLE`. Mock speech has configurable 12 s timeout,
cooldown is 5 s (steady clock), object trigger is latched and re-arms after a
confirmed absence. Simulated ultrasonic threshold: 15 cm.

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
  to stderr. Detection logic is sink-independent; shared memory arrives in Phase 3.
- Deterministic test clips: `.env/bin/python tools/make_test_clips.py` →
  `tests/vision_data/` (empty floor, target entry, 2-frame occlusion, removal,
  persistent target). Clip-test results so far: empty stays 0; entry latches 1
  after 3 frames; occlusion does not drop the level; removal re-arms after 5
  frames; persistent target triggers the FSM exactly once (timeout → COOLDOWN
  → IDLE, no re-trigger).
