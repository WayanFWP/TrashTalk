# Product Requirements Document — TrashTalk (Master)

**Version:** 1.1 | **Scope:** Phases 1–4 (software) + Phase 5 (ESP32 hardware) | **Type:** College toy-robot prototype

## 1. Product overview

TrashTalk is a small mobile toy robot (**40 cm long × 20 cm wide × 22 cm high**) that patrols an area, notices a demo object on the floor, **stops**, plays a sarcastic pre-recorded clip through a USB speaker, and moves its lid—a single servo—like a talking mouth. The robot can also be switched into a manually controlled mode. It is intended as an entertaining, interactive demonstration—not a reliable commercial trash classifier, autonomous cleaner or advanced navigation platform.

The source proposal describes a more ambitious pipeline (OpenCV initial detection → approach object → Gemini/LMM rubbish verification → generated mocking text → TTS, face, lid and cooldown). The implementation **agreed during planning** is simpler: detect a suitable object in a controlled demo area and play **pre-recorded** mocking clips (no TTS synthesis, no Gemini). The **face/LCD display is removed from the agreed scope**; the lid servo is the only expressive output. These PRDs deliberately document the simplified implementation rather than silently claiming it meets the original Gemini-verification feature.

## 2. Product goals and boundaries

### Must deliver by the end of Phase 4 (software)

1. A C++17 program that owns all high-level robot states and transitions.
2. A responsive main loop that never waits synchronously for computer vision or speech to finish.
3. Separate Python services that exchange state with the C++ controller using Linux shared memory.
4. OpenCV detection of **selected, visually distinct demo objects** within a floor region, with debounce/latch handling to avoid repeated triggers.
5. A completed mocking sequence: **stop motors → play clip → animate lid → completion event → cooldown → return to idle**.
6. Console-simulated TELEOP mode with higher priority than an autonomous mocking sequence.
7. A full end-to-end **software-only** demo on a Linux development machine or Raspberry Pi, with hardware outputs mocked.

### Phase 5 — real hardware (ESP32)

Replace the mocked hardware backend with the existing ESP32 firmware in `TrashTalk_esp32/`:

- L298N differential-drive motors.
- One lid servo on GPIO32.
- HC-SR04 front sonar and MPU6050 IMU.
- Binary USB serial link from the Raspberry Pi at 115200 baud.

The C++ controller remains the single decision-maker; the serial bridge only translates its commands and telemetry.

### Explicitly out of scope through Phase 4

- Real ESP32 serial integration from the C++ controller (delivered in Phase 5); through Phase 4 hardware outputs are mocked.
- **Software/LCD face and facial animation: removed.** No `face_service.py`; the lid servo is the only expressive output.
- Production-grade obstacle avoidance; the single front sonar is simulated through Phase 4 and is not a 360° safety system.
- ROS/ROS 2, SLAM, navigation mapping, object tracking and path planning.
- Gemini/LMM verification, trash/non-trash classification, dynamic AI-generated insults.
- Speech synthesis (TTS): the robot's voice is a set of **pre-recorded clips** chosen by a C++ shuffle bag.
- Production-ready wireless teleoperation UI; console inputs simulate controller connection and movement.
- Guaranteed recognition of arbitrary rubbish or safety-critical collision avoidance.

## 3. System architecture

```text
                         Raspberry Pi / Linux
 ┌──────────────────────────────────────────────────────────────┐
 │                C++17 ROBOT CONTROLLER                        │
 │  FSM, events, controller priority, hardware abstraction      │
 └───────────────┬──────────────────────────────┬───────────────┘
                 │ mmap shared memory + flock   │ USB serial 115200
        ┌────────┴────────┐             ┌───────▼─────────────────┐
        │ Python OpenCV   │             │ ESP32 firmware          │
        │ floor ROI,      │             │ L298N motors            │
        │ debounce        │             │ lid servo (GPIO32)      │
        └─────────────────┘             │ HC-SR04 sonar           │
        ┌─────────────────┐             │ MPU6050 IMU             │
        │ Python audio    │             └─────────────────────────┘
        │ aplay → USB     │
        │ speaker on Pi   │
        └─────────────────┘
   Python services produce information and media only.
```

**Ownership rule:** C++ is the single authority for robot state, movement, servo requests and mode transitions. Python produces **information and media** (vision state, clip playback), not autonomous movement commands. The ESP32 executes motor/servo frames and reports telemetry; it must not invent autonomous motion. Shared memory is a communication mechanism, **not** an event queue by itself; software detects changes by comparing counters, status or latched values.

## 4. Primary behavior

### Autonomous / idle

```text
START → IDLE/patrol (mock through Phase 4, ESP32 in Phase 5)
       ├─ obstacle inside threshold → stop/turn (mock through Phase 4) → patrol
       ├─ stable object appears → MOCKING
       │     → stop movement
       │     → play next clip from the shuffle bag
       │     → lid animates during playback
       │     → clip completed / failed / timed out
       │     → lid closed
       │     → COOLDOWN (default 5 s)
       │     → IDLE
       └─ controller takes priority → TELEOP
```

### Manual / teleop

```text
Controller connects → safely stop autonomous output → TELEOP
TELEOP: user commands forward/back/left/right/stop; front-sonar safety may block forward motion.
Controller disconnects → stop → IDLE.
Manual speech request → audio service; does not hand control to autonomous detection.
```

**Priority order:** (1) safety stop, (2) manual controller takeover, (3) completion/cancel/timeout of an active speech request, (4) camera detection, (5) default patrol. No detection event may bypass a higher-priority transition.

## 5. FSM contract

| State | Meaning | Primary exit conditions |
|---|---|---|
| `IDLE` | Autonomous patrol / scan (includes simple obstacle avoidance) | Controller connects → `TELEOP`; debounced new object + eligible → `MOCKING` |
| `TELEOP` | Manual commands, safety checks | Controller disconnects → `IDLE` |
| `MOCKING` | Stationary; coordinated voice/lid | Clip completed/error/timeout → `COOLDOWN`; controller takeover → `TELEOP` |
| `COOLDOWN` | Suppress immediate repeat | Timer expired → `IDLE`; controller connects → `TELEOP` |

`MOCKING` must have a timeout; a missing Python callback must never trap the FSM indefinitely. A completed request is valid **only if its request ID matches the currently active one**. A persistent `object_present=true` must not cause multiple triggers; it can re-arm only after stable absence.

## 6. Technology decisions

| Layer | Decision | Rationale |
|---|---|---|
| Main program | C++17 / CMake | Developer preference and centralized FSM |
| Python runtime | Python 3 | Convenient OpenCV and audio integration; no face renderer |
| IPC | `/dev/shm/trashtalk_v1`, `mmap`, short `flock`-protected reads/writes | Minimal Linux-specific shared-memory contract |
| Vision | OpenCV HSV or controlled-scene segmentation | Low effort, sufficient for predictable demo conditions |
| Voice/audio | **Pre-recorded WAV clips** played by `audio_service.py` via `aplay` to a **USB speaker on the Raspberry Pi**; ALSA device configurable; mock backend sleeps the clip duration | No synthesis dependency, deterministic per-clip timeouts, lowest latency on the Pi |
| Lid / motion | ESP32: L298N differential drive + **one servo on GPIO32**; mocked hardware backend until Phase 5 | Matches the existing firmware and physical robot |
| Serial link | Binary protocol `AA 55` frame, CRC16-CCITT, USB CDC 115200; telemetry ≈20 Hz; motor keepalive ≤100 ms | Framed, checked and already implemented in `TrashTalk_esp32/` |
| Face | **Removed.** No face service, LCD or facial animation | Not part of the agreed build; lid is the only expression |

### 6.1 Physical envelope and turning clearance

| Item | Value |
|---|---|
| Body | 40 cm long (front–back) × 20 cm wide × 22 cm high |
| Front sonar | Centre of the front face, 10 cm from each side, mounted 10–12 cm above the floor |
| Farthest corner from body centre | `sqrt(20² + 10²)` = **22.4 cm** |
| Worst-case front corner when pivoting at the rear axle | `sqrt(40² + 10²)` = **41.2 cm** |

Rules:

- Stop at **25 cm** from the front sonar by default; **20 cm is the absolute minimum**.
- Resume patrol only above **35 cm** (hysteresis) to avoid stop–turn–stop oscillation.
- On an obstacle inside the threshold: STOP, wait ≈100 ms, turn 90° at low PWM for **600–800 ms**, STOP, measure again. Repeat at most 3 times, then wait.
- The turn is **timer-driven** in the C++ FSM (or hardware bridge); never re-issue a turn command every telemetry tick.
- A single front sonar cannot see the sides or rear. A 360° turn is not guaranteed safe; the demo area must be controlled.

## 7. Phase delivery map

| Phase | Objective | Concrete deliverable | Gate to continue |
|---|---|---|---|
| **1** | Make decisions correct | C++ console FSM and simulated event inputs | Mode changes, single mock, cooldown, safety simulation all pass |
| **1.5** | Add a phone remote | QR web controller over Wi-Fi, optional BLE | Session, takeover, leases and disconnect tests pass |
| **2** | Produce camera events | Standalone Python OpenCV detector with debounced `object_present` and output sinks (log / preview / `--emit-console` bridge) | Recorded-clip + camera tests pass; FSM triggers once via the console bridge |
| **3** | Connect independent processes | Shared-memory contract: Milestone A = detector flag via shm; Milestone B = `audio_service.py` playing `config/clips.csv` clips by `clip_id` | Nonblocking C++ loop; restart/stale-response and shuffle-bag cases pass |
| **4** | Make the lid expressive | C++ lid animation synchronized with clip playback; simulated servo output, integrated software demo | Lid toggles only while playing; FSM recovers from completion/failure |
| **5** | Use the real ESP32 hardware | Serial-backed hardware interface (`--serial`), motor/lid/sonar telemetry, keepalive and failsafe | Real motors, lid and sonar work from the C++ FSM; link loss stops the robot |

**Phase 1 addendum — shuffle bag:** clip selection lives in **C++** and is built on the Phase 1 codebase: pure logic, unit-testable from the console with a seeded RNG **before any audio exists** (no repeat until exhaustion, no back-to-back repeat across reshuffle, canceled clips return to the bag, error/timeout consumes, explicit IDs never consume).

## 8. Proposed code layout (end of Phase 4)

```text
trashtalk/
├── CMakeLists.txt
├── README.md
├── config/
│   ├── settings.example.json
│   └── clips.csv
├── include/
│   ├── robot_controller.hpp
│   ├── event.hpp
│   ├── hardware_iface.hpp
│   ├── shared_contract.hpp
│   └── serial_hardware.hpp      # Phase 5
├── src/
│   ├── main.cpp
│   ├── robot_controller.cpp
│   ├── mock_hardware.cpp
│   ├── shared_memory.cpp
│   └── serial_hardware.cpp      # Phase 5
├── python/
│   ├── ipc.py
│   ├── vision_service.py
│   └── audio_service.py
├── tests/
│   ├── fsm_tests.cpp
│   ├── ipc_smoke_test.py
│   └── demo_scenarios.md
└── docs/
    └── prd/
```

`TrashTalk_esp32/` is a separate firmware repository. Decide whether it becomes a submodule or whether `include/protocol.h` is copied with a recorded version before Phase 5.

No need to create empty future-phase files at the start: implement this layout incrementally.

## 9. End-to-end acceptance scenarios

| ID | Scenario | Expected result |
|---|---|---|
| E01 | Boot with no controller | Enters IDLE, mock patrol active |
| E02 | Controller connects | Enters TELEOP; autonomous mocking does not trigger |
| E03 | Stable demo object in IDLE | Exactly one mocking request; motor output STOP |
| E04 | Object persists throughout speech and cooldown | No repeated mocking |
| E05 | Clip playback completes | Lid closed, cooldown, then IDLE |
| E06 | Audio service crashes or never responds | Per-clip timeout resets lid animation and allows recovery |
| E07 | Controller connects during mocking | Current speech is canceled/invalidated; TELEOP gets control |
| E08 | Stale old audio completion arrives | Ignored; must not change current FSM state |
| E09 | Python camera process stops | C++ keeps running; no new detection event from stale data |
| E10 | Front sonar distance falls below 25 cm | Motion STOP before turn or disallowed forward command; patrol resumes only above 35 cm |
| E11 | Serial link lost or ESP32 resets (Phase 5) | C++ reports link loss and STOP; ESP32 failsafe stops motors within 500 ms; both recover without a C++ crash |
| E12 | Sonar reading stale or invalid (Phase 5) | Detection treated as unavailable; forward motion is not authorized |
| E13 | Obstacle at 25 cm during IDLE | Stop, one timed 90° turn, no continuous TURN stream; retry only when clear |
| E14 | USB speaker unplugged during playback | `audio_status=ERROR`; FSM leaves MOCKING through the error/timeout path and recovers |

## 10. Nonfunctional requirements

- **Responsiveness (development target):** C++ `update()` runs approximately every 50 ms, with no synchronous calls to OpenCV or speech playback. This is a *software target*, not a hard real-time guarantee.
- **Durability:** All Python workers may start late, exit and restart without forcing a C++ crash. The serial bridge must also survive ESP32 resets and USB reconnects.
- **Observability:** Every state transition and important event is logged with timestamp and request ID where applicable.
- **Demo safety:** At transitions to MOCKING or TELEOP and when sensor readings are invalid, publish a STOP command. Through Phase 4 this goes to the mock motor interface. In Phase 5 the serial bridge sends a real STOP, keeps the motor keepalive at **≤100 ms**, and relies on the ESP32 **500 ms failsafe**; `0` means coast, not brake.
- **Servo safety:** One servo, **no position feedback and no firmware failsafe**. C++ tracks the last commanded angle; every exit from MOCKING or TELEOP speech explicitly sends CLOSED. The firmware start angle is 90°, so the bridge must command the calibrated CLOSED angle once the link is ready (or the firmware start angle must be changed).
- **Power budget:** The USB speaker and ESP32 may share the Pi's USB power. Use a powered hub or a separate supply if brownout appears, especially on a Pi 3B (1 GB).
- **Configuration:** Timeout, cooldown, debounce thresholds, demo object color, audio device, lid angles and obstacle thresholds are configurable constants or settings.
- **Sensor limitation:** One forward-facing sonar provides no side/rear protection; obstacle avoidance is demo-grade only.

## 11. Dependencies and source alignment

This PRD follows Sections C and D of `ETS_5023231064_TrashTalk.pdf` for dual operating modes, the Pi/controller split, ultrasonic avoidance, audible teasing, lid actuation and cooldown. The predefined-phrase / no-LMM version, the removal of the face/LCD output, the ESP32 (rather than STM32) hardware backend and the five-phase implementation plan are subsequent developer decisions. This distinction should be stated during project demonstrations and reporting.

The ESP32 implementation lives in `TrashTalk_esp32/` and already provides motors, the lid servo, sonar, IMU, binary framing, CRC and a 500 ms motor failsafe. The Raspberry Pi serial bridge is the remaining Phase 5 work.
