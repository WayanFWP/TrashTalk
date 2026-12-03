# TrashTalk — Complete PRD (Phases 1–4 + Phase 5)

_Combined copy. The individual phase files are the editable sources._


---

<!-- MASTER PRD -->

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

---

<!-- PHASE 1 -->

# Phase 1 PRD — C++ Core Finite State Machine

**Phase goal:** Make the robot's behavior work predictably **without Python, hardware, OpenCV, or actual audio**.

**Prerequisites:** C++17 compiler, CMake or a simple `g++` command.  
**Phase output:** A console C++ program that handles input events and prints robot state/actions.

## 1. User story

> As the demonstrator, I want TrashTalk to enter autonomous mode on startup, switch into manual mode on request, perform a single mocking event when an object appears, and resume patrol after a cooldown, so I can verify the robot's behavior before touching hardware.

## 2. In-scope behavior

- Start in `IDLE` and simulate patrol.
- Accept commands from standard input or a scripted test file.
- Respond to controller connect/disconnect by switching `IDLE` ↔ `TELEOP` with movement stopped during transitions.
- Accept `object 1` / `object 0` to simulate a debounced camera **level** (not one pulse per frame).
- Trigger mocking **once** when a newly armed object first becomes present during `IDLE`.
- Immediately command mock motors to STOP on entering `MOCKING`.
- Print mock actions for speech and lid; no actual parallel Python execution yet. The robot has no face display.
- Accept `tts_done` and `tts_error` simulated events (legacy names for clip-playback completion/failure). Both must lead to cleanup and `COOLDOWN`.
- Use a steady-clock-based cooldown (default 5 seconds) before resuming `IDLE`.
- Model a speech/clip timeout (default 12 seconds) so an event that never completes cannot trap the FSM.
- Simulate front ultrasonic readings and a simple avoidance rule; no geometry-aware navigation.

## 3. Required states

```cpp
enum class RobotState {
    IDLE,
    TELEOP,
    MOCKING,
    COOLDOWN
};
```

`IDLE` includes the simple 'patrolling / avoidance' actions. Do **not** add elaborate navigation states or ROS nodes in this phase.

## 4. Input and output contract

### Console input commands

| Input | Meaning |
|---|---|
| `connect` | Simulated manual controller connects |
| `disconnect` | Controller disconnects |
| `forward`, `back`, `left`, `right`, `stop` | Manual motion request in TELEOP |
| `object 1`, `object 0` | Stable object level observed / absent |
| `distance <cm>` | Simulated front ultrasonic measurement |
| `tts_done` | Current simulated speech/clip completes |
| `tts_error` | Current simulated speech/clip fails |
| `status` | Print state, latch, cooldown, speech ID and current motor command |
| `quit` | Stop motors and exit |

### Output

Log lines resemble:

```text
[STATE] IDLE
[EVENT] object_present=1
[STATE] IDLE -> MOCKING
[MOTOR] STOP
[AUDIO] request=1 mock clip requested
[LID] SPEAKING (mock)
[EVENT] tts_done request=1
[LID] CLOSED
[STATE] MOCKING -> COOLDOWN
[STATE] COOLDOWN -> IDLE
[MOTOR] PATROL (mock)
```

## 5. Behavioral rules

| ID | Requirement |
|---|---|
| P1-R01 | The FSM is owned by a `RobotController` object; all state transitions pass through `transitionTo()` or an equivalent single transition point. |
| P1-R02 | `update()` checks inputs/timers and returns quickly; no `sleep()` to simulate speech or cooldown inside the FSM. |
| P1-R03 | In `IDLE`, a **new** valid object appearance enters `MOCKING`; a continually present object must not trigger a second request. |
| P1-R04 | The object event is latched. It is re-armed only after the object is marked absent; Phase 3 will introduce multi-frame absence debounce. |
| P1-R05 | `MOCKING` always issues STOP before simulated speech and lid actions. |
| P1-R06 | `tts_done`, `tts_error`, or speech timeout must close the lid and enter `COOLDOWN`. |
| P1-R07 | Controller connection has priority over autonomous behavior; taking control during mocking cancels/invalidates the in-flight request and enters `TELEOP`. |
| P1-R08 | Controller disconnect immediately issues STOP and returns to `IDLE`. |
| P1-R09 | In TELEOP, a simulated obstacle closer than the configurable front threshold (default **25 cm**; 20 cm minimum) blocks `forward`. Other controls are demo-only; the front sensor is at the front face centre and does not protect the sides or rear. |
| P1-R10 | In IDLE, an obstacle inside the threshold commands STOP, waits ≈100 ms, turns 90° at low PWM for 600–800 ms, then retries patrol only after the distance clears **35 cm** (hysteresis). At most 3 turn attempts, then wait. |
| P1-R11 | Mock speaking commands carry a monotonically increasing `request_id`; a late completion for an older request is ignored. |
| P1-R12 | The FSM can be driven entirely from pre-recorded CLI event sequences for repeatable tests. |
| P1-R13 | The avoidance turn is timer-driven. Do not re-issue a `TURN` command every 20 Hz update tick; one turn attempt runs for its configured duration or until stopped. |

## 6. Event and priority design

Inputs are processed in this order each `update()`:

1. Stop/avoid if simulated sensor reports immediate danger.
2. Apply controller connect/disconnect changes (higher priority than object detection).
3. Process completion, cancel or timeout of current mocked speech.
4. If in IDLE and eligible, consume **one** new object event.
5. Otherwise continue current state behavior.

**Suggested C++ responsibility split (not a mandated implementation):** `RobotController` owns FSM, `MockHardware` records motor/lid outputs, `InputAdapter` turns terminal lines into events, and `main` periodically calls `update()`.

## 7. State-transition table

| Current | Event / condition | Next | Required actions |
|---|---|---|---|
| START | Boot | IDLE | Reset outputs, print status |
| IDLE | New armed object present + no controller + cooldown inactive | MOCKING | STOP motor, latch object, issue mock speech request |
| IDLE | Connect | TELEOP | STOP then accept manual commands |
| TELEOP | Disconnect | IDLE | STOP, clear last manual motion |
| MOCKING | Speech done/error/timeout | COOLDOWN | Close lid, record cooldown start |
| MOCKING | Connect | TELEOP | Cancel current mock, STOP, close lid, ignore late result |
| COOLDOWN | Cooldown elapsed, no controller | IDLE | Resume patrol if safe |
| COOLDOWN | Connect | TELEOP | STOP, cancel autonomous countdown decision |

No `MOCKING -> MOCKING` transition while the object remains present.

## 8. Acceptance tests (mandatory)

- **P1-T01:** `status` at boot shows `IDLE`.
- **P1-T02:** `connect`, `forward`, `disconnect` causes `IDLE → TELEOP → IDLE`; `disconnect` issues STOP.
- **P1-T03:** `object 1` once causes exactly one `MOCKING` request.
- **P1-T04:** Sending `object 1` ten more times during and after the mock does **not** cause a second mock.
- **P1-T05:** `tts_done` transitions to `COOLDOWN`; the timer eventually restores `IDLE`.
- **P1-T06:** `tts_error` or 12-second timeout also restores a usable state.
- **P1-T07:** Controller connects during `MOCKING`; later old `tts_done` does not force COOLDOWN or leave TELEOP.
- **P1-T08:** With `distance 5`, `forward` is rejected in TELEOP (using a configured threshold greater than 5 cm).
- **P1-T09:** While object still present in TELEOP, no autonomous mocking occurs.
- **P1-T10:** After `object 0`, then `object 1` following cooldown, one new mock is allowed.
- **P1-T11:** With `distance 24`, `forward` is rejected in TELEOP; with `distance 26`, it is allowed (default threshold 25 cm).
- **P1-T12:** In IDLE, `distance 20` produces one timed turn, not a continuous `TURN` every update; patrol resumes only after `distance 36` or more.

## 9. Definition of done

- All P1 acceptance tests pass in a terminal.
- No outside services or hardware required.
- Code builds with C++17, prints understandable state/event logs and exits cleanly.
- The developer can demonstrate the complete **logical** lifecycle from the command line.

## 10. Deferred to later phases

Phase 2 supplies stable camera object levels through a standalone detector (first via a throwaway `--emit-console` console bridge, later via shared memory in Phase 3). Phase 3 replaces mock response events with shared-memory acknowledgments and plays pre-recorded clips by `clip_id`. Phase 4 supplies lid animation with a simulated servo output. Real movement, the lid servo and sonar belong to Phase 5, implemented by the ESP32 over USB serial. No face/LCD output is part of the plan.

## 11. Addendum — clip shuffle bag (C++, built on this phase's codebase)

Mock "speech" selection is a **shuffle bag living in C++**, added to the Phase 1 codebase. The logic is pure and unit-testable from the console with a seeded RNG **before any audio exists**:

- The bag holds unplayed clip IDs. Drawing pops a random ID; the bag reshuffles when exhausted.
- **No repeat until every clip has played**, and **no back-to-back repeat** across the reshuffle boundary (the last clip of a cycle is never the first of the next).
- **Canceled** requests return their clip to the bag — a takeover mid-clip must not burn a clip nobody heard.
- **Error or timeout consumes** the clip, so a broken file cannot loop forever.
- An **explicitly requested ID** never touches the bag.

Console hooks (Phase 1 testing grammar):

| Input | Meaning |
|---|---|
| `bag seed <n>` | Seed the RNG for repeatable tests |
| `bag next` | Draw the next clip ID and print it |
| `bag cancel <id>` | Simulate takeover: return the clip to the bag |
| `bag fail <id>` | Simulate error/timeout: consume the clip |
| `bag status` | Print remaining and already-played IDs |

Acceptance checks (extend `tests/fsm_tests.cpp`):

- Seeded run through full exhaustion: no ID repeats before the bag empties; the first ID of the new cycle differs from the last of the old cycle.
- After `bag cancel`, the canceled ID is playable again before exhaustion.
- After `bag fail`, the ID does not reappear until after a reshuffle.

---

<!-- PHASE 1.5 -->

# Phase 1.5 PRD — Web Remote Controller, QR Pairing & Optional Bluetooth

**Project:** TrashTalk — interactive trash-talking toy robot  
**Version:** 1.0 (30 October 2026)  
**Position:** **Phase 1 → Phase 1.5 → Phase 2**  
**Primary language:** C++17 (robot FSM and local web service), HTML/CSS/vanilla JavaScript (phone UI)  
**Status:** Implementation specification; no controller application or physical robot is assumed to exist yet.  
**Output:** A phone can open the remote-controller page by scanning a QR code, claim an active control session, drive a **simulated** robot and disconnect safely. A Bluetooth alternative is described as a separate, optional sub-milestone.

## 1. Problem statement

Phase 1 uses typed commands such as `connect`, `forward` and `disconnect` to simulate a controller. The real TrashTalk demonstration needs a **web controller on a phone**, so a person can drive the toy without using a laptop terminal.

The intended behavior is: **when an authenticated web or Bluetooth controller session becomes active, the C++ FSM receives `CONTROLLER_CONNECTED` and enters `TELEOP`; after disconnect or timeout, it stops movement and returns to `IDLE`.** The web interface must not be allowed to bypass the central FSM.

### Important terminology

- **QR code:** A way to **discover/open a URL**, not a wireless communication transport. In this project, it opens the local web controller over **Wi-Fi/LAN**.
- **Wi-Fi/LAN:** Carries browser ↔ Raspberry Pi HTTP requests (or a future WebSocket transport).
- **Bluetooth/BLE:** A separate wireless transport; a Bluetooth device appearing in phone settings does **not** prove an active TrashTalk controller session.
- **Connected flag:** A C++-owned logical state determined by an accepted controller handshake **and a recent heartbeat**; it is not set merely because the QR was scanned or the phone paired at the OS level.

## 2. Outcomes and scope

### Phase 1.5A — required: QR → web controller over Wi-Fi

1. Run a small local **C++ HTTP server** alongside the existing Phase 1 FSM.
2. Serve a mobile-friendly controller page from the Raspberry Pi (or a Linux laptop during development).
3. Show a QR code containing the controller URL plus a temporary pairing code.
4. After the page loads, authenticate a session and publish `CONTROLLER_CONNECTED` to the C++ event queue.
5. Send directional input (`FORWARD`, `BACKWARD`, `LEFT`, `RIGHT`, `STOP`) from **toggle** direction buttons.
6. Periodically send a heartbeat, show connection/state on the page, and release control on user request.
7. Stop on button release, lost control messages, closed page, expired session or disconnected network.
8. Preserve the Phase 1 mock-motor and mock-ultrasonic behavior; nothing moves physically yet.
9. Make the Phase 1 terminal controller an alternative **test adapter**, not a second simultaneously active driver.

### Phase 1.5B — optional: Bluetooth controller transport

Provide the **same controller-session and event interface** through BLE **only if** the chosen phone/browser can actually use it. This is **not** a prerequisite to Phase 2; Phase 1.5A is sufficient to build and test the robot's web remote. If BLE is implemented now, its own tests must pass; otherwise record it as deferred, not delivered.

### Explicitly out of scope

- Real ESP32 motor/servo/sonar integration (Phase 5), camera, detection, real audio or Gemini API.
- ROS, cloud server, accounts/database, login pages, phone app, public Internet exposure.
- Joystick physics, streaming video, multiuser control, internet-wide remote access.
- Assuming that any QR scan or generic Bluetooth pairing gives safe motor-control authority.

## 3. Core user stories

**US-01 — Pair by QR.** As a demonstrator, I scan a QR code shown by TrashTalk, open a local webpage, see a *Connected* badge only after successful session establishment, and can drive its mock controls.

**US-02 — Manual control.** As a user, I tap a direction button once to start repeated movement commands, and tap it again (or tap STOP or another direction) to make the robot stop, rather than continue indefinitely.

**US-03 — Mode priority.** As the robot, I switch from `IDLE`, `MOCKING` or `COOLDOWN` to `TELEOP` when a valid controller takes control, stopping autonomous output and invalidating any mock audio request.

**US-04 — Session loss.** As the robot, I issue `STOP` and return to `IDLE` when the controller disconnects or heartbeat expires. A lost button-command stream stops motion **before** the longer session timeout expires.

**US-05 — Single controller.** As the demonstrator, I know which phone owns control; a second phone cannot issue competing directions without the first releasing or timing out.

## 4. Architecture (fits Phases 1 and 2)

```text
             PHONE (same Wi-Fi / robot hotspot)
      QR scan → local controller webpage
      HTML / CSS / JS: buttons, status, heartbeat
                         |
                 HTTP request/response
                         |
           RASPBERRY PI / LINUX, C++17
    +-----------------------------------------+
    | Minimal HTTP server (background thread) |
    | - static UI + pairing                   |
    | - session + heartbeat validation        |
    | - enqueue validated control events      |
    +-------------------+---------------------+
                        | thread-safe event queue
    +-------------------v---------------------+
    | EXISTING PHASE 1 RobotController        |
    | - single owner of FSM                   |
    | - IDLE / TELEOP / MOCKING / COOLDOWN    |
    | - simulated motor + safety outputs      |
    +-------------------+---------------------+
                        | phase 2 onward
              /dev/shm/trashtalk_v1
                 Python vision / audio

   Optional 1.5B: BLE adapter -----+ to the SAME event queue
```

**Single-writer rule:** HTTP/BLE handlers **never directly call motor functions or mutate `RobotController::state`**. They validate requests and enqueue events. The existing main C++ loop consumes those events and remains the single decision-maker.

**Recommended small library:** `cpp-httplib` for the C++ HTTP server. Plain HTTP + JavaScript `fetch()` polling is enough for a toy and avoids a WebSocket framework. The page is hosted by the same server as the API, so no CORS setup is needed. A WebSocket implementation is an optional later improvement, **not** required for this phase.

## 5. Device and network setup

1. Run the C++ controller/server on the development laptop first; move to Raspberry Pi when ready.
2. Phone and host must be on the **same reachable Wi-Fi network**, or the Pi can create a local hotspot. Scanning a URL cannot create Wi-Fi connectivity by itself.
3. Bind the server to the appropriate LAN interface (e.g. `0.0.0.0:8080` for a trusted local test), not just `127.0.0.1`. Use a reachable host LAN IP in the QR URL; `raspberrypi.local` may be offered as a convenience but must not be assumed to resolve on every phone.
4. Generate a random, short-lived `pair_token` on startup. Example QR content (illustrative only):

   `http://192.168.1.42:8080/?pair=<generated-token>`

5. Render the QR on the laptop/Pi screen or display it in the terminal using a QR generator such as `qrencode`. QR generation may be implemented with a small helper; it must not become a dependency of the main FSM.
6. Open the URL using the phone's usual camera/QR scanner. The browser downloads the web UI; no permission to access the phone camera is needed **inside** the webpage.
7. For a local classroom demo, keep it on a trusted LAN; **do not port-forward this control endpoint onto the public Internet**. On shared/untrusted networks, move to HTTPS before treating the connection as secure.

## 6. Controller UI requirements

### Minimum mobile layout

```text
+------------------------------------+
|         TRASHTALK REMOTE           |
| Connection: CONNECTED / OFFLINE    |
| Robot mode: TELEOP / IDLE          |
|                                    |
|                 [ UP ]             |
|           [LEFT] [STOP] [RIGHT]    |
|                [DOWN]              |
|                                    |
|   [ CONNECT ] / [ DISCONNECT ]     |
|  Message/status: Robot stopped     |
+------------------------------------+
```

- Responsive touch targets large enough for a phone; no frontend framework necessary.
- **Direction buttons are toggles, not hold-to-move** (revised after first use): the first tap starts the direction (e.g. `FORWARD`), and it continues until the user taps the **same active direction again**, taps **STOP**, or taps a different direction (last tap wins; the previous direction is stopped automatically). Keyboard arrow keys or WASD may be added for laptop testing.
- While a toggle direction is active, the client still repeats the command every **100 ms** (adjustable target) to feed the server-side **motion lease** — the lease semantics are unchanged; only the start/stop trigger changes. A direction with no refresh is stopped by the lease exactly as before.
- **Connection is an explicit toggle** (revised after first use): the page shows **CONNECT** when disconnected and **DISCONNECT** when connected. Tapping CONNECT claims a session; tapping DISCONNECT releases it. After an explicit DISCONNECT, the client must **not** auto-reclaim while the page stays open — reconnection happens only via CONNECT.
  - **Known defect to fix:** the current `web/controller.js` status poll auto-re-claims whenever `!sessionId && pairToken` is true, so the controller silently reconnects after Release ("won't disconnect"). The auto-claim-on-open behavior is removed in favor of the explicit toggle.
- Send a session heartbeat every **500 ms** while connected, even if no button is pressed.
- Poll `/api/status` roughly every **500 ms** and show the current C++ state plus a visible connection indicator.
- On `visibilitychange`, `blur`, or page shutdown, attempt `STOP` and/or release. **The server watchdog is still required**, because browsers cannot guarantee delivery of a final message when a page closes.
- **Vision panel (Phase 2 integration, revised after first use):** the page shows a collapsible **Vision** panel embedding the **raw camera stream** (`<img>` at `http://<same-host>:8081/raw`, host taken from the page URL) plus a one-line status `object_present: 0/1` polled from `:8081/state` every ~500 ms. If the vision service is not running, the panel shows a **"Vision offline"** placeholder — the controller keeps working with no errors. The full Input → Process → Output progression stays on the vision service's own page (`:8081`), which can be opened side by side.
- A future speech-input control can be shown as **disabled / coming in Phase 4**, not as a working feature.

## 7. State model and watchdog semantics

### Connection lifecycle

```text
UNPAIRED
  → QR URL opened / BLE discovered
  → SESSION_REQUESTED
  → SESSION_ACTIVE (token accepted + lease granted)
  → heartbeat continues: active
  → release / lease expires / transport closes
  → SESSION_CLOSED
```

**Critical rule:** `controllerConnected = true` is set only after a **successful session claim**, and remains true only while the lease is valid. QR scans, GET requests, physical BLE pairing and Wi-Fi association alone do **not** set it.

### Two independent timeouts

| Watchdog | Proposed development default | On expiration |
|---|---:|---|
| **Motion-command lease** | **350 ms** since last valid held-direction refresh | `STOP` immediately; **stay in TELEOP** if session heartbeat still valid |
| **Session heartbeat lease** | **2,000 ms** since last valid heartbeat (or accepted input) | `STOP`, clear active driver/session, emit `CONTROLLER_DISCONNECTED`, enter `IDLE` |

These are **software-demo target values**, not verified safe physical stopping times. Re-evaluate them with actual speed, sensors and the ESP32 motor failsafe in Phase 5. Use `std::chrono::steady_clock` for deadlines.

### Mode and event mapping

| Event / condition | C++ action |
|---|---|
| Valid session claimed | `CONTROLLER_CONNECTED`; stop previous output, `→ TELEOP` |
| `FORWARD` while TELEOP | Mock `FORWARD`, **unless** simulated front ultrasonic is inside the configured threshold; then `STOP` |
| `BACKWARD`, `LEFT`, `RIGHT` while TELEOP | Mock specified motion (forward-only sensor is **not** full-direction safety) |
| `STOP` or direction toggled off | Immediately mock STOP; remain `TELEOP` |
| Motion refresh watchdog expires | STOP; remain `TELEOP` |
| Explicit release / heartbeat timeout | STOP; publish disconnect; `→ IDLE` |
| Valid connection during `MOCKING` | STOP, cancel/invalidate mock audio request, close lid, `→ TELEOP` |
| Object detection while connected | Ignore autonomous mocking trigger (existing Phase 1 rule) |
| Second client attempts to claim active slot | Reject / return busy; do not steal first client's control |

**Mode behavior:** In Phase 1.5, acquiring the single controller session automatically enters `TELEOP`. To resume autonomous patrol, select **Release Controller** or let the session expire. This keeps compatibility with the Phase 1 FSM; no separate mode-toggle variable is required yet.

## 8. HTTP API contract (MVP)

JSON is used over **HTTP only** between browser and the local C++ web server. **Do not** put HTTP payloads or browser session strings into Phase 2's binary shared-memory block.

| Method / route | Request | Response / behavior |
|---|---|---|
| `GET /` | QR URL contains `?pair=...` | Static controller HTML/JS; loading alone does **not** claim control |
| `POST /api/session` | `{ "pair_token": "..." }` | `{ "ok": true, "session_id": "opaque", "mode": "TELEOP" }` or rejected / busy |
| `POST /api/heartbeat` | `{ "session_id": "..." }` | `{ "ok": true }`; refresh session lease |
| `POST /api/control` | `{ "session_id": "...", "seq": 12, "command": "FORWARD" }` | `{ "ok": true }` if current owner, fresh sequence, valid command |
| `GET /api/status` | Active session ID, if required | `{ "connected": true, "mode": "TELEOP", "last_command": "STOP", "message": "..." }` |
| `POST /api/release` | `{ "session_id": "..." }` | STOP, expire session, emit disconnect, return to IDLE |

**Rules:**

1. `pair_token` must be randomly generated at startup, not hardcoded into the webpage or repository. Use a long unpredictable value rather than a four-digit PIN. A QR-embedded secret is a **convenience pairing token**, not robust protection against someone who sees or copies it.
2. On `POST /api/session`, accept **one active driver**, generate a distinct opaque `session_id`, and return it to the client. Keep it in JavaScript memory rather than persistent browser storage for the prototype.
3. Validate `session_id` on every command and heartbeat. Reject missing, wrong, expired, or non-owner sessions.
4. `seq` increases for each `POST /api/control`; reject duplicate or older command sequence numbers for a session. Use a clear wrap/reconnect policy; for demo sessions simply issue a new session before wrap is realistic.
5. Server-side movement command is **one of** `FORWARD`, `BACKWARD`, `LEFT`, `RIGHT`, `STOP`. Unknown commands return an error and **never reach the FSM**.
6. Validate JSON size/field types; cap request body size and rate-limit unauthenticated requests on a small scale. Do not allow remote arbitrary shell execution.
7. API handlers **enqueue** `ControllerInput` events; `RobotController::update()` consumes them. Never block the FSM on HTTP traffic.
8. Treat stale, disconnected or malformed input as **no authority to move**. A successful HTTP request alone does not prove a trustworthy controller unless the session matches.
9. Only the active driver can issue commands; any additional viewers are read-only or receive a clear `BUSY` response.

### Example event adapter

```cpp
// Shape only, NOT full implementation or a requirement to use these names.
enum class ControlCommand { Forward, Backward, Left, Right, Stop };
enum class ControllerEventKind { Connected, Disconnected, Command };

struct ControllerEvent {
    ControllerEventKind kind;
    ControlCommand command = ControlCommand::Stop;
    std::uint64_t sequence = 0;
};

// HTTP thread validates request and enqueues ControllerEvent.
// Main C++ FSM loop drains queue and calls existing state handlers.
```

**Concurrency:** Keep the HTTP worker and FSM loop separate. Protect the short event queue with a mutex; don't hold that lock while serving files, writing network responses or calling the robot's update logic. Watchdog checks run on the FSM side even if the HTTP thread stalls.

## 9. Bluetooth transport — optional sub-milestone 1.5B

Bluetooth and QR pairing are **not** interchangeable implementations. QR-to-web works through LAN; Bluetooth needs a separate protocol implementation.

### If a BLE web controller is genuinely required

1. Raspberry Pi exposes a BLE **GATT peripheral service** (e.g. through BlueZ) whose characteristics carry `CLAIM`, `HEARTBEAT`, `COMMAND`, `RELEASE` and optionally robot status.
2. A compatible phone browser uses **Web Bluetooth** after the user initiates device selection and grants permission. Web Bluetooth is limited-availability, depends on compatible hardware/browser, and requires a **secure web context (HTTPS)** for non-localhost pages; opening the normal `http://<Pi LAN IP>:8080` page is **not enough** for BLE access.
3. Chrome on Android supports Bluetooth Low Energy web connections; Chrome on iPhone/iPad does **not** provide this capability. Do not promise an iPhone browser can use the BLE path.
4. The BLE adapter converts an authenticated GATT claim and subsequent valid heartbeat/command writes into the **same** C++ `ControllerEvent` interface as the HTTP adapter. A raw OS Bluetooth pairing event is **not** `CONTROLLER_CONNECTED`.
5. The **same single-controller slot and both watchdogs** apply across Wi-Fi and BLE. A connected phone over Wi-Fi locks out a second Bluetooth control claim, and vice versa.
6. A BLE session requires its own demo pairing/authorization rule; do not trust every nearby BLE writer by default. Implement and test GATT permission/configuration separately.

**Recommended phase boundary:** Finish the **QR web route first**. Add BLE 1.5B **only if** it provides an actual benefit in your demo or you already have a workable compatible Android/browser and HTTPS setup. No browser Web Bluetooth or Pi GATT code is required to pass Phase 1.5A.

**Compatibility references (verified during drafting):**
- MDN Web Bluetooth API: https://developer.mozilla.org/en-US/docs/Web/API/Web_Bluetooth_API
- Google Chrome Help, connecting webpages to BLE devices: https://support.google.com/chrome/answer/6362090

## 10. Functional requirements

| ID | Priority | Requirement |
|---|---|---|
| P1.5-R01 | Must | C++ web server and FSM run concurrently without blocking `RobotController::update()`. |
| P1.5-R02 | Must | Scan QR → load controller page from a phone on a reachable local network. |
| P1.5-R03 | Must | QR page load alone does not set `controllerConnected`; an authorized session claim does. |
| P1.5-R04 | Must | Valid claimed session changes state to `TELEOP` and sends mock STOP during transition. |
| P1.5-R05 | Must | Direction buttons are **toggles**: first tap starts the direction, tapping it again / STOP / another direction stops it. Only one direction is active at a time. |
| P1.5-R06 | Must | Motion watchdog stops if command updates stop, without requiring the whole connection to expire. |
| P1.5-R07 | Must | Session timeout or explicit release stops motion and returns to `IDLE`. |
| P1.5-R08 | Must | Connection takeover from MOCKING cancels/invalidates the active clip request; stale results are ignored. |
| P1.5-R09 | Must | C++ alone owns FSM and mock motors; HTTP handlers only enqueue validated events. |
| P1.5-R10 | Must | Exactly one controller owns the manual slot at a time. |
| P1.5-R11 | Must | Mock front-ultrasonic threshold still prevents `FORWARD` in `TELEOP`. |
| P1.5-R12 | Must | Browser shows accurate Connected/Disconnected and IDLE/TELEOP statuses. |
| P1.5-R13 | Must | No real ESP32 hardware, camera or audio service is needed to demonstrate the phase. |
| P1.5-R14 | Should | Reject stale or duplicated sequenced control commands. |
| P1.5-R16 | Must | Connection is an explicit **CONNECT/DISCONNECT toggle**. After an explicit DISCONNECT the client must not auto-reclaim while the page stays open; reconnection only via CONNECT. (Fixes the observed silent-reconnect defect.) |
| P1.5-R17 | Should | **Vision panel:** embed the raw stream from the Phase 2 detector (`:8081/raw`) with an `object_present` status line (`:8081/state`); degrade to a "Vision offline" placeholder when the detector is not running, without affecting control. |
| P1.5-R15 | Optional | BLE GATT route can claim, command, heartbeat and release through the **same event adapter**, on explicitly supported client hardware. |

## 11. Implementation tasks, in order

### 1.5A — QR + Wi-Fi web remote (required)

1. **Integrate an HTTP library** into the C++17/CMake project and serve a minimal `index.html`, `controller.js` and `style.css`.
2. **Implement an in-process `ControllerInputAdapter`** with a thread-safe event queue; preserve the Phase 1 CLI input adapter for tests.
3. **Add session management**: pairing token, one active session, connect/release events, heartbeats and expiry timestamps.
4. **Implement HTTP routes** for session claim, heartbeat, commands, status and release. Log connection, command and timeout events in the terminal.
5. **Build the phone control page** with directional **toggles**, STOP, session status and an explicit **CONNECT/DISCONNECT** toggle (no auto-claim after release).
6. **Generate and display the QR** for the host's reachable LAN URL; verify the phone can actually load it on the same network.
7. **Implement motion lease and session lease**. Confirm browser lock, network loss, and forced page close do not leave simulated motors moving.
8. **Fix the silent-reconnect defect**: remove the status-poll auto-reclaim (`!sessionId && pairToken`) so DISCONNECT sticks; reconnection only via CONNECT.
9. **Run Phase 1 regression tests** plus the Phase 1.5 acceptance tests below. Do not proceed until mode switching and loss-of-contact behavior are predictable.

### 1.5B — BLE (optional, separate workstream)

1. Choose/test an actual browser + phone + HTTPS arrangement supporting Web Bluetooth; no assumed compatibility.
2. Expose minimal Pi BLE GATT service with control input; define small payloads and pairing/authorization.
3. Feed validated BLE events into the *existing* session manager and `ControllerInputAdapter`.
4. Re-run the same command, takeover, stop, exclusive-owner and timeout tests over BLE.

## 12. Acceptance tests

| Test | Given / action | Pass condition |
|---|---|---|
| P1.5-T01 | Start C++ server/FSM, phone not connected | C++ state is `IDLE`; mock motors safe |
| P1.5-T02 | Scan QR with phone on same network | Web UI loads and shows initial pairing/connection state |
| P1.5-T03 | Only open `GET /`, do not accept session | `controllerConnected` remains false |
| P1.5-T04 | Web UI claims valid session | Exactly one connect event; `IDLE → TELEOP`, initial STOP |
| P1.5-T05 | Tap `UP` once, then tap `UP` again | FORWARD starts on the first tap, STOP on the second; no hold required |
| P1.5-T06 | Tap `UP`, then tap `RIGHT` | RIGHT starts and FORWARD stops automatically (one active direction) |
| P1.5-T07 | Active direction, then cut control-command updates while heartbeat continues | STOP within configured **motion lease**; remains TELEOP |
| P1.5-T07 | Disconnect Wi-Fi / kill browser process during motion | STOP after command lease, then `TELEOP → IDLE` after session expiry |
| P1.5-T08 | Tap DISCONNECT while a direction is active | Immediate STOP, session invalidated, returns to IDLE |
| P1.5-T09 | Connect a second phone while first is active | Second cannot issue movement; first retains authority |
| P1.5-T10 | Set simulated front distance to 5 cm, activate UP | FORWARD rejected and STOP logged |
| P1.5-T11 | Trigger mock in IDLE, connect web remote before playback completes | C++ enters TELEOP; late clip completion ignored |
| P1.5-T12 | Try malformed session, stale seq or unknown command | HTTP rejects; no FSM motor action |
| P1.5-T13 | Stay connected without movement input for 10 s | Connection remains TELEOP via heartbeat; motors remain STOP |
| P1.5-T14 | Restart server | Old session IDs are no longer accepted; fresh pairing works |
| P1.5-T15 | Tap DISCONNECT, leave the page open 10 s | Status stays OFFLINE; **no silent re-claim**; tapping CONNECT reconnects |
| P1.5-T16 | Vision service running, then killed, while the page stays open | Panel shows the raw stream + `object_present` status; after the kill it shows "Vision offline" and control still works |
| P1.5B-T01 | **Optional BLE:** claim from supported phone | Valid BLE claim leads to TELEOP; raw OS pairing alone does not |
| P1.5B-T02 | **Optional BLE:** disconnect mid-motion | Motion stops, then lease expires back to IDLE |
| P1.5B-T03 | **Optional BLE:** Wi-Fi controller is already active | BLE claim denied until existing controller releases or times out |

## 13. Definition of done

**Phase 1.5A is complete when:**

- A real phone opens the controller page after scanning the QR and sends authenticated control commands to the **C++ Phase 1 FSM**.
- The browser's *Connected* indication corresponds to an active server-side session (not merely a scanned URL).
- Mode switching, toggle direction commands, disconnect STOP, heartbeat timeout, single-owner restriction and simulated ultrasonic protection work.
- Tapping DISCONNECT reliably disconnects and the page does not silently reconnect (P1.5-T15).
- The vision panel embeds the raw stream and degrades gracefully when the detector is off (P1.5-T16).
- The robot logic continues to update when the webpage is disconnected or slow.
- P1.5-T01 through P1.5-T16 pass; no camera, real audio, BLE or ESP32 hardware is required.

**Phase 1.5B is complete separately only if** BLE device selection, session claims, commands, disconnect behavior and ownership checks are demonstrated on a real supported phone. Do not claim it works without actual BLE hardware/browser testing.

## 14. Handoff to Phase 2 (do not change its binary contract)

- `RobotController` and C++ FSM remain in charge of `controller_connected` and `robot_state`.
- Phase 2 shared-memory fields at **byte offset 20** (`controller_connected`) and **24** (`robot_state`) remain C++-owned; the web server updates the FSM, **then C++ publishes the resulting state** to shared memory.
- Python OpenCV and audio workers **must not** take controller ownership or write these fields.
- Web commands stay on the C++ HTTP/BLE adapter: do not mix JSON network commands into binary shared memory.
- No change to existing FSM states, speech IDs or mock behavior is required; Phase 1.5 replaces simulated manual `connect` and movement input with real phone events.

## 15. Suggested repository additions

```text
trashtalk/
├── src/
│   ├── main.cpp                    # Existing Phase 1 FSM loop
│   ├── robot_controller.cpp        # Existing FSM owner
│   ├── web_server.cpp              # NEW: HTTP API and static UI hosting
│   ├── controller_session.cpp      # NEW: pairing, active driver, leases
│   └── controller_event_queue.cpp  # NEW: thread-safe input adapter
├── include/
│   ├── web_server.hpp
│   ├── controller_session.hpp
│   └── controller_event_queue.hpp
├── web/
│   ├── index.html
│   ├── controller.js
│   └── style.css
├── tools/
│   └── show_pair_qr.sh             # Optional QR-display helper
└── tests/
    └── web_controller_tests.md
```

**Build-order rule:** Implement the QR/Wi-Fi remote first, then Phase 2 Python IPC, Phase 3 vision, Phase 4 voice/lid and Phase 5 ESP32 hardware. The software-only robot should already be remotely controllable before computer vision is connected.

---

<!-- PHASE 2 -->

# Phase 2 PRD — Standalone Python OpenCV Object Detector

**Phase goal:** A standalone camera service that reports a **stable object-present flag**, validated before it is wired into the robot.

**Prerequisites:** Phase 1 passes.  
**Phase output:** `python/vision_service.py` using OpenCV, validated on recorded clips plus a live camera, with a calibration mode. No shared memory yet.

## 1. User story

> As a demonstrator, I want the robot to notice a visually distinctive item on the floor and notify the C++ controller once, without repeatedly mocking because the same item remains in view.

## 2. Important scope clarification

The source proposal calls for detecting objects on the floor. The **agreed toy version** does not identify all types of rubbish and does not call Gemini. This phase therefore detects **selected demo targets** under controlled floor, lighting and camera conditions. A simple OpenCV image-processing pipeline cannot reliably identify arbitrary rubbish while the camera moves.

For a quick, testable implementation, choose a **high-contrast demo object**, such as a brightly colored bottle or wrapper, and detect it in a region of interest (ROI) corresponding to the floor. Other objects may be ignored or mistaken for the target; that limitation is documented, not concealed.

**No classification and no "pairing" of object types with specific clips in this phase.** The detector produces one debounced level (`object_present`); clip selection is the C++ shuffle bag from Phase 1. A per-class `object_class_id` extension is possible later but is out of scope through Phase 4.

## 3. Why standalone first (phase-order decision)

The detection flag is what drives the FSM, so the detector is **validated on its own before shared memory exists**. The original plan validated the camera pipeline through Python stub workers; that is replaced by validating the real detector first and letting Phase 3 connect it.

**Order of work:**

1. Detection logic on **recorded clips** (reproducible, no camera needed).
2. Calibration mode on the **live camera**.
3. A throwaway console bridge feeds the Phase 1 FSM.
4. Phase 3 replaces the bridge with shared memory.

## 4. Architecture: detection logic separated from output sinks

The detector core (frame → mask → contour → debounce counters) must not know where its output goes. Sinks are thin adapters:

| Sink | Phase | Behavior |
|---|---|---|
| Log | 2 | Print debounce transitions with timestamps |
| Preview window | 2 | Draw ROI, bounding box, mask and status text; disable for headless use |
| **Browser preview** (MJPEG) | 2 | Serve the pipeline as MJPEG streams over HTTP — `/raw` (input), `/mask` (processing), `/stream` (annotated output) — for watching detector output in a browser; the WRC embeds the raw stream |
| **Console emitter** (`--emit-console`) | 2 (throwaway bridge) | Print `object 1` / `object 0` on published level changes, for piping into `./trashtalk` |
| Shared memory | 3 | Write `object_present` + `vision_heartbeat` under the flock |

Phase 3 adds one sink and **does not touch the detection code**. The console bridge is **deleted from the demo path** once shared memory works (it may remain in the repo as a testing aid).

### Browser preview (MJPEG)

`vision_service.py` runs a tiny HTTP server so the detector's live result is visible from any browser on the demo network:

- `GET /raw` — **Input**: the untouched camera/clip frame as an MJPEG stream. This is the stream the WRC embeds.
- `GET /mask` — **Process**: the HSV mask / segmentation result as an MJPEG stream.
- `GET /stream` — **Output**: MJPEG stream of the **annotated frame**: floor ROI box, detection bounding box, mask thumbnail, and a status overlay (`raw`, positive/negative counters, published `object_present` level, FPS).
- `GET /` — **pipeline progression page**: the three stages live side by side, labeled **Input → Process → Output**, plus the current debounce state as text. This is the page for watching the full processing and comparing stages.
- `GET /state` — JSON debounce state (`object_present`, counters, raw flag) for status lines.
- **Embeddability:** the WRC (Phase 1.5) points an `<img>` at `http://<robot>:8081/raw` — no new API needed.
- The preview server must **never block the detection loop** (frame serving in a background thread; a slow client is dropped, not awaited).
- Preview HTTP is **optional/disablable** for headless runs, same as the desktop window.

### Throwaway bridge (Phase 2 only)

```sh
python3 python/vision_service.py --emit-console | ./build/trashtalk
```

The emitter prints exactly the Phase 1 console grammar (`object 1`, `object 0`) on debounce transitions. This validates the flag against the real FSM without stubs, without shared memory, and without new C++ code.

## 5. Functional requirements

| ID | Requirement |
|---|---|
| P2-R01 | Open the camera (or a recorded clip file) and process frames in a loop independent of the C++ FSM. |
| P2-R02 | Optionally resize frames to a manageable resolution (default target: 640×480 or lower if needed). |
| P2-R03 | Restrict detection to a configurable lower-frame ROI intended to cover the floor area. |
| P2-R04 | Use a simple configurable OpenCV method (initially HSV color mask + contour size filter) suitable for the chosen demo object. |
| P2-R05 | Mark a raw detection only when a candidate contour meets minimum area and any chosen shape/ROI criteria. |
| P2-R06 | Convert raw detections to a **debounced** `object_present` level, not one event per frame. |
| P2-R07 | Publish the debounced level to the selected sink after each frame decision. |
| P2-R08 | Offer a debug preview drawing ROI, bounding box and status text; allow preview to be disabled for headless Pi. |
| P2-R09 | Log camera-open failure and exit cleanly; the C++ side later handles staleness rather than getting stuck. |
| P2-R10 | Object persistence or one-frame tracking loss must not generate a repeated mock after cooldown. |
| P2-R11 | Accept a **recorded clip** as input instead of the camera, so detection is testable deterministically without hardware. |
| P2-R12 | Provide a **calibration mode** that shows the live HSV mask and lets thresholds/ROI be tuned without editing core logic. |
| P2-R13 | Serve the pipeline as browser preview (MJPEG `/raw` input, `/mask` processing, `/stream` annotated output) plus a **pipeline progression page** (`GET /`) showing Input → Process → Output live, and `GET /state` JSON; it must not block the detection loop, must handle slow clients by dropping frames, and must be disablable. |
| P2-R14 | **Robust capture (Pi 3 target):** the camera is read by a dedicated thread that always keeps the latest frame (processing never waits on a stale frame); every frame passes a flat-band integrity check so truncated/corrupt frames (gray bands from USB bandwidth limits) are dropped, not published; if integrity fails for more than ~2 s the device is reopened automatically. |
| P2-R15 | Processing resolution may be decoupled from capture resolution (`process_width`/`process_height`, 0 = same); `min_contour_area` is scaled to the processing size so tuning stays valid across resolutions. |

## 6. Detection pipeline

```text
Input frame (camera or clip)
  → resize (optional)
  → crop floor ROI
  → BGR-to-HSV
  → threshold chosen target color
  → basic morphology (optional)
  → find external contours
  → filter by minimum contour area
  → raw_detected (bool)
  → debounce / latch
  → object_present (0 or 1)
  → selected sink (log / preview / console / Phase 3 shm)
```

No navigation commands originate from OpenCV. It reports information only; **C++ decides what to do**.

## 7. Debounced level logic

Use two simple counters and one latched output. Example **starting values**, configurable after testing:

- `DETECT_FRAMES = 3` consecutive positive frames before `object_present=1`.
- `CLEAR_FRAMES = 5` consecutive negative frames before `object_present=0`.
- A failed detection frame between valid detections does **not** immediately reset the published level.
- C++ uses its Phase 1 object-armed latch; a persistent `1` can trigger **only once** until a confirmed `0` has occurred.

Pseudocode:

```python
if raw_detected:
    positives += 1
    negatives = 0
    if positives >= DETECT_FRAMES:
        object_present = True
else:
    negatives += 1
    positives = 0
    if negatives >= CLEAR_FRAMES:
        object_present = False

publish(object_present)   # to the selected sink
```

This addresses single-frame flicker. It does **not** give the object a permanent identity; after genuinely leaving the field of view and returning, it can be treated as a new event. That is acceptable for this toy.

## 8. Runtime behavior by robot mode

| C++ FSM state | Python detector | C++ reaction |
|---|---|---|
| IDLE | Capture and publish debounced flag | Newly armed object can start MOCKING |
| MOCKING | May continue capture/publish | Must not retrigger while active |
| COOLDOWN | May continue capture/publish | Suppress mocking until cooldown ends |
| TELEOP | May continue capture/publish | Ignore autonomous mock triggers |

Keeping the camera running independently is simpler than stopping/reopening the camera on every transition. No ROS coordination is needed.

## 9. Configuration

```text
CAMERA_INDEX          default 0 (or actual Pi camera device/pipeline)
CAMERA_FOURCC         default "MJPG" (force a real camera mode; "" = driver default)
CAMERA_FPS            default 0 (camera default; set e.g. 15 to cap bandwidth)
CLIP_PATH             optional input clip instead of camera (recorded test footage)
CALIBRATE             flag: show mask/HSV tuning view, ignore debounce for display
FRAME_WIDTH           default 640
FRAME_HEIGHT          default 480
PROCESS_WIDTH         default 0 (= capture size); e.g. 320 for faster Pi processing
PROCESS_HEIGHT        default 0 (= capture size)
TARGET_FPS            initial target 10; tune to hardware
ROI_Y_START_RATIO     default 0.50
HSV_LOWER, HSV_UPPER  calibrated for the chosen demo object
MIN_CONTOUR_AREA      calibrated against resolution and target distance
DETECT_FRAMES         default 3
CLEAR_FRAMES          default 5
SHOW_PREVIEW          true on desktop, false on headless Pi
PREVIEW_HTTP          flag: enable the MJPEG browser preview
PREVIEW_HTTP_PORT     default 8081 (keep distinct from the 1.5A web server port)
SINK                  log | preview | http | console | shm (shm added in Phase 3)
```

Treat FPS as a prototype goal, not a performance guarantee for every Raspberry Pi configuration. Camera Module 3 may require an appropriate camera backend rather than `cv2.VideoCapture(0)`; test the available camera stack before demo day.

## 10. Acceptance tests

| Test | Setup | Pass condition |
|---|---|---|
| P2-T01 | Run detector on a recorded **empty-floor clip** | Published level stays `0` throughout |
| P2-T02 | Run detector on a recorded clip containing the demo target in ROI | Debounced level becomes `1` a few frames after appearance |
| P2-T03 | Live camera, empty controlled floor | Level stays `0` |
| P2-T04 | Live camera, place target in ROI | Debounced level becomes `1` |
| P2-T05 | Cover target for 1–2 frames | Output does not drop to `0` with `CLEAR_FRAMES=5` |
| P2-T06 | Remove target for at least 5 frames | Output returns to `0`, re-arming future detection |
| P2-T07 | `--emit-console` piped into `./build/trashtalk`, target placed | FSM logs `IDLE → MOCKING` once; STOP |
| P2-T08 | Same bridge, target kept visible through MOCKING/COOLDOWN | No repeated trigger; re-arms only after confirmed absence |
| P2-T09 | Same bridge, controller connect with target visible | Robot stays in TELEOP; no autonomous mock |
| P2-T10 | Calibration mode: tune HSV for a new object color | Mask preview shows clean segmentation; values saved to config |
| P2-T11 | 10 placements at known demo positions | **Development target:** at least 8/10 cause detection within a few processed frames |
| P2-T12 | 10 no-target checks in demo conditions | **Development target:** no more than 2/10 false triggers |
| P2-T13 | Open `http://<host>:8081/stream` in a browser during P2-T02/P2-T04 | Annotated stream shows ROI, bounding box and debounce state matching the log; a stalled/slow client does not stall detection |
| P2-T14 | Run headless with preview HTTP disabled | No crash; detection and console bridge still work |
| P2-T15 | Open the progression page `http://<host>:8081/` with the target in ROI | Three live panels labeled Input → Process → Output: raw frame, mask reacting to the target, annotated frame; `/state` values match the overlay |
| P2-T16 | Simulate flaky USB (VM with limited bandwidth, or unplug/replug on the Pi): corrupt frames during capture, then recovery | Corrupt frames are dropped (no gray bands in the preview, no bogus level changes); the service logs the reopen and resumes without a restart |

Detection targets in tests are **proposed acceptance thresholds** for a college demonstration, not measured results. Report actual measured counts rather than presenting targets as achievements.

## 11. Deliverables and definition of done

- `python/vision_service.py` with detection logic independent of sinks.
- Sinks: log, desktop preview, **MJPEG browser preview (`/raw`, `/mask`, `/stream` + pipeline progression page)**, and the `--emit-console` throwaway bridge.
- Clip input + calibration mode work without touching the camera.
- A configuration file or constants allow calibrating target color and ROI without editing core logic.
- A short test log or video demonstrates stable detection and absence re-arming.
- The Phase 1 FSM triggers exactly once via the console bridge.

## 12. Known limitations

- A moving camera changes the visible background and light conditions; tune and demonstrate under conditions where this detector is reliable.
- HSV masks detect appearance, not semantics; the detected item is not necessarily rubbish.
- A single camera ROI cannot guarantee robust depth, obstacle clearance or collision prevention.
- Tracking distinct objects or classifying rubbish types is **not** required. This is deliberate scope control to keep the project manageable.
- Performance note (Pi 3 target): ~10 fps processing at 640×480 capture with a downscaled processing buffer is the expected budget; the capture thread + integrity check tolerate USB bandwidth hiccups, but a chronically undersized USB path (e.g. the VMware USB 1.1 virtual controller seen during development) still yields a choppy preview — fix the transport, not just the software.

---

<!-- PHASE 3 -->

# Phase 3 PRD — Shared Memory IPC: Vision Flag First, then Audio Clips

**Phase goal:** Connect the Phase 2 detector and a Python audio playback service to the C++ controller through one documented Linux shared-memory block, keeping the C++ loop **nonblocking**.

**Prerequisite:** Phase 1 FSM and Phase 2 detector pass their acceptance tests.  
**Phase output:** C++ FSM + Phase 2 detector + `audio_service.py` communicating through `/dev/shm/trashtalk_v1`.

## 1. User story

> As the developer, I want the detector's flag and audio requests to flow through shared memory so the central FSM stays responsive even when a Python service is slow, late, crashed or unavailable.

## 2. Milestones (in order)

The original phase plan delivered the whole IPC contract at once with stub workers. It is now split so the flag that actually drives the FSM is validated first:

| Milestone | Scope | Definition of done |
|---|---|---|
| **A — vision flag** | Detector's `object_present` + `vision_heartbeat` go through shm; the Phase 2 `--emit-console` bridge is removed from the demo path | FSM triggers identically via shm and via the old console bridge; staleness handled |
| **B — audio path** | `audio_service.py` plays pre-recorded clips; request/completion/cancel IDs work; per-clip timeouts | Full mocking sequence works end-to-end with real audio; failures recover |

Milestone A adds the shm **sink** to the Phase 2 detector (detection logic untouched). Milestone B adds the audio fields and service.

## 3. Ownership and process model

```text
      ┌──────────────────────────┐
      │ main (C++ process)       │
      │ controls FSM, owns bag   │
      │ update: ~20 Hz           │
      └───────────┬──────────────┘
                  │
    Linux mmap + flock, /dev/shm/trashtalk_v1
                  │
          ┌───────┴────────────────┐
          │                        │
 ┌────────▼─────────┐  ┌───────────▼──────────────┐
 │ vision_service.py│  │ audio_service.py         │
 │ object level /   │  │ aplay pre-recorded clip  │
 │ heartbeat        │  │ status / completed ID    │
 └──────────────────┘  └──────────────────────────┘
```

C++ is the sole owner of FSM state. Python never writes `robot_state`, `controller_connected` or `lid_mode`. The legacy `face_mode` field is reserved and always `0`. C++ never writes `object_present`, `vision_heartbeat` or `audio_status`. Each field has one logical owner, and **all reads and writes are protected by the same short-lived process lock**.

## 4. Chosen minimal IPC implementation

Use a **Linux shared-memory file mapped with `mmap()`**:

- Path: `/dev/shm/trashtalk_v1` (tmpfs on Linux; single machine only).
- Size: **512 bytes**, little-endian binary format.
- C++: `open`/`ftruncate`/`mmap`; Python: `open`/`mmap.mmap` and `struct`.
- Lock: `flock(fd, LOCK_EX)` for writes and `flock(fd, LOCK_SH)` for reads, released immediately after copying a snapshot.
- **Never** hold the lock while decoding frames, spawning `aplay`, sleeping, processing terminal input, or any blocking operation.
- The C++ process initializes the block and is its lifecycle owner; Python connects to the existing block. Restart the C++ owner to reset the IPC session.

This is one simple implementation choice, not a claim that shared memory is superior to sockets in general. It matches the architecture chosen for this project. (ROS was considered and rejected: a few integers on one machine do not justify a middleware stack.)

### Binary contract: v1

The first 64 bytes are **16 unsigned 32-bit integers**, followed by a reserved region. Offsets are **byte offsets** from the start of the mapped region. All integer values use little-endian (`<I` in Python). Suggested C++ representation is `std::uint32_t fields[16]` rather than a compiler-dependent packed struct.

Changes from the originally drafted contract: `tts_*` fields are renamed `audio_*`, and the 256-byte speech text buffer is retired — shared memory carries a **`clip_id`**, not text.

| Byte offset | Field / type | Writer | Semantics |
|---:|---|---|---|
| 0 | `magic : uint32` | C++ init | Hex `0x4B4C5454` identifies protocol block |
| 4 | `version : uint32` | C++ init | Constant `1` |
| 8 | `cpp_heartbeat : uint32` | C++ | Increment every main-loop tick |
| 12 | `vision_heartbeat : uint32` | Vision Python | Increment after each processed frame |
| 16 | `object_present : uint32` | Vision Python | `0` absent, `1` stable detection |
| 20 | `controller_connected : uint32` | C++ | `0` autonomous, `1` manual |
| 24 | `robot_state : uint32` | C++ | `0 IDLE`, `1 TELEOP`, `2 MOCKING`, `3 COOLDOWN` |
| 28 | `audio_request_id : uint32` | C++ | Monotonically increasing request number; `0` means none |
| 32 | `audio_completed_id : uint32` | Audio Python | ID of latest finished/failed/canceled request |
| 36 | `audio_status : uint32` | Audio Python | `0 idle`, `1 playing`, `2 done`, `3 error`, `4 canceled` |
| 40 | `audio_cancel_id : uint32` | C++ | Set to the active request ID to cancel it |
| 44 | `reserved_face : uint32` | C++ init | `0`; legacy `face_mode` is reserved because the face output is removed |
| 48 | `lid_mode : uint32` | C++ | `0 closed`, `1 open`; mock through Phase 4, ESP32 servo in Phase 5 |
| 52 | `reserved_0 : uint32` | C++ init | `0` (former `speech_text_length`) |
| 56 | **`clip_id : uint32`** | C++ | Which clip to play, from `config/clips.csv` |
| 60 | `reserved_1 : uint32` | C++ init | `0` |
| 64–511 | `reserved : bytes[448]` | C++ init | `0` (former speech text buffer + tail; future use) |

**No pointer values and no variable-length text go into shared memory.** The clip manifest maps IDs to files and durations in ordinary config files that both sides can read directly.

### Clip manifest: `config/clips.csv`

```csv
id,file,duration_ms
1,woi_ada_sampah.wav,2100
2,itu_sampah_bukan_pajangan.wav,1800
3,aku_tempat_sampah.wav,2400
```

- Both C++ and Python load the same CSV at startup.
- C++ uses `duration_ms` for the per-clip timeout; Python uses it only for validation.
- Python **refuses to start** if a clip file is missing or the manifest does not match what C++ loaded (mismatched IDs, durations or count) — fail fast, never half-start.

## 5. Producer/consumer rules

### Vision → C++ (Milestone A)

1. Detector writes `object_present` and increments `vision_heartbeat` under lock after each frame decision.
2. C++ copies the shared block snapshot under lock, then releases lock.
3. C++ updates its Phase 1 latch based on the `object_present` **level**. Do not mock every time a heartbeat increments.
4. If `vision_heartbeat` hasn't changed for more than a configurable timeout (default 2 seconds), report `VISION_STALE` and treat object detection as unavailable; do **not** interpret old `1` data as a new event.

### C++ → Audio Python (Milestone B)

1. C++ enters `MOCKING`, draws the next clip from its **shuffle bag**, writes `clip_id` and increases `audio_request_id` **in one locked transaction**.
2. Python detects a request ID different from its last handled ID, copies `clip_id` under lock, resolves it via the manifest, releases the lock.
3. Python sets `audio_status=1 (playing)` and launches `aplay` (or the configured backend) asynchronously.
4. On completion, Python atomically writes `audio_completed_id=<request_id>` and `audio_status=2 (done)`; use `3` for error.
5. C++ accepts completion **only when** `audio_completed_id == current_active_request_id`.
6. If TELEOP preempts MOCKING, C++ sets `audio_cancel_id` to the active request ID and invalidates it for the FSM immediately. Python eventually publishes canceled status; any delayed completion is ignored.

### Shuffle bag (C++-owned, built on the Phase 1 codebase)

C++ selects `clip_id`; selection logic is pure C++ and was unit-tested from the console with a seeded RNG before any audio existed:

- A clip **cannot repeat until every clip in the set has played** (bag of unplayed IDs; reshuffle on exhaustion).
- **No back-to-back repeat** across the reshuffle boundary (the last clip of the previous cycle is not the first of the next).
- **Canceled** requests return the clip to the bag — a takeover mid-clip must not burn a clip nobody heard.
- **Error or timeout consumes** the clip, so a broken file cannot loop forever.
- An **explicitly requested ID** (manual `say <id>`) does **not** consume the bag.

### Startup and restart behavior

- The C++ process creates/initializes the mapping with `magic`/`version=1` before Python workers start. A Python worker must refuse mismatching magic/version.
- Audio worker may start late. C++ will not freeze while waiting; the per-clip timeout returns FSM to COOLDOWN.
- If vision restarts and writes a new heartbeat, the controller can resume reading it.
- A freshly started audio worker uses the currently shared request ID as its baseline unless the developer explicitly starts a new request, preventing replay of an old command.
- Since `flock` locks the mapped file descriptor, a process exit releases the lock automatically.

## 6. Audio preparation and backend

### Audio converter script: `tools/convert_audio.py`

Recordings are made once (phone/voice recorder produces mp3/mp4/m4a); the script prepares them for the demo:

1. Input: one or more source audio files from `assets/recordings/` (mp3/mp4/m4a — anything `ffmpeg` reads), passed as arguments or converted in batch.
2. Convert each to demo-ready **WAV**: 16-bit PCM, mono, 44.1 kHz (safe default for `aplay`), written to **`assets/clips/`**.
3. Read each converted clip's duration via `ffprobe` and **auto-generate/update `config/clips.csv`** (`id,file,duration_ms`) — new files get the next free ID; existing entries are refreshed (duration) but keep their ID.
4. Fail loudly and change nothing if `ffmpeg`/`ffprobe` is missing or a file cannot be converted — never a partial manifest.
5. `ffmpeg` must be installed by the developer (see permissions policy — no automatic installs).

### Backend

- **Default:** `aplay` (ALSA) playing WAV files — lowest latency on the Pi.
- **Output device:** the demo uses a **USB speaker connected to the Raspberry Pi**. The ALSA device is configuration (`--device` or an equivalent setting), so playback does not silently go to HDMI or the headphone jack. The speaker model is TBD.
- **Power:** a USB speaker plus the ESP32 may exceed the Pi's USB power budget; use a powered hub or a separate supply if brownout appears.
- **Conversion:** `tools/convert_audio.py` converts recorded mp3/mp4/m4a from `assets/recordings/` to WAV in `assets/clips/` and updates `config/clips.csv` (see above); the service only plays WAV at runtime.
- **Mock backend:** sleeps `duration_ms` — for speaker-free tests and CI.
- Backend selection is configuration; the C++ FSM and contract do not change between backends.

## 7. Requirements

| ID | Requirement |
|---|---|
| P3-R01 | C++ main loop continues ticking while Python plays a full-length clip. |
| P3-R02 | No busy-waiting with 100% CPU just to detect a new shared-memory value; use a modest polling cadence (e.g. 20–50 ms). |
| P3-R03 | A request ID must increase once per new audio request and must never be reused within a single running session. |
| P3-R04 | Python must not overwrite C++-owned fields and vice versa. |
| P3-R05 | All short shared-memory reads and writes use the same `flock` discipline. |
| P3-R06 | Invalid magic/version and unknown `clip_id` are rejected and logged. |
| P3-R07 | A request must not be replayed due to repeated reads or a worker restart. |
| P3-R08 | C++ detects stalled camera updates and prevents stale object detection from retriggering mocking. |
| P3-R09 | Crashed or absent Python processes cannot freeze the robot's main loop. |
| P3-R10 | There is an explicit cancel path for controller takeover and an explicit timeout path for playback failure. |
| P3-R11 | Timeout is **per clip**: `duration_ms + 3 s`, not a fixed value. |
| P3-R12 | The shuffle-bag invariants (no repeat before exhaustion, cancel-returns, error-consumes, explicit-ID-free) hold under a seeded RNG in unit tests. |
| P3-R13 | Python refuses to start on a missing clip file or a manifest mismatch. |
| P3-R14 | `tools/convert_audio.py` converts mp3/mp4/m4a recordings to 16-bit PCM mono 44.1 kHz WAV in `assets/clips/` and updates `config/clips.csv` (via `ffprobe`); it must fail cleanly with no partial manifest update when `ffmpeg` is missing or a file is unreadable. |
| P3-R15 | The audio output device is configurable; the default demo route is the USB speaker on the Pi, not HDMI or the headphone jack. |

## 8. Development tasks

1. Add `SharedMemory` C++ wrapper with create/open, read snapshot, write selected fields and cleanup (`shared_contract.hpp`, `shared_memory.cpp`).
2. Add Python `ipc.py` with matching constants, offsets, locking helpers and validation.
3. Milestone A: add the shm sink to `vision_service.py`; remove `--emit-console` from the demo path.
4. Add `config/clips.csv` + manifest validation on both sides.
5. Add `tools/convert_audio.py`: batch-convert `assets/recordings/*.{mp3,mp4,m4a}` → `assets/clips/*.wav` (16-bit PCM mono 44.1 kHz) and regenerate `config/clips.csv` with `ffprobe` durations.
6. Implement the shuffle bag in C++ (unit-testable from the console, seeded RNG) if not already merged from Phase 1.
7. Milestone B: add `audio_service.py` (`aplay`/mock backend) reading `audio_request_id` + `clip_id`.
8. Replace Phase 1 manually typed `tts_done` with shared audio completion when in integration mode. Keep the manual testing adapter available.
9. Make mock logs include request ID, clip ID and relevant state.

## 9. Acceptance tests

| Test | Procedure | Pass condition |
|---|---|---|
| P3-T01 | Start C++ alone | FSM runs; missing Python is logged, no crash |
| P3-T02 | Start detector after C++ (Milestone A) | C++ reads new stable object flags; FSM triggers identically to the console bridge |
| P3-T03 | Simulate full-length clip playback | C++ heartbeat continues increasing during wait |
| P3-T04 | Read same `audio_request_id` repeatedly | Python processes it once |
| P3-T05 | Force manual takeover during playback | C++ enters TELEOP, sends cancel, ignores stale completion |
| P3-T06 | Kill audio worker mid-clip | C++ times out at `duration_ms + 3 s`, cleans mock animation and keeps running |
| P3-T07 | Kill/restart vision worker | Heartbeat staleness detected; new updates resume without crash |
| P3-T08 | Send unknown `clip_id` / malformed manifest | Worker refuses request safely; startup aborts on mismatch |
| P3-T09 | Run 100 request/response cycles | Each request gets at most one accepted completion and no unintended double mocking |
| P3-T10 | Mismatched protocol version | Worker reports mismatch and does not corrupt fields |
| P3-T11 | Seed shuffle bag, run full exhaustion cycle | No repeats before exhaustion; no back-to-back repeat across the boundary |
| P3-T12 | Cancel active clip, then let bag run | Canceled clip is playable again before exhaustion; error/timeout consumes its clip |
| P3-T13 | Run `tools/convert_audio.py` on sample mp3/mp4 files | `assets/clips/` contains 16-bit PCM mono 44.1 kHz WAVs; `config/clips.csv` updated with correct durations; re-running keeps IDs stable |
| P3-T14 | Run the converter without `ffmpeg`, or on a corrupt file | Clear error, non-zero exit; existing `config/clips.csv` unchanged |
| P3-T15 | Unplug the USB speaker during playback | `audio_status=ERROR`; C++ cleans up and recovers through the timeout/error path |

## 10. Definition of done

C++ and Python exchange detection flags and audio playback state successfully using one shared-memory contract. A slow or crashed Python process cannot block `RobotController::update()`. All P3 tests pass before adding the lid animation phase.

## 11. Technical guardrails

- This phase is **Linux-specific**. Windows simulation can keep using the Phase 1 console adapter.
- Shared memory is local IPC; do not use it to communicate with the ESP32 or a remote phone.
- `clip_id` must exist in the manifest on both sides; a missing clip is a startup error, not a runtime surprise.
- Later enhancements (binary queues, message brokers, network controllers) are unnecessary for this toy demonstration.

---

<!-- PHASE 4 -->

# Phase 4 PRD — Lid Movement (Expressive Output)

**Phase goal:** Complete a software-only TrashTalk interaction: detect → stop → play clip → animate lid → cooldown → resume.

**Prerequisites:** Phases 1–3 pass.  
**Phase output:** C++-driven lid commands synchronized with clip playback, fully integrated with the C++ FSM. Through Phase 4 the servo output is simulated; Phase 5 sends the same commands to the ESP32 servo.

## 1. User story

> When TrashTalk sees a demo object in autonomous mode, I want it to stop, play a funny sarcastic clip and move its lid like a talking mouth, then stop the animation and continue patrolling after a cooldown.

The goal is **fun, synchronized interaction**. Perfect lip synchronization and production-level polish are not requirements. **The robot has no face or LCD display**; the lid is the only expressive output.

## 2. Functional scope

### Required

- The mocking **audio path already exists from Phase 3**: C++ draws a clip from the shuffle bag and publishes `audio_request_id` + `clip_id`; `audio_service.py` plays it.
- C++ enters `MOCKING`, commands motors to STOP and starts the audio request.
- While `audio_status=PLAYING`, the C++ main loop alternates lid `OPEN`/`CLOSED` commands to create mouth-like motion.
- Clip playback and lid animation are **concurrent**, not executed as two sequential blocking tasks.
- After playback completion/error/timeout, C++ commands lid `CLOSED`, then enters `COOLDOWN`.
- Controller takeover interrupts the mocking sequence, cancels the audio request and invalidates the old completion.
- TELEOP may submit a manual `say recorded` (next bag clip) or `say <clip_id>` (explicit clip); an explicit ID **does not consume the bag**. Manual requests do not create a new autonomous object-detection event.

### Out of scope

- Speech synthesis (TTS). Voice is entirely **pre-recorded clips** selected by the C++ shuffle bag.
- **Face/LCD output: removed.** No `face_service.py`, no neutral/angry/talking face, no display window.
- Physical servo movement is **Phase 5**; Phase 4 logs/states stand in for the ESP32 servo.
- Final ESP32 bridge, motor driver integration and sonar telemetry are Phase 5.
- Speech-to-text, natural conversation, cloud LMM/Gemini verification, dynamically generated insults.
- Audio amplitude-based, phoneme-level or frame-perfect lip sync.

## 3. Proposed service architecture

```text
C++ FSM (authoritative)
  │
  ├─ draw clip_id from shuffle bag (Phase 1/3 logic)
  ├─ STOP motors
  ├─ increment audio_request_id; write clip_id          (Phase 3 contract)
  ├─ lid animator: alternate lid CLOSED/OPEN while playing
  │
  └─ shared-memory fields (Phase 3)
       ├── Python audio_service.py        (already working)
       │     └─ aplay clip through the USB speaker, updates audio_status + completed ID
       └── lid_mode (0 closed / 1 open)   (optional observer; C++ is authoritative)

Playback completion/error/timeout → C++ FSM → lid CLOSED → COOLDOWN
```

**Key ownership:** Python handles clip playback only; C++ decides **when** playback and lid motion begin/end. In Phase 5 the serial bridge consumes C++ lid/motor commands and sends them to the ESP32; Python must not directly write to servo hardware.

## 4. Clip tone and content

Clips are recorded once and listed in `config/clips.csv` (Phase 3). Guidelines for recording the set (5–8 clips):

- Short sarcastic lines in the demo language (examples of the intended tone):
  - `WOI! Ada sampah di depan! Dipungut dong, manusia!`
  - `Halo? Itu sampah bukan pajangan, ya!`
  - `Aku tempat sampah, bukan penonton kemalasanmu!`
- Avoid slurs or targeting people based on protected characteristics; the intended tone is silly, not abusive.
- Keep each clip short (roughly 2–4 s) so the FSM cycle stays snappy; `duration_ms` in the manifest drives the per-clip timeout.

## 5. Lid servo contract

The physical output is a single hobby servo on the ESP32 (GPIO32, 50 Hz, 500–2400 µs, command range 0–180°). The command range is not the mechanically safe range; the safe range must be calibrated on the real lid.

| Symbol | Suggested value | Meaning |
|---|---:|---|
| `LID_CLOSED_DEG` | 20° | Resting/closed lid |
| `LID_OPEN_DEG` | 80° | Fully open for a talking beat |
| `LID_SPEAKING_TOGGLE_MS` | 300 ms | Toggle interval (250–400 ms) while `audio_status=PLAYING` |

Rules:

- **`SPEAKING` is a behavior, not a persistent servo angle.** It means alternating `LID_CLOSED_DEG` and `LID_OPEN_DEG` every 250–400 ms while audio is playing.
- Angles are configuration, not constants in the FSM. Clamp every command to the calibrated safe range; do not assume 0–180° is mechanically safe.
- The ESP32 firmware starts the servo at **90°**. This may be neither CLOSED nor OPEN. The Phase 5 bridge must command `LID_CLOSED_DEG` as soon as the serial link is ready, or the firmware start angle must be changed.
- The servo has **no position feedback and no firmware failsafe**. C++ tracks the last commanded angle; every exit from `MOCKING` or TELEOP speech explicitly sends `CLOSED`.
- Lid updates are event/timer-driven (every 250–400 ms while speaking), not a 20 Hz command stream.
- If the lid is mechanically blocked, do not repeatedly drive against the stop; log the condition and keep the FSM responsive.

## 6. Lid behavior

| Situation | Lid | Motor |
|---|---|---|
| IDLE | CLOSED | PATROL (if safe) |
| New object / enter MOCKING | CLOSED → OPEN | STOP |
| Audio PLAYING | Toggle OPEN/CLOSED about every 250–400 ms | STOP |
| DONE / ERROR / CANCELED | CLOSED | STOP during cleanup |
| COOLDOWN | CLOSED | STOP |
| TELEOP | CLOSED unless speaking | Manual command, subject to front-sonar safety |

The source proposal expects the robot to return to patrol after cooldown. To keep behavior unambiguous in this PRD, **motors remain STOP during COOLDOWN** and start patrolling when returning to `IDLE`.

**Animation timing:** Use the C++ state update clock or a dedicated light worker—not `sleep()` inside `RobotController::update()`. Clip durations are known from the manifest, but completion is still driven by `audio_status` plus the per-clip timeout (`duration_ms + 3 s`), not by assuming every clip plays exactly on time.

## 7. Requirements

| ID | Requirement |
|---|---|
| P4-R01 | Only one active audio request plays at a time. |
| P4-R02 | Autonomous mocking always stops movement before requesting playback. |
| P4-R03 | Lid animation must not block the C++ FSM or the audio service. |
| P4-R04 | Lid output updates during the playback interval and only while `audio_status=PLAYING`. |
| P4-R05 | On completion, the lid returns to CLOSED. |
| P4-R06 | Error and timeout follow the same cleanup path as normal completion. |
| P4-R07 | On controller takeover, cancel current playback if possible, close the lid and ignore stale responses. |
| P4-R08 | An object remaining in the camera view cannot create repeated mocking while current playback or cooldown is active. |
| P4-R09 | A new request has its own ID; outputs from prior requests cannot terminate the current one. |
| P4-R10 | Lid toggling runs only while `audio_status=PLAYING`, driven by the C++ clock. |
| P4-R11 | A manual TELEOP `say recorded` / `say <id>` uses the same worker and produces no automatic IDLE transition; an explicit ID does not consume the bag. |
| P4-R12 | Lid angles are configurable and clamped to the calibrated safe range. |
| P4-R13 | On startup and whenever the serial link becomes ready (Phase 5), the lid is commanded to CLOSED. |

## 8. Special case: manual speech in TELEOP

For simple terminal teleoperation, accept `say recorded` (next clip from the bag) and `say <clip_id>` when TELEOP is active. C++ writes a new request ID + clip ID, then leaves the FSM in TELEOP. A `manual_speech_active` flag can drive lid animation without transitioning into autonomous MOCKING. If another `say` arrives before the first finishes, reject it with `BUSY` (simplest policy). C++ remains owner of manual motion commands; whether manual motion is allowed during speech is configurable. **Demo default: temporarily command STOP while manual speech is active.**

The web controller (Phase 1.5A) can send the same high-level command to the C++ program through its existing API.

## 9. Fault and recovery cases

- **Audio device unavailable:** Phase 3 error path — `audio_status=ERROR`, mock backend can still demonstrate the full software flow.
- **USB speaker unplugged:** `aplay` exits non-zero; the worker publishes `ERROR`; C++ closes the lid and leaves MOCKING through the error/timeout path.
- **Controller connects mid-clip:** Cancel request and stop immediately; delayed `DONE` is ignored; lid CLOSED.
- **Vision keeps detecting the same item:** No new event until a debounced absence re-arms detection.
- **Lid becomes stuck OPEN or blocked:** Every exit from MOCKING/TELEOP speech explicitly sends `CLOSED` and logs it. The servo has no feedback, so a blocked lid cannot be detected automatically.
- **ESP32 resets during a mock (Phase 5):** The firmware starts at 90°; the bridge re-sends CLOSED and the current lid state when the link recovers.

## 10. End-to-end acceptance tests

| Test | Procedure | Pass condition |
|---|---|---|
| P4-T01 | Put target in camera view during IDLE | C++ logs `IDLE → MOCKING` once and STOP |
| P4-T02 | Allow valid playback to run | Clip is audible through the USB speaker and lid output toggles during playback |
| P4-T03 | Clip ends naturally | `audio_completed_id` matches; lid closed; enters COOLDOWN |
| P4-T04 | Keep target visible through cooldown | No automatic repeated clip |
| P4-T05 | Remove then reintroduce target after cooldown | Exactly one new mocking sequence |
| P4-T06 | Connect manual controller during playback | C++ enters TELEOP, cancels clip and outputs STOP/closed |
| P4-T07 | Deliver old completion after cancel | Current TELEOP FSM remains unchanged |
| P4-T08 | Kill audio process mid-playback | Per-clip timeout/error cleanup, no permanent MOCKING state |
| P4-T09 | Remove audio device/use mock backend | Software-only integration still completes with predictable state transitions |
| P4-T10 | In TELEOP, submit `say recorded` | One clip plays from the bag; no autonomous object-triggered transition |
| P4-T11 | Submit `say <id>` then run autonomous mocks | Explicit ID did not consume the bag; bag order unaffected |
| P4-T12 | Submit second `say` while one is active | The second is rejected as `BUSY` (no accidental overlap) |
| P4-T13 | Simulate obstacle while mocking | C++ motor output stays STOP; no patrol motion during active playback |
| P4-T14 | Set a narrow calibrated lid range and animate | Every commanded angle stays inside the range; no 0–180° assumption |
| P4-T15 | Start the system, then take over and leave | Lid is CLOSED at startup and after every exit; no face process is required |

## 11. Demonstration script

```text
1. Start C++ controller + vision/audio workers.
2. Verify IDLE mock patrol and a closed lid.
3. Place high-contrast demo object in the designated floor region.
4. Observe stable detection, C++ STOP, sarcastic clip and lid toggle.
5. Let playback finish: lid closes, cooldown begins.
6. Leave same object in place: confirm no repeated clip.
7. Remove object; reintroduce after cooldown: confirm a new mock is possible.
8. Connect TELEOP; use simulated directional commands and optional `say recorded`.
```

## 12. Definition of done

The complete software system runs end-to-end without ESP32 wiring. Detection, C++ state transitions, pre-recorded audio playback and simulated lid animation work together. Repeated detection, canceled clips and service failures recover predictably. The project is then ready for **Phase 5 hardware integration**, which sends the same lid/motor state to the ESP32 over USB serial.

## 13. Deliverables

- C++ lid animator driven by the FSM clock, with configurable CLOSED/OPEN angles and toggle interval.
- C++ update to publish lid state (`lid_mode`) and handle timed lid toggling.
- `python/audio_service.py` — from Phase 3, unchanged except the configurable ALSA device.
- Configuration for audio backend/device, clip tone guidelines, lid angles, animation rate and cooldown.
- `tests/demo_scenarios.md` with executed results from P4-T01 to P4-T15.
- A short demo video or log showing the full interaction (produced by the student, not included in this PRD).

---

<!-- PHASE 5 -->

# Phase 5 PRD — ESP32 Hardware Integration

**Phase goal:** Replace the mocked hardware backend with the real ESP32 robot.

The firmware source of truth lives in [`../TrashTalk_esp32/`](../TrashTalk_esp32/) and is documented in its `README.md`. This phase adds the Raspberry Pi side only: a serial-backed `HardwareIface` that translates C++ motor/lid commands into `AA 55` binary frames and parses telemetry.

## Scope

- L298N differential drive, one lid servo (GPIO32), HC-SR04 front sonar, MPU6050 IMU.
- USB serial at 115200 baud, CRC16-CCITT, ~20 Hz telemetry.
- Motor keepalive at most every 100 ms; the firmware must never be left without a fresh command.
- Link loss or ESP32 reset: C++ publishes STOP and reports the link as unavailable; the ESP32 500 ms failsafe stops the motors. `0` means coast, not brake.
- Servo has no feedback and no firmware failsafe. On link start and after every exit from MOCKING/TELEOP speech, send the calibrated CLOSED angle. The firmware starts at 90 degrees, so the bridge must correct it.
- Invalid or stale sonar: do not authorize forward motion. The firmware currently repeats the last valid distance, so the bridge/protocol must expose validity.

## Wiring and geometry

Body: 40 cm long x 20 cm wide x 22 cm high. The front sonar is at the centre of the front face, 20 cm from the body centre and 10 cm from either side. Use a **25 cm** stop threshold (20 cm minimum) and resume patrol above **35 cm**. The robot is not safe to turn in place near walls: the worst-case front corner sweeps 41.2 cm when pivoting around the rear axle.

## Acceptance

- `./build/trashtalk --serial /dev/ttyUSB0` drives real motors and the lid from the FSM.
- Unplugging USB or resetting the ESP32 stops the robot and recovers without a C++ crash.
- Latency from C++ command to motor change is acceptable for the demo; no blocking serial read in `update()`.
- The demo speaker remains a USB device on the Raspberry Pi; it is not wired to the ESP32.
