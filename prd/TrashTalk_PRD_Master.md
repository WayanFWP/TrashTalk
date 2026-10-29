# Product Requirements Document — TrashTalk (Master)

**Version:** 1.0 | **Scope:** Phases 1–4 | **Type:** College toy-robot prototype

## 1. Product overview

TrashTalk is a small mobile toy robot that patrols an area, notices a demo object on the floor, **stops**, speaks a sarcastic line, displays an expressive face, and moves its lid like a talking mouth. The robot can also be switched into a manually controlled mode. It is intended as an entertaining, interactive demonstration—not a reliable commercial trash classifier, autonomous cleaner or advanced navigation platform.

The source proposal describes a more ambitious pipeline (OpenCV initial detection → approach object → Gemini/LMM rubbish verification → generated mocking text → TTS, face, lid and cooldown). The implementation **agreed during planning** is simpler: detect a suitable object in a controlled demo area and speak **predefined** lines. These PRDs deliberately document the simplified implementation rather than silently claiming it meets the original Gemini-verification feature.

## 2. Product goals and boundaries

### Must deliver by the end of Phase 4

1. A C++17 program that owns all high-level robot states and transitions.
2. A responsive main loop that never waits synchronously for computer vision or speech to finish.
3. Separate Python services that exchange state with the C++ controller using Linux shared memory.
4. OpenCV detection of **selected, visually distinct demo objects** within a floor region, with debounce/latch handling to avoid repeated triggers.
5. A completed mocking sequence: **stop simulated motors → speak → animate face/lid in parallel → completion event → cooldown → return to idle**.
6. Console-simulated TELEOP mode with higher priority than an autonomous mocking sequence.
7. A full end-to-end **software-only** demo on a Linux development machine or Raspberry Pi, with hardware outputs mocked.

### Explicitly out of scope through Phase 4

- Real STM32 UART integration, motor driver firmware, ultrasonic sensor reading, or physical servo movement.
- Production-grade obstacle avoidance; obstacle-distance values are simulated for now.
- ROS/ROS 2, SLAM, navigation mapping, object tracking and path planning.
- Gemini/LMM verification, trash/non-trash classification, dynamic AI-generated insults.
- Production-ready wireless teleoperation UI; console inputs simulate controller connection and movement.
- Guaranteed recognition of arbitrary rubbish or safety-critical collision avoidance.

## 3. System architecture

```text
                         Raspberry Pi / Linux
 ┌─────────────────────────────────────────────────────────┐
 │                C++17 ROBOT CONTROLLER                   │
 │  FSM, events, controller priority, mocked motor output  │
 └──────────────────────┬──────────────────────────────────┘
                        │ mmap shared memory + flock lock
              ┌─────────┴──────────┐
              │                    │
     ┌────────▼────────┐  ┌────────▼──────────────────────┐
     │ Python OpenCV   │  │ Python speech / face services │
     │ floor ROI,      │  │ predefined text, TTS status, │
     │ debounce        │  │ animated face                │
     └─────────────────┘  └───────────────────────────────┘
                        │
              mocked hardware interface
                        │
               Future Phase 5 only:
              Raspberry Pi UART → STM32
              motors / ultrasonic / lid
```

**Ownership rule:** C++ is the single authority for robot state, movement, servo requests and mode transitions. Python produces **information and media** (vision state, TTS completion, face rendering), not autonomous movement commands. Shared memory is a communication mechanism, **not** an event queue by itself; software detects changes by comparing counters, status or latched values.

## 4. Primary behavior

### Autonomous / idle

```text
START → IDLE/patrol (simulated)
       ├─ simulated obstacle close → stop/rotate (simulated) → patrol
       ├─ stable object appears → MOCKING
       │     → stop movement
       │     → submit TTS request
       │     → face and lid animate during playback
       │     → TTS completed / failed / timed out
       │     → face neutral + lid closed
       │     → COOLDOWN (default 5 s)
       │     → IDLE
       └─ controller takes priority → TELEOP
```

### Manual / teleop

```text
Controller connects → safely stop autonomous output → TELEOP
TELEOP: user commands simulated forward/back/left/right/stop; mock front-ultrasonic safety may block forward motion.
Controller disconnects → stop → IDLE.
Manual speech request → speech service; does not hand control to autonomous detection.
```

**Priority order:** (1) simulated safety stop, (2) manual controller takeover, (3) completion/cancel/timeout of an active speech request, (4) camera detection, (5) default patrol. No detection event may bypass a higher-priority transition.

## 5. FSM contract

| State | Meaning | Primary exit conditions |
|---|---|---|
| `IDLE` | Autonomous patrol / scan (includes simple simulated obstacle avoidance) | Controller connects → `TELEOP`; debounced new object + eligible → `MOCKING` |
| `TELEOP` | Manual commands, mock safety checks | Controller disconnects → `IDLE` |
| `MOCKING` | Stationary; coordinated voice/face/lid | Speech completed/error/timeout → `COOLDOWN`; controller takeover → `TELEOP` |
| `COOLDOWN` | Suppress immediate repeat | Timer expired → `IDLE`; controller connects → `TELEOP` |

`MOCKING` must have a timeout; a missing Python callback must never trap the FSM indefinitely. A completed request is valid **only if its request ID matches the currently active one**. A persistent `object_present=true` must not cause multiple triggers; it can re-arm only after stable absence.

## 6. Technology decisions

| Layer | Decision | Rationale |
|---|---|---|
| Main program | C++17 / CMake | Developer preference and centralized FSM |
| Python runtime | Python 3 | Convenient OpenCV, TTS and display integration |
| IPC | `/dev/shm/trashtalk_v1`, `mmap`, short `flock`-protected reads/writes | Minimal Linux-specific shared-memory contract |
| Vision | OpenCV HSV or controlled-scene segmentation | Low effort, sufficient for predictable demo conditions |
| TTS | Local TTS backend such as `espeak-ng`, launched asynchronously by Python | Works without Gemini credentials or network; mock backend for testing |
| Face | Python/OpenCV-drawn face window or display preview | Quick prototyping before LCD mounting |
| Lid / motion | C++ hardware abstraction mock (prints/states) | Real STM32 integration deferred |

## 7. Phase delivery map

| Phase | Objective | Concrete deliverable | Gate to continue |
|---|---|---|---|
| **1** | Make decisions correct | C++ console FSM and simulated event inputs | Mode changes, single mock, cooldown, safety simulation all pass |
| **2** | Connect independent processes | mmap shared memory, Python stub workers, request/completion IDs | Nonblocking C++ loop and restart/stale-response cases pass |
| **3** | Produce camera events | Python OpenCV detector, debounced `object_present` | Controlled-demo object detection and dropout recovery pass |
| **4** | Make robot expressive | Async voice, face, simulated lid motion, integrated software demo | Speech/face/lid run concurrently; FSM recovers from completion/failure |

## 8. Proposed code layout (end of Phase 4)

```text
trashtalk/
├── CMakeLists.txt
├── README.md
├── config/
│   └── settings.example.json
├── include/
│   ├── robot_controller.hpp
│   ├── event.hpp
│   ├── hardware_iface.hpp
│   └── shared_contract.hpp
├── src/
│   ├── main.cpp
│   ├── robot_controller.cpp
│   ├── mock_hardware.cpp
│   └── shared_memory.cpp
├── python/
│   ├── ipc.py
│   ├── vision_service.py
│   ├── tts_service.py
│   └── face_service.py
├── tests/
│   ├── fsm_tests.cpp
│   ├── ipc_smoke_test.py
│   └── demo_scenarios.md
└── docs/
    └── prd/
```

No need to create empty future-phase files at the start: implement this layout incrementally.

## 9. End-to-end acceptance scenarios

| ID | Scenario | Expected result |
|---|---|---|
| E01 | Boot with no controller | Enters IDLE, mock patrol active |
| E02 | Controller connects | Enters TELEOP; autonomous mocking does not trigger |
| E03 | Stable demo object in IDLE | Exactly one mocking request; motor output STOP |
| E04 | Object persists throughout speech and cooldown | No repeated mocking |
| E05 | Speech completes | Face neutral, lid closed, cooldown, then IDLE |
| E06 | Speech service crashes or never responds | Timeout resets animation and allows recovery |
| E07 | Controller connects during mocking | Current speech is canceled/invalidated; TELEOP gets control |
| E08 | Stale old TTS completion arrives | Ignored; must not change current FSM state |
| E09 | Python camera process stops | C++ keeps running; no new detection event from stale data |
| E10 | Simulated ultrasonic distance falls below threshold | Motion STOP before avoid/turn or disallowed forward command |

## 10. Nonfunctional requirements

- **Responsiveness (development target):** C++ `update()` runs approximately every 50 ms, with no synchronous calls to OpenCV or speech playback. This is a *software target*, not a hard real-time guarantee.
- **Durability:** All Python workers may start late, exit and restart without forcing a C++ crash.
- **Observability:** Every state transition and important event is logged with timestamp and request ID where applicable.
- **Demo safety:** At transitions to MOCKING or TELEOP and when sensor readings are invalid, publish a STOP command to the **mock** motor interface; actual physical safety is not claimed until hardware testing.
- **Configuration:** Timeout, cooldown, debounce thresholds, demo object color and voice backend are configurable constants or settings.

## 11. Dependencies and source alignment

This PRD follows Sections C and D of `ETS_5023231064_TrashTalk.pdf` for dual operating modes, Pi/STM32 split, ultrasonic avoidance, audible teasing, LCD face, lid actuation and cooldown. The predefined-phrase / no-LMM version and the four-phase implementation plan are subsequent developer decisions. This distinction should be stated during project demonstrations and reporting.
