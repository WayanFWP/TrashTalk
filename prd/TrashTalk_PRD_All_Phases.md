# TrashTalk — Complete PRD (Phases 1–4)

_Combined copy. The individual phase files are the editable sources._



---

<!-- MASTER PRD -->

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
- Print mock actions for speech, face and lid; no actual parallel Python execution yet.
- Accept `tts_done` and `tts_error` simulated events. Both must lead to cleanup and `COOLDOWN`.
- Use a steady-clock-based cooldown (default 5 seconds) before resuming `IDLE`.
- Model a TTS timeout (default 12 seconds) so an event that never completes cannot trap the FSM.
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
| `tts_done` | Current simulated TTS completes |
| `tts_error` | Current simulated TTS fails |
| `status` | Print state, latch, cooldown, speech ID and current motor command |
| `quit` | Stop motors and exit |

### Output

Log lines resemble:

```text
[STATE] IDLE
[EVENT] object_present=1
[STATE] IDLE -> MOCKING
[MOTOR] STOP
[TTS] request=1 mock phrase requested
[FACE] ANGRY
[LID] SPEAKING (mock)
[EVENT] tts_done request=1
[LID] CLOSED
[FACE] NEUTRAL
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
| P1-R06 | `tts_done`, `tts_error`, or speech timeout must close the lid, neutralize the face and enter `COOLDOWN`. |
| P1-R07 | Controller connection has priority over autonomous behavior; taking control during mocking cancels/invalidates the in-flight request and enters `TELEOP`. |
| P1-R08 | Controller disconnect immediately issues STOP and returns to `IDLE`. |
| P1-R09 | In TELEOP, a simulated obstacle closer than the configurable front threshold blocks `forward`. Other controls are demo-only; do not pretend the front sensor protects every direction. |
| P1-R10 | In IDLE, an obstacle inside the threshold commands STOP and a short simulated turn, then attempts patrol again when clear. |
| P1-R11 | Mock speaking commands carry a monotonically increasing `request_id`; a late completion for an older request is ignored. |
| P1-R12 | The FSM can be driven entirely from pre-recorded CLI event sequences for repeatable tests. |

## 6. Event and priority design

Inputs are processed in this order each `update()`:

1. Stop/avoid if simulated sensor reports immediate danger.
2. Apply controller connect/disconnect changes (higher priority than object detection).
3. Process completion, cancel or timeout of current mocked speech.
4. If in IDLE and eligible, consume **one** new object event.
5. Otherwise continue current state behavior.

**Suggested C++ responsibility split (not a mandated implementation):** `RobotController` owns FSM, `MockHardware` records motor/lid/face outputs, `InputAdapter` turns terminal lines into events, and `main` periodically calls `update()`.

## 7. State-transition table

| Current | Event / condition | Next | Required actions |
|---|---|---|---|
| START | Boot | IDLE | Reset outputs, print status |
| IDLE | New armed object present + no controller + cooldown inactive | MOCKING | STOP motor, latch object, issue mock TTS request |
| IDLE | Connect | TELEOP | STOP then accept manual commands |
| TELEOP | Disconnect | IDLE | STOP, clear last manual motion |
| MOCKING | TTS done/error/timeout | COOLDOWN | Close lid, neutral face, record cooldown start |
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

## 9. Definition of done

- All P1 acceptance tests pass in a terminal.
- No outside services or hardware required.
- Code builds with C++17, prints understandable state/event logs and exits cleanly.
- The developer can demonstrate the complete **logical** lifecycle from the command line.

## 10. Deferred to later phases

Phase 2 replaces mock Python response events with shared-memory acknowledgments. Phase 3 supplies stable camera object levels. Phase 4 supplies real audio, face preview and lid mock animation. UART, actual movement and physical safety belong to Phase 5 or later.



---

<!-- PHASE 2 -->

# Phase 2 PRD — C++ ↔ Python Shared-Memory Communication

**Phase goal:** Replace simulated Python events with working communication between a **nonblocking** C++ main controller and small Python worker processes.

**Prerequisite:** Phase 1 FSM passes its acceptance tests.  
**Phase output:** C++ FSM + Python stub workers communicating through one documented Linux shared-memory block.

## 1. User story

> As the developer, I want C++ to send speech requests and read camera/voice statuses without waiting for Python, so that the central FSM remains responsive even when a Python service is slow, late or unavailable.

## 2. Scope

**In scope:** Linux interprocess shared memory, a small binary data contract, short read/write locks, worker start/restart, detection level exchange, request IDs, completion IDs, cancellation, error and timeout handling, simple simulated Python workers.

**Not in scope:** Real camera frames, actual audio output, actual facial animation, physical STM32 UART, network-based message brokers, ROS.

## 3. Ownership and process model

```text
      ┌──────────────────────┐
      │ main (C++ process)   │
      │ controls FSM         │
      │ update: ~20 Hz       │
      └───────────┬──────────┘
                  │
    Linux mmap + flock, /dev/shm/trashtalk_v1
                  │
          ┌───────┴────────┐
          │                │
 ┌────────▼────────┐ ┌─────▼──────────┐
 │ vision_stub.py  │ │ tts_stub.py    │
 │ object level    │ │ acknowledge    │
 │ / heartbeat     │ │ speech request │
 └─────────────────┘ └────────────────┘
```

C++ is the sole owner of FSM state. Python never writes `robot_state`, `controller_connected`, `lid_mode` or `face_mode`. C++ never writes `object_present`, `vision_heartbeat` or `tts_status`. Each field has one logical owner, and **all reads and writes are protected by the same short-lived process lock**.

## 4. Chosen minimal IPC implementation

Use a **Linux shared-memory file mapped with `mmap()`**:

- Path: `/dev/shm/trashtalk_v1` (tmpfs on Linux; single machine only).
- Size: **512 bytes**, little-endian binary format.
- C++: `open`/`ftruncate`/`mmap`; Python: `open`/`mmap.mmap` and `struct`.
- Lock: `flock(fd, LOCK_EX)` for writes and `flock(fd, LOCK_SH)` for reads, released immediately after copying a snapshot.
- **Never** hold the lock while running OpenCV, TTS, `sleep`, terminal input, any external API or a blocking device operation.
- The C++ process initializes the block and is its lifecycle owner; Python connects to the existing block. Restart the C++ owner to reset the IPC session.

This is one simple implementation choice, not a claim that shared memory is mandatory or superior to sockets in general. It matches the architecture chosen for this project.

### Binary contract: v1

The first 64 bytes are **16 unsigned 32-bit integers**, followed by a fixed UTF-8 speech buffer. Offsets are **byte offsets** from the start of the mapped region. All integer values use little-endian (`<I` in Python). Suggested C++ representation is `std::uint32_t fields[16]` rather than a compiler-dependent packed struct.

| Byte offset | Field / type | Writer | Semantics |
|---:|---|---|---|
| 0 | `magic : uint32` | C++ init | Hex `0x4B4C5454` identifies protocol block |
| 4 | `version : uint32` | C++ init | Constant `1` |
| 8 | `cpp_heartbeat : uint32` | C++ | Increment every main-loop tick |
| 12 | `vision_heartbeat : uint32` | Vision Python | Increment after each processed camera/sample frame |
| 16 | `object_present : uint32` | Vision Python | `0` absent, `1` stable detection |
| 20 | `controller_connected : uint32` | C++ | `0` autonomous, `1` manual |
| 24 | `robot_state : uint32` | C++ | `0 IDLE`, `1 TELEOP`, `2 MOCKING`, `3 COOLDOWN` |
| 28 | `tts_request_id : uint32` | C++ | Monotonically increasing request number; `0` means none |
| 32 | `tts_completed_id : uint32` | TTS Python | ID of latest finished/failed/canceled request |
| 36 | `tts_status : uint32` | TTS Python | `0 idle`, `1 playing`, `2 done`, `3 error`, `4 canceled` |
| 40 | `tts_cancel_id : uint32` | C++ | Set to the active request ID to cancel it |
| 44 | `face_mode : uint32` | C++ | `0 neutral`, `1 angry`, `2 talking` |
| 48 | `lid_mode : uint32` | C++ | `0 closed`, `1 open` (mock until Phase 5) |
| 52 | `speech_text_length : uint32` | C++ | Number of valid UTF-8 bytes in buffer, `0…255` |
| 56 | `reserved_0 : uint32` | C++ init | `0` |
| 60 | `reserved_1 : uint32` | C++ init | `0` |
| 64–319 | `speech_text : bytes[256]` | C++ | UTF-8 phrase bytes; ignore bytes beyond `speech_text_length` |
| 320–511 | `reserved : bytes[192]` | C++ init | `0`; future use |

**No pointer values go into shared memory.** Pointers from one process are not meaningful in another. Python and C++ agree on byte lengths, field IDs and the above offsets.

## 5. Producer/consumer rules

### Vision → C++

1. Python writes `object_present` and increments `vision_heartbeat` while holding the lock.
2. C++ copies the shared block snapshot under lock, then releases lock.
3. C++ updates its Phase 1 latch based on the `object_present` **level**. Do not mock every time a heartbeat increments.
4. If `vision_heartbeat` hasn't changed for more than a configurable timeout (default 2 seconds), report `VISION_STALE` and treat object detection as unavailable; do **not** interpret old `1` data as a new event.

### C++ → TTS Python

1. C++ selects phrase, writes `speech_text`, `speech_text_length`, and increases `tts_request_id` **in one locked transaction**.
2. Python detects a request ID different from its last handled ID and copies the phrase while holding lock, then releases the lock.
3. Python writes `tts_status=1 (playing)` and asynchronously simulates processing (no blocking of C++).
4. On completion, Python atomically writes `tts_completed_id=<request_id>` and `tts_status=2 (done)`; use `3` for error.
5. C++ accepts completion **only when** `tts_completed_id == current_active_request_id`.
6. If TELEOP preempts MOCKING, C++ sets `tts_cancel_id` to the active request ID and invalidates it for the FSM immediately. Python eventually publishes canceled status; any delayed completion is ignored.

### Startup and restart behavior

- The C++ process creates/initializes the mapping with `magic`/`version=1` before Python workers start. A Python worker must refuse mismatching magic/version.
- TTS worker may start late. C++ will not freeze while waiting; a speech timeout returns FSM to COOLDOWN.
- If vision restarts and writes a new heartbeat, the controller can resume reading it.
- A freshly started TTS worker uses the currently shared request ID as its baseline unless the developer explicitly starts a new request, preventing replay of an old command.
- Since `flock` locks the mapped file descriptor, a process exit releases the lock automatically.

## 6. Requirements

| ID | Requirement |
|---|---|
| P2-R01 | C++ main loop continues ticking while Python simulates an 8-second speech request. |
| P2-R02 | No busy-waiting with 100% CPU just to detect a new shared-memory value; use a modest polling cadence (e.g. 20–50 ms). |
| P2-R03 | A request ID must increase once per new TTS request and must never be reused within a single running session. |
| P2-R04 | Python must not overwrite C++-owned fields and vice versa. |
| P2-R05 | All short shared-memory reads and writes use the same `flock` discipline. |
| P2-R06 | Invalid magic/version and malformed speech length are rejected and logged. |
| P2-R07 | A speech request must not be replayed due to repeated reads or a worker restart. |
| P2-R08 | C++ detects stalled camera updates and prevents stale object detection from retriggering mocking. |
| P2-R09 | Crashed or absent Python processes cannot freeze the robot's main loop. |
| P2-R10 | There is an explicit cancel path for controller takeover and an explicit timeout path for TTS failure. |

## 7. Development tasks

1. Add `SharedMemory` C++ wrapper with create/open, read snapshot, write selected fields and cleanup.
2. Add Python `ipc.py` with matching constants, offsets, locking helpers and validation.
3. Add `vision_stub.py` toggling `object_present` through timed simulated scenarios.
4. Add `tts_stub.py` that acknowledges and completes requests after a configurable simulated delay.
5. Replace Phase 1 manually typed `tts_done` with shared TTS completion when in integration mode. Keep the manual testing adapter available.
6. Make mock logs include request ID and relevant state.

## 8. Acceptance tests

| Test | Procedure | Pass condition |
|---|---|---|
| P2-T01 | Start C++ alone | FSM runs; missing Python is logged, no crash |
| P2-T02 | Start Python vision after C++ | C++ reads new stable object flags |
| P2-T03 | Simulate 8 s TTS request | C++ heartbeat continues increasing during wait |
| P2-T04 | Read same `tts_request_id` repeatedly | Python processes it once |
| P2-T05 | Force manual takeover during mock | C++ enters TELEOP, sends cancel, ignores stale completion |
| P2-T06 | Kill TTS worker while playing | C++ times out, cleans mock animation and keeps running |
| P2-T07 | Kill/restart vision worker | Heartbeat staleness detected; new updates resume without crash |
| P2-T08 | Send phrase with invalid oversized length | Worker refuses request safely |
| P2-T09 | Run 100 request/response cycles | Each request gets at most one accepted completion and no unintended double mocking |
| P2-T10 | Mismatched protocol version | Worker reports mismatch and does not corrupt fields |

## 9. Definition of done

C++ and Python exchange detection and speech events successfully using one shared-memory contract. A slow or crashed Python process cannot block `RobotController::update()`. All P2 tests pass before introducing actual OpenCV or TTS.

## 10. Technical guardrails

- This phase is **Linux-specific**. Windows simulation can keep using the Phase 1 console adapter.
- Shared memory is local IPC; do not use it to communicate with STM32 or a remote phone.
- Speech text is 255 **UTF-8 bytes maximum**, not necessarily 255 characters.
- Later enhancements (binary queues, message brokers, network controllers) are unnecessary for this toy demonstration.



---

<!-- PHASE 3 -->

# Phase 3 PRD — Python OpenCV Object Detection

**Phase goal:** Replace simulated camera inputs with an actual camera service that reports a **stable object-present flag** to the C++ FSM.

**Prerequisites:** Phases 1 and 2 pass.  
**Phase output:** `vision_service.py` using OpenCV and shared memory, validated in a predictable demo environment.

## 1. User story

> As a demonstrator, I want the robot to notice a visually distinctive item on the floor and notify the C++ controller once, without repeatedly mocking because the same item remains in view.

## 2. Important scope clarification

The source proposal calls for detecting objects on the floor and later verifying rubbish with Gemini/LMM. The **agreed toy version** does not identify all types of rubbish and does not call Gemini. This phase therefore detects **selected demo targets** under controlled floor, lighting and camera conditions. A simple OpenCV image-processing pipeline cannot reliably identify any arbitrary object as rubbish while the camera moves.

For a quick, testable implementation, choose a **high-contrast demo object**, such as a brightly colored bottle or wrapper, and detect it in a region of interest (ROI) corresponding to the floor. Other objects may be ignored or mistaken for the target; that limitation is documented, not concealed.

## 3. Functional requirements

| ID | Requirement |
|---|---|
| P3-R01 | Open the camera and process frames in a loop independent of C++ main FSM. |
| P3-R02 | Optionally resize frames to a manageable resolution (default target: 640×480 or lower if needed). |
| P3-R03 | Restrict detection to a configurable lower-frame ROI intended to cover the floor area. |
| P3-R04 | Use a simple configurable OpenCV method (initially HSV color mask + contour size filter) suitable for the chosen demo object. |
| P3-R05 | Mark `raw_detected=1` only when a candidate contour meets minimum area and any chosen shape/ROI criteria. |
| P3-R06 | Convert raw detections to a **debounced** `object_present` level, not one event per frame. |
| P3-R07 | Write `object_present` and increment `vision_heartbeat` under the shared lock after each frame decision. |
| P3-R08 | Offer a debug preview drawing ROI, bounding box and status text; allow preview to be disabled for headless Pi. |
| P3-R09 | Log camera-open failure and exit cleanly; C++ handles stale vision heartbeat rather than getting stuck. |
| P3-R10 | Object persistence or one-frame tracking loss must not generate a repeated mock after cooldown. |

## 4. Detection pipeline

```text
Camera frame
  → resize (optional)
  → crop floor ROI
  → BGR-to-HSV
  → threshold chosen target color
  → basic morphology (optional)
  → find external contours
  → filter by minimum contour area
  → raw_detected (bool)
  → debounce / latch
  → shared object_present (0 or 1)
  → C++ FSM performs MOCKING decision
```

No navigation commands originate from OpenCV. It reports information only; **C++ decides what to do**.

## 5. Debounced level logic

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

publish(object_present, increment_vision_heartbeat=True)
```

This addresses single-frame flicker. It does **not** give the object a permanent identity; after genuinely leaving the field of view and returning, it can be treated as a new event. That is acceptable for this toy.

## 6. Runtime behavior by robot mode

| C++ FSM state | Python camera service | C++ reaction |
|---|---|---|
| IDLE | Capture and publish debounced flag | Newly armed object can start MOCKING |
| MOCKING | May continue capture/publish | Must not retrigger while active |
| COOLDOWN | May continue capture/publish | Suppress mocking until cooldown ends |
| TELEOP | May continue capture/publish | Ignore autonomous mock triggers |

Keeping the camera running independently is simpler than stopping/reopening the camera on every transition. No ROS coordination is needed.

## 7. Configuration

```text
CAMERA_INDEX          default 0 (or actual Pi camera device/pipeline)
FRAME_WIDTH           default 640
FRAME_HEIGHT          default 480
TARGET_FPS            initial target 10; tune to hardware
ROI_Y_START_RATIO     default 0.50
HSV_LOWER, HSV_UPPER  calibrated for the chosen demo object
MIN_CONTOUR_AREA      calibrated against resolution and target distance
DETECT_FRAMES         default 3
CLEAR_FRAMES          default 5
SHOW_PREVIEW          true on desktop, false on headless Pi
```

Treat FPS as a prototype goal, not a performance guarantee for every Raspberry Pi configuration. Camera Module 3 may require an appropriate camera backend rather than `cv2.VideoCapture(0)`; test the available camera stack before demo day.

## 8. Acceptance tests

| Test | Setup | Pass condition |
|---|---|---|
| P3-T01 | Camera on, empty controlled floor | `object_present` stays `0` in most frames |
| P3-T02 | Place the selected demo target in ROI | Debounced `object_present` becomes `1` |
| P3-T03 | Keep target stationary for 30 s | One stable `1` level; C++ triggers no repeated mocking |
| P3-T04 | Cover target for 1–2 frames | Output does not drop to `0` if `CLEAR_FRAMES=5` |
| P3-T05 | Remove target for at least 5 frames | Output returns to `0`, rearming future detection |
| P3-T06 | Place target again after cooldown | One new mock trigger is possible |
| P3-T07 | Connect controller with target visible | Robot remains in TELEOP; no autonomous mock trigger |
| P3-T08 | Disconnect camera | Vision worker reports failure; C++ detects heartbeat timeout |
| P3-T09 | Perform 10 placements at known demo positions | **Development target:** at least 8/10 cause detection within a few processed frames |
| P3-T10 | Perform 10 no-target checks in demo conditions | **Development target:** no more than 2/10 false triggers |

Detection targets in tests are **proposed acceptance thresholds** for a college demonstration, not measured results. Report actual measured counts rather than presenting targets as achievements.

## 9. Deliverables and definition of done

- `python/vision_service.py` reads the real camera and uses `python/ipc.py` from Phase 2.
- A configuration file or constants allow calibrating target color and ROI without editing core logic.
- A short test log or video demonstrates stable detection and absence rearming.
- Existing C++ mode switches and cooldown still work without code changes to the Python vision algorithm.

## 10. Known limitations

- A moving camera changes the visible background and light conditions; tune and demonstrate under conditions where this detector is reliable.
- HSV masks detect appearance, not semantics; the detected item is not necessarily rubbish.
- A single camera ROI cannot guarantee robust depth, obstacle clearance or collision prevention.
- Tracking distinct objects is **not** required. This is deliberate scope control to keep the project manageable.



---

<!-- PHASE 4 -->

# Phase 4 PRD — Mocking Voice, Face Animation and Lid Movement

**Phase goal:** Complete a software-only TrashTalk interaction: detect → stop → speak → animate → cooldown → resume.

**Prerequisites:** Phases 1–3 pass.  
**Phase output:** Working Python voice service, visible animated face, and C++-driven simulated lid commands, fully integrated with the C++ FSM.

## 1. User story

> When TrashTalk sees a demo object in autonomous mode, I want it to stop, say a funny sarcastic line, make an expressive face and shake its lid like a mouth, then stop all animations and continue patrolling after a cooldown.

The goal is **fun, synchronized interaction**. Perfect lip synchronization, realistic facial emotion, generated comedy and production-level speech recognition are not requirements.

## 2. Functional scope

### Required

- C++ chooses a phrase from a short predefined phrase list.
- C++ enters `MOCKING`, commands simulated motors to STOP and sends one speech request with a unique ID.
- Python receives the request from shared memory and speaks the text via a configurable TTS backend.
- Python publishes `PLAYING`, `DONE`, `ERROR`, or `CANCELED` with the matching request ID.
- Face rendering shows at least **NEUTRAL**, **ANGRY** and **TALKING** expressions.
- During active speech, the C++ main loop alternates simulated lid `OPEN`/`CLOSED` commands to create mouth-like motion.
- Speech, face animation and lid simulation are **concurrent**, not executed as three sequential blocking tasks.
- After speech completion/error/timeout, C++ commands lid CLOSED, face NEUTRAL, then enters COOLDOWN.
- Controller takeover interrupts the autonomous mocking sequence and invalidates the old TTS completion.
- TELEOP may submit an optional manual `say <text>` phrase via CLI; this does not create a new autonomous object-detection event.

### Out of scope

- Physical servo movement or final STM32 firmware; Phase 4 logs/state changes stand in for hardware outputs.
- Real LCD wiring; face can be shown in a desktop preview/window and connected to a screen later.
- Speech-to-text, natural conversation, cloud LMM/Gemini verification, dynamically generated insults.
- Audio amplitude-based, phoneme-level or frame-perfect lip sync.

## 3. Proposed service architecture

```text
C++ FSM (authoritative)
  │
  ├─ select preset phrase / manual phrase
  ├─ STOP mock motors
  ├─ increment tts_request_id; write speech_text
  ├─ face_mode = ANGRY / TALKING
  ├─ periodically alternate lid_mode OPEN/CLOSED while speaking
  │
  └─ shared-memory fields (Phase 2)
       ├── Python tts_service.py
       │     ├─ reads request and cancel IDs
       │     ├─ starts nonblocking speech subprocess
       │     └─ updates tts_status + completed ID
       └── Python face_service.py
             └─ renders face from C++ face_mode

TTS completion/error/timeout → C++ FSM → lid CLOSED, face NEUTRAL → COOLDOWN
```

**Key ownership:** Python handles audio playback and face pixels; C++ decides **when** those actions begin/end and when the lid should move. The later STM32 interface will consume C++ lid/motor commands; Python should not directly write to servo hardware.

## 4. Phrase selection

Start with 5–8 fixed phrases. Examples:

- `WOI! Ada sampah di depan! Dipungut dong, manusia!`
- `Halo? Itu sampah bukan pajangan, ya!`
- `Aku tempat sampah, bukan penonton kemalasanmu!`
- `Sampahnya keliatan tuh! Ayo dibuang!`
- `Serius? Sampahnya mau dibiarkan jadi dekorasi?`

Each phrase must fit the Phase 2 speech buffer (at most **255 UTF-8 bytes**). Phrase selection can be round-robin or random; both are acceptable. Avoid slurs or targeting people based on protected characteristics; the intended tone is silly, not abusive.

## 5. TTS worker contract

Choose one simple implementation for the demo:

- **Default:** Python `subprocess.Popen()` invokes a local installed voice engine such as `espeak-ng`.
- **Mock option:** A test backend simulates playback duration, without a speaker.
- **Future option:** Another Python TTS library or cloud API may be substituted **without changing the C++ FSM**.

### Workflow

1. Read a new `tts_request_id` and associated phrase under lock.
2. Release the lock, set `tts_status=PLAYING`, and launch the backend.
3. Poll the subprocess without blocking the C++ process; detect normal exit, error or cancel request.
4. When finished, write `tts_completed_id=request_id` and final status atomically under lock.
5. Never send duplicate completion events for one request.
6. If C++ sends `tts_cancel_id`, stop that subprocess (when possible) and publish `CANCELED`.

C++ must **not** assume that a process becoming `DONE` means a physical servo has finished moving; it must explicitly command lid CLOSED and allow a small configurable settle interval if needed before resuming simulated patrol. No real-servo precision is tested in this phase.

## 6. Face and lid behavior

| Situation | Face | Lid | Mock motor |
|---|---|---|---|
| IDLE | NEUTRAL | CLOSED | PATROL (if safe) |
| New object / enter MOCKING | ANGRY | CLOSED → OPEN | STOP |
| TTS currently PLAYING | TALKING animation (e.g., alternate mouth shapes) | Toggle OPEN/CLOSED about every 250–400 ms | STOP |
| TTS DONE / ERROR / CANCELED | NEUTRAL | CLOSED | STOP during cleanup |
| COOLDOWN | NEUTRAL | CLOSED | May resume mock patrol after cleanup according to FSM policy |
| TELEOP | NEUTRAL unless speaking | CLOSED unless speaking | Manual command, subject to mock safety |

The source proposal expects the robot to return to patrol after cooldown. To keep behavior unambiguous in this PRD, **motors remain STOP during COOLDOWN** and start patrolling when returning to `IDLE`.

**Animation timing:** Use the C++ state update clock or a dedicated light worker—not `sleep(5)` inside `RobotController::update()`. TTS duration is not known in advance; use actual completion status plus a timeout rather than assuming every phrase lasts exactly five seconds.

## 7. Requirements

| ID | Requirement |
|---|---|
| P4-R01 | Only one active TTS request plays at a time. |
| P4-R02 | Autonomous mocking always stops movement before requesting speech. |
| P4-R03 | TTS playback must not block the C++ FSM or Python vision service. |
| P4-R04 | Face preview and lid output update during the same speech interval. |
| P4-R05 | On speech completion, both outputs return to neutral/closed. |
| P4-R06 | TTS error and timeout follow the same cleanup path as normal completion. |
| P4-R07 | On controller takeover, cancel current speech if possible, neutralize face, close lid and ignore stale responses. |
| P4-R08 | An object remaining in the camera view cannot create repeated mocking while current speech or cooldown is active. |
| P4-R09 | A new request has its own ID; outputs from prior requests cannot terminate the current one. |
| P4-R10 | The TTS backend is swappable; a no-speaker mock mode supports automated testing. |
| P4-R11 | A manual TELEOP `say` request uses the same worker and produces no automatic IDLE transition. |

## 8. Special case: manual speech in TELEOP

For simple terminal teleoperation, accept `say <phrase>` when TELEOP is active. C++ writes a new request ID + phrase, then leaves the FSM in TELEOP. A `manual_speech_active` flag can drive face/lid animation without transitioning into autonomous MOCKING. If another `say` arrives before the first finishes, reject it with `BUSY` (simplest policy). C++ remains owner of manual motion commands; whether manual motion is allowed during speech is configurable. **Demo default: temporarily command STOP while manual speech is active.**

A future web controller can send the same high-level command to the C++ program; building the UI is not a Phase 4 requirement.

## 9. Fault and recovery cases

- **No speech engine installed:** Print a clear error, publish TTS `ERROR`, clean up animation and enter cooldown.
- **Speaker unavailable:** Same error path; mock backend can still demonstrate the full software flow.
- **Python worker crashes:** C++ TTS timeout recovers. The FSM must not freeze.
- **Controller connects mid-sentence:** Cancel request and stop mock immediately; delayed `DONE` is ignored.
- **Vision keeps detecting the same item:** No new event until a debounced absence re-arms detection.
- **Phase 4 lid mock becomes stuck OPEN:** Every exit from MOCKING/TELEOP speech explicitly sends `CLOSED` (and logs it).

## 10. End-to-end acceptance tests

| Test | Procedure | Pass condition |
|---|---|---|
| P4-T01 | Put target in camera view during IDLE | C++ logs `IDLE → MOCKING` once and STOP |
| P4-T02 | Allow valid speech to run | Voice is audible, face changes and lid output toggles during playback |
| P4-T03 | Speech ends naturally | `tts_completed_id` matches; face neutral, lid closed, enters COOLDOWN |
| P4-T04 | Keep target visible through cooldown | No automatic repeated phrase |
| P4-T05 | Remove then reintroduce target after cooldown | Exactly one new mocking sequence |
| P4-T06 | Connect manual controller during speech | C++ enters TELEOP, cancels speech and outputs STOP/neutral/closed |
| P4-T07 | Deliver old completion after cancel | Current TELEOP FSM remains unchanged |
| P4-T08 | Kill speech process mid-playback | Timeout/error cleanup, no permanent MOCKING state |
| P4-T09 | Remove audio device/use mock backend | Software-only integration still completes with predictable state transitions |
| P4-T10 | In TELEOP, submit `say Hello` | One spoken line; no autonomous object-triggered transition |
| P4-T11 | Submit second `say` while one is active | The second is rejected as `BUSY` (no accidental overlap) |
| P4-T12 | Simulate obstacle while mocking | C++ motor output stays STOP; no patrol motion during active speech |

## 11. Demonstration script

```text
1. Start C++ controller + Python vision/TTS/face workers.
2. Verify neutral face and IDLE mock patrol.
3. Place high-contrast demo object in the designated floor region.
4. Observe stable detection, C++ STOP, mocking phrase, talking face, lid toggle.
5. Let TTS finish: face returns neutral, lid closes, cooldown begins.
6. Leave same object in place: confirm no repeated insult.
7. Remove object; reintroduce after cooldown: confirm a new mock is possible.
8. Connect TELEOP; use simulated directional commands and optional manual `say`.
```

## 12. Definition of done

The complete four-phase software system runs end-to-end without STM32 wiring. Video/image detection, C++ state transitions, voice playback, visual face and simulated lid animation work together. Repeated detection, canceled speech and service failures recover predictably. The project is now ready for a **separate hardware-integration phase**, which is **not covered by this PRD pack**.

## 13. Deliverables

- `python/tts_service.py` — asynchronous speech playback, error and cancel handling.
- `python/face_service.py` — face preview/window driven by shared state.
- C++ update to publish lid/face state and handle timed lid toggling.
- Configuration for speech engine, phrases, face/lid update rate and cooldown.
- `tests/demo_scenarios.md` with executed results from P4-T01 to P4-T12.
- A short demo video or log showing the full interaction (produced by the student, not included in this PRD).

