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
