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
