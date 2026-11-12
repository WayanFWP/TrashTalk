# Phase 4 PRD — Face Animation and Lid Movement

**Phase goal:** Complete a software-only TrashTalk interaction: detect → stop → play clip → animate → cooldown → resume.

**Prerequisites:** Phases 1–3 pass.  
**Phase output:** Visible animated face, and C++-driven simulated lid commands synchronized with clip playback, fully integrated with the C++ FSM.

## 1. User story

> When TrashTalk sees a demo object in autonomous mode, I want it to stop, play a funny sarcastic clip, make an expressive face and shake its lid like a mouth, then stop all animations and continue patrolling after a cooldown.

The goal is **fun, synchronized interaction**. Perfect lip synchronization, realistic facial emotion and production-level polish are not requirements.

## 2. Functional scope

### Required

- The mocking **audio path already exists from Phase 3**: C++ draws a clip from the shuffle bag and publishes `audio_request_id` + `clip_id`; `audio_service.py` plays it.
- C++ enters `MOCKING`, commands simulated motors to STOP and starts the audio request.
- Face rendering shows at least **NEUTRAL**, **ANGRY** and **TALKING** expressions.
- While `audio_status=PLAYING`, the C++ main loop alternates simulated lid `OPEN`/`CLOSED` commands to create mouth-like motion.
- Clip playback, face animation and lid simulation are **concurrent**, not executed as three sequential blocking tasks.
- After playback completion/error/timeout, C++ commands lid CLOSED, face NEUTRAL, then enters COOLDOWN.
- Controller takeover interrupts the mocking sequence, cancels the audio request and invalidates the old completion.
- TELEOP may submit a manual `say recorded` (next bag clip) or `say <clip_id>` (explicit clip); an explicit ID **does not consume the bag**. Manual requests do not create a new autonomous object-detection event.

### Out of scope

- Speech synthesis (TTS). Voice is entirely **pre-recorded clips** selected by the C++ shuffle bag.
- Physical servo movement or final STM32 firmware; Phase 4 logs/state changes stand in for hardware outputs.
- Real LCD wiring; face can be shown in a desktop preview/window and connected to a screen later.
- Speech-to-text, natural conversation, cloud LMM/Gemini verification, dynamically generated insults.
- Audio amplitude-based, phoneme-level or frame-perfect lip sync.

## 3. Proposed service architecture

```text
C++ FSM (authoritative)
  │
  ├─ draw clip_id from shuffle bag (Phase 1/3 logic)
  ├─ STOP mock motors
  ├─ increment audio_request_id; write clip_id          (Phase 3 contract)
  ├─ face_mode = ANGRY / TALKING
  ├─ periodically alternate lid_mode OPEN/CLOSED while playing
  │
  └─ shared-memory fields (Phase 3)
       ├── Python audio_service.py        (already working)
       │     └─ aplay clip, updates audio_status + completed ID
       └── Python face_service.py         (new in Phase 4)
             └─ renders face from C++ face_mode

Playback completion/error/timeout → C++ FSM → lid CLOSED, face NEUTRAL → COOLDOWN
```

**Key ownership:** Python handles face pixels (and clip playback from Phase 3); C++ decides **when** those actions begin/end and when the lid should move. The later STM32 interface will consume C++ lid/motor commands; Python should not directly write to servo hardware.

## 4. Clip tone and content

Clips are recorded once and listed in `config/clips.csv` (Phase 3). Guidelines for recording the set (5–8 clips):

- Short sarcastic lines in the demo language (examples of the intended tone):
  - `WOI! Ada sampah di depan! Dipungut dong, manusia!`
  - `Halo? Itu sampah bukan pajangan, ya!`
  - `Aku tempat sampah, bukan penonton kemalasanmu!`
- Avoid slurs or targeting people based on protected characteristics; the intended tone is silly, not abusive.
- Keep each clip short (roughly 2–4 s) so the FSM cycle stays snappy; `duration_ms` in the manifest drives the per-clip timeout.

## 5. Face service contract

- `face_service.py` reads `face_mode` from shared memory on the Phase 3 `ipc.py` helpers and renders:
  - `NEUTRAL` — plain face
  - `ANGRY` — angled brows / narrowed eyes
  - `TALKING` — animated mouth shapes while audio is playing
- Rendering is a desktop preview window (optional on the Pi display later); it must not block or crash the C++ FSM if the window cannot open.
- Face reacts to `face_mode` only; it never infers behavior from `audio_status` on its own — C++ stays authoritative.

## 6. Face and lid behavior

| Situation | Face | Lid | Mock motor |
|---|---|---|---|
| IDLE | NEUTRAL | CLOSED | PATROL (if safe) |
| New object / enter MOCKING | ANGRY | CLOSED → OPEN | STOP |
| Audio PLAYING | TALKING animation (e.g., alternate mouth shapes) | Toggle OPEN/CLOSED about every 250–400 ms | STOP |
| DONE / ERROR / CANCELED | NEUTRAL | CLOSED | STOP during cleanup |
| COOLDOWN | NEUTRAL | CLOSED | May resume mock patrol after cleanup according to FSM policy |
| TELEOP | NEUTRAL unless speaking | CLOSED unless speaking | Manual command, subject to mock safety |

The source proposal expects the robot to return to patrol after cooldown. To keep behavior unambiguous in this PRD, **motors remain STOP during COOLDOWN** and start patrolling when returning to `IDLE`.

**Animation timing:** Use the C++ state update clock or a dedicated light worker—not `sleep()` inside `RobotController::update()`. Clip durations are known from the manifest, but completion is still driven by `audio_status` plus the per-clip timeout (`duration_ms + 3 s`), not by assuming every clip plays exactly on time.

## 7. Requirements

| ID | Requirement |
|---|---|
| P4-R01 | Only one active audio request plays at a time. |
| P4-R02 | Autonomous mocking always stops movement before requesting playback. |
| P4-R03 | Face rendering must not block the C++ FSM or the audio service. |
| P4-R04 | Face preview and lid output update during the same playback interval. |
| P4-R05 | On completion, both outputs return to neutral/closed. |
| P4-R06 | Error and timeout follow the same cleanup path as normal completion. |
| P4-R07 | On controller takeover, cancel current playback if possible, neutralize face, close lid and ignore stale responses. |
| P4-R08 | An object remaining in the camera view cannot create repeated mocking while current playback or cooldown is active. |
| P4-R09 | A new request has its own ID; outputs from prior requests cannot terminate the current one. |
| P4-R10 | Lid toggling runs only while `audio_status=PLAYING`, driven by the C++ clock. |
| P4-R11 | A manual TELEOP `say recorded` / `say <id>` uses the same worker and produces no automatic IDLE transition; an explicit ID does not consume the bag. |

## 8. Special case: manual speech in TELEOP

For simple terminal teleoperation, accept `say recorded` (next clip from the bag) and `say <clip_id>` when TELEOP is active. C++ writes a new request ID + clip ID, then leaves the FSM in TELEOP. A `manual_speech_active` flag can drive face/lid animation without transitioning into autonomous MOCKING. If another `say` arrives before the first finishes, reject it with `BUSY` (simplest policy). C++ remains owner of manual motion commands; whether manual motion is allowed during speech is configurable. **Demo default: temporarily command STOP while manual speech is active.**

The web controller (Phase 1.5A) can send the same high-level command to the C++ program through its existing API.

## 9. Fault and recovery cases

- **Face window cannot open (headless):** Log clearly, continue FSM; face is optional, the mocking sequence is not.
- **Audio device unavailable:** Phase 3 error path — `audio_status=ERROR`, mock backend can still demonstrate the full software flow.
- **Python face worker crashes:** C++ keeps running; lid logic is unaffected.
- **Controller connects mid-clip:** Cancel request and stop mock immediately; delayed `DONE` is ignored.
- **Vision keeps detecting the same item:** No new event until a debounced absence re-arms detection.
- **Lid mock becomes stuck OPEN:** Every exit from MOCKING/TELEOP speech explicitly sends `CLOSED` (and logs it).

## 10. End-to-end acceptance tests

| Test | Procedure | Pass condition |
|---|---|---|
| P4-T01 | Put target in camera view during IDLE | C++ logs `IDLE → MOCKING` once and STOP |
| P4-T02 | Allow valid playback to run | Clip is audible, face changes and lid output toggles during playback |
| P4-T03 | Clip ends naturally | `audio_completed_id` matches; face neutral, lid closed, enters COOLDOWN |
| P4-T04 | Keep target visible through cooldown | No automatic repeated clip |
| P4-T05 | Remove then reintroduce target after cooldown | Exactly one new mocking sequence |
| P4-T06 | Connect manual controller during playback | C++ enters TELEOP, cancels clip and outputs STOP/neutral/closed |
| P4-T07 | Deliver old completion after cancel | Current TELEOP FSM remains unchanged |
| P4-T08 | Kill audio process mid-playback | Per-clip timeout/error cleanup, no permanent MOCKING state |
| P4-T09 | Remove audio device/use mock backend | Software-only integration still completes with predictable state transitions |
| P4-T10 | In TELEOP, submit `say recorded` | One clip plays from the bag; no autonomous object-triggered transition |
| P4-T11 | Submit `say <id>` then run autonomous mocks | Explicit ID did not consume the bag; bag order unaffected |
| P4-T12 | Submit second `say` while one is active | The second is rejected as `BUSY` (no accidental overlap) |
| P4-T13 | Simulate obstacle while mocking | C++ motor output stays STOP; no patrol motion during active playback |

## 11. Demonstration script

```text
1. Start C++ controller + vision/audio/face workers.
2. Verify neutral face and IDLE mock patrol.
3. Place high-contrast demo object in the designated floor region.
4. Observe stable detection, C++ STOP, sarcastic clip, talking face, lid toggle.
5. Let playback finish: face returns neutral, lid closes, cooldown begins.
6. Leave same object in place: confirm no repeated clip.
7. Remove object; reintroduce after cooldown: confirm a new mock is possible.
8. Connect TELEOP; use simulated directional commands and optional `say recorded`.
```

## 12. Definition of done

The complete software system runs end-to-end without STM32 wiring. Detection, C++ state transitions, pre-recorded audio playback, visual face and simulated lid animation work together. Repeated detection, canceled clips and service failures recover predictably. The project is now ready for a **separate hardware-integration phase**, which is **not covered by this PRD pack**.

## 13. Deliverables

- `python/face_service.py` — face preview/window driven by shared state.
- `python/audio_service.py` — from Phase 3, unchanged.
- C++ update to publish lid/face state and handle timed lid toggling.
- Configuration for backend, clip tone guidelines, face/lid update rate and cooldown.
- `tests/demo_scenarios.md` with executed results from P4-T01 to P4-T13.
- A short demo video or log showing the full interaction (produced by the student, not included in this PRD).
