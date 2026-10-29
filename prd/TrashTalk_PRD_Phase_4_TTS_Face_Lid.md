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
