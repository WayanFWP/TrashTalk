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
