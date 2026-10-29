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
