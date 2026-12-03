# Phase 4 Acceptance & Integration Scenario Record

Software-only verification across Phases 1–5 on Linux (`g++` C++17 build,
`fsm_tests`, `tests/ipc_smoke_test.py`, `vision_service.py` on recorded clip
`tests/vision_data/target_floor.mp4`, and `trashtalk --shm` + `audio_service.py --backend mock`).
Physical ESP32 (`--serial`), live camera, and USB speaker (`aplay -D <dev>`)
items remain hardware-pending.

## Executed software results

| Test | Status | Evidence |
|---|---|---|
| `P4-T01` | PASS (software) | `fsm_tests` (`P1-T03`) + `ipc_smoke_test.py` (`P3-T02`) + E2E `--shm` log: `IDLE -> MOCKING` once with `STOP` |
| `P4-T02` | PASS (mock audio) | `fsm_tests` (`P4-T02`) + E2E `--shm` + `audio_service.py --backend mock`: lid opens on `MOCKING`, toggles `OPEN`/`CLOSED` every 300 ms only while `PLAYING` |
| `P4-T03` | PASS (software) | `fsm_tests` (`P1-T05`) + `ipc_smoke_test.py` (`P3-T04`) + E2E `--shm`: `audio_completed_id` matches, lid `CLOSED`, `MOCKING -> COOLDOWN` |
| `P4-T04` | PASS (software) | `fsm_tests` (`P1-T04`) + `ipc_smoke_test.py` (`P3-T07a0`): persistent `object_present=1` triggers no second clip |
| `P4-T05` | PASS (software) | `fsm_tests` (`P1-T10`) + `ipc_smoke_test.py` (`P3-T07c`): absence re-arms latch; next presence triggers once |
| `P4-T06` | PASS (software) | `fsm_tests` (`P4-T15`) + `ipc_smoke_test.py` (`P3-T05a`): `connect` during `MOCKING` enters `TELEOP`, publishes `audio_cancel_id`, stops motors, closes lid |
| `P4-T07` | PASS (software) | `fsm_tests` (`P1-T07`, `P4-T15`) + `ipc_smoke_test.py` (`P3-T05b`/`P3-T05c`): stale `DONE` ignored in `TELEOP` |
| `P4-T08` | PASS (software) | `fsm_tests` (`P1-T06`, `P3-T13`) + `ipc_smoke_test.py` (`P3-T06`): missing audio completion times out after `duration_ms + 3 s` and enters `COOLDOWN` |
| `P4-T09` | PASS (software) | `audio_service.py --backend mock` + `trashtalk --shm` completes full `IDLE -> MOCKING -> COOLDOWN` cycle without ALSA device |
| `P4-T10` | PASS (unit) | `fsm_tests` (`P4-SAY`): `say recorded` in `TELEOP` draws from `ShuffleBag` and returns clip on disconnect cancel |
| `P4-T11` | PASS (unit) | `fsm_tests` (`P4-SAY`): `say <id>` stops motion and leaves `ShuffleBag::remaining()` unchanged |
| `P4-T12` | PASS (unit) | `fsm_tests` (`P4-SAY`): second `say` while manual speech active fails with `BUSY` |
| `P4-T13` | PASS (unit) | `fsm_tests` (`P4-T13`): obstacle inside threshold during `MOCKING`/`COOLDOWN` keeps motor `STOP` with no turn |
| `P4-T14` | PASS (unit) | `fsm_tests` (`P4-T14`): `ClampLidAngle` keeps all commands inside calibrated `[lid_safe_min_deg, lid_safe_max_deg]` |
| `P4-T15` | PASS (unit) | `fsm_tests` (`P4-T15`): lid starts `CLOSED`, closes on takeover, and stays `CLOSED` on stale completion |

## Additional verified suites

- `fsm_tests`: 23/23 checks PASS (`P1-T01..T12`, `P4-T02`, `P4-T13..T15`, `P3-T11..T13`, `P5-PROTO`, `P1.5-SESS`, `P4-SAY`).
- `tests/ipc_smoke_test.py`: 11/11 checks PASS (`P3-T02..T07`).
- `python/vision_service.py --clip tests/vision_data/target_floor.mp4 --no-preview --no-http --emit-console`: emits `object 0` then `object 1` cleanly.

## Hardware-pending checks

- Real USB speaker playback via `python/audio_service.py --device plughw:1,0` and speaker-unplug error path (`E14` / `P3-T15`).
- Live ESP32 serial test via `./build/trashtalk --shm --serial /dev/ttyUSB0` (`E11`/`E12`, motor PWM duties, calibrated lid angles `lid_closed_deg`/`lid_open_deg`).
