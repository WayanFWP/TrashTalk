# HANDOFF — short memory (resume here)

> Tulis ulang file ini setiap kali berhenti. Anggap konteks hilang: semua yang
> dibutuhkan untuk lanjut harus ada di sini.

**Snapshot:** 2026-12-04 · branch `feat/esp32-lid-hardware` · HEAD `33ebda6`
**Status:** implementasi + test + demo launcher SELESAI dan sudah di-commit.
Hardware fisik belum diuji; `config/vision_settings.json` sengaja tidak
di-commit.

---

## 1. Satu paragraf konteks

PRD sudah diselaraskan ke robot nyata (face dihapus → lid only; STM32 → ESP32;
speaker USB; bodi 40×20×22 cm; threshold 25 cm / resume 35 cm) sebanyak 8 commit
dan di-push ke `main` (`3a5eb71..1a9da3a`). Branch `feat/esp32-lid-hardware`
berisi implementasi kode + bridge serial C++→ESP32. Pekerjaan terakhir
mengimplementasikan `implementation_plan.md` Antigravity: config JSON runtime,
mode `--calibrate`, perbaikan hysteresis TELEOP, manual-speech lock, dan
link-up CLOSED. Sisa: push branch dan uji hardware.

---

## 2. Commit terbaru di branch ini

| Commit | Isi |
|---|---|
| `6a27e82` | `feat: add robot config, calibration mode, and link hardening` |
| `32420d0` | `test: cover config, calibration link, speech lock, and teleop hysteresis` |
| `33ebda6` | `feat: add one-command demo launcher` |

Commit sebelumnya: `0203e4f`, `53a7006`, `fa48441`, `26165b3`, `09d51e7`.

---

## 3. Sudah selesai

| Area | File | Isi |
|---|---|---|
| FSM | `include/event.hpp` | event `kAudioPlaying` (bawa request_id) |
| FSM | `include/robot_controller.hpp`, `src/robot_controller.cpp` | threshold 25, resume 35, pause 100 ms → TURN 700 ms sekali per attempt, maks 3 attempt, forward diblokir ≤25 cm, lid toggle 300 ms hanya saat PLAYING, lid CLOSED saat keluar state |
| FSM fix | `src/robot_controller.cpp` | TELEOP hysteresis: hanya `kForward` yang diblokir ≤25 cm; invalid distance me-reset `turn_attempts_`; manual speech selalu kirim STOP awal, lalu blokir gerak kecuali `allow_motion_during_manual_speech=true` |
| HW iface | `include/hardware_iface.hpp`, `src/mock_hardware.cpp` | `FaceMode`/`SetFace` dihapus, `LidMode{kClosed,kOpen}`, hook `Tick()` |
| shm | `include/shared_contract.hpp`, `include/shared_memory.hpp`, `src/shared_memory.cpp` | offset 44 = `kReservedFace` selalu 0, versi tetap 1, `WriteCpp` tanpa face, forward PLAYING, animasi lid untuk `say`, aktivasi/pelepasan manual-speech lock |
| shm py | `python/ipc.py`, `tools/node_graph.py` | `OFF_RESERVED_FACE`, kolom face dihapus |
| audio | `python/audio_service.py` | `--device` → `aplay -q -D <dev>` |
| serial | `include/esp32_protocol.hpp` | mirror firmware: `AA 55`, CRC16-CCITT, telemetry 62 B, static_assert |
| serial | `include/serial_hardware.hpp`, `src/serial_hardware.cpp` | `Esp32Hardware`: baud mapping, keepalive 100 ms, link timeout 300 ms, reconnect 1 s, CLOSED dipaksa saat link-up (termasuk setelah OPEN), `TIOCOUTQ` guard sebelum `tcdrain`, `UpdateConfig` menutup fd bila device/baud berubah |
| config | `include/robot_config.hpp`, `src/robot_config.cpp`, `config/robot_settings.json` | loader JSON toleran komentar (`//`, `#`), validasi bounds, update per key, save atomik, tolak trailing content; `RobotSettings{controller,serial,bridge}` |
| wiring | `src/main.cpp`, `CMakeLists.txt` | `--config <path>` (default `config/robot_settings.json`), `--serial <dev>`, `--calibrate`, `SetEventSink`→`robot.Post`, `hw.Tick()` tiap loop |
| calibration | `src/main.cpp` | `show`, `set <key> <val>`, `lid closed|open|<deg>`, `turn_test [ms]`, `pulse <l> <r> <ms>`, `stop`, `sonar`/`status`, `save [path]`, `quit` |
| demo | `tools/demo.sh` | satu perintah: C++ (`--web --shm`, ESP32 bila ada) + vision + audio, trap cleanup, FIFO stdin agar tidak EOF saat background, opsi `--mock`, `--mock-audio`, `--clip`, `--no-web`, `--check` |
| test | `tests/fsm_tests.cpp` | 28 check: FSM, hysteresis, lid, shuffle, protocol, link-up pty, session, say lock, config round-trip |
| docs | `README.md`, `tests/demo_scenarios.md` | config/calibration, build dengan `robot_config.cpp`, one-command demo, status test |

**Verifikasi terakhir:** build g++ bersih (0 warning), `fsm_tests` = **28 PASS,
0 failure**, `ipc_smoke_test.py` = **11 PASS, 0 failure**, smoke `--calibrate`
lulus (mock: lid/status/set/save/quit), dan `tools/demo.sh` lulus smoke
(`--check`, web startup, clip `IDLE -> MOCKING -> COOLDOWN`, cleanup).

```sh
g++ -std=c++17 -O2 -Wall -Wextra -pthread -Iinclude -o /tmp/opencode/trashtalk \
    src/main.cpp src/robot_controller.cpp src/mock_hardware.cpp \
    src/serial_hardware.cpp src/web_server.cpp src/controller_session.cpp \
    src/shared_memory.cpp src/robot_config.cpp
g++ -std=c++17 -O2 -Wall -Wextra -pthread -Iinclude -o /tmp/opencode/fsm_tests \
    tests/fsm_tests.cpp src/robot_controller.cpp src/mock_hardware.cpp \
    src/serial_hardware.cpp src/controller_session.cpp src/shared_memory.cpp \
    src/robot_config.cpp
/tmp/opencode/fsm_tests
TRASHTALK_BIN=/tmp/opencode/trashtalk python3 tests/ipc_smoke_test.py
```

---

## 4. Sisa pekerjaan (urut)

1. Push `feat/esp32-lid-hardware` ke origin (commit handoff ini ikut).
2. (Butuh hardware) uji `./tools/demo.sh` dengan ESP32 nyata, `--calibrate` di
   lantai nyata, dan `AUDIO_DEVICE=plughw:1,0 ./tools/demo.sh`.
3. (Opsional) build via CMake — `cmake` belum terpasang di mesin ini.
4. Kalibrasi sudut lid nyata; default masih placeholder (closed 20°, open 80°).

---

## 5. File git

Sudah di-commit: semua file implementasi, test, README, `demo_scenarios.md`,
`config/robot_settings.json`, `CMakeLists.txt`.

**JANGAN commit / sentuh tanpa tanya:** `config/vision_settings.json` (modifikasi
lama, bukan pekerjaan ini), `.codex/`, `.opencode/`, `AGENTS.md`,
`TrashTalk_esp32/` (nested repo, bukan submodule), `build/`,
`python/diagnose-cv.py`, file handoff ini.

---

## 6. Keputusan yang jangan diubah tanpa alasan

- Face/LCD **dihapus**, bukan ditunda. Lid satu-satunya output ekspresif.
- Offset 44 `face_mode` = reserved, **selalu 0**, versi shm tetap **1**.
- Lid: `kClosed`/`kOpen` saja; "speaking" = animasi timer, bukan sudut baru.
- `0` motor = **coast**, bukan brake. Firmware failsafe motor 500 ms.
- Bridge harus kirim sudut CLOSED setiap link up (firmware boot 90°).
- Event jarak dari serial masuk lewat `SetEventSink`→`robot.Post`, **bukan**
  memanggil FSM dari dalam `Tick()`.
- `invalid_distance_` default `false` agar console Phase 1 tetap patrol.
- `--serial` memilih bridge ESP32 dan menimpa `serial.device`; tanpa `--serial`
  tetap mock. `serial.device` saja tidak membuka port.
- Config default yang hilang → built-in defaults; `--config` eksplisit yang
  hilang/rusak → fatal.
- Manual speech default memblokir gerak (`allow_motion_during_manual_speech=false`)
  tetapi tetap mengirim satu STOP saat klip mulai.
- `posture` lid `SPEAKING` = perilaku, bukan sudut servo persisten.

---

## 7. Jebakan / keterbatasan

- Telemetri firmware mengirim **jarak valid terakhir**, tanpa flag valid.
  Bridge hanya bisa menandai invalid dari `-1`, di luar 0–400 cm, atau link
  loss. Nilai beku saat sensor timeout tak terdeteksi.
- Servo tanpa feedback/failsafe: CLOSED = perintah, bukan bukti posisi.
- `robot_teleop.c` menulis serial langsung melewati FSM — jangan jalankan
  bersamaan dengan bridge C++ di port yang sama.
- `--calibrate` tanpa `--serial` memakai mock dan hanya mencetak perintah.
- `lid <deg>` bebas tidak mengubah `lid_`; status menampilkan sudut terakhir
  lewat `servo=<deg>` (bukan state `LidMode`).
- `AGENTS.md` root masih menyebut face (sengaja, di luar `prd/`).
- Belum diuji: hardware ESP32, speaker USB, build CMake, end-to-end
  `--shm --serial`.
