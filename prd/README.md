# TrashTalk — PRD Pack (Phases 1–4 software + Phase 5 hardware)

**Project:** TrashTalk, an interactive trash-talking toy robot  
**Target:** Raspberry Pi 3B (1 GB RAM) (C++17 main controller + Python services) plus an ESP32 for motors, lid servo and sonar  
**Status:** Development specifications. Phases 1–3 are implemented in this repository; Phase 4 (lid animation) and Phase 5 (ESP32 bridge) remain.  
**Scope:** Phases 1–4 deliver a software-only robot with mocked hardware. Phase 5 connects the real ESP32 over USB serial. No face/LCD output is in scope.

## Read in order

1. [Master PRD](TrashTalk_PRD_Master.md) — project goals, system boundaries, hardware envelope, shared decisions and roadmap.
2. [Phase 1: C++ FSM](TrashTalk_PRD_Phase_1_Core_FSM.md) — the robot's central behavior and terminal-based simulation.
3. [Phase 1.5 WRC](TrashTalk_PRD_Phase_1_5_Web_Remote_Controller.md) — full requirements, architecture, API contracts, connection logic (toggle direction buttons, explicit CONNECT/DISCONNECT), implementation tasks, and acceptance tests.
4. [Phase 2: OpenCV detector](TrashTalk_PRD_Phase_2_OpenCV_Detection.md) — standalone debounced detection, recorded-clip/camera testing, calibration mode, MJPEG browser preview and the throwaway console bridge.
5. [Phase 3: Shared memory + audio clips](TrashTalk_PRD_Phase_3_Shared_Memory_Audio.md) — mmap/flock contract (Milestone A: vision flag, Milestone B: clip playback by `clip_id`), worker lifecycle, shuffle-bag rules and the `tools/convert_audio.py` WAV pipeline.
6. [Phase 4: Lid movement](TrashTalk_PRD_Phase_4_Lid.md) — single-servo lid animation synchronized with clip playback; no face renderer.
7. **Phase 5: ESP32 hardware** — serial-backed hardware interface. The firmware, wiring and binary protocol are documented in [`../TrashTalk_esp32/README.md`](../TrashTalk_esp32/README.md); the Pi-side bridge is specified in the Master PRD's phase map and hardware sections.

There is also [a combined PRD](TrashTalk_PRD_All_Phases.md) for searching or passing to a coding assistant.

## What to build first

**Build only Phase 1 first.** Do not add OpenCV, shared memory, audio playback or the ESP32 serial bridge until the console FSM passes its acceptance tests.

## Source and scope notes

- **Proposal basis:** `ETS_5023231064_TrashTalk.pdf`, especially *C. Cara kerja* (pages 2–3) and *D. Blok diagram sistem* (page 4).
- **Agreed simplification:** The source document proposes approaching objects and using Gemini/LMM to verify whether they are rubbish. For this toy implementation, a detected demo object triggers a **pre-recorded mocking clip** (selected by a C++ shuffle bag; no TTS synthesis). **No Gemini verification, garbage classification, autonomous target approach or path planning is required in Phases 1–4.**
- **Hardware boundary:** Through Phase 4 the motor, sonar and lid outputs are simulated. Phase 5 replaces the mock with the existing **ESP32** firmware (L298N motors, one lid servo on GPIO32, HC-SR04 sonar) over USB serial. The Pi-side serial bridge is the remaining work.
- **Robot envelope:** 40 cm long × 20 cm wide × 22 cm high. The front sonar is at the centre of the front face. The default obstacle threshold is **25 cm** (20 cm minimum) with resume hysteresis at **35 cm**. A single forward sensor cannot protect the sides or rear.
- **Expression:** the lid servo is the only expressive output. The face/LCD service is removed; `face_mode` remains a reserved, always-zero shared-memory field for v1 compatibility.
- **Audio:** pre-recorded WAV clips played by `aplay` through a **USB speaker connected to the Raspberry Pi**. The ALSA device is configurable; speaker model is TBD.

## Phase completion rule

A phase is complete when its listed acceptance tests pass and its output can be used as input to the next phase. Additions beyond the agreed scope are optional, not blockers.
