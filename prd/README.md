# TrashTalk — PRD Pack (Phases 1–4)

**Project:** TrashTalk, an interactive trash-talking toy robot  
**Target:** Raspberry Pi 3B(1GB ram) (C++17 main controller + Python services)  
**Status:** Development specifications, not implemented software  
**Scope:** The first four software phases only; STM32 hardware integration is a later phase.

## Read in order

1. [Master PRD](TrashTalk_PRD_Master.md) — project goals, system boundaries, shared decisions and roadmap.
2. [Phase 1: C++ FSM](TrashTalk_PRD_Phase_1_Core_FSM.md) — the robot's central behavior and terminal-based simulation.
3. [Phase 1.5 WRC](TrashTalk_PRD_Phase_1_5_Web_Remote_Controller.md) - Full requirements, architecture, API contracts, connection logic (toggle direction buttons, explicit CONNECT/DISCONNECT), implementation tasks, and acceptance tests.
4. [Phase 2: OpenCV detector](TrashTalk_PRD_Phase_2_OpenCV_Detection.md) — standalone debounced detection, recorded-clip/camera testing, calibration mode, MJPEG browser preview and the throwaway console bridge.
5. [Phase 3: Shared memory + audio clips](TrashTalk_PRD_Phase_3_Shared_Memory_Audio.md) — mmap/flock contract (Milestone A: vision flag, Milestone B: clip playback by `clip_id`), worker lifecycle, shuffle-bag rules and the `tools/convert_audio.py` WAV pipeline.
6. [Phase 4: Face and lid](TrashTalk_PRD_Phase_4_Face_Lid.md) — facial expressions and simulated lid synchronization with clip playback.

There is also [a combined PRD](TrashTalk_PRD_All_Phases.md) for searching or passing to a coding assistant.

## What to build first

**Build only Phase 1 first.** Do not add OpenCV, shared memory, audio playback or STM32 drivers until the console FSM passes its acceptance tests.

## Source and scope notes

- **Proposal basis:** `ETS_5023231064_TrashTalk.pdf`, especially *C. Cara kerja* (pages 2–3) and *D. Blok diagram sistem* (page 4).
- **Agreed simplification:** The source document proposes approaching objects and using Gemini/LMM to verify whether they are rubbish. For this toy implementation, a detected demo object triggers a **pre-recorded mocking clip** (selected by a C++ shuffle bag; no TTS synthesis). **No Gemini verification, garbage classification, autonomous target approach or path planning is required in Phases 1–4.**
- **Hardware boundary:** Motor, ultrasonic and lid control are simulated until STM32 integration (future Phase 5).

## Phase completion rule

A phase is complete when its listed acceptance tests pass and its output can be used as input to the next phase. Additions beyond the agreed scope are optional, not blockers.
