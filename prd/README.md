# TrashTalk — PRD Pack (Phases 1–4)

**Project:** TrashTalk, an interactive trash-talking toy robot  
**Target:** Raspberry Pi 4 (C++17 main controller + Python services)  
**Status:** Development specifications, not implemented software  
**Scope:** The first four software phases only; STM32 hardware integration is a later phase.

## Read in order

1. [Master PRD](TrashTalk_PRD_Master.md) — project goals, system boundaries, shared decisions and roadmap.
2. [Phase 1: C++ FSM](TrashTalk_PRD_Phase_1_Core_FSM.md) — the robot's central behavior and terminal-based simulation.
3. [Phase 1.5 WRC](TrashTalk_PRD_Phase_1_5_Web_Remote_Controller.md) - Full requirements, architecture, API contracts, connection logic, implementation tasks, and acceptance tests.
4. [Phase 2: C++ ↔ Python IPC](TrashTalk_PRD_Phase_2_Shared_Memory_IPC.md) — shared-memory message contract, process lifecycle and completion acknowledgments.
5. [Phase 3: OpenCV](TrashTalk_PRD_Phase_3_OpenCV_Detection.md) — lightweight visual detection and debounced events.
6. [Phase 4: TTS, face and lid](TrashTalk_PRD_Phase_4_TTS_Face_Lid.md) — voice playback, facial expressions and simulated lid synchronization.

There is also [a combined PRD](TrashTalk_PRD_All_Phases.md) for searching or passing to a coding assistant.

## What to build first

**Build only Phase 1 first.** Do not add OpenCV, shared memory, real TTS or STM32 drivers until the console FSM passes its acceptance tests.

## Source and scope notes

- **Proposal basis:** `ETS_5023231064_TrashTalk.pdf`, especially *C. Cara kerja* (pages 2–3) and *D. Blok diagram sistem* (page 4).
- **Agreed simplification:** The source document proposes approaching objects and using Gemini/LMM to verify whether they are rubbish. For this toy implementation, a detected demo object triggers a predefined mocking phrase. **No Gemini verification, garbage classification, autonomous target approach or path planning is required in Phases 1–4.**
- **Hardware boundary:** Motor, ultrasonic and lid control are simulated until STM32 integration (future Phase 5).

## Phase completion rule

A phase is complete when its listed acceptance tests pass and its output can be used as input to the next phase. Additions beyond the agreed scope are optional, not blockers.
