# Phase 2 PRD — Standalone Python OpenCV Object Detector

**Phase goal:** A standalone camera service that reports a **stable object-present flag**, validated before it is wired into the robot.

**Prerequisites:** Phase 1 passes.  
**Phase output:** `python/vision_service.py` using OpenCV, validated on recorded clips plus a live camera, with a calibration mode. No shared memory yet.

## 1. User story

> As a demonstrator, I want the robot to notice a visually distinctive item on the floor and notify the C++ controller once, without repeatedly mocking because the same item remains in view.

## 2. Important scope clarification

The source proposal calls for detecting objects on the floor. The **agreed toy version** does not identify all types of rubbish and does not call Gemini. This phase therefore detects **selected demo targets** under controlled floor, lighting and camera conditions. A simple OpenCV image-processing pipeline cannot reliably identify arbitrary rubbish while the camera moves.

For a quick, testable implementation, choose a **high-contrast demo object**, such as a brightly colored bottle or wrapper, and detect it in a region of interest (ROI) corresponding to the floor. Other objects may be ignored or mistaken for the target; that limitation is documented, not concealed.

**No classification and no "pairing" of object types with specific clips in this phase.** The detector produces one debounced level (`object_present`); clip selection is the C++ shuffle bag from Phase 1. A per-class `object_class_id` extension is possible later but is out of scope through Phase 4.

## 3. Why standalone first (phase-order decision)

The detection flag is what drives the FSM, so the detector is **validated on its own before shared memory exists**. The original plan validated the camera pipeline through Python stub workers; that is replaced by validating the real detector first and letting Phase 3 connect it.

**Order of work:**

1. Detection logic on **recorded clips** (reproducible, no camera needed).
2. Calibration mode on the **live camera**.
3. A throwaway console bridge feeds the Phase 1 FSM.
4. Phase 3 replaces the bridge with shared memory.

## 4. Architecture: detection logic separated from output sinks

The detector core (frame → mask → contour → debounce counters) must not know where its output goes. Sinks are thin adapters:

| Sink | Phase | Behavior |
|---|---|---|
| Log | 2 | Print debounce transitions with timestamps |
| Preview window | 2 | Draw ROI, bounding box, mask and status text; disable for headless use |
| **Browser preview** (MJPEG) | 2 | Serve the pipeline as MJPEG streams over HTTP — `/raw` (input), `/mask` (processing), `/stream` (annotated output) — for watching detector output in a browser; the WRC embeds the raw stream |
| **Console emitter** (`--emit-console`) | 2 (throwaway bridge) | Print `object 1` / `object 0` on published level changes, for piping into `./trashtalk` |
| Shared memory | 3 | Write `object_present` + `vision_heartbeat` under the flock |

Phase 3 adds one sink and **does not touch the detection code**. The console bridge is **deleted from the demo path** once shared memory works (it may remain in the repo as a testing aid).

### Browser preview (MJPEG)

`vision_service.py` runs a tiny HTTP server so the detector's live result is visible from any browser on the demo network:

- `GET /raw` — **Input**: the untouched camera/clip frame as an MJPEG stream. This is the stream the WRC embeds.
- `GET /mask` — **Process**: the HSV mask / segmentation result as an MJPEG stream.
- `GET /stream` — **Output**: MJPEG stream of the **annotated frame**: floor ROI box, detection bounding box, mask thumbnail, and a status overlay (`raw`, positive/negative counters, published `object_present` level, FPS).
- `GET /` — **pipeline progression page**: the three stages live side by side, labeled **Input → Process → Output**, plus the current debounce state as text. This is the page for watching the full processing and comparing stages.
- `GET /state` — JSON debounce state (`object_present`, counters, raw flag) for status lines.
- **Embeddability:** the WRC (Phase 1.5) points an `<img>` at `http://<robot>:8081/raw` — no new API needed.
- The preview server must **never block the detection loop** (frame serving in a background thread; a slow client is dropped, not awaited).
- Preview HTTP is **optional/disablable** for headless runs, same as the desktop window.

### Throwaway bridge (Phase 2 only)

```sh
python3 python/vision_service.py --emit-console | ./build/trashtalk
```

The emitter prints exactly the Phase 1 console grammar (`object 1`, `object 0`) on debounce transitions. This validates the flag against the real FSM without stubs, without shared memory, and without new C++ code.

## 5. Functional requirements

| ID | Requirement |
|---|---|
| P2-R01 | Open the camera (or a recorded clip file) and process frames in a loop independent of the C++ FSM. |
| P2-R02 | Optionally resize frames to a manageable resolution (default target: 640×480 or lower if needed). |
| P2-R03 | Restrict detection to a configurable lower-frame ROI intended to cover the floor area. |
| P2-R04 | Use a simple configurable OpenCV method (initially HSV color mask + contour size filter) suitable for the chosen demo object. |
| P2-R05 | Mark a raw detection only when a candidate contour meets minimum area and any chosen shape/ROI criteria. |
| P2-R06 | Convert raw detections to a **debounced** `object_present` level, not one event per frame. |
| P2-R07 | Publish the debounced level to the selected sink after each frame decision. |
| P2-R08 | Offer a debug preview drawing ROI, bounding box and status text; allow preview to be disabled for headless Pi. |
| P2-R09 | Log camera-open failure and exit cleanly; the C++ side later handles staleness rather than getting stuck. |
| P2-R10 | Object persistence or one-frame tracking loss must not generate a repeated mock after cooldown. |
| P2-R11 | Accept a **recorded clip** as input instead of the camera, so detection is testable deterministically without hardware. |
| P2-R12 | Provide a **calibration mode** that shows the live HSV mask and lets thresholds/ROI be tuned without editing core logic. |
| P2-R13 | Serve the pipeline as browser preview (MJPEG `/raw` input, `/mask` processing, `/stream` annotated output) plus a **pipeline progression page** (`GET /`) showing Input → Process → Output live, and `GET /state` JSON; it must not block the detection loop, must handle slow clients by dropping frames, and must be disablable. |
| P2-R14 | **Robust capture (Pi 3 target):** the camera is read by a dedicated thread that always keeps the latest frame (processing never waits on a stale frame); every frame passes a flat-band integrity check so truncated/corrupt frames (gray bands from USB bandwidth limits) are dropped, not published; if integrity fails for more than ~2 s the device is reopened automatically. |
| P2-R15 | Processing resolution may be decoupled from capture resolution (`process_width`/`process_height`, 0 = same); `min_contour_area` is scaled to the processing size so tuning stays valid across resolutions. |

## 6. Detection pipeline

```text
Input frame (camera or clip)
  → resize (optional)
  → crop floor ROI
  → BGR-to-HSV
  → threshold chosen target color
  → basic morphology (optional)
  → find external contours
  → filter by minimum contour area
  → raw_detected (bool)
  → debounce / latch
  → object_present (0 or 1)
  → selected sink (log / preview / console / Phase 3 shm)
```

No navigation commands originate from OpenCV. It reports information only; **C++ decides what to do**.

## 7. Debounced level logic

Use two simple counters and one latched output. Example **starting values**, configurable after testing:

- `DETECT_FRAMES = 3` consecutive positive frames before `object_present=1`.
- `CLEAR_FRAMES = 5` consecutive negative frames before `object_present=0`.
- A failed detection frame between valid detections does **not** immediately reset the published level.
- C++ uses its Phase 1 object-armed latch; a persistent `1` can trigger **only once** until a confirmed `0` has occurred.

Pseudocode:

```python
if raw_detected:
    positives += 1
    negatives = 0
    if positives >= DETECT_FRAMES:
        object_present = True
else:
    negatives += 1
    positives = 0
    if negatives >= CLEAR_FRAMES:
        object_present = False

publish(object_present)   # to the selected sink
```

This addresses single-frame flicker. It does **not** give the object a permanent identity; after genuinely leaving the field of view and returning, it can be treated as a new event. That is acceptable for this toy.

## 8. Runtime behavior by robot mode

| C++ FSM state | Python detector | C++ reaction |
|---|---|---|
| IDLE | Capture and publish debounced flag | Newly armed object can start MOCKING |
| MOCKING | May continue capture/publish | Must not retrigger while active |
| COOLDOWN | May continue capture/publish | Suppress mocking until cooldown ends |
| TELEOP | May continue capture/publish | Ignore autonomous mock triggers |

Keeping the camera running independently is simpler than stopping/reopening the camera on every transition. No ROS coordination is needed.

## 9. Configuration

```text
CAMERA_INDEX          default 0 (or actual Pi camera device/pipeline)
CAMERA_FOURCC         default "MJPG" (force a real camera mode; "" = driver default)
CAMERA_FPS            default 0 (camera default; set e.g. 15 to cap bandwidth)
CLIP_PATH             optional input clip instead of camera (recorded test footage)
CALIBRATE             flag: show mask/HSV tuning view, ignore debounce for display
FRAME_WIDTH           default 640
FRAME_HEIGHT          default 480
PROCESS_WIDTH         default 0 (= capture size); e.g. 320 for faster Pi processing
PROCESS_HEIGHT        default 0 (= capture size)
TARGET_FPS            initial target 10; tune to hardware
ROI_Y_START_RATIO     default 0.50
HSV_LOWER, HSV_UPPER  calibrated for the chosen demo object
MIN_CONTOUR_AREA      calibrated against resolution and target distance
DETECT_FRAMES         default 3
CLEAR_FRAMES          default 5
SHOW_PREVIEW          true on desktop, false on headless Pi
PREVIEW_HTTP          flag: enable the MJPEG browser preview
PREVIEW_HTTP_PORT     default 8081 (keep distinct from the 1.5A web server port)
SINK                  log | preview | http | console | shm (shm added in Phase 3)
```

Treat FPS as a prototype goal, not a performance guarantee for every Raspberry Pi configuration. Camera Module 3 may require an appropriate camera backend rather than `cv2.VideoCapture(0)`; test the available camera stack before demo day.

## 10. Acceptance tests

| Test | Setup | Pass condition |
|---|---|---|
| P2-T01 | Run detector on a recorded **empty-floor clip** | Published level stays `0` throughout |
| P2-T02 | Run detector on a recorded clip containing the demo target in ROI | Debounced level becomes `1` a few frames after appearance |
| P2-T03 | Live camera, empty controlled floor | Level stays `0` |
| P2-T04 | Live camera, place target in ROI | Debounced level becomes `1` |
| P2-T05 | Cover target for 1–2 frames | Output does not drop to `0` with `CLEAR_FRAMES=5` |
| P2-T06 | Remove target for at least 5 frames | Output returns to `0`, re-arming future detection |
| P2-T07 | `--emit-console` piped into `./build/trashtalk`, target placed | FSM logs `IDLE → MOCKING` once; STOP |
| P2-T08 | Same bridge, target kept visible through MOCKING/COOLDOWN | No repeated trigger; re-arms only after confirmed absence |
| P2-T09 | Same bridge, controller connect with target visible | Robot stays in TELEOP; no autonomous mock |
| P2-T10 | Calibration mode: tune HSV for a new object color | Mask preview shows clean segmentation; values saved to config |
| P2-T11 | 10 placements at known demo positions | **Development target:** at least 8/10 cause detection within a few processed frames |
| P2-T12 | 10 no-target checks in demo conditions | **Development target:** no more than 2/10 false triggers |
| P2-T13 | Open `http://<host>:8081/stream` in a browser during P2-T02/P2-T04 | Annotated stream shows ROI, bounding box and debounce state matching the log; a stalled/slow client does not stall detection |
| P2-T14 | Run headless with preview HTTP disabled | No crash; detection and console bridge still work |
| P2-T15 | Open the progression page `http://<host>:8081/` with the target in ROI | Three live panels labeled Input → Process → Output: raw frame, mask reacting to the target, annotated frame; `/state` values match the overlay |
| P2-T16 | Simulate flaky USB (VM with limited bandwidth, or unplug/replug on the Pi): corrupt frames during capture, then recovery | Corrupt frames are dropped (no gray bands in the preview, no bogus level changes); the service logs the reopen and resumes without a restart |

Detection targets in tests are **proposed acceptance thresholds** for a college demonstration, not measured results. Report actual measured counts rather than presenting targets as achievements.

## 11. Deliverables and definition of done

- `python/vision_service.py` with detection logic independent of sinks.
- Sinks: log, desktop preview, **MJPEG browser preview (`/raw`, `/mask`, `/stream` + pipeline progression page)**, and the `--emit-console` throwaway bridge.
- Clip input + calibration mode work without touching the camera.
- A configuration file or constants allow calibrating target color and ROI without editing core logic.
- A short test log or video demonstrates stable detection and absence re-arming.
- The Phase 1 FSM triggers exactly once via the console bridge.

## 12. Known limitations

- A moving camera changes the visible background and light conditions; tune and demonstrate under conditions where this detector is reliable.
- HSV masks detect appearance, not semantics; the detected item is not necessarily rubbish.
- A single camera ROI cannot guarantee robust depth, obstacle clearance or collision prevention.
- Tracking distinct objects or classifying rubbish types is **not** required. This is deliberate scope control to keep the project manageable.
- Performance note (Pi 3 target): ~10 fps processing at 640×480 capture with a downscaled processing buffer is the expected budget; the capture thread + integrity check tolerate USB bandwidth hiccups, but a chronically undersized USB path (e.g. the VMware USB 1.1 virtual controller seen during development) still yields a choppy preview — fix the transport, not just the software.
