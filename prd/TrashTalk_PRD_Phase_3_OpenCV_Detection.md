# Phase 3 PRD — Python OpenCV Object Detection

**Phase goal:** Replace simulated camera inputs with an actual camera service that reports a **stable object-present flag** to the C++ FSM.

**Prerequisites:** Phases 1 and 2 pass.  
**Phase output:** `vision_service.py` using OpenCV and shared memory, validated in a predictable demo environment.

## 1. User story

> As a demonstrator, I want the robot to notice a visually distinctive item on the floor and notify the C++ controller once, without repeatedly mocking because the same item remains in view.

## 2. Important scope clarification

The source proposal calls for detecting objects on the floor and later verifying rubbish with Gemini/LMM. The **agreed toy version** does not identify all types of rubbish and does not call Gemini. This phase therefore detects **selected demo targets** under controlled floor, lighting and camera conditions. A simple OpenCV image-processing pipeline cannot reliably identify any arbitrary object as rubbish while the camera moves.

For a quick, testable implementation, choose a **high-contrast demo object**, such as a brightly colored bottle or wrapper, and detect it in a region of interest (ROI) corresponding to the floor. Other objects may be ignored or mistaken for the target; that limitation is documented, not concealed.

## 3. Functional requirements

| ID | Requirement |
|---|---|
| P3-R01 | Open the camera and process frames in a loop independent of C++ main FSM. |
| P3-R02 | Optionally resize frames to a manageable resolution (default target: 640×480 or lower if needed). |
| P3-R03 | Restrict detection to a configurable lower-frame ROI intended to cover the floor area. |
| P3-R04 | Use a simple configurable OpenCV method (initially HSV color mask + contour size filter) suitable for the chosen demo object. |
| P3-R05 | Mark `raw_detected=1` only when a candidate contour meets minimum area and any chosen shape/ROI criteria. |
| P3-R06 | Convert raw detections to a **debounced** `object_present` level, not one event per frame. |
| P3-R07 | Write `object_present` and increment `vision_heartbeat` under the shared lock after each frame decision. |
| P3-R08 | Offer a debug preview drawing ROI, bounding box and status text; allow preview to be disabled for headless Pi. |
| P3-R09 | Log camera-open failure and exit cleanly; C++ handles stale vision heartbeat rather than getting stuck. |
| P3-R10 | Object persistence or one-frame tracking loss must not generate a repeated mock after cooldown. |

## 4. Detection pipeline

```text
Camera frame
  → resize (optional)
  → crop floor ROI
  → BGR-to-HSV
  → threshold chosen target color
  → basic morphology (optional)
  → find external contours
  → filter by minimum contour area
  → raw_detected (bool)
  → debounce / latch
  → shared object_present (0 or 1)
  → C++ FSM performs MOCKING decision
```

No navigation commands originate from OpenCV. It reports information only; **C++ decides what to do**.

## 5. Debounced level logic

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

publish(object_present, increment_vision_heartbeat=True)
```

This addresses single-frame flicker. It does **not** give the object a permanent identity; after genuinely leaving the field of view and returning, it can be treated as a new event. That is acceptable for this toy.

## 6. Runtime behavior by robot mode

| C++ FSM state | Python camera service | C++ reaction |
|---|---|---|
| IDLE | Capture and publish debounced flag | Newly armed object can start MOCKING |
| MOCKING | May continue capture/publish | Must not retrigger while active |
| COOLDOWN | May continue capture/publish | Suppress mocking until cooldown ends |
| TELEOP | May continue capture/publish | Ignore autonomous mock triggers |

Keeping the camera running independently is simpler than stopping/reopening the camera on every transition. No ROS coordination is needed.

## 7. Configuration

```text
CAMERA_INDEX          default 0 (or actual Pi camera device/pipeline)
FRAME_WIDTH           default 640
FRAME_HEIGHT          default 480
TARGET_FPS            initial target 10; tune to hardware
ROI_Y_START_RATIO     default 0.50
HSV_LOWER, HSV_UPPER  calibrated for the chosen demo object
MIN_CONTOUR_AREA      calibrated against resolution and target distance
DETECT_FRAMES         default 3
CLEAR_FRAMES          default 5
SHOW_PREVIEW          true on desktop, false on headless Pi
```

Treat FPS as a prototype goal, not a performance guarantee for every Raspberry Pi configuration. Camera Module 3 may require an appropriate camera backend rather than `cv2.VideoCapture(0)`; test the available camera stack before demo day.

## 8. Acceptance tests

| Test | Setup | Pass condition |
|---|---|---|
| P3-T01 | Camera on, empty controlled floor | `object_present` stays `0` in most frames |
| P3-T02 | Place the selected demo target in ROI | Debounced `object_present` becomes `1` |
| P3-T03 | Keep target stationary for 30 s | One stable `1` level; C++ triggers no repeated mocking |
| P3-T04 | Cover target for 1–2 frames | Output does not drop to `0` if `CLEAR_FRAMES=5` |
| P3-T05 | Remove target for at least 5 frames | Output returns to `0`, rearming future detection |
| P3-T06 | Place target again after cooldown | One new mock trigger is possible |
| P3-T07 | Connect controller with target visible | Robot remains in TELEOP; no autonomous mock trigger |
| P3-T08 | Disconnect camera | Vision worker reports failure; C++ detects heartbeat timeout |
| P3-T09 | Perform 10 placements at known demo positions | **Development target:** at least 8/10 cause detection within a few processed frames |
| P3-T10 | Perform 10 no-target checks in demo conditions | **Development target:** no more than 2/10 false triggers |

Detection targets in tests are **proposed acceptance thresholds** for a college demonstration, not measured results. Report actual measured counts rather than presenting targets as achievements.

## 9. Deliverables and definition of done

- `python/vision_service.py` reads the real camera and uses `python/ipc.py` from Phase 2.
- A configuration file or constants allow calibrating target color and ROI without editing core logic.
- A short test log or video demonstrates stable detection and absence rearming.
- Existing C++ mode switches and cooldown still work without code changes to the Python vision algorithm.

## 10. Known limitations

- A moving camera changes the visible background and light conditions; tune and demonstrate under conditions where this detector is reliable.
- HSV masks detect appearance, not semantics; the detected item is not necessarily rubbish.
- A single camera ROI cannot guarantee robust depth, obstacle clearance or collision prevention.
- Tracking distinct objects is **not** required. This is deliberate scope control to keep the project manageable.
