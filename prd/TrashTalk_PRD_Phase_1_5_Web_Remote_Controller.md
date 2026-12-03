# Phase 1.5 PRD — Web Remote Controller, QR Pairing & Optional Bluetooth

**Project:** TrashTalk — interactive trash-talking toy robot  
**Version:** 1.0 (30 October 2026)  
**Position:** **Phase 1 → Phase 1.5 → Phase 2**  
**Primary language:** C++17 (robot FSM and local web service), HTML/CSS/vanilla JavaScript (phone UI)  
**Status:** Implementation specification; no controller application or physical robot is assumed to exist yet.  
**Output:** A phone can open the remote-controller page by scanning a QR code, claim an active control session, drive a **simulated** robot and disconnect safely. A Bluetooth alternative is described as a separate, optional sub-milestone.

## 1. Problem statement

Phase 1 uses typed commands such as `connect`, `forward` and `disconnect` to simulate a controller. The real TrashTalk demonstration needs a **web controller on a phone**, so a person can drive the toy without using a laptop terminal.

The intended behavior is: **when an authenticated web or Bluetooth controller session becomes active, the C++ FSM receives `CONTROLLER_CONNECTED` and enters `TELEOP`; after disconnect or timeout, it stops movement and returns to `IDLE`.** The web interface must not be allowed to bypass the central FSM.

### Important terminology

- **QR code:** A way to **discover/open a URL**, not a wireless communication transport. In this project, it opens the local web controller over **Wi-Fi/LAN**.
- **Wi-Fi/LAN:** Carries browser ↔ Raspberry Pi HTTP requests (or a future WebSocket transport).
- **Bluetooth/BLE:** A separate wireless transport; a Bluetooth device appearing in phone settings does **not** prove an active TrashTalk controller session.
- **Connected flag:** A C++-owned logical state determined by an accepted controller handshake **and a recent heartbeat**; it is not set merely because the QR was scanned or the phone paired at the OS level.

## 2. Outcomes and scope

### Phase 1.5A — required: QR → web controller over Wi-Fi

1. Run a small local **C++ HTTP server** alongside the existing Phase 1 FSM.
2. Serve a mobile-friendly controller page from the Raspberry Pi (or a Linux laptop during development).
3. Show a QR code containing the controller URL plus a temporary pairing code.
4. After the page loads, authenticate a session and publish `CONTROLLER_CONNECTED` to the C++ event queue.
5. Send directional input (`FORWARD`, `BACKWARD`, `LEFT`, `RIGHT`, `STOP`) from **toggle** direction buttons.
6. Periodically send a heartbeat, show connection/state on the page, and release control on user request.
7. Stop on button release, lost control messages, closed page, expired session or disconnected network.
8. Preserve the Phase 1 mock-motor and mock-ultrasonic behavior; nothing moves physically yet.
9. Make the Phase 1 terminal controller an alternative **test adapter**, not a second simultaneously active driver.

### Phase 1.5B — optional: Bluetooth controller transport

Provide the **same controller-session and event interface** through BLE **only if** the chosen phone/browser can actually use it. This is **not** a prerequisite to Phase 2; Phase 1.5A is sufficient to build and test the robot's web remote. If BLE is implemented now, its own tests must pass; otherwise record it as deferred, not delivered.

### Explicitly out of scope

- Real ESP32 motor/servo/sonar integration (Phase 5), camera, detection, real audio or Gemini API.
- ROS, cloud server, accounts/database, login pages, phone app, public Internet exposure.
- Joystick physics, streaming video, multiuser control, internet-wide remote access.
- Assuming that any QR scan or generic Bluetooth pairing gives safe motor-control authority.

## 3. Core user stories

**US-01 — Pair by QR.** As a demonstrator, I scan a QR code shown by TrashTalk, open a local webpage, see a *Connected* badge only after successful session establishment, and can drive its mock controls.

**US-02 — Manual control.** As a user, I tap a direction button once to start repeated movement commands, and tap it again (or tap STOP or another direction) to make the robot stop, rather than continue indefinitely.

**US-03 — Mode priority.** As the robot, I switch from `IDLE`, `MOCKING` or `COOLDOWN` to `TELEOP` when a valid controller takes control, stopping autonomous output and invalidating any mock audio request.

**US-04 — Session loss.** As the robot, I issue `STOP` and return to `IDLE` when the controller disconnects or heartbeat expires. A lost button-command stream stops motion **before** the longer session timeout expires.

**US-05 — Single controller.** As the demonstrator, I know which phone owns control; a second phone cannot issue competing directions without the first releasing or timing out.

## 4. Architecture (fits Phases 1 and 2)

```text
             PHONE (same Wi-Fi / robot hotspot)
      QR scan → local controller webpage
      HTML / CSS / JS: buttons, status, heartbeat
                         |
                 HTTP request/response
                         |
           RASPBERRY PI / LINUX, C++17
    +-----------------------------------------+
    | Minimal HTTP server (background thread) |
    | - static UI + pairing                   |
    | - session + heartbeat validation        |
    | - enqueue validated control events      |
    +-------------------+---------------------+
                        | thread-safe event queue
    +-------------------v---------------------+
    | EXISTING PHASE 1 RobotController        |
    | - single owner of FSM                   |
    | - IDLE / TELEOP / MOCKING / COOLDOWN    |
    | - simulated motor + safety outputs      |
    +-------------------+---------------------+
                        | phase 2 onward
              /dev/shm/trashtalk_v1
                 Python vision / audio

   Optional 1.5B: BLE adapter -----+ to the SAME event queue
```

**Single-writer rule:** HTTP/BLE handlers **never directly call motor functions or mutate `RobotController::state`**. They validate requests and enqueue events. The existing main C++ loop consumes those events and remains the single decision-maker.

**Recommended small library:** `cpp-httplib` for the C++ HTTP server. Plain HTTP + JavaScript `fetch()` polling is enough for a toy and avoids a WebSocket framework. The page is hosted by the same server as the API, so no CORS setup is needed. A WebSocket implementation is an optional later improvement, **not** required for this phase.

## 5. Device and network setup

1. Run the C++ controller/server on the development laptop first; move to Raspberry Pi when ready.
2. Phone and host must be on the **same reachable Wi-Fi network**, or the Pi can create a local hotspot. Scanning a URL cannot create Wi-Fi connectivity by itself.
3. Bind the server to the appropriate LAN interface (e.g. `0.0.0.0:8080` for a trusted local test), not just `127.0.0.1`. Use a reachable host LAN IP in the QR URL; `raspberrypi.local` may be offered as a convenience but must not be assumed to resolve on every phone.
4. Generate a random, short-lived `pair_token` on startup. Example QR content (illustrative only):

   `http://192.168.1.42:8080/?pair=<generated-token>`

5. Render the QR on the laptop/Pi screen or display it in the terminal using a QR generator such as `qrencode`. QR generation may be implemented with a small helper; it must not become a dependency of the main FSM.
6. Open the URL using the phone's usual camera/QR scanner. The browser downloads the web UI; no permission to access the phone camera is needed **inside** the webpage.
7. For a local classroom demo, keep it on a trusted LAN; **do not port-forward this control endpoint onto the public Internet**. On shared/untrusted networks, move to HTTPS before treating the connection as secure.

## 6. Controller UI requirements

### Minimum mobile layout

```text
+------------------------------------+
|         TRASHTALK REMOTE           |
| Connection: CONNECTED / OFFLINE    |
| Robot mode: TELEOP / IDLE          |
|                                    |
|                 [ UP ]             |
|           [LEFT] [STOP] [RIGHT]    |
|                [DOWN]              |
|                                    |
|   [ CONNECT ] / [ DISCONNECT ]     |
|  Message/status: Robot stopped     |
+------------------------------------+
```

- Responsive touch targets large enough for a phone; no frontend framework necessary.
- **Direction buttons are toggles, not hold-to-move** (revised after first use): the first tap starts the direction (e.g. `FORWARD`), and it continues until the user taps the **same active direction again**, taps **STOP**, or taps a different direction (last tap wins; the previous direction is stopped automatically). Keyboard arrow keys or WASD may be added for laptop testing.
- While a toggle direction is active, the client still repeats the command every **100 ms** (adjustable target) to feed the server-side **motion lease** — the lease semantics are unchanged; only the start/stop trigger changes. A direction with no refresh is stopped by the lease exactly as before.
- **Connection is an explicit toggle** (revised after first use): the page shows **CONNECT** when disconnected and **DISCONNECT** when connected. Tapping CONNECT claims a session; tapping DISCONNECT releases it. After an explicit DISCONNECT, the client must **not** auto-reclaim while the page stays open — reconnection happens only via CONNECT.
  - **Known defect to fix:** the current `web/controller.js` status poll auto-re-claims whenever `!sessionId && pairToken` is true, so the controller silently reconnects after Release ("won't disconnect"). The auto-claim-on-open behavior is removed in favor of the explicit toggle.
- Send a session heartbeat every **500 ms** while connected, even if no button is pressed.
- Poll `/api/status` roughly every **500 ms** and show the current C++ state plus a visible connection indicator.
- On `visibilitychange`, `blur`, or page shutdown, attempt `STOP` and/or release. **The server watchdog is still required**, because browsers cannot guarantee delivery of a final message when a page closes.
- **Vision panel (Phase 2 integration, revised after first use):** the page shows a collapsible **Vision** panel embedding the **raw camera stream** (`<img>` at `http://<same-host>:8081/raw`, host taken from the page URL) plus a one-line status `object_present: 0/1` polled from `:8081/state` every ~500 ms. If the vision service is not running, the panel shows a **"Vision offline"** placeholder — the controller keeps working with no errors. The full Input → Process → Output progression stays on the vision service's own page (`:8081`), which can be opened side by side.
- A future speech-input control can be shown as **disabled / coming in Phase 4**, not as a working feature.

## 7. State model and watchdog semantics

### Connection lifecycle

```text
UNPAIRED
  → QR URL opened / BLE discovered
  → SESSION_REQUESTED
  → SESSION_ACTIVE (token accepted + lease granted)
  → heartbeat continues: active
  → release / lease expires / transport closes
  → SESSION_CLOSED
```

**Critical rule:** `controllerConnected = true` is set only after a **successful session claim**, and remains true only while the lease is valid. QR scans, GET requests, physical BLE pairing and Wi-Fi association alone do **not** set it.

### Two independent timeouts

| Watchdog | Proposed development default | On expiration |
|---|---:|---|
| **Motion-command lease** | **350 ms** since last valid held-direction refresh | `STOP` immediately; **stay in TELEOP** if session heartbeat still valid |
| **Session heartbeat lease** | **2,000 ms** since last valid heartbeat (or accepted input) | `STOP`, clear active driver/session, emit `CONTROLLER_DISCONNECTED`, enter `IDLE` |

These are **software-demo target values**, not verified safe physical stopping times. Re-evaluate them with actual speed, sensors and the ESP32 motor failsafe in Phase 5. Use `std::chrono::steady_clock` for deadlines.

### Mode and event mapping

| Event / condition | C++ action |
|---|---|
| Valid session claimed | `CONTROLLER_CONNECTED`; stop previous output, `→ TELEOP` |
| `FORWARD` while TELEOP | Mock `FORWARD`, **unless** simulated front ultrasonic is inside the configured threshold; then `STOP` |
| `BACKWARD`, `LEFT`, `RIGHT` while TELEOP | Mock specified motion (forward-only sensor is **not** full-direction safety) |
| `STOP` or direction toggled off | Immediately mock STOP; remain `TELEOP` |
| Motion refresh watchdog expires | STOP; remain `TELEOP` |
| Explicit release / heartbeat timeout | STOP; publish disconnect; `→ IDLE` |
| Valid connection during `MOCKING` | STOP, cancel/invalidate mock audio request, close lid, `→ TELEOP` |
| Object detection while connected | Ignore autonomous mocking trigger (existing Phase 1 rule) |
| Second client attempts to claim active slot | Reject / return busy; do not steal first client's control |

**Mode behavior:** In Phase 1.5, acquiring the single controller session automatically enters `TELEOP`. To resume autonomous patrol, select **Release Controller** or let the session expire. This keeps compatibility with the Phase 1 FSM; no separate mode-toggle variable is required yet.

## 8. HTTP API contract (MVP)

JSON is used over **HTTP only** between browser and the local C++ web server. **Do not** put HTTP payloads or browser session strings into Phase 2's binary shared-memory block.

| Method / route | Request | Response / behavior |
|---|---|---|
| `GET /` | QR URL contains `?pair=...` | Static controller HTML/JS; loading alone does **not** claim control |
| `POST /api/session` | `{ "pair_token": "..." }` | `{ "ok": true, "session_id": "opaque", "mode": "TELEOP" }` or rejected / busy |
| `POST /api/heartbeat` | `{ "session_id": "..." }` | `{ "ok": true }`; refresh session lease |
| `POST /api/control` | `{ "session_id": "...", "seq": 12, "command": "FORWARD" }` | `{ "ok": true }` if current owner, fresh sequence, valid command |
| `GET /api/status` | Active session ID, if required | `{ "connected": true, "mode": "TELEOP", "last_command": "STOP", "message": "..." }` |
| `POST /api/release` | `{ "session_id": "..." }` | STOP, expire session, emit disconnect, return to IDLE |

**Rules:**

1. `pair_token` must be randomly generated at startup, not hardcoded into the webpage or repository. Use a long unpredictable value rather than a four-digit PIN. A QR-embedded secret is a **convenience pairing token**, not robust protection against someone who sees or copies it.
2. On `POST /api/session`, accept **one active driver**, generate a distinct opaque `session_id`, and return it to the client. Keep it in JavaScript memory rather than persistent browser storage for the prototype.
3. Validate `session_id` on every command and heartbeat. Reject missing, wrong, expired, or non-owner sessions.
4. `seq` increases for each `POST /api/control`; reject duplicate or older command sequence numbers for a session. Use a clear wrap/reconnect policy; for demo sessions simply issue a new session before wrap is realistic.
5. Server-side movement command is **one of** `FORWARD`, `BACKWARD`, `LEFT`, `RIGHT`, `STOP`. Unknown commands return an error and **never reach the FSM**.
6. Validate JSON size/field types; cap request body size and rate-limit unauthenticated requests on a small scale. Do not allow remote arbitrary shell execution.
7. API handlers **enqueue** `ControllerInput` events; `RobotController::update()` consumes them. Never block the FSM on HTTP traffic.
8. Treat stale, disconnected or malformed input as **no authority to move**. A successful HTTP request alone does not prove a trustworthy controller unless the session matches.
9. Only the active driver can issue commands; any additional viewers are read-only or receive a clear `BUSY` response.

### Example event adapter

```cpp
// Shape only, NOT full implementation or a requirement to use these names.
enum class ControlCommand { Forward, Backward, Left, Right, Stop };
enum class ControllerEventKind { Connected, Disconnected, Command };

struct ControllerEvent {
    ControllerEventKind kind;
    ControlCommand command = ControlCommand::Stop;
    std::uint64_t sequence = 0;
};

// HTTP thread validates request and enqueues ControllerEvent.
// Main C++ FSM loop drains queue and calls existing state handlers.
```

**Concurrency:** Keep the HTTP worker and FSM loop separate. Protect the short event queue with a mutex; don't hold that lock while serving files, writing network responses or calling the robot's update logic. Watchdog checks run on the FSM side even if the HTTP thread stalls.

## 9. Bluetooth transport — optional sub-milestone 1.5B

Bluetooth and QR pairing are **not** interchangeable implementations. QR-to-web works through LAN; Bluetooth needs a separate protocol implementation.

### If a BLE web controller is genuinely required

1. Raspberry Pi exposes a BLE **GATT peripheral service** (e.g. through BlueZ) whose characteristics carry `CLAIM`, `HEARTBEAT`, `COMMAND`, `RELEASE` and optionally robot status.
2. A compatible phone browser uses **Web Bluetooth** after the user initiates device selection and grants permission. Web Bluetooth is limited-availability, depends on compatible hardware/browser, and requires a **secure web context (HTTPS)** for non-localhost pages; opening the normal `http://<Pi LAN IP>:8080` page is **not enough** for BLE access.
3. Chrome on Android supports Bluetooth Low Energy web connections; Chrome on iPhone/iPad does **not** provide this capability. Do not promise an iPhone browser can use the BLE path.
4. The BLE adapter converts an authenticated GATT claim and subsequent valid heartbeat/command writes into the **same** C++ `ControllerEvent` interface as the HTTP adapter. A raw OS Bluetooth pairing event is **not** `CONTROLLER_CONNECTED`.
5. The **same single-controller slot and both watchdogs** apply across Wi-Fi and BLE. A connected phone over Wi-Fi locks out a second Bluetooth control claim, and vice versa.
6. A BLE session requires its own demo pairing/authorization rule; do not trust every nearby BLE writer by default. Implement and test GATT permission/configuration separately.

**Recommended phase boundary:** Finish the **QR web route first**. Add BLE 1.5B **only if** it provides an actual benefit in your demo or you already have a workable compatible Android/browser and HTTPS setup. No browser Web Bluetooth or Pi GATT code is required to pass Phase 1.5A.

**Compatibility references (verified during drafting):**
- MDN Web Bluetooth API: https://developer.mozilla.org/en-US/docs/Web/API/Web_Bluetooth_API
- Google Chrome Help, connecting webpages to BLE devices: https://support.google.com/chrome/answer/6362090

## 10. Functional requirements

| ID | Priority | Requirement |
|---|---|---|
| P1.5-R01 | Must | C++ web server and FSM run concurrently without blocking `RobotController::update()`. |
| P1.5-R02 | Must | Scan QR → load controller page from a phone on a reachable local network. |
| P1.5-R03 | Must | QR page load alone does not set `controllerConnected`; an authorized session claim does. |
| P1.5-R04 | Must | Valid claimed session changes state to `TELEOP` and sends mock STOP during transition. |
| P1.5-R05 | Must | Direction buttons are **toggles**: first tap starts the direction, tapping it again / STOP / another direction stops it. Only one direction is active at a time. |
| P1.5-R06 | Must | Motion watchdog stops if command updates stop, without requiring the whole connection to expire. |
| P1.5-R07 | Must | Session timeout or explicit release stops motion and returns to `IDLE`. |
| P1.5-R08 | Must | Connection takeover from MOCKING cancels/invalidates the active clip request; stale results are ignored. |
| P1.5-R09 | Must | C++ alone owns FSM and mock motors; HTTP handlers only enqueue validated events. |
| P1.5-R10 | Must | Exactly one controller owns the manual slot at a time. |
| P1.5-R11 | Must | Mock front-ultrasonic threshold still prevents `FORWARD` in `TELEOP`. |
| P1.5-R12 | Must | Browser shows accurate Connected/Disconnected and IDLE/TELEOP statuses. |
| P1.5-R13 | Must | No real ESP32 hardware, camera or audio service is needed to demonstrate the phase. |
| P1.5-R14 | Should | Reject stale or duplicated sequenced control commands. |
| P1.5-R16 | Must | Connection is an explicit **CONNECT/DISCONNECT toggle**. After an explicit DISCONNECT the client must not auto-reclaim while the page stays open; reconnection only via CONNECT. (Fixes the observed silent-reconnect defect.) |
| P1.5-R17 | Should | **Vision panel:** embed the raw stream from the Phase 2 detector (`:8081/raw`) with an `object_present` status line (`:8081/state`); degrade to a "Vision offline" placeholder when the detector is not running, without affecting control. |
| P1.5-R15 | Optional | BLE GATT route can claim, command, heartbeat and release through the **same event adapter**, on explicitly supported client hardware. |

## 11. Implementation tasks, in order

### 1.5A — QR + Wi-Fi web remote (required)

1. **Integrate an HTTP library** into the C++17/CMake project and serve a minimal `index.html`, `controller.js` and `style.css`.
2. **Implement an in-process `ControllerInputAdapter`** with a thread-safe event queue; preserve the Phase 1 CLI input adapter for tests.
3. **Add session management**: pairing token, one active session, connect/release events, heartbeats and expiry timestamps.
4. **Implement HTTP routes** for session claim, heartbeat, commands, status and release. Log connection, command and timeout events in the terminal.
5. **Build the phone control page** with directional **toggles**, STOP, session status and an explicit **CONNECT/DISCONNECT** toggle (no auto-claim after release).
6. **Generate and display the QR** for the host's reachable LAN URL; verify the phone can actually load it on the same network.
7. **Implement motion lease and session lease**. Confirm browser lock, network loss, and forced page close do not leave simulated motors moving.
8. **Fix the silent-reconnect defect**: remove the status-poll auto-reclaim (`!sessionId && pairToken`) so DISCONNECT sticks; reconnection only via CONNECT.
9. **Run Phase 1 regression tests** plus the Phase 1.5 acceptance tests below. Do not proceed until mode switching and loss-of-contact behavior are predictable.

### 1.5B — BLE (optional, separate workstream)

1. Choose/test an actual browser + phone + HTTPS arrangement supporting Web Bluetooth; no assumed compatibility.
2. Expose minimal Pi BLE GATT service with control input; define small payloads and pairing/authorization.
3. Feed validated BLE events into the *existing* session manager and `ControllerInputAdapter`.
4. Re-run the same command, takeover, stop, exclusive-owner and timeout tests over BLE.

## 12. Acceptance tests

| Test | Given / action | Pass condition |
|---|---|---|
| P1.5-T01 | Start C++ server/FSM, phone not connected | C++ state is `IDLE`; mock motors safe |
| P1.5-T02 | Scan QR with phone on same network | Web UI loads and shows initial pairing/connection state |
| P1.5-T03 | Only open `GET /`, do not accept session | `controllerConnected` remains false |
| P1.5-T04 | Web UI claims valid session | Exactly one connect event; `IDLE → TELEOP`, initial STOP |
| P1.5-T05 | Tap `UP` once, then tap `UP` again | FORWARD starts on the first tap, STOP on the second; no hold required |
| P1.5-T06 | Tap `UP`, then tap `RIGHT` | RIGHT starts and FORWARD stops automatically (one active direction) |
| P1.5-T07 | Active direction, then cut control-command updates while heartbeat continues | STOP within configured **motion lease**; remains TELEOP |
| P1.5-T07 | Disconnect Wi-Fi / kill browser process during motion | STOP after command lease, then `TELEOP → IDLE` after session expiry |
| P1.5-T08 | Tap DISCONNECT while a direction is active | Immediate STOP, session invalidated, returns to IDLE |
| P1.5-T09 | Connect a second phone while first is active | Second cannot issue movement; first retains authority |
| P1.5-T10 | Set simulated front distance to 5 cm, activate UP | FORWARD rejected and STOP logged |
| P1.5-T11 | Trigger mock in IDLE, connect web remote before playback completes | C++ enters TELEOP; late clip completion ignored |
| P1.5-T12 | Try malformed session, stale seq or unknown command | HTTP rejects; no FSM motor action |
| P1.5-T13 | Stay connected without movement input for 10 s | Connection remains TELEOP via heartbeat; motors remain STOP |
| P1.5-T14 | Restart server | Old session IDs are no longer accepted; fresh pairing works |
| P1.5-T15 | Tap DISCONNECT, leave the page open 10 s | Status stays OFFLINE; **no silent re-claim**; tapping CONNECT reconnects |
| P1.5-T16 | Vision service running, then killed, while the page stays open | Panel shows the raw stream + `object_present` status; after the kill it shows "Vision offline" and control still works |
| P1.5B-T01 | **Optional BLE:** claim from supported phone | Valid BLE claim leads to TELEOP; raw OS pairing alone does not |
| P1.5B-T02 | **Optional BLE:** disconnect mid-motion | Motion stops, then lease expires back to IDLE |
| P1.5B-T03 | **Optional BLE:** Wi-Fi controller is already active | BLE claim denied until existing controller releases or times out |

## 13. Definition of done

**Phase 1.5A is complete when:**

- A real phone opens the controller page after scanning the QR and sends authenticated control commands to the **C++ Phase 1 FSM**.
- The browser's *Connected* indication corresponds to an active server-side session (not merely a scanned URL).
- Mode switching, toggle direction commands, disconnect STOP, heartbeat timeout, single-owner restriction and simulated ultrasonic protection work.
- Tapping DISCONNECT reliably disconnects and the page does not silently reconnect (P1.5-T15).
- The vision panel embeds the raw stream and degrades gracefully when the detector is off (P1.5-T16).
- The robot logic continues to update when the webpage is disconnected or slow.
- P1.5-T01 through P1.5-T16 pass; no camera, real audio, BLE or ESP32 hardware is required.

**Phase 1.5B is complete separately only if** BLE device selection, session claims, commands, disconnect behavior and ownership checks are demonstrated on a real supported phone. Do not claim it works without actual BLE hardware/browser testing.

## 14. Handoff to Phase 2 (do not change its binary contract)

- `RobotController` and C++ FSM remain in charge of `controller_connected` and `robot_state`.
- Phase 2 shared-memory fields at **byte offset 20** (`controller_connected`) and **24** (`robot_state`) remain C++-owned; the web server updates the FSM, **then C++ publishes the resulting state** to shared memory.
- Python OpenCV and audio workers **must not** take controller ownership or write these fields.
- Web commands stay on the C++ HTTP/BLE adapter: do not mix JSON network commands into binary shared memory.
- No change to existing FSM states, speech IDs or mock behavior is required; Phase 1.5 replaces simulated manual `connect` and movement input with real phone events.

## 15. Suggested repository additions

```text
trashtalk/
├── src/
│   ├── main.cpp                    # Existing Phase 1 FSM loop
│   ├── robot_controller.cpp        # Existing FSM owner
│   ├── web_server.cpp              # NEW: HTTP API and static UI hosting
│   ├── controller_session.cpp      # NEW: pairing, active driver, leases
│   └── controller_event_queue.cpp  # NEW: thread-safe input adapter
├── include/
│   ├── web_server.hpp
│   ├── controller_session.hpp
│   └── controller_event_queue.hpp
├── web/
│   ├── index.html
│   ├── controller.js
│   └── style.css
├── tools/
│   └── show_pair_qr.sh             # Optional QR-display helper
└── tests/
    └── web_controller_tests.md
```

**Build-order rule:** Implement the QR/Wi-Fi remote first, then Phase 2 Python IPC, Phase 3 vision, Phase 4 voice/lid and Phase 5 ESP32 hardware. The software-only robot should already be remotely controllable before computer vision is connected.
