# Phase 1.5A acceptance test record

> **Revised UI note:** the controller page now uses **toggle** direction buttons
> (tap to start, tap again / STOP / another direction to stop) and an explicit
> **CONNECT/DISCONNECT** button; the silent auto-reclaim after release was
> removed (P1.5-R16). The results below were recorded against the previous
> hold-to-move UI; T02/T05/T08/T13/T15 must be re-run on the phone against the
> revised UI before Phase 2 integration.

Environment: Linux dev machine, `./build/trashtalk --web --port <p>`, driven with
`curl` (HTTP contract) alongside console scenario injection. A real-phone run of
P1.5-T02/T05 and P1.5-T13 (full 10 s toggle) is listed below as a manual
demonstration item — BLE 1.5B is **deferred**, not delivered (per PRD 12).

## Executed results (automated)

| Test | Result | Evidence |
|---|---|---|
| P1.5-T01 | PASS | boot `/api/status` → `{"connected":false,"mode":"IDLE",...}`, motors STOP |
| P1.5-T03 | PASS | `GET /`, `/controller.js`, `/style.css` → 200; no claim event logged |
| P1.5-T04 | PASS | `POST /api/session` (correct token) → `{"ok":true,...}`, `[STATE] IDLE -> TELEOP`, `[MOTOR] STOP`, exactly one connect |
| P1.5-T09 | PASS | second session claim while first active → 409 `{"error":"busy"}` |
| P1.5-T12 | PASS | duplicate seq → 409; unknown command `WALK` → 409 (no FSM event); wrong session id → 409; wrong pair token → 403 |
| P1.5-T14 | PASS | each server start logs a fresh token (`4fd6c5…`, `3b09c…`, …); old session id after restart → `not the active session` |
| P1.5-T06 | PASS | claim → `[EVENT] … FORWARD` → heartbeats continue, no further commands → `[WEB] motion lease expired -> STOP`, mode stays TELEOP |
| P1.5-T07 | PASS | no heartbeats → `[WEB] session lease expired -> disconnect` → `TELEOP -> IDLE`, connected:false |
| P1.5-T08 | PASS | `POST /api/release` → 200, `[STATE] TELEOP -> IDLE`, STOP |
| P1.5-T10 | PASS | console `distance 5`, web claim, web `FORWARD` → `[EVENT] forward blocked (distance=5cm, threshold=15cm)`, motor STOP |
| P1.5-T11 | PASS | console `object 1` → MOCKING request 1; web claim mid-mock → `MOCKING -> TELEOP` + `tts cancel request=1` + lid CLOSED/face NEUTRAL; late console `tts_done` → `tts event ignored (no active mock)` |
| P1 regression (P1-T01…T10) | PASS | `./build/fsm_tests` → 0 failures after all Phase 1.5 changes |

Console drive commands (`connect`, `forward`, …) sent while a web session is
active print `[WARN] console drive command ignored (web session active)`
(single-driver rule, P1.5-R10).

## Manual demonstration items (needs a real phone on the same Wi-Fi)

- **P1.5-T02** — scan the QR (`tools/show_pair_qr.sh <port>`, requires `qrencode`
  for the drawn code; the printed URL also works directly) on the phone.
- **P1.5-T05 (revised)** — tap `UP` once, then tap it again: repeated simulated
  `FORWARD` then `STOP` on the second tap (replay logged server-side as repeated
  `/api/control` with rising `seq`, stopping after the second tap).
- **P1.5-T15 (new)** — tap DISCONNECT, leave the page open ≥ 10 s: status stays
  OFFLINE with no silent re-claim; tapping CONNECT reconnects.
- **P1.5-T13** — stay connected ~10 s with no direction active: heartbeats keep the
  session in TELEOP; motors remain STOP (automated version verified for ~1.4 s
  plus a 2.6 s negative case).
- **Page-close behavior** — closing the tab mid-direction: motion lease STOP after
  ≤ 350 ms, then session expiry to IDLE (server watchdog is authoritative;
  `sendBeacon` release is best-effort).
