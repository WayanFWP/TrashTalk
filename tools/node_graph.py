#!/usr/bin/env python3
"""TrashTalk Phase 3 — live "node graph" view of the shared-memory contract.

A read-only spectator, like `rqt_graph` is for ROS: serves one SVG page on
http://0.0.0.0:8082/ showing the three Phase 3 nodes (C++ FSM owner, vision
service, audio service), the arrows between them labeled with the live field
values, and box color showing whether each node is alive (heartbeat fresh /
process attached). It never writes to the shm block (P3-R04: spectator).

Attach behavior follows the other workers: retry until the C++ owner has
created the block, re-baseline automatically after a C++ restart.

Examples:
  python3 tools/node_graph.py              # then open http://localhost:8082/
  python3 tools/node_graph.py --port 8083
"""

import argparse
import json
import os
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                os.pardir, "python"))
from ipc import (AUDIO_STATUS, OFF_AUDIO_CANCEL_ID, OFF_AUDIO_COMPLETED_ID,
                 OFF_AUDIO_REQUEST_ID, OFF_AUDIO_STATUS, OFF_CLIP_ID,
                 OFF_CONTROLLER_CONNECTED, OFF_CPP_HEARTBEAT, OFF_FACE_MODE,
                 OFF_LID_MODE, OFF_OBJECT_PRESENT, OFF_ROBOT_STATE,
                 OFF_VISION_HEARTBEAT, ROBOT_STATES, ShmClient, ShmError)

FACE_MODES = {0: "NEUTRAL", 1: "ANGRY", 2: "TALKING"}
LID_MODES = {0: "CLOSED", 1: "OPEN"}
STALE_S = 2.0  # same staleness rule the FSM applies to vision


def glog(msg):
    print(f"[GRAPH] {msg}", file=sys.stderr, flush=True)


class Watcher:
    """Background sampler: latest shm snapshot + node liveness."""

    def __init__(self):
        self.shm = None
        self.lock = threading.Lock()
        self.snapshot = {"shm_attached": False, "error": None}
        self.running = True
        self.thread = threading.Thread(target=self._loop, daemon=True)
        self.thread.start()

    def _attach(self):
        try:
            self.shm = ShmClient()
            glog(f"attached (session {self.shm.session:#x})")
        except ShmError:
            self.shm = None

    def _pids(self):
        """Processes with the shm block open: [{pid, cmd, full}]."""
        found = []
        for entry in os.listdir("/proc"):
            if not entry.isdigit():
                continue
            try:
                cmd = open(f"/proc/{entry}/cmdline", "rb").read()
                full = cmd.replace(b"\0", b" ").decode(errors="replace").strip()
                if not full:
                    continue
                for fd in os.listdir(f"/proc/{entry}/fd"):
                    try:
                        if os.readlink(f"/proc/{entry}/fd/{fd}") == "/dev/shm/trashtalk_v1":
                            found.append({"pid": int(entry),
                                          "cmd": os.path.basename(
                                              full.split(" ", 1)[0]),
                                          "full": full})
                            break
                    except OSError:
                        continue
            except (OSError, ValueError):
                continue
        return found

    def _snap(self, prev):
        fields = self.shm.read_all()
        now = time.time()

        def fresh(name, off):
            """Heartbeat advanced since the last sample?"""
            val = fields[off // 4]
            key = f"{name}_val"
            last = prev.get(key)
            last_t = prev.get(f"{name}_t")
            if val != last:
                prev[key], prev[f"{name}_t"] = val, now
                last_t = now
            return now - (last_t or now)

        vision_age = fresh("vision", OFF_VISION_HEARTBEAT)
        cpp_age = fresh("cpp", OFF_CPP_HEARTBEAT)
        pids = self._pids()
        pids_key = json.dumps(pids)
        if pids_key != prev.get("pids"):
            prev["pids"] = pids_key
            prev["pids_t"] = now
        audio_attached = any("audio_service" in p["full"] for p in pids)
        vision_attached = any("vision_service" in p["full"] for p in pids)
        return {
            "shm_attached": True,
            "session": self.shm.session,
            "pids": pids,
            "fsm": {
                "alive": cpp_age <= STALE_S,
                "state": ROBOT_STATES.get(fields[OFF_ROBOT_STATE // 4], "?"),
                "controller": bool(fields[OFF_CONTROLLER_CONNECTED // 4]),
                "request": fields[OFF_AUDIO_REQUEST_ID // 4],
                "cancel": fields[OFF_AUDIO_CANCEL_ID // 4],
                "clip": fields[OFF_CLIP_ID // 4],
                "face": FACE_MODES.get(fields[OFF_FACE_MODE // 4], "?"),
                "lid": LID_MODES.get(fields[OFF_LID_MODE // 4], "?"),
            },
            "vision": {
                "alive": vision_age <= STALE_S or vision_attached,
                "object_present": fields[OFF_OBJECT_PRESENT // 4],
                "stale_s": round(vision_age, 1),
            },
            "audio": {
                "alive": audio_attached,
                "completed": fields[OFF_AUDIO_COMPLETED_ID // 4],
                "status": AUDIO_STATUS.get(fields[OFF_AUDIO_STATUS // 4], "?"),
            },
        }

    def _loop(self):
        prev = {}  # heartbeat history: lives outside the published snapshot
        while self.running:
            if self.shm is None:
                self._attach()
            try:
                if self.shm is not None:
                    if self.shm.session_changed():
                        glog("C++ owner restarted; re-attaching")
                        self.shm.close()
                        self.shm = None
                        prev = {}  # fresh session: restart liveness tracking
                        continue
                    with self.lock:
                        self.snapshot = self._snap(prev)
                        self.snapshot["error"] = None
            except (OSError, ShmError) as e:
                with self.lock:
                    self.snapshot["error"] = str(e)
                    if isinstance(e, ShmError):
                        self.shm = None
                        self.snapshot["shm_attached"] = False
            time.sleep(0.2)

    def state(self):
        with self.lock:
            snap = {k: v for k, v in self.snapshot.items() if k != "_prev"}
        return snap


PAGE = """<!doctype html><html><head><meta charset="utf-8">
<title>TrashTalk node graph</title>
<meta name="viewport" content="width=device-width, initial-scale=1">
<style>
 body{background:#111;color:#ddd;font:14px/1.4 monospace;margin:0}
 h1{font-size:15px;margin:10px 14px;color:#9cf}
 svg{width:100%;height:auto;max-width:760px;display:block;margin:0 auto}
 .box{stroke:#555;stroke-width:2;rx:8}
 .dead{fill:#333 !important}
 text{fill:#eee}
 .lbl{fill:#aaa;font-size:11px}
 .err{color:#f66;margin:8px 14px}
</style></head><body>
<h1>TrashTalk shm node graph — /dev/shm/trashtalk_v1</h1>
<div class="err" id="err"></div>
<svg viewBox="0 0 760 420" xmlns="http://www.w3.org/2000/svg">
 <defs><marker id="arr" markerWidth="9" markerHeight="7" refX="8" refY="3.5" orient="auto">
  <polygon points="0 0, 9 3.5, 0 7" fill="#888"/></marker></defs>

 <!-- FSM box -->
 <rect id="box_fsm" x="270" y="30" width="220" height="150" class="box" fill="#0d3b1e"/>
 <text x="285" y="52" font-size="14">C++ FSM owner</text>
 <text class="lbl" x="285" y="74">state: <tspan id="f_state" fill="#fff"></tspan></text>
 <text class="lbl" x="285" y="94">controller: <tspan id="f_ctrl" fill="#fff"></tspan></text>
 <text class="lbl" x="285" y="114">request: <tspan id="f_req" fill="#fff"></tspan>  cancel: <tspan id="f_cancel" fill="#fff"></tspan></text>
 <text class="lbl" x="285" y="134">clip: <tspan id="f_clip" fill="#fff"></tspan>  face: <tspan id="f_face" fill="#fff"></tspan></text>
 <text class="lbl" x="285" y="154">lid: <tspan id="f_lid" fill="#fff"></tspan></text>

 <!-- vision box -->
 <rect id="box_vis" x="40" y="270" width="200" height="120" class="box" fill="#0d3b1e"/>
 <text x="55" y="292" font-size="14">vision_service</text>
 <text class="lbl" x="55" y="316">object_present: <tspan id="v_obj" fill="#fff"></tspan></text>
 <text class="lbl" x="55" y="336">heartbeat age: <tspan id="v_age" fill="#fff"></tspan>s</text>
 <text class="lbl" x="55" y="360">status: <tspan id="v_alive" fill="#fff"></tspan></text>

 <!-- audio box -->
 <rect id="box_aud" x="520" y="270" width="200" height="120" class="box" fill="#0d3b1e"/>
 <text x="535" y="292" font-size="14">audio_service</text>
 <text class="lbl" x="535" y="316">completed: <tspan id="a_done" fill="#fff"></tspan></text>
 <text class="lbl" x="535" y="336">status: <tspan id="a_status" fill="#fff"></tspan></text>
 <text class="lbl" x="535" y="360">status: <tspan id="a_alive" fill="#fff"></tspan></text>

 <!-- arrows -->
 <line x1="245" y1="310" x2="265" y2="140" stroke="#888" stroke-width="2" marker-end="url(#arr)"/>
 <text class="lbl" x="150" y="215">object_present=<tspan id="e_obj" fill="#fff"></tspan></text>
 <text class="lbl" x="180" y="232">vision_heartbeat</text>

 <line x1="490" y1="330" x2="516" y2="330" stroke="#888" stroke-width="2" marker-end="url(#arr)"/>
 <text class="lbl" x="404" y="322">req/cancel</text>

 <line x1="516" y1="300" x2="490" y2="300" stroke="#888" stroke-width="2" marker-end="url(#arr)"/>
 <text class="lbl" x="392" y="292">completed/status</text>

 <text class="lbl" x="300" y="410">attached: <tspan id="pids" fill="#fff"></tspan></text>
</svg>
<script>
function t(id, v){const e=document.getElementById(id); if(e) e.textContent=v;}
function box(id, alive){const e=document.getElementById(id);
 e.setAttribute("fill", alive ? "#0d3b1e" : "#331111");}
async function poll(){
 try{
  const s = await (await fetch("/state")).json();
  t("err", s.error ? "shm error: " + s.error : (s.shm_attached ? "" : "waiting for C++ shm owner ..."));
  if(!s.fsm){return;}
  t("f_state", s.fsm.state); t("f_ctrl", s.fsm.controller ? "CONNECTED" : "no");
  t("f_req", s.fsm.request); t("f_cancel", s.fsm.cancel);
  t("f_clip", s.fsm.clip); t("f_face", s.fsm.face); t("f_lid", s.fsm.lid);
  t("v_obj", s.vision.object_present); t("v_age", s.vision.stale_s);
  t("v_alive", s.vision.alive ? "ALIVE" : "STALE");
  t("a_done", s.audio.completed); t("a_status", s.audio.status);
  t("a_alive", s.audio.alive ? "ALIVE" : "not attached");
  t("e_obj", s.vision.object_present);
  t("pids", (s.pids || []).map(p => p.pid + " " + p.cmd).join(", ") || "none");
  box("box_fsm", s.fsm.alive); box("box_vis", s.vision.alive);
  box("box_aud", s.audio.alive);
 }catch(e){ t("err", "server unreachable"); }
}
setInterval(poll, 500); poll();
</script></body></html>"""


class Handler(BaseHTTPRequestHandler):
    def do_GET(self):
        if self.path == "/state":
            body = json.dumps(WATCHER.state()).encode()
            self.send_response(200)
            self.send_header("Content-Type", "application/json")
        elif self.path in ("/", "/index.html"):
            body = PAGE.encode()
            self.send_response(200)
            self.send_header("Content-Type", "text/html; charset=utf-8")
        else:
            self.send_response(404)
            self.end_headers()
            return
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body)

    def log_message(self, fmt, *args):  # quiet
        pass


def main():
    ap = argparse.ArgumentParser(description="TrashTalk shm node graph viewer")
    ap.add_argument("--port", type=int, default=8082)
    args = ap.parse_args()

    global WATCHER
    WATCHER = Watcher()
    srv = ThreadingHTTPServer(("0.0.0.0", args.port), Handler)
    glog(f"node graph on http://0.0.0.0:{args.port}/ (waiting for shm owner)")
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        WATCHER.running = False
        if WATCHER.shm is not None:
            WATCHER.shm.close()
        srv.server_close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
