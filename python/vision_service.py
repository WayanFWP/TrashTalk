#!/usr/bin/env python3
"""TrashTalk Phase 2/3 — standalone OpenCV object detector.

Standalone camera/clip service: detects a visually distinct demo object in a
floor ROI and publishes one debounced `object_present` level. Detection logic
is independent of output sinks (log / desktop preview / MJPEG browser preview /
shared memory / `--emit-console` test adapter). No classification, no clip
selection — the C++ FSM decides what the flag means (PRD Phase 2).

Phase 3 demo path (Milestone A): `--shm` publishes the debounced level plus a
per-frame `vision_heartbeat` through /dev/shm/trashtalk_v1 for the C++ FSM
(the console bridge stays available as a manual test adapter only).

Examples:
  python3 python/vision_service.py                       # camera + log + http
  python3 python/vision_service.py --clip tests/vision_data/target_floor.mp4
  python3 python/vision_service.py --shm                 # Phase 3 demo path
  python3 python/vision_service.py --emit-console | ./build/trashtalk
  python3 python/vision_service.py --calibrate           # HSV/ROI tuning view
"""

import argparse
import json
import math
import os
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import cv2
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from ipc import OFF_OBJECT_PRESENT, OFF_VISION_HEARTBEAT, ShmClient, ShmError


def vlog(msg):
    """Diagnostic output on stderr; stdout stays clean for the console bridge."""
    print(f"[VISION] {msg}", file=sys.stderr, flush=True)

GUI_OK = False  # set False when OpenCV has no window support (headless build)


def gui_available():
    """Detect once whether window functions work (headless builds lack GTK)."""
    global GUI_OK
    if not GUI_OK:
        return False
    try:
        cv2.namedWindow("trashtalk_gui_probe")
        cv2.destroyWindow("trashtalk_gui_probe")
        return True
    except cv2.error:
        GUI_OK = False
        vlog("headless OpenCV build: desktop preview disabled")
        return False

CONFIG_PATH = "config/vision_settings.json"


# --------------------------------------------------------------------------
# Detector core: frame -> mask -> contour -> debounce. Knows nothing about
# where its output goes (P2-R01..R07, PRD §4).
# --------------------------------------------------------------------------
class Detector:
    def __init__(self, cfg):
        self.cfg = cfg
        self.positives = 0
        self.negatives = 0
        self.object_present = False

    def raw_detect(self, frame):
        """Pipeline (PRD §6): crop ROI -> HSV mask -> morphology -> contours."""
        cfg = self.cfg
        h, w = frame.shape[:2]
        y0 = int(h * cfg["roi_y_start_ratio"])
        roi = frame[y0:h, :]
        hsv = cv2.cvtColor(roi, cv2.COLOR_BGR2HSV)
        lower = np.array(cfg["hsv_lower"], dtype=np.uint8)
        upper = np.array(cfg["hsv_upper"], dtype=np.uint8)
        mask = cv2.inRange(hsv, lower, upper)
        k = int(cfg.get("morph_kernel", 3))
        if k > 0:
            kernel = np.ones((k, k), np.uint8)
            mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
            mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL,
                                       cv2.CHAIN_APPROX_SIMPLE)
        bbox = None
        if contours:
            c = max(contours, key=cv2.contourArea)
            min_area = float(cfg["min_contour_area"]) * getattr(self,
                                                                "area_scale",
                                                                1.0)
            if cv2.contourArea(c) >= min_area:
                x, y, cw, ch = cv2.boundingRect(c)
                bbox = (x, y + y0, cw, ch)  # back into full-frame coordinates
        return mask, bbox, y0

    def update_level(self, raw_detected):
        """Debounced level (PRD §7): 3 positives -> 1, 5 negatives -> 0."""
        if raw_detected:
            self.positives += 1
            self.negatives = 0
            if self.positives >= int(self.cfg["detect_frames"]):
                self.object_present = True
        else:
            self.negatives += 1
            self.positives = 0
            if self.negatives >= int(self.cfg["clear_frames"]):
                self.object_present = False
        return self.object_present

    def annotate(self, frame, mask, bbox, roi_y0, fps):
        """Debug overlay: ROI box, bounding box, mask thumb, status text."""
        out = frame.copy()
        h, w = out.shape[:2]
        cv2.rectangle(out, (0, roi_y0), (w - 1, h - 1), (255, 200, 0), 2)
        if bbox:
            x, y, cw, ch = bbox
            cv2.rectangle(out, (x, y), (x + cw, y + ch), (0, 255, 0), 2)
        state = "RAW" if bbox else "-"
        level = 1 if self.object_present else 0
        lines = [
            f"raw: {state}  +{self.positives} -{self.negatives}",
            f"object_present: {level}",
            f"fps: {fps:.1f}",
        ]
        for i, text in enumerate(lines):
            cv2.putText(out, text, (8, 24 + i * 22),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.6,
                        (0, 0, 0), 3, cv2.LINE_AA)
            cv2.putText(out, text, (8, 24 + i * 22),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.6,
                        (0, 255, 120), 1, cv2.LINE_AA)
        if mask is not None:
            thumb_h = max(1, h // 4)
            thumb_w = max(1, w // 4)
            thumb = cv2.resize(mask, (thumb_w, thumb_h))
            out[0:thumb_h, w - thumb_w:w] = cv2.cvtColor(thumb, cv2.COLOR_GRAY2BGR)
        return out


# --------------------------------------------------------------------------
# MJPEG browser preview (P2-R13): background thread, never blocks the loop.
# The detection loop only stores the latest annotated frame; each stream client
# encodes and sends in its own thread, slow/stalled clients are dropped.
# --------------------------------------------------------------------------
class PreviewHTTP:
    """Three-stage MJPEG server: /raw (input), /mask (processing), /stream
    (annotated output) + pipeline progression page. Background threads only;
    the detection loop just swaps buffers under a lock (P2-R13)."""

    def __init__(self, detector, port):
        self.detector = detector
        self.lock = threading.Lock()
        self.port = port
        self.boundary = "trashtalkframe"

        class Handler(BaseHTTPRequestHandler):
            def do_GET(self):
                if self.path in ("/stream", "/raw", "/mask"):
                    self._stream({"stream": "frame_out",
                                  "raw": "frame_raw",
                                  "mask": "frame_mask"}[self.path.strip("/")])
                elif self.path == "/state":
                    self._state()
                else:
                    self._page()

            def _stream(self, attr):
                self.send_response(200)
                self.send_header("Content-Type",
                                 f"multipart/x-mixed-replace; "
                                 f"boundary={self.server.boundary}")
                self.send_header("Cache-Control", "no-cache")
                self.end_headers()
                last = -1
                try:
                    while True:
                        with self.server.lock:
                            if self.server.seq == last:
                                self.server.seq_event.wait(timeout=0.5)
                            frame = getattr(self.server, attr)  # JPEG bytes
                            last = self.server.seq
                        if frame is None:
                            continue
                        self.wfile.write(
                            f"--{self.server.boundary}\r\n"
                            "Content-Type: image/jpeg\r\n\r\n".encode())
                        self.wfile.write(frame)
                        self.wfile.write(b"\r\n")
                except (BrokenPipeError, ConnectionResetError, OSError):
                    pass  # slow/stalled client dropped, not awaited

            def _state(self):
                d = self.server.detector
                body = json.dumps({
                    "object_present": int(d.object_present),
                    "positives": d.positives,
                    "negatives": d.negatives,
                    "raw": bool(self.server.raw_flag),
                }).encode()
                self.send_response(200)
                self.send_header("Content-Type", "application/json")
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                self.wfile.write(body)

            def _page(self):
                def cell(label, path):
                    return (f'<div class="cell"><h3>{label}</h3>'
                            f'<img src="{path}"></div>')
                body = ("""<!DOCTYPE html><html><head><meta charset="utf-8">
<title>TrashTalk vision — pipeline</title>
<style>body{font-family:system-ui;background:#111;color:#ddd;
max-width:64rem;margin:1rem auto;text-align:center}
h2{letter-spacing:.05em}
.grid{display:grid;grid-template-columns:repeat(auto-fit,minmax(18rem,1fr));
gap:1rem}
.cell{border:1px solid #333;border-radius:.5rem;padding:.5rem}
.cell h3{margin:.1rem 0 .5rem;font-size:.9rem;letter-spacing:.1em}
img{width:100%;border:1px solid #444}
#st{text-align:left;background:#181818;border:1px solid #333;
padding:.5rem;border-radius:.5rem}</style></head><body>
<h2>TRASHTALK VISION — PIPELINE</h2>
<div class="grid">
""" + cell("INPUT — raw", "/raw") + cell("PROCESS — mask", "/mask") +
    cell("OUTPUT — detected", "/stream") + """
</div>
<pre id="st">-</pre>
<script>setInterval(async()=>{try{const r=await fetch('/state');
document.getElementById('st').textContent=JSON.stringify(await r.json());}
catch(e){}},500);</script></body></html>""").encode()
                self.send_response(200)
                self.send_header("Content-Type", "text/html; charset=utf-8")
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                self.wfile.write(body)

            def log_message(self, *args):  # keep the console readable
                pass

        srv = ThreadingHTTPServer(("0.0.0.0", port), Handler)
        srv.boundary = self.boundary
        srv.lock = self.lock
        srv.detector = self.detector
        srv.raw_flag = False
        srv.frame_raw = None   # JPEG bytes: input frame
        srv.frame_mask = None  # JPEG bytes: HSV mask (processing stage)
        srv.frame_out = None   # JPEG bytes: annotated frame (output stage)
        srv.seq = 0
        srv.seq_event = threading.Event()
        srv.daemon_threads = True
        self.srv = srv
        self.raw_flag = srv.raw_flag
        self.seq_event = srv.seq_event
        self.thread = threading.Thread(target=srv.serve_forever,
                                       kwargs={"poll_interval": 0.5},
                                       daemon=True)

    def publish(self, raw_frame, mask, annotated, raw_detected):
        """Swap all three stage buffers; called from the detection loop."""
        with self.lock:
            for attr, img in (("frame_raw", raw_frame),
                              ("frame_mask",
                               cv2.cvtColor(mask, cv2.COLOR_GRAY2BGR)
                               if mask is not None else None),
                              ("frame_out", annotated)):
                if img is None:
                    continue
                ok, jpg = cv2.imencode(".jpg", img,
                                       [cv2.IMWRITE_JPEG_QUALITY, 70])
                if ok:
                    setattr(self.srv, attr, jpg.tobytes())
            self.srv.seq += 1
            self.srv.raw_flag = bool(raw_detected)
        self.seq_event.set()

    def start(self):
        self.thread.start()
        vlog(f"MJPEG preview on http://0.0.0.0:{self.port}/ (stream: /stream)")


# --------------------------------------------------------------------------
# Robust capture (P2-R14): dedicated thread keeps the LATEST frame so the
# processing loop never waits on a stale one; every frame passes a flat-band
# integrity check (truncated MJPEG frames contain a large perfectly uniform
# band); if integrity fails for >2 s the device is reopened automatically.
# --------------------------------------------------------------------------
class CameraCapture(threading.Thread):
    REOPEN_AFTER = 2.0  # seconds without an intact frame before reopening

    def __init__(self, cfg, args):
        super().__init__(daemon=True)
        self.cfg = cfg
        self.args = args
        self.lock = threading.Lock()
        self.frame = None
        self.failed = False      # initial open failure
        self.stop_flag = False
        self.reopens = 0
        self.last_good = time.time()

    def _open(self):
        cap = cv2.VideoCapture(int(self.args.camera or self.cfg["camera_index"]), cv2.CAP_V4L2)
        # Negotiate a real capture mode BEFORE sizing: forcing the wrong
        # fourcc/size pair yields garbled green frames (e.g. YUYV requested
        # at a size the camera only supports in MJPG).
        fourcc = str(self.cfg.get("camera_fourcc") or "").strip().upper()
        if fourcc:
            cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*fourcc))
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, int(self.cfg["frame_width"]))
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, int(self.cfg["frame_height"]))
        fps = int(self.cfg.get("camera_fps") or 0)
        if fps:
            cap.set(cv2.CAP_PROP_FPS, fps)
        return cap

    @staticmethod
    def intact(frame):
        """True unless the frame shows the truncation signature: a large
        perfectly flat band (sensor noise keeps real rows slightly varied)."""
        if frame is None or frame.ndim != 3 or frame.std() < 2.0:
            return False
        same = (frame[:, 1:] == frame[:, :-1]).all(axis=2).mean(axis=1)  # per baris
        bad_rows = int((same > 0.9).sum())
        return bad_rows < max(4, int(0.05 * frame.shape[0]))

    def latest(self):
        with self.lock:
            return None if self.frame is None else self.frame.copy()

    def run(self):
        cap = self._open()
        if not cap.isOpened():
            vlog("ERROR: cannot open camera (capture thread)")
            self.failed = True
            return
        vlog("capture thread started")
        backoff = self.REOPEN_AFTER
        while not self.stop_flag:
            ok, f = cap.read()
            if ok and self.intact(f):
                with self.lock:
                    self.frame = f
                self.last_good = time.time()
                backoff = self.REOPEN_AFTER
            elif time.time() - self.last_good > backoff:
                vlog(f"no intact frame for {backoff:.0f}s; reopening camera")
                cap.release()
                time.sleep(0.5)
                cap = self._open()
                self.reopens += 1
                self.last_good = time.time()
                backoff = min(backoff * 2, 10.0)  # don't thrash a dead device
                if not cap.isOpened():
                    vlog("camera reopen failed; retrying on next cycle")
            else:
                time.sleep(0.001)
        cap.release()


# --------------------------------------------------------------------------
# Sinks and main loop
# --------------------------------------------------------------------------
def load_config(path, overrides):
    with open(path, encoding="utf-8") as f:
        # tolerate full-line `#` comments and trailing `//` comments
        text = "\n".join(
            l.split("//", 1)[0] for l in f if not l.lstrip().startswith("#"))
    cfg = json.loads(text)
    cfg.update({k: v for k, v in overrides.items() if v is not None})
    return cfg


def open_clip(cfg, args):
    path = args.clip or cfg.get("clip_path")
    cap = cv2.VideoCapture(path)
    if not cap.isOpened():
        vlog(f"ERROR: cannot open clip {path}")
        return None
    vlog(f"source: clip {path}")
    return cap


def main():
    ap = argparse.ArgumentParser(description="TrashTalk vision service")
    ap.add_argument("--config", default=CONFIG_PATH)
    ap.add_argument("--clip", help="recorded clip instead of camera")
    ap.add_argument("--camera", help="camera index")
    ap.add_argument("--calibrate", action="store_true",
                    help="HSV/ROI tuning view (P2-R12)")
    ap.add_argument("--emit-console", action="store_true",
                    help="print `object 0/1` on level changes (console bridge, "
                         "manual test adapter; demo path is --shm)")
    ap.add_argument("--shm", action="store_true",
                    help="publish the debounced level + per-frame heartbeat to "
                         "/dev/shm/trashtalk_v1 (Phase 3 demo path)")
    ap.add_argument("--no-preview", action="store_true",
                    help="disable desktop preview window")
    ap.add_argument("--no-http", action="store_true",
                    help="disable MJPEG browser preview")
    ap.add_argument("--http-port", help="MJPEG port (default 8081)")
    ap.add_argument("--width", help="frame width override")
    ap.add_argument("--height", help="frame height override")
    args = ap.parse_args()

    overrides = {
        "clip_path": args.clip,
        "show_preview": False if args.no_preview else None,
        "preview_http": False if args.no_http else None,
        "preview_http_port": int(args.http_port) if args.http_port else None,
        "frame_width": int(args.width) if args.width else None,
        "frame_height": int(args.height) if args.height else None,
    }
    cfg = load_config(args.config, overrides)
    detector = Detector(cfg)

    clip_mode = bool(args.clip or cfg.get("clip_path"))
    cap = cam = None
    if clip_mode:
        cap = open_clip(cfg, args)
        if cap is None:
            return 1  # P2-R09: log and exit cleanly

        def get_frame():
            ok, f = cap.read()
            return f if ok else None
    else:
        cam = CameraCapture(cfg, args)
        cam.start()
        deadline = time.time() + 5
        while cam.latest() is None and not cam.failed and time.time() < deadline:
            time.sleep(0.05)
        if cam.latest() is None:
            vlog("ERROR: camera produced no usable frame within 5 s")
            return 1

        def get_frame():
            return cam.latest()  # never waits on a stale frame

    http = None
    if cfg.get("preview_http") and not args.no_http:
        http = PreviewHTTP(detector, int(cfg["preview_http_port"]))
        http.start()

    show = bool(cfg.get("show_preview")) and not args.no_preview and gui_available()

    # P2-R15: processing size may be decoupled from capture size; the contour
    # area threshold scales with the buffer so tuning stays valid.
    fw, fh = int(cfg["frame_width"]), int(cfg["frame_height"])
    pw = int(cfg.get("process_width") or 0) or fw
    ph = int(cfg.get("process_height") or 0) or fh
    detector.area_scale = (pw * ph) / float(fw * fh)
    if pw != fw or ph != fh:
        vlog(f"processing at {pw}x{ph} (area scale {detector.area_scale:.2f})")

    if args.calibrate:
        run_calibration(cfg, args, get_frame)
        if cap:
            cap.release()
        return 0

    delay = int(1000 / max(1, int(cfg["target_fps"])))
    prev_level = None
    fps = 0.0
    last_t = time.time()

    # Milestone A sink: attach when the C++ owner has created the block; until
    # then keep detecting (a late C++ start never blocks the camera loop).
    shm = None
    shm_next_try = 0.0
    vision_hb = 0
    if args.shm:
        vlog("waiting for C++ shm owner ...")

    vlog(f"running (detect_frames={cfg['detect_frames']}, "
          f"clear_frames={cfg['clear_frames']}); 'q' quits")

    try:
        while True:
            if args.shm and shm is None and time.time() >= shm_next_try:
                try:
                    shm = ShmClient()
                    vlog(f"shared memory attached (session {shm.session:#x})")
                except ShmError as e:
                    vlog(f"shm attach failed: {e}; retrying")
                    shm_next_try = time.time() + 2.0

            frame = get_frame()
            if frame is None:
                if clip_mode:
                    vlog("clip ended")
                    break
                time.sleep(0.01)  # transient; capture thread recovers
                now = time.time()
                dt, last_t = now - last_t, now
                continue
            frame = cv2.resize(frame, (fw, fh))
            proc = frame if (pw == fw and ph == fh) else cv2.resize(frame, (pw, ph))
            mask, bbox, roi_y0 = detector.raw_detect(proc)
            raw = bbox is not None
            detector.update_level(raw)
            annotated = detector.annotate(proc, mask, bbox, roi_y0, fps)

            if http:
                http.publish(frame, mask, annotated, raw)

            if detector.object_present != prev_level:
                prev_level = detector.object_present
                vlog(f"object_present -> {int(prev_level)} (raw={raw}, "
              f"+{detector.positives}, -{detector.negatives})")
                if args.emit_console or cfg.get("emit_console"):
                    print(f"object {int(prev_level)}", flush=True)

            if shm is not None:
                # One locked transaction per processed frame: debounced level
                # + heartbeat (the FSM guards staleness, not the level alone).
                vision_hb = (vision_hb + 1) & 0xFFFFFFFF
                shm.write_fields({OFF_VISION_HEARTBEAT: vision_hb,
                                  OFF_OBJECT_PRESENT: int(detector.object_present)})

            if show:
                cv2.imshow("TrashTalk vision", annotated)
                if cv2.waitKey(delay) & 0xFF == ord("q"):
                    break
            else:
                now = time.time()
                dt, last_t = now - last_t, now
                fps = 0.9 * fps + 0.1 * (1.0 / dt) if dt > 0 else fps
                if not math.isfinite(fps):
                    fps = 0.0
                time.sleep(max(0.0, 1.0 / int(cfg["target_fps"]) - dt))
                continue  # fps handled above when no window pump

            now = time.time()
            dt, last_t = now - last_t, now
            fps = 0.9 * fps + 0.1 * (1.0 / dt) if dt > 0 else fps
            if not math.isfinite(fps):
                fps = 0.0
    except KeyboardInterrupt:
        pass
    finally:
        if cam:
            cam.stop_flag = True
        if cap:
            cap.release()
        if shm is not None:  # leave a clean level behind; staleness also covers this
            try:
                shm.write_fields({OFF_OBJECT_PRESENT: 0})
            except (OSError, ShmError):
                pass
        try:
            cv2.destroyAllWindows()
        except cv2.error:
            pass
    return 0


# --------------------------------------------------------------------------
# Calibration mode (P2-R12): live HSV mask + trackbars, 's' saves to config.
# --------------------------------------------------------------------------
def run_calibration(cfg, args, get_frame):
    if not gui_available():
        vlog("calibration needs a desktop OpenCV build; "
              "tune config/vision_settings.json manually instead")
        return
    vlog("calibration: tune trackbars, 's' save, 'q' quit")
    win = "calibrate (HSV mask)"
    cv2.namedWindow(win, cv2.WINDOW_NORMAL)
    lo, hi = cfg["hsv_lower"], cfg["hsv_upper"]

    def tb(name, val, maxi):
        cv2.createTrackbar(name, win, int(val), maxi, lambda v: None)

    for name, val in (("L_h", lo[0]), ("L_s", lo[1]), ("L_v", lo[2]),
                      ("U_h", hi[0]), ("U_s", hi[1]), ("U_v", hi[2])):
        tb(name, val, 180 if name.endswith("_h") else 255)
    roi_bar = "roi_y%"
    tb(roi_bar, int(float(cfg["roi_y_start_ratio"]) * 100), 90)

    while True:
        frame = get_frame()
        if frame is None:
            break
        frame = cv2.resize(frame, (int(cfg["frame_width"]),
                                   int(cfg["frame_height"])))
        cfg["hsv_lower"] = [cv2.getTrackbarPos(n, win) for n in
                            ("L_h", "L_s", "L_v")]
        cfg["hsv_upper"] = [cv2.getTrackbarPos(n, win) for n in
                            ("U_h", "U_s", "U_v")]
        cfg["roi_y_start_ratio"] = cv2.getTrackbarPos(roi_bar, win) / 100.0
        det = Detector(cfg)
        mask, bbox, y0 = det.raw_detect(frame)
        annotated = det.annotate(frame, mask, bbox, y0, 0.0)
        cv2.imshow(win, annotated)
        key = cv2.waitKey(30) & 0xFF
        if key == ord("s"):
            out = dict(cfg)
            out["hsv_lower"], out["hsv_upper"] = cfg["hsv_lower"], cfg["hsv_upper"]
            with open(args.config, "w", encoding="utf-8") as f:
                json.dump(out, f, indent=2)
            vlog(f"calibration saved to {args.config}")
        elif key == ord("q"):
            break
    cv2.destroyAllWindows()


if __name__ == "__main__":
    raise SystemExit(main())
