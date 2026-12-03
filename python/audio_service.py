#!/usr/bin/env python3
"""TrashTalk Phase 3B — audio playback service over shared memory.

Plays the clip the C++ FSM requested through /dev/shm/trashtalk_v1:
    C++  -> audio_request_id (new id) + clip_id (from config/clips.csv)
    here -> audio_status (1 playing, then 2 done / 3 error / 4 canceled)
            audio_completed_id = the handled request id, written atomically
                                 with the status in one LOCK_EX transaction

Producer/consumer rules (PRD Phase 3 §5):
  - a request id is processed once (baseline = the id shared at startup, so a
    worker that starts late never replays an old command, P3-R07)
  - audio_cancel_id == active request -> stop playback, publish canceled
  - unknown clip_id / missing file -> request answered with error status
  - a C++ restart (new session nonce) re-baselines without replaying
  - this worker never writes C++- or vision-owned fields (P3-R04)

Backends: `aplay` (ALSA WAV, default for the Pi) or `mock` (sleeps
duration_ms — speaker-free tests and CI). The service only plays WAV.
Use `--device` to target the USB speaker's ALSA device instead of the
system default (e.g. `--device plughw:1,0`).

Examples:
  python3 python/audio_service.py                     # aplay (or mock fallback)
  python3 python/audio_service.py --backend mock      # deterministic, no audio
  python3 python/audio_service.py --backend aplay --clip-dir assets/clips
  python3 python/audio_service.py --device plughw:1,0 # USB speaker on the Pi
"""

import argparse
import csv
import os
import shutil
import subprocess
import sys
import threading
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from ipc import (AUDIO_STATUS, OFF_AUDIO_CANCEL_ID, OFF_AUDIO_COMPLETED_ID,
                 OFF_AUDIO_REQUEST_ID, OFF_AUDIO_STATUS, OFF_CLIP_ID,
                 OFF_SESSION_NONCE, ShmClient, ShmError)

DEFAULT_MANIFEST = "config/clips.csv"
DEFAULT_CLIP_DIR = "assets/clips"


def alog(msg):
    print(f"[AUDIO] {msg}", file=sys.stderr, flush=True)


def fatal(msg):
    print(f"[AUDIO] FATAL: {msg}", file=sys.stderr, flush=True)
    raise SystemExit(1)


def load_manifest(path):
    """config/clips.csv -> {id: (file, duration_ms)}; abort on any malformed
    row (P3-R13: fail fast, never half-start)."""
    if not os.path.isfile(path):
        fatal(f"missing clip manifest {path}")
    manifest = {}
    with open(path, newline="", encoding="utf-8") as f:
        rows = list(csv.reader(f))
    # Drop blank lines and '#' comments; the first surviving row is the header.
    rows = [r for r in rows if r and any(c.strip() for c in r)
            and not r[0].lstrip().startswith("#")]
    if not rows or [c.strip().lower() for c in rows[0][:3]] != ["id", "file", "duration_ms"]:
        fatal(f"{path}: expected header 'id,file,duration_ms'")
    for lineno, row in enumerate(rows[1:], start=2):
        if len(row) != 3:
            fatal(f"{path}:{lineno}: expected 3 columns")
        try:
            cid = int(row[0].strip())
            dur = int(row[2].strip())
        except ValueError:
            fatal(f"{path}:{lineno}: id/duration must be integers")
        fname = row[1].strip()
        if cid <= 0 or dur <= 0 or not fname:
            fatal(f"{path}:{lineno}: invalid values")
        if cid in manifest:
            fatal(f"{path}:{lineno}: duplicate id {cid}")
        manifest[cid] = (fname, dur)
    if not manifest:
        fatal(f"{path}: no clip rows")
    return manifest


def check_clip_files(manifest, clip_dir):
    """aplay needs the files; mock backend may run without them (tests/CI)."""
    missing = [f for f, _ in manifest.values()
               if not os.path.isfile(os.path.join(clip_dir, f))]
    if missing:
        fatal("missing clip file(s) in " + clip_dir + ": " + ", ".join(missing))


class Playback(threading.Thread):
    """One request: run the backend, then publish completed_id + status in a
    single transaction. Cancel is a cooperative event."""

    def __init__(self, request_id, clip_id, duration_ms, path, backend, device,
                 shm, session):
        super().__init__(daemon=True)
        self.request_id = request_id
        self.clip_id = clip_id
        self.duration_ms = duration_ms
        self.path = path
        self.backend = backend
        self.device = device
        self.shm = shm
        self.session = session
        self.cancel = threading.Event()

    def _finish(self, status):
        # Atomic completed_id + status write; skipped if the C++ owner
        # restarted meanwhile (stale completion must not corrupt a new session).
        try:
            if self.shm.read_field(OFF_SESSION_NONCE) == self.session:
                self.shm.write_fields({OFF_AUDIO_COMPLETED_ID: self.request_id,
                                       OFF_AUDIO_STATUS: status})
        except (OSError, ShmError):
            pass

    def _mock_sleep(self, seconds):
        end = time.time() + seconds
        while not self.cancel.is_set() and time.time() < end:
            time.sleep(min(0.05, max(0.0, end - time.time())))

    def run(self):
        if self.backend == "mock":
            self._mock_sleep(self.duration_ms / 1000.0)
            self._finish(4 if self.cancel.is_set() else 2)  # canceled / done
            return
        try:
            cmd = ["aplay", "-q"]
            if self.device:
                cmd += ["-D", self.device]
            cmd.append(self.path)
            proc = subprocess.Popen(cmd,
                                    stdout=subprocess.DEVNULL,
                                    stderr=subprocess.DEVNULL)
        except OSError as e:
            alog(f"request {self.request_id}: aplay failed to start: {e}")
            self._finish(3)  # error
            return
        while proc.poll() is None:
            if self.cancel.is_set():
                proc.terminate()
                try:
                    proc.wait(timeout=2)
                except subprocess.TimeoutExpired:
                    proc.kill()
                self._finish(4)  # canceled
                return
            time.sleep(0.02)
        self._finish(2 if proc.returncode == 0 else 3)  # done / error


def attach_with_retry(poll_s=1.0):
    """Attach when the C++ owner exists; a late/missing C++ never crashes us."""
    while True:
        try:
            return ShmClient()
        except ShmError as e:
            alog(f"waiting for C++ shm owner: {e}")
            time.sleep(poll_s)


def main():
    ap = argparse.ArgumentParser(description="TrashTalk audio service (Phase 3B)")
    ap.add_argument("--manifest", default=DEFAULT_MANIFEST)
    ap.add_argument("--clip-dir", default=DEFAULT_CLIP_DIR)
    ap.add_argument("--backend", choices=["auto", "aplay", "mock"], default="auto")
    ap.add_argument("--device", default=None,
                    help="ALSA device for aplay (e.g. plughw:1,0); default system output")
    ap.add_argument("--poll-ms", type=int, default=25,
                    help="shm polling cadence, 20-50 ms (P3-R02)")
    args = ap.parse_args()

    manifest = load_manifest(args.manifest)
    backend = args.backend
    if backend == "auto":
        backend = "aplay" if shutil.which("aplay") else "mock"
        alog(f"auto backend -> {backend}" +
             ("" if backend == "aplay" else " (aplay not installed)"))
    if backend == "aplay":
        check_clip_files(manifest, args.clip_dir)  # fail fast (P3-R13)
    alog(f"manifest: {len(manifest)} clip(s), backend={backend}" +
         (f", device={args.device}" if args.device else ""))
    for cid, (fname, dur) in sorted(manifest.items()):
        alog(f"  clip {cid}: {fname} ({dur} ms)")

    shm = attach_with_retry()
    session = shm.session
    # Baseline = whatever the owner currently shares: a late start must not
    # replay an old command (P3-R07).
    last_handled = shm.read_field(OFF_AUDIO_REQUEST_ID)
    alog(f"attached (session {session:#x}), baseline request id={last_handled}")

    active = None  # (request_id, Playback)

    try:
        while True:
            fields = shm.read_all()
            if fields[OFF_SESSION_NONCE // 4] != session:
                session = fields[OFF_SESSION_NONCE // 4]
                last_handled = fields[OFF_AUDIO_REQUEST_ID // 4]
                active = None  # old owner's playback is abandoned
                alog(f"C++ owner restarted (session {session:#x}); "
                     f"re-baselined at request id={last_handled}")
                continue

            request_id = fields[OFF_AUDIO_REQUEST_ID // 4]
            cancel_id = fields[OFF_AUDIO_CANCEL_ID // 4]
            clip_id = fields[OFF_CLIP_ID // 4]

            if active and cancel_id == active[0]:
                alog(f"cancel request={cancel_id}")
                active[1].cancel.set()  # Playback publishes canceled itself
                active = None
                continue

            if request_id != 0 and request_id > last_handled:
                last_handled = request_id
                if active:  # newest request wins; supersede the older one
                    alog(f"request {request_id} supersedes {active[0]}")
                    active[1].cancel.set()
                    active = None
                if clip_id not in manifest:
                    alog(f"request {request_id}: unknown clip_id {clip_id} -> error")
                    shm.write_fields({OFF_AUDIO_COMPLETED_ID: request_id,
                                      OFF_AUDIO_STATUS: 3})
                    continue
                fname, dur = manifest[clip_id]
                path = os.path.join(args.clip_dir, fname)
                if backend == "aplay" and not os.path.isfile(path):
                    alog(f"request {request_id}: missing file {path} -> error")
                    shm.write_fields({OFF_AUDIO_COMPLETED_ID: request_id,
                                      OFF_AUDIO_STATUS: 3})
                    continue
                alog(f"request {request_id}: playing clip {clip_id} "
                     f"({fname}, {dur} ms)")
                shm.write_fields({OFF_AUDIO_STATUS: 1})
                thread = Playback(request_id, clip_id, dur, path, backend,
                                  args.device, shm, session)
                thread.start()
                active = (request_id, thread)

            time.sleep(max(0.02, min(0.05, args.poll_ms / 1000.0)))
    except KeyboardInterrupt:
        pass
    finally:
        if active:
            active[1].cancel.set()  # stop playback on shutdown
        shm.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
