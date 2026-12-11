#!/usr/bin/env python3
"""TrashTalk Phase 3 — audio preparation (P3-R14, tests P3-T13/T14).

Converts recorded clips (mp3/mp4/m4a/wav/flac/ogg — anything ffmpeg reads)
into demo-ready WAVs for `aplay`: 16-bit PCM, mono, 44.1 kHz, written to
assets/clips/. Then regenerates config/clips.csv with ffprobe durations:
existing entries are refreshed but keep their id; new files get the next
free id.

Fail-loudly rules: no ffmpeg/ffprobe, an unreadable input, a duplicate
output name, or a conversion error aborts BEFORE any manifest change —
config/clips.csv is only rewritten via an atomic temp-file rename once
every clip has converted successfully.

Loudness: every clip is normalised to -16 LUFS (ffmpeg loudnorm, true peak
-1.5 dB) so quiet recordings are as loud as the rest. --no-normalize skips it.

Skip rule: a clip whose WAV already exists in assets/clips/ and is newer than
its recording is NOT converted again (only its duration is re-read). --force
converts everything again, e.g. to apply normalisation to old clips.

Usage:
  python3 tools/convert_audio.py                    # whole assets/recordings/
  python3 tools/convert_audio.py a.mp3 b.m4a        # explicit files
  python3 tools/convert_audio.py --force            # redo existing clips too
  python3 tools/convert_audio.py --no-normalize     # keep original loudness
"""

import csv
import os
import shutil
import subprocess
import sys
import tempfile

REC_DIR = "assets/recordings"
CLIP_DIR = "assets/clips"
CSV_PATH = "config/clips.csv"
ALLOWED = {".mp3", ".mp4", ".m4a", ".wav", ".flac", ".ogg", ".3gp", ".aac"}


def die(msg, code=1):
    print(f"[CONVERT] ERROR: {msg}", file=sys.stderr)
    raise SystemExit(code)


def ffprobe_duration_ms(path):
    out = subprocess.run(
        ["ffprobe", "-v", "error", "-show_entries", "format=duration",
         "-of", "default=nw=1:nk=1", path],
        capture_output=True, text=True, check=True).stdout.strip()
    return round(float(out) * 1000)


NORMALIZE = "loudnorm=I=-16:TP=-1.5:LRA=11"


def convert(src, wav_dir, normalize=True):
    """Convert one recording to 16-bit PCM mono 44.1 kHz WAV; returns
    (clip_name, duration_ms)."""
    stem = os.path.splitext(os.path.basename(src))[0]
    name = stem + ".wav"
    tmp = os.path.join(wav_dir, name)
    subprocess.run(
        ["ffmpeg", "-y", "-v", "error", "-i", src,
         *(["-af", NORMALIZE] if normalize else []),
         "-ac", "1", "-ar", "44100", "-sample_fmt", "s16", tmp],
        check=True, capture_output=True, text=True)
    if not os.path.isfile(tmp) or os.path.getsize(tmp) == 0:
        raise RuntimeError(f"{src}: produced empty output")
    return name, ffprobe_duration_ms(tmp)


def main():
    for tool in ("ffmpeg", "ffprobe"):
        if shutil.which(tool) is None:
            die(f"{tool} not found — install ffmpeg first (no auto-install "
                "here), config/clips.csv left untouched", code=2)

    os.makedirs(REC_DIR, exist_ok=True)
    os.makedirs(CLIP_DIR, exist_ok=True)

    args = sys.argv[1:]
    force = "--force" in args
    normalize = "--no-normalize" not in args
    sources = [a for a in args if not a.startswith("--")]
    if not sources:
        sources = sorted(os.path.join(REC_DIR, f) for f in os.listdir(REC_DIR)
                         if os.path.splitext(f)[1].lower() in ALLOWED)
    if not sources:
        die(f"no recordings found in {REC_DIR} "
            f"(put mp3/mp4/m4a files there first)")

    # Existing manifest: preserve ids for clips that are regenerated.
    existing = {}  # clip file -> (id, duration_ms)
    if os.path.isfile(CSV_PATH):
        with open(CSV_PATH, newline="", encoding="utf-8") as f:
            for i, row in enumerate(csv.reader(f)):
                if not row or len(row) < 3:
                    continue
                if not any(c.strip() for c in row):
                    continue
                if row[0].lstrip().startswith("#"):
                    continue
                cells = [c.strip() for c in row[:3]]
                if [c.lower() for c in cells] == ["id", "file", "duration_ms"]:
                    continue  # header
                try:
                    existing[cells[1]] = (int(cells[0]), int(cells[2]))
                except ValueError:
                    die(f"{CSV_PATH}:{i + 1}: malformed row, fix it by hand")

    # Convert everything to a temp dir FIRST; nothing is published until all
    # conversions succeed (never a partial manifest, P3-T14).
    results = {}  # clip file -> (source path, duration_ms)
    with tempfile.TemporaryDirectory(prefix="trashtalk_conv_") as tmp_dir:
        for src in sources:
            if not os.path.isfile(src):
                die(f"no such file: {src}")
            name = os.path.splitext(os.path.basename(src))[0] + ".wav"
            if name in results:
                die(f"two recordings map to {name} (duplicate stems); rename one")
            out = os.path.join(CLIP_DIR, name)
            if (not force and os.path.isfile(out) and os.path.getsize(out) > 0
                    and os.path.getmtime(out) >= os.path.getmtime(src)):
                results[name] = (src, ffprobe_duration_ms(out), False)
                print(f"[CONVERT] {name} already converted, skipped")
                continue
            name, dur_ms = convert(src, tmp_dir, normalize)
            results[name] = (src, dur_ms, True)
            print(f"[CONVERT] {src} -> {name} ({dur_ms} ms)")

        # Assemble the new manifest in memory before touching the CSV.
        rows = []
        next_id = 1
        used = set()
        # Keep stable ids for regenerated clips (existing entries refreshed).
        for name in sorted(results):
            if name in existing:
                rows.append((existing[name][0], name, results[name][1]))
                used.add(existing[name][0])
        for name in sorted(results):
            if name not in existing:
                while next_id in used:
                    next_id += 1
                rows.append((next_id, name, results[name][1]))
                used.add(next_id)
        rows.sort()

        # Publish: WAVs first, then the manifest atomically.
        for name, (src, _dur, fresh) in results.items():
            if fresh:
                shutil.copyfile(os.path.join(tmp_dir, name), os.path.join(CLIP_DIR, name))
        # Drop manifest rows whose clip file no longer exists.
        rows = [r for r in rows if os.path.isfile(os.path.join(CLIP_DIR, r[1]))]
        tmp_csv = CSV_PATH + ".tmp"
        with open(tmp_csv, "w", newline="", encoding="utf-8") as f:
            w = csv.writer(f)
            w.writerow(["id", "file", "duration_ms"])
            w.writerows(rows)
        os.replace(tmp_csv, CSV_PATH)

    print(f"[CONVERT] {len(rows)} clip(s) in {CLIP_DIR}; {CSV_PATH} updated")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
