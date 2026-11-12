#!/usr/bin/env python3
"""Generate synthetic recorded clips for Phase 2 detector tests (P2-T01..T05).

Deterministic stand-ins for recorded floor footage on a dev machine without a
camera: gray floor, colored demo target (HSV 25-45 hue) in the lower-half ROI.

Usage: .env/bin/python tools/make_test_clips.py
"""

import os

import cv2
import numpy as np

W, H, FPS = 640, 480, 30
OUT = os.path.join(os.path.dirname(__file__), "..", "tests", "vision_data")

# Orange/yellow demo target in BGR (matches config HSV 25-45 / 90-255 / 90-255)
hsv = np.uint8([[[35, 220, 220]]])
TARGET_BGR = cv2.cvtColor(hsv, cv2.COLOR_HSV2BGR)[0, 0].tolist()


def floor_frame(t, rng):
    """Slightly noisy gray floor with a darker far edge."""
    base = np.full((H, W, 3), 70, np.uint8)
    base[: H // 3] = 45
    noise = rng.integers(-6, 7, (H, W, 1), dtype=np.int16)
    return np.clip(base.astype(np.int16) + noise, 0, 255).astype(np.uint8)


def draw_target(frame, x, y, w=140, h=90):
    frame[y: y + h, x: x + w] = TARGET_BGR
    return frame


def write(path, frames):
    vw = cv2.VideoWriter(path, cv2.VideoWriter_fourcc(*"mp4v"), FPS, (W, H))
    assert vw.isOpened(), f"VideoWriter failed for {path}"
    for f in frames:
        vw.write(f)
    vw.release()
    print(f"wrote {path} ({len(frames)} frames)")


def main():
    os.makedirs(OUT, exist_ok=True)
    rng = np.random.default_rng(42)

    # P2-T01: empty floor, 4 s -> level must stay 0.
    write(os.path.join(OUT, "empty_floor.mp4"),
          [floor_frame(t, rng) for t in range(120)])

    # P2-T02: target enters lower ROI at frame 40 and stays, 6 s.
    frames = []
    for t in range(180):
        f = floor_frame(t, rng)
        if 40 <= t:
            f = draw_target(f, 240 + (t - 40), 300)  # slow drift right
        frames.append(f)
    write(os.path.join(OUT, "target_floor.mp4"), frames)

    # P2-T05: target visible, covered for 2 frames, visible again, 4 s.
    frames = []
    for t in range(120):
        f = floor_frame(t, rng)
        if 20 <= t:
            f = draw_target(f, 250, 300)
        if 60 <= t < 62:  # brief occlusion must not drop the level
            f = floor_frame(t, rng)
        frames.append(f)
    write(os.path.join(OUT, "target_occlusion.mp4"), frames)

    # P2-T06: target present then removed for >= 5 frames, 6 s.
    frames = []
    for t in range(180):
        f = floor_frame(t, rng)
        if t < 90:
            f = draw_target(f, 250, 300)
        frames.append(f)
    write(os.path.join(OUT, "target_removal.mp4"), frames)

    # P2-T08: target persists > tts timeout (12 s) + cooldown (5 s) so the FSM
    # returns to IDLE while the level is still 1 — must NOT re-trigger.
    frames = []
    for t in range(720):  # 24 s at 30 fps
        f = floor_frame(t, rng)
        if 40 <= t:
            f = draw_target(f, 250, 300)
        frames.append(f)
    write(os.path.join(OUT, "target_persistent.mp4"), frames)


if __name__ == "__main__":
    main()
