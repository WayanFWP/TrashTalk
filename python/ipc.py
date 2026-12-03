#!/usr/bin/env python3
"""TrashTalk Phase 3 — shared-memory client (PRD Phase 3 §4).

Python side of the /dev/shm/trashtalk_v1 contract: C++ owns and initializes
the 512-byte block; Python services attach, validate magic/version and use
short flock-protected copies (never holding the lock across blocking work).

Field ownership — one logical writer per field (P3-R04):
    C++     : cpp_heartbeat, controller_connected, robot_state,
              audio_request_id, audio_cancel_id, reserved_face, lid_mode, clip_id
    vision  : vision_heartbeat, object_present
    audio   : audio_completed_id, audio_status
"""

import fcntl
import mmap
import os
import struct

SHM_PATH = "/dev/shm/trashtalk_v1"
SHM_SIZE = 512
MAGIC = 0x4B4C5454  # "TTLK"
VERSION = 1

# uint32 byte offsets of the 16 contract fields.
OFF_MAGIC = 0
OFF_VERSION = 4
OFF_CPP_HEARTBEAT = 8
OFF_VISION_HEARTBEAT = 12
OFF_OBJECT_PRESENT = 16
OFF_CONTROLLER_CONNECTED = 20
OFF_ROBOT_STATE = 24
OFF_AUDIO_REQUEST_ID = 28
OFF_AUDIO_COMPLETED_ID = 32
OFF_AUDIO_STATUS = 36
OFF_AUDIO_CANCEL_ID = 40
OFF_RESERVED_FACE = 44  # legacy face_mode, always 0 (face output removed)
OFF_LID_MODE = 48
OFF_SESSION_NONCE = 52  # reserved_0: fresh value per C++ session
OFF_CLIP_ID = 56
OFF_RESERVED1 = 60

ROBOT_STATES = {0: "IDLE", 1: "TELEOP", 2: "MOCKING", 3: "COOLDOWN"}
AUDIO_STATUS = {0: "idle", 1: "playing", 2: "done", 3: "error", 4: "canceled"}


class ShmError(RuntimeError):
    """Attach/validation failure (missing block, protocol mismatch, ...)."""


class ShmClient:
    """Attach-only client for an existing C++-owned block."""

    def __init__(self, path=SHM_PATH):
        self.path = path
        try:
            self.fd = os.open(path, os.O_RDWR)
        except OSError as e:
            raise ShmError(f"{path}: {e}") from e
        try:
            if os.fstat(self.fd).st_size != SHM_SIZE:
                raise ShmError(f"{path}: unexpected size {os.fstat(self.fd).st_size}")
            self.map = mmap.mmap(self.fd, SHM_SIZE)
            head = self.read_all()
            if head[OFF_MAGIC // 4] != MAGIC or head[OFF_VERSION // 4] != VERSION:
                raise ShmError(
                    f"{path}: protocol mismatch "
                    f"(magic=0x{head[OFF_MAGIC // 4]:X} "
                    f"version={head[OFF_VERSION // 4]}, expected "
                    f"0x{MAGIC:X}/{VERSION})")
            self.session = head[OFF_SESSION_NONCE // 4]
        except ShmError:
            self.close()
            raise
        except (OSError, ValueError) as e:
            self.close()
            raise ShmError(f"{path}: {e}") from e

    def close(self):
        try:
            if getattr(self, "map", None) is not None:
                self.map.close()
        except (BufferError, ValueError):
            pass
        try:
            if getattr(self, "fd", -1) >= 0:
                os.close(self.fd)
        except OSError:
            pass
        self.map = None
        self.fd = -1

    def read_all(self):
        """One 16-uint32 snapshot under LOCK_SH (P3-R05)."""
        fcntl.flock(self.fd, fcntl.LOCK_SH)
        try:
            return list(struct.unpack_from("<16I", self.map, 0))
        finally:
            fcntl.flock(self.fd, fcntl.LOCK_UN)

    def read_field(self, off):
        return self.read_all()[off // 4]

    def write_fields(self, updates):
        """Write {offset: value} in ONE LOCK_EX transaction (P3-R05)."""
        fcntl.flock(self.fd, fcntl.LOCK_EX)
        try:
            for off, val in updates.items():
                struct.pack_into("<I", self.map, off, val & 0xFFFFFFFF)
        finally:
            fcntl.flock(self.fd, fcntl.LOCK_UN)

    def session_changed(self):
        """True when the C++ owner restarted (fresh nonce) and this worker
        must re-baseline instead of replaying old commands (P3-R07)."""
        return self.read_field(OFF_SESSION_NONCE) != self.session
