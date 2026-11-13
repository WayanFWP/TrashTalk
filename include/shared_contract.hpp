#pragma once
// Phase 3 binary contract v1 for /dev/shm/trashtalk_v1 (PRD Phase 3 §4).
//
// 512 bytes: 16 unsigned 32-bit little-endian fields + 448 reserved bytes.
// Offsets below are BYTE offsets from the start of the mapped region.
// Every read/write is a short flock-protected copy of the 64-byte head —
// the lock is never held across decoding, aplay, sleeping or terminal I/O.
//
// Field ownership (P3-R04), one logical writer per field:
//   C++:    cpp_heartbeat, controller_connected, robot_state,
//           audio_request_id, audio_cancel_id, face_mode, lid_mode, clip_id
//   Vision: vision_heartbeat, object_present
//   Audio:  audio_completed_id, audio_status
// C++ also initializes magic/version/session_nonce and zeroes the block.
#include <cstddef>
#include <cstdint>

namespace trashtalk {

constexpr const char* kShmPath = "/dev/shm/trashtalk_v1";
constexpr std::uint32_t kShmMagic = 0x4B4C5454u;  // "TTLK"
constexpr std::uint32_t kShmVersion = 1;
constexpr std::size_t kShmSize = 512;  // bytes

// Byte offsets of the 16 uint32 fields.
namespace shm_off {
constexpr std::size_t kMagic = 0;
constexpr std::size_t kVersion = 4;
constexpr std::size_t kCppHeartbeat = 8;
constexpr std::size_t kVisionHeartbeat = 12;
constexpr std::size_t kObjectPresent = 16;
constexpr std::size_t kControllerConnected = 20;
constexpr std::size_t kRobotState = 24;
constexpr std::size_t kAudioRequestId = 28;
constexpr std::size_t kAudioCompletedId = 32;
constexpr std::size_t kAudioStatus = 36;
constexpr std::size_t kAudioCancelId = 40;
constexpr std::size_t kFaceMode = 44;
constexpr std::size_t kLidMode = 48;
constexpr std::size_t kSessionNonce = 52;  // reserved_0: fresh value per C++ session
constexpr std::size_t kClipId = 56;
constexpr std::size_t kReserved1 = 60;
}  // namespace shm_off

// Enum wire values (kept identical to the Python side in python/ipc.py).
enum class ShmRobotState : std::uint32_t {
    kIdle = 0, kTeleop = 1, kMocking = 2, kCooldown = 3,
};
enum class ShmFace : std::uint32_t { kNeutral = 0, kAngry = 1, kTalking = 2 };
enum class ShmLid : std::uint32_t { kClosed = 0, kOpen = 1 };
enum class ShmAudioStatus : std::uint32_t {
    kIdle = 0, kPlaying = 1, kDone = 2, kError = 3, kCanceled = 4,
};

}  // namespace trashtalk
