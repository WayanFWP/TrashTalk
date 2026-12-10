#pragma once
// Phase 3 IPC: /dev/shm/trashtalk_v1 (PRD Phase 3 §4).
//
// SharedBus is the raw flock-protected block (C++ owner creates it, Python
// attaches). ShmBridge is the single-threaded glue that converts shm levels
// into FSM events and FSM outputs into shm fields. All priority rules stay
// inside RobotController; the bridge never decides robot behavior.
//
// The manifest (config/clips.csv) is ordinary config both sides read
// directly; no pointers and no variable-length text go through shm.
#include <chrono>
#include <cstdint>
#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "hardware_iface.hpp"
#include "robot_controller.hpp"
#include "shared_contract.hpp"
#include "shuffle_bag.hpp"

namespace trashtalk {

struct ShmSnapshot {
    std::uint32_t f[16]{};
    std::uint32_t at(std::size_t byte_offset) const { return f[byte_offset / 4]; }
};

// Raw mmap+flock client. C++ is the lifecycle owner (Create initializes
// magic/version/session nonce and zeroes the block); Attach validates an
// existing block without touching its fields.
class SharedBus {
public:
    static std::unique_ptr<SharedBus> Create(const std::string& path, std::string& err);
    static std::unique_ptr<SharedBus> Attach(const std::string& path, std::string& err);
    ~SharedBus();
    SharedBus(SharedBus&&) noexcept;
    SharedBus& operator=(SharedBus&&) noexcept;
    SharedBus(const SharedBus&) = delete;
    SharedBus& operator=(const SharedBus&) = delete;

    bool valid() const { return fd_ >= 0 && map_ != nullptr; }
    const std::string& path() const { return path_; }
    std::uint32_t session_nonce() const { return nonce_; }

    ShmSnapshot Read() const;  // flock(LOCK_SH), copy 64 B head, unlock
    // One LOCK_EX transaction; non-C++ fields are read-modify-write preserved.
    void WriteCpp(std::uint32_t cpp_heartbeat, RobotState state,
                  std::uint32_t audio_request_id, std::uint32_t audio_cancel_id,
                  std::uint32_t clip_id, LidMode lid) const;

private:
    SharedBus() = default;
    int fd_ = -1;
    void* map_ = nullptr;
    std::string path_;
    std::uint32_t nonce_ = 0;
};

struct ClipInfo {
    std::string file;
    int duration_ms = 0;
};
using ClipManifest = std::map<std::uint32_t, ClipInfo>;

// config/clips.csv ("id,file,duration_ms"); on failure returns an empty
// manifest and sets err (C++ keeps running with mocking effectively mute).
ClipManifest LoadClipManifest(const std::string& path, std::string& err);

struct BridgeConfig {
    std::chrono::milliseconds vision_stale{2000};             // heartbeat silence
    std::chrono::milliseconds default_speech_timeout{12000};  // empty manifest
    std::chrono::milliseconds lid_toggle{300};                // manual say animation
    MouthConfig mouth{};                                      // manual say mouth mimic
};

// Glue between the FSM and the shm block. Runs on the main loop only.
class ShmBridge {
public:
    ShmBridge(RobotController& robot, HardwareIface& hw, SharedBus& bus,
              ShuffleBag& bag, ClipManifest clips, BridgeConfig cfg = {});

    // Wire RobotController's mock-start hook to OnMockStart (per-clip timeout).
    void AttachMockStartHook();

    // One main-loop tick: snapshot -> events -> robot.Update() -> write fields.
    void Tick();

    // Manual `say <id>` / `say recorded` (TELEOP only): plays a clip without
    // entering MOCKING. Explicit ids never consume the bag; `say recorded`
    // draws from the bag and returns the clip if canceled (PRD Phase 4 §8).
    bool Say(std::uint32_t clip_id, std::string& err);
    bool SayRecorded(std::string& err);

    // RobotController mock-start hook: draw a clip and return its per-clip
    // playback timeout (duration_ms + 3 s, P3-R11). Runs while Update() holds
    // the FSM mutex, so it must not touch shm or call back into the robot.
    std::chrono::milliseconds OnMockStart();

private:
    struct InFlight {
        std::uint32_t request_id;
        std::uint32_t clip_id;
        bool from_bag{false};
    };

    bool StartManualClip(std::uint32_t clip_id, bool from_bag, std::string& err);
    static const char* StatusName(std::uint32_t status);

    RobotController& robot_;
    HardwareIface& hw_;
    SharedBus& bus_;
    ShuffleBag& bag_;
    ClipManifest clips_;
    BridgeConfig cfg_;

    std::uint32_t heartbeat_{0};
    std::optional<InFlight> fsm_in_flight_;
    std::optional<InFlight> manual_in_flight_;
    std::optional<std::uint32_t> pending_clip_;  // drawn by OnMockStart
    std::uint32_t written_request_{0};           // sticky last issued id
    std::uint32_t written_clip_{0};              // sticky clip field
    std::uint32_t cancel_field_{0};              // sticky until the worker acks
    std::uint32_t last_completed_seen_{0};
    std::uint32_t playing_announced_{0};         // FSM request whose PLAYING was forwarded
    bool manual_speaking_{false};                // manual say lid animation
    std::chrono::steady_clock::time_point manual_lid_next_{};
    MouthAnimator manual_mouth_;

    int vision_level_{0};  // last level posted to the FSM
    std::uint32_t last_hb_{0};
    std::chrono::steady_clock::time_point last_hb_change_;
    std::chrono::steady_clock::time_point manual_deadline_;
    bool stale_logged_{false};
};

}  // namespace trashtalk
