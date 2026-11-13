#pragma once
// C++17 FSM owner for Phase 1: IDLE <-> TELEOP, IDLE -> MOCKING -> COOLDOWN.
// Nonblocking: update() processes queued inputs and timers and returns quickly.
// Clock is injectable so tests can fast-forward cooldown/timeout without sleeping.
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <mutex>
#include <string>
#include <vector>

#include "event.hpp"
#include "hardware_iface.hpp"

namespace trashtalk {

enum class RobotState : std::uint8_t { kIdle, kTeleop, kMocking, kCooldown };

const char* StateName(RobotState s);

struct ControllerConfig {
    std::chrono::seconds cooldown{5};      // MOCKING -> COOLDOWN -> IDLE
    std::chrono::seconds tts_timeout{12};  // missing TTS callback must not trap the FSM
    int obstacle_threshold_cm{15};         // simulated front ultrasonic threshold
};

class RobotController {
public:
    using TimePoint = std::chrono::steady_clock::time_point;

    explicit RobotController(
        HardwareIface& hw,
        ControllerConfig cfg = {},
        std::function<TimePoint()> clock = nullptr);

    void Post(Event e);  // queue an input event; processed on next Update()
    void Update();       // poll: queues, speech timeout, cooldown, patrol resume

    RobotState state() const;
    bool object_armed() const { return object_armed_; }        // latch: false after trigger
    std::uint32_t active_request_id() const;
    std::string Status() const;

    // Phase 3: set once at startup. Called exactly once when MOCKING starts;
    // returns the per-clip playback timeout (duration_ms + 3 s). Without a
    // hook the fixed cfg.tts_timeout applies (Phase 1 console behavior).
    void SetMockStartHook(std::function<std::chrono::milliseconds()> hook);
    // Monotonic request id from the same session counter (manual `say`);
    // ids are never reused within a session (P3-R03).
    std::uint32_t NextRequestId();

private:
    void TransitionTo(RobotState next);
    void HandleEvent(const Event& e);
    void FinishSpeech();  // lid closed + face neutral + cooldown start
    bool DistanceClear() const;         // valid reading beyond threshold
    bool ForwardAllowed() const;        // TELEOP forward gating incl. invalid sensor

    mutable std::mutex mtx_;  // guards events_ and state_ (HTTP thread posts events)
    HardwareIface& hw_;
    ControllerConfig cfg_;
    std::function<TimePoint()> now_;
    std::function<std::chrono::milliseconds()> mock_start_;  // per-clip timeout hook

    std::vector<Event> events_;
    RobotState state_{RobotState::kIdle};

    bool object_armed_{true};               // latched trigger, re-armed on absence
    std::uint32_t request_counter_{0};      // monotonic, never reset in a session
    std::uint32_t speech_request_id_{0};    // active request; 0 = none
    TimePoint speech_deadline_{};
    TimePoint cooldown_start_{};
    int last_distance_cm_{-1};              // -1 = no valid reading yet
    bool avoiding_{false};                  // clear reading resumes patrol
};

}  // namespace trashtalk
