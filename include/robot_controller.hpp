#pragma once
// C++17 FSM owner: IDLE <-> TELEOP, IDLE -> MOCKING -> COOLDOWN.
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
#include "mouth_animator.hpp"

namespace trashtalk {

enum class RobotState : std::uint8_t { kIdle, kTeleop, kMocking, kCooldown };

const char* StateName(RobotState s);

struct ControllerConfig {
    std::chrono::seconds cooldown{5};      // MOCKING -> COOLDOWN -> IDLE
    // >0: keep talking (a new clip after each one) while the trash is still seen;
    // once it is taken, hold the lid OPEN this long, then resume. 0 = speak once.
    std::chrono::seconds take_hold{5};
    std::chrono::seconds tts_timeout{12};  // missing clip callback must not trap the FSM
    int obstacle_threshold_cm{25};         // front ultrasonic stop distance
    int resume_clear_cm{35};               // hysteresis: patrol only above this
    std::chrono::milliseconds avoid_pause{100};     // STOP before a turn
    std::chrono::milliseconds turn_duration{700};   // one 90-degree attempt (600-800)
    int max_turn_attempts{3};                       // then wait for a clear reading
    // Real robot (HardwareIface::TurnReportsDone): the turn ends at a yaw angle,
    // turn_duration is only the mock timing; this is the give-up time instead.
    std::chrono::milliseconds avoid_turn_timeout{5000};
    // After a turn: stop this long so the sonar gives a fresh reading (0 = check at once).
    std::chrono::milliseconds avoid_settle{0};
    // Still blocked after a turn: back up this long, then turn again (0 = never;
    // there is NO rear sensor, keep it short).
    std::chrono::milliseconds avoid_back{0};
    std::chrono::milliseconds lid_toggle{300};      // speaking toggle (250-400 ms)
    bool allow_motion_during_manual_speech{false};  // Phase 4 §8 demo default: STOP
    MouthConfig mouth{};                            // speaking lid animation
};

class RobotController {
public:
    using TimePoint = std::chrono::steady_clock::time_point;

    explicit RobotController(
        HardwareIface& hw,
        ControllerConfig cfg = {},
        std::function<TimePoint()> clock = nullptr);

    void Post(Event e);  // queue an input event; processed on next Update()
    void Update();       // poll: queues, avoidance, speech timeout, cooldown, patrol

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

    // Phase 4 §8: track whether manual `say` playback is active in TELEOP.
    void SetManualSpeechActive(bool active);
    bool manual_speech_active() const;

private:
    enum class AvoidPhase : std::uint8_t { kIdle, kPause, kTurn, kSettle, kBack };

    void TransitionTo(RobotState next);
    void HandleEvent(const Event& e);
    void FinishSpeech();  // close lid + cooldown start
    void StartAvoidance(TimePoint now);
    void CancelAvoidance();
    void UpdateAvoidance(TimePoint now);
    void FinishTurn(TimePoint now);
    bool DistanceClear() const;         // valid reading above resume hysteresis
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
    bool object_present_{false};            // latest debounced camera level
    bool hold_open_{false};                 // COOLDOWN after the trash was taken
    int last_distance_cm_{-1};              // -1 = no valid reading yet
    bool invalid_distance_{false};          // explicit invalid reading / link loss

    AvoidPhase avoid_phase_{AvoidPhase::kIdle};
    TimePoint avoid_deadline_{};
    int turn_attempts_{0};

    bool audio_playing_{false};             // lid may animate only while true
    bool manual_speech_active_{false};      // manual say active in TELEOP
    TimePoint next_lid_toggle_{};
    MouthAnimator mouth_;
    TimePoint mouth_t_{};                   // last slew step
    float mouth_cur_{100.0f};               // lid % actually commanded
    int mouth_target_{100};
};

}  // namespace trashtalk
