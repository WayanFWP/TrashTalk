#include "robot_controller.hpp"

#include <algorithm>
#include <iostream>

namespace trashtalk {

RobotState RobotController::state() const {
    const std::lock_guard<std::mutex> lock(mtx_);
    return state_;
}

std::uint32_t RobotController::active_request_id() const {
    const std::lock_guard<std::mutex> lock(mtx_);
    return speech_request_id_;
}

void RobotController::SetMockStartHook(std::function<std::chrono::milliseconds()> hook) {
    const std::lock_guard<std::mutex> lock(mtx_);
    mock_start_ = std::move(hook);
}

std::uint32_t RobotController::NextRequestId() {
    const std::lock_guard<std::mutex> lock(mtx_);
    return ++request_counter_;
}

void RobotController::SetManualSpeechActive(bool active) {
    const std::lock_guard<std::mutex> lock(mtx_);
    manual_speech_active_ = active;
    // Demo default requires STOP while speech is active. Even when config
    // allows driving during speech, issue one initial STOP so a manual clip
    // never starts while the robot is still rolling.
    if (active && state_ == RobotState::kTeleop) {
        hw_.SetMotion(MotionCommand::kStop);
    }
}

bool RobotController::manual_speech_active() const {
    const std::lock_guard<std::mutex> lock(mtx_);
    return manual_speech_active_;
}
namespace {

void Log(const std::string& line) {
    std::cout << line << std::endl;
}

}  // namespace

const char* MotionName(MotionCommand m) {
    switch (m) {
        case MotionCommand::kStop: return "STOP";
        case MotionCommand::kPatrol: return "PATROL";
        case MotionCommand::kForward: return "FORWARD";
        case MotionCommand::kBack: return "BACK";
        case MotionCommand::kLeft: return "LEFT";
        case MotionCommand::kRight: return "RIGHT";
        case MotionCommand::kTurn: return "TURN";
    }
    return "?";
}

const char* LidName(LidMode l) {
    switch (l) {
        case LidMode::kClosed: return "CLOSED";
        case LidMode::kOpen: return "OPEN";
    }
    return "?";
}

const char* StateName(RobotState s) {
    switch (s) {
        case RobotState::kIdle: return "IDLE";
        case RobotState::kTeleop: return "TELEOP";
        case RobotState::kMocking: return "MOCKING";
        case RobotState::kCooldown: return "COOLDOWN";
    }
    return "?";
}

RobotController::RobotController(HardwareIface& hw, ControllerConfig cfg,
                                 std::function<TimePoint()> clock)
    : hw_(hw), cfg_(cfg), now_(clock ? std::move(clock) : std::chrono::steady_clock::now),
      mouth_(cfg.mouth) {
    hw_.SetLid(LidMode::kClosed);  // P4-R13: known lid state at startup
    Log("[STATE] IDLE");
}

void RobotController::Post(Event e) {
    const std::lock_guard<std::mutex> lock(mtx_);
    events_.push_back(e);
}

bool RobotController::DistanceClear() const {
    return !invalid_distance_ && last_distance_cm_ > cfg_.resume_clear_cm;
}

bool RobotController::ForwardAllowed() const {
    // Unknown (no reading yet) is allowed for the Phase 1 console; an explicit
    // invalid reading or a serial link loss blocks manual forward (E12).
    if (invalid_distance_) return false;
    return last_distance_cm_ < 0 || last_distance_cm_ > cfg_.obstacle_threshold_cm;
}

void RobotController::CancelAvoidance() {
    avoid_phase_ = AvoidPhase::kIdle;
    avoid_deadline_ = TimePoint{};
}

void RobotController::StartAvoidance(TimePoint now) {
    if (avoid_phase_ != AvoidPhase::kIdle) return;
    if (turn_attempts_ >= cfg_.max_turn_attempts) return;
    hw_.SetMotion(MotionCommand::kStop);
    avoid_phase_ = AvoidPhase::kPause;
    avoid_deadline_ = now + std::chrono::duration_cast<TimePoint::duration>(
                                cfg_.avoid_pause);
    Log("[EVENT] obstacle inside threshold -> STOP, turn queued");
}

void RobotController::UpdateAvoidance(TimePoint now) {
    if (state_ != RobotState::kIdle || invalid_distance_) {
        CancelAvoidance();
        return;
    }
    const auto after = [&](std::chrono::milliseconds d) {
        return now + std::chrono::duration_cast<TimePoint::duration>(d);
    };
    if (avoid_phase_ == AvoidPhase::kPause && now >= avoid_deadline_) {
        hw_.SetMotion(MotionCommand::kTurn);
        ++turn_attempts_;
        avoid_phase_ = AvoidPhase::kTurn;
        const auto limit = hw_.TurnReportsDone() ? cfg_.avoid_turn_timeout : cfg_.turn_duration;
        avoid_deadline_ = after(limit);
        Log("[EVENT] avoidance turn attempt=" + std::to_string(turn_attempts_) +
            " (" + std::to_string(limit.count()) + " ms)");
    } else if (avoid_phase_ == AvoidPhase::kTurn && now >= avoid_deadline_) {
        FinishTurn(now);  // timed turn, or the hardware never reported done
    } else if (avoid_phase_ == AvoidPhase::kBack && now >= avoid_deadline_) {
        hw_.SetMotion(MotionCommand::kStop);
        avoid_phase_ = AvoidPhase::kPause;
        avoid_deadline_ = after(cfg_.avoid_settle);
    }
    if (avoid_phase_ == AvoidPhase::kSettle && now >= avoid_deadline_) {
        // Fresh reading after the turn. Clear (above the resume distance) ->
        // Update() resumes patrol; blocked -> back up and/or turn again.
        avoid_phase_ = AvoidPhase::kIdle;
        const bool blocked = last_distance_cm_ >= 0 && last_distance_cm_ <= cfg_.resume_clear_cm;
        if (last_distance_cm_ > cfg_.resume_clear_cm) turn_attempts_ = 0;  // clear: re-arm
        if (blocked && turn_attempts_ < cfg_.max_turn_attempts) {
            if (cfg_.avoid_back.count() > 0) {
                Log("[EVENT] still blocked (" + std::to_string(last_distance_cm_) +
                    "cm) -> back up, then turn again");
                hw_.SetMotion(MotionCommand::kBack);
                avoid_phase_ = AvoidPhase::kBack;
                avoid_deadline_ = after(cfg_.avoid_back);
            } else {
                avoid_phase_ = AvoidPhase::kPause;
                avoid_deadline_ = after(cfg_.avoid_pause);
            }
        }
    }
}

// Turn over (angle reached or timed out): STOP, then judge the distance.
void RobotController::FinishTurn(TimePoint now) {
    hw_.SetMotion(MotionCommand::kStop);
    Log("[EVENT] avoidance turn attempt=" + std::to_string(turn_attempts_) + " complete");
    avoid_phase_ = AvoidPhase::kSettle;
    avoid_deadline_ = now + std::chrono::duration_cast<TimePoint::duration>(cfg_.avoid_settle);
}

void RobotController::TransitionTo(RobotState next) {
    if (next == state_ && next != RobotState::kMocking) return;  // MOCKING->MOCKING = next clip
    Log(std::string("[STATE] ") + StateName(state_) + " -> " + StateName(next));

    switch (next) {
        case RobotState::kTeleop:
            // Takeover always issues STOP first; cancel any in-flight mock.
            CancelAvoidance();
            audio_playing_ = false;
            hold_open_ = false;
            hw_.SetMotion(MotionCommand::kStop);
            if (speech_request_id_ != 0) {
                Log(std::string("[AUDIO] cancel request=") +
                    std::to_string(speech_request_id_) + " (teleop takeover)");
                speech_request_id_ = 0;  // later completions for it are stale
            }
            hw_.SetLid(LidMode::kClosed);
            break;
        case RobotState::kMocking: {
            manual_speech_active_ = false;
            hold_open_ = false;
            CancelAvoidance();
            hw_.SetMotion(MotionCommand::kStop);  // P1-R05: STOP before anything else
            speech_request_id_ = ++request_counter_;  // monotonic for the session
            audio_playing_ = false;
            // Phase 3: per-clip timeout (duration_ms + 3 s) via the hook; the
            // fixed cfg_.tts_timeout stays the Phase 1 fallback.
            const auto timeout = mock_start_ ? mock_start_() : cfg_.tts_timeout;
            speech_deadline_ = now_() + std::chrono::duration_cast<TimePoint::duration>(
                                              timeout);
            Log("[AUDIO] request=" + std::to_string(speech_request_id_) +
                " clip requested");
            if (state_ != RobotState::kMocking) {  // next clip keeps the lid where it is
                hw_.SetLid(LidMode::kOpen);  // CLOSED -> OPEN when mocking starts
                mouth_cur_ = mouth_target_ = 100;
            }
            break;
        }
        case RobotState::kCooldown:
            // P1-R06: close lid, record cooldown start.
            FinishSpeech();
            if (hold_open_) hw_.SetLid(LidMode::kOpen);  // trash taken: stay open
            break;
        case RobotState::kIdle:
            manual_speech_active_ = false;
            if (hold_open_) hw_.SetLid(LidMode::kClosed);  // hold over
            hold_open_ = false;
            // Teleop disconnect rule (P1-R08) issues STOP; patrol resumes in
            // Update() only when the distance is above the hysteresis band.
            break;
    }
    state_ = next;
}

void RobotController::FinishSpeech() {
    // Cleanup shared by done/error/cancel/timeout; TransitionTo enters COOLDOWN.
    speech_request_id_ = 0;
    audio_playing_ = false;
    hw_.SetLid(LidMode::kClosed);
    cooldown_start_ = now_();
}

void RobotController::HandleEvent(const Event& e) {
    switch (e.type) {
        case EventType::kConnect: {
            if (state_ == RobotState::kTeleop) return;  // already manual
            Log("[EVENT] controller connected");
            // Priority 2 over detection and speech: cancels an active mock.
            TransitionTo(RobotState::kTeleop);
            break;
        }
        case EventType::kDisconnect: {
            if (state_ != RobotState::kTeleop) return;
            Log("[EVENT] controller disconnected");
            TransitionTo(RobotState::kIdle);
            hw_.SetMotion(MotionCommand::kStop);  // P1-R08
            break;
        }
        case EventType::kManualMotion: {
            if (state_ != RobotState::kTeleop) return;
            if (manual_speech_active_ && !cfg_.allow_motion_during_manual_speech &&
                e.motion != MotionCommand::kStop) {
                Log("[EVENT] manual motion blocked during active speech");
                hw_.SetMotion(MotionCommand::kStop);
                return;
            }
            if (e.motion == MotionCommand::kForward && !ForwardAllowed()) {
                Log("[EVENT] forward blocked (distance=" +
                    std::to_string(last_distance_cm_) + "cm, threshold=" +
                    std::to_string(cfg_.obstacle_threshold_cm) + "cm)");
                hw_.SetMotion(MotionCommand::kStop);
                return;
            }
            hw_.SetMotion(e.motion);
            break;
        }
        case EventType::kObstacleDistance: {
            const bool was_invalid = invalid_distance_;
            if (e.distance_cm < 0) {  // explicit invalid reading / link loss
                invalid_distance_ = true;
                last_distance_cm_ = -1;
                turn_attempts_ = 0;  // re-arm once a valid reading returns
                CancelAvoidance();
                Log("[EVENT] invalid distance -> STOP");
                hw_.SetMotion(MotionCommand::kStop);
                break;
            }
            invalid_distance_ = false;
            const int previous_cm = last_distance_cm_;
            last_distance_cm_ = e.distance_cm;
            if (was_invalid || e.distance_cm != previous_cm) {
                Log("[EVENT] distance=" + std::to_string(e.distance_cm) + "cm");
            }
            if (e.distance_cm <= cfg_.obstacle_threshold_cm) {
                if (state_ == RobotState::kIdle) {
                    // A running avoidance (turn/back/settle) owns the motors: the sonar
                    // still reads "blocked" while the robot swings away, and must not
                    // STOP the turn again.
                    if (avoid_phase_ == AvoidPhase::kIdle) {
                        hw_.SetMotion(MotionCommand::kStop);
                        StartAvoidance(now_());
                    }
                } else if (state_ == RobotState::kTeleop) {
                    // P1-R09: front sonar blocks forward only; back/turns remain usable.
                    if (hw_.last_motion() == MotionCommand::kForward) {
                        hw_.SetMotion(MotionCommand::kStop);
                    }
                } else {
                    hw_.SetMotion(MotionCommand::kStop);
                }
            } else if (avoid_phase_ == AvoidPhase::kIdle) {
                // Not avoiding. A reading in the 25-35 cm band must NOT stop a moving
                // patrol (it would never reach the turn threshold); the band only
                // delays resuming a stopped robot (DistanceClear in Update()).
                if (e.distance_cm > cfg_.resume_clear_cm) {
                    turn_attempts_ = 0;  // re-arm avoidance after a clear path
                }
            }
            // While avoiding, UpdateAvoidance() judges the distance after the turn.
            break;
        }
        case EventType::kTurnDone:
            if (state_ == RobotState::kIdle && avoid_phase_ == AvoidPhase::kTurn) {
                FinishTurn(now_());
            }
            break;
        case EventType::kObjectPresent: {
            Log("[EVENT] object_present=1");
            object_present_ = true;
            if (state_ != RobotState::kIdle) return;
            if (!object_armed_) {
                Log("[EVENT] object ignored (latch used, re-arms after absence)");
                return;
            }
            object_armed_ = false;
            TransitionTo(RobotState::kMocking);
            break;
        }
        case EventType::kObjectAbsent:
            Log("[EVENT] object_present=0");
            object_present_ = false;
            object_armed_ = true;
            break;
        case EventType::kAudioPlaying: {
            if (state_ != RobotState::kMocking || speech_request_id_ == 0 ||
                e.request_id != speech_request_id_) {
                Log("[EVENT] audio_playing ignored (stale request=" +
                    std::to_string(e.request_id) + ")");
                return;
            }
            if (audio_playing_) return;
            audio_playing_ = true;
            next_lid_toggle_ = now_() + std::chrono::duration_cast<TimePoint::duration>(
                                            cfg_.lid_toggle);
            mouth_.Start(now_());
            mouth_t_ = now_();
            Log(cfg_.mouth.enabled ? "[LID] speaking (mouth mimic)"
                                   : "[LID] speaking (toggle OPEN/CLOSED)");
            break;
        }
        case EventType::kTtsDone:
        case EventType::kTtsError: {
            const bool done = e.type == EventType::kTtsDone;
            Log(std::string("[EVENT] tts_") + (done ? "done" : "error") +
                " request=" + std::to_string(e.request_id));
            if (state_ != RobotState::kMocking) {
                Log("[EVENT] tts event ignored (no active mock)");
                return;
            }
            if (e.request_id != speech_request_id_) {
                Log("[EVENT] stale tts event request=" + std::to_string(e.request_id) +
                    " ignored (active=" + std::to_string(speech_request_id_) + ")");
                return;
            }
            if (cfg_.take_hold.count() > 0 && done) {
                if (object_present_) {
                    Log("[EVENT] trash still there -> next clip");
                    TransitionTo(RobotState::kMocking);
                    break;
                }
                Log("[EVENT] trash taken -> lid open " +
                    std::to_string(cfg_.take_hold.count()) + "s");
                hold_open_ = true;
            }
            TransitionTo(RobotState::kCooldown);
            break;
        }
    }
}

void RobotController::Update() {
    const std::lock_guard<std::mutex> lock(mtx_);
    // Events are handled in arrival order; the per-state rules in HandleEvent
    // enforce the PRD priority (safety, controller, speech, detection).
    std::vector<Event> queue(events_.begin(), events_.end());
    events_.clear();
    for (const Event& e : queue) HandleEvent(e);

    const TimePoint now = now_();
    UpdateAvoidance(now);

    if (state_ == RobotState::kMocking && speech_request_id_ != 0 &&
        now >= speech_deadline_) {
        Log(std::string("[EVENT] tts timeout request=") +
            std::to_string(speech_request_id_));
        TransitionTo(RobotState::kCooldown);
    }
    if (state_ == RobotState::kCooldown && speech_request_id_ == 0 &&
        now - cooldown_start_ >= (hold_open_ ? cfg_.take_hold : cfg_.cooldown)) {
        TransitionTo(RobotState::kIdle);
    }
    // P4-R04/P4-R10: lid toggles only while the worker confirms PLAYING.
    if (state_ == RobotState::kMocking && audio_playing_ && cfg_.mouth.enabled) {
        const int t = mouth_.Next(now);
        if (t >= 0) mouth_target_ = t;
        // Slew toward the target so the servo is not slammed between syllables.
        const float dt = std::chrono::duration<float>(now - mouth_t_).count();
        mouth_t_ = now;
        const float rate = static_cast<float>(cfg_.mouth.max_pct_per_s);
        float step = static_cast<float>(mouth_target_) - mouth_cur_;
        if (rate > 0.0f) step = std::max(-rate * dt, std::min(rate * dt, step));
        mouth_cur_ += step;
        hw_.SetLidPercent(static_cast<int>(mouth_cur_ + 0.5f));
    } else if (state_ == RobotState::kMocking && audio_playing_ && now >= next_lid_toggle_) {
        hw_.SetLid(hw_.last_lid() == LidMode::kOpen ? LidMode::kClosed
                                                    : LidMode::kOpen);
        next_lid_toggle_ = now + std::chrono::duration_cast<TimePoint::duration>(
                                     cfg_.lid_toggle);
    }
    if (state_ == RobotState::kIdle && avoid_phase_ == AvoidPhase::kIdle &&
        DistanceClear() && hw_.last_motion() != MotionCommand::kPatrol) {
        hw_.SetMotion(MotionCommand::kPatrol);  // default behavior resumes
    }
}

std::string RobotController::Status() const {
    const std::lock_guard<std::mutex> lock(mtx_);
    std::string line = std::string("[STATUS] state=") + StateName(state_) +
                       " object_latch=" + (object_armed_ ? "armed" : "used") +
                       " speech_id=" + std::to_string(speech_request_id_);
    if (state_ == RobotState::kCooldown) {
        const auto remaining = std::chrono::duration_cast<std::chrono::seconds>(
            (hold_open_ ? cfg_.take_hold : cfg_.cooldown) - (now_() - cooldown_start_));
        line += " cooldown=" + std::to_string(remaining.count()) + "s";
    } else {
        line += " cooldown=0s";
    }
    line += std::string(" lid=") + LidName(hw_.last_lid()) +
            " motor=" + MotionName(hw_.last_motion()) +
            " turn_attempts=" + std::to_string(turn_attempts_);
    return line;
}

}  // namespace trashtalk
