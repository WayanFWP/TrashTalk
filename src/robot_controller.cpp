#include "robot_controller.hpp"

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

const char* FaceName(FaceMode f) {
    switch (f) {
        case FaceMode::kNeutral: return "NEUTRAL";
        case FaceMode::kAngry: return "ANGRY";
        case FaceMode::kTalking: return "TALKING";
    }
    return "?";
}

const char* LidName(LidMode l) {
    switch (l) {
        case LidMode::kClosed: return "CLOSED";
        case LidMode::kOpen: return "OPEN";
        case LidMode::kSpeaking: return "SPEAKING";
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
    : hw_(hw), cfg_(cfg), now_(clock ? std::move(clock) : std::chrono::steady_clock::now) {
    Log("[STATE] IDLE");
}

void RobotController::Post(Event e) {
    const std::lock_guard<std::mutex> lock(mtx_);
    events_.push_back(e);
}

bool RobotController::DistanceClear() const {
    return last_distance_cm_ >= 0 && last_distance_cm_ > cfg_.obstacle_threshold_cm;
}

bool RobotController::ForwardAllowed() const {
    // P1-R09: block only on a valid reading inside the threshold's reach.
    return last_distance_cm_ < 0 || last_distance_cm_ > cfg_.obstacle_threshold_cm;
}

void RobotController::TransitionTo(RobotState next) {
    if (next == state_) return;
    Log(std::string("[STATE] ") + StateName(state_) + " -> " + StateName(next));

    switch (next) {
        case RobotState::kTeleop:
            // Takeover always issues STOP first; cancel any in-flight mock.
            hw_.SetMotion(MotionCommand::kStop);
            if (speech_request_id_ != 0) {
                Log(std::string("[EVENT] tts cancel request=") +
                    std::to_string(speech_request_id_) + " (teleop takeover)");
                speech_request_id_ = 0;  // later completions for it are stale
                hw_.SetLid(LidMode::kClosed);
                hw_.SetFace(FaceMode::kNeutral);
            }
            break;
        case RobotState::kMocking: {
            hw_.SetMotion(MotionCommand::kStop);  // P1-R05: STOP before anything else
            speech_request_id_ = ++request_counter_;  // monotonic for the session
            // Phase 3: per-clip timeout (duration_ms + 3 s) via the hook; the
            // fixed cfg_.tts_timeout stays the Phase 1 fallback.
            const auto timeout = mock_start_ ? mock_start_() : cfg_.tts_timeout;
            speech_deadline_ = now_() + std::chrono::duration_cast<TimePoint::duration>(
                                              timeout);
            Log("[TTS] request=" + std::to_string(speech_request_id_) +
                " mock phrase requested");
            hw_.SetFace(FaceMode::kAngry);
            hw_.SetLid(LidMode::kSpeaking);
            break;
        }
        case RobotState::kCooldown:
            // P1-R06: close lid, neutral face, record cooldown start.
            FinishSpeech();
            break;
        case RobotState::kIdle:
            // Teleop disconnect rule (P1-R08) issues STOP; patrol resumes in
            // Update() only when the simulated distance reads clear.
            break;
    }
    state_ = next;
}

void RobotController::FinishSpeech() {
    // Cleanup shared by done/error/cancel/timeout; TransitionTo enters COOLDOWN.
    speech_request_id_ = 0;
    hw_.SetLid(LidMode::kClosed);
    hw_.SetFace(FaceMode::kNeutral);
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
            last_distance_cm_ = e.distance_cm;
            Log("[EVENT] distance=" + std::to_string(e.distance_cm) + "cm");
            if (e.distance_cm < 0) {  // invalid reading: demo safety STOP
                Log("[EVENT] invalid distance -> STOP");
                hw_.SetMotion(MotionCommand::kStop);
                avoiding_ = true;
                break;
            }
            if (e.distance_cm <= cfg_.obstacle_threshold_cm) {
                hw_.SetMotion(MotionCommand::kStop);
                avoiding_ = true;
                // Simulated avoidance: a short in-place turn, then re-check.
                hw_.SetMotion(MotionCommand::kTurn);
                Log("[EVENT] obstacle inside threshold -> turn (simulated)");
            } else {
                avoiding_ = false;
            }
            break;
        }
        case EventType::kObjectPresent: {
            Log("[EVENT] object_present=1");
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
            object_armed_ = true;
            break;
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
    if (state_ == RobotState::kMocking && speech_request_id_ != 0 &&
        now >= speech_deadline_) {
        Log(std::string("[EVENT] tts timeout request=") +
            std::to_string(speech_request_id_));
        TransitionTo(RobotState::kCooldown);
    }
    if (state_ == RobotState::kCooldown && speech_request_id_ == 0 &&
        now - cooldown_start_ >= cfg_.cooldown) {
        TransitionTo(RobotState::kIdle);
    }
    if (state_ == RobotState::kIdle && !avoiding_ && DistanceClear() &&
        hw_.last_motion() != MotionCommand::kPatrol) {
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
            cfg_.cooldown - (now_() - cooldown_start_));
        line += " cooldown=" + std::to_string(remaining.count()) + "s";
    } else {
        line += " cooldown=0s";
    }
    line += std::string(" face=") + FaceName(hw_.last_face()) +
            " lid=" + LidName(hw_.last_lid()) +
            " motor=" + MotionName(hw_.last_motion());
    return line;
}

}  // namespace trashtalk
