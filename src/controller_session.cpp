#include "controller_session.hpp"

#include <atomic>
#include <random>
#include <sstream>
#include <stdexcept>
#include <vector>

namespace trashtalk {

ControllerSessions::ControllerSessions(std::string pair_token, SessionConfig cfg)
    : pair_token_(std::move(pair_token)), cfg_(cfg) {}

ControllerSessions::ClaimResult ControllerSessions::Claim(const std::string& token,
                                                          std::string& session_id_out) {
    const std::lock_guard<std::mutex> lock(mtx_);
    if (token != pair_token_) return ClaimResult::kWrongToken;
    if (active_) return ClaimResult::kBusy;

    // Opaque id: random, not a counter of anything sensitive.
    static std::atomic<unsigned> next_zero{0};
    std::ostringstream id;
    id << "sess-" << std::hex << MakePairToken() << std::dec << next_zero++;
    session_id_ = id.str();
    session_id_out = session_id_;

    active_ = true;
    last_seq_ = 0;
    moving_ = false;
    last_seen_ = std::chrono::steady_clock::now();
    last_motion_ = std::chrono::steady_clock::now();
    return ClaimResult::kClaimed;
}

bool ControllerSessions::Heartbeat(const std::string& session_id) {
    const std::lock_guard<std::mutex> lock(mtx_);
    if (!active_ || session_id != session_id_) return false;
    last_seen_ = std::chrono::steady_clock::now();
    return true;
}

bool ControllerSessions::Control(const std::string& session_id, std::uint64_t seq,
                                 const std::string& command, std::string& error_out) {
    const std::lock_guard<std::mutex> lock(mtx_);
    if (!active_ || session_id != session_id_) {
        error_out = "not the active session";
        return false;
    }
    if (seq <= last_seq_) {
        error_out = "stale or duplicate sequence number";
        return false;
    }
    const bool is_stop = command == "STOP";
    if (!is_stop && command != "FORWARD" && command != "BACKWARD" &&
        command != "LEFT" && command != "RIGHT") {
        error_out = "unknown command";
        return false;
    }
    // Accepted input refreshes the session lease (PRD watchdog semantics).
    last_seq_ = seq;
    const auto now = std::chrono::steady_clock::now();
    last_seen_ = now;
    moving_ = !is_stop;
    if (moving_) last_motion_ = now;
    return true;
}

bool ControllerSessions::Release(const std::string& session_id) {
    const std::lock_guard<std::mutex> lock(mtx_);
    if (!active_ || session_id != session_id_) return false;
    active_ = false;
    moving_ = false;
    return true;
}

bool ControllerSessions::HasActive() const {
    const std::lock_guard<std::mutex> lock(mtx_);
    return active_;
}

std::vector<SessionSignal> ControllerSessions::Tick() {
    std::vector<SessionSignal> signals;
    const auto now = std::chrono::steady_clock::now();
    const std::lock_guard<std::mutex> lock(mtx_);
    if (!active_) return signals;

    if (moving_ && now - last_motion_ > cfg_.motion_lease) {
        moving_ = false;
        signals.push_back(SessionSignal::kMotionLeaseExpired);  // STOP, stay TELEOP
    }
    if (now - last_seen_ > cfg_.session_lease) {
        active_ = false;
        signals.push_back(SessionSignal::kSessionExpired);  // STOP + disconnect -> IDLE
    }
    return signals;
}

std::string MakePairToken() {
    std::random_device rd;
    std::ostringstream out;
    for (unsigned block : {rd(), rd()}) {
        out << std::hex << block;
    }
    std::string s = out.str();
    s.resize(16, '0');
    return s;
}

}  // namespace trashtalk
