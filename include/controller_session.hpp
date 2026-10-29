#pragma once
// Phase 1.5: web controller sessions.
// Pairing token + one active driver + two independent watchdog leases
// (motion 350 ms, session 2000 ms per the PRD defaults).
// Thread-safe: HTTP worker threads call the request methods; the FSM loop
// thread calls Tick() to convert lease expirations into FSM-level signals.
#include <chrono>
#include <cstdint>
#include <mutex>
#include <string>
#include <vector>

namespace trashtalk {

struct SessionConfig {
    std::chrono::milliseconds motion_lease{350};   // since last held-direction refresh
    std::chrono::milliseconds session_lease{2000}; // since last heartbeat/accepted input
};

enum class SessionSignal { kSessionExpired, kMotionLeaseExpired };

class ControllerSessions {
public:
    explicit ControllerSessions(std::string pair_token, SessionConfig cfg = {});

    const std::string& pair_token() const { return pair_token_; }

    enum class ClaimResult { kClaimed, kBusy, kWrongToken };
    // HTTP thread: accept one active driver; a distinct opaque session id is
    // generated per successful claim (P1.5-R10, bug-second-phone rule T09).
    ClaimResult Claim(const std::string& token, std::string& session_id_out);

    // HTTP thread: refresh session lease. Rejects wrong/expired session id.
    bool Heartbeat(const std::string& session_id);

    // HTTP thread: validate owner + fresh sequence + known command, then
    // refresh leases; the caller (web_server) enqueues the FSM event.
    bool Control(const std::string& session_id, std::uint64_t seq,
                 const std::string& command, std::string& error_out);

    // HTTP thread: explicit release -> session invalidated.
    bool Release(const std::string& session_id);

    bool HasActive() const;

    // FSM loop thread, every update(): expire leases and return signals.
    std::vector<SessionSignal> Tick();

private:
    std::string pair_token_;
    SessionConfig cfg_;

    mutable std::mutex mtx_;
    bool active_{false};
    std::string session_id_;
    std::uint64_t last_seq_{0};
    bool moving_{false};
    std::chrono::steady_clock::time_point last_seen_{};
    std::chrono::steady_clock::time_point last_motion_{};
};

// Random 16-hex-char token, generated fresh at each startup (never compiled in).
std::string MakePairToken();

}  // namespace trashtalk
