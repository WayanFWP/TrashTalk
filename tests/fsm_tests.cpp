// Phase 1 acceptance tests (P1-T01..P1-T10) from the PRD.
// A injectable fake clock fast-forwards cooldown and timeouts; no real waiting.
#include <cassert>
#include <algorithm>
#include <chrono>
#include <iostream>
#include <optional>
#include <random>
#include <vector>

#include "robot_controller.hpp"
#include "shuffle_bag.hpp"

namespace {

using namespace trashtalk;
namespace c = std::chrono;

struct FakeClock {
    std::chrono::steady_clock::time_point t = std::chrono::steady_clock::now();
    std::chrono::steady_clock::time_point operator()() noexcept { return t; }
    void advance(std::chrono::milliseconds ms) { t += ms; }
};

int g_failures = 0;

void Check(bool ok, const char* test, const char* what) {
    if (ok) {
        std::cout << "PASS " << test << "\n";
    } else {
        ++g_failures;
        std::cout << "FAIL " << test << ": " << what << "\n";
    }
}

Event Present()   { Event e; e.type = EventType::kObjectPresent; return e; }
Event Absent()    { Event e; e.type = EventType::kObjectAbsent;  return e; }
Event Connect()   { Event e; e.type = EventType::kConnect;       return e; }
Event Disconnect(){ Event e; e.type = EventType::kDisconnect;    return e; }
Event Motion(MotionCommand m) { Event e; e.type = EventType::kManualMotion; e.motion = m; return e; }
Event Done(std::uint32_t id) {
    Event e;
    e.type = EventType::kTtsDone;
    e.request_id = id;
    return e;
}
Event Err(std::uint32_t id) {
    Event e;
    e.type = EventType::kTtsError;
    e.request_id = id;
    return e;
}
Event Distance(int cm) {
    Event e;
    e.type = EventType::kObstacleDistance;
    e.distance_cm = cm;
    return e;
}

void Tick(RobotController& r) {
    r.Update();
}

void RunAfterCooldown(RobotController& r, FakeClock& clock) {
    Tick(r);
    clock.advance(c::milliseconds(5001));
    Tick(r);
}

struct Rig {
    MockHardware hw;
    FakeClock clock;
    RobotController robot;
    Rig() : robot(hw, ControllerConfig{}, [this] { return clock.t; }) {}
};

void T01() {
    Rig rig;
    Tick(rig.robot);
    rig.robot.Status();  // should print state=IDLE
    Check(rig.robot.state() == RobotState::kIdle, "P1-T01",
          "boot state must be IDLE");
}

void T02() {
    Rig rig;
    rig.robot.Post(Connect());
    Tick(rig.robot);
    rig.robot.Post(Motion(MotionCommand::kForward));
    Tick(rig.robot);
    const bool teleop = rig.robot.state() == RobotState::kTeleop &&
                        rig.hw.last_motion() == MotionCommand::kForward;
    rig.robot.Post(Disconnect());
    Tick(rig.robot);
    Check(teleop && rig.robot.state() == RobotState::kIdle &&
              rig.hw.last_motion() == MotionCommand::kStop,
          "P1-T02", "connect/forward/disconnect: TELEOP cycle ends STOP");
}

void T03() {
    Rig rig;
    rig.robot.Post(Present());
    Tick(rig.robot);
    Check(rig.robot.state() == RobotState::kMocking &&
              rig.robot.active_request_id() == 1 &&
              rig.hw.last_motion() == MotionCommand::kStop,
          "P1-T03", "one object 1 causes exactly one MOCKING request with STOP");
}

void T04() {
    Rig rig;
    rig.robot.Post(Present());
    Tick(rig.robot);
    for (int i = 0; i < 10; ++i) rig.robot.Post(Present());
    Tick(rig.robot);
    const bool still_first = rig.robot.state() == RobotState::kMocking &&
                             rig.robot.active_request_id() == 1;
    rig.robot.Post(Done(1));
    Tick(rig.robot);
    for (int i = 0; i < 10; ++i) rig.robot.Post(Present());
    Tick(rig.robot);
    Check(still_first && rig.robot.state() == RobotState::kCooldown &&
              rig.robot.active_request_id() == 0,
          "P1-T04", "repeated object 1 during and after mock causes no second mock");
}

void T05() {
    Rig rig;
    rig.robot.Post(Present());
    Tick(rig.robot);
    rig.robot.Post(Done(1));
    Tick(rig.robot);
    const bool cooldown = rig.robot.state() == RobotState::kCooldown &&
                          rig.hw.last_face() == FaceMode::kNeutral &&
                          rig.hw.last_lid() == LidMode::kClosed;
    RunAfterCooldown(rig.robot, rig.clock);
    Check(cooldown && rig.robot.state() == RobotState::kIdle, "P1-T05",
          "tts_done -> COOLDOWN with neutral face and closed lid; timer restores IDLE");
}

void T06() {
    Rig rig;
    rig.robot.Post(Present());
    Tick(rig.robot);
    rig.robot.Post(Err(1));
    Tick(rig.robot);
    RunAfterCooldown(rig.robot, rig.clock);
    const bool error_ok = rig.robot.state() == RobotState::kIdle;

    Rig rig2;
    rig2.robot.Post(Present());
    Tick(rig2.robot);
    rig2.clock.advance(c::milliseconds(12001));  // TTS timeout (default 12 s)
    Tick(rig2.robot);
    const bool timeout_ok = rig2.robot.state() == RobotState::kCooldown;
    RunAfterCooldown(rig2.robot, rig2.clock);
    Check(error_ok && timeout_ok && rig2.robot.state() == RobotState::kIdle,
          "P1-T06", "tts_error and 12 s timeout both restore a usable state");
}

void T07() {
    Rig rig;
    rig.robot.Post(Present());
    Tick(rig.robot);  // MOCKING, request 1
    rig.robot.Post(Connect());
    Tick(rig.robot);
    Check(rig.robot.state() == RobotState::kTeleop &&
              rig.robot.active_request_id() == 0,
          "P1-T07a", "takeover cancels/invalidates in-flight request");
    rig.robot.Post(Done(1));  // stale completion
    Tick(rig.robot);
    Check(rig.robot.state() == RobotState::kTeleop, "P1-T07",
          "stale tts_done must not leave TELEOP or force COOLDOWN");
}

void T08() {
    Rig rig;
    rig.robot.Post(Connect());
    Tick(rig.robot);
    rig.robot.Post(Distance(5));
    Tick(rig.robot);
    rig.robot.Post(Motion(MotionCommand::kForward));
    Tick(rig.robot);
    Check(rig.hw.last_motion() == MotionCommand::kStop, "P1-T08",
          "forward rejected when distance below configured threshold");
}

void T09() {
    Rig rig;
    rig.robot.Post(Connect());
    Tick(rig.robot);
    rig.robot.Post(Present());
    Tick(rig.robot);
    Check(rig.robot.state() == RobotState::kTeleop, "P1-T09",
          "no autonomous mocking while object present in TELEOP");
}

void T10() {
    Rig rig;
    rig.robot.Post(Present());
    Tick(rig.robot);
    rig.robot.Post(Done(1));
    Tick(rig.robot);
    RunAfterCooldown(rig.robot, rig.clock);  // IDLE, latch used
    rig.robot.Post(Present());
    Tick(rig.robot);
    const bool no_repeat = rig.robot.state() != RobotState::kMocking;
    rig.robot.Post(Absent());
    Tick(rig.robot);
    rig.robot.Post(Present());
    Tick(rig.robot);
    Check(no_repeat && rig.robot.state() == RobotState::kMocking &&
              rig.robot.active_request_id() == 2,
          "P1-T10", "object 0 then object 1 after cooldown allows one new mock");
}

// ---- Phase 3: shuffle bag invariants (P3-T11/T12) + per-clip timeout ----

void SHUF01() {
    // Full exhaustion cycle with a seeded RNG: no repeats inside a cycle,
    // no back-to-back repeat across the reshuffle boundary (P3-R12).
    ShuffleBag bag({1, 2, 3, 4, 5}, [](std::size_t n) {
        static std::mt19937 engine(42u);
        return std::uniform_int_distribution<std::size_t>(0, n - 1)(engine);
    });
    bool ok = true;
    std::uint32_t prev = 0;
    std::vector<std::uint32_t> cycle;
    for (int i = 0; i < 40; ++i) {
        const auto id = bag.Draw();
        if (!id) { ok = false; break; }
        if (cycle.empty() && prev != 0 && *id == prev) {
            ok = false;  // back-to-back repeat across the reshuffle boundary
            break;
        }
        if (std::find(cycle.begin(), cycle.end(), *id) != cycle.end()) {
            ok = false;  // repeat before exhaustion
            break;
        }
        cycle.push_back(*id);
        if (cycle.size() == 5) cycle.clear();
        prev = *id;
    }
    Check(ok, "P3-T11", "seeded bag: no repeat before exhaustion, none across reshuffle");
}

void SHUF02() {
    // Canceled requests return the clip; done/error/timeout consume it.
    ShuffleBag bag({1, 2, 3}, [](std::size_t n) { return n - 1; });
    const auto a = bag.Draw();
    const auto b = bag.Draw();
    const auto c = bag.Draw();
    const bool exhausted = bag.remaining() == 0 && a && b && c &&
                           a != b && b != c && a != c;
    bag.Return(*a);  // takeover canceled this one mid-clip
    const bool returned = bag.remaining() == 1 && bag.Draw() == a;
    const bool empty_after = bag.remaining() == 0;
    // Single-clip manifest never deadlocks (boundary rule degrades gracefully).
    ShuffleBag solo({7}, [](std::size_t n) { return n - 1; });
    const bool solo_ok = solo.Draw() == std::optional<std::uint32_t>(7) &&
                         solo.Draw() == std::optional<std::uint32_t>(7);
    Check(exhausted && returned && empty_after && solo_ok, "P3-T12",
          "cancel returns the clip to the bag; done/error/timeout consume it");
}

void HOOK01() {
    // The mock-start hook supplies the per-clip playback timeout
    // (duration_ms + 3 s in the bridge; 500 ms here proves the wiring).
    Rig rig;
    rig.robot.SetMockStartHook([] { return c::milliseconds(500); });
    rig.robot.Post(Present());
    Tick(rig.robot);
    const bool mocking = rig.robot.state() == RobotState::kMocking &&
                         rig.robot.active_request_id() == 1;
    rig.clock.advance(c::milliseconds(499));
    Tick(rig.robot);
    const bool not_yet = rig.robot.state() == RobotState::kMocking;
    rig.clock.advance(c::milliseconds(2));
    Tick(rig.robot);
    Check(mocking && not_yet && rig.robot.state() == RobotState::kCooldown,
          "P3-T13", "hook-defined per-clip timeout fires instead of the 12 s default");
}

}  // namespace

int main() {
    T01();
    T02();
    T03();
    T04();
    T05();
    T06();
    T07();
    T08();
    T09();
    T10();
    SHUF01();
    SHUF02();
    HOOK01();
    std::cout << "\n" << g_failures << " failure(s)\n";
    return g_failures == 0 ? 0 : 1;
}
