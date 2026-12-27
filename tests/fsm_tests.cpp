// Phase 1/1.5/3/4/5 unit & FSM acceptance tests.
// An injectable fake clock fast-forwards cooldown and timeouts; no long sleeps.
#include <fcntl.h>
#include <sys/file.h>
#include <unistd.h>

#include <algorithm>
#include <cassert>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <iostream>
#include <optional>
#include <random>
#include <string>
#include <thread>
#include <set>
#include <vector>

#include "controller_session.hpp"
#include "esp32_protocol.hpp"
#include "robot_config.hpp"
#include "robot_controller.hpp"
#include "serial_hardware.hpp"
#include "shared_memory.hpp"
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
Event Playing(std::uint32_t id) {
    Event e;
    e.type = EventType::kAudioPlaying;
    e.request_id = id;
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

// Existing lid tests assert the fixed OPEN/CLOSED toggle; mouth mimic has its own tests.
ControllerConfig LegacyLidConfig() {
    ControllerConfig c;
    c.mouth.enabled = false;
    c.take_hold = std::chrono::seconds(0);  // old speak-once behaviour
    return c;
}

struct Rig {
    MockHardware hw;
    FakeClock clock;
    RobotController robot;
    Rig() : robot(hw, LegacyLidConfig(), [this] { return clock.t; }) {}
};

// Counts every SetMotion call (MockHardware suppresses repeats), so a test can
// prove the FSM issues one timed TURN instead of a TURN stream per tick.
struct CountingHardware : HardwareIface {
    MotionCommand motion{MotionCommand::kStop};
    LidMode lid{LidMode::kClosed};
    int turn_writes{0};

    void SetMotion(MotionCommand m) override {
        if (m == MotionCommand::kTurn) ++turn_writes;
        motion = m;
    }
    void SetLid(LidMode l) override { lid = l; }
    MotionCommand last_motion() const override { return motion; }
    LidMode last_lid() const override { return lid; }
};

struct CountRig {
    CountingHardware hw;
    FakeClock clock;
    RobotController robot;
    CountRig() : robot(hw, LegacyLidConfig(), [this] { return clock.t; }) {}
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
                          rig.hw.last_lid() == LidMode::kClosed;
    RunAfterCooldown(rig.robot, rig.clock);
    Check(cooldown && rig.robot.state() == RobotState::kIdle, "P1-T05",
          "tts_done -> COOLDOWN with closed lid; timer restores IDLE");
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

void T11() {
    // Default threshold 25 cm: forward is refused at <=25 and allowed at 26.
    Rig rig;
    rig.robot.Post(Connect());
    Tick(rig.robot);
    rig.robot.Post(Distance(25));
    Tick(rig.robot);
    rig.robot.Post(Motion(MotionCommand::kForward));
    Tick(rig.robot);
    const bool blocked_at_threshold =
        rig.hw.last_motion() == MotionCommand::kStop;
    rig.robot.Post(Distance(24));
    Tick(rig.robot);
    rig.robot.Post(Motion(MotionCommand::kForward));
    Tick(rig.robot);
    const bool blocked_below = rig.hw.last_motion() == MotionCommand::kStop;
    rig.robot.Post(Distance(26));
    Tick(rig.robot);
    rig.robot.Post(Motion(MotionCommand::kForward));
    Tick(rig.robot);
    const bool allowed_above = rig.hw.last_motion() == MotionCommand::kForward;
    Check(blocked_at_threshold && blocked_below && allowed_above, "P1-T11",
          "TELEOP forward refused at <=25 cm and allowed at 26 cm");
}

struct AngleHardware : CountingHardware {
    int back_writes{0};
    void SetMotion(MotionCommand m) override {
        if (m == MotionCommand::kBack) ++back_writes;
        CountingHardware::SetMotion(m);
    }
    bool TurnReportsDone() const override { return true; }
};

void AVOID02() {
    // Real-robot flow: the turn ends on kTurnDone (not a timer), then settle,
    // still blocked -> back up -> turn again, clear -> patrol.
    AngleHardware hw;
    FakeClock clock;
    ControllerConfig cfg;
    cfg.avoid_settle = c::milliseconds(300);
    cfg.avoid_back = c::milliseconds(800);
    RobotController robot(hw, cfg, [&clock] { return clock.t; });
    auto step = [&](int ms) { clock.advance(c::milliseconds(ms)); Tick(robot); };
    robot.Post(Distance(40));
    Tick(robot);
    robot.Post(Distance(20));
    Tick(robot);
    step(150);  // pause over -> TURN
    const bool turning = hw.motion == MotionCommand::kTurn && hw.turn_writes == 1;
    step(2000);  // far past turn_duration: must keep turning until kTurnDone
    const bool no_timer_stop = hw.motion == MotionCommand::kTurn;
    Event td;
    td.type = EventType::kTurnDone;
    robot.Post(td);
    Tick(robot);
    const bool stopped = hw.motion == MotionCommand::kStop;
    step(350);  // settle, reading still 20 -> back up
    const bool backing = hw.motion == MotionCommand::kBack && hw.back_writes == 1;
    step(850);  // back-up over -> stop, settle, turn again
    step(400);
    const bool second_turn = hw.turn_writes == 2 && hw.motion == MotionCommand::kTurn;
    robot.Post(Distance(60));
    robot.Post(td);
    Tick(robot);
    step(350);  // settle, clear -> patrol resumes
    const bool patrol = hw.motion == MotionCommand::kPatrol;
    Check(turning && no_timer_stop && stopped && backing && second_turn && patrol,
          "P5-AVOID-ANGLE", "turn ends on kTurnDone, backs up when blocked, patrols when clear");
}

void AVOID03() {
    // Real sonars step through every cm. Driving up to an obstacle must not stop the
    // patrol in the 25-35 cm band, and a turn must survive readings during the sweep.
    AngleHardware hw;
    FakeClock clock;
    ControllerConfig cfg;
    cfg.avoid_settle = c::milliseconds(300);
    RobotController robot(hw, cfg, [&clock] { return clock.t; });
    auto step = [&](int ms) { clock.advance(c::milliseconds(ms)); Tick(robot); };
    robot.Post(Distance(60));
    Tick(robot);
    bool patrolling = hw.motion == MotionCommand::kPatrol;
    for (int cm = 59; cm >= 26; --cm) {
        robot.Post(Distance(cm));
        step(50);
        patrolling = patrolling && hw.motion == MotionCommand::kPatrol && hw.turn_writes == 0;
    }
    robot.Post(Distance(25));  // threshold: STOP, then TURN
    Tick(robot);
    const bool stopped = hw.motion == MotionCommand::kStop;
    step(150);
    const bool turning = hw.motion == MotionCommand::kTurn && hw.turn_writes == 1;
    // Sonar while the robot swings away: still blocked, then in the band, then clear.
    bool keeps_turning = true;
    for (int cm : {22, 24, 28, 33, 36, 80}) {
        robot.Post(Distance(cm));
        step(100);
        keeps_turning = keeps_turning && hw.motion == MotionCommand::kTurn && hw.turn_writes == 1;
    }
    Event td;
    td.type = EventType::kTurnDone;
    robot.Post(td);
    Tick(robot);
    step(350);  // settle, reading 80 -> patrol, attempts re-armed
    const bool resumed = hw.motion == MotionCommand::kPatrol;
    robot.Post(Distance(20));  // a new obstacle must start a fresh avoidance
    Tick(robot);
    step(150);
    const bool again = hw.turn_writes == 2 && hw.motion == MotionCommand::kTurn;
    Check(patrolling && stopped && turning && keeps_turning && resumed && again,
          "P5-AVOID-SWEEP",
          "patrol passes the 25-35 cm band, turn survives sonar readings, re-arms");
}

void T12() {
    CountRig rig;
    rig.robot.Post(Distance(40));
    Tick(rig.robot);
    const bool patrol = rig.hw.last_motion() == MotionCommand::kPatrol;
    rig.robot.Post(Distance(20));
    Tick(rig.robot);
    const bool pause = rig.hw.turn_writes == 0 &&
                       rig.hw.last_motion() == MotionCommand::kStop;
    rig.clock.advance(c::milliseconds(100));
    Tick(rig.robot);  // turn attempt 1
    const bool first_turn = rig.hw.turn_writes == 1 &&
                            rig.hw.last_motion() == MotionCommand::kTurn;
    rig.clock.advance(c::milliseconds(300));
    Tick(rig.robot);  // same timed turn: no re-issue every update
    const bool no_stream = rig.hw.turn_writes == 1 &&
                           rig.hw.last_motion() == MotionCommand::kTurn;
    rig.clock.advance(c::milliseconds(400));
    Tick(rig.robot);  // 700 ms done -> STOP, still blocked -> pause again
    const bool turn_done = rig.hw.last_motion() == MotionCommand::kStop;
    for (int attempt = 2; attempt <= 3; ++attempt) {
        rig.clock.advance(c::milliseconds(100));
        Tick(rig.robot);
        rig.clock.advance(c::milliseconds(700));
        Tick(rig.robot);
    }
    const bool capped = rig.hw.turn_writes == 3 &&
                        rig.hw.last_motion() == MotionCommand::kStop;
    rig.clock.advance(c::seconds(10));
    Tick(rig.robot);
    const bool waits = rig.hw.turn_writes == 3 &&
                       rig.hw.last_motion() == MotionCommand::kStop;
    rig.robot.Post(Distance(30));  // hysteresis band: still not clear
    Tick(rig.robot);
    const bool band_stops = rig.hw.last_motion() == MotionCommand::kStop;
    rig.robot.Post(Distance(36));
    Tick(rig.robot);
    const bool resumes = rig.hw.last_motion() == MotionCommand::kPatrol;
    Check(patrol && pause && first_turn && no_stream && turn_done && capped &&
              waits && band_stops && resumes,
          "P1-T12",
          "one timed turn (no stream), max 3 attempts, patrol only above 35 cm");
}

void HYST01() {
    // P1-R09: TELEOP hysteresis must block forward only; backing/turning at
    // 20-35 cm stays allowed. IDLE keeps the 25-35 cm patrol stop band.
    Rig rig;
    rig.robot.Post(Connect());
    Tick(rig.robot);
    rig.robot.Post(Distance(30));
    Tick(rig.robot);

    rig.robot.Post(Motion(MotionCommand::kBack));
    Tick(rig.robot);
    const bool back_30 = rig.hw.last_motion() == MotionCommand::kBack;

    rig.robot.Post(Distance(20));
    Tick(rig.robot);
    const bool back_20 = rig.hw.last_motion() == MotionCommand::kBack;

    rig.robot.Post(Motion(MotionCommand::kLeft));
    Tick(rig.robot);
    const bool left_20 = rig.hw.last_motion() == MotionCommand::kLeft;

    rig.robot.Post(Distance(30));
    Tick(rig.robot);
    rig.robot.Post(Motion(MotionCommand::kForward));
    Tick(rig.robot);
    const bool forward_30 = rig.hw.last_motion() == MotionCommand::kForward;

    rig.robot.Post(Distance(20));
    Tick(rig.robot);
    const bool forward_stopped = rig.hw.last_motion() == MotionCommand::kStop;

    rig.robot.Post(Motion(MotionCommand::kForward));
    Tick(rig.robot);
    const bool forward_blocked = rig.hw.last_motion() == MotionCommand::kStop;

    rig.robot.Post(Motion(MotionCommand::kBack));
    Tick(rig.robot);
    rig.robot.Post(Distance(15));
    Tick(rig.robot);
    const bool back_15 = rig.hw.last_motion() == MotionCommand::kBack;

    rig.robot.Post(Distance(36));
    Tick(rig.robot);
    const bool clear_36 = rig.hw.last_motion() == MotionCommand::kBack;

    Check(back_30 && back_20 && left_20 && forward_30 && forward_stopped &&
              forward_blocked && back_15 && clear_36,
          "P1-HYST-TELEOP",
          "TELEOP blocks forward only; reverse/turn remain usable in the band");
}

// ---- Phase 4: lid animation driven by the FSM clock ----

void LID01() {
    Rig rig;
    const bool boot_closed = rig.hw.last_lid() == LidMode::kClosed;
    rig.robot.Post(Present());
    Tick(rig.robot);  // MOCKING, request 1
    const bool open_on_mock = rig.hw.last_lid() == LidMode::kOpen;
    rig.clock.advance(c::seconds(2));  // no PLAYING yet: lid must stay still
    Tick(rig.robot);
    const bool still_open = rig.hw.last_lid() == LidMode::kOpen;
    rig.robot.Post(Playing(99));  // stale request id
    Tick(rig.robot);
    rig.clock.advance(c::milliseconds(300));
    Tick(rig.robot);
    const bool stale_ignored = rig.hw.last_lid() == LidMode::kOpen;
    rig.robot.Post(Playing(1));
    Tick(rig.robot);
    rig.clock.advance(c::milliseconds(300));
    Tick(rig.robot);
    const bool toggled_closed = rig.hw.last_lid() == LidMode::kClosed;
    rig.clock.advance(c::milliseconds(300));
    Tick(rig.robot);
    const bool toggled_open = rig.hw.last_lid() == LidMode::kOpen;
    Check(boot_closed && open_on_mock && still_open && stale_ignored &&
              toggled_closed && toggled_open,
          "P4-T02",
          "lid opens on MOCKING, toggles only while PLAYING (300 ms)");
}

struct MouthHardware : CountingHardware {
    std::vector<int> pcts;
    void SetLidPercent(int pct) override {
        pcts.push_back(pct);
        lid = pct >= 50 ? LidMode::kOpen : LidMode::kClosed;
    }
};

void MOUTH01() {
    // Animator: bounded, varied, has breath pauses, deterministic per seed.
    MouthConfig cfg;
    auto run = [&](std::uint32_t seed) {
        MouthAnimator m(cfg, seed);
        std::vector<int> out;
        FakeClock clk;
        m.Start(clk.t);
        for (int i = 0; i < 500; ++i) {  // 5 s at 10 ms
            const int p = m.Next(clk.t);
            if (p >= 0) out.push_back(p);
            clk.advance(c::milliseconds(10));
        }
        return out;
    };
    const std::vector<int> a = run(7);
    const std::vector<int> b = run(7);
    bool in_range = !a.empty();
    int zeros = 0, peaks_ok = 0;
    std::set<int> distinct(a.begin(), a.end());
    for (int p : a) {
        in_range = in_range && p >= 0 && p <= 100;
        if (p == 0) ++zeros;
        if (p >= cfg.open_min_pct) ++peaks_ok;
    }
    Check(in_range && zeros >= 1 && peaks_ok >= 5 && distinct.size() >= 6 && a == b,
          "P4-MOUTH-ANIM", "bounded, varied, pauses present, deterministic per seed");
}

void MOUTH02() {
    // FSM: mouth moves only while PLAYING, and every exit ends CLOSED.
    MouthHardware hw;
    FakeClock clock;
    ControllerConfig mcfg;
    mcfg.take_hold = c::seconds(0);  // old speak-once ending (lid closes at done)
    RobotController robot(hw, mcfg, [&clock] { return clock.t; });
    robot.Post(Present());
    Tick(robot);
    clock.advance(c::seconds(1));
    Tick(robot);
    const bool still_before_playing = hw.pcts.empty();
    robot.Post(Playing(1));
    for (int i = 0; i < 40; ++i) {  // 2 s
        clock.advance(c::milliseconds(50));
        Tick(robot);
    }
    const std::set<int> distinct(hw.pcts.begin(), hw.pcts.end());
    const bool moved = distinct.size() >= 4;
    // 250 %/s * 50 ms tick = 12.5 % max per step: no slamming between syllables.
    int max_jump = 0;
    for (std::size_t i = 1; i < hw.pcts.size(); ++i)
        max_jump = std::max(max_jump, std::abs(hw.pcts[i] - hw.pcts[i - 1]));
    Check(max_jump <= 14, "P4-MOUTH-SLEW", "lid step per 50 ms tick is rate-limited");
    robot.Post(Done(1));
    Tick(robot);
    const std::size_t n_after_done = hw.pcts.size();
    clock.advance(c::seconds(1));
    Tick(robot);
    Check(still_before_playing && moved && hw.lid == LidMode::kClosed &&
              hw.pcts.size() == n_after_done,
          "P4-MOUTH-FSM", "mouth animates only while PLAYING and ends CLOSED");
}

void LID02() {
    Rig rig;
    rig.robot.Post(Present());
    Tick(rig.robot);
    rig.robot.Post(Playing(1));
    Tick(rig.robot);
    rig.clock.advance(c::milliseconds(300));
    Tick(rig.robot);
    const bool speaking = rig.hw.last_lid() == LidMode::kClosed;
    rig.robot.Post(Connect());  // takeover while the lid animates
    Tick(rig.robot);
    const bool takeover_closed = rig.robot.state() == RobotState::kTeleop &&
                                 rig.hw.last_lid() == LidMode::kClosed;
    rig.robot.Post(Done(1));  // stale completion must not reopen the lid
    Tick(rig.robot);
    const bool stale_after = rig.hw.last_lid() == LidMode::kClosed;
    Check(speaking && takeover_closed && stale_after, "P4-T15",
          "takeover closes the lid and stale completion cannot reopen it");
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

void OBS_MOCK01() {
    // P4-T13: obstacle during MOCKING keeps motor STOP (no avoidance turn/patrol).
    CountRig rig;
    rig.robot.Post(Distance(50));
    Tick(rig.robot);
    rig.robot.Post(Present());
    Tick(rig.robot);
    const bool stopped_on_mock = rig.robot.state() == RobotState::kMocking &&
                                 rig.hw.last_motion() == MotionCommand::kStop;
    rig.robot.Post(Distance(15));
    Tick(rig.robot);
    rig.clock.advance(c::milliseconds(200));
    Tick(rig.robot);
    const bool no_turn_while_mocking = rig.hw.turn_writes == 0 &&
                                       rig.hw.last_motion() == MotionCommand::kStop;
    rig.robot.Post(Done(1));
    Tick(rig.robot);
    rig.robot.Post(Distance(50));
    Tick(rig.robot);
    const bool stopped_in_cooldown = rig.robot.state() == RobotState::kCooldown &&
                                     rig.hw.last_motion() == MotionCommand::kStop;
    Check(stopped_on_mock && no_turn_while_mocking && stopped_in_cooldown,
          "P4-T13", "obstacle during MOCKING/COOLDOWN never triggers patrol or turn");
}

void LID_RANGE01() {
    // P4-T14: lid angles are clamped to the calibrated safe range.
    SerialConfig cfg;
    cfg.lid_safe_min_deg = 25;
    cfg.lid_safe_max_deg = 75;
    cfg.lid_closed_deg = 10;  // below min -> 25
    cfg.lid_open_deg = 120;   // above max -> 75
    const bool ok = ClampLidAngle(cfg.lid_closed_deg, cfg) == 25 &&
                    ClampLidAngle(cfg.lid_open_deg, cfg) == 75 &&
                    ClampLidAngle(50, cfg) == 50 &&
                    ClampLidAngle(-20, cfg) == 25 &&
                    ClampLidAngle(200, cfg) == 75;
    Check(ok, "P4-T14", "lid commands stay clamped within calibrated safe range");
}

void PROTO01() {
    // Phase 5 binary protocol: frame build/parse round-trip, noise resync, CRC.
    std::uint8_t buf[esp32::kFrameOverhead + esp32::kMaxPayload]{};
    esp32::FrameParser parser;

    esp32::TelemetryPayload tlm{};
    tlm.t_ms = 12345;
    tlm.yaw = -42.5f;
    tlm.dist_cm = 27.25f;
    tlm.motor_l = 150;
    tlm.motor_r = -110;
    tlm.servo_deg = 20;
    tlm.flags = esp32::kFlagImuOk;

    const std::size_t n_tlm = esp32::BuildFrame(buf, esp32::kTelemetry, 7, &tlm,
                                                sizeof(tlm));
    // Prepend boot text and repeated 0xAA sync bytes before the real frame.
    const std::uint8_t prefix[] = {'#', ' ', 'o', 'k', '\n', 0xAA, 0xAA};
    for (std::uint8_t b : prefix) parser.Feed(b);
    bool got_tlm = false;
    for (std::size_t i = 0; i < n_tlm; ++i) {
        if (parser.Feed(buf[i])) got_tlm = true;
    }
    esp32::TelemetryPayload decoded{};
    if (got_tlm && parser.len() == sizeof(decoded)) {
        std::memcpy(&decoded, parser.payload(), sizeof(decoded));
    }
    const bool tlm_ok = got_tlm && parser.type() == esp32::kTelemetry &&
                        parser.seq() == 7 && decoded.t_ms == 12345 &&
                        decoded.dist_cm == 27.25f && decoded.motor_l == 150 &&
                        decoded.motor_r == -110 && decoded.servo_deg == 20;

    // Zero-length CMD_STOP round-trip + CRC error rejection.
    const std::size_t n_stop = esp32::BuildFrame(buf, esp32::kCmdStop, 8, nullptr, 0);
    bool got_stop = false;
    for (std::size_t i = 0; i < n_stop; ++i) {
        if (parser.Feed(buf[i])) got_stop = true;
    }
    const bool stop_ok = got_stop && parser.type() == esp32::kCmdStop &&
                         parser.len() == 0 && parser.seq() == 8;

    esp32::CmdServoPayload srv{65};
    const std::size_t n_srv = esp32::BuildFrame(buf, esp32::kCmdServo, 9, &srv,
                                                sizeof(srv));
    buf[n_srv - 1] ^= 0x01;  // corrupt CRC high byte
    bool got_bad = false;
    for (std::size_t i = 0; i < n_srv; ++i) {
        if (parser.Feed(buf[i])) got_bad = true;
    }
    const bool crc_rejected = !got_bad && parser.crc_errors() == 1 &&
                              parser.ok() == 2;

    Check(tlm_ok && stop_ok && crc_rejected, "P5-PROTO",
          "ESP32 frame round-trip, AA sync recovery, and CRC16 rejection");
}

void SESS01() {
    // Phase 1.5: single-driver claim, seq validation, motion & session leases.
    ControllerSessions sessions("secret-token",
                                SessionConfig{c::milliseconds(60),
                                              c::milliseconds(140)});
    std::string sid1, sid2, err;
    const bool wrong_tok =
        sessions.Claim("bad", sid2) == ControllerSessions::ClaimResult::kWrongToken;
    const bool claimed =
        sessions.Claim("secret-token", sid1) == ControllerSessions::ClaimResult::kClaimed;
    const bool busy =
        sessions.Claim("secret-token", sid2) == ControllerSessions::ClaimResult::kBusy;

    const bool bad_cmd = !sessions.Control(sid1, 1, "FLY", err);
    const bool fwd1 = sessions.Control(sid1, 1, "FORWARD", err);
    const bool dup_seq = !sessions.Control(sid1, 1, "FORWARD", err);

    // Wait 40 ms (< 60 ms motion lease) and refresh: lease must stay alive.
    std::this_thread::sleep_for(c::milliseconds(40));
    const bool fwd2 = sessions.Control(sid1, 2, "FORWARD", err);
    std::this_thread::sleep_for(c::milliseconds(40));
    const auto sig_fresh = sessions.Tick();
    const bool kept_alive = sig_fresh.empty();

    // Stop refreshing for > 60 ms (while heartbeating) -> motion lease expires.
    std::this_thread::sleep_for(c::milliseconds(70));
    const bool hb_ok = sessions.Heartbeat(sid1);
    const auto sig_motion = sessions.Tick();
    const bool motion_expired =
        sig_motion.size() == 1 &&
        sig_motion[0] == SessionSignal::kMotionLeaseExpired;

    // Stop heartbeats for > 140 ms -> session lease expires.
    std::this_thread::sleep_for(c::milliseconds(160));
    const auto sig_sess = sessions.Tick();
    const bool sess_expired =
        sig_sess.size() == 1 &&
        sig_sess[0] == SessionSignal::kSessionExpired && !sessions.HasActive();

    Check(wrong_tok && claimed && busy && bad_cmd && fwd1 && dup_seq &&
              fwd2 && kept_alive && hb_ok && motion_expired && sess_expired,
          "P1.5-SESS", "session claim, seq guard, motion lease refresh, and timeouts");
}

void WriteAudioShm(const std::string& path, std::uint32_t completed_id,
                   ShmAudioStatus status) {
    const int fd = ::open(path.c_str(), O_RDWR);
    if (fd < 0) return;
    ::flock(fd, LOCK_EX);
    const std::uint32_t st = static_cast<std::uint32_t>(status);
    ::pwrite(fd, &completed_id, sizeof(completed_id), shm_off::kAudioCompletedId);
    ::pwrite(fd, &st, sizeof(st), shm_off::kAudioStatus);
    ::flock(fd, LOCK_UN);
    ::close(fd);
}

void SAY01() {
    // Phase 4: manual `say <id>` vs `say recorded` + BUSY + PLAYING/DONE + cancel.
    const std::string shm_path =
        "/tmp/trashtalk_test_shm_" + std::to_string(::getpid());
    std::remove(shm_path.c_str());

    std::string err;
    auto bus = SharedBus::Create(shm_path, err);
    if (!bus) {
        Check(false, "P4-SAY", ("SharedBus::Create failed: " + err).c_str());
        return;
    }

    MockHardware hw;
    FakeClock clock;
    RobotController robot(hw, ControllerConfig{}, [&] { return clock.t; });
    ClipManifest clips = {
        {1, {"clip1.wav", 1000}},
        {2, {"clip2.wav", 1500}},
        {3, {"clip3.wav", 2000}},
    };
    ShuffleBag bag({1, 2, 3}, [](std::size_t n) { return n - 1; });
    ShmBridge bridge(robot, hw, *bus, bag, clips);
    bridge.AttachMockStartHook();

    const bool rejected_idle = !bridge.Say(2, err);

    robot.Post(Connect());
    bridge.Tick();
    robot.Post(Motion(MotionCommand::kForward));
    bridge.Tick();
    const bool moving_fwd = hw.last_motion() == MotionCommand::kForward;

    // P4-T11: explicit say <id> stops motion and leaves the shuffle bag untouched.
    const bool say_ok = bridge.Say(2, err);
    const bool lock_set = robot.manual_speech_active();
    bridge.Tick();
    const bool stopped_on_say = hw.last_motion() == MotionCommand::kStop;
    const bool bag_untouched = bag.remaining() == 3;

    // P4-T12: overlapping say rejected as BUSY.
    std::string busy_err;
    const bool busy_rejected = !bridge.Say(3, busy_err) && busy_err == "BUSY";

    // Playing status animates lid; completion closes lid and unlocks next say.
    const std::uint32_t req1 = bus->Read().at(shm_off::kAudioRequestId);
    WriteAudioShm(shm_path, 0, ShmAudioStatus::kPlaying);
    bridge.Tick();
    const bool lid_opened_on_play = hw.last_lid() == LidMode::kOpen;
    WriteAudioShm(shm_path, req1, ShmAudioStatus::kDone);
    bridge.Tick();
    const bool lid_closed_on_done = hw.last_lid() == LidMode::kClosed;
    const bool lock_cleared = !robot.manual_speech_active();

    // P4-T10: say recorded draws from the bag; canceling returns it to the bag.
    const bool rec_ok = bridge.SayRecorded(err);
    bridge.Tick();
    const std::uint32_t req2 = bus->Read().at(shm_off::kAudioRequestId);
    const bool bag_drew_one = bag.remaining() == 2;
    WriteAudioShm(shm_path, req1, ShmAudioStatus::kPlaying);
    bridge.Tick();
    robot.Post(Disconnect());
    bridge.Tick();
    const ShmSnapshot after_disc = bus->Read();
    const bool canceled_on_disc =
        robot.state() == RobotState::kIdle &&
        after_disc.at(shm_off::kAudioCancelId) == req2 &&
        hw.last_lid() == LidMode::kClosed;
    const bool bag_returned = bag.remaining() == 3;

    bus.reset();
    std::remove(shm_path.c_str());

    Check(rejected_idle && moving_fwd && say_ok && lock_set &&
              stopped_on_say && bag_untouched && busy_rejected &&
              lid_opened_on_play && lid_closed_on_done && lock_cleared &&
              rec_ok && bag_drew_one && canceled_on_disc && bag_returned,
          "P4-SAY",
          "say <id> preserves bag, BUSY guard, lid animation, and say recorded");
}

void SAY_LOCK01() {
    // Phase 4 §8: manual speech blocks driving by default, but still issues
    // one initial STOP. With the config override, driving is allowed after it.
    ControllerConfig locked_cfg;
    locked_cfg.allow_motion_during_manual_speech = false;
    {
        MockHardware hw;
        FakeClock clock;
        RobotController robot(hw, locked_cfg, [&] { return clock.t; });
        robot.Post(Connect());
        Tick(robot);
        robot.Post(Motion(MotionCommand::kForward));
        Tick(robot);
        const bool moving = hw.last_motion() == MotionCommand::kForward;

        robot.SetManualSpeechActive(true);
        const bool stopped_on_speech = hw.last_motion() == MotionCommand::kStop;
        robot.Post(Motion(MotionCommand::kLeft));
        Tick(robot);
        const bool blocked = hw.last_motion() == MotionCommand::kStop;
        robot.Post(Motion(MotionCommand::kStop));
        Tick(robot);
        const bool stop_allowed = hw.last_motion() == MotionCommand::kStop;

        robot.SetManualSpeechActive(false);
        robot.Post(Motion(MotionCommand::kLeft));
        Tick(robot);
        const bool reenabled = hw.last_motion() == MotionCommand::kLeft;

        Check(moving && stopped_on_speech && blocked && stop_allowed && reenabled,
              "P4-SAY-LOCK",
              "manual speech blocks motion by default and re-enables after it ends");
    }

    ControllerConfig free_cfg;
    free_cfg.allow_motion_during_manual_speech = true;
    {
        MockHardware hw;
        FakeClock clock;
        RobotController robot(hw, free_cfg, [&] { return clock.t; });
        robot.Post(Connect());
        Tick(robot);
        robot.Post(Motion(MotionCommand::kForward));
        Tick(robot);
        robot.SetManualSpeechActive(true);
        const bool initial_stop = hw.last_motion() == MotionCommand::kStop;
        robot.Post(Motion(MotionCommand::kForward));
        Tick(robot);
        const bool allowed = hw.last_motion() == MotionCommand::kForward;
        Check(initial_stop && allowed, "P4-SAY-LOCK-CFG",
              "allow_motion_during_manual_speech still issues the initial STOP");
    }
}

void CFG02() {
    // motion section: shipped file loads, bad values rejected, save/load round-trip.
    RobotSettings st;
    std::string err;
    const bool shipped = LoadRobotSettings("config/robot_settings.json", st, err);
    const bool set_ok = SetRobotSettingByKey(st, "motion.heading_kp", "2.5", err) &&
                        SetRobotSettingByKey(st, "closed_loop", "false", err) &&
                        SetRobotSettingByKey(st, "mouth.open_max_pct", "80", err) &&
                        SetRobotSettingByKey(st, "mouth.enabled", "false", err) &&
                        SetRobotSettingByKey(st, "rate_from_yaw", "false", err) &&
                        SetRobotSettingByKey(st, "gyro_scale", "30", err) &&
                        SetRobotSettingByKey(st, "avoid_back_ms", "500", err) &&
                        SetRobotSettingByKey(st, "sonar_to_fsm", "false", err) &&
                        SetRobotSettingByKey(st, "invert_motors", "true", err);
    RobotSettings before = st;
    const bool bad = !SetRobotSettingByKey(st, "yaw_sign", "0.5", err) &&
                     !SetRobotSettingByKey(st, "imu_fwd_axis", "3", err) &&
                     !SetRobotSettingByKey(st, "motion.nope", "1", err) &&
                     !SetRobotSettingByKey(st, "mouth.open_min_pct", "95", err) &&  // > max 80
                     !SetRobotSettingByKey(st, "mouth.pause_every", "0", err) &&
                     st.motion.ctl.yaw_sign == before.motion.ctl.yaw_sign;
    const std::string path = "/tmp/trashtalk_cfg2_" + std::to_string(::getpid()) + ".json";
    RobotSettings back;
    const bool rt = SaveRobotSettings(path, st, err) && LoadRobotSettings(path, back, err) &&
                    back.motion.ctl.heading_kp == 2.5f && !back.motion.ctl.closed_loop &&
                    back.motion.ctl.yaw_sign == -1.0f && back.motion.est.stall_time_s == 0.7f &&
                    back.mouth.open_max_pct == 80 && !back.mouth.enabled &&
                    !back.motion.ctl.rate_from_yaw && back.motion.ctl.gyro_scale == 30.0f &&
                    back.controller.avoid_back.count() == 500 && !back.serial.sonar_to_fsm && back.serial.invert_motors;
    std::remove(path.c_str());
    Check(shipped && set_ok && bad && rt, "P5-MOTION-CFG", err.c_str());
}

void MANIFEST01() {
    // Quoted names with commas (what convert_audio.py writes) must load in C++ too,
    // otherwise no clip is ever requested: no audio and no mouth animation.
    const std::string path = "/tmp/trashtalk_clips_" + std::to_string(::getpid()) + ".csv";
    {
        std::ofstream out(path, std::ios::trunc);
        out << "id,file,duration_ms\n"
            << "# comment line\n"
            << "6,\"ElevenLabs_17_Putra - Smooth, Clear and Engaging_v4.wav\",2508\n"
            << "4,\"Ew, Brother, Ew! What's That Meme.wav\",11633\n"
            << "5,untitled3_13.wav,2508\n"
            << "7,\"say \"\"hi\"\".wav\",900\n"
            << "8,a#b.wav,100\n";
    }
    std::string err;
    const ClipManifest m = LoadClipManifest(path, err);
    const bool ok = m.size() == 5 && err.empty() &&
                    m.at(6).file == "ElevenLabs_17_Putra - Smooth, Clear and Engaging_v4.wav" &&
                    m.at(6).duration_ms == 2508 &&
                    m.at(4).file == "Ew, Brother, Ew! What's That Meme.wav" &&
                    m.at(4).duration_ms == 11633 && m.at(5).file == "untitled3_13.wav" &&
                    m.at(7).file == "say \"hi\".wav" && m.at(8).file == "a#b.wav";
    {
        std::ofstream out(path, std::ios::trunc);
        out << "id,file,duration_ms\n1,only_two_columns.wav\n";
    }
    std::string err2;
    const bool bad_rejected = LoadClipManifest(path, err2).empty() && !err2.empty();
    std::remove(path.c_str());
    Check(ok && bad_rejected, "P3-MANIFEST-CSV",
          (err + " / " + err2).c_str());
}

void CFG01() {
    // Comment-tolerant JSON load, validation, key update, atomic save, reload.
    const std::string path =
        "/tmp/trashtalk_cfg_" + std::to_string(::getpid()) + ".json";
    const std::string tmp_path = path + ".tmp";
    std::remove(path.c_str());
    std::remove(tmp_path.c_str());
    {
        std::ofstream out(path, std::ios::trunc);
        out << "{\n"
            << "  // comment-tolerant loader\n"
            << "  \"controller\": {\n"
            << "    \"obstacle_threshold_cm\": 30,  # inline comment\n"
            << "    \"resume_clear_cm\": 40\n"
            << "  },\n"
            << "  \"serial\": {\n"
            << "    \"device\": \"/dev/null\",\n"
            << "    \"lid_open_deg\": 75\n"
            << "  },\n"
            << "  \"bridge\": {}\n"
            << "}\n";
    }

    RobotSettings cfg;
    std::string err;
    const bool loaded = LoadRobotSettings(path, cfg, err);
    const bool loaded_values = loaded && cfg.controller.obstacle_threshold_cm == 30 &&
                               cfg.controller.resume_clear_cm == 40 &&
                               cfg.serial.device == "/dev/null" &&
                               cfg.serial.lid_open_deg == 75;

    const bool set_ok = SetRobotSettingByKey(cfg, "lid_open_deg", "70", err);
    const bool saved = SaveRobotSettings(path, cfg, err);
    RobotSettings reloaded;
    const bool reloaded_ok = LoadRobotSettings(path, reloaded, err);
    const bool round_trip = set_ok && saved && reloaded_ok &&
                            reloaded.serial.lid_open_deg == 70;

    {
        std::ofstream out(path, std::ios::trunc);
        out << "{\"controller\":{}} trailing-junk\n";
    }
    RobotSettings trailing;
    const bool reject_trailing = !LoadRobotSettings(path, trailing, err);

    RobotSettings bad = cfg;
    const bool reject_baud = !SetRobotSettingByKey(bad, "baud", "12345", err);
    const bool reject_threshold =
        !SetRobotSettingByKey(bad, "obstacle_threshold_cm", "10", err);
    const bool reject_lid = !SetRobotSettingByKey(bad, "lid_open_deg", "121", err);
    const bool reject_unknown = !SetRobotSettingByKey(bad, "not_a_key", "1", err);
    RobotSettings invalid_save = cfg;
    invalid_save.serial.baud = 12345;
    const bool reject_save = !SaveRobotSettings(path, invalid_save, err);

    std::remove(path.c_str());
    std::remove(tmp_path.c_str());

    Check(loaded_values && round_trip && reject_trailing && reject_baud &&
              reject_threshold && reject_lid && reject_unknown && reject_save,
          "CFG01",
          "config load/save round-trip with comments, trailing check, bounds");
}

void ZERO01() {
    // Link-up sends RESET_YAW and averages a still, biased IMU into the biases.
    int master = ::posix_openpt(O_RDWR | O_NOCTTY);
    if (master < 0 || ::grantpt(master) != 0 || ::unlockpt(master) != 0) {
        Check(false, "P5-IMU-ZERO", "cannot create pseudo-terminal");
        return;
    }
    SerialConfig cfg;
    cfg.device = ::ptsname(master);
    MotionSettings ms;
    ms.imu_zero_ms = 60;
    Esp32Hardware esp(cfg, ms);
    esp.SetMotion(MotionCommand::kPatrol);  // the FSM asks to drive right away
    for (int i = 0; i < 10; ++i) {
        esp32::TelemetryPayload tlm{};
        tlm.t_ms = 50u * (i + 1);
        tlm.yaw = i == 0 ? 150.0f : 0.0f;  // stale yaw, then the reset takes effect
        tlm.dist_cm = 80.0f;
        tlm.gz = 0.5f;  // gyro bias to learn
        tlm.flags = esp32::kFlagImuOk;
        std::uint8_t frame[esp32::kFrameOverhead + sizeof(tlm)];
        const std::size_t n = esp32::BuildFrame(frame, esp32::kTelemetry, 1, &tlm, sizeof(tlm));
        const bool wrote = ::write(master, frame, n) == static_cast<ssize_t>(n);
        (void)wrote;
        esp.Tick();
        std::this_thread::sleep_for(std::chrono::milliseconds(15));
    }
    ::fcntl(master, F_SETFL, ::fcntl(master, F_GETFL, 0) | O_NONBLOCK);
    std::uint8_t rx[1024];
    const ssize_t got = ::read(master, rx, sizeof(rx));
    esp32::FrameParser parser;
    bool reset_seen = false;
    esp32::CmdMotorPayload motor{};
    for (ssize_t i = 0; i < got; ++i) {
        if (!parser.Feed(rx[i])) continue;
        if (parser.type() == esp32::kCmdResetYaw) reset_seen = true;
        if (parser.type() == esp32::kCmdMotor && parser.len() == sizeof(motor))
            std::memcpy(&motor, parser.payload(), sizeof(motor));
    }
    Check(motor.left > 0 && motor.left == motor.right, "P5-ZERO-NO-SPIN",
          ("after zeroing drive straight, got " + std::to_string(motor.left) + "/" +
           std::to_string(motor.right)).c_str());
    const float bias = esp.controller().estimator().gyro_bias(2);
    Check(reset_seen && std::fabs(bias - 0.5f) < 0.01f, "P5-IMU-ZERO",
          ("gyro bias " + std::to_string(bias)).c_str());
    ::close(master);
}

void LINK01() {
    // The firmware boots at 90 deg. Even if C++ last commanded OPEN, the next
    // telemetry-driven link-up must send the configured CLOSED angle.
    SerialConfig defaults;
    const bool open_default = defaults.lid_open_deg == 80;
    const bool baud_supported = IsSupportedSerialBaud(115200) &&
                                !IsSupportedSerialBaud(12345);

    int master = ::posix_openpt(O_RDWR | O_NOCTTY);
    if (master < 0 || ::grantpt(master) != 0 || ::unlockpt(master) != 0) {
        Check(false, "P5-LINK-CLOSED", "cannot create pseudo-terminal");
        return;
    }
    const std::string slave_name = ::ptsname(master);

    SerialConfig cfg;
    cfg.device = slave_name;
    cfg.lid_closed_deg = 25;
    cfg.lid_open_deg = 80;
    Esp32Hardware esp(cfg);
    esp.SetLid(LidMode::kOpen);  // link is down: no frame yet

    esp32::TelemetryPayload tlm{};
    tlm.t_ms = 1;
    tlm.dist_cm = 50.0f;
    tlm.servo_deg = 90;
    tlm.flags = esp32::kFlagImuOk;
    std::uint8_t frame[esp32::kFrameOverhead + sizeof(tlm)];
    const std::size_t n =
        esp32::BuildFrame(frame, esp32::kTelemetry, 1, &tlm, sizeof(tlm));
    const bool wrote = ::write(master, frame, n) == static_cast<ssize_t>(n);

    esp.Tick();
    const bool link_up = wrote && esp.link_up() &&
                         esp.last_lid() == LidMode::kClosed;

    ::fcntl(master, F_SETFL, ::fcntl(master, F_GETFL, 0) | O_NONBLOCK);
    std::uint8_t rx[512];
    const ssize_t got = ::read(master, rx, sizeof(rx));
    esp32::FrameParser parser;
    bool servo_seen = false;
    int servo_deg = -1;
    if (got > 0) {
        for (ssize_t i = 0; i < got; ++i) {
            if (!parser.Feed(rx[i])) continue;
            if (parser.type() == esp32::kCmdServo &&
                parser.len() == sizeof(esp32::CmdServoPayload)) {
                esp32::CmdServoPayload payload{};
                std::memcpy(&payload, parser.payload(), sizeof(payload));
                servo_seen = true;
                servo_deg = payload.deg;
            }
        }
    }

    // Reversed front: logical left=100 right=60 goes out as -60 / -100.
    cfg.invert_motors = true;
    esp.UpdateConfig(cfg);
    esp.SendCalibrationMotor(100, 60);
    const ssize_t got2 = ::read(master, rx, sizeof(rx));
    esp32::CmdMotorPayload motor{};
    for (ssize_t i = 0; i < got2; ++i) {
        if (parser.Feed(rx[i]) && parser.type() == esp32::kCmdMotor &&
            parser.len() == sizeof(motor)) {
            std::memcpy(&motor, parser.payload(), sizeof(motor));
        }
    }
    Check(motor.left == -60 && motor.right == -100, "P5-INVERT",
          "invert_motors negates and swaps the sides");

    ::close(master);
    Check(open_default && baud_supported && link_up && servo_seen &&
              servo_deg == cfg.lid_closed_deg,
          "P5-LINK-CLOSED",
          "link-up forces CLOSED after OPEN; baud map and 80 deg default");
}

}  // namespace

void TAKE01() {
    // Talk until the trash is taken, then hold the lid OPEN take_hold, then resume.
    MockHardware hw;
    FakeClock clock;
    ControllerConfig cfg = LegacyLidConfig();
    cfg.take_hold = c::seconds(5);
    RobotController r(hw, cfg, [&] { return clock.t; });
    r.Post(Present());
    Tick(r);
    r.Post(Done(1));
    Tick(r);
    const bool repeats = r.state() == RobotState::kMocking;  // still there -> next clip
    r.Post(Absent());
    r.Post(Done(2));
    Tick(r);
    const bool holding = r.state() == RobotState::kCooldown && hw.last_lid() == LidMode::kOpen;
    clock.advance(c::milliseconds(4900));
    Tick(r);
    const bool still_open = r.state() == RobotState::kCooldown && hw.last_lid() == LidMode::kOpen;
    clock.advance(c::milliseconds(200));
    Tick(r);
    const bool resumed = r.state() == RobotState::kIdle && hw.last_lid() == LidMode::kClosed;
    Check(repeats && holding && still_open && resumed, "TAKE01",
          "repeat while present; lid open 5 s after taken; then idle + closed");
}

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
    T11();
    T12();
    AVOID02();
    AVOID03();
    HYST01();
    LID01();
    LID02();
    SHUF01();
    SHUF02();
    HOOK01();
    OBS_MOCK01();
    LID_RANGE01();
    PROTO01();
    LINK01();
    ZERO01();
    MOUTH01();
    MOUTH02();
    TAKE01();
    SESS01();
    SAY01();
    SAY_LOCK01();
    CFG01();
    CFG02();
    MANIFEST01();
    std::cout << "\n" << g_failures << " failure(s)\n";
    return g_failures == 0 ? 0 : 1;
}
