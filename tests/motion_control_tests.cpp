// Host tests for the Pi-side closed loop (src/motion_control.cpp) against a
// differential-drive physics model: right motor 15% weaker, IMU noise,
// wheel vibration, a wall. The loop runs exactly like on the robot: one
// control step per 20 Hz telemetry frame, PWM applied ~10 ms later (USB +
// ESP32 loop latency), DMP yaw with its clockwise-positive sign.
//
// Build: g++ -std=c++17 -O2 -Iinclude -o build/motion_control_tests
//          tests/motion_control_tests.cpp src/motion_control.cpp src/robot_controller.cpp
// (robot_controller.cpp only provides MotionName.)
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <random>
#include <string>

#include "motion_control.hpp"

namespace {

using namespace trashtalk;

int g_failures = 0;

void Check(bool ok, const char* test, const std::string& what) {
    std::printf("%s %s: %s\n", ok ? "PASS" : "FAIL", test, what.c_str());
    if (!ok) ++g_failures;
}

std::string Fmt(const char* f, double a, double b = 0, double c = 0) {
    char s[200];
    std::snprintf(s, sizeof(s), f, a, b, c);
    return s;
}

struct Plant {
    double vl = 0, vr = 0;        // wheel ground speed, m/s
    double x = 0, y = 0, th = 0;  // pose, th rad (+ = CCW)
    double v = 0, a_true = 0, w = 0;
    double kl = 1.00, kr = 0.85;  // right motor 15% weaker
    double vmax = 0.55, tau = 0.15, track = 0.25;
    double load = 1.0;            // < 1 = heavy bin / low battery
    bool wall = false, soft = false;
    double wall_x = 1e9;
    int duty_l = 0, duty_r = 0;   // what the ESP32 applies (CMD_MOTOR)
    double gyro_gain = 1.0;       // 1/30 reproduces the robot's too-small gz
    double acc_lpf = 0;           // DMP accel is filtered on the chip
    std::mt19937 rng{42};
    std::normal_distribution<double> nd{0.0, 1.0};

    double Target(int duty, double k) const {
        const double m = std::abs(duty) / 255.0;
        if (m < 0.2) return 0.0;
        const double s = k * load * vmax * (m - 0.2) / 0.8;
        return duty > 0 ? s : -s;
    }

    void Step(double dt) {
        vl += (Target(duty_l, kl) - vl) * dt / tau;
        vr += (Target(duty_r, kr) - vr) * dt / tau;
        double nv = 0.5 * (vl + vr);
        double nw = (vr - vl) / track;
        const double fwd_x = nv * std::cos(th);
        if (wall && x >= wall_x && fwd_x > 0) {
            const double decel = soft ? 1.5 : 25.0;
            nv = std::max(0.0, v - decel * dt);
            nw = 0;
            vl = vr = nv;  // wheels held by the wall
        }
        a_true = (nv - v) / dt;
        v = nv;
        w = nw;
        th += w * dt;
        x += v * std::cos(th) * dt;
        y += v * std::sin(th) * dt;
        const double k = dt / (1.0 / (2 * M_PI * 20) + dt);  // ~20 Hz on-chip LPF
        acc_lpf += k * (a_true - acc_lpf);
    }

    // What one telemetry frame carries (TrashTalk_esp32 sendTelemetry()).
    ImuSample Sample(double dt) {
        const double spin = (std::fabs(vl) + std::fabs(vr)) / (2 * vmax);  // 0 when stalled
        const double vib = 0.15 * spin;
        ImuSample s;
        s.dt = static_cast<float>(dt);
        s.imu_ok = true;
        double yaw = -th * 180.0 / M_PI;  // DMP yaw: + = clockwise
        while (yaw > 180) yaw -= 360;
        while (yaw < -180) yaw += 360;
        s.yaw_deg = static_cast<float>(yaw);
        s.gyro_dps[0] = static_cast<float>(0.05 * nd(rng) + 2 * vib * nd(rng));
        s.gyro_dps[1] = static_cast<float>(0.05 * nd(rng) + 2 * vib * nd(rng));
        s.gyro_dps[2] = static_cast<float>(gyro_gain * (w * 180 / M_PI) + 0.1 + 0.08 * nd(rng));
        s.lin_acc[0] = static_cast<float>(acc_lpf + 0.015 * nd(rng) + vib * nd(rng));
        s.lin_acc[1] = static_cast<float>(0.015 * nd(rng) + 0.6 * vib * nd(rng));
        s.lin_acc[2] = static_cast<float>(0.015 * nd(rng) + 0.8 * vib * nd(rng));
        return s;
    }
};

struct Rig {
    Plant p;
    MotionController ctl;
    double t = 0;
    SafetyEvent last_event = SafetyEvent::kNone;
    double event_t = -1;

    explicit Rig(MotionControlConfig cfg = {}) : ctl(cfg) {}

    // Runs `secs` of time: 1 kHz physics, a control step every 50 ms whose
    // output reaches the motors 10 ms later.
    void Run(double secs, bool imu_ok = true) {
        const int frames = static_cast<int>(secs / 0.05 + 0.5);
        for (int f = 0; f < frames; ++f) {
            ImuSample s = p.Sample(0.05);
            s.imu_ok = imu_ok;
            SafetyEvent ev;
            const MotorOutput out = ctl.Step(s, &ev);
            if (ev != SafetyEvent::kNone && last_event == SafetyEvent::kNone) {
                last_event = ev;
                event_t = t;
            }
            for (int ms = 0; ms < 50; ++ms) {
                if (ms == 10) { p.duty_l = out.left; p.duty_r = out.right; }
                p.Step(1e-3);
                t += 1e-3;
            }
        }
    }

    double heading_deg() const { return p.th * 180 / M_PI; }
};

void ForwardStraight() {
    Rig open;
    open.ctl.config().closed_loop = false;
    open.Run(1.0);
    open.ctl.SetMotion(MotionCommand::kForward);
    open.Run(4.0);

    Rig rig;
    rig.Run(1.0);  // parked: estimator settles
    rig.ctl.SetMotion(MotionCommand::kForward);
    rig.Run(4.0);
    Check(std::fabs(rig.heading_deg()) < 3.0 && std::fabs(rig.p.y) < 0.10, "forward_heading_hold",
          Fmt("closed loop heading %.1f deg, drift %.1f cm (open loop %.1f deg)", rig.heading_deg(),
              rig.p.y * 100, open.heading_deg()));
    Check(rig.last_event == SafetyEvent::kNone, "forward_no_false_stall",
          SafetyEventName(rig.last_event));
}

void PivotRate(double load, const char* name) {
    Rig rig;
    rig.p.load = load;
    rig.Run(1.0);
    rig.ctl.SetMotion(MotionCommand::kRight);
    rig.Run(1.5);
    const double th0 = rig.p.th;
    rig.Run(1.0);
    const double rate = (rig.p.th - th0) * 180 / M_PI;  // over 1 s
    Check(std::fabs(rate + 90.0) < 10.0, name, Fmt("TURN rate %.1f deg/s (target -90)", rate));
}

// Measured on the robot (2026-12-04): telemetry gz ~30x too small. With the
// default rate_source "yaw" the turn must still hold 90 deg/s (with "gyro" it
// would saturate at full PWM).
void BadGyroScale() {
    Rig rig;
    rig.p.gyro_gain = 1.0 / 30.0;
    rig.Run(1.0);
    rig.ctl.SetMotion(MotionCommand::kRight);
    rig.Run(1.5);
    const double th0 = rig.p.th;
    rig.Run(1.0);
    const double rate = (rig.p.th - th0) * 180 / M_PI;
    Check(std::fabs(rate + 90.0) < 10.0, "turn_rate_gz_30x_small",
          Fmt("TURN rate %.1f deg/s with gz/30 (target -90)", rate));
}

// Avoidance TURN: clockwise by avoid_turn_deg (135), then outputs to 0 and
// turn_done reported once. Also with the robot's too-small gz.
void AngleTurn(double gyro_gain, const char* name) {
    Rig rig;
    rig.p.gyro_gain = gyro_gain;
    rig.Run(1.0);
    const double th0 = rig.p.th;
    rig.ctl.SetMotion(MotionCommand::kTurn);
    bool done = false;
    double t_done = -1;
    for (int i = 0; i < 100 && !done; ++i) {  // max 5 s
        rig.Run(0.05);
        if (rig.ctl.TakeTurnDone()) { done = true; t_done = i * 0.05; }
    }
    rig.Run(1.0);  // coast to rest
    const double turned = (rig.p.th - th0) * 180 / M_PI;
    const MotorOutput o = rig.ctl.last_output();
    Check(done && std::fabs(turned + 135.0) < 8.0 && o.stop() && !rig.ctl.TakeTurnDone(), name,
          Fmt("turned %.1f deg (target -135) in %.2f s, outputs %g", turned, t_done, o.left));
}

void TimedTurnWithoutImu() {
    Rig rig;
    rig.ctl.SetMotion(MotionCommand::kTurn);
    bool done = false;
    for (int i = 0; i < 100 && !done; ++i) {
        rig.Run(0.05, /*imu_ok=*/false);
        done = rig.ctl.TakeTurnDone();
    }
    Check(done && rig.t < 2.0, "turn_timed_without_imu",
          Fmt("done after %.2f s (135/90 = 1.5 s expected)", rig.t));
}

void StopTurnSameTick() {
    Rig rig;
    rig.Run(0.5);
    rig.ctl.SetMotion(MotionCommand::kRight);
    rig.Run(1.0);
    const float pivot_before = rig.ctl.pivot_cmd();
    rig.ctl.SetMotion(MotionCommand::kRight);  // repeated: must not reset the PI
    Check(rig.ctl.motion() == MotionCommand::kRight && rig.ctl.pivot_cmd() == pivot_before,
          "repeat_command_no_reset", "repeated TURN keeps the controller state");
}

void HardWall() {
    Rig rig;
    rig.p.wall = true;
    rig.p.wall_x = 0.8;
    rig.Run(1.0);
    rig.ctl.SetMotion(MotionCommand::kForward);
    rig.Run(6.0);
    Check(rig.last_event == SafetyEvent::kBump || rig.last_event == SafetyEvent::kStall,
          "hard_wall_detected",
          std::string(SafetyEventName(rig.last_event)) + Fmt(" at x=%.2f m, outputs %g/%g",
                                                              rig.p.x, rig.p.duty_l, rig.p.duty_r));
    Check(rig.p.duty_l == 0 && rig.p.duty_r == 0 && rig.ctl.motion() == MotionCommand::kStop,
          "hard_wall_motors_cut", "outputs zero, motion STOP");
}

void SoftWall() {
    Rig rig;
    rig.p.wall = true;
    rig.p.soft = true;
    rig.p.wall_x = 0.8;
    rig.Run(1.0);
    rig.ctl.SetMotion(MotionCommand::kForward);
    double t_hit = -1;
    for (int i = 0; i < 160 && rig.last_event == SafetyEvent::kNone; ++i) {
        rig.Run(0.05);
        if (t_hit < 0 && rig.p.x >= rig.p.wall_x) t_hit = rig.t;
    }
    Check(rig.last_event == SafetyEvent::kStall && t_hit > 0 && rig.event_t - t_hit < 3.0,
          "soft_wall_stall",
          std::string(SafetyEventName(rig.last_event)) +
              Fmt(" %.2f s after contact", t_hit > 0 ? rig.event_t - t_hit : -1));
}

void WrongYawSign() {
    MotionControlConfig cfg;
    cfg.yaw_sign = +1.0f;  // wrong for the DMP yaw: heading hold would spin
    Rig rig(cfg);
    rig.Run(1.0);
    rig.ctl.SetMotion(MotionCommand::kForward);
    rig.Run(4.0);
    Check(rig.ctl.sign_fault() && !rig.ctl.closed_loop_active(), "wrong_yaw_sign_detected",
          Fmt("sign_fault=%g, final heading %.1f deg", rig.ctl.sign_fault(), rig.heading_deg()));
}

void ImuMissingOpenLoop() {
    Rig rig;
    rig.ctl.SetMotion(MotionCommand::kForward);
    rig.Run(1.0, /*imu_ok=*/false);
    const MotorOutput o = rig.ctl.last_output();
    Check(!rig.ctl.closed_loop_active() && o.left == o.right && o.left > 180, "imu_missing_open_loop",
          Fmt("outputs %g/%g", o.left, o.right));
}

void StopCoasts() {
    Rig rig;
    rig.ctl.SetMotion(MotionCommand::kForward);
    rig.Run(1.0);
    rig.ctl.SetMotion(MotionCommand::kStop);
    rig.Run(0.5);
    const MotorOutput o = rig.ctl.last_output();
    Check(o.stop(), "stop_ramps_to_zero", Fmt("outputs %g/%g", o.left, o.right));
}

}  // namespace

int main() {
    ForwardStraight();
    PivotRate(1.0, "turn_rate");
    PivotRate(0.7, "turn_rate_heavy_bin");
    BadGyroScale();
    AngleTurn(1.0, "turn_135_deg");
    AngleTurn(1.0 / 30.0, "turn_135_deg_gz_30x_small");
    TimedTurnWithoutImu();
    StopTurnSameTick();
    HardWall();
    SoftWall();
    WrongYawSign();
    ImuMissingOpenLoop();
    StopCoasts();
    std::printf("%s (%d failure%s)\n", g_failures ? "FAILED" : "ALL PASS", g_failures,
                g_failures == 1 ? "" : "s");
    return g_failures ? 1 : 0;
}
