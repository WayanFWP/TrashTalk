#include "motion_control.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>

namespace trashtalk {
namespace {

float ClampF(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }
int ClampI(int v, int lo, int hi) { return v < lo ? lo : (v > hi ? hi : v); }

float WrapDeg(float a) {
    while (a > 180.0f) a -= 360.0f;
    while (a < -180.0f) a += 360.0f;
    return a;
}

bool IsDrive(MotionCommand m) {
    return m == MotionCommand::kForward || m == MotionCommand::kBack ||
           m == MotionCommand::kPatrol;
}

bool IsPivot(MotionCommand m) {
    return m == MotionCommand::kLeft || m == MotionCommand::kRight ||
           m == MotionCommand::kTurn;
}

}  // namespace

const char* SafetyEventName(SafetyEvent e) {
    switch (e) {
        case SafetyEvent::kNone: return "NONE";
        case SafetyEvent::kBump: return "BUMP";
        case SafetyEvent::kStall: return "STALL";
        case SafetyEvent::kPivotStall: return "PIVOT_STALL";
    }
    return "?";
}

MotionController::MotionController(MotionControlConfig cfg) : cfg_(cfg) {
    VelocityEstimatorConfig& c = est_.config();
    c.fwd_axis = cfg_.fwd_axis;
    c.fwd_sign = cfg_.fwd_sign;
    c.yaw_axis = cfg_.yaw_axis;
    c.yaw_sign = cfg_.gyro_sign;
    c.pwm_max = 255.0f;
    // Telemetry arrives at 20 Hz (not 200 Hz as on the ESP), so the still
    // detector sees fewer samples; the defaults still give 5 samples of hold.
}

void MotionController::SetMotion(MotionCommand m) {
    if (m == cmd_) return;
    cmd_ = m;
    Start(m);
}

void MotionController::Start(MotionCommand m) {
    heading_i_ = rate_i_ = 0.0f;
    heading_corr_ = pivot_cmd_ = 0.0f;
    angle_turn_ = (m == MotionCommand::kTurn);
    turned_ = turn_elapsed_ = 0.0f;
    base_l_ = base_r_ = 0.0f;
    base_speed_ = 0.0f;
    kind_ = Kind::kNone;

    int s = 0;
    switch (m) {
        case MotionCommand::kStop: return;
        case MotionCommand::kForward: s = cfg_.speed_drive;  base_l_ = s;  base_r_ = s;  break;
        case MotionCommand::kBack:    s = cfg_.speed_drive;  base_l_ = -s; base_r_ = -s; break;
        case MotionCommand::kPatrol:  s = cfg_.speed_patrol; base_l_ = s;  base_r_ = s;  break;
        case MotionCommand::kLeft:    s = cfg_.speed_turn;   base_l_ = -s; base_r_ = s;  break;
        case MotionCommand::kRight:
        case MotionCommand::kTurn:    s = cfg_.speed_turn;   base_l_ = s;  base_r_ = -s; break;
    }
    if (IsDrive(m)) {
        kind_ = Kind::kDrive;
        base_speed_ = 0.5f * (base_l_ + base_r_);
        target_heading_ = heading_;  // lock the heading we have now
    } else if (IsPivot(m)) {
        kind_ = Kind::kPivot;
        pivot_dir_ = base_r_ > 0 ? +1 : -1;
        pivot_ff_ = std::fabs(base_r_);
    }
}

void MotionController::Halt() {
    cmd_ = MotionCommand::kStop;
    Start(MotionCommand::kStop);
    out_l_ = out_r_ = 0.0f;
    last_ = MotorOutput{};
}

int MotionController::Wire(float out, int trim) const {
    const int c = static_cast<int>(out * ClampI(trim, 50, 100) / 100.0f);
    const int mag = ClampI(std::abs(c), 0, 255);
    if (mag == 0) return 0;
    const int lo = ClampI(cfg_.min_duty, 0, 254);
    const int d = lo + mag * (255 - lo) / 255;
    return c < 0 ? -d : d;
}

void MotionController::CheckSigns(float dt, float prev_heading) {
    // The DMP yaw and the raw gyro must agree. If they do not, heading hold
    // would be positive feedback (the robot spins). Fall back to open loop.
    if (!have_heading_ || dt <= 0.0f) return;
    const float dyaw = WrapDeg(heading_ - prev_heading) / dt;
    if (std::fabs(gyro_rate_) > 30.0f && std::fabs(dyaw) > 30.0f) {
        if ((gyro_rate_ > 0) != (dyaw > 0)) ++sign_bad_;
        else sign_bad_ = 0;
        if (sign_bad_ >= 6) sign_fault_ = true;
    }
}

void MotionController::HeadingHold(float dt, float* want_l, float* want_r) {
    const float err = WrapDeg(target_heading_ - heading_);  // + = drifted right
    const float p = cfg_.heading_kp * err;
    const float d = -cfg_.heading_kd * rate_;               // derivative on measurement
    float u = p + heading_i_ + d;
    if (std::fabs(u) < cfg_.heading_corr_max || (u > 0) != (err > 0)) {  // anti-windup
        heading_i_ = ClampF(heading_i_ + cfg_.heading_ki * err * dt,
                            -cfg_.heading_i_max, cfg_.heading_i_max);
        u = p + heading_i_ + d;
    }
    heading_corr_ = ClampF(u, -cfg_.heading_corr_max, cfg_.heading_corr_max);
    // Positive correction speeds up the RIGHT side (turns left).
    *want_l = ClampF(base_speed_ - heading_corr_, -255.0f, 255.0f);
    *want_r = ClampF(base_speed_ + heading_corr_, -255.0f, 255.0f);
}

bool MotionController::AngleTurnStep(float dt, float* want_l, float* want_r) {
    turn_elapsed_ += dt;
    if (!closed_loop_active()) {  // timed fallback, open-loop PWM
        if (turn_elapsed_ >= cfg_.avoid_turn_deg / std::max(cfg_.turn_rate_dps, 1.0f))
            return false;
        *want_l = base_l_;
        *want_r = base_r_;
        return true;
    }
    const float remaining = cfg_.avoid_turn_deg - turned_;
    if (remaining <= cfg_.turn_done_tol_deg + std::fabs(rate_) * cfg_.turn_stop_lead_s)
        return false;
    const float target = std::min(cfg_.turn_rate_dps,
                                  std::max(cfg_.turn_min_rate_dps, cfg_.turn_slow_gain * remaining));
    TurnRate(dt, target, want_l, want_r);
    return true;
}

void MotionController::TurnRate(float dt, float target_dps, float* want_l, float* want_r) {
    const float err = target_dps - pivot_dir_ * rate_;  // + = too slow
    float u = pivot_ff_ + cfg_.rate_kp * err + rate_i_;
    if ((u < 255.0f && u > 0.0f) || (u >= 255.0f && err < 0) || (u <= 0.0f && err > 0)) {
        rate_i_ = ClampF(rate_i_ + cfg_.rate_ki * err * dt, -cfg_.rate_i_max, cfg_.rate_i_max);
        u = pivot_ff_ + cfg_.rate_kp * err + rate_i_;
    }
    pivot_cmd_ = ClampF(u, 0.0f, 255.0f);
    *want_l = -pivot_dir_ * pivot_cmd_;
    *want_r = pivot_dir_ * pivot_cmd_;
}

SafetyEvent MotionController::SafetyChecks(bool settled) {
    if (!closed_loop_active() || kind_ == Kind::kNone) return SafetyEvent::kNone;
    if (kind_ == Kind::kDrive && settled) {
        // Hit something: speed collapses -> strong deceleration against travel.
        const float a = est_.accel_fwd();
        const float against = base_speed_ > 0 ? -a : a;
        if (against > cfg_.bump_decel_mps2) return SafetyEvent::kBump;
    }
    if (cfg_.stall_detect && est_.stalled())
        return kind_ == Kind::kDrive ? SafetyEvent::kStall : SafetyEvent::kPivotStall;
    return SafetyEvent::kNone;
}

MotorOutput MotionController::Step(const ImuSample& s, SafetyEvent* event) {
    if (event) *event = SafetyEvent::kNone;
    // Clamp a broken interval (lost frames, ESP32 reset) for the integrators
    // and the slew limiter; the estimator skips dt > 0.2 s on its own.
    const float dt = ClampF(s.dt, 0.0f, 0.2f);

    // Keep the estimator mounting in step with runtime config changes.
    VelocityEstimatorConfig& ec = est_.config();
    ec.fwd_axis = cfg_.fwd_axis;
    ec.fwd_sign = cfg_.fwd_sign;
    ec.yaw_axis = cfg_.yaw_axis;
    ec.yaw_sign = cfg_.gyro_sign;

    imu_ok_ = s.imu_ok;
    if (imu_ok_) {
        // The estimator gets the duty that was applied during the last dt.
        float gyro[3];
        for (int i = 0; i < 3; ++i) gyro[i] = s.gyro_dps[i] * cfg_.gyro_scale;
        gz_raw_ = s.gyro_dps[cfg_.yaw_axis];
        est_.Update(s.dt, s.lin_acc, gyro, static_cast<float>(last_.left),
                    static_cast<float>(last_.right));
        const float prev = heading_;
        heading_ = cfg_.yaw_sign * s.yaw_deg;
        if (have_heading_ && angle_turn_ && kind_ == Kind::kPivot)
            turned_ += pivot_dir_ * WrapDeg(heading_ - prev);
        gyro_rate_ = cfg_.gyro_sign * gyro[cfg_.yaw_axis] - est_.gyro_yaw_bias();
        if (have_heading_ && s.dt > 0.0f && s.dt <= 0.2f)
            yaw_rate_ = WrapDeg(heading_ - prev) / s.dt;
        rate_ = cfg_.rate_from_yaw ? yaw_rate_ : gyro_rate_;
        CheckSigns(s.dt, prev);
        if (!have_heading_) {
            have_heading_ = true;
            target_heading_ = heading_;
        }
    }

    float want_l = 0.0f, want_r = 0.0f;
    if (kind_ != Kind::kNone) {
        if (closed_loop_active() && kind_ == Kind::kDrive) {
            HeadingHold(dt, &want_l, &want_r);
        } else if (kind_ == Kind::kPivot && angle_turn_) {
            if (!AngleTurnStep(dt, &want_l, &want_r)) {
                kind_ = Kind::kNone;  // cmd_ stays TURN until the FSM sends STOP
                turn_done_ = true;
                want_l = want_r = 0.0f;
            }
        } else if (closed_loop_active() && kind_ == Kind::kPivot) {
            TurnRate(dt, cfg_.turn_rate_dps, &want_l, &want_r);
        } else {
            want_l = base_l_;
            want_r = base_r_;
        }
    }

    // Slew-limit toward the target. Reversals pass through zero.
    const float step = cfg_.slew_per_s * dt;
    auto approach = [step](float cur, float want) {
        if (cur < want) return (cur + step > want) ? want : cur + step;
        if (cur > want) return (cur - step < want) ? want : cur - step;
        return cur;
    };
    out_l_ = approach(out_l_, want_l);
    out_r_ = approach(out_r_, want_r);

    // "Settled": the ramp reached the base, so a deceleration is a real event.
    const bool settled = std::fabs(0.5f * (out_l_ + out_r_) - base_speed_) < 10.0f;
    const SafetyEvent ev = SafetyChecks(settled);
    if (ev != SafetyEvent::kNone) {
        if (event) *event = ev;
        Halt();  // cut at once
        return last_;
    }

    last_.left = Wire(out_l_, cfg_.trim_l);
    last_.right = Wire(out_r_, cfg_.trim_r);
    return last_;
}

std::string MotionController::Status() const {
    char s[480];
    std::snprintf(
        s, sizeof(s),
        "[CTRL] motion=%s cl=%d imu=%d sign_fault=%d out=%d/%d heading=%.1f tgt=%.1f "
        "rate=%.1f(%s) corr=%.1f pivot=%.1f v=%.2f still=%d stall=%d acc_dev=%.3f "
        "Kh=%.2f/%.2f/%.2f Kr=%.2f/%.2f turn_dps=%.0f speed=%d/%d/%d trim=%d/%d "
        "min_duty=%d stall_det=%d stall_dev=%.3f bump=%.1f",
        MotionName(cmd_), closed_loop_active() ? 1 : 0, imu_ok_ ? 1 : 0, sign_fault_ ? 1 : 0,
        last_.left, last_.right, heading_, target_heading_, rate_,
        cfg_.rate_from_yaw ? "yaw" : "gyro", heading_corr_, pivot_cmd_,
        est_.speed(), est_.stationary() ? 1 : 0, est_.stalled() ? 1 : 0, est_.acc_dev(),
        cfg_.heading_kp, cfg_.heading_ki, cfg_.heading_kd, cfg_.rate_kp, cfg_.rate_ki,
        cfg_.turn_rate_dps, cfg_.speed_drive, cfg_.speed_turn, cfg_.speed_patrol, cfg_.trim_l,
        cfg_.trim_r, cfg_.min_duty, cfg_.stall_detect ? 1 : 0,
        est_.config().still_acc_dev_driving, cfg_.bump_decel_mps2);
    return s;
}

std::string MotionController::CsvHeader() {
    return "motion,pwm_l,pwm_r,heading,target,rate,yaw_rate,gyro_rate,gz_raw,corr,pivot,ax_fwd,"
           "acc_dev,v,v_model,still,stall";
}

std::string MotionController::CsvRow() const {
    char s[260];
    std::snprintf(s, sizeof(s),
                  "%s,%d,%d,%.2f,%.2f,%.2f,%.2f,%.3f,%.4f,%.1f,%.1f,%.3f,%.4f,%.3f,%.3f,%d,%d",
                  MotionName(cmd_), last_.left, last_.right, heading_, target_heading_, rate_,
                  yaw_rate_, gyro_rate_, gz_raw_, heading_corr_, pivot_cmd_, est_.accel_fwd(), est_.acc_dev(), est_.speed(),
                  est_.model_speed(), est_.stationary() ? 1 : 0, est_.stalled() ? 1 : 0);
    return s;
}

}  // namespace trashtalk
