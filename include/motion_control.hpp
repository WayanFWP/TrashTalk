#pragma once
// Pi-side closed-loop motor control (Phase 5). Ported from the ESP32 sketch
// program2_esp32_locomotion_imu (heading hold + turn-rate PI + stall/bump),
// now running on the Raspberry Pi. The ESP32 (TrashTalk_esp32 firmware) only
// streams IMU telemetry and applies the PWM computed here (CMD_MOTOR).
//
//   FORWARD / BACK / PATROL -> HEADING HOLD: the heading at the moment the
//                              motion starts is locked; PID on the heading
//                              error trims left/right PWM so the robot drives
//                              straight even with mismatched motors.
//   LEFT / RIGHT / TURN     -> TURN-RATE CONTROL: feedforward + PI on the
//                              gyro yaw rate holds a constant pivot speed.
//   speed                   -> open loop (no wheel encoders).
//   VelocityEstimator       -> moving / stationary, stall.
//   bump / stall            -> outputs cut; Step() reports a SafetyEvent so
//                              the bridge can tell the FSM.
//
// Pure logic, no I/O, no clock: Step() is called once per telemetry frame with
// the ESP32's own sample period, so it can be unit-tested on a PC.
// Not thread-safe: the owner (Esp32Hardware) serializes access.
#include <cstdint>
#include <string>

#include "event.hpp"
#include "velocity_estimator.h"

namespace trashtalk {

struct MotionControlConfig {
    // ---- Base speed per motion, request units 0..255 (as on the old ESP). --
    int speed_drive = 180;   // FORWARD, BACK
    int speed_turn = 170;    // LEFT, RIGHT, TURN (feedforward for the rate PI)
    int speed_patrol = 140;  // PATROL

    // ---- Output shaping (the ESP32 applies CMD_MOTOR values as raw duty). --
    int min_duty = 60;          // request 1..255 is mapped onto min_duty..255
    float slew_per_s = 900.0f;  // request units per second (0 -> 255 in ~0.28 s)
    int trim_l = 100;           // percent, 50..100: feedforward for a weak motor
    int trim_r = 100;

    bool closed_loop = true;    // false = original open-loop PWM

    // ---- IMU mounting / sign conventions. ---------------------------------
    // Internally heading and yaw rate are + = counter-clockwise seen from above.
    // gz from the MPU6050 is + = CCW when the chip's Z axis points up.
    // The DMP yaw from i2cdevlib's dmpGetYawPitchRoll() is the OPPOSITE sign
    // (+ = clockwise), hence yaw_sign = -1. Bring-up check: `ctl status` while
    // turning the robot left by hand -> rate > 0 and heading increasing.
    int fwd_axis = 0;           // 0 = X, 1 = Y, 2 = Z: axis pointing to the front
    float fwd_sign = 1.0f;
    int yaw_axis = 2;           // axis pointing up
    float gyro_sign = 1.0f;
    float yaw_sign = -1.0f;
    // Yaw RATE source for the controllers. true = derivative of the DMP yaw
    // (default: on the real robot the telemetry gz was measured ~30x too
    // small, while the DMP yaw is correct). false = gyro z * gyro_scale.
    bool rate_from_yaw = true;
    float gyro_scale = 1.0f;    // multiplies all telemetry gyro axes

    // ---- Heading hold. Units: duty per degree. -----------------------------
    float heading_kp = 4.0f;
    float heading_ki = 1.0f;    // duty per (deg*s)
    float heading_kd = 0.25f;   // duty per (deg/s), on the measured rate
    float heading_corr_max = 80.0f;
    float heading_i_max = 40.0f;

    // ---- Turn rate. Units: duty per (deg/s). -------------------------------
    float turn_rate_dps = 90.0f;
    float rate_kp = 1.0f;
    float rate_ki = 6.0f;
    float rate_i_max = 85.0f;

    // ---- Avoidance TURN: pivot clockwise by this yaw angle, then stop and
    // report done (TakeTurnDone). Slows down for the last degrees. Without IMU
    // it is a timed turn of avoid_turn_deg / turn_rate_dps seconds.
    float avoid_turn_deg = 135.0f;
    float turn_slow_gain = 2.0f;     // target rate = gain * remaining deg (deg/s per deg)
    float turn_min_rate_dps = 20.0f; // floor of the slowed-down target rate
    float turn_done_tol_deg = 3.0f;  // done when this close to the angle...
    float turn_stop_lead_s = 0.1f;   // ...plus |rate| * lead (the robot coasts after stop)

    // ---- Bump / stall. ------------------------------------------------------
    bool stall_detect = true;
    float bump_decel_mps2 = 7.0f;  // deceleration while driving settled
};

struct ImuSample {
    float dt = 0.0f;            // s since the previous sample (ESP32 clock)
    bool imu_ok = false;        // TLM_FLAG_IMU_OK
    float yaw_deg = 0.0f;       // DMP yaw as sent by the ESP32
    float gyro_dps[3] = {0, 0, 0};
    float lin_acc[3] = {0, 0, 0};  // m/s^2, sensor frame, gravity removed
};

struct MotorOutput {
    int left = 0;   // signed duty for CMD_MOTOR, -255..255
    int right = 0;
    bool stop() const { return left == 0 && right == 0; }
};

enum class SafetyEvent : std::uint8_t {
    kNone,
    kBump,        // collision while driving -> report as obstacle
    kStall,       // driving but not moving -> report as obstacle
    kPivotStall,  // pivot blocked -> stop only (an obstacle would ask for TURN)
};

const char* SafetyEventName(SafetyEvent e);

class MotionController {
public:
    explicit MotionController(MotionControlConfig cfg = {});

    MotionControlConfig& config() { return cfg_; }
    const MotionControlConfig& config() const { return cfg_; }
    VelocityEstimator& estimator() { return est_; }
    const VelocityEstimator& estimator() const { return est_; }

    // Latest motion requested by the FSM. Repeating the current command is a
    // no-op (no controller reset), so a STOP+TURN pair between two steps
    // behaves like a single TURN.
    void SetMotion(MotionCommand m);
    MotionCommand motion() const { return cmd_; }

    // One control step per telemetry sample. Returns the duty to send.
    MotorOutput Step(const ImuSample& s, SafetyEvent* event = nullptr);

    // Immediate zero output (link loss, quit). The next different command
    // restarts motion.
    void Halt();

    // Current heading becomes the locked target (after CMD_RESET_YAW).
    void Retarget() { target_heading_ = heading_; }

    // True once per completed avoidance TURN (angle reached). Clears the flag.
    bool TakeTurnDone() {
        const bool d = turn_done_;
        turn_done_ = false;
        return d;
    }
    float turned_deg() const { return turned_; }

    bool closed_loop_active() const { return cfg_.closed_loop && imu_ok_ && !sign_fault_; }
    bool sign_fault() const { return sign_fault_; }
    float heading() const { return heading_; }
    float target_heading() const { return target_heading_; }
    float yaw_rate() const { return rate_; }
    float heading_corr() const { return heading_corr_; }
    float pivot_cmd() const { return pivot_cmd_; }
    float out_l() const { return out_l_; }
    float out_r() const { return out_r_; }
    MotorOutput last_output() const { return last_; }

    std::string Status() const;
    static std::string CsvHeader();
    std::string CsvRow() const;

private:
    enum class Kind : std::uint8_t { kNone, kDrive, kPivot };

    void Start(MotionCommand m);
    void HeadingHold(float dt, float* want_l, float* want_r);
    void TurnRate(float dt, float target_dps, float* want_l, float* want_r);
    bool AngleTurnStep(float dt, float* want_l, float* want_r);  // false = done
    SafetyEvent SafetyChecks(bool settled);
    void CheckSigns(float dt, float prev_heading);
    int Wire(float out, int trim) const;  // request -> duty sent to the ESP32

    MotionControlConfig cfg_;
    VelocityEstimator est_;

    MotionCommand cmd_{MotionCommand::kStop};
    Kind kind_{Kind::kNone};
    float base_l_ = 0.0f, base_r_ = 0.0f;  // open-loop request per side
    float base_speed_ = 0.0f;              // kDrive: signed base
    int pivot_dir_ = 0;                    // +1 = LEFT (CCW), -1 = RIGHT/TURN
    float pivot_ff_ = 0.0f;
    float target_heading_ = 0.0f;
    float heading_i_ = 0.0f, rate_i_ = 0.0f;
    float heading_corr_ = 0.0f, pivot_cmd_ = 0.0f;
    bool angle_turn_ = false;  // kPivot started by TURN: stop at avoid_turn_deg
    float turned_ = 0.0f;      // deg rotated in the turn direction so far
    float turn_elapsed_ = 0.0f;
    bool turn_done_ = false;

    float out_l_ = 0.0f, out_r_ = 0.0f;  // slew-limited request
    MotorOutput last_{};

    bool imu_ok_ = false;
    bool have_heading_ = false;
    float heading_ = 0.0f;  // deg, + = CCW
    float gyro_rate_ = 0.0f;  // deg/s from gyro z (scaled, bias removed)
    float yaw_rate_ = 0.0f;   // deg/s from the DMP yaw derivative
    float gz_raw_ = 0.0f;     // telemetry gz as received (for scale checks)
    float rate_ = 0.0f;     // deg/s, + = CCW, estimator bias removed
    bool sign_fault_ = false;
    int sign_bad_ = 0;
};

}  // namespace trashtalk
