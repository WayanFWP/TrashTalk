// velocity_estimator.h - forward-speed estimate for a differential-drive robot
// with NO wheel encoders, from an MPU6050 (accel + gyro) and the PWM that is
// already being sent to the motor driver.
//
// What it does, every control tick:
//   1. MODEL:  a first-order motor model turns the applied PWM into an expected
//              speed  v_model  (tau * dv/dt = v_ss(pwm) - v).
//   2. ACCEL:  integrates the forward acceleration (bias removed) from the last
//              estimate: v_pred = v + a*dt.
//   3. FUSE:   complementary filter  v = alpha*v_pred + (1-alpha)*v_model.
//              Accel gives the fast detail (bumps, sudden slow-downs), the model
//              pins the long-term value so the integral cannot drift away.
//   4. ZUPT:   when the IMU is quiet (gyro ~0 and |accel| steady) for a short
//              hold time, the robot is declared STATIONARY: speed is reset to 0.
//              If the motors are also off, the accel and gyro biases are
//              re-learned (floor tilt included).
//   5. STALL:  PWM is commanded but the IMU says stationary for long enough
//              -> stalled() (blocked wheel, stuck against a wall, dead battery).
//
// Good for: "moving or not", stall detection, a speed TREND over 1-2 s.
// NOT good for: a precise speed PID or distance/odometry.
//
// Pure C++ (no Arduino dependency): it only needs <math.h>, so it can be
// unit-tested on a PC. Units: m/s, m/s^2, deg/s, seconds.
//
// Minimal use (in the friend's control loop, after reading the IMU and right
// after the PWM for this tick is decided):
//
//   VelocityEstimator est;                       // global
//   ...
//   float acc[3] = {ax, ay, az};                 // m/s^2, sensor frame
//   float gyr[3] = {gx, gy, gz};                 // deg/s, sensor frame
//   est.Update(dt, acc, gyr, pwm_left, pwm_right);   // signed PWM actually applied
//   if (est.stalled()) { ... }                   // e.g. stop + report
//   float v = est.speed();                       // m/s, + = forward
//   bool moving = est.moving();
#pragma once

#include <math.h>
#include <stdint.h>

struct VelocityEstimatorConfig {
    // ---- IMU mounting. Which sensor axis points to the robot's FRONT. -------
    int fwd_axis = 0;           // 0 = X, 1 = Y, 2 = Z of the MPU6050
    float fwd_sign = 1.0f;      // -1 if the chip is mounted backwards
    int yaw_axis = 2;           // axis pointing UP (for gyro-z bias output)
    float yaw_sign = 1.0f;

    // ---- Motor model: PWM -> steady-state speed. MEASURE THESE (see README).
    float pwm_max = 255.0f;     // full-scale of the PWM values you pass in
    float v_max_mps = 0.50f;    // speed at full PWM on flat floor
    float deadband = 0.20f;     // fraction of pwm_max below which it doesn't move
    float model_tau_s = 0.30f;  // time to reach ~63% of the new speed

    // ---- Complementary filter. -------------------------------------------
    // Larger = trust the accelerometer longer (more detail, more drift).
    float fuse_tc_s = 0.6f;

    // ---- Stationary (ZUPT) detector. -------------------------------------
    float still_gyro_dps = 2.0f;      // |gyro| (bias removed) below this
    float still_acc_dev = 0.12f;      // accel std-dev (all axes) below this, m/s^2 (motors off)
    // Same, while PWM is applied. A robot cruising at constant speed on a smooth
    // floor also has ~zero acceleration; what tells it apart from a stalled one
    // is wheel/gear vibration. Tune with acc_dev(): set this between the value
    // you see while cruising and the value while blocked by a wall.
    float still_acc_dev_driving = 0.05f;
    float still_hold_s = 0.25f;       // must stay quiet this long
    float acc_dev_tc_s = 0.10f;       // smoothing of the accel deviation
    float bias_learn_tc_s = 2.0f;     // how fast biases follow while still

    // ---- Stall detector. --------------------------------------------------
    float stall_pwm_frac = 0.30f;     // commanded |PWM| above this fraction...
    float stall_time_s = 0.70f;       // ...and still stationary this long
};

class VelocityEstimator {
public:
    explicit VelocityEstimator(const VelocityEstimatorConfig& cfg = VelocityEstimatorConfig())
        : cfg_(cfg) {}

    VelocityEstimatorConfig& config() { return cfg_; }
    const VelocityEstimatorConfig& config() const { return cfg_; }

    // Optional: seed the biases (e.g. from a boot calibration, robot at rest).
    void SetBiases(float acc_fwd_bias, const float gyro_bias_dps[3]) {
        acc_bias_ = acc_fwd_bias;
        for (int i = 0; i < 3; ++i) gyro_bias_[i] = gyro_bias_dps[i];
        biases_seeded_ = true;
    }

    void Reset() {
        v_ = v_model_ = 0.0f;
        still_time_ = stall_time_ = 0.0f;
        stationary_ = true;
        stalled_ = false;
    }

    // dt: seconds since the previous call (use micros(), not a constant).
    // acc: m/s^2, gyr: deg/s, both in the SENSOR frame.
    // pwm_left / pwm_right: signed PWM actually applied this tick, -pwm_max..pwm_max.
    void Update(float dt, const float acc[3], const float gyr[3],
                float pwm_left, float pwm_right) {
        if (dt <= 0.0f || dt > 0.2f) return;  // skip a broken tick (e.g. I2C hiccup)

        // -- inputs --
        const float a_fwd = cfg_.fwd_sign * acc[cfg_.fwd_axis];
        float g[3];
        for (int i = 0; i < 3; ++i) g[i] = gyr[i] - gyro_bias_[i];
        const float g_norm = sqrtf(g[0] * g[0] + g[1] * g[1] + g[2] * g[2]);

        if (!biases_seeded_) {  // first sample: assume at rest, avoids a big jump
            acc_bias_ = a_fwd;
            biases_seeded_ = true;
        }

        if (!mean_seeded_) {
            for (int i = 0; i < 3; ++i) a_mean_[i] = acc[i];
            mean_seeded_ = true;
        }

        // -- stationary detector: accel vector must be steady and gyro ~0 --
        // Per-axis variance (not |a|): |a| hardly changes with horizontal
        // shaking because gravity dominates it.
        const float k_dev = dt / (cfg_.acc_dev_tc_s + dt);
        float var_sum = 0.0f;
        for (int i = 0; i < 3; ++i) {
            a_mean_[i] += k_dev * (acc[i] - a_mean_[i]);
            const float d = acc[i] - a_mean_[i];
            a_var_[i] += k_dev * (d * d - a_var_[i]);
            var_sum += a_var_[i];
        }
        const float u_abs = fmaxf(fabsf(pwm_left), fabsf(pwm_right)) / cfg_.pwm_max;
        motors_off_ = u_abs < 1e-3f;
        acc_dev_ = sqrtf(var_sum);
        const float dev_thr = motors_off_ ? cfg_.still_acc_dev : cfg_.still_acc_dev_driving;
        const bool quiet = g_norm < cfg_.still_gyro_dps && acc_dev_ < dev_thr;
        still_time_ = quiet ? still_time_ + dt : 0.0f;
        stationary_ = still_time_ >= cfg_.still_hold_s;

        // -- motor model --
        const float u = 0.5f * (pwm_left + pwm_right) / cfg_.pwm_max;  // -1..1
        const float v_ss = SteadySpeed(u);
        v_model_ += (v_ss - v_model_) * dt / (cfg_.model_tau_s + dt);

        // -- complementary filter --
        const float v_pred = v_ + (a_fwd - acc_bias_) * dt;
        const float alpha = cfg_.fuse_tc_s / (cfg_.fuse_tc_s + dt);
        v_ = alpha * v_pred + (1.0f - alpha) * v_model_;

        // -- ZUPT: zero the speed while still --
        if (stationary_) {
            v_ = 0.0f;
            v_model_ = 0.0f;  // the model is wrong if PWM is on but nothing moves
        }
        // Biases are re-learned ONLY with the motors off: with PWM on, "quiet"
        // may also be smooth cruising, and a slow curve would be learned as
        // gyro bias.
        if (stationary_ && motors_off_) {
            const float k_b = dt / (cfg_.bias_learn_tc_s + dt);
            acc_bias_ += k_b * (a_fwd - acc_bias_);   // includes floor tilt
            for (int i = 0; i < 3; ++i) gyro_bias_[i] += k_b * (gyr[i] - gyro_bias_[i]);
        }

        // -- stall: driving hard but the IMU says nothing moves --
        if (u_abs >= cfg_.stall_pwm_frac && stationary_) stall_time_ += dt;
        else stall_time_ = 0.0f;
        stalled_ = stall_time_ >= cfg_.stall_time_s;

        a_fwd_last_ = a_fwd - acc_bias_;
    }

    float speed() const { return v_; }                  // m/s, + = forward
    float model_speed() const { return v_model_; }      // model alone, for tuning
    float accel_fwd() const { return a_fwd_last_; }     // bias-removed, m/s^2
    bool stationary() const { return stationary_; }
    bool moving() const { return !stationary_; }
    bool stalled() const { return stalled_; }
    // True when stationary AND no PWM: the robot is really parked. Use this
    // (not stationary()) to freeze yaw integration.
    bool parked() const { return stationary_ && motors_off_; }
    float acc_dev() const { return acc_dev_; }          // for tuning, m/s^2
    float accel_bias() const { return acc_bias_; }
    // Gyro bias around the UP axis, deg/s, in the same sign as yaw_sign*gyro.
    // Refined every time the robot stands still: subtract it before
    // integrating yaw to keep heading drift low.
    float gyro_yaw_bias() const { return cfg_.yaw_sign * gyro_bias_[cfg_.yaw_axis]; }
    float gyro_bias(int axis) const { return gyro_bias_[axis]; }

private:
    float SteadySpeed(float u) const {
        const float m = fabsf(u);
        if (m <= cfg_.deadband) return 0.0f;
        const float s = cfg_.v_max_mps * (m - cfg_.deadband) / (1.0f - cfg_.deadband);
        return u > 0 ? s : -s;
    }

    VelocityEstimatorConfig cfg_;
    float v_ = 0.0f, v_model_ = 0.0f;
    float acc_bias_ = 0.0f;
    float gyro_bias_[3] = {0.0f, 0.0f, 0.0f};
    bool biases_seeded_ = false;
    float a_mean_[3] = {0.0f, 0.0f, 0.0f}, a_var_[3] = {0.0f, 0.0f, 0.0f};
    bool mean_seeded_ = false;
    float still_time_ = 0.0f, stall_time_ = 0.0f;
    bool stationary_ = true, stalled_ = false, motors_off_ = true;
    float acc_dev_ = 0.0f;
    float a_fwd_last_ = 0.0f;
};
