#pragma once
// Phase 5: C++ hardware backend that drives the ESP32 firmware over USB serial.
//
// Protocol: TrashTalk_esp32/include/protocol.h, mirrored in esp32_protocol.hpp.
// The bridge is the only PC program allowed to write serial while the demo FSM
// owns the robot (robot_teleop.c bypasses the FSM and must stay offline then).
//
// Safety rules implemented here:
//  - motor keepalive every <=100 ms (firmware failsafe stops after 500 ms);
//  - link loss => STOP and an invalid-distance event, so the FSM blocks
//    autonomous patrol and manual forward until telemetry returns;
//  - servo has no failsafe/feedback: every link (re)connect re-sends the
//    calibrated CLOSED angle to correct the firmware boot angle of 90 deg.
#include <chrono>
#include <cstdint>
#include <functional>
#include <string>

#include "esp32_protocol.hpp"
#include "event.hpp"
#include "hardware_iface.hpp"
#include "motion_control.hpp"

namespace trashtalk {

struct SerialConfig {
    std::string device{"/dev/ttyUSB0"};
    int baud{115200};

    // Motor duty 0..255. 0 means coast in the firmware, not brake.
    int drive_speed{150};
    int turn_speed{110};
    int patrol_speed{110};

    // true = the robot drives with its other end as the front: on the wire both
    // duties are negated and left/right swapped. Also flip motion.imu_fwd_sign.
    bool invert_motors{false};

    // Calibrate on the real lid; the firmware boot angle (90) may be neither.
    int lid_closed_deg{20};
    int lid_open_deg{80};
    int lid_safe_min_deg{0};
    int lid_safe_max_deg{120};

    // Firmware sends telemetry at 20 Hz and stops motors after 500 ms without
    // a motor frame. 100 ms keepalive and 300 ms link timeout stay inside it.
    std::chrono::milliseconds keepalive{100};
    std::chrono::milliseconds link_timeout{300};
    std::chrono::milliseconds reopen_interval{1000};

    // Bench testing only (wheels lifted, sonar sees the stand): false = sonar
    // readings and bump/stall obstacles are NOT passed to the FSM, so there is
    // no patrol and no obstacle turn. Link loss is still reported.
    bool sonar_to_fsm{true};
};

// IMU closed-loop settings (heading hold, turn-rate PI, stall/bump). Base
// speeds come from SerialConfig (drive/turn/patrol_speed).
struct MotionSettings {
    MotionControlConfig ctl{};
    VelocityEstimatorConfig est{};
    int imu_zero_ms{1000};       // zero yaw + learn gyro/accel bias this long at link-up (0 = off)
    int obstacle_hold_ms{1500};  // report "distance 0" this long after bump/stall

    // SerialConfig speeds are already raw duty, so don't remap them by default.
    MotionSettings() { ctl.min_duty = 0; }
};

/// Clamp a lid servo command angle to the configured safe range and [0, 180].
int ClampLidAngle(int deg, const SerialConfig& cfg);

/// Return true when baud is supported by the POSIX serial port setup.
bool IsSupportedSerialBaud(int baud);

class Esp32Hardware : public HardwareIface {
public:
    explicit Esp32Hardware(SerialConfig cfg, MotionSettings motion = {});
    ~Esp32Hardware() override;

    void SetMotion(MotionCommand m) override;
    void SetLid(LidMode l) override;
    void SetLidPercent(int pct) override;
    bool TurnReportsDone() const override { return true; }
    MotionCommand last_motion() const override { return motion_; }
    LidMode last_lid() const override { return lid_; }

    // Main-loop hook: parse telemetry, detect link loss, send keepalive.
    // Posts distance events through the sink (set by main before the loop).
    void Tick() override;

    void SetEventSink(std::function<void(const Event&)> sink);

    // Calibration helpers (--calibrate mode only).
    bool link_up() const { return link_up_; }
    int last_distance_cm() const { return published_any_ ? last_published_cm_ : -1; }
    void UpdateConfig(const SerialConfig& cfg);
    void UpdateMotion(const MotionSettings& m);
    void ZeroImu();  // reset yaw + re-learn biases; robot must stand still
    const MotionController& controller() const { return ctl_; }
    void SendCalibrationServo(int deg);
    void SendCalibrationMotor(int left, int right);

private:
    bool OpenPort();
    void ClosePort(const char* why);
    void DrainSerial();
    void WriteFrame(std::uint8_t type, const void* payload, std::uint8_t len);
    void SendStop();
    void SendMotor();
    void SendServo();
    void PublishDistance(int cm);
    void HandleTelemetry(const std::uint8_t* payload, std::uint8_t len);
    void StepController(const esp32::TelemetryPayload& t,
                        std::chrono::steady_clock::time_point now);
    void SyncController();
    void FeedZeroing(const esp32::TelemetryPayload& t,
                     std::chrono::steady_clock::time_point now);
    void SetLinkUp();
    void SetLinkDown(const char* why);
    int LidDegrees() const;
    int ClampLid(int deg) const;

    SerialConfig cfg_;
    MotionSettings motion_cfg_;
    MotionController ctl_;
    std::chrono::steady_clock::time_point obstacle_until_{};
    std::uint32_t last_esp_ms_{0};
    bool have_esp_ms_{false};
    bool warned_sign_{false};
    bool zeroing_{false};
    int zero_n_{0};
    double zero_g_[3]{};
    double zero_a_{0};
    std::chrono::steady_clock::time_point zero_until_{};
    bool imu_ok_{false};
    std::function<void(const Event&)> sink_;
    int fd_{-1};
    bool link_up_{false};
    bool open_failure_logged_{false};
    MotionCommand motion_{MotionCommand::kStop};
    LidMode lid_{LidMode::kClosed};
    int lid_deg_{-1};  // mouth-mimic angle; -1 = use lid_ (closed/open)
    int last_published_cm_{0};
    bool published_any_{false};
    bool cal_motor_override_{false};
    int cal_left_{0};
    int cal_right_{0};
    std::chrono::steady_clock::time_point next_open_{};
    std::chrono::steady_clock::time_point next_keepalive_{};
    std::chrono::steady_clock::time_point last_telemetry_{};
    std::uint8_t tx_seq_{0};
    esp32::FrameParser parser_;
    std::uint8_t rx_buf_[256]{};
    std::uint8_t tx_buf_[esp32::kFrameOverhead + esp32::kMaxPayload]{};
};

}  // namespace trashtalk
