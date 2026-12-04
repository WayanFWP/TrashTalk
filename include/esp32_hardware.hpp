#pragma once
// Phase 5: real hardware over USB serial to the TrashTalk_esp32 firmware
// (binary AA 55 frames, include/esp32/protocol.h).
//
// The ESP32 only executes: it streams telemetry at ~20 Hz (IMU, sonar,
// motor/servo state) and applies the PWM in CMD_MOTOR. All motor control
// runs here on the Pi:
//
//   FSM -> SetMotion(m) -> MotionController (heading hold / turn rate)
//       -> CMD_MOTOR left/right duty, once per telemetry frame (keepalive
//          <= 100 ms; the ESP32 stops the motors after 500 ms of silence).
//
// Inputs back to the FSM come out of TakeEvents() (drained by the main loop,
// never posted from the I/O thread, so there is no lock-order issue with the
// RobotController mutex):
//   - sonar distance  -> kObstacleDistance (on change >= 2 cm, or every 1 s)
//   - bump / stall    -> kObstacleDistance 0 for 1.5 s, so the FSM's own
//                        obstacle rule (STOP + TURN) does the escape
//   - link lost       -> kObstacleDistance -1 (invalid -> FSM safety STOP)
//
// A background thread owns the serial port, reopens it after a USB unplug or
// an ESP32 reset, and runs the controller.
#include <atomic>
#include <cstdint>
#include <fstream>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "hardware_iface.hpp"
#include "motion_control.hpp"

namespace trashtalk {

struct Esp32Config {
    std::string device = "/dev/ttyACM0";
    // Lid servo angles (deg). Calibrate on the real lid.
    int lid_closed_deg = 90;
    int lid_open_deg = 160;
    int lid_speaking_deg = 160;
    int link_timeout_ms = 500;     // no telemetry this long -> link lost
    int keepalive_ms = 100;        // resend the motor command at least this often
    int obstacle_hold_ms = 1500;   // "distance 0" after a bump/stall
    int distance_delta_cm = 2;     // forward a sonar change this large...
    int distance_min_ms = 100;     // ...but not more often than this
    int distance_heartbeat_ms = 1000;
};

class Esp32Hardware : public HardwareIface {
public:
    // config_path: the JSON file `ctl reload` re-reads (config/motion_control.json).
    explicit Esp32Hardware(Esp32Config cfg = {}, MotionControlConfig ctl = {},
                           VelocityEstimatorConfig est = {}, std::string config_path = "");
    ~Esp32Hardware() override;
    Esp32Hardware(const Esp32Hardware&) = delete;
    Esp32Hardware& operator=(const Esp32Hardware&) = delete;

    void SetMotion(MotionCommand m) override;
    void SetFace(FaceMode f) override;
    void SetLid(LidMode l) override;
    MotionCommand last_motion() const override;
    FaceMode last_face() const override;
    LidMode last_lid() const override;

    // Main loop: sensor events for RobotController::Post().
    std::vector<Event> TakeEvents();

    // `ctl ...` console commands (tuning without recompiling). Returns the
    // reply line.
    std::string HandleConsole(const std::string& args);

    // Quit: STOP sent a few times, then the thread ends.
    void Shutdown();

private:
    void Run();
    bool OpenPort();
    void ClosePort();
    void SendFrame(std::uint8_t type, const void* payload, std::uint8_t len);
    void SendMotor(const MotorOutput& out);
    void OnTelemetry(const void* payload);  // called with mtx_ held
    void CheckLink(std::int64_t now_ms);    // called with mtx_ held
    void PushDistance(int cm, std::int64_t now_ms, bool force);
    int LidAngle(LidMode l) const;

    Esp32Config cfg_;
    std::string config_path_;

    mutable std::mutex mtx_;  // guards everything below
    MotionController ctl_;
    MotionCommand motion_{MotionCommand::kStop};     // what the FSM sees
    MotionCommand requested_{MotionCommand::kStop};  // applied at the next control step
    FaceMode face_{FaceMode::kNeutral};
    LidMode lid_{LidMode::kClosed};
    std::vector<Event> events_;

    int fd_ = -1;
    std::uint8_t tx_seq_ = 0;
    bool link_up_ = false;
    bool ever_linked_ = false;
    std::int64_t last_tlm_ms_ = 0;       // Pi clock
    std::int64_t last_tx_ms_ = 0;
    std::int64_t last_servo_tx_ms_ = 0;
    std::int64_t last_open_try_ms_ = -100000;
    std::uint32_t last_esp_ms_ = 0;      // ESP32 clock of the previous frame
    bool have_esp_ms_ = false;
    bool imu_ok_ = false;
    bool warned_sign_ = false;
    std::uint8_t servo_reported_ = 255;

    std::int64_t obstacle_until_ms_ = 0;
    int last_raw_cm_ = -1;
    int sent_cm_ = -9999;
    std::int64_t sent_ms_ = -100000;
    std::uint32_t bumps_ = 0, stalls_ = 0, frames_ = 0, link_losses_ = 0;

    std::ofstream csv_;
    std::int64_t csv_t0_ = 0;

    std::atomic<bool> running_{true};
    std::thread thread_;
};

}  // namespace trashtalk
