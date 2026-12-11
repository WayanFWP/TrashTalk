#include "serial_hardware.hpp"

#include <fcntl.h>
#include <sys/ioctl.h>
#include <termios.h>
#include <unistd.h>

#include <cerrno>
#include <cmath>
#include <cstring>
#include <iostream>

namespace trashtalk {
namespace {

void Log(const std::string& line) {
    std::cout << line << std::endl;
}

// tcdrain() has no timeout. Only flush a small queue so shutdown cannot hang
// when the ESP32 stops reading; a larger backlog is left to close().
bool OutputQueueIsSmall(int fd) {
    int queued = 0;
    if (::ioctl(fd, TIOCOUTQ, &queued) != 0) return false;
    return queued <= 1024;
}

int ClampDuty(int v) {
    if (v > 255) return 255;
    if (v < -255) return -255;
    return v;
}

bool MapBaud(int baud, speed_t& out) {
    switch (baud) {
        case 9600: out = B9600; return true;
        case 19200: out = B19200; return true;
        case 38400: out = B38400; return true;
        case 57600: out = B57600; return true;
        case 115200: out = B115200; return true;
#ifdef B230400
        case 230400: out = B230400; return true;
#endif
#ifdef B460800
        case 460800: out = B460800; return true;
#endif
#ifdef B921600
        case 921600: out = B921600; return true;
#endif
        default: return false;
    }
}

}  // namespace

bool IsSupportedSerialBaud(int baud) {
    speed_t unused = B115200;
    return MapBaud(baud, unused);
}

Esp32Hardware::Esp32Hardware(SerialConfig cfg, MotionSettings motion)
    : cfg_(std::move(cfg)), motion_cfg_(std::move(motion)) {
    SyncController();
    if (!cfg_.sonar_to_fsm) {
        Log("[SERIAL] WARN sonar_to_fsm=false: BENCH MODE, the FSM gets no sonar/obstacle "
            "events (no patrol, no obstacle avoidance)");
    }
    if (!OpenPort()) {
        Log("[SERIAL] cannot open " + cfg_.device + ": " + std::strerror(errno) +
            " (retrying every " + std::to_string(cfg_.reopen_interval.count()) +
            " ms)");
        open_failure_logged_ = true;
        next_open_ = std::chrono::steady_clock::now() + cfg_.reopen_interval;
    }
}

Esp32Hardware::~Esp32Hardware() {
    if (fd_ < 0) return;
    // Best effort at shutdown: motors stopped, lid left CLOSED. The firmware
    // failsafe also stops motors 500 ms after our last frame.
    const bool was_up = link_up_;
    SendStop();
    const esp32::CmdServoPayload servo{
        static_cast<std::uint8_t>(ClampLid(cfg_.lid_closed_deg))};
    WriteFrame(esp32::kCmdServo, &servo, sizeof(servo));
    if (was_up && fd_ >= 0 && OutputQueueIsSmall(fd_)) ::tcdrain(fd_);
    if (fd_ >= 0) {
        ::close(fd_);
        fd_ = -1;
    }
}

void Esp32Hardware::SetEventSink(std::function<void(const Event&)> sink) {
    sink_ = std::move(sink);
}

bool Esp32Hardware::OpenPort() {
    const int fd = ::open(cfg_.device.c_str(),
                          O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
    if (fd < 0) return false;

    struct termios tio {};
    if (tcgetattr(fd, &tio) != 0) {
        ::close(fd);
        return false;
    }
    cfmakeraw(&tio);
    tio.c_cflag |= (CLOCAL | CREAD);
    tio.c_cflag &= ~(PARENB | CSTOPB | CSIZE);
    tio.c_cflag |= CS8;
#ifdef CRTSCTS
    tio.c_cflag &= ~CRTSCTS;
#endif
    tio.c_cc[VMIN] = 0;
    tio.c_cc[VTIME] = 0;
    speed_t speed = B115200;
    if (!MapBaud(cfg_.baud, speed)) {
        Log("[SERIAL] unsupported baud " + std::to_string(cfg_.baud) +
            " for " + cfg_.device);
        errno = EINVAL;
        ::close(fd);
        return false;
    }
    if (cfsetispeed(&tio, speed) != 0 || cfsetospeed(&tio, speed) != 0 ||
        tcsetattr(fd, TCSANOW, &tio) != 0) {
        ::close(fd);
        return false;
    }
    ::tcflush(fd, TCIOFLUSH);

    fd_ = fd;
    parser_.Reset();
    link_up_ = false;
    last_telemetry_ = std::chrono::steady_clock::now();
    return true;
}

void Esp32Hardware::ClosePort(const char* why) {
    if (fd_ >= 0) {
        ::close(fd_);
        fd_ = -1;
    }
    link_up_ = false;
    next_open_ = std::chrono::steady_clock::now() + cfg_.reopen_interval;
    if (!open_failure_logged_) {
        Log(std::string("[SERIAL] ") + cfg_.device + " closed: " + why);
        open_failure_logged_ = true;
    }
}

void Esp32Hardware::WriteFrame(std::uint8_t type, const void* payload,
                               std::uint8_t len) {
    if (fd_ < 0) return;
    const std::size_t n =
        esp32::BuildFrame(tx_buf_, type, tx_seq_++, payload, len);
    std::size_t off = 0;
    while (off < n) {
        const ssize_t w = ::write(fd_, tx_buf_ + off, n - off);
        if (w > 0) {
            off += static_cast<std::size_t>(w);
            continue;
        }
        if (w < 0 && errno == EINTR) continue;
        if (w < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) {
            // Never block the 50 ms loop: the next frame repeats the state.
            return;
        }
        ClosePort("write failed");
        return;
    }
}

void Esp32Hardware::DrainSerial() {
    if (fd_ < 0) return;
    for (;;) {
        const ssize_t n = ::read(fd_, rx_buf_, sizeof(rx_buf_));
        if (n > 0) {
            for (ssize_t i = 0; i < n; ++i) {
                if (!parser_.Feed(rx_buf_[i])) continue;
                if (parser_.type() == esp32::kTelemetry) {
                    HandleTelemetry(parser_.payload(), parser_.len());
                }
            }
            continue;
        }
        if (n == 0) return;
        if (errno == EINTR) continue;
        if (errno == EAGAIN || errno == EWOULDBLOCK) return;
        ClosePort("read failed");
        return;
    }
}

void Esp32Hardware::HandleTelemetry(const std::uint8_t* payload,
                                    std::uint8_t len) {
    if (len != sizeof(esp32::TelemetryPayload)) return;
    esp32::TelemetryPayload tlm;
    std::memcpy(&tlm, payload, sizeof(tlm));

    const auto now = std::chrono::steady_clock::now();
    last_telemetry_ = now;
    if (!link_up_) SetLinkUp();
    StepController(tlm, now);

    // The firmware repeats the last valid HC-SR04 value and has no separate
    // "sonar valid" flag. Anything outside the sensor range or -1 is invalid;
    // a stale link is invalidated in Tick(). A frozen last value while the
    // sensor times out remains indistinguishable without a firmware flag.
    const bool valid = tlm.dist_cm >= 0.0f && tlm.dist_cm <= 400.0f;
    // After a bump/stall the FSM sees "distance 0" so its obstacle rule runs.
    if (now < obstacle_until_) {
        PublishDistance(0);
    } else {
        PublishDistance(valid ? static_cast<int>(tlm.dist_cm + 0.5f) : -1);
    }
}

// One closed-loop step per telemetry frame, using the ESP32's own clock for dt.
void Esp32Hardware::StepController(const esp32::TelemetryPayload& t,
                                   std::chrono::steady_clock::time_point now) {
    if (zeroing_) {
        FeedZeroing(t, now);
        // Motors were held; start now so the heading locks onto the zeroed yaw.
        if (!zeroing_ && motion_ != MotionCommand::kStop) ctl_.SetMotion(motion_);
    }
    if (cal_motor_override_) return;  // calibration drives raw duty
    float dt = 0.05f;
    if (have_esp_ms_) {
        if (t.t_ms < last_esp_ms_) {
            Log("[IMU] ESP32 reset detected -> controller restarted");
            ctl_.Halt();
            ctl_.SetMotion(motion_);
            ZeroImu();
        } else {
            dt = (t.t_ms - last_esp_ms_) * 1e-3f;
        }
    }
    last_esp_ms_ = t.t_ms;
    have_esp_ms_ = true;

    const bool imu_ok = (t.flags & esp32::kFlagImuOk) != 0;
    if (imu_ok != imu_ok_) {
        Log(imu_ok ? "[IMU] ok -> closed loop" : "[IMU] missing -> open-loop PWM");
        imu_ok_ = imu_ok;
    }

    ImuSample s;
    s.dt = dt;
    s.imu_ok = imu_ok;
    s.yaw_deg = t.yaw;
    s.gyro_dps[0] = t.gx; s.gyro_dps[1] = t.gy; s.gyro_dps[2] = t.gz;
    s.lin_acc[0] = t.lax; s.lin_acc[1] = t.lay; s.lin_acc[2] = t.laz;

    SafetyEvent ev = SafetyEvent::kNone;
    ctl_.Step(s, &ev);
    SendMotor();

    if (ctl_.TakeTurnDone()) {
        Log("[IMU] TURN done (" + std::to_string(ctl_.turned_deg()) + " deg)");
        if (sink_) {
            Event e;
            e.type = EventType::kTurnDone;
            sink_(e);
        }
    }

    if (ev != SafetyEvent::kNone) {
        Log(std::string("[IMU] ") + SafetyEventName(ev) + " while " + MotionName(motion_) +
            " -> motors cut");
        motion_ = MotionCommand::kStop;
        if (ev != SafetyEvent::kPivotStall) {
            obstacle_until_ = now + std::chrono::milliseconds(motion_cfg_.obstacle_hold_ms);
        }
    }
    if (ctl_.sign_fault() && !warned_sign_) {
        warned_sign_ = true;
        Log("[IMU] WARN DMP yaw and gyro disagree in sign -> heading hold disabled; "
            "flip yaw_sign (or gyro_sign) in the motion config");
    }
}

void Esp32Hardware::SetLinkUp() {
    if (link_up_) return;
    link_up_ = true;
    next_keepalive_ = std::chrono::steady_clock::now() + cfg_.keepalive;
    Log("[SERIAL] link up " + cfg_.device + " (ESP32 telemetry)");
    // Firmware boots the servo at 90 deg; always establish CLOSED on link-up.
    lid_ = LidMode::kClosed;
    SendServo();
    SendMotor();
    ZeroImu();
}

void Esp32Hardware::ZeroImu() {
    if (motion_cfg_.imu_zero_ms <= 0 || !link_up_) return;
    WriteFrame(esp32::kCmdResetYaw, nullptr, 0);
    zeroing_ = true;
    ctl_.Halt();  // hold still: a heading locked before the yaw reset makes the robot spin
    zero_n_ = 0;
    zero_a_ = zero_g_[0] = zero_g_[1] = zero_g_[2] = 0;
    zero_until_ = std::chrono::steady_clock::now() +
                  std::chrono::milliseconds(motion_cfg_.imu_zero_ms);
    Log("[IMU] zeroing yaw and bias, keep the robot still...");
}

// Averages the still robot's gyro/accel; those means are the sensor biases.
void Esp32Hardware::FeedZeroing(const esp32::TelemetryPayload& t,
                                std::chrono::steady_clock::time_point now) {
    const MotionControlConfig& c = motion_cfg_.ctl;
    const float gs = c.gyro_scale;
    const float g[3] = {t.gx * gs, t.gy * gs, t.gz * gs};
    const float a[3] = {t.lax, t.lay, t.laz};
    const bool moved = cal_motor_override_ ||
                       !(t.flags & esp32::kFlagImuOk) ||
                       std::fabs(g[c.yaw_axis]) > 5.0f;
    if (moved) {
        zeroing_ = false;
        Log("[IMU] zeroing skipped: robot moved or IMU not ready (use `imu_zero` in --calibrate)");
        return;
    }
    for (int i = 0; i < 3; ++i) zero_g_[i] += g[i];
    zero_a_ += c.fwd_sign * a[c.fwd_axis];
    ++zero_n_;
    if (now < zero_until_) return;
    zeroing_ = false;
    if (zero_n_ < 5) return;
    const float gb[3] = {static_cast<float>(zero_g_[0] / zero_n_),
                         static_cast<float>(zero_g_[1] / zero_n_),
                         static_cast<float>(zero_g_[2] / zero_n_)};
    ctl_.estimator().SetBiases(static_cast<float>(zero_a_ / zero_n_), gb);
    Log("[IMU] zeroed: gyro bias " + std::to_string(gb[0]) + "/" + std::to_string(gb[1]) +
        "/" + std::to_string(gb[2]) + " dps (" + std::to_string(zero_n_) + " samples)");
}

void Esp32Hardware::SetLinkDown(const char* why) {
    PublishDistance(-1);
    if (!link_up_) return;
    link_up_ = false;
    ctl_.Halt();
    obstacle_until_ = {};
    Log(std::string("[SERIAL] link lost (") + why +
        ") -> STOP, distance invalid");
    SendStop();  // may fail; the ESP32 500 ms failsafe is the backstop
}

void Esp32Hardware::PublishDistance(int cm) {
    if (!cfg_.sonar_to_fsm && cm >= 0) return;  // bench mode: only link loss (-1) passes
    if (published_any_ && cm == last_published_cm_) return;
    published_any_ = true;
    last_published_cm_ = cm;
    if (!sink_) return;
    Event e;
    e.type = EventType::kObstacleDistance;
    e.distance_cm = cm;
    sink_(e);
}

void Esp32Hardware::SendStop() {
    WriteFrame(esp32::kCmdStop, nullptr, 0);
}

void Esp32Hardware::SendMotor() {
    int left = 0;
    int right = 0;
    if (cal_motor_override_) {
        left = cal_left_;
        right = cal_right_;
    } else {
        const MotorOutput o = ctl_.last_output();
        left = o.left;
        right = o.right;
    }
    if (cfg_.invert_motors) {
        // The other end is now the front: both directions flip AND the sides
        // swap. Flipping only the sign reverses steering, so heading hold spins.
        const int old_left = left;
        left = -right;
        right = -old_left;
    }
    const esp32::CmdMotorPayload payload{
        static_cast<std::int16_t>(ClampDuty(left)),
        static_cast<std::int16_t>(ClampDuty(right))};
    WriteFrame(esp32::kCmdMotor, &payload, sizeof(payload));
}

void Esp32Hardware::SendServo() {
    const esp32::CmdServoPayload payload{
        static_cast<std::uint8_t>(LidDegrees())};
    WriteFrame(esp32::kCmdServo, &payload, sizeof(payload));
}

void Esp32Hardware::SetMotion(MotionCommand m) {
    cal_motor_override_ = false;
    motion_ = m;
    if (m == MotionCommand::kStop || zeroing_) ctl_.Halt();  // stop is immediate, no ramp
    else ctl_.SetMotion(m);
    if (link_up_) SendMotor();
}

void Esp32Hardware::SetLidPercent(int pct) {
    pct = pct < 0 ? 0 : (pct > 100 ? 100 : pct);
    const int deg = ClampLid(cfg_.lid_closed_deg +
                             pct * (cfg_.lid_open_deg - cfg_.lid_closed_deg) / 100);
    lid_ = pct >= 50 ? LidMode::kOpen : LidMode::kClosed;  // keeps last_lid()/shm meaningful
    if (deg == lid_deg_) return;
    lid_deg_ = deg;
    if (link_up_) SendServo();
}

void Esp32Hardware::SetLid(LidMode l) {
    lid_deg_ = -1;
    lid_ = l;
    if (link_up_) SendServo();
}

void Esp32Hardware::UpdateConfig(const SerialConfig& cfg) {
    // A calibration `set device/baud` must take effect without a restart.
    if (cfg.device != cfg_.device || cfg.baud != cfg_.baud) {
        if (fd_ >= 0) {
            ::close(fd_);
            fd_ = -1;
        }
        link_up_ = false;
        open_failure_logged_ = false;
        next_open_ = std::chrono::steady_clock::now();
    }
    cfg_ = cfg;
    SyncController();
}

void Esp32Hardware::UpdateMotion(const MotionSettings& m) {
    motion_cfg_ = m;
    SyncController();
}

void Esp32Hardware::SyncController() {
    MotionControlConfig c = motion_cfg_.ctl;
    c.speed_drive = cfg_.drive_speed;
    c.speed_turn = cfg_.turn_speed;
    c.speed_patrol = cfg_.patrol_speed;
    ctl_.config() = c;
    ctl_.estimator().config() = motion_cfg_.est;
}

void Esp32Hardware::SendCalibrationServo(int deg) {
    const int clamped = ClampLid(deg);
    if (link_up_) {
        const esp32::CmdServoPayload payload{static_cast<std::uint8_t>(clamped)};
        WriteFrame(esp32::kCmdServo, &payload, sizeof(payload));
    }
}

void Esp32Hardware::SendCalibrationMotor(int left, int right) {
    cal_left_ = ClampDuty(left);
    cal_right_ = ClampDuty(right);
    cal_motor_override_ = (cal_left_ != 0 || cal_right_ != 0);
    if (!cal_motor_override_) {
        motion_ = MotionCommand::kStop;
        ctl_.Halt();
    }
    if (link_up_) SendMotor();
}

void Esp32Hardware::Tick() {
    const auto now = std::chrono::steady_clock::now();

    if (fd_ < 0) {
        if (now >= next_open_) {
            next_open_ = now + cfg_.reopen_interval;
            if (OpenPort()) {
                open_failure_logged_ = false;
                Log("[SERIAL] opened " + cfg_.device +
                    " (waiting for telemetry)");
            } else if (!open_failure_logged_) {
                Log("[SERIAL] cannot open " + cfg_.device + ": " +
                    std::strerror(errno));
                open_failure_logged_ = true;
            }
        }
        PublishDistance(-1);
        return;
    }

    DrainSerial();
    if (fd_ < 0) {  // read error closed the port
        PublishDistance(-1);
        return;
    }

    if (link_up_ && now - last_telemetry_ > cfg_.link_timeout) {
        SetLinkDown("telemetry timeout");
    }
    if (!link_up_) {
        PublishDistance(-1);
        return;
    }

    // Keepalive repeats the current motor command inside the ESP32 500 ms
    // failsafe window, even when the robot is stationary.
    if (now >= next_keepalive_) {
        next_keepalive_ = now + cfg_.keepalive;
        SendMotor();
    }
}

int ClampLidAngle(int deg, const SerialConfig& cfg) {
    if (deg < cfg.lid_safe_min_deg) deg = cfg.lid_safe_min_deg;
    if (deg > cfg.lid_safe_max_deg) deg = cfg.lid_safe_max_deg;
    if (deg < 0) return 0;
    if (deg > 180) return 180;
    return deg;
}

int Esp32Hardware::ClampLid(int deg) const {
    return ClampLidAngle(deg, cfg_);
}

int Esp32Hardware::LidDegrees() const {
    if (lid_deg_ >= 0) return lid_deg_;
    return ClampLid(lid_ == LidMode::kClosed ? cfg_.lid_closed_deg
                                              : cfg_.lid_open_deg);
}

}  // namespace trashtalk
