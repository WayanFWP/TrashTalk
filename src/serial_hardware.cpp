#include "serial_hardware.hpp"

#include <fcntl.h>
#include <termios.h>
#include <unistd.h>

#include <cerrno>
#include <cstring>
#include <iostream>

namespace trashtalk {
namespace {

void Log(const std::string& line) {
    std::cout << line << std::endl;
}

int ClampDuty(int v) {
    if (v > 255) return 255;
    if (v < -255) return -255;
    return v;
}

}  // namespace

Esp32Hardware::Esp32Hardware(SerialConfig cfg) : cfg_(std::move(cfg)) {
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
    SendStop();
    const esp32::CmdServoPayload servo{
        static_cast<std::uint8_t>(ClampLid(cfg_.lid_closed_deg))};
    WriteFrame(esp32::kCmdServo, &servo, sizeof(servo));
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
    if (cfsetispeed(&tio, B115200) != 0 || cfsetospeed(&tio, B115200) != 0 ||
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

    last_telemetry_ = std::chrono::steady_clock::now();
    if (!link_up_) SetLinkUp();

    // The firmware repeats the last valid HC-SR04 value and has no separate
    // "sonar valid" flag. Anything outside the sensor range or -1 is invalid;
    // a stale link is invalidated in Tick(). A frozen last value while the
    // sensor times out remains indistinguishable without a firmware flag.
    const bool valid = tlm.dist_cm >= 0.0f && tlm.dist_cm <= 400.0f;
    PublishDistance(valid ? static_cast<int>(tlm.dist_cm + 0.5f) : -1);
}

void Esp32Hardware::SetLinkUp() {
    if (link_up_) return;
    link_up_ = true;
    next_keepalive_ = std::chrono::steady_clock::now() + cfg_.keepalive;
    Log("[SERIAL] link up " + cfg_.device + " (ESP32 telemetry)");
    // Firmware boots the servo at 90 deg, which may be neither CLOSED nor OPEN.
    SendServo();
    SendMotor();
}

void Esp32Hardware::SetLinkDown(const char* why) {
    PublishDistance(-1);
    if (!link_up_) return;
    link_up_ = false;
    Log(std::string("[SERIAL] link lost (") + why +
        ") -> STOP, distance invalid");
    SendStop();  // may fail; the ESP32 500 ms failsafe is the backstop
}

void Esp32Hardware::PublishDistance(int cm) {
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
    Speeds(motion_, left, right);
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
    motion_ = m;
    if (link_up_) SendMotor();
}

void Esp32Hardware::SetLid(LidMode l) {
    lid_ = l;
    if (link_up_) SendServo();
}

void Esp32Hardware::Speeds(MotionCommand m, int& left, int& right) const {
    switch (m) {
        case MotionCommand::kStop:
            left = right = 0;
            break;
        case MotionCommand::kPatrol:
            left = right = cfg_.patrol_speed;
            break;
        case MotionCommand::kForward:
            left = right = cfg_.drive_speed;
            break;
        case MotionCommand::kBack:
            left = right = -cfg_.drive_speed;
            break;
        case MotionCommand::kLeft:  // pivot left
            left = -cfg_.turn_speed;
            right = cfg_.turn_speed;
            break;
        case MotionCommand::kRight:  // pivot right
        case MotionCommand::kTurn:   // timed avoidance turn
            left = cfg_.turn_speed;
            right = -cfg_.turn_speed;
            break;
    }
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
    return ClampLid(lid_ == LidMode::kClosed ? cfg_.lid_closed_deg
                                              : cfg_.lid_open_deg);
}

}  // namespace trashtalk
