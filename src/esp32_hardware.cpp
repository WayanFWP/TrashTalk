#include "esp32_hardware.hpp"

#include <sys/select.h>
#include <unistd.h>

#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <iostream>
#include <sstream>

#include "esp32/protocol.h"
#include "esp32/serial_port.h"
#include "motion_settings.hpp"

namespace trashtalk {
namespace {

void Log(const std::string& line) {
    std::cout << (line + "\n") << std::flush;  // one write: no interleaving
}

std::int64_t NowMs() {
    return std::chrono::duration_cast<std::chrono::milliseconds>(
               std::chrono::steady_clock::now().time_since_epoch())
        .count();
}

std::string F2(float v) {
    char s[32];
    std::snprintf(s, sizeof(s), "%.2f", v);
    return s;
}

}  // namespace

Esp32Hardware::Esp32Hardware(Esp32Config cfg, MotionControlConfig ctl,
                             VelocityEstimatorConfig est, std::string config_path)
    : cfg_(std::move(cfg)), config_path_(std::move(config_path)), ctl_(ctl) {
    ctl_.estimator().config() = est;  // mounting fields are synced from ctl in Step()
    Log("[ESP32] serial bridge on " + cfg_.device +
        " (closed-loop motor control runs on the Pi)");
    thread_ = std::thread([this] { Run(); });
}

Esp32Hardware::~Esp32Hardware() { Shutdown(); }

// ------------------------------------------------------------ HardwareIface --
void Esp32Hardware::SetMotion(MotionCommand m) {
    const std::lock_guard<std::mutex> lock(mtx_);
    requested_ = m;  // coalesced: a STOP+TURN pair before the next step = TURN
    if (m == motion_) return;
    motion_ = m;
    Log(std::string("[MOTOR] ") + MotionName(m) + (link_up_ ? " (esp32)" : " (esp32 link down)"));
}

void Esp32Hardware::SetFace(FaceMode f) {
    const std::lock_guard<std::mutex> lock(mtx_);
    if (f == face_) return;
    face_ = f;
    Log(std::string("[FACE] ") + FaceName(f));  // no face hardware
}

void Esp32Hardware::SetLid(LidMode l) {
    const std::lock_guard<std::mutex> lock(mtx_);
    if (l == lid_) return;
    lid_ = l;
    Log(std::string("[LID] ") + LidName(l) + " (esp32 servo " + std::to_string(LidAngle(l)) +
        " deg)");
    CmdServoPayload c{static_cast<std::uint8_t>(LidAngle(l))};
    SendFrame(CMD_SERVO, &c, sizeof(c));
    last_servo_tx_ms_ = NowMs();
}

MotionCommand Esp32Hardware::last_motion() const {
    const std::lock_guard<std::mutex> lock(mtx_);
    return motion_;
}

FaceMode Esp32Hardware::last_face() const {
    const std::lock_guard<std::mutex> lock(mtx_);
    return face_;
}

LidMode Esp32Hardware::last_lid() const {
    const std::lock_guard<std::mutex> lock(mtx_);
    return lid_;
}

std::vector<Event> Esp32Hardware::TakeEvents() {
    const std::lock_guard<std::mutex> lock(mtx_);
    std::vector<Event> out;
    out.swap(events_);
    return out;
}

int Esp32Hardware::LidAngle(LidMode l) const {
    switch (l) {
        case LidMode::kClosed: return cfg_.lid_closed_deg;
        case LidMode::kOpen: return cfg_.lid_open_deg;
        case LidMode::kSpeaking: return cfg_.lid_speaking_deg;
    }
    return cfg_.lid_closed_deg;
}

// ------------------------------------------------------------------ serial --
bool Esp32Hardware::OpenPort() {
    fd_ = serial_open(cfg_.device.c_str(), 0);
    if (fd_ < 0) return false;
    have_esp_ms_ = false;
    return true;
}

void Esp32Hardware::ClosePort() {
    if (fd_ >= 0) close(fd_);
    fd_ = -1;
}

void Esp32Hardware::SendFrame(std::uint8_t type, const void* payload, std::uint8_t len) {
    if (fd_ < 0) return;
    std::uint8_t buf[FRAME_OVERHEAD + FRAME_MAX_PAYLOAD];
    const std::size_t n = frame_build(buf, type, tx_seq_++, payload, len);
    if (write(fd_, buf, n) != static_cast<ssize_t>(n)) {
        Log(std::string("[ESP32] write failed: ") + std::strerror(errno) + " -> reopening");
        ClosePort();
    }
}

void Esp32Hardware::SendMotor(const MotorOutput& out) {
    if (out.stop()) {
        SendFrame(CMD_STOP, nullptr, 0);  // 0 = coast on this firmware
    } else {
        CmdMotorPayload c{static_cast<std::int16_t>(out.left),
                          static_cast<std::int16_t>(out.right)};
        SendFrame(CMD_MOTOR, &c, sizeof(c));
    }
    last_tx_ms_ = NowMs();
}

// ----------------------------------------------------------------- sensors --
void Esp32Hardware::PushDistance(int cm, std::int64_t now_ms, bool force) {
    const std::int64_t since = now_ms - sent_ms_;
    const bool changed = cm != sent_cm_ &&
                         (std::abs(cm - sent_cm_) >= cfg_.distance_delta_cm || cm < 0 ||
                          sent_cm_ < 0);
    const bool heartbeat = cm >= 0 && since >= cfg_.distance_heartbeat_ms;
    if (!force && !(changed && since >= cfg_.distance_min_ms) && !heartbeat) return;
    Event e;
    e.type = EventType::kObstacleDistance;
    e.distance_cm = cm;
    events_.push_back(e);
    sent_cm_ = cm;
    sent_ms_ = now_ms;
}

void Esp32Hardware::OnTelemetry(const void* payload) {
    TelemetryPayload t;
    std::memcpy(&t, payload, sizeof(t));
    const std::int64_t now = NowMs();
    ++frames_;
    last_tlm_ms_ = now;

    if (!link_up_) {
        link_up_ = true;
        Log(std::string("[ESP32] link up") + (ever_linked_ ? " (recovered)" : ""));
        ever_linked_ = true;
        servo_reported_ = 255;  // re-send the lid angle if it differs
    }

    // Sample period from the ESP32's own clock (USB jitter does not matter).
    float dt = 0.05f;
    if (have_esp_ms_) {
        if (t.t_ms < last_esp_ms_) {
            Log("[ESP32] reset detected (clock went back) -> controller restarted");
            ctl_.Halt();  // requested_ restarts it with a fresh heading lock
        } else {
            dt = (t.t_ms - last_esp_ms_) * 1e-3f;
        }
    }
    last_esp_ms_ = t.t_ms;
    have_esp_ms_ = true;

    const bool imu_ok = (t.flags & TLM_FLAG_IMU_OK) != 0;
    if (imu_ok != imu_ok_) {
        Log(imu_ok ? "[ESP32] IMU ok -> closed loop"
                   : "[ESP32] IMU missing -> open-loop PWM");
        imu_ok_ = imu_ok;
    }

    ImuSample s;
    s.dt = dt;
    s.imu_ok = imu_ok;
    s.yaw_deg = t.yaw;
    s.gyro_dps[0] = t.gx;
    s.gyro_dps[1] = t.gy;
    s.gyro_dps[2] = t.gz;
    s.lin_acc[0] = t.lax;
    s.lin_acc[1] = t.lay;
    s.lin_acc[2] = t.laz;

    ctl_.SetMotion(requested_);
    SafetyEvent ev = SafetyEvent::kNone;
    const MotorOutput out = ctl_.Step(s, &ev);
    SendMotor(out);

    if (ev != SafetyEvent::kNone) {
        if (ev == SafetyEvent::kBump) ++bumps_;
        else ++stalls_;
        requested_ = MotionCommand::kStop;
        Log(std::string("[ESP32] ") + SafetyEventName(ev) + " while " + MotionName(motion_) +
            " v=" + F2(ctl_.estimator().speed()) + " ax=" + F2(ctl_.estimator().accel_fwd()) +
            " -> motors cut");
        motion_ = MotionCommand::kStop;
        if (ev != SafetyEvent::kPivotStall) {
            // The FSM's obstacle rule (STOP + TURN) does the escape.
            obstacle_until_ms_ = now + cfg_.obstacle_hold_ms;
            PushDistance(0, now, true);
        }
    }

    if (ctl_.sign_fault() && !warned_sign_) {
        warned_sign_ = true;
        Log("[ESP32] WARN DMP yaw and gyro z disagree in sign -> heading hold disabled. "
            "Fix with `ctl yaw_sign 1` or `ctl yaw_sign -1`, then `ctl reset`.");
    }

    // Lid: the firmware boots at its own start angle and has no servo
    // failsafe, so keep it at the angle the FSM wants.
    servo_reported_ = t.servo_deg;
    if (t.servo_deg != LidAngle(lid_) && now - last_servo_tx_ms_ >= 200) {
        CmdServoPayload c{static_cast<std::uint8_t>(LidAngle(lid_))};
        SendFrame(CMD_SERVO, &c, sizeof(c));
        last_servo_tx_ms_ = now;
    }

    // Sonar -> FSM. "distance 0" while an obstacle hold is active.
    last_raw_cm_ = t.dist_cm < 0 ? -1 : static_cast<int>(std::lround(t.dist_cm));
    if (obstacle_until_ms_ != 0 && now >= obstacle_until_ms_) {
        obstacle_until_ms_ = 0;
        PushDistance(last_raw_cm_, now, true);  // real distance right away
    } else {
        PushDistance(obstacle_until_ms_ ? 0 : last_raw_cm_, now, false);
    }

    if (csv_.is_open()) {
        csv_ << (now - csv_t0_) / 1000.0 << ',' << ctl_.CsvRow() << ',' << last_raw_cm_ << '\n';
    }
}

void Esp32Hardware::CheckLink(std::int64_t now_ms) {
    if (!link_up_ || now_ms - last_tlm_ms_ <= cfg_.link_timeout_ms) return;
    link_up_ = false;
    ++link_losses_;
    ctl_.Halt();
    Log("[ESP32] link lost (no telemetry for " + std::to_string(cfg_.link_timeout_ms) +
        " ms) -> STOP");
    obstacle_until_ms_ = 0;
    PushDistance(-1, now_ms, true);  // invalid reading -> FSM safety STOP
}

// -------------------------------------------------------------------- loop --
void Esp32Hardware::Run() {
    FrameParser parser;
    parser_init(&parser);
    bool open_warned = false;

    while (running_) {
        int fd;
        {
            const std::lock_guard<std::mutex> lock(mtx_);
            const std::int64_t now = NowMs();
            if (fd_ < 0 && now - last_open_try_ms_ >= 1000) {
                last_open_try_ms_ = now;
                if (OpenPort()) {
                    Log("[ESP32] opened " + cfg_.device +
                        " (the ESP32 may reset and recalibrate the IMU: keep the robot still)");
                    open_warned = false;
                    parser_init(&parser);
                } else if (!open_warned) {
                    Log("[ESP32] cannot open " + cfg_.device + ": " + std::strerror(errno) +
                        " (retrying every 1 s)");
                    open_warned = true;
                }
            }
            fd = fd_;
        }

        if (fd < 0) {
            usleep(20000);
            const std::lock_guard<std::mutex> lock(mtx_);
            CheckLink(NowMs());
            continue;
        }

        fd_set rfds;
        FD_ZERO(&rfds);
        FD_SET(fd, &rfds);
        timeval tv{0, 20000};
        const int r = select(fd + 1, &rfds, nullptr, nullptr, &tv);
        std::uint8_t buf[512];
        ssize_t n = 0;
        bool hangup = false;
        if (r > 0) {
            n = read(fd, buf, sizeof(buf));
            if (n == 0 || (n < 0 && errno != EAGAIN && errno != EINTR)) hangup = true;
        } else if (r < 0 && errno != EINTR) {
            hangup = true;
        }

        const std::lock_guard<std::mutex> lock(mtx_);
        for (ssize_t i = 0; i < n; ++i) {
            if (parser_feed(&parser, buf[i]) && parser.type == FRAME_TYPE_TELEMETRY &&
                parser.len == sizeof(TelemetryPayload)) {
                OnTelemetry(parser.payload);
            }
        }
        if (hangup) {
            Log("[ESP32] serial port closed (USB unplugged?) -> reopening");
            ClosePort();
        }
        const std::int64_t now = NowMs();
        CheckLink(now);
        // Keepalive when telemetry is late: repeat the last command (STOP once
        // the link is declared lost) so the 500 ms ESP32 failsafe stays a
        // last resort.
        if (fd_ >= 0 && now - last_tx_ms_ >= cfg_.keepalive_ms) {
            SendMotor(link_up_ ? ctl_.last_output() : MotorOutput{});
        }
    }
}

void Esp32Hardware::Shutdown() {
    if (!thread_.joinable()) return;
    running_ = false;
    thread_.join();
    const std::lock_guard<std::mutex> lock(mtx_);
    ctl_.Halt();
    for (int i = 0; i < 3 && fd_ >= 0; ++i) {
        SendFrame(CMD_STOP, nullptr, 0);
        usleep(20000);
    }
    if (fd_ >= 0) tcdrain(fd_);
    ClosePort();
    if (csv_.is_open()) csv_.close();
    Log("[ESP32] motors stopped, port closed");
}

// ----------------------------------------------------------------- console --
std::string Esp32Hardware::HandleConsole(const std::string& args) {
    std::istringstream in(args);
    std::string op;
    in >> op;
    const std::lock_guard<std::mutex> lock(mtx_);
    MotionControlConfig& c = ctl_.config();
    auto usage = [](const char* u) { return std::string("[CTRL] usage: ctl ") + u; };

    if (op.empty() || op == "status") {
        char s[200];
        std::snprintf(s, sizeof(s),
                      "\n[ESP32] port=%s open=%d link=%d imu=%d frames=%u link_losses=%u "
                      "bumps=%u stalls=%u dist=%d servo=%u",
                      cfg_.device.c_str(), fd_ >= 0 ? 1 : 0, link_up_ ? 1 : 0, imu_ok_ ? 1 : 0,
                      frames_, link_losses_, bumps_, stalls_, last_raw_cm_, servo_reported_);
        return ctl_.Status() + s;
    }
    if (op == "cl") {
        int v;
        if (!(in >> v)) return usage("cl <0|1>");
        c.closed_loop = v != 0;
        return std::string("[CTRL] closed loop ") + (c.closed_loop ? "on" : "off (open-loop PWM)");
    }
    if (op == "heading") {
        float kp, ki, kd;
        if (!(in >> kp >> ki >> kd)) return usage("heading <kp> <ki> <kd>");
        c.heading_kp = kp; c.heading_ki = ki; c.heading_kd = kd;
        return "[CTRL] heading gains " + F2(kp) + " " + F2(ki) + " " + F2(kd);
    }
    if (op == "rate") {
        float kp, ki;
        if (!(in >> kp >> ki)) return usage("rate <kp> <ki>");
        c.rate_kp = kp; c.rate_ki = ki;
        return "[CTRL] turn-rate gains " + F2(kp) + " " + F2(ki);
    }
    if (op == "turn_dps") {
        float v;
        if (!(in >> v)) return usage("turn_dps <deg/s>");
        c.turn_rate_dps = v < 10 ? 10 : (v > 360 ? 360 : v);
        return "[CTRL] turn rate " + F2(c.turn_rate_dps) + " deg/s";
    }
    if (op == "speed") {
        int d, t, p;
        if (!(in >> d >> t >> p)) return usage("speed <drive> <turn> <patrol>   (0..255)");
        auto cl = [](int v) { return v < 0 ? 0 : (v > 255 ? 255 : v); };
        c.speed_drive = cl(d); c.speed_turn = cl(t); c.speed_patrol = cl(p);
        return "[CTRL] speeds (next motion) " + std::to_string(c.speed_drive) + "/" +
               std::to_string(c.speed_turn) + "/" + std::to_string(c.speed_patrol);
    }
    if (op == "trim") {
        int l, r;
        if (!(in >> l >> r)) return usage("trim <left%> <right%>   (50..100)");
        auto cl = [](int v) { return v < 50 ? 50 : (v > 100 ? 100 : v); };
        c.trim_l = cl(l); c.trim_r = cl(r);
        return "[CTRL] trim " + std::to_string(c.trim_l) + "/" + std::to_string(c.trim_r);
    }
    if (op == "min_duty") {
        int v;
        if (!(in >> v)) return usage("min_duty <0..200>");
        c.min_duty = v < 0 ? 0 : (v > 200 ? 200 : v);
        return "[CTRL] min duty " + std::to_string(c.min_duty);
    }
    if (op == "stall") {
        int v;
        if (!(in >> v)) return usage("stall <0|1>");
        c.stall_detect = v != 0;
        return std::string("[CTRL] stall detection ") + (c.stall_detect ? "on" : "off");
    }
    if (op == "stall_dev") {
        float v;
        if (!(in >> v)) return usage("stall_dev <m/s^2>");
        ctl_.estimator().config().still_acc_dev_driving = v < 0 ? 0 : (v > 2 ? 2 : v);
        return "[CTRL] stall threshold (acc_dev while driving) " + F2(v);
    }
    if (op == "bump") {
        float v;
        if (!(in >> v)) return usage("bump <m/s^2>");
        c.bump_decel_mps2 = v;
        return "[CTRL] bump threshold " + F2(v) + " m/s^2";
    }
    if (op == "yaw_sign" || op == "gyro_sign") {
        float v;
        if (!(in >> v) || (v != 1.0f && v != -1.0f)) return usage((op + " <1|-1>").c_str());
        (op == "yaw_sign" ? c.yaw_sign : c.gyro_sign) = v;
        return "[CTRL] " + op + " " + F2(v) + " (then `ctl reset`)";
    }
    if (op == "reset") {
        // Zero the ESP32 yaw, clear a sign fault, re-lock the heading.
        SendFrame(CMD_RESET_YAW, nullptr, 0);
        const MotionCommand keep = requested_;
        MotionControlConfig cfg = c;
        VelocityEstimatorConfig ecfg = ctl_.estimator().config();
        ctl_ = MotionController(cfg);
        ctl_.estimator().config() = ecfg;
        requested_ = keep;
        warned_sign_ = false;
        return "[CTRL] yaw zeroed, controller reset";
    }
    if (op == "reload") {
        // The file is the source of truth: keys missing from it go back to the
        // built-in defaults, and earlier `ctl ...` edits are replaced.
        std::string path;
        in >> path;
        if (path.empty()) path = config_path_.empty() ? kMotionConfigPath : config_path_;
        MotionSettings s;
        std::vector<std::string> msgs;
        const bool ok = LoadMotionSettings(path, s, msgs);
        std::string reply;
        for (const auto& m : msgs) reply += "[CONFIG] " + m + "\n";
        if (!ok) return reply + "[CTRL] reload failed, settings unchanged";
        s.esp.device = cfg_.device;  // the open port stays; serial_device needs a restart
        cfg_ = s.esp;
        ctl_.config() = s.ctl;
        ctl_.estimator().config() = s.est;  // keeps the estimator state
        config_path_ = path;
        return reply + "[CTRL] reloaded " + path + " (speeds apply from the next motion)";
    }
    if (op == "log") {
        std::string path;
        in >> path;
        if (path.empty()) return usage("log <file.csv> | ctl log off");
        if (csv_.is_open()) csv_.close();
        if (path == "off" || path == "0") return "[CTRL] CSV log off";
        csv_.open(path);
        if (!csv_) return "[CTRL] cannot open " + path;
        csv_t0_ = NowMs();
        csv_ << "t_s," << MotionController::CsvHeader() << ",dist_cm\n";
        return "[CTRL] CSV log (one row per telemetry frame) -> " + path;
    }
    return "[CTRL] unknown: ctl " + args +
           "  (status cl heading rate turn_dps speed trim min_duty stall stall_dev bump "
           "yaw_sign gyro_sign reset reload log)";
}

}  // namespace trashtalk
