#include "robot_config.hpp"

#include <cctype>
#include <cerrno>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <sstream>
#include <vector>

namespace trashtalk {
namespace {

std::string StripComments(const std::string& input) {
    std::string out;
    out.reserve(input.size());
    bool in_str = false;
    bool escaped = false;
    for (std::size_t i = 0; i < input.size(); ++i) {
        const char c = input[i];
        if (in_str) {
            out.push_back(c);
            if (escaped) {
                escaped = false;
            } else if (c == '\\') {
                escaped = true;
            } else if (c == '"') {
                in_str = false;
            }
            continue;
        }
        if (c == '"') {
            in_str = true;
            out.push_back(c);
            continue;
        }
        if (c == '#' || (c == '/' && i + 1 < input.size() && input[i + 1] == '/')) {
            while (i < input.size() && input[i] != '\n') ++i;
            if (i < input.size()) out.push_back('\n');
            continue;
        }
        out.push_back(c);
    }
    return out;
}

bool ParseInt(const std::string& raw, int& out) {
    if (raw.empty()) return false;
    try {
        std::size_t idx = 0;
        const int v = std::stoi(raw, &idx, 10);
        if (idx != raw.size()) return false;
        out = v;
        return true;
    } catch (const std::exception&) {
        return false;
    }
}

bool ParseBool(const std::string& raw, bool& out) {
    if (raw == "true" || raw == "1") {
        out = true;
        return true;
    }
    if (raw == "false" || raw == "0") {
        out = false;
        return true;
    }
    return false;
}

std::string JsonEscape(const std::string& s) {
    std::string out;
    for (char c : s) {
        if (c == '"' || c == '\\') out.push_back('\\');
        out.push_back(c);
    }
    return out;
}


// One row per "motion" key; exactly one of i/f/b is set. Drives load, `set`,
// save and `show`, so a new tunable is a single line here.
struct MotionField {
    const char* key;
    int* i;
    float* f;
    bool* b;
    double lo, hi;
};

std::vector<MotionField> MotionFields(MotionSettings& m) {
    MotionControlConfig& c = m.ctl;
    VelocityEstimatorConfig& e = m.est;
    return {
        {"closed_loop", nullptr, nullptr, &c.closed_loop, 0, 0},
        {"min_duty", &c.min_duty, nullptr, nullptr, 0, 200},
        {"slew_per_s", nullptr, &c.slew_per_s, nullptr, 1, 10000},
        {"trim_left", &c.trim_l, nullptr, nullptr, 50, 100},
        {"trim_right", &c.trim_r, nullptr, nullptr, 50, 100},
        {"imu_fwd_axis", &c.fwd_axis, nullptr, nullptr, 0, 2},
        {"imu_fwd_sign", nullptr, &c.fwd_sign, nullptr, -1, 1},
        {"imu_yaw_axis", &c.yaw_axis, nullptr, nullptr, 0, 2},
        {"gyro_sign", nullptr, &c.gyro_sign, nullptr, -1, 1},
        {"yaw_sign", nullptr, &c.yaw_sign, nullptr, -1, 1},
        {"rate_from_yaw", nullptr, nullptr, &c.rate_from_yaw, 0, 0},
        {"gyro_scale", nullptr, &c.gyro_scale, nullptr, 0.01, 1000},
        {"avoid_turn_deg", nullptr, &c.avoid_turn_deg, nullptr, 10, 360},
        {"turn_slow_gain", nullptr, &c.turn_slow_gain, nullptr, 0.1, 20},
        {"turn_min_rate_dps", nullptr, &c.turn_min_rate_dps, nullptr, 1, 200},
        {"turn_done_tol_deg", nullptr, &c.turn_done_tol_deg, nullptr, 0, 45},
        {"turn_stop_lead_s", nullptr, &c.turn_stop_lead_s, nullptr, 0, 1},
        {"heading_kp", nullptr, &c.heading_kp, nullptr, 0, 100},
        {"heading_ki", nullptr, &c.heading_ki, nullptr, 0, 100},
        {"heading_kd", nullptr, &c.heading_kd, nullptr, 0, 100},
        {"heading_corr_max", nullptr, &c.heading_corr_max, nullptr, 0, 255},
        {"heading_i_max", nullptr, &c.heading_i_max, nullptr, 0, 255},
        {"turn_rate_dps", nullptr, &c.turn_rate_dps, nullptr, 10, 360},
        {"rate_kp", nullptr, &c.rate_kp, nullptr, 0, 100},
        {"rate_ki", nullptr, &c.rate_ki, nullptr, 0, 100},
        {"rate_i_max", nullptr, &c.rate_i_max, nullptr, 0, 255},
        {"stall_detect", nullptr, nullptr, &c.stall_detect, 0, 0},
        {"stall_acc_dev", nullptr, &e.still_acc_dev_driving, nullptr, 0, 2},
        {"stall_time_s", nullptr, &e.stall_time_s, nullptr, 0.1, 10},
        {"stall_pwm_frac", nullptr, &e.stall_pwm_frac, nullptr, 0, 1},
        {"bump_decel_mps2", nullptr, &c.bump_decel_mps2, nullptr, 0.5, 50},
        {"imu_zero_ms", &m.imu_zero_ms, nullptr, nullptr, 0, 10000},
        {"obstacle_hold_ms", &m.obstacle_hold_ms, nullptr, nullptr, 0, 10000},
        {"est_v_max_mps", nullptr, &e.v_max_mps, nullptr, 0.01, 5},
        {"est_deadband", nullptr, &e.deadband, nullptr, 0, 0.9},
        {"est_model_tau_s", nullptr, &e.model_tau_s, nullptr, 0.01, 5},
        {"est_fuse_tc_s", nullptr, &e.fuse_tc_s, nullptr, 0.01, 10},
        {"est_still_gyro_dps", nullptr, &e.still_gyro_dps, nullptr, 0, 50},
        {"est_still_acc_dev", nullptr, &e.still_acc_dev, nullptr, 0, 2},
        {"est_still_hold_s", nullptr, &e.still_hold_s, nullptr, 0, 5},
    };
}

// 0 = not a motion key, 1 = applied, -1 = bad value (err set).
int ApplyTableSetting(const std::string& sec, const std::vector<MotionField>& fields,
                      const std::string& section, const std::string& key,
                      const std::string& val, bool is_string, std::string& err) {
    std::string k = key;
    if (section.empty() && k.rfind(sec + ".", 0) == 0) k = k.substr(sec.size() + 1);
    else if (!section.empty() && section != sec) return 0;
    for (const MotionField& f : fields) {
        if (k != f.key) continue;
        const std::string full = sec + "." + k;
        if (is_string) {
            err = full + ": expected a number or boolean, got a string";
            return -1;
        }
        if (f.b) {
            if (!ParseBool(val, *f.b)) {
                err = full + ": expected boolean (true/false/1/0), got '" + val + "'";
                return -1;
            }
            return 1;
        }
        char* end = nullptr;
        const double v = std::strtod(val.c_str(), &end);
        if (val.empty() || *end != '\0' || v < f.lo || v > f.hi ||
            (f.i && v != static_cast<int>(v))) {
            err = full + ": expected " + (f.i ? "integer" : "number") + " in " +
                  std::to_string(f.lo) + ".." + std::to_string(f.hi) + ", got '" + val + "'";
            return -1;
        }
        if (f.i) *f.i = static_cast<int>(v);
        else *f.f = static_cast<float>(v);
        return 1;
    }
    return 0;
}

std::vector<MotionField> MouthFields(MouthConfig& m) {
    return {
        {"enabled", nullptr, nullptr, &m.enabled, 0, 0},
        {"open_min_pct", &m.open_min_pct, nullptr, nullptr, 0, 100},
        {"open_max_pct", &m.open_max_pct, nullptr, nullptr, 0, 100},
        {"syllable_min_ms", &m.syllable_min_ms, nullptr, nullptr, 50, 2000},
        {"syllable_max_ms", &m.syllable_max_ms, nullptr, nullptr, 50, 2000},
        {"pause_every", &m.pause_every, nullptr, nullptr, 1, 50},
        {"pause_ms", &m.pause_ms, nullptr, nullptr, 0, 2000},
        {"max_pct_per_s", &m.max_pct_per_s, nullptr, nullptr, 0, 5000},
    };
}

std::string MotionFieldValue(const MotionField& f) {
    std::ostringstream o;
    if (f.b) o << (*f.b ? "true" : "false");
    else if (f.i) o << *f.i;
    else o << *f.f;
    return o.str();
}

bool ApplySetting(RobotSettings& s, const std::string& section,
                  const std::string& key, const std::string& val,
                  bool is_string, std::string& err) {
    const std::string full = section.empty() ? key : (section + "." + key);
    auto match = [&](const char* sec, const char* k) {
        if (section.empty()) return key == k || key == (std::string(sec) + "." + k);
        return section == sec && key == k;
    };

    int iv = 0;
    bool bv = false;
    auto require_int = [&]() {
        if (is_string || !ParseInt(val, iv)) {
            err = full + ": expected integer, got '" + val + "'";
            return false;
        }
        return true;
    };
    auto require_bool = [&]() {
        if (is_string || !ParseBool(val, bv)) {
            err = full + ": expected boolean (true/false/1/0), got '" + val + "'";
            return false;
        }
        return true;
    };

    if (match("controller", "obstacle_threshold_cm")) {
        if (!require_int()) return false;
        s.controller.obstacle_threshold_cm = iv;
    } else if (match("controller", "resume_clear_cm")) {
        if (!require_int()) return false;
        s.controller.resume_clear_cm = iv;
    } else if (match("controller", "avoid_pause_ms")) {
        if (!require_int()) return false;
        s.controller.avoid_pause = std::chrono::milliseconds(iv);
    } else if (match("controller", "turn_duration_ms")) {
        if (!require_int()) return false;
        s.controller.turn_duration = std::chrono::milliseconds(iv);
    } else if (match("controller", "max_turn_attempts")) {
        if (!require_int()) return false;
        s.controller.max_turn_attempts = iv;
    } else if (match("controller", "cooldown_s")) {
        if (!require_int()) return false;
        s.controller.cooldown = std::chrono::seconds(iv);
    } else if (match("controller", "take_hold_s")) {
        if (!require_int()) return false;
        s.controller.take_hold = std::chrono::seconds(iv);
    } else if (match("controller", "tts_timeout_s")) {
        if (!require_int()) return false;
        s.controller.tts_timeout = std::chrono::seconds(iv);
    } else if (match("controller", "lid_toggle_ms")) {
        if (!require_int()) return false;
        s.controller.lid_toggle = std::chrono::milliseconds(iv);
    } else if (match("controller", "avoid_settle_ms")) {
        if (!require_int()) return false;
        s.controller.avoid_settle = std::chrono::milliseconds(iv);
    } else if (match("controller", "avoid_back_ms")) {
        if (!require_int()) return false;
        s.controller.avoid_back = std::chrono::milliseconds(iv);
    } else if (match("controller", "avoid_turn_timeout_ms")) {
        if (!require_int()) return false;
        s.controller.avoid_turn_timeout = std::chrono::milliseconds(iv);
    } else if (match("controller", "allow_motion_during_manual_speech")) {
        if (!require_bool()) return false;
        s.controller.allow_motion_during_manual_speech = bv;
    } else if (match("serial", "device")) {
        if (val.empty()) {
            err = full + ": device must not be empty";
            return false;
        }
        s.serial.device = val;
    } else if (match("serial", "baud")) {
        if (!require_int()) return false;
        s.serial.baud = iv;
    } else if (match("serial", "drive_speed")) {
        if (!require_int()) return false;
        s.serial.drive_speed = iv;
    } else if (match("serial", "turn_speed")) {
        if (!require_int()) return false;
        s.serial.turn_speed = iv;
    } else if (match("serial", "patrol_speed")) {
        if (!require_int()) return false;
        s.serial.patrol_speed = iv;
    } else if (match("serial", "lid_closed_deg")) {
        if (!require_int()) return false;
        s.serial.lid_closed_deg = iv;
    } else if (match("serial", "lid_open_deg")) {
        if (!require_int()) return false;
        s.serial.lid_open_deg = iv;
    } else if (match("serial", "lid_safe_min_deg")) {
        if (!require_int()) return false;
        s.serial.lid_safe_min_deg = iv;
    } else if (match("serial", "lid_safe_max_deg")) {
        if (!require_int()) return false;
        s.serial.lid_safe_max_deg = iv;
    } else if (match("serial", "keepalive_ms")) {
        if (!require_int()) return false;
        s.serial.keepalive = std::chrono::milliseconds(iv);
    } else if (match("serial", "link_timeout_ms")) {
        if (!require_int()) return false;
        s.serial.link_timeout = std::chrono::milliseconds(iv);
    } else if (match("serial", "reopen_interval_ms")) {
        if (!require_int()) return false;
        s.serial.reopen_interval = std::chrono::milliseconds(iv);
    } else if (match("serial", "invert_motors")) {
        if (!require_bool()) return false;
        s.serial.invert_motors = bv;
    } else if (match("serial", "sonar_to_fsm")) {
        if (!require_bool()) return false;
        s.serial.sonar_to_fsm = bv;
    } else if (match("bridge", "vision_stale_ms")) {
        if (!require_int()) return false;
        s.bridge.vision_stale = std::chrono::milliseconds(iv);
    } else if (match("bridge", "default_speech_timeout_ms")) {
        if (!require_int()) return false;
        s.bridge.default_speech_timeout = std::chrono::milliseconds(iv);
    } else if (match("bridge", "manual_lid_toggle_ms")) {
        if (!require_int()) return false;
        s.bridge.lid_toggle = std::chrono::milliseconds(iv);
    } else {
        int r = ApplyTableSetting("motion", MotionFields(s.motion), section, key, val,
                                  is_string, err);
        if (r == 0) {
            r = ApplyTableSetting("mouth", MouthFields(s.mouth), section, key, val,
                                  is_string, err);
        }
        if (r == 0) err = "unknown config key '" + full + "'";
        return r == 1;
    }
    return true;
}

class JsonCursor {
public:
    explicit JsonCursor(std::string src) : s_(std::move(src)) {}

    bool ParseRoot(RobotSettings& out, std::string& err) {
        SkipWs();
        if (!Expect('{', err)) return false;
        if (!ParseObject("", out, err)) return false;
        SkipWs();
        if (pos_ != s_.size()) {
            err = "unexpected trailing content after root object";
            return false;
        }
        return true;
    }

private:
    void SkipWs() {
        while (pos_ < s_.size() &&
               std::isspace(static_cast<unsigned char>(s_[pos_]))) {
            ++pos_;
        }
    }

    bool Expect(char ch, std::string& err) {
        SkipWs();
        if (pos_ >= s_.size() || s_[pos_] != ch) {
            err = std::string("expected '") + ch + "'";
            return false;
        }
        ++pos_;
        return true;
    }

    bool ReadString(std::string& out, std::string& err) {
        if (!Expect('"', err)) return false;
        out.clear();
        while (pos_ < s_.size()) {
            const char c = s_[pos_++];
            if (c == '"') return true;
            if (c == '\\') {
                if (pos_ >= s_.size()) {
                    err = "unterminated escape in string";
                    return false;
                }
                const char esc = s_[pos_++];
                out.push_back(esc);
            } else {
                out.push_back(c);
            }
        }
        err = "unterminated string literal";
        return false;
    }

    bool ReadBareToken(std::string& out, std::string& err) {
        SkipWs();
        const std::size_t start = pos_;
        while (pos_ < s_.size()) {
            const char c = s_[pos_];
            if (c == ',' || c == '}' || std::isspace(static_cast<unsigned char>(c))) {
                break;
            }
            ++pos_;
        }
        if (pos_ == start) {
            err = "expected value";
            return false;
        }
        out = s_.substr(start, pos_ - start);
        return true;
    }

    bool ParseObject(const std::string& section, RobotSettings& out,
                     std::string& err) {
        SkipWs();
        if (pos_ < s_.size() && s_[pos_] == '}') {
            ++pos_;
            return true;
        }
        for (;;) {
            std::string key;
            if (!ReadString(key, err)) return false;
            if (!Expect(':', err)) return false;
            SkipWs();
            if (pos_ >= s_.size()) {
                err = "unexpected end of config";
                return false;
            }
            if (s_[pos_] == '{') {
                if (!section.empty()) {
                    err = "unexpected nested object under '" + section + "'";
                    return false;
                }
                ++pos_;
                if (!ParseObject(key, out, err)) return false;
            } else {
                std::string val;
                bool is_string = false;
                if (s_[pos_] == '"') {
                    is_string = true;
                    if (!ReadString(val, err)) return false;
                } else {
                    if (!ReadBareToken(val, err)) return false;
                }
                if (!ApplySetting(out, section, key, val, is_string, err)) {
                    return false;
                }
            }
            SkipWs();
            if (pos_ < s_.size() && s_[pos_] == ',') {
                ++pos_;
                continue;
            }
            if (pos_ < s_.size() && s_[pos_] == '}') {
                ++pos_;
                return true;
            }
            err = "expected ',' or '}'";
            return false;
        }
    }

    std::string s_;
    std::size_t pos_{0};
};

}  // namespace

bool ValidateRobotSettings(const RobotSettings& s, std::string& err) {
    if (s.controller.obstacle_threshold_cm < 20) {
        err = "obstacle_threshold_cm must be >= 20 cm";
        return false;
    }
    if (s.controller.resume_clear_cm < s.controller.obstacle_threshold_cm) {
        err = "resume_clear_cm must be >= obstacle_threshold_cm";
        return false;
    }
    if (s.controller.avoid_pause.count() < 0 ||
        s.controller.turn_duration.count() <= 0 ||
        s.controller.max_turn_attempts < 1 ||
        s.controller.cooldown.count() < 0 || s.controller.take_hold.count() < 0 ||
        s.controller.tts_timeout.count() < 1 ||
        s.controller.lid_toggle.count() < 50 ||
        s.controller.avoid_settle.count() < 0 || s.controller.avoid_settle.count() > 5000 ||
        s.controller.avoid_back.count() < 0 || s.controller.avoid_back.count() > 5000 ||
        s.controller.avoid_turn_timeout.count() < 500 ||
        s.controller.avoid_turn_timeout.count() > 20000) {
        err = "controller timing/attempt values out of range";
        return false;
    }
    if (s.serial.device.empty()) {
        err = "serial.device must not be empty";
        return false;
    }
    if (!IsSupportedSerialBaud(s.serial.baud)) {
        err = "unsupported serial.baud " + std::to_string(s.serial.baud);
        return false;
    }
    for (int spd : {s.serial.drive_speed, s.serial.turn_speed, s.serial.patrol_speed}) {
        if (spd < 0 || spd > 255) {
            err = "motor speeds must be in 0..255";
            return false;
        }
    }
    if (s.serial.lid_safe_min_deg < 0 || s.serial.lid_safe_max_deg > 180 ||
        s.serial.lid_safe_min_deg > s.serial.lid_safe_max_deg) {
        err = "lid_safe_min_deg/lid_safe_max_deg must satisfy 0 <= min <= max <= 180";
        return false;
    }
    if (s.serial.lid_closed_deg < s.serial.lid_safe_min_deg ||
        s.serial.lid_closed_deg > s.serial.lid_safe_max_deg ||
        s.serial.lid_open_deg < s.serial.lid_safe_min_deg ||
        s.serial.lid_open_deg > s.serial.lid_safe_max_deg) {
        err = "lid_closed_deg and lid_open_deg must stay inside [lid_safe_min_deg, lid_safe_max_deg]";
        return false;
    }
    if (s.serial.keepalive.count() <= 0 ||
        s.serial.link_timeout <= s.serial.keepalive ||
        s.serial.reopen_interval.count() < 100) {
        err = "serial timing values invalid (need 0 < keepalive < link_timeout)";
        return false;
    }
    for (float sg : {s.motion.ctl.fwd_sign, s.motion.ctl.gyro_sign, s.motion.ctl.yaw_sign}) {
        if (sg != 1.0f && sg != -1.0f) {
            err = "motion imu_fwd_sign/gyro_sign/yaw_sign must be 1 or -1";
            return false;
        }
    }
    if (s.motion.ctl.fwd_axis == s.motion.ctl.yaw_axis) {
        err = "motion imu_fwd_axis and imu_yaw_axis must differ";
        return false;
    }
    if (s.mouth.open_min_pct > s.mouth.open_max_pct ||
        s.mouth.syllable_min_ms > s.mouth.syllable_max_ms) {
        err = "mouth min values must not exceed their max values";
        return false;
    }
    if (s.bridge.vision_stale.count() <= 0 ||
        s.bridge.default_speech_timeout.count() <= 0 ||
        s.bridge.lid_toggle.count() < 50) {
        err = "bridge timing values out of range";
        return false;
    }
    return true;
}

bool LoadRobotSettings(const std::string& path, RobotSettings& out, std::string& err) {
    std::ifstream in(path);
    if (!in) {
        err = "cannot open " + path + ": " + std::strerror(errno);
        return false;
    }
    std::ostringstream ss;
    ss << in.rdbuf();
    RobotSettings candidate = out;
    JsonCursor cursor(StripComments(ss.str()));
    if (!cursor.ParseRoot(candidate, err)) {
        err = path + ": " + err;
        return false;
    }
    if (!ValidateRobotSettings(candidate, err)) {
        err = path + ": " + err;
        return false;
    }
    out = candidate;
    return true;
}

bool SaveRobotSettings(const std::string& path, const RobotSettings& s,
                       std::string& err) {
    if (!ValidateRobotSettings(s, err)) return false;

    const std::string tmp = path + ".tmp";
    {
        std::ofstream out(tmp, std::ios::trunc);
        if (!out) {
            err = "cannot open " + tmp + ": " + std::strerror(errno);
            return false;
        }
        out << "{\n"
            << "  \"controller\": {\n"
            << "    \"obstacle_threshold_cm\": " << s.controller.obstacle_threshold_cm << ",\n"
            << "    \"resume_clear_cm\": " << s.controller.resume_clear_cm << ",\n"
            << "    \"avoid_pause_ms\": " << s.controller.avoid_pause.count() << ",\n"
            << "    \"turn_duration_ms\": " << s.controller.turn_duration.count() << ",\n"
            << "    \"max_turn_attempts\": " << s.controller.max_turn_attempts << ",\n"
            << "    \"cooldown_s\": " << s.controller.cooldown.count() << ",\n"
            << "    \"take_hold_s\": " << s.controller.take_hold.count() << ",\n"
            << "    \"tts_timeout_s\": " << s.controller.tts_timeout.count() << ",\n"
            << "    \"lid_toggle_ms\": " << s.controller.lid_toggle.count() << ",\n"
            << "    \"avoid_settle_ms\": " << s.controller.avoid_settle.count() << ",\n"
            << "    \"avoid_back_ms\": " << s.controller.avoid_back.count() << ",\n"
            << "    \"avoid_turn_timeout_ms\": " << s.controller.avoid_turn_timeout.count() << ",\n"
            << "    \"allow_motion_during_manual_speech\": "
            << (s.controller.allow_motion_during_manual_speech ? "true" : "false") << "\n"
            << "  },\n"
            << "  \"serial\": {\n"
            << "    \"device\": \"" << JsonEscape(s.serial.device) << "\",\n"
            << "    \"baud\": " << s.serial.baud << ",\n"
            << "    \"drive_speed\": " << s.serial.drive_speed << ",\n"
            << "    \"turn_speed\": " << s.serial.turn_speed << ",\n"
            << "    \"patrol_speed\": " << s.serial.patrol_speed << ",\n"
            << "    \"lid_closed_deg\": " << s.serial.lid_closed_deg << ",\n"
            << "    \"lid_open_deg\": " << s.serial.lid_open_deg << ",\n"
            << "    \"lid_safe_min_deg\": " << s.serial.lid_safe_min_deg << ",\n"
            << "    \"lid_safe_max_deg\": " << s.serial.lid_safe_max_deg << ",\n"
            << "    \"keepalive_ms\": " << s.serial.keepalive.count() << ",\n"
            << "    \"link_timeout_ms\": " << s.serial.link_timeout.count() << ",\n"
            << "    \"reopen_interval_ms\": " << s.serial.reopen_interval.count() << ",\n"
            << "    \"invert_motors\": " << (s.serial.invert_motors ? "true" : "false") << ",\n"
            << "    \"sonar_to_fsm\": " << (s.serial.sonar_to_fsm ? "true" : "false") << "\n"
            << "  },\n"
            << "  \"bridge\": {\n"
            << "    \"vision_stale_ms\": " << s.bridge.vision_stale.count() << ",\n"
            << "    \"default_speech_timeout_ms\": "
            << s.bridge.default_speech_timeout.count() << ",\n"
            << "    \"manual_lid_toggle_ms\": " << s.bridge.lid_toggle.count() << "\n"
            << "  },\n"
            << "  \"motion\": {\n";
        RobotSettings copy = s;
        const std::vector<MotionField> fields = MotionFields(copy.motion);
        for (std::size_t i = 0; i < fields.size(); ++i) {
            out << "    \"" << fields[i].key << "\": " << MotionFieldValue(fields[i])
                << (i + 1 < fields.size() ? ",\n" : "\n");
        }
        out << "  },\n"
            << "  \"mouth\": {\n";
        const std::vector<MotionField> mf = MouthFields(copy.mouth);
        for (std::size_t i = 0; i < mf.size(); ++i) {
            out << "    \"" << mf[i].key << "\": " << MotionFieldValue(mf[i])
                << (i + 1 < mf.size() ? ",\n" : "\n");
        }
        out << "  }\n"
            << "}\n";
        out.flush();
        if (!out) {
            err = "failed writing " + tmp;
            std::remove(tmp.c_str());
            return false;
        }
    }
    if (std::rename(tmp.c_str(), path.c_str()) != 0) {
        err = "cannot rename " + tmp + " -> " + path + ": " + std::strerror(errno);
        std::remove(tmp.c_str());
        return false;
    }
    return true;
}

bool SetRobotSettingByKey(RobotSettings& settings, const std::string& key,
                          const std::string& value, std::string& err) {
    RobotSettings candidate = settings;
    const bool is_str = (key == "device" || key == "serial.device");
    if (!ApplySetting(candidate, "", key, value, is_str, err)) return false;
    if (!ValidateRobotSettings(candidate, err)) return false;
    settings = candidate;
    return true;
}

std::string FormatRobotSettings(const RobotSettings& s) {
    std::ostringstream out;
    out << "[CAL] controller:"
        << " obstacle_threshold_cm=" << s.controller.obstacle_threshold_cm
        << " resume_clear_cm=" << s.controller.resume_clear_cm
        << " avoid_pause_ms=" << s.controller.avoid_pause.count()
        << " turn_duration_ms=" << s.controller.turn_duration.count()
        << " max_turn_attempts=" << s.controller.max_turn_attempts
        << " cooldown_s=" << s.controller.cooldown.count()
        << " take_hold_s=" << s.controller.take_hold.count()
        << " tts_timeout_s=" << s.controller.tts_timeout.count()
        << " lid_toggle_ms=" << s.controller.lid_toggle.count()
        << " avoid_settle_ms=" << s.controller.avoid_settle.count()
        << " avoid_back_ms=" << s.controller.avoid_back.count()
        << " avoid_turn_timeout_ms=" << s.controller.avoid_turn_timeout.count()
        << " allow_motion_during_manual_speech="
        << (s.controller.allow_motion_during_manual_speech ? "true" : "false")
        << "\n[CAL] serial:"
        << " device=" << s.serial.device
        << " baud=" << s.serial.baud
        << " drive_speed=" << s.serial.drive_speed
        << " turn_speed=" << s.serial.turn_speed
        << " patrol_speed=" << s.serial.patrol_speed
        << " lid_closed_deg=" << s.serial.lid_closed_deg
        << " lid_open_deg=" << s.serial.lid_open_deg
        << " lid_safe_min_deg=" << s.serial.lid_safe_min_deg
        << " lid_safe_max_deg=" << s.serial.lid_safe_max_deg
        << " keepalive_ms=" << s.serial.keepalive.count()
        << " link_timeout_ms=" << s.serial.link_timeout.count()
        << " reopen_interval_ms=" << s.serial.reopen_interval.count()
        << " invert_motors=" << (s.serial.invert_motors ? "true" : "false")
        << " sonar_to_fsm=" << (s.serial.sonar_to_fsm ? "true" : "false")
        << "\n[CAL] bridge:"
        << " vision_stale_ms=" << s.bridge.vision_stale.count()
        << " default_speech_timeout_ms=" << s.bridge.default_speech_timeout.count()
        << " manual_lid_toggle_ms=" << s.bridge.lid_toggle.count()
        << "\n[CAL] motion:";
    RobotSettings copy = s;
    for (const MotionField& f : MotionFields(copy.motion)) {
        out << " " << f.key << "=" << MotionFieldValue(f);
    }
    out << "\n[CAL] mouth:";
    for (const MotionField& f : MouthFields(copy.mouth)) {
        out << " " << f.key << "=" << MotionFieldValue(f);
    }
    return out.str();
}

}  // namespace trashtalk
