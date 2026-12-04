#include "motion_settings.hpp"

#include <cctype>
#include <cmath>
#include <fstream>
#include <functional>
#include <map>
#include <sstream>

namespace trashtalk {
namespace {

// ---------------------------------------------------------- tiny JSON reader --
// Enough for a flat config object: string, number, true/false, null values.
struct JsonValue {
    enum class Type { kNull, kBool, kNumber, kString } type = Type::kNull;
    bool b = false;
    double num = 0.0;
    std::string str;
};

class Parser {
public:
    explicit Parser(const std::string& s) : s_(s) {}

    bool ParseObject(std::map<std::string, JsonValue>& out, std::string& err) {
        Ws();
        if (!Eat('{')) return Fail("expected '{' at the start", err);
        Ws();
        if (Eat('}')) return End(err);
        while (true) {
            Ws();
            std::string key;
            if (!String(key)) return Fail("expected a \"key\"", err);
            Ws();
            if (!Eat(':')) return Fail("expected ':' after \"" + key + "\"", err);
            Ws();
            JsonValue v;
            if (!Value(v, key, err)) return false;
            if (out.count(key)) return Fail("duplicate key \"" + key + "\"", err);
            out[key] = v;
            Ws();
            if (Eat(',')) continue;
            if (Eat('}')) return End(err);
            return Fail("expected ',' or '}' after \"" + key + "\" (missing comma?)", err);
        }
    }

private:
    bool End(std::string& err) {
        Ws();
        return i_ == s_.size() ? true : Fail("unexpected text after the closing '}'", err);
    }
    bool Fail(const std::string& what, std::string& err) {
        int line = 1;
        for (std::size_t k = 0; k < i_ && k < s_.size(); ++k) line += s_[k] == '\n';
        err = "line " + std::to_string(line) + ": " + what;
        return false;
    }
    void Ws() {
        while (i_ < s_.size() && std::isspace(static_cast<unsigned char>(s_[i_]))) ++i_;
    }
    bool Eat(char c) {
        if (i_ < s_.size() && s_[i_] == c) { ++i_; return true; }
        return false;
    }
    bool Word(const char* w) {
        const std::size_t n = std::char_traits<char>::length(w);
        if (s_.compare(i_, n, w) != 0) return false;
        i_ += n;
        return true;
    }
    bool String(std::string& out) {
        if (!Eat('"')) return false;
        while (i_ < s_.size() && s_[i_] != '"') {
            char c = s_[i_++];
            if (c == '\\' && i_ < s_.size()) {
                const char e = s_[i_++];
                c = e == 'n' ? '\n' : e == 't' ? '\t' : e;
            }
            out += c;
        }
        return Eat('"');
    }
    bool Value(JsonValue& v, const std::string& key, std::string& err) {
        if (i_ >= s_.size()) return Fail("missing value for \"" + key + "\"", err);
        const char c = s_[i_];
        if (c == '"') {
            v.type = JsonValue::Type::kString;
            return String(v.str) ? true : Fail("unterminated string", err);
        }
        if (Word("true")) { v.type = JsonValue::Type::kBool; v.b = true; return true; }
        if (Word("false")) { v.type = JsonValue::Type::kBool; v.b = false; return true; }
        if (Word("null")) { v.type = JsonValue::Type::kNull; return true; }
        if (c == '{' || c == '[')
            return Fail("\"" + key + "\": nested objects/arrays are not used here", err);
        const char* start = s_.c_str() + i_;
        char* end = nullptr;
        v.num = std::strtod(start, &end);
        if (end == start) return Fail("bad value for \"" + key + "\"", err);
        i_ += static_cast<std::size_t>(end - start);
        v.type = JsonValue::Type::kNumber;
        return true;
    }

    const std::string& s_;
    std::size_t i_ = 0;
};

// ------------------------------------------------------------- key table --
struct Binder {
    std::map<std::string, JsonValue>& kv;
    std::vector<std::string>& msg;
    std::map<std::string, bool> used;

    const JsonValue* Get(const char* key, JsonValue::Type type, const char* type_name) {
        auto it = kv.find(key);
        if (it == kv.end()) return nullptr;
        used[key] = true;
        if (it->second.type != type) {
            msg.push_back(std::string("\"") + key + "\" must be a " + type_name +
                          " (kept default)");
            return nullptr;
        }
        return &it->second;
    }
    void Num(const char* key, float& dst, double lo, double hi) {
        if (const JsonValue* v = Get(key, JsonValue::Type::kNumber, "number")) {
            if (v->num < lo || v->num > hi) return Range(key, lo, hi);
            dst = static_cast<float>(v->num);
        }
    }
    void Int(const char* key, int& dst, double lo, double hi) {
        if (const JsonValue* v = Get(key, JsonValue::Type::kNumber, "number")) {
            if (v->num < lo || v->num > hi || v->num != std::floor(v->num))
                return Range(key, lo, hi, "n integer");
            dst = static_cast<int>(v->num);
        }
    }
    void Sign(const char* key, float& dst) {
        if (const JsonValue* v = Get(key, JsonValue::Type::kNumber, "number")) {
            if (v->num != 1.0 && v->num != -1.0) {
                msg.push_back(std::string("\"") + key + "\" must be 1 or -1 (kept default)");
                return;
            }
            dst = static_cast<float>(v->num);
        }
    }
    void Bool(const char* key, bool& dst) {
        if (const JsonValue* v = Get(key, JsonValue::Type::kBool, "true/false")) dst = v->b;
    }
    void Str(const char* key, std::string& dst) {
        if (const JsonValue* v = Get(key, JsonValue::Type::kString, "string")) dst = v->str;
    }
    void Range(const char* key, double lo, double hi, const char* what = " value") {
        std::ostringstream o;
        o << "\"" << key << "\" must be a" << what << " in " << lo << ".." << hi
          << " (kept default)";
        msg.push_back(o.str());
    }
};

}  // namespace

bool LoadMotionSettings(const std::string& path, MotionSettings& out,
                        std::vector<std::string>& messages) {
    std::ifstream f(path);
    if (!f) {
        messages.push_back("cannot open " + path + " (using built-in defaults)");
        return false;
    }
    // Same comment rules as python/vision_service.py load_config().
    std::string text, line;
    while (std::getline(f, line)) {
        const std::size_t first = line.find_first_not_of(" \t");
        if (first != std::string::npos && line[first] == '#') {
            text += "\n";  // keep line numbers of error messages = file lines
            continue;
        }
        const std::size_t c = line.find("//");
        text += (c == std::string::npos ? line : line.substr(0, c)) + "\n";
    }
    std::map<std::string, JsonValue> kv;
    std::string err;
    if (!Parser(text).ParseObject(kv, err)) {
        messages.push_back(path + " " + err + " (file ignored, nothing changed)");
        return false;
    }

    MotionSettings s = out;
    Binder b{kv, messages, {}};
    MotionControlConfig& c = s.ctl;
    VelocityEstimatorConfig& e = s.est;
    Esp32Config& p = s.esp;

    // serial link / lid
    b.Str("serial_device", p.device);
    b.Int("lid_closed_deg", p.lid_closed_deg, 0, 180);
    b.Int("lid_open_deg", p.lid_open_deg, 0, 180);
    b.Int("lid_speaking_deg", p.lid_speaking_deg, 0, 180);
    b.Int("link_timeout_ms", p.link_timeout_ms, 100, 5000);
    b.Int("keepalive_ms", p.keepalive_ms, 20, 400);
    b.Int("obstacle_hold_ms", p.obstacle_hold_ms, 0, 10000);
    b.Int("distance_delta_cm", p.distance_delta_cm, 0, 100);
    b.Int("distance_min_ms", p.distance_min_ms, 0, 5000);
    b.Int("distance_heartbeat_ms", p.distance_heartbeat_ms, 100, 10000);

    // speeds / output shaping
    b.Int("speed_drive", c.speed_drive, 0, 255);
    b.Int("speed_turn", c.speed_turn, 0, 255);
    b.Int("speed_patrol", c.speed_patrol, 0, 255);
    b.Int("min_duty", c.min_duty, 0, 200);
    b.Num("slew_per_s", c.slew_per_s, 1, 10000);
    b.Int("trim_left", c.trim_l, 50, 100);
    b.Int("trim_right", c.trim_r, 50, 100);
    b.Bool("closed_loop", c.closed_loop);

    // IMU mounting
    b.Int("imu_fwd_axis", c.fwd_axis, 0, 2);
    b.Sign("imu_fwd_sign", c.fwd_sign);
    b.Int("imu_yaw_axis", c.yaw_axis, 0, 2);
    b.Sign("gyro_sign", c.gyro_sign);
    b.Sign("yaw_sign", c.yaw_sign);

    // heading hold
    b.Num("heading_kp", c.heading_kp, 0, 100);
    b.Num("heading_ki", c.heading_ki, 0, 100);
    b.Num("heading_kd", c.heading_kd, 0, 100);
    b.Num("heading_corr_max", c.heading_corr_max, 0, 255);
    b.Num("heading_i_max", c.heading_i_max, 0, 255);

    // turn rate
    b.Num("turn_rate_dps", c.turn_rate_dps, 10, 360);
    b.Num("rate_kp", c.rate_kp, 0, 100);
    b.Num("rate_ki", c.rate_ki, 0, 100);
    b.Num("rate_i_max", c.rate_i_max, 0, 255);

    // bump / stall
    b.Bool("stall_detect", c.stall_detect);
    b.Num("bump_decel_mps2", c.bump_decel_mps2, 0.5, 50);
    b.Num("stall_acc_dev", e.still_acc_dev_driving, 0, 2);
    b.Num("stall_time_s", e.stall_time_s, 0.1, 10);
    b.Num("stall_pwm_frac", e.stall_pwm_frac, 0, 1);

    // velocity estimator
    b.Num("est_v_max_mps", e.v_max_mps, 0.01, 5);
    b.Num("est_deadband", e.deadband, 0, 0.9);
    b.Num("est_model_tau_s", e.model_tau_s, 0.01, 5);
    b.Num("est_fuse_tc_s", e.fuse_tc_s, 0.01, 10);
    b.Num("est_still_gyro_dps", e.still_gyro_dps, 0, 50);
    b.Num("est_still_acc_dev", e.still_acc_dev, 0, 2);
    b.Num("est_still_hold_s", e.still_hold_s, 0, 5);

    for (const auto& [key, v] : kv) {
        (void)v;
        if (!b.used.count(key)) messages.push_back("unknown key \"" + key + "\" ignored (typo?)");
    }
    out = s;
    return true;
}

}  // namespace trashtalk
