#pragma once
// Phase 5 tuning file: config/motion_control.json (same style as
// config/vision_settings.json: full-line `#` comments and trailing `//`
// comments are allowed, keys are flat).
//
// Every key is optional: a missing key keeps the built-in default from
// MotionControlConfig / VelocityEstimatorConfig / Esp32Config. Unknown keys
// (typos) and wrong types are reported, never silently ignored.
// `ctl reload` re-reads the file while the robot runs.
#include <string>
#include <vector>

#include "esp32_hardware.hpp"
#include "motion_control.hpp"
#include "velocity_estimator.h"

namespace trashtalk {

constexpr const char* kMotionConfigPath = "config/motion_control.json";

struct MotionSettings {
    Esp32Config esp;
    MotionControlConfig ctl;
    VelocityEstimatorConfig est;
};

// Loads `path` on top of the values already in `out`. Returns false when the
// file is missing or not valid JSON (then `out` is left unchanged). Per-key
// problems (unknown key, wrong type, out of range) go to `messages` and only
// that key is skipped.
bool LoadMotionSettings(const std::string& path, MotionSettings& out,
                        std::vector<std::string>& messages);

}  // namespace trashtalk
