#pragma once
// Runtime configuration and physical calibration settings for TrashTalk.
// Supports comment-tolerant JSON (config/robot_settings.json) with bounds
// validation and atomic saving from `--calibrate`.
#include <string>

#include "robot_controller.hpp"
#include "serial_hardware.hpp"
#include "shared_memory.hpp"

namespace trashtalk {

struct RobotSettings {
    ControllerConfig controller{};
    SerialConfig serial{};
    BridgeConfig bridge{};
    MotionSettings motion{};
    MouthConfig mouth{};  // copied into controller.mouth / bridge.mouth at startup
};

/// Validate all calibration and safety bounds; returns false and sets err on failure.
bool ValidateRobotSettings(const RobotSettings& settings, std::string& err);

/// Load settings from a comment-tolerant JSON file into out (starting from defaults).
bool LoadRobotSettings(const std::string& path, RobotSettings& out, std::string& err);

/// Atomically serialize settings to a JSON file via temp file + rename.
bool SaveRobotSettings(const std::string& path, const RobotSettings& settings,
                       std::string& err);

/// Update a single setting by bare key (e.g. "lid_open_deg") or qualified key
/// (e.g. "serial.lid_open_deg"), validating bounds before committing.
bool SetRobotSettingByKey(RobotSettings& settings, const std::string& key,
                          const std::string& value, std::string& err);

/// Format current settings for console display during `--calibrate`.
std::string FormatRobotSettings(const RobotSettings& settings);

}  // namespace trashtalk
