// Phase 1 (+1.5A) + Phase 3 + Phase 5 entry point.
//   trashtalk                 Phase 1 console simulation (stdin event lines)
//   trashtalk --web [port]    web remote on the local network (default 8080);
//                             the console remains a test adapter for scenario
//                             inputs (distance, object, tts_*), but drive
//                             commands yield to the active web session.
//   trashtalk --shm           Phase 3 integration: /dev/shm/trashtalk_v1
//                             carries the vision flag (Milestone A) and the
//                             audio clip requests (Milestone B). Console
//                             object/tts_* commands stay available as a
//                             manual testing adapter.
//   trashtalk --serial DEV    Phase 5: drive the ESP32 over USB serial instead
//                             of mock hardware (e.g. --serial /dev/ttyUSB0).
// Nonblocking Linux loop: select() + ~50 ms update tick, so timers (cooldown,
// TTS timeout, web watchdog leases, serial keepalive) keep running while the
// operator is idle.
#include <sys/select.h>
#include <unistd.h>

#include <chrono>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <iostream>
#include <memory>
#include <sstream>
#include <string>
#include <vector>

#include "controller_session.hpp"
#include "robot_config.hpp"
#include "robot_controller.hpp"
#include "mouth_animator.hpp"
#include "serial_hardware.hpp"
#include "shared_memory.hpp"
#include "web_server.hpp"

#ifdef __linux__
#include <arpa/inet.h>
#include <ifaddrs.h>
#endif

namespace {

using trashtalk::Event;
using trashtalk::MotionCommand;
using trashtalk::RobotController;

void PostMotion(RobotController& robot, MotionCommand m) {
    Event e;
    e.type = trashtalk::EventType::kManualMotion;
    e.motion = m;
    robot.Post(e);
}

bool ParseUint32(const std::string& s, std::uint32_t& out) {
    if (s.empty()) return false;
    try {
        std::size_t idx = 0;
        const unsigned long v = std::stoul(s, &idx, 10);
        if (idx != s.size()) return false;
        out = static_cast<std::uint32_t>(v);
        return true;
    } catch (const std::exception&) {
        return false;
    }
}

bool IsConsoleDriveCommand(const std::string& cmd) {
    return cmd == "connect" || cmd == "disconnect" || cmd == "forward" ||
           cmd == "back" || cmd == "left" || cmd == "right" || cmd == "stop";
}

// Returns false when the line asks to quit.
bool HandleLine(RobotController& robot, const std::string& line,
                trashtalk::ControllerSessions* sessions,
                trashtalk::ShmBridge* bridge) {
    if (line.empty()) return true;
    std::istringstream in(line);
    std::string cmd;
    in >> cmd;

    if (cmd == "status") {  // status prints the state after queued events settle
        if (bridge) bridge->Tick();
        else robot.Update();
        std::cout << robot.Status() << std::endl;
        return true;
    }

    // Single-driver rule (P1.5-R10): console may not drive while a web
    // session owns the manual slot.
    if (sessions && sessions->HasActive() && IsConsoleDriveCommand(cmd)) {
        std::cout << "[WARN] console drive command ignored (web session active)"
                  << std::endl;
        return true;
    }

    Event e;
    if (cmd == "connect") {
        e.type = trashtalk::EventType::kConnect;
    } else if (cmd == "disconnect") {
        e.type = trashtalk::EventType::kDisconnect;
    } else if (cmd == "tts_done" || cmd == "tts_error") {
        std::string id;
        in >> id;
        e.type = cmd == "tts_done" ? trashtalk::EventType::kTtsDone
                                   : trashtalk::EventType::kTtsError;
        // Bare command simulates the current request completing;
        // an explicit id (e.g. `tts_done 7`) can simulate a stale one.
        if (id.empty()) {
            e.request_id = robot.active_request_id();
        } else if (!ParseUint32(id, e.request_id)) {
            std::cout << "[WARN] invalid request id: " << id << std::endl;
            return true;
        }
    } else if (cmd == "forward") {
        PostMotion(robot, MotionCommand::kForward);
        return true;
    } else if (cmd == "back") {
        PostMotion(robot, MotionCommand::kBack);
        return true;
    } else if (cmd == "left") {
        PostMotion(robot, MotionCommand::kLeft);
        return true;
    } else if (cmd == "right") {
        PostMotion(robot, MotionCommand::kRight);
        return true;
    } else if (cmd == "stop") {
        PostMotion(robot, MotionCommand::kStop);
        return true;
    } else if (cmd == "object") {
        std::string v;
        in >> v;
        e.type = v == "1" ? trashtalk::EventType::kObjectPresent
                          : trashtalk::EventType::kObjectAbsent;
    } else if (cmd == "distance") {
        int cm = -1;
        in >> cm;
        e.type = trashtalk::EventType::kObstacleDistance;
        e.distance_cm = cm;
    } else if (cmd == "say") {
        // Manual say: `say recorded` or `say <clip_id>`, TELEOP only (Phase 4 §8).
        std::string arg;
        in >> arg;
        if (!bridge) {
            std::cout << "[WARN] say needs --shm (audio over shared memory)"
                      << std::endl;
            return true;
        }
        if (arg.empty()) {
            std::cout << "[WARN] usage: say <clip_id>|recorded" << std::endl;
            return true;
        }
        std::string err;
        bool ok = false;
        if (arg == "recorded") {
            ok = bridge->SayRecorded(err);
        } else {
            std::uint32_t clip_id = 0;
            if (!ParseUint32(arg, clip_id)) {
                std::cout << "[WARN] usage: say <clip_id>|recorded" << std::endl;
                return true;
            }
            ok = bridge->Say(clip_id, err);
        }
        if (!ok) {
            std::cout << "[WARN] say rejected: " << err << std::endl;
        }
        return true;
    } else if (cmd == "quit") {
        return false;
    } else {
        std::cout << "[WARN] unknown command: " << line << std::endl;
        return true;
    }
    robot.Post(e);
    return true;
}

void PrintPairUrls(const std::string& token, int port) {
#ifdef __linux__
    ifaddrs* ifap = nullptr;
    if (getifaddrs(&ifap) != 0) return;
    for (ifaddrs* it = ifap; it; it = it->ifa_next) {
        if (!it->ifa_addr || it->ifa_addr->sa_family != AF_INET) continue;
        char ip[INET_ADDRSTRLEN] = {0};
        sockaddr_in* sa = reinterpret_cast<sockaddr_in*>(it->ifa_addr);
        if (!inet_ntop(AF_INET, &sa->sin_addr, ip, sizeof(ip))) continue;
        if (std::strcmp(ip, "127.0.0.1") == 0) continue;
        std::cout << "[WEB] pair URL on " << it->ifa_name << ":  http://" << ip << ":"
                  << port << "/?pair=" << token << std::endl;
    }
    freeifaddrs(ifap);
#endif
}

bool ParseIntArg(const std::string& s, int& out) {
    if (s.empty()) return false;
    try {
        std::size_t idx = 0;
        const int v = std::stoi(s, &idx, 10);
        if (idx != s.size()) return false;
        out = v;
        return true;
    } catch (const std::exception&) {
        return false;
    }
}

void PrintCalibrateHelp() {
    std::cout
        << "[CAL] commands:\n"
        << "  show                     print current calibration settings\n"
        << "  set <key> <value>        update a parameter (e.g. set lid_open_deg 75)\n"
        << "  lid closed|open|<deg>    command lid servo (clamped to safe range)\n"
        << "  turn_test [ms]           timed avoidance turn pulse (default turn_duration_ms)\n"
        << "  pulse <left> <right> <ms> timed motor pulse (-255..255, <= 3000 ms)\n"
        << "  stop                     stop motors immediately\n"
        << "  sonar | status           show link status, sonar distance, lid state\n"
        << "  mouth [ms]               run the mouth-mimic lid animation (default 3000 ms)\n"
        << "  imu                      live IMU readout (heading, yaw rate, accel, still/stall)\n"
        << "  imu_zero                 zero yaw + re-learn IMU bias (robot must be still)\n"
        << "  save [path]              save settings to config JSON\n"
        << "  quit                     stop motors, close lid, and exit"
        << std::endl;
}

int RunCalibrationMode(trashtalk::RobotSettings& settings,
                       const std::string& config_path,
                       trashtalk::HardwareIface& hw,
                       trashtalk::Esp32Hardware* esp) {
    std::cout << "[CAL] calibration mode active (FSM patrol/mocking disabled)"
              << std::endl;
    PrintCalibrateHelp();
    hw.SetMotion(MotionCommand::kStop);
    hw.SetLid(trashtalk::LidMode::kClosed);
    if (!esp) {
        std::cout << "[CAL] no --serial: mock hardware, motor/lid commands are "
                     "only logged"
                  << std::endl;
    }

    int last_servo_deg = -1;
    bool pulse_active = false;
    std::chrono::steady_clock::time_point pulse_deadline{};
    auto stop_pulse = [&] {
        if (pulse_active) {
            pulse_active = false;
            hw.SetMotion(MotionCommand::kStop);
            std::cout << "[CAL] pulse complete -> STOP" << std::endl;
        }
    };

    bool mouth_active = false;
    std::chrono::steady_clock::time_point mouth_deadline{};
    trashtalk::MouthAnimator mouth(settings.mouth);

    std::string pending;
    char buf[512];
    bool running = true;
    while (running) {
        hw.Tick();
        if (mouth_active) {
            const auto now = std::chrono::steady_clock::now();
            if (now >= mouth_deadline) {
                mouth_active = false;
                hw.SetLid(trashtalk::LidMode::kClosed);
                std::cout << "[CAL] mouth done -> lid CLOSED" << std::endl;
            } else {
                const int pct = mouth.Next(now);
                if (pct >= 0) hw.SetLidPercent(pct);
            }
        }
        if (pulse_active && std::chrono::steady_clock::now() >= pulse_deadline) {
            stop_pulse();
        }

        fd_set fds;
        FD_ZERO(&fds);
        FD_SET(STDIN_FILENO, &fds);
        timeval tv{};
        tv.tv_usec = 50 * 1000;
        select(STDIN_FILENO + 1, &fds, nullptr, nullptr, &tv);
        if (!FD_ISSET(STDIN_FILENO, &fds)) continue;

        const ssize_t n = read(STDIN_FILENO, buf, sizeof(buf) - 1);
        if (n <= 0) break;
        pending.append(buf, static_cast<std::size_t>(n));

        std::size_t pos;
        while (running && (pos = pending.find('\n')) != std::string::npos) {
            std::string line = pending.substr(0, pos);
            pending.erase(0, pos + 1);
            if (line.empty()) continue;

            std::istringstream in(line);
            std::string cmd;
            in >> cmd;
            if (cmd == "help" || cmd == "?") {
                PrintCalibrateHelp();
            } else if (cmd == "show") {
                std::cout << trashtalk::FormatRobotSettings(settings) << std::endl;
            } else if (cmd == "sonar" || cmd == "status") {
                const int servo_deg =
                    last_servo_deg >= 0
                        ? last_servo_deg
                        : trashtalk::ClampLidAngle(
                              hw.last_lid() == trashtalk::LidMode::kClosed
                                  ? settings.serial.lid_closed_deg
                                  : settings.serial.lid_open_deg,
                              settings.serial);
                std::cout << "[CAL] link="
                          << (esp ? (esp->link_up() ? "UP" : "DOWN") : "MOCK")
                          << " dist_cm=" << (esp ? esp->last_distance_cm() : -1)
                          << " lid=" << trashtalk::LidName(hw.last_lid())
                          << " servo=" << servo_deg << "deg"
                          << " motor=" << trashtalk::MotionName(hw.last_motion())
                          << std::endl;
            } else if (cmd == "imu") {
                std::cout << (esp ? esp->controller().Status()
                                  : std::string("[CAL] imu: no --serial (mock hardware)"))
                          << std::endl;
            } else if (cmd == "imu_zero") {
                if (esp) esp->ZeroImu();
                else std::cout << "[CAL] imu_zero: no --serial (mock hardware)" << std::endl;
            } else if (cmd == "set") {
                std::string key, val, err;
                in >> key >> val;
                if (key.empty() || val.empty()) {
                    std::cout << "[CAL] usage: set <key> <value>" << std::endl;
                } else if (!trashtalk::SetRobotSettingByKey(settings, key, val, err)) {
                    std::cout << "[CAL] ERROR: " << err << std::endl;
                } else {
                    if (esp) {
                        esp->UpdateConfig(settings.serial);
                        esp->UpdateMotion(settings.motion);
                    }
                    std::cout << "[CAL] set " << key << "=" << val << std::endl;
                }
            } else if (cmd == "lid") {
                std::string arg;
                in >> arg;
                int deg = 0;
                if (arg == "closed") {
                    hw.SetLid(trashtalk::LidMode::kClosed);
                    last_servo_deg = trashtalk::ClampLidAngle(
                        settings.serial.lid_closed_deg, settings.serial);
                    std::cout << "[CAL] lid CLOSED (" << last_servo_deg << " deg)"
                              << std::endl;
                } else if (arg == "open") {
                    hw.SetLid(trashtalk::LidMode::kOpen);
                    last_servo_deg = trashtalk::ClampLidAngle(
                        settings.serial.lid_open_deg, settings.serial);
                    std::cout << "[CAL] lid OPEN (" << last_servo_deg << " deg)"
                              << std::endl;
                } else if (ParseIntArg(arg, deg)) {
                    const int clamped = trashtalk::ClampLidAngle(deg, settings.serial);
                    if (esp) esp->SendCalibrationServo(clamped);
                    last_servo_deg = clamped;
                    std::cout << "[CAL] servo=" << clamped << " deg" << std::endl;
                } else {
                    std::cout << "[CAL] usage: lid closed|open|<deg>" << std::endl;
                }
            } else if (cmd == "turn_test") {
                std::string ms_s;
                in >> ms_s;
                int ms = static_cast<int>(settings.controller.turn_duration.count());
                if (!ms_s.empty() && !ParseIntArg(ms_s, ms)) {
                    std::cout << "[CAL] usage: turn_test [ms]" << std::endl;
                    continue;
                }
                if (ms < 50 || ms > 3000) {
                    std::cout << "[CAL] duration must be 50..3000 ms" << std::endl;
                    continue;
                }
                if (esp) esp->SendCalibrationMotor(settings.serial.turn_speed,
                                                   -settings.serial.turn_speed);
                else hw.SetMotion(MotionCommand::kTurn);
                pulse_active = true;
                pulse_deadline = std::chrono::steady_clock::now() +
                                 std::chrono::milliseconds(ms);
                std::cout << "[CAL] turn_test speed=" << settings.serial.turn_speed
                          << " duration=" << ms << " ms" << std::endl;
            } else if (cmd == "pulse") {
                int l = 0, r = 0, ms = 0;
                if (!(in >> l >> r >> ms) || ms < 50 || ms > 3000) {
                    std::cout << "[CAL] usage: pulse <-255..255> <-255..255> <50..3000>"
                              << std::endl;
                    continue;
                }
                if (esp) esp->SendCalibrationMotor(l, r);
                else hw.SetMotion(l == 0 && r == 0 ? MotionCommand::kStop
                                                   : MotionCommand::kForward);
                pulse_active = true;
                pulse_deadline = std::chrono::steady_clock::now() +
                                 std::chrono::milliseconds(ms);
                std::cout << "[CAL] pulse L=" << l << " R=" << r
                          << " duration=" << ms << " ms" << std::endl;
            } else if (cmd == "mouth") {
                int ms = 3000;
                in >> ms;
                if (ms < 200 || ms > 30000) ms = 3000;
                mouth.SetConfig(settings.mouth);
                mouth.Start(std::chrono::steady_clock::now());
                mouth_deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(ms);
                mouth_active = true;
                std::cout << "[CAL] mouth mimic for " << ms << " ms" << std::endl;
            } else if (cmd == "stop") {
                mouth_active = false;
                pulse_active = false;
                hw.SetMotion(MotionCommand::kStop);
                std::cout << "[CAL] STOP" << std::endl;
            } else if (cmd == "save") {
                std::string target;
                in >> target;
                const std::string out_path = target.empty() ? config_path : target;
                std::string err;
                if (trashtalk::SaveRobotSettings(out_path, settings, err)) {
                    std::cout << "[CAL] saved " << out_path << std::endl;
                } else {
                    std::cout << "[CAL] save failed: " << err << std::endl;
                }
            } else if (cmd == "quit") {
                running = false;
            } else {
                std::cout << "[CAL] unknown command: " << cmd << " (try 'help')"
                          << std::endl;
            }
        }
    }

    hw.SetMotion(MotionCommand::kStop);
    hw.SetLid(trashtalk::LidMode::kClosed);
    std::cout << "[CAL] exited" << std::endl;
    return 0;
}

}  // namespace

int main(int argc, char** argv) {
    bool web_mode = false;
    bool shm_mode = false;
    bool calibrate_mode = false;
    bool explicit_config = false;
    int port = 8080;
    std::string serial_device;
    std::string config_path = "config/robot_settings.json";
    for (int i = 1; i < argc; ++i) {
        if (std::string(argv[i]) == "--web") web_mode = true;
        else if (std::string(argv[i]) == "--shm") shm_mode = true;
        else if (std::string(argv[i]) == "--calibrate") calibrate_mode = true;
        else if (i + 1 < argc && std::string(argv[i]) == "--port") port = std::stoi(argv[++i]);
        else if (i + 1 < argc && std::string(argv[i]) == "--serial")
            serial_device = argv[++i];
        else if (i + 1 < argc && std::string(argv[i]) == "--config") {
            config_path = argv[++i];
            explicit_config = true;
        }
    }

    trashtalk::RobotSettings settings;
    {
        std::ifstream probe(config_path);
        const bool exists = probe.good();
        probe.close();
        if (exists) {
            std::string cfg_err;
            if (!trashtalk::LoadRobotSettings(config_path, settings, cfg_err)) {
                std::cerr << "[CONFIG] FATAL: " << cfg_err << std::endl;
                return 1;
            }
            std::cout << "[CONFIG] loaded " << config_path << std::endl;
        } else if (explicit_config) {
            std::cerr << "[CONFIG] FATAL: missing config file " << config_path
                      << std::endl;
            return 1;
        } else {
            std::cout << "[CONFIG] " << config_path
                      << " not found; using built-in defaults" << std::endl;
        }
    }
    if (!serial_device.empty()) settings.serial.device = serial_device;

    // Phase 1..4 default to mock hardware; --serial swaps in the ESP32 bridge.
    // The bridge object is declared before the controller so it outlives it.
    trashtalk::MockHardware mock;
    std::unique_ptr<trashtalk::Esp32Hardware> esp;
    if (!serial_device.empty()) {
        esp = std::make_unique<trashtalk::Esp32Hardware>(settings.serial, settings.motion);
    }
    trashtalk::HardwareIface* hw_impl = esp ? static_cast<trashtalk::HardwareIface*>(esp.get())
                                            : static_cast<trashtalk::HardwareIface*>(&mock);
    trashtalk::HardwareIface& hw = *hw_impl;
    if (calibrate_mode) {
        return RunCalibrationMode(settings, config_path, hw, esp.get());
    }

    settings.controller.mouth = settings.mouth;
    settings.bridge.mouth = settings.mouth;
    RobotController robot(hw, settings.controller);
    if (esp) {
        // Link-loss / sonar-invalid events enter the FSM through the same queue
        // as console and vision inputs.
        esp->SetEventSink([&robot](const Event& e) { robot.Post(e); });
    }

    std::unique_ptr<trashtalk::ControllerSessions> sessions;
    std::unique_ptr<trashtalk::WebServer> server;
    if (web_mode) {
        try {
            sessions = std::make_unique<trashtalk::ControllerSessions>(
                trashtalk::MakePairToken());
            server = std::make_unique<trashtalk::WebServer>(
                port, "web", *sessions, robot, hw);
            std::cout << "[WEB] serving controller UI on port " << port << std::endl;
            std::cout << "[WEB] pair token (fresh at every startup): "
                      << sessions->pair_token() << std::endl;
            PrintPairUrls(sessions->pair_token(), port);
            std::cout << "[WEB] optional QR: tools/show_pair_qr.sh " << port << std::endl;
        } catch (const std::exception& ex) {
            std::cerr << "[WEB] failed to start: " << ex.what() << std::endl;
            return 1;
        }
    }

    // Phase 3: shared-memory owner (C++ initializes magic/version/nonce before
    // any Python worker attaches), clip manifest + shuffle bag, FSM bridge.
    std::unique_ptr<trashtalk::SharedBus> bus;
    std::unique_ptr<trashtalk::ShuffleBag> bag;
    std::unique_ptr<trashtalk::ShmBridge> bridge;
    if (shm_mode) {
        std::string err;
        bus = trashtalk::SharedBus::Create(trashtalk::kShmPath, err);
        if (!bus) {
            std::cerr << "[IPC] failed to create " << trashtalk::kShmPath
                      << ": " << err << std::endl;
            return 1;
        }
        trashtalk::ClipManifest clips =
            trashtalk::LoadClipManifest("config/clips.csv", err);
        if (clips.empty()) {
            std::cout << "[IPC] ERROR: clip manifest unusable (" << err
                      << ") -> NO AUDIO and no mouth animation; the lid will only open"
                      << std::endl;
        } else {
            std::vector<std::uint32_t> ids;
            for (const auto& [id, info] : clips) {
                std::cout << "[IPC] clip " << id << " " << info.file
                          << " (" << info.duration_ms << " ms)" << std::endl;
                ids.push_back(id);
            }
            bag = std::make_unique<trashtalk::ShuffleBag>(ids);
        }
        if (!bag) bag = std::make_unique<trashtalk::ShuffleBag>(
            std::vector<std::uint32_t>{});  // empty bag: Draw() -> none
        bridge = std::make_unique<trashtalk::ShmBridge>(robot, hw, *bus, *bag,
                                                        clips, settings.bridge);
        bridge->AttachMockStartHook();
        std::cout << "[IPC] owner of " << trashtalk::kShmPath
                  << " (session nonce " << bus->session_nonce() << ")" << std::endl;
    }

    // One tick: with shm the bridge wraps robot.Update() (vision events in,
    // robot outputs out in the same pass); without shm it is the Phase 1 loop.
    // Hardware Tick() first: serial telemetry/keepalive and link-loss events.
    const auto tick = [&] {
        hw.Tick();
        if (bridge) bridge->Tick();
        else robot.Update();
    };

    std::string pending;
    char buf[512];
    bool running = true;
    bool stdin_open = true;  // web mode survives a closed stdin (background runs)
    while (running) {
        tick();

        // Web watchdog leases -> FSM-level signals (session expiry disconnects).
        if (sessions) {
            for (const auto signal : sessions->Tick()) {
                if (signal == trashtalk::SessionSignal::kMotionLeaseExpired) {
                    std::cout << "[WEB] motion lease expired -> STOP" << std::endl;
                    PostMotion(robot, MotionCommand::kStop);
                } else {
                    std::cout << "[WEB] session lease expired -> disconnect" << std::endl;
                    Event e;
                    e.type = trashtalk::EventType::kDisconnect;
                    robot.Post(e);
                }
            }
        }

        fd_set fds;
        FD_ZERO(&fds);
        if (stdin_open) FD_SET(STDIN_FILENO, &fds);
        timeval tv{};
        tv.tv_usec = 50 * 1000;  // ~50 ms tick (development target)
        select(STDIN_FILENO + 1, &fds, nullptr, nullptr, &tv);  // paces loop always
        if (stdin_open && FD_ISSET(STDIN_FILENO, &fds)) {
            const ssize_t n = read(STDIN_FILENO, buf, sizeof(buf) - 1);
            if (n <= 0) {
                if (!web_mode) break;  // console mode: scripted input EOF exits cleanly
                stdin_open = false;    // web mode: keep the robot alive
                continue;
            }
            pending.append(buf, static_cast<std::size_t>(n));

            std::size_t pos;
            while (running && (pos = pending.find('\n')) != std::string::npos) {
                std::string line = pending.substr(0, pos);
                pending.erase(0, pos + 1);
                tick();  // settle queued state before this line's event
                if (!HandleLine(robot, line, sessions.get(), bridge.get()))
                    running = false;
            }
            tick();  // handle freshly posted events immediately
        }
    }

    tick();
    hw.SetMotion(MotionCommand::kStop);  // quit: stop motors before exit
    std::cout << "[STATE] exited" << std::endl;
    return 0;
}
