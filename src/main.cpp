// Phase 1 (+1.5A) + Phase 3 entry point.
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
//   trashtalk --serial [dev]  Phase 5: real robot through the TrashTalk_esp32
//                             firmware (default /dev/ttyACM0). The closed-loop
//                             motor control (IMU heading hold, turn rate,
//                             stall/bump) runs here on the Pi; the ESP32 only
//                             applies the PWM it receives. Tuning: `ctl ...`.
//                             Combines with --web and --shm. Tuning file:
//                             config/motion_control.json (--motion-config
//                             <file>), re-read at runtime with `ctl reload`.
// Nonblocking Linux loop: select() + ~50 ms update tick, so timers (cooldown,
// TTS timeout, web watchdog leases) keep running while the operator is idle.
#include <sys/select.h>
#include <unistd.h>

#include <cstdio>
#include <cstring>
#include <iostream>
#include <memory>
#include <sstream>
#include <string>
#include <vector>

#include "controller_session.hpp"
#include "esp32_hardware.hpp"
#include "motion_settings.hpp"
#include "robot_controller.hpp"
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

bool IsConsoleDriveCommand(const std::string& cmd) {
    return cmd == "connect" || cmd == "disconnect" || cmd == "forward" ||
           cmd == "back" || cmd == "left" || cmd == "right" || cmd == "stop";
}

// Returns false when the line asks to quit.
bool HandleLine(RobotController& robot, const std::string& line,
                trashtalk::ControllerSessions* sessions,
                trashtalk::ShmBridge* bridge,
                trashtalk::Esp32Hardware* esp) {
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

    if (cmd == "ctl") {  // Phase 5 motor-control tuning (needs --serial)
        if (!esp) {
            std::cout << "[WARN] ctl needs --serial (real ESP32 hardware)" << std::endl;
            return true;
        }
        std::string rest;
        std::getline(in, rest);
        std::cout << esp->HandleConsole(rest) << std::endl;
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
        e.request_id = id.empty() ? robot.active_request_id()
                                  : static_cast<std::uint32_t>(std::stoul(id));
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
        // Manual say: explicit clip over shm, TELEOP only, never consumes the
        // shuffle bag (PRD Phase 3 §5).
        std::string id_s;
        in >> id_s;
        if (!bridge) {
            std::cout << "[WARN] say needs --shm (audio over shared memory)"
                      << std::endl;
            return true;
        }
        if (id_s.empty()) {
            std::cout << "[WARN] usage: say <clip_id>" << std::endl;
            return true;
        }
        std::string err;
        if (!bridge->Say(static_cast<std::uint32_t>(std::stoul(id_s)), err)) {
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

}  // namespace

int main(int argc, char** argv) {
    bool web_mode = false;
    bool shm_mode = false;
    bool serial_mode = false;
    std::string serial_dev;  // empty = serial_device from the motion config
    std::string motion_config = trashtalk::kMotionConfigPath;
    int port = 8080;
    for (int i = 1; i < argc; ++i) {
        if (std::string(argv[i]) == "--web") web_mode = true;
        else if (std::string(argv[i]) == "--shm") shm_mode = true;
        else if (i + 1 < argc && std::string(argv[i]) == "--port") port = std::stoi(argv[++i]);
        else if (i + 1 < argc && std::string(argv[i]) == "--motion-config")
            motion_config = argv[++i];
        else if (std::string(argv[i]) == "--serial") {
            serial_mode = true;
            if (i + 1 < argc && argv[i + 1][0] != '-') serial_dev = argv[++i];
        }
    }

    // Phase 5: real ESP32 (motor control on the Pi) or the Phase 1 mock.
    std::unique_ptr<trashtalk::HardwareIface> hw_owner;
    trashtalk::Esp32Hardware* esp = nullptr;
    if (serial_mode) {
        trashtalk::MotionSettings ms;  // built-in defaults, then the JSON file
        std::vector<std::string> msgs;
        if (trashtalk::LoadMotionSettings(motion_config, ms, msgs))
            std::cout << "[CONFIG] loaded " << motion_config << std::endl;
        for (const auto& m : msgs) std::cout << "[CONFIG] " << m << std::endl;
        if (!serial_dev.empty()) ms.esp.device = serial_dev;  // CLI wins
        auto e = std::make_unique<trashtalk::Esp32Hardware>(ms.esp, ms.ctl, ms.est,
                                                            motion_config);
        esp = e.get();
        hw_owner = std::move(e);
    } else {
        hw_owner = std::make_unique<trashtalk::MockHardware>();
    }
    trashtalk::HardwareIface& hw = *hw_owner;
    RobotController robot(hw);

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
            std::cout << "[IPC] WARN: clip manifest unusable (" << err
                      << "); mocking will rely on the default timeout" << std::endl;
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
                                                        clips);
        bridge->AttachMockStartHook();
        std::cout << "[IPC] owner of " << trashtalk::kShmPath
                  << " (session nonce " << bus->session_nonce() << ")" << std::endl;
    }

    // One tick: with shm the bridge wraps robot.Update() (vision events in,
    // robot outputs out in the same pass); without shm it is the Phase 1 loop.
    const auto tick = [&] {
        if (esp) {  // sonar / bump / stall / link-loss events from the ESP32
            for (const Event& e : esp->TakeEvents()) robot.Post(e);
        }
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
                if (!web_mode && !serial_mode) break;  // console: scripted EOF exits
                // web / serial: keep the robot alive (background runs); `quit` exits
                stdin_open = false;
                continue;
            }
            pending.append(buf, static_cast<std::size_t>(n));

            std::size_t pos;
            while (running && (pos = pending.find('\n')) != std::string::npos) {
                std::string line = pending.substr(0, pos);
                pending.erase(0, pos + 1);
                tick();  // settle queued state before this line's event
                if (!HandleLine(robot, line, sessions.get(), bridge.get(), esp))
                    running = false;
            }
            tick();  // handle freshly posted events immediately
        }
    }

    tick();
    hw.SetMotion(MotionCommand::kStop);  // quit: stop motors before exit
    if (esp) esp->Shutdown();            // sends STOP to the ESP32, closes the port
    std::cout << "[STATE] exited" << std::endl;
    return 0;
}
