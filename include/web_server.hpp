#pragma once
// Phase 1.5A: minimal dependency-free HTTP server hosting the controller page
// and the session API. Runs on a background thread; HTTP handlers only
// validate requests and enqueue FSM events (single-writer rule, P1.5-R09).
#include <cstdint>
#include <string>
#include <thread>

#include "controller_session.hpp"
#include "hardware_iface.hpp"
#include "robot_controller.hpp"

namespace trashtalk {

class WebServer {
public:
    // web_root: directory containing index.html / controller.js / style.css.
    WebServer(int port, std::string web_root, ControllerSessions& sessions,
              RobotController& robot, HardwareIface& hw);
    ~WebServer();

    int port() const { return port_; }

private:
    void Loop();
    void HandleClient(int fd);

    const int port_;
    const std::string web_root_;
    ControllerSessions& sessions_;
    RobotController& robot_;
    HardwareIface& hw_;

    int listen_fd_{-1};
    bool stop_{false};
    std::thread worker_;
};

}  // namespace trashtalk
