#include "web_server.hpp"

#include <arpa/inet.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <cstring>
#include <fstream>
#include <iostream>
#include <sstream>

namespace trashtalk {
namespace {

constexpr std::size_t kMaxBody = 4096;

void Log(const std::string& line) {
    std::cout << line << std::endl;
}

// Tiny body field extractor for the fixed JSON shapes this project sends.
std::string JsonString(const std::string& body, const std::string& key) {
    std::ostringstream needle;
    needle << '"' << key << '"';
    const std::size_t k = body.find(needle.str());
    if (k == std::string::npos) return "";
    std::size_t colon = body.find(':', k + needle.str().size());
    if (colon == std::string::npos) return "";
    std::size_t open_quote = body.find('"', colon + 1);
    if (open_quote == std::string::npos) return "";
    std::size_t close_quote = body.find('"', open_quote + 1);
    if (close_quote == std::string::npos) return "";
    return body.substr(open_quote + 1, close_quote - open_quote - 1);
}

std::string JsonEscape(const std::string& s) {
    std::string out;
    for (char c : s) {
        switch (c) {
            case '"': out += "\\\""; break;
            case '\\': out += "\\\\"; break;
            default: if (static_cast<unsigned char>(c) >= 0x20) out += c;
        }
    }
    return out;
}

void Send(int fd, const std::string& status, const std::string& body,
          const char* content_type = "application/json") {
    std::ostringstream head;
    head << "HTTP/1.1 " << status << "\r\n"
         << "Content-Type: " << content_type << "\r\n"
         << "Content-Length: " << body.size() << "\r\n"
         << "Cache-Control: no-store\r\n"
         << "Connection: close\r\n"
         << "\r\n";
    const std::string all = head.str() + body;
    std::size_t sent = 0;
    while (sent < all.size()) {
        const ssize_t n = ::send(fd, all.data() + sent, all.size() - sent, 0);
        if (n <= 0) return;
        sent += static_cast<std::size_t>(n);
    }
}

void SendFile(int fd, const std::string& path, const char* content_type) {
    std::ifstream in(path, std::ios::binary);
    if (!in) {
        Send(fd, "404 Not Found", "{\"error\":\"missing\"}");
        return;
    }
    std::ostringstream body;
    body << in.rdbuf();
    Send(fd, "200 OK", body.str(), content_type);
}

MotionCommand MotionFromCommand(const std::string& c) {
    if (c == "FORWARD") return MotionCommand::kForward;
    if (c == "BACKWARD") return MotionCommand::kBack;
    if (c == "LEFT") return MotionCommand::kLeft;
    if (c == "RIGHT") return MotionCommand::kRight;
    return MotionCommand::kStop;
}

}  // namespace

WebServer::WebServer(int port, std::string web_root, ControllerSessions& sessions,
                     RobotController& robot, HardwareIface& hw)
    : port_(port),
      web_root_(std::move(web_root)),
      sessions_(sessions),
      robot_(robot),
      hw_(hw) {
    listen_fd_ = ::socket(AF_INET, SOCK_STREAM, 0);
    int one = 1;
    ::setsockopt(listen_fd_, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));

    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_addr.s_addr = htonl(INADDR_ANY);
    addr.sin_port = htons(static_cast<std::uint16_t>(port_));
    if (::bind(listen_fd_, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) != 0) {
        ::close(listen_fd_);
        throw std::runtime_error(std::string("bind failed: ") + std::strerror(errno));
    }
    if (::listen(listen_fd_, 4) != 0) {
        ::close(listen_fd_);
        throw std::runtime_error("listen failed");
    }
    worker_ = std::thread([this] { Loop(); });
}

WebServer::~WebServer() {
    stop_ = true;
    if (listen_fd_ >= 0) {
        ::shutdown(listen_fd_, SHUT_RDWR);
        ::close(listen_fd_);
    }
    if (worker_.joinable()) worker_.join();
}

void WebServer::Loop() {
    while (!stop_) {
        int fd = ::accept(listen_fd_, nullptr, nullptr);
        if (fd < 0) {
            if (stop_ || errno == EINVAL) break;
            continue;
        }
        HandleClient(fd);
        ::close(fd);
    }
}

void WebServer::HandleClient(int fd) {
    // Sequential handling: a toy demo with one phone; a recv timeout keeps a
    // stuck client from stalling the accept loop (P1.5-R01: FSM unaffected).
    timeval tv{};
    tv.tv_sec = 2;
    ::setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));

    std::string head_end = "\r\n\r\n";
    std::string raw;
    char buf[2048];
    std::size_t header_end = 0;
    while (raw.find(head_end) == std::string::npos) {
        const ssize_t n = ::recv(fd, buf, sizeof(buf), 0);
        if (n <= 0) return;  // timeout / closed / malformed
        raw.append(buf, static_cast<std::size_t>(n));
        if (raw.size() > kMaxBody + 4096) return;
    }
    header_end = raw.find(head_end);

    std::istringstream top(raw.substr(0, header_end));
    std::string method, target;
    top >> method >> target;
    if (target.empty()) return;

    std::string path = target;
    const std::size_t q = path.find('?');
    if (q != std::string::npos) path = path.substr(0, q);

    std::string body;
    {
        std::string line;
        std::size_t content_length = 0;
        while (std::getline(top, line)) {
            if (line.rfind("Content-Length:", 0) == 0) {
                content_length = static_cast<std::size_t>(std::stoul(
                    line.substr(15, std::string::npos)));
            }
        }
        if (content_length > kMaxBody) {
            Send(fd, "413 Payload Too Large", "{\"error\":\"body too large\"}");
            return;
        }
        if (content_length) {
            std::size_t have = raw.size() - (header_end + 4);
            while (have < content_length) {
                const ssize_t n = ::recv(fd, buf, sizeof(buf), 0);
                if (n <= 0) return;
                raw.append(buf, static_cast<std::size_t>(n));
                have = raw.size() - (header_end + 4);
            }
            body = raw.substr(header_end + 4, content_length);
        }
    }

    Log("[WEB] " + method + " " + path + (body.empty() ? "" : " " + body));

    if (method == "GET" && (path == "/" || path == "/index.html")) {
        SendFile(fd, web_root_ + "/index.html", "text/html");
        return;  // loading alone never claims control (P1.5-R03)
    }
    if (method == "GET" && path == "/controller.js") {
        SendFile(fd, web_root_ + "/controller.js", "text/javascript");
        return;
    }
    if (method == "GET" && path == "/style.css") {
        SendFile(fd, web_root_ + "/style.css", "text/css");
        return;
    }

    if (method == "POST" && path == "/api/session") {
        const std::string token = JsonString(body, "pair_token");
        std::string session_id;
        switch (sessions_.Claim(token, session_id)) {
            case ControllerSessions::ClaimResult::kClaimed: {
                Log("[WEB] session claimed id=" + session_id);
                Event e;
                e.type = EventType::kConnect;
                robot_.Post(e);
                Send(fd, "200 OK",
                     "{\"ok\":true,\"session_id\":\"" + JsonEscape(session_id) +
                         "\",\"mode\":\"TELEOP\"}");
                return;
            }
            case ControllerSessions::ClaimResult::kBusy:
                Send(fd, "409 Conflict", "{\"ok\":false,\"error\":\"busy\"}");
                return;
            case ControllerSessions::ClaimResult::kWrongToken:
            default:
                Send(fd, "403 Forbidden", "{\"ok\":false,\"error\":\"bad pair token\"}");
                return;
        }
    }

    if (method == "POST" && path == "/api/heartbeat") {
        const std::string id = JsonString(body, "session_id");
        if (sessions_.Heartbeat(id)) {
            Send(fd, "200 OK", "{\"ok\":true}");
        } else {
            Send(fd, "401 Unauthorized", "{\"ok\":false,\"error\":\"invalid session\"}");
        }
        return;
    }

    if (method == "POST" && path == "/api/control") {
        const std::string id = JsonString(body, "session_id");
        const std::string command = JsonString(body, "command");
        std::uint64_t seq = 0;
        std::size_t k = body.find("\"seq\"");
        if (k != std::string::npos) {
            // crude integer read: digits after the colon
            std::size_t c = body.find(':', k);
            if (c != std::string::npos) seq = std::stoull(body.substr(c + 1), nullptr, 10);
        }
        std::string error;
        if (!sessions_.Control(id, seq, command, error)) {
            // Malformed/stale/unknown: HTTP reject, nothing reaches the FSM (T12).
            Send(fd, "409 Conflict",
                 "{\"ok\":false,\"error\":\"" + JsonEscape(error) + "\"}");
            return;
        }
        Event e;
        e.type = EventType::kManualMotion;
        e.motion = MotionFromCommand(command);
        robot_.Post(e);
        Send(fd, "200 OK", "{\"ok\":true}");
        return;
    }

    if (method == "GET" && path == "/api/status") {
        std::ostringstream out;
        out << "{\"connected\":" << (sessions_.HasActive() ? "true" : "false")
            << ",\"mode\":\"" << StateName(robot_.state())
            << "\",\"last_command\":\"" << MotionName(hw_.last_motion())
            << "\",\"message\":\"\"}";
        Send(fd, "200 OK", out.str());
        return;
    }

    if (method == "POST" && path == "/api/release") {
        const std::string id = JsonString(body, "session_id");
        if (sessions_.Release(id)) {
            Log("[WEB] session released id=" + id);
            Event e;
            e.type = EventType::kDisconnect;
            robot_.Post(e);
            Send(fd, "200 OK", "{\"ok\":true}");
        } else {
            Send(fd, "401 Unauthorized", "{\"ok\":false,\"error\":\"invalid session\"}");
        }
        return;
    }

    Send(fd, "404 Not Found", "{\"error\":\"unknown route\"}");
}

}  // namespace trashtalk
