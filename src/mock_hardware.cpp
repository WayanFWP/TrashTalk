#include "hardware_iface.hpp"

#include <iostream>

namespace trashtalk {
namespace {

void Log(const std::string& line) {
    std::cout << line << std::endl;
}

}  // namespace

void MockHardware::SetMotion(MotionCommand m) {
    if (m == motion_) return;
    motion_ = m;
    Log(std::string("[MOTOR] ") + MotionName(m) + " (mock)");
}

void MockHardware::SetLid(LidMode l) {
    if (l == lid_) return;
    lid_ = l;
    Log(std::string("[LID] ") + LidName(l) + " (mock)");
}

void MockHardware::SetLidPercent(int pct) {
    lid_ = pct >= 50 ? LidMode::kOpen : LidMode::kClosed;
    Log("[LID] " + std::to_string(pct) + "% (mock)");
}

}  // namespace trashtalk
