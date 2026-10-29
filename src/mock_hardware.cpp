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

void MockHardware::SetFace(FaceMode f) {
    if (f == face_) return;
    face_ = f;
    Log(std::string("[FACE] ") + FaceName(f));
}

void MockHardware::SetLid(LidMode l) {
    if (l == lid_) return;
    lid_ = l;
    Log(std::string("[LID] ") + LidName(l) + " (mock)");
}

}  // namespace trashtalk
