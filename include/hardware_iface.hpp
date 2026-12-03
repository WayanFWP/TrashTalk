#pragma once
// Hardware abstraction + mock implementation.
// Phase 1 prints every output; Phase 5 swaps in the ESP32 serial bridge.
#include <cstdint>
#include <string>

#include "event.hpp"

namespace trashtalk {

// One lid servo. SPEAKING is a behavior (timer-driven OPEN/CLOSED toggling),
// not a persistent angle, so the interface only carries the two positions.
enum class LidMode : std::uint8_t { kClosed, kOpen };

const char* LidName(LidMode l);

class HardwareIface {
public:
    virtual ~HardwareIface() = default;
    virtual void SetMotion(MotionCommand m) = 0;
    virtual void SetLid(LidMode l) = 0;
    virtual MotionCommand last_motion() const = 0;
    virtual LidMode last_lid() const = 0;
    // Optional per-loop hook for real hardware: keepalive frames, serial
    // reads. Mock hardware does nothing.
    virtual void Tick() {}
};

// Records robot outputs and logs them like the Phase 1 PRD examples.
class MockHardware : public HardwareIface {
public:
    void SetMotion(MotionCommand m) override;
    void SetLid(LidMode l) override;
    MotionCommand last_motion() const override { return motion_; }
    LidMode last_lid() const override { return lid_; }

private:
    MotionCommand motion_{MotionCommand::kStop};
    LidMode lid_{LidMode::kClosed};
};

}  // namespace trashtalk
