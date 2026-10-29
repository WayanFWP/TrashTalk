#pragma once
// Hardware abstraction + mock implementation.
// Phase 1 prints every hardware output; real STM32 integration is Phase 5.
#include <cstdint>
#include <string>

#include "event.hpp"

namespace trashtalk {

enum class FaceMode : std::uint8_t { kNeutral, kAngry, kTalking };
enum class LidMode : std::uint8_t { kClosed, kOpen, kSpeaking };

const char* FaceName(FaceMode f);
const char* LidName(LidMode l);

class HardwareIface {
public:
    virtual ~HardwareIface() = default;
    virtual void SetMotion(MotionCommand m) = 0;
    virtual void SetFace(FaceMode f) = 0;
    virtual void SetLid(LidMode l) = 0;
    virtual MotionCommand last_motion() const = 0;
    virtual FaceMode last_face() const = 0;
    virtual LidMode last_lid() const = 0;
};

// Records robot outputs and logs them like the Phase 1 PRD examples.
class MockHardware : public HardwareIface {
public:
    void SetMotion(MotionCommand m) override;
    void SetFace(FaceMode f) override;
    void SetLid(LidMode l) override;
    MotionCommand last_motion() const override { return motion_; }
    FaceMode last_face() const override { return face_; }
    LidMode last_lid() const override { return lid_; }

private:
    MotionCommand motion_{MotionCommand::kStop};
    FaceMode face_{FaceMode::kNeutral};
    LidMode lid_{LidMode::kClosed};
};

}  // namespace trashtalk
