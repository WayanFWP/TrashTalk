#pragma once
// Input event model for the TrashTalk Phase 1 console FSM.
// The InputAdapter (main.cpp / tests) converts terminal lines into Events.
#include <cstdint>

namespace trashtalk {

enum class EventType : std::uint8_t {
    kConnect,
    kDisconnect,
    kManualMotion,
    kObstacleDistance,  // simulated front ultrasonic reading
    kObjectPresent,     // debounced camera level, not one pulse per frame
    kObjectAbsent,
    kTtsDone,
    kTtsError,
    kAudioPlaying,      // audio worker confirmed playback started
    kTurnDone,          // hardware finished the avoidance TURN (yaw angle reached)
};

enum class MotionCommand : std::uint8_t {
    kStop,
    kPatrol,
    kForward,
    kBack,
    kLeft,
    kRight,
    kTurn,  // avoidance turn: timed on mock, fixed yaw angle on the real robot
};

const char* MotionName(MotionCommand m);

struct Event {
    EventType type{};
    MotionCommand motion{MotionCommand::kStop};  // valid for kManualMotion
    int distance_cm{-1};                         // -1 = invalid sensor reading
    std::uint32_t request_id{0};                 // valid for kTtsDone / kTtsError
};

}  // namespace trashtalk
