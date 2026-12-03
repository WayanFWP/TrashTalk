#pragma once
// C++ mirror of TrashTalk_esp32/include/protocol.h.
// Keep the frame layout, payload sizes and CRC in sync with the firmware.
//
//   AA 55 | TYPE | LEN | SEQ | PAYLOAD (LEN) | CRC16-CCITT (low, high)
//   CRC covers TYPE, LEN, SEQ and PAYLOAD; init 0xFFFF, poly 0x1021.
#include <cstddef>
#include <cstdint>
#include <cstring>

namespace esp32 {

constexpr std::uint8_t kHdr0 = 0xAA;
constexpr std::uint8_t kHdr1 = 0x55;
constexpr std::size_t kFrameOverhead = 7;
constexpr std::size_t kMaxPayload = 128;

constexpr std::uint8_t kTelemetry = 0x01;
constexpr std::uint8_t kCmdMotor = 0x10;
constexpr std::uint8_t kCmdStop = 0x11;
constexpr std::uint8_t kCmdServo = 0x12;
constexpr std::uint8_t kCmdResetYaw = 0x13;

constexpr std::uint8_t kFlagFailsafe = 0x01;
constexpr std::uint8_t kFlagImuOk = 0x02;

#pragma pack(push, 1)
struct TelemetryPayload {
    std::uint32_t t_ms;
    float roll, pitch, yaw;
    float gx, gy, gz;
    float lax, lay, laz;
    float wax, way, waz;
    float dist_cm;  // -1 = never valid; otherwise the last valid HC-SR04 value
    std::int16_t motor_l, motor_r;
    std::uint8_t servo_deg;
    std::uint8_t flags;
};
struct CmdMotorPayload {
    std::int16_t left, right;
};
struct CmdServoPayload {
    std::uint8_t deg;
};
#pragma pack(pop)

static_assert(sizeof(TelemetryPayload) == 62, "telemetry must match the firmware");
static_assert(sizeof(CmdMotorPayload) == 4, "motor payload must match the firmware");
static_assert(sizeof(CmdServoPayload) == 1, "servo payload must match the firmware");

inline std::uint16_t Crc16Ccitt(std::uint16_t crc, const std::uint8_t* data,
                                std::size_t len) {
    while (len--) {
        crc ^= static_cast<std::uint16_t>(*data++) << 8;
        for (int i = 0; i < 8; ++i) {
            crc = (crc & 0x8000) ? static_cast<std::uint16_t>((crc << 1) ^ 0x1021)
                                 : static_cast<std::uint16_t>(crc << 1);
        }
    }
    return crc;
}

// Build one frame; out must hold kFrameOverhead + len bytes.
inline std::size_t BuildFrame(std::uint8_t* out, std::uint8_t type,
                              std::uint8_t seq, const void* payload,
                              std::uint8_t len) {
    out[0] = kHdr0;
    out[1] = kHdr1;
    out[2] = type;
    out[3] = len;
    out[4] = seq;
    if (len != 0) std::memcpy(&out[5], payload, len);
    const std::uint16_t crc = Crc16Ccitt(0xFFFF, &out[2], 3u + len);
    out[5 + len] = static_cast<std::uint8_t>(crc & 0xFF);
    out[6 + len] = static_cast<std::uint8_t>(crc >> 8);
    return kFrameOverhead + len;
}

// Byte-at-a-time state machine; returns true when a valid frame completes.
class FrameParser {
public:
    void Reset() { *this = FrameParser{}; }
    bool Feed(std::uint8_t b);

    std::uint8_t type() const { return type_; }
    std::uint8_t len() const { return len_; }
    std::uint8_t seq() const { return seq_; }
    const std::uint8_t* payload() const { return payload_; }
    std::uint32_t ok() const { return ok_; }
    std::uint32_t crc_errors() const { return crc_err_; }

private:
    enum class State : std::uint8_t {
        kHdr0, kHdr1, kType, kLen, kSeq, kPayload, kCrcLow, kCrcHigh,
    };
    State state_{State::kHdr0};
    std::uint8_t type_{0};
    std::uint8_t len_{0};
    std::uint8_t seq_{0};
    std::uint8_t idx_{0};
    std::uint8_t payload_[kMaxPayload]{};
    std::uint16_t crc_rx_{0};
    std::uint32_t ok_{0};
    std::uint32_t crc_err_{0};
};

inline bool FrameParser::Feed(std::uint8_t b) {
    switch (state_) {
        case State::kHdr0:
            if (b == kHdr0) state_ = State::kHdr1;
            break;
        case State::kHdr1:
            if (b == kHdr1) state_ = State::kType;
            else state_ = (b == kHdr0) ? State::kHdr1 : State::kHdr0;
            break;
        case State::kType:
            type_ = b;
            state_ = State::kLen;
            break;
        case State::kLen:
            if (b > kMaxPayload) {
                state_ = State::kHdr0;
            } else {
                len_ = b;
                state_ = State::kSeq;
            }
            break;
        case State::kSeq:
            seq_ = b;
            idx_ = 0;
            state_ = len_ != 0 ? State::kPayload : State::kCrcLow;
            break;
        case State::kPayload:
            payload_[idx_++] = b;
            if (idx_ >= len_) state_ = State::kCrcLow;
            break;
        case State::kCrcLow:
            crc_rx_ = b;
            state_ = State::kCrcHigh;
            break;
        case State::kCrcHigh: {
            crc_rx_ |= static_cast<std::uint16_t>(b) << 8;
            state_ = State::kHdr0;
            std::uint8_t head[3] = {type_, len_, seq_};
            std::uint16_t crc = Crc16Ccitt(0xFFFF, head, 3);
            crc = Crc16Ccitt(crc, payload_, len_);
            if (crc != crc_rx_) {
                ++crc_err_;
                return false;
            }
            ++ok_;
            return true;
        }
    }
    return false;
}

}  // namespace esp32
