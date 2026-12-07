#pragma once

#include <array>
#include <cstdint>

namespace amp {

enum class AmpState : std::uint8_t {
    Init = 0,
    Standby = 1,
    RampBias = 2,
    ActiveTx = 3,
    FaultLockout = 4
};

namespace FaultFlag {
constexpr std::uint8_t kNone = 0x00U;
constexpr std::uint8_t kOverTemp = 0x01U;
constexpr std::uint8_t kOverCurrent = 0x02U;
constexpr std::uint8_t kHighVswr = 0x04U;
constexpr std::uint8_t kBusError = 0x08U;
}  // namespace FaultFlag

struct TelemetrySnapshot {
    AmpState state{AmpState::Init};
    std::uint8_t fault_flags{FaultFlag::kNone};
    std::int32_t temp_cdeg{0};
    std::uint32_t fwd_power_mw{0};
    std::uint32_t rev_power_mw{0};
    std::uint32_t vswr_milli{1000};
    std::uint32_t drain_current_ma{0};
    std::uint32_t drain_voltage_mv{0};
    std::uint16_t target_power_w{0};
    std::uint32_t tick_ms{0};
};

/// Encodes and decodes 8-byte CAN 2.0A telemetry frames with CRC-8/ATM integrity.
class CanTelemetryCodec {
public:
    static constexpr std::uint32_t kTelemetryCanId = 0x310U;
    static constexpr std::uint8_t kFrameSize = 8U;

    static std::uint8_t crc8(const std::uint8_t* data, std::uint8_t len) noexcept;
    static std::array<std::uint8_t, kFrameSize> encode(const TelemetrySnapshot& snap) noexcept;
    static bool decode(const std::array<std::uint8_t, kFrameSize>& frame,
                       TelemetrySnapshot& out) noexcept;
};

}  // namespace amp
