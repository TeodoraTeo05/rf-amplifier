#pragma once

#include <cstdint>

#include "amp/hal_interfaces.hpp"

namespace amp {

enum class AdcChannel : std::uint8_t {
    ForwardPower = 0,
    ReflectedPower = 1,
    DrainCurrent = 2,
    DrainVoltage = 3
};

struct RfAdcSample {
    std::uint32_t fwd_power_mw{0};
    std::uint32_t rev_power_mw{0};
    std::uint32_t drain_current_ma{0};
    std::uint32_t drain_voltage_mv{0};
};

/// Driver for a 4-channel 12-bit SPI ADC (MCP3204-compatible framing)
/// monitoring RF directional coupler detectors and PA power rails.
class SpiAdcDriver {
public:
    static constexpr std::uint32_t kMaxFwdPowerMw = 1500000U;   // 1500 W full scale
    static constexpr std::uint32_t kMaxRevPowerMw = 500000U;    // 500 W full scale
    static constexpr std::uint32_t kMaxCurrentMa = 45000U;      // 45 A full scale
    static constexpr std::uint32_t kMaxVoltageMv = 60000U;      // 60 V full scale

    SpiAdcDriver(ISpiBus& bus, std::uint8_t chip_select) noexcept;

    HalStatus read_raw(AdcChannel ch, std::uint16_t& counts) noexcept;
    HalStatus sample_all(RfAdcSample& out) noexcept;

private:
    ISpiBus& bus_;
    std::uint8_t cs_;
};

}  // namespace amp
