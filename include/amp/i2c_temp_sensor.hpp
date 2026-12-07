#pragma once

#include <cstdint>

#include "amp/hal_interfaces.hpp"

namespace amp {

/// Driver for a TMP102/LM75-compatible I2C digital heatsink temperature sensor.
class I2cTempSensor {
public:
    static constexpr std::uint8_t kDefaultAddress = 0x48U;
    static constexpr std::uint8_t kRegTemp = 0x00U;
    static constexpr std::uint8_t kRegConfig = 0x01U;
    static constexpr std::uint8_t kRegThyst = 0x02U;
    static constexpr std::uint8_t kRegTos = 0x03U;

    I2cTempSensor(II2cBus& bus, std::uint8_t i2c_addr = kDefaultAddress) noexcept;

    /// Configures over-temperature shutdown threshold (TOS) and hysteresis (centi-degC).
    HalStatus configure_limits(std::int32_t tos_cdeg,
                               std::int32_t thyst_cdeg) noexcept;

    /// Reads temperature in centi-degrees Celsius (e.g. 4525 = 45.25 C).
    HalStatus read_temperature_cdeg(std::int32_t& out_cdeg) noexcept;

private:
    static void encode_temp_reg(std::int32_t temp_cdeg, std::uint8_t out[2]) noexcept;
    static std::int32_t decode_temp_reg(const std::uint8_t raw[2]) noexcept;

    II2cBus& bus_;
    std::uint8_t addr_;
};

}  // namespace amp
