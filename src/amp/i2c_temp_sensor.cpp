#include "amp/i2c_temp_sensor.hpp"

namespace amp {

I2cTempSensor::I2cTempSensor(II2cBus& bus, std::uint8_t i2c_addr) noexcept
    : bus_(bus), addr_(i2c_addr) {}

void I2cTempSensor::encode_temp_reg(std::int32_t temp_cdeg,
                                    std::uint8_t out[2]) noexcept {
    // 12-bit left-aligned TMP102 format: 1 LSB = 0.0625 C (6.25 cdegC)
    const std::int32_t counts = (temp_cdeg * 16) / 100;
    const std::uint16_t raw16 = static_cast<std::uint16_t>(counts << 4);
    out[0] = static_cast<std::uint8_t>((raw16 >> 8U) & 0xFFU);
    out[1] = static_cast<std::uint8_t>(raw16 & 0xFFU);
}

std::int32_t I2cTempSensor::decode_temp_reg(const std::uint8_t raw[2]) noexcept {
    const std::uint16_t raw16 =
        static_cast<std::uint16_t>((static_cast<std::uint16_t>(raw[0]) << 8U) | raw[1]);
    // Arithmetic shift right preserves sign for negative temperatures
    const std::int16_t signed_counts = static_cast<std::int16_t>(raw16) >> 4;
    return (static_cast<std::int32_t>(signed_counts) * 100) / 16;
}

HalStatus I2cTempSensor::configure_limits(std::int32_t tos_cdeg,
                                          std::int32_t thyst_cdeg) noexcept {
    std::uint8_t reg_bytes[2] = {0U, 0U};
    encode_temp_reg(tos_cdeg, reg_bytes);
    HalStatus st = bus_.write_reg(addr_, kRegTos, reg_bytes, 2U);
    if (st != HalStatus::Ok) {
        return st;
    }

    encode_temp_reg(thyst_cdeg, reg_bytes);
    return bus_.write_reg(addr_, kRegThyst, reg_bytes, 2U);
}

HalStatus I2cTempSensor::read_temperature_cdeg(std::int32_t& out_cdeg) noexcept {
    std::uint8_t raw[2] = {0U, 0U};
    const HalStatus st = bus_.read_reg(addr_, kRegTemp, raw, 2U);
    if (st != HalStatus::Ok) {
        return st;
    }
    out_cdeg = decode_temp_reg(raw);
    return HalStatus::Ok;
}

}  // namespace amp
