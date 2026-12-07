#include "amp/spi_adc_driver.hpp"

#include "amp/rf_math.hpp"

namespace amp {

SpiAdcDriver::SpiAdcDriver(ISpiBus& bus, std::uint8_t chip_select) noexcept
    : bus_(bus), cs_(chip_select) {}

HalStatus SpiAdcDriver::read_raw(AdcChannel ch, std::uint16_t& counts) noexcept {
    const std::uint8_t ch_idx = static_cast<std::uint8_t>(ch);
    if (ch_idx > 3U) {
        return HalStatus::InvalidArg;
    }

    // MCP3204-style 3-byte SPI command: start bit (1), single-ended (1), D2=0, D1..D0
    const std::uint8_t tx[3] = {
        0x06U,
        static_cast<std::uint8_t>(ch_idx << 6U),
        0x00U
    };
    std::uint8_t rx[3] = {0U, 0U, 0U};

    const HalStatus st = bus_.transfer(cs_, tx, rx, sizeof(tx));
    if (st != HalStatus::Ok) {
        return st;
    }

    counts = static_cast<std::uint16_t>(
        ((static_cast<std::uint16_t>(rx[1]) & 0x0FU) << 8U) |
        static_cast<std::uint16_t>(rx[2]));
    return HalStatus::Ok;
}

HalStatus SpiAdcDriver::sample_all(RfAdcSample& out) noexcept {
    std::uint16_t raw_fwd = 0U;
    std::uint16_t raw_rev = 0U;
    std::uint16_t raw_curr = 0U;
    std::uint16_t raw_volt = 0U;

    HalStatus st = read_raw(AdcChannel::ForwardPower, raw_fwd);
    if (st != HalStatus::Ok) return st;

    st = read_raw(AdcChannel::ReflectedPower, raw_rev);
    if (st != HalStatus::Ok) return st;

    st = read_raw(AdcChannel::DrainCurrent, raw_curr);
    if (st != HalStatus::Ok) return st;

    st = read_raw(AdcChannel::DrainVoltage, raw_volt);
    if (st != HalStatus::Ok) return st;

    out.fwd_power_mw = rf_math::scale_adc12(raw_fwd, kMaxFwdPowerMw);
    out.rev_power_mw = rf_math::scale_adc12(raw_rev, kMaxRevPowerMw);
    out.drain_current_ma = rf_math::scale_adc12(raw_curr, kMaxCurrentMa);
    out.drain_voltage_mv = rf_math::scale_adc12(raw_volt, kMaxVoltageMv);
    return HalStatus::Ok;
}

}  // namespace amp
