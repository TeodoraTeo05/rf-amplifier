#include "sim/virtual_rf_bench.hpp"

#include "amp/amp_controller.hpp"
#include "amp/i2c_temp_sensor.hpp"
#include "amp/spi_adc_driver.hpp"

namespace sim {

namespace {

std::uint16_t to_adc12(std::uint32_t value, std::uint32_t full_scale) noexcept {
    if (value >= full_scale) {
        return 4095U;
    }
    return static_cast<std::uint16_t>((static_cast<std::uint64_t>(value) * 4095ULL) / full_scale);
}

}  // namespace

VirtualRfBench::VirtualRfBench() noexcept {
    step_physics_1ms();
}

std::uint16_t VirtualRfBench::compute_adc_counts(std::uint8_t channel) const noexcept {
    switch (channel) {
        case 0U:
            return to_adc12(actual_fwd_mw_, amp::SpiAdcDriver::kMaxFwdPowerMw);
        case 1U:
            return to_adc12(actual_rev_mw_, amp::SpiAdcDriver::kMaxRevPowerMw);
        case 2U:
            return to_adc12(actual_current_ma_, amp::SpiAdcDriver::kMaxCurrentMa);
        case 3U:
            return to_adc12(actual_voltage_mv_, amp::SpiAdcDriver::kMaxVoltageMv);
        default:
            return 0U;
    }
}

amp::HalStatus VirtualRfBench::transfer(std::uint8_t chip_select,
                                        const std::uint8_t* tx,
                                        std::uint8_t* rx,
                                        std::size_t len) noexcept {
    if (spi_fault_) {
        return amp::HalStatus::BusError;
    }
    if (tx == nullptr || rx == nullptr) {
        return amp::HalStatus::InvalidArg;
    }

    if (chip_select == amp::AmpController::kAdcChipSelect && len == 3U) {
        const std::uint8_t ch = static_cast<std::uint8_t>((tx[1] >> 6U) & 0x03U);
        const std::uint16_t counts = compute_adc_counts(ch);
        rx[0] = 0x00U;
        rx[1] = static_cast<std::uint8_t>((counts >> 8U) & 0x0FU);
        rx[2] = static_cast<std::uint8_t>(counts & 0xFFU);
        return amp::HalStatus::Ok;
    }

    if (chip_select == amp::AmpController::kAlcDacChipSelect && len == 2U) {
        alc_dac_counts_ = static_cast<std::uint16_t>(
            ((static_cast<std::uint16_t>(tx[0]) & 0x0FU) << 8U) | tx[1]);
        rx[0] = 0x00U;
        rx[1] = 0x00U;
        return amp::HalStatus::Ok;
    }

    return amp::HalStatus::InvalidArg;
}

amp::HalStatus VirtualRfBench::write_reg(std::uint8_t dev_addr,
                                         std::uint8_t reg,
                                         const std::uint8_t* data,
                                         std::size_t len) noexcept {
    if (i2c_fault_ || dev_addr != amp::I2cTempSensor::kDefaultAddress) {
        return amp::HalStatus::Nack;
    }
    if (reg >= 4U || data == nullptr || len != 2U) {
        return amp::HalStatus::InvalidArg;
    }
    i2c_regs_msb_[reg] = data[0];
    i2c_regs_lsb_[reg] = data[1];
    return amp::HalStatus::Ok;
}

amp::HalStatus VirtualRfBench::read_reg(std::uint8_t dev_addr,
                                        std::uint8_t reg,
                                        std::uint8_t* data,
                                        std::size_t len) noexcept {
    if (i2c_fault_ || dev_addr != amp::I2cTempSensor::kDefaultAddress) {
        return amp::HalStatus::Nack;
    }
    if (reg >= 4U || data == nullptr || len != 2U) {
        return amp::HalStatus::InvalidArg;
    }
    if (reg == amp::I2cTempSensor::kRegTemp) {
        const std::int32_t counts = (heatsink_temp_cdeg_ * 16) / 100;
        const std::uint16_t raw16 = static_cast<std::uint16_t>(counts << 4);
        data[0] = static_cast<std::uint8_t>((raw16 >> 8U) & 0xFFU);
        data[1] = static_cast<std::uint8_t>(raw16 & 0xFFU);
    } else {
        data[0] = i2c_regs_msb_[reg];
        data[1] = i2c_regs_lsb_[reg];
    }
    return amp::HalStatus::Ok;
}

amp::HalStatus VirtualRfBench::write(const std::uint8_t* data,
                                     std::size_t len) noexcept {
    if (data == nullptr) {
        return amp::HalStatus::InvalidArg;
    }
    for (std::size_t i = 0U; i < len; ++i) {
        if (!uart_tx_buf_.push(data[i])) {
            return amp::HalStatus::Timeout;
        }
    }
    return amp::HalStatus::Ok;
}

bool VirtualRfBench::read_byte(std::uint8_t& out) noexcept {
    return uart_rx_buf_.pop(out);
}

amp::HalStatus VirtualRfBench::write_pin(amp::GpioPin pin, bool level) noexcept {
    const std::size_t idx = static_cast<std::size_t>(pin);
    if (idx >= pins_.size() || pin == amp::GpioPin::InterlockInput) {
        return amp::HalStatus::InvalidArg;
    }
    pins_[idx] = level;
    return amp::HalStatus::Ok;
}

amp::HalStatus VirtualRfBench::read_pin(amp::GpioPin pin, bool& level) noexcept {
    const std::size_t idx = static_cast<std::size_t>(pin);
    if (idx >= pins_.size()) {
        return amp::HalStatus::InvalidArg;
    }
    level = pins_[idx];
    return amp::HalStatus::Ok;
}

bool VirtualRfBench::pin_state(amp::GpioPin pin) const noexcept {
    return pins_[static_cast<std::size_t>(pin)];
}

void VirtualRfBench::kick() noexcept {
    ++watchdog_kicks_;
}

amp::HalStatus VirtualRfBench::send(std::uint32_t can_id,
                                    const std::uint8_t* data,
                                    std::uint8_t dlc) noexcept {
    if (data == nullptr || dlc > 8U) {
        return amp::HalStatus::InvalidArg;
    }
    RecordedCanFrame rec{};
    rec.tick_ms = sim_tick_ms_;
    rec.can_id = can_id;
    for (std::uint8_t i = 0U; i < dlc; ++i) {
        rec.data[i] = data[i];
    }
    can_log_.push_back(rec);
    return amp::HalStatus::Ok;
}

void VirtualRfBench::step_physics_1ms() noexcept {
    ++sim_tick_ms_;
    const bool bias_on = pin_state(amp::GpioPin::GateBiasEnable);
    const bool rf_on = pin_state(amp::GpioPin::RfEnable);

    if (bias_on && rf_on) {
        const std::uint32_t target_fwd_mw =
            (static_cast<std::uint32_t>(alc_dac_counts_) * 1000000U) / 4095U;
        // First-order RF envelope settling (~5 ms time constant)
        const std::int32_t delta =
            (static_cast<std::int32_t>(target_fwd_mw) -
             static_cast<std::int32_t>(actual_fwd_mw_)) / 4;
        actual_fwd_mw_ = static_cast<std::uint32_t>(
            static_cast<std::int32_t>(actual_fwd_mw_) + delta);
        actual_rev_mw_ = (actual_fwd_mw_ * reflection_ratio_pct_) / 100U;

        // Assume ~60% PA drain efficiency on 50 V rail + 2.0 A quiescent bias
        const std::uint32_t dc_power_mw = (actual_fwd_mw_ * 100U) / 60U;
        actual_current_ma_ = 2000U + (dc_power_mw / 50U) + extra_current_ma_;
    } else if (bias_on) {
        actual_fwd_mw_ = 0U;
        actual_rev_mw_ = 0U;
        actual_current_ma_ = 2000U + extra_current_ma_;
    } else {
        actual_fwd_mw_ = 0U;
        actual_rev_mw_ = 0U;
        actual_current_ma_ = 50U + extra_current_ma_;
    }

    // Simple thermal RC model: dissipated heat warms heatsink, fan cools toward ambient
    const std::int32_t heat_cdeg_per_s =
        static_cast<std::int32_t>((actual_current_ma_ * 50U) / 100000U);
    const std::int32_t cooling =
        (heatsink_temp_cdeg_ - ambient_temp_cdeg_) / 200;
    heatsink_temp_cdeg_ += (heat_cdeg_per_s - cooling);
}

void VirtualRfBench::send_scpi_from_host(const std::string& cmd) {
    for (char c : cmd) {
        uart_rx_buf_.push(static_cast<std::uint8_t>(c));
    }
    if (cmd.empty() || cmd.back() != '\n') {
        uart_rx_buf_.push(static_cast<std::uint8_t>('\n'));
    }
}

std::string VirtualRfBench::drain_uart_to_host() {
    std::string out;
    std::uint8_t b = 0U;
    while (uart_tx_buf_.pop(b)) {
        out.push_back(static_cast<char>(b));
    }
    return out;
}

}  // namespace sim
