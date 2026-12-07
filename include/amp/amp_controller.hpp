#pragma once

#include <cstdint>

#include "amp/can_telemetry.hpp"
#include "amp/hal_interfaces.hpp"
#include "amp/i2c_temp_sensor.hpp"
#include "amp/scpi_parser.hpp"
#include "amp/spi_adc_driver.hpp"

namespace amp {

struct ProtectionLimits {
    std::int32_t max_temp_cdeg{7500};        // 75.00 C trip threshold
    std::int32_t temp_recovery_cdeg{6000};   // 60.00 C hysteresis for fault clear
    std::uint32_t max_drain_current_ma{35000U};  // 35.0 A drain current trip
    std::uint32_t max_vswr_milli{3000U};     // 3.000:1 VSWR mismatch trip
    std::uint16_t max_power_w{1000U};        // 1000 W rated CW output
    std::uint32_t bias_ramp_ticks{20U};      // 20 ms gate bias settle window
    std::uint32_t telemetry_period_ticks{50U};  // 20 Hz CAN telemetry rate
};

/// Real-time deterministic controller for an RF solid-state power amplifier.
/// Runs with zero heap allocation (-fno-exceptions -fno-rtti compatible).
class AmpController {
public:
    static constexpr std::uint8_t kAdcChipSelect = 0U;
    static constexpr std::uint8_t kAlcDacChipSelect = 1U;

    AmpController(ISpiBus& spi,
                  II2cBus& i2c,
                  IUart& uart,
                  IGpio& gpio,
                  IWatchdog& watchdog,
                  ICanBus& can,
                  const ProtectionLimits& limits = ProtectionLimits{}) noexcept;

    bool init() noexcept;
    void tick_1ms() noexcept;

    bool request_rf_enable(bool enable) noexcept;
    bool set_target_power_w(std::uint16_t watts) noexcept;
    bool clear_fault() noexcept;

    const TelemetrySnapshot& snapshot() const noexcept { return snap_; }
    std::uint16_t alc_dac_counts() const noexcept { return alc_dac_counts_; }

private:
    void enter_fault(std::uint8_t fault_mask) noexcept;
    void set_safe_outputs(bool bias_on, bool rf_on, bool fault_led) noexcept;
    void update_alc_loop() noexcept;
    void process_uart_commands() noexcept;
    void handle_scpi_command(const ScpiCommand& cmd) noexcept;
    void send_uart_str(const char* str) noexcept;
    void send_uart_u32(std::uint32_t val) noexcept;
    void send_uart_fixed2(std::int32_t centi_val) noexcept;
    void transmit_can_telemetry() noexcept;

    ISpiBus& spi_;
    IUart& uart_;
    IGpio& gpio_;
    IWatchdog& watchdog_;
    ICanBus& can_;
    ProtectionLimits limits_;

    SpiAdcDriver adc_;
    I2cTempSensor temp_sensor_;
    ScpiParser scpi_{};
    TelemetrySnapshot snap_{};

    std::uint32_t ramp_counter_{0U};
    std::uint32_t telemetry_counter_{0U};
    std::uint16_t alc_dac_counts_{0U};
    std::uint8_t last_error_code_{0U};
    bool rf_requested_{false};
};

}  // namespace amp
