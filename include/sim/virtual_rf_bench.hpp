#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

#include "amp/can_telemetry.hpp"
#include "amp/hal_interfaces.hpp"
#include "amp/ring_buffer.hpp"

namespace sim {

struct RecordedCanFrame {
    std::uint32_t tick_ms{0};
    std::uint32_t can_id{0};
    std::array<std::uint8_t, 8> data{};
};

/// Virtual RF Power Amplifier hardware testbench implementing SPI, I2C, UART,
/// GPIO, Watchdog, and CAN peripherals with thermal and VSWR physics.
class VirtualRfBench : public amp::ISpiBus,
                       public amp::II2cBus,
                       public amp::IUart,
                       public amp::IGpio,
                       public amp::IWatchdog,
                       public amp::ICanBus {
public:
    VirtualRfBench() noexcept;

    // amp::ISpiBus
    amp::HalStatus transfer(std::uint8_t chip_select,
                            const std::uint8_t* tx,
                            std::uint8_t* rx,
                            std::size_t len) noexcept override;

    // amp::II2cBus
    amp::HalStatus write_reg(std::uint8_t dev_addr,
                             std::uint8_t reg,
                             const std::uint8_t* data,
                             std::size_t len) noexcept override;
    amp::HalStatus read_reg(std::uint8_t dev_addr,
                            std::uint8_t reg,
                            std::uint8_t* data,
                            std::size_t len) noexcept override;

    // amp::IUart
    amp::HalStatus write(const std::uint8_t* data, std::size_t len) noexcept override;
    bool read_byte(std::uint8_t& out) noexcept override;

    // amp::IGpio
    amp::HalStatus write_pin(amp::GpioPin pin, bool level) noexcept override;
    amp::HalStatus read_pin(amp::GpioPin pin, bool& level) noexcept override;

    // amp::IWatchdog
    void kick() noexcept override;

    // amp::ICanBus
    amp::HalStatus send(std::uint32_t can_id,
                        const std::uint8_t* data,
                        std::uint8_t dlc) noexcept override;

    // Host testbench controls
    void step_physics_1ms() noexcept;
    void send_scpi_from_host(const std::string& cmd);
    std::string drain_uart_to_host();

    void set_reflection_ratio_pct(std::uint32_t pct) noexcept { reflection_ratio_pct_ = pct; }
    void set_heatsink_temp_cdeg(std::int32_t cdeg) noexcept { heatsink_temp_cdeg_ = cdeg; }
    void set_ambient_temp_cdeg(std::int32_t cdeg) noexcept { ambient_temp_cdeg_ = cdeg; }
    void set_hw_interlock(bool tripped) noexcept { pins_[4] = tripped; }
    void inject_spi_error(bool enable) noexcept { spi_fault_ = enable; }
    void inject_i2c_nack(bool enable) noexcept { i2c_fault_ = enable; }
    void inject_overcurrent_ma(std::uint32_t extra_ma) noexcept { extra_current_ma_ = extra_ma; }

    bool pin_state(amp::GpioPin pin) const noexcept;
    std::uint32_t watchdog_kicks() const noexcept { return watchdog_kicks_; }
    std::uint16_t dac_counts() const noexcept { return alc_dac_counts_; }
    const std::vector<RecordedCanFrame>& can_log() const noexcept { return can_log_; }
    void clear_can_log() noexcept { can_log_.clear(); }

private:
    std::uint16_t compute_adc_counts(std::uint8_t channel) const noexcept;

    std::array<bool, 5> pins_{};
    std::array<std::uint8_t, 4> i2c_regs_msb_{};
    std::array<std::uint8_t, 4> i2c_regs_lsb_{};

    amp::RingBuffer<std::uint8_t, 512> uart_rx_buf_{};
    amp::RingBuffer<std::uint8_t, 512> uart_tx_buf_{};

    std::vector<RecordedCanFrame> can_log_{};
    std::uint32_t sim_tick_ms_{0U};
    std::uint32_t watchdog_kicks_{0U};
    std::uint16_t alc_dac_counts_{0U};

    // Physical RF plant state
    std::uint32_t actual_fwd_mw_{0U};
    std::uint32_t actual_rev_mw_{0U};
    std::uint32_t actual_current_ma_{0U};
    std::uint32_t actual_voltage_mv_{50000U};
    std::int32_t heatsink_temp_cdeg_{2800};  // 28.00 C
    std::int32_t ambient_temp_cdeg_{2500};   // 25.00 C

    std::uint32_t reflection_ratio_pct_{2U};  // 2% reflected (~1.33:1 VSWR)
    std::uint32_t extra_current_ma_{0U};
    bool spi_fault_{false};
    bool i2c_fault_{false};
};

}  // namespace sim
