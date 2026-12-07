#pragma once

#include <cstddef>
#include <cstdint>

namespace amp {

enum class HalStatus : std::uint8_t {
    Ok = 0,
    Timeout,
    BusError,
    InvalidArg,
    Nack
};

enum class GpioPin : std::uint8_t {
    RfEnable = 0,
    GateBiasEnable,
    FaultLed,
    TxActiveLed,
    InterlockInput
};

/// Abstract full-duplex SPI bus interface (board-independent HAL).
class ISpiBus {
public:
    virtual ~ISpiBus() = default;
    virtual HalStatus transfer(std::uint8_t chip_select,
                               const std::uint8_t* tx,
                               std::uint8_t* rx,
                               std::size_t len) noexcept = 0;
};

/// Abstract I2C register-oriented bus interface.
class II2cBus {
public:
    virtual ~II2cBus() = default;
    virtual HalStatus write_reg(std::uint8_t dev_addr,
                                std::uint8_t reg,
                                const std::uint8_t* data,
                                std::size_t len) noexcept = 0;
    virtual HalStatus read_reg(std::uint8_t dev_addr,
                               std::uint8_t reg,
                               std::uint8_t* data,
                               std::size_t len) noexcept = 0;
};

/// Abstract non-blocking UART interface for SCPI telemetry/control.
class IUart {
public:
    virtual ~IUart() = default;
    virtual HalStatus write(const std::uint8_t* data, std::size_t len) noexcept = 0;
    virtual bool read_byte(std::uint8_t& out) noexcept = 0;
};

/// Abstract GPIO interface for amplifier interlocks and stage enables.
class IGpio {
public:
    virtual ~IGpio() = default;
    virtual HalStatus write_pin(GpioPin pin, bool level) noexcept = 0;
    virtual HalStatus read_pin(GpioPin pin, bool& level) noexcept = 0;
};

/// Abstract hardware watchdog timer interface.
class IWatchdog {
public:
    virtual ~IWatchdog() = default;
    virtual void kick() noexcept = 0;
};

/// Abstract CAN 2.0A frame transmitter for system telemetry.
class ICanBus {
public:
    virtual ~ICanBus() = default;
    virtual HalStatus send(std::uint32_t can_id,
                           const std::uint8_t* data,
                           std::uint8_t dlc) noexcept = 0;
};

}  // namespace amp
