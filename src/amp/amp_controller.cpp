#include "amp/amp_controller.hpp"

#include "amp/rf_math.hpp"

namespace amp {

namespace {

const char* state_to_str(AmpState st) noexcept {
    switch (st) {
        case AmpState::Init:
            return "INIT";
        case AmpState::Standby:
            return "STANDBY";
        case AmpState::RampBias:
            return "RAMP_BIAS";
        case AmpState::ActiveTx:
            return "ACTIVE_TX";
        case AmpState::FaultLockout:
            return "FAULT_LOCKOUT";
    }
    return "UNKNOWN";
}

}  // namespace

AmpController::AmpController(ISpiBus& spi,
                             II2cBus& i2c,
                             IUart& uart,
                             IGpio& gpio,
                             IWatchdog& watchdog,
                             ICanBus& can,
                             const ProtectionLimits& limits) noexcept
    : spi_(spi),
      uart_(uart),
      gpio_(gpio),
      watchdog_(watchdog),
      can_(can),
      limits_(limits),
      adc_(spi, kAdcChipSelect),
      temp_sensor_(i2c, I2cTempSensor::kDefaultAddress) {}

bool AmpController::init() noexcept {
    set_safe_outputs(false, false, false);
    rf_requested_ = false;
    snap_.state = AmpState::Init;
    snap_.fault_flags = FaultFlag::kNone;
    snap_.target_power_w = 100U;
    snap_.tick_ms = 0U;

    if (temp_sensor_.configure_limits(limits_.max_temp_cdeg,
                                      limits_.temp_recovery_cdeg) != HalStatus::Ok) {
        enter_fault(FaultFlag::kBusError);
        return false;
    }

    snap_.state = AmpState::Standby;
    update_alc_loop();
    return true;
}

void AmpController::set_safe_outputs(bool bias_on,
                                     bool rf_on,
                                     bool fault_led) noexcept {
    gpio_.write_pin(GpioPin::RfEnable, rf_on);
    gpio_.write_pin(GpioPin::GateBiasEnable, bias_on);
    gpio_.write_pin(GpioPin::TxActiveLed, rf_on);
    gpio_.write_pin(GpioPin::FaultLed, fault_led);
}

void AmpController::enter_fault(std::uint8_t fault_mask) noexcept {
    // Drop RF drive before gate bias to protect LDMOS/GaN power stage
    set_safe_outputs(false, false, true);
    rf_requested_ = false;
    alc_dac_counts_ = 0U;
    const std::uint8_t dac_tx[2] = {0U, 0U};
    std::uint8_t dac_rx[2] = {0U, 0U};
    spi_.transfer(kAlcDacChipSelect, dac_tx, dac_rx, 2U);

    snap_.fault_flags = static_cast<std::uint8_t>(snap_.fault_flags | fault_mask);
    if (snap_.state != AmpState::FaultLockout) {
        snap_.state = AmpState::FaultLockout;
        transmit_can_telemetry();
    }
}

bool AmpController::request_rf_enable(bool enable) noexcept {
    if (snap_.state == AmpState::FaultLockout) {
        return false;
    }
    rf_requested_ = enable;
    if (!enable && (snap_.state == AmpState::ActiveTx ||
                    snap_.state == AmpState::RampBias)) {
        set_safe_outputs(false, false, false);
        snap_.state = AmpState::Standby;
        ramp_counter_ = 0U;
    }
    return true;
}

bool AmpController::set_target_power_w(std::uint16_t watts) noexcept {
    if (watts > limits_.max_power_w) {
        last_error_code_ = 102U;  // Parameter out of range
        return false;
    }
    snap_.target_power_w = watts;
    return true;
}

bool AmpController::clear_fault() noexcept {
    if (snap_.state != AmpState::FaultLockout) {
        return true;
    }
    if (snap_.temp_cdeg > limits_.temp_recovery_cdeg) {
        last_error_code_ = 201U;  // Heatsink still above recovery threshold
        return false;
    }

    bool hw_interlock_tripped = false;
    if (gpio_.read_pin(GpioPin::InterlockInput, hw_interlock_tripped) != HalStatus::Ok ||
        hw_interlock_tripped) {
        last_error_code_ = 202U;  // Hardware interlock active
        return false;
    }

    snap_.fault_flags = FaultFlag::kNone;
    snap_.state = AmpState::Standby;
    set_safe_outputs(false, false, false);
    transmit_can_telemetry();
    return true;
}

void AmpController::update_alc_loop() noexcept {
    if (snap_.state != AmpState::ActiveTx) {
        alc_dac_counts_ = 0U;
    } else {
        const std::uint32_t target_mw =
            static_cast<std::uint32_t>(snap_.target_power_w) * 1000U;
        const std::uint32_t open_loop_counts =
            (static_cast<std::uint32_t>(snap_.target_power_w) * 4095U) /
            limits_.max_power_w;

        // Simple proportional trim around open-loop feedforward setpoint
        const std::int32_t err_mw =
            static_cast<std::int32_t>(target_mw) -
            static_cast<std::int32_t>(snap_.fwd_power_mw);
        const std::int32_t trim = err_mw / 2000;  // 0.5 count per watt error
        std::int32_t next = static_cast<std::int32_t>(open_loop_counts) + trim;
        if (next < 0) next = 0;
        if (next > 4095) next = 4095;
        alc_dac_counts_ = static_cast<std::uint16_t>(next);
    }

    const std::uint8_t tx[2] = {
        static_cast<std::uint8_t>((alc_dac_counts_ >> 8U) & 0x0FU),
        static_cast<std::uint8_t>(alc_dac_counts_ & 0xFFU)
    };
    std::uint8_t rx[2] = {0U, 0U};
    if (spi_.transfer(kAlcDacChipSelect, tx, rx, 2U) != HalStatus::Ok) {
        enter_fault(FaultFlag::kBusError);
    }
}

void AmpController::tick_1ms() noexcept {
    watchdog_.kick();
    ++snap_.tick_ms;

    RfAdcSample adc_sample{};
    std::int32_t temp_cdeg = 0;
    bool hw_interlock_tripped = false;

    const bool bus_ok =
        (adc_.sample_all(adc_sample) == HalStatus::Ok) &&
        (temp_sensor_.read_temperature_cdeg(temp_cdeg) == HalStatus::Ok) &&
        (gpio_.read_pin(GpioPin::InterlockInput, hw_interlock_tripped) == HalStatus::Ok);

    if (!bus_ok) {
        enter_fault(FaultFlag::kBusError);
        process_uart_commands();
        return;
    }

    snap_.fwd_power_mw = adc_sample.fwd_power_mw;
    snap_.rev_power_mw = adc_sample.rev_power_mw;
    snap_.drain_current_ma = adc_sample.drain_current_ma;
    snap_.drain_voltage_mv = adc_sample.drain_voltage_mv;
    snap_.temp_cdeg = temp_cdeg;
    snap_.vswr_milli =
        rf_math::compute_vswr_milli(snap_.fwd_power_mw, snap_.rev_power_mw);

    // Evaluate real-time protection interlocks
    std::uint8_t fault_mask = FaultFlag::kNone;
    if (snap_.temp_cdeg >= limits_.max_temp_cdeg) {
        fault_mask |= FaultFlag::kOverTemp;
    }
    if (snap_.drain_current_ma >= limits_.max_drain_current_ma) {
        fault_mask |= FaultFlag::kOverCurrent;
    }
    if ((snap_.state == AmpState::ActiveTx) &&
        (snap_.vswr_milli > limits_.max_vswr_milli)) {
        fault_mask |= FaultFlag::kHighVswr;
    }
    if (hw_interlock_tripped) {
        fault_mask |= FaultFlag::kBusError;
    }

    if (fault_mask != FaultFlag::kNone) {
        enter_fault(fault_mask);
        process_uart_commands();
        return;
    }

    // Advance amplifier sequencing state machine
    switch (snap_.state) {
        case AmpState::Init:
            snap_.state = AmpState::Standby;
            set_safe_outputs(false, false, false);
            break;

        case AmpState::Standby:
            if (rf_requested_) {
                snap_.state = AmpState::RampBias;
                ramp_counter_ = 0U;
                set_safe_outputs(true, false, false);
            }
            break;

        case AmpState::RampBias:
            if (!rf_requested_) {
                snap_.state = AmpState::Standby;
                set_safe_outputs(false, false, false);
            } else if (++ramp_counter_ >= limits_.bias_ramp_ticks) {
                snap_.state = AmpState::ActiveTx;
                set_safe_outputs(true, true, false);
            }
            break;

        case AmpState::ActiveTx:
            if (!rf_requested_) {
                snap_.state = AmpState::Standby;
                set_safe_outputs(false, false, false);
            }
            break;

        case AmpState::FaultLockout:
            set_safe_outputs(false, false, true);
            break;
    }

    update_alc_loop();
    process_uart_commands();

    if (++telemetry_counter_ >= limits_.telemetry_period_ticks) {
        telemetry_counter_ = 0U;
        transmit_can_telemetry();
    }
}

void AmpController::transmit_can_telemetry() noexcept {
    const auto frame = CanTelemetryCodec::encode(snap_);
    can_.send(CanTelemetryCodec::kTelemetryCanId,
              frame.data(),
              CanTelemetryCodec::kFrameSize);
}

void AmpController::send_uart_str(const char* str) noexcept {
    std::size_t len = 0U;
    while (str[len] != '\0') {
        ++len;
    }
    uart_.write(reinterpret_cast<const std::uint8_t*>(str), len);
}

void AmpController::send_uart_u32(std::uint32_t val) noexcept {
    char buf[12] = {};
    std::size_t pos = 0U;
    if (val == 0U) {
        buf[pos++] = '0';
    } else {
        char rev[12] = {};
        std::size_t rpos = 0U;
        while (val > 0U) {
            rev[rpos++] = static_cast<char>('0' + (val % 10U));
            val /= 10U;
        }
        while (rpos > 0U) {
            buf[pos++] = rev[--rpos];
        }
    }
    uart_.write(reinterpret_cast<const std::uint8_t*>(buf), pos);
}

void AmpController::send_uart_fixed2(std::int32_t centi_val) noexcept {
    if (centi_val < 0) {
        send_uart_str("-");
        centi_val = -centi_val;
    }
    const std::uint32_t whole = static_cast<std::uint32_t>(centi_val / 100);
    const std::uint32_t frac = static_cast<std::uint32_t>(centi_val % 100);
    send_uart_u32(whole);
    send_uart_str(".");
    if (frac < 10U) {
        send_uart_str("0");
    }
    send_uart_u32(frac);
}

void AmpController::process_uart_commands() noexcept {
    std::uint8_t byte = 0U;
    ScpiCommand cmd{};
    while (uart_.read_byte(byte)) {
        if (scpi_.feed_byte(byte, cmd)) {
            handle_scpi_command(cmd);
        }
    }
}

void AmpController::handle_scpi_command(const ScpiCommand& cmd) noexcept {
    switch (cmd.type) {
        case ScpiCommandType::IdnQuery:
            send_uart_str("ROHDE-SCHWARZ-SIM,SSPA-1KW,SN0001,FW1.0.0\n");
            break;
        case ScpiCommandType::OutpOn:
            if (request_rf_enable(true)) {
                send_uart_str("OK\n");
            } else {
                last_error_code_ = 200U;
                send_uart_str("ERR:FAULT_LOCKOUT\n");
            }
            break;
        case ScpiCommandType::OutpOff:
            request_rf_enable(false);
            send_uart_str("OK\n");
            break;
        case ScpiCommandType::OutpQuery:
            send_uart_str((snap_.state == AmpState::ActiveTx ||
                           snap_.state == AmpState::RampBias)
                              ? "1\n"
                              : "0\n");
            break;
        case ScpiCommandType::PowerSet:
            if (set_target_power_w(cmd.arg_u16)) {
                send_uart_str("OK\n");
            } else {
                send_uart_str("ERR:RANGE\n");
            }
            break;
        case ScpiCommandType::PowerQuery:
            send_uart_u32(snap_.target_power_w);
            send_uart_str("\n");
            break;
        case ScpiCommandType::MeasFwdQuery:
            send_uart_fixed2(static_cast<std::int32_t>(snap_.fwd_power_mw / 10U));
            send_uart_str("\n");
            break;
        case ScpiCommandType::MeasRevQuery:
            send_uart_fixed2(static_cast<std::int32_t>(snap_.rev_power_mw / 10U));
            send_uart_str("\n");
            break;
        case ScpiCommandType::MeasVswrQuery:
            send_uart_fixed2(static_cast<std::int32_t>(snap_.vswr_milli / 10U));
            send_uart_str("\n");
            break;
        case ScpiCommandType::MeasTempQuery:
            send_uart_fixed2(snap_.temp_cdeg);
            send_uart_str("\n");
            break;
        case ScpiCommandType::MeasCurrQuery:
            send_uart_fixed2(static_cast<std::int32_t>(snap_.drain_current_ma / 10U));
            send_uart_str("\n");
            break;
        case ScpiCommandType::SystStatQuery:
            send_uart_str(state_to_str(snap_.state));
            send_uart_str("\n");
            break;
        case ScpiCommandType::SystErrQuery:
            send_uart_u32(last_error_code_);
            send_uart_str("\n");
            last_error_code_ = 0U;
            break;
        case ScpiCommandType::SystFaultClear:
            send_uart_str(clear_fault() ? "OK\n" : "ERR:FAULT_ACTIVE\n");
            break;
        case ScpiCommandType::Invalid:
            last_error_code_ = 100U;
            send_uart_str("ERR:SYNTAX\n");
            break;
    }
}

}  // namespace amp
