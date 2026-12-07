#include <cassert>
#include <cstdint>
#include <iostream>
#include <string>

#include "amp/amp_controller.hpp"
#include "amp/can_telemetry.hpp"
#include "amp/i2c_temp_sensor.hpp"
#include "amp/rf_math.hpp"
#include "amp/ring_buffer.hpp"
#include "amp/scpi_parser.hpp"
#include "amp/spi_adc_driver.hpp"
#include "sim/virtual_rf_bench.hpp"

namespace {

int g_passed = 0;

#define RUN_TEST(fn)                                                    \
    do {                                                                \
        fn();                                                           \
        ++g_passed;                                                     \
        std::cout << "[PASS] " << #fn << '\n';                          \
    } while (0)

void test_ring_buffer_wraparound() {
    amp::RingBuffer<std::uint8_t, 4> rb;
    assert(rb.empty());
    assert(rb.push(10U));
    assert(rb.push(20U));
    assert(rb.push(30U));
    assert(rb.full());
    assert(!rb.push(40U));  // 1 slot reserved for lock-free SPSC

    std::uint8_t val = 0U;
    assert(rb.pop(val) && val == 10U);
    assert(rb.push(40U));
    assert(rb.pop(val) && val == 20U);
    assert(rb.pop(val) && val == 30U);
    assert(rb.pop(val) && val == 40U);
    assert(rb.empty());
}

void test_vswr_fixed_point_math() {
    // 0 reflected -> 1.000:1
    assert(amp::rf_math::compute_vswr_milli(100000U, 0U) == 1000U);
    // 4% reflected (gamma = 0.2) -> (1.2 / 0.8) = 1.500:1
    const std::uint32_t vswr_15 = amp::rf_math::compute_vswr_milli(100000U, 4000U);
    assert(vswr_15 >= 1495U && vswr_15 <= 1505U);
    // 25% reflected (gamma = 0.5) -> (1.5 / 0.5) = 3.000:1
    const std::uint32_t vswr_30 = amp::rf_math::compute_vswr_milli(100000U, 25000U);
    assert(vswr_30 >= 2990U && vswr_30 <= 3010U);
    // Open/short load
    assert(amp::rf_math::compute_vswr_milli(100000U, 100000U) == 99999U);
}

void test_can_telemetry_codec_and_crc() {
    amp::TelemetrySnapshot in{};
    in.state = amp::AmpState::ActiveTx;
    in.fault_flags = amp::FaultFlag::kHighVswr;
    in.temp_cdeg = 5400;
    in.fwd_power_mw = 650500U;
    in.vswr_milli = 1420U;
    in.drain_current_ma = 22400U;

    auto frame = amp::CanTelemetryCodec::encode(in);
    amp::TelemetrySnapshot out{};
    assert(amp::CanTelemetryCodec::decode(frame, out));
    assert(out.state == amp::AmpState::ActiveTx);
    assert(out.fault_flags == amp::FaultFlag::kHighVswr);
    assert(out.temp_cdeg == 5400);
    assert(out.fwd_power_mw == 650500U);
    assert(out.vswr_milli == 1420U);
    assert(out.drain_current_ma == 22400U);

    // Corrupt a payload bit -> CRC check must reject frame
    frame[3] ^= 0x01U;
    assert(!amp::CanTelemetryCodec::decode(frame, out));
}

void test_scpi_parser_streaming() {
    amp::ScpiParser parser;
    amp::ScpiCommand cmd{};
    const std::string input = "  pow:set 750 \r\nMEAS:VSWR?\nBAD_CMD\n";

    int parsed_count = 0;
    for (char c : input) {
        if (parser.feed_byte(static_cast<std::uint8_t>(c), cmd)) {
            ++parsed_count;
            if (parsed_count == 1) {
                assert(cmd.type == amp::ScpiCommandType::PowerSet);
                assert(cmd.arg_u16 == 750U);
            } else if (parsed_count == 2) {
                assert(cmd.type == amp::ScpiCommandType::MeasVswrQuery);
            } else if (parsed_count == 3) {
                assert(cmd.type == amp::ScpiCommandType::Invalid);
            }
        }
    }
    assert(parsed_count == 3);
}

void test_amp_bias_ramp_and_vswr_trip() {
    sim::VirtualRfBench bench;
    amp::AmpController ctrl(bench, bench, bench, bench, bench, bench);
    assert(ctrl.init());
    assert(ctrl.snapshot().state == amp::AmpState::Standby);

    assert(ctrl.set_target_power_w(500U));
    assert(ctrl.request_rf_enable(true));

    // Step 1 tick -> enters RampBias (GateBias ON, RfEnable OFF)
    bench.step_physics_1ms();
    ctrl.tick_1ms();
    assert(ctrl.snapshot().state == amp::AmpState::RampBias);
    assert(bench.pin_state(amp::GpioPin::GateBiasEnable));
    assert(!bench.pin_state(amp::GpioPin::RfEnable));

    // Complete 20 ms bias ramp -> ActiveTx
    for (int i = 0; i < 25; ++i) {
        bench.step_physics_1ms();
        ctrl.tick_1ms();
    }
    assert(ctrl.snapshot().state == amp::AmpState::ActiveTx);
    assert(bench.pin_state(amp::GpioPin::RfEnable));
    assert(ctrl.snapshot().fwd_power_mw > 400000U);

    // Inject severe antenna mismatch (40% reflected power -> VSWR > 4.4:1)
    bench.set_reflection_ratio_pct(40U);
    bench.step_physics_1ms();
    ctrl.tick_1ms();
    assert(ctrl.snapshot().state == amp::AmpState::FaultLockout);
    assert((ctrl.snapshot().fault_flags & amp::FaultFlag::kHighVswr) != 0U);
    assert(!bench.pin_state(amp::GpioPin::RfEnable));
    assert(!bench.pin_state(amp::GpioPin::GateBiasEnable));
    assert(bench.pin_state(amp::GpioPin::FaultLed));

    // Cannot enable RF while latched in FaultLockout
    assert(!ctrl.request_rf_enable(true));

    // Restore load and clear fault
    bench.set_reflection_ratio_pct(2U);
    assert(ctrl.clear_fault());
    assert(ctrl.snapshot().state == amp::AmpState::Standby);
}

void test_over_temperature_hysteresis_and_bus_fault() {
    sim::VirtualRfBench bench;
    amp::AmpController ctrl(bench, bench, bench, bench, bench, bench);
    assert(ctrl.init());

    bench.set_heatsink_temp_cdeg(7600);  // 76.0 C >= 75.0 C trip
    bench.step_physics_1ms();
    ctrl.tick_1ms();
    assert(ctrl.snapshot().state == amp::AmpState::FaultLockout);
    assert((ctrl.snapshot().fault_flags & amp::FaultFlag::kOverTemp) != 0U);

    // Still above 60.0 C recovery hysteresis -> clear_fault must fail
    bench.set_heatsink_temp_cdeg(6500);
    bench.step_physics_1ms();
    ctrl.tick_1ms();
    assert(!ctrl.clear_fault());

    // Cool below 60.0 C -> clear_fault succeeds
    bench.set_heatsink_temp_cdeg(5500);
    bench.step_physics_1ms();
    ctrl.tick_1ms();
    assert(ctrl.clear_fault());
    assert(ctrl.snapshot().state == amp::AmpState::Standby);

    // Inject SPI bus fault -> immediate FaultLockout
    bench.inject_spi_error(true);
    ctrl.tick_1ms();
    assert(ctrl.snapshot().state == amp::AmpState::FaultLockout);
    assert((ctrl.snapshot().fault_flags & amp::FaultFlag::kBusError) != 0U);
}

void test_scpi_end_to_end_via_uart() {
    sim::VirtualRfBench bench;
    amp::AmpController ctrl(bench, bench, bench, bench, bench, bench);
    assert(ctrl.init());

    bench.send_scpi_from_host("*IDN?");
    bench.send_scpi_from_host("POW:SET 800");
    bench.send_scpi_from_host("OUTP ON");
    for (int i = 0; i < 30; ++i) {
        bench.step_physics_1ms();
        ctrl.tick_1ms();
    }
    bench.send_scpi_from_host("SYST:STAT?");
    bench.step_physics_1ms();
    ctrl.tick_1ms();

    const std::string resp = bench.drain_uart_to_host();
    assert(resp.find("ROHDE-SCHWARZ-SIM,SSPA-1KW") != std::string::npos);
    assert(resp.find("ACTIVE_TX") != std::string::npos);
}

}  // namespace

int main() {
    RUN_TEST(test_ring_buffer_wraparound);
    RUN_TEST(test_vswr_fixed_point_math);
    RUN_TEST(test_can_telemetry_codec_and_crc);
    RUN_TEST(test_scpi_parser_streaming);
    RUN_TEST(test_amp_bias_ramp_and_vswr_trip);
    RUN_TEST(test_over_temperature_hysteresis_and_bus_fault);
    RUN_TEST(test_scpi_end_to_end_via_uart);

    std::cout << "\nAll " << g_passed << " embedded firmware tests passed.\n";
    return 0;
}
