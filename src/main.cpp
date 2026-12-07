#include <fstream>
#include <iomanip>
#include <iostream>
#include <string>

#include "amp/amp_controller.hpp"
#include "amp/can_telemetry.hpp"
#include "sim/virtual_rf_bench.hpp"

namespace {

const char* state_name(amp::AmpState st) {
    switch (st) {
        case amp::AmpState::Init: return "INIT";
        case amp::AmpState::Standby: return "STANDBY";
        case amp::AmpState::RampBias: return "RAMP_BIAS";
        case amp::AmpState::ActiveTx: return "ACTIVE_TX";
        case amp::AmpState::FaultLockout: return "FAULT_LOCKOUT";
    }
    return "UNKNOWN";
}

void step_both(sim::VirtualRfBench& bench,
               amp::AmpController& ctrl,
               int ticks,
               std::ofstream* csv = nullptr) {
    for (int i = 0; i < ticks; ++i) {
        bench.step_physics_1ms();
        ctrl.tick_1ms();
        if (csv != nullptr && csv->is_open()) {
            const auto& s = ctrl.snapshot();
            *csv << s.tick_ms << ','
                 << state_name(s.state) << ','
                 << static_cast<int>(s.fault_flags) << ','
                 << (s.fwd_power_mw / 1000.0) << ','
                 << (s.rev_power_mw / 1000.0) << ','
                 << (s.vswr_milli / 1000.0) << ','
                 << (s.drain_current_ma / 1000.0) << ','
                 << (s.temp_cdeg / 100.0) << '\n';
        }
    }
}

void print_status(const amp::AmpController& ctrl) {
    const auto& s = ctrl.snapshot();
    std::cout << std::fixed << std::setprecision(2)
              << "[t=" << s.tick_ms << "ms] "
              << "state=" << state_name(s.state)
              << " faults=0x" << std::hex << static_cast<int>(s.fault_flags) << std::dec
              << " P_fwd=" << (s.fwd_power_mw / 1000.0) << "W"
              << " P_rev=" << (s.rev_power_mw / 1000.0) << "W"
              << " VSWR=" << (s.vswr_milli / 1000.0) << ":1"
              << " Ids=" << (s.drain_current_ma / 1000.0) << "A"
              << " T=" << (s.temp_cdeg / 100.0) << "C\n";
}

void print_last_can(const sim::VirtualRfBench& bench) {
    if (bench.can_log().empty()) {
        std::cout << "CAN log is empty.\n";
        return;
    }
    const auto& rec = bench.can_log().back();
    std::cout << "CAN ID=0x" << std::hex << rec.can_id << " [";
    for (std::size_t i = 0; i < 8; ++i) {
        std::cout << std::setw(2) << std::setfill('0') << static_cast<int>(rec.data[i]);
        if (i + 1 < 8) std::cout << ' ';
    }
    std::cout << "]" << std::dec << std::setfill(' ') << '\n';
}

int run_demo() {
    sim::VirtualRfBench bench;
    amp::AmpController ctrl(bench, bench, bench, bench, bench, bench);
    if (!ctrl.init()) {
        std::cerr << "Controller init failed!\n";
        return 1;
    }

    std::ofstream csv("rf_telemetry.csv");
    csv << "tick_ms,state,fault_flags,fwd_w,rev_w,vswr,current_a,temp_c\n";

    std::cout << "=== RF Power Amplifier Virtual Hardware Testbench ===\n";
    bench.send_scpi_from_host("*IDN?");
    step_both(bench, ctrl, 2, &csv);
    std::cout << "SCPI *IDN? -> " << bench.drain_uart_to_host();

    std::cout << "\n[1] Setting target power to 600 W and enabling RF output...\n";
    bench.send_scpi_from_host("POW:SET 600");
    bench.send_scpi_from_host("OUTP ON");
    step_both(bench, ctrl, 50, &csv);
    std::cout << "SCPI -> " << bench.drain_uart_to_host();
    print_status(ctrl);
    print_last_can(bench);

    std::cout << "\n[2] Injecting antenna mismatch (35% reflected power -> high VSWR)...\n";
    bench.set_reflection_ratio_pct(35U);
    step_both(bench, ctrl, 5, &csv);
    print_status(ctrl);
    print_last_can(bench);

    std::cout << "\n[3] Restoring 50-ohm load and clearing fault via SCPI...\n";
    bench.set_reflection_ratio_pct(2U);
    bench.send_scpi_from_host("SYST:FAULT:CLEAR");
    step_both(bench, ctrl, 2, &csv);
    std::cout << "SCPI SYST:FAULT:CLEAR -> " << bench.drain_uart_to_host();
    print_status(ctrl);

    std::cout << "\nTelemetry exported to rf_telemetry.csv ("
              << bench.can_log().size() << " CAN frames emitted, "
              << bench.watchdog_kicks() << " watchdog kicks).\n";
    return 0;
}

int run_interactive() {
    sim::VirtualRfBench bench;
    amp::AmpController ctrl(bench, bench, bench, bench, bench, bench);
    ctrl.init();

    std::cout << "Interactive RF Amp Bench (type '!help' for bench commands or SCPI like '*IDN?')\n";
    std::string line;
    while (std::cout << "> " && std::getline(std::cin, line)) {
        if (line == "!quit" || line == "!exit") break;
        if (line == "!help") {
            std::cout << "SCPI: *IDN?, POW:SET <W>, OUTP ON|OFF, MEAS:POW:FWD?, MEAS:VSWR?, MEAS:TEMP?, SYST:STAT?, SYST:FAULT:CLEAR\n"
                      << "Bench: !step <ms>, !vswr_fault, !vswr_ok, !overtemp, !cool, !can, !status, !quit\n";
            continue;
        }
        if (line == "!vswr_fault") {
            bench.set_reflection_ratio_pct(35U);
            step_both(bench, ctrl, 5);
            print_status(ctrl);
        } else if (line == "!vswr_ok") {
            bench.set_reflection_ratio_pct(2U);
            print_status(ctrl);
        } else if (line == "!overtemp") {
            bench.set_heatsink_temp_cdeg(7800);
            step_both(bench, ctrl, 2);
            print_status(ctrl);
        } else if (line == "!cool") {
            bench.set_heatsink_temp_cdeg(3200);
            print_status(ctrl);
        } else if (line == "!can") {
            print_last_can(bench);
        } else if (line == "!status") {
            print_status(ctrl);
        } else if (line.rfind("!step ", 0) == 0) {
            int ms = std::stoi(line.substr(6));
            step_both(bench, ctrl, ms);
            print_status(ctrl);
        } else if (!line.empty()) {
            bench.send_scpi_from_host(line);
            step_both(bench, ctrl, 2);
            std::string resp = bench.drain_uart_to_host();
            if (!resp.empty()) std::cout << resp;
        }
    }
    return 0;
}

}  // namespace

int main(int argc, char* argv[]) {
    if (argc > 1 && std::string(argv[1]) == "--interactive") {
        return run_interactive();
    }
    return run_demo();
}
