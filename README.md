# RF Power Amplifier Embedded Firmware & Virtual Hardware Bench

Deterministic Embedded C++17 firmware for a **1 kW Solid-State RF Power Amplifier (SSPA)** controller, paired with a virtual hardware testbench (SPI ADC/DAC, I2C thermal sensor, UART SCPI interface, CAN telemetry, GPIO interlocks, and hardware watchdog).

## Key Engineering Highlights
- **Zero-Allocation Embedded Core (`src/amp/`)**: Compiles strictly with `-std=c++17 -fno-exceptions -fno-rtti -Wall -Wextra -Werror -pedantic`. No heap allocation in drivers, parsers, or real-time protection paths.
- **Hardware Abstraction Layer (`hal_interfaces.hpp`)**: Clean `ISpiBus`, `II2cBus`, `IUart`, `IGpio`, `IWatchdog`, and `ICanBus` interfaces enabling host-based HIL/SIL validation and seamless porting to ARM Cortex-M / STM32 / NXP microcontrollers.
- **Low-Level Peripheral Drivers**:
  - `SpiAdcDriver`: 12-bit 4-channel SPI ADC (MCP3204-style) for forward/reflected RF power, drain current, and 50 V rail voltage.
  - `I2cTempSensor`: TMP102/LM75-compatible I2C register driver (`0x48`) with configurable over-temperature shutdown (`TOS`) and hysteresis (`THYST`).
  - `CanTelemetryCodec`: 8-byte CAN 2.0A telemetry frame packing with CRC-8/ATM (`0x07`) integrity check.
  - `ScpiParser`: Zero-allocation UART SCPI command parser (`*IDN?`, `POW:SET`, `OUTP ON|OFF`, `MEAS:VSWR?`, `SYST:FAULT:CLEAR`).
- **Real-Time Protection & Sequencing (`AmpController`)**:
  - Safe power-up sequencing (`STANDBY -> RAMP_BIAS -> ACTIVE_TX`) ensuring gate bias settles before RF drive is enabled, and dropping RF before bias on fault.
  - Fixed-point Q16 VSWR calculation (`rf_math.hpp`) and <1 ms trip on high VSWR (`> 3.0:1`), over-temperature (`>= 75 °C` with `60 °C` hysteresis), over-current (`>= 35 A`), or bus/interlock fault.

## Build & Run in WSL
```bash
make test    # Build and run unit & fault-injection test suite
make run     # Run automated RF bench bring-up & VSWR trip demo (writes rf_telemetry.csv)
./build/rf_amp_sim --interactive   # Interactive SCPI + fault-injection console
```

## Optional Hardware / ARM Simulation Tools
To cross-compile and run this firmware on an emulated ARM Cortex-M MCU or extend to RTOS/HIL:
```bash
sudo apt update && sudo apt install -y gcc-arm-none-eabi gdb-multiarch qemu-system-arm cmake
```
See [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md) for the state machine, register map, and CAN frame specification.
