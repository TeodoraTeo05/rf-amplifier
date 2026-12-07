# System Architecture & Interface Specification

## 1. Firmware State Machine
```
INIT ──(init ok)──> STANDBY ──(OUTP ON)──> RAMP_BIAS (20 ms) ──> ACTIVE_TX
  │                    │                        │                     │
  └──(bus error)───────┴──────(any fault)───────┴─────────────────────┴──> FAULT_LOCKOUT
```
- **Fault Latches**: High VSWR (`> 3.000:1`), Over-Temperature (`>= 75.00 °C`), Over-Current (`>= 35.0 A`), Hardware Interlock, or SPI/I2C Bus Error.
- **Recovery**: `SYST:FAULT:CLEAR` succeeds only after temperature drops below `60.00 °C` hysteresis and the hardware interlock pin is cleared.

## 2. Peripheral & Bus Mapping
| Bus | CS / Addr | Device | Purpose |
|-----|-----------|--------|---------|
| SPI | CS 0 | 12-bit 4-ch ADC | Ch0: P_fwd (1500 W FS), Ch1: P_rev (500 W FS), Ch2: I_ds (45 A FS), Ch3: V_ds (60 V FS) |
| SPI | CS 1 | 12-bit DAC | ALC RF attenuator / gain control setpoint |
| I2C | `0x48` | TMP102/LM75 | Heatsink temperature (`0x00`), `THYST` (`0x02`), `TOS` (`0x03`) |
| UART | 115200 8N1 | SCPI Console | Remote control and telemetry queries |
| CAN | ID `0x310` | Telemetry Bus | 20 Hz status frame + immediate fault transition frame |

## 3. CAN 2.0A Telemetry Frame (`ID 0x310`, DLC = 8)
| Byte | Field | Encoding |
|------|-------|----------|
| 0 | State & Faults | `[7:4] AmpState`, `[3:0] FaultFlags` |
| 1 | Temperature | `int8_t` in °C (`-40..125`) |
| 2..3 | Forward Power | `uint16_t` big-endian, `0.1 W / LSB` |
| 4..5 | VSWR | `uint16_t` big-endian, `0.001 / LSB` (`1500 = 1.500:1`) |
| 6 | Drain Current | `uint8_t`, `0.2 A / LSB` |
| 7 | Integrity | CRC-8/ATM (`poly 0x07`, `init 0x00`) over bytes `0..6` |
