#include "amp/can_telemetry.hpp"

namespace amp {

std::uint8_t CanTelemetryCodec::crc8(const std::uint8_t* data,
                                     std::uint8_t len) noexcept {
    std::uint8_t crc = 0x00U;
    for (std::uint8_t i = 0U; i < len; ++i) {
        crc ^= data[i];
        for (std::uint8_t bit = 0U; bit < 8U; ++bit) {
            if ((crc & 0x80U) != 0U) {
                crc = static_cast<std::uint8_t>((crc << 1U) ^ 0x07U);
            } else {
                crc = static_cast<std::uint8_t>(crc << 1U);
            }
        }
    }
    return crc;
}

std::array<std::uint8_t, CanTelemetryCodec::kFrameSize>
CanTelemetryCodec::encode(const TelemetrySnapshot& snap) noexcept {
    std::array<std::uint8_t, kFrameSize> frame{};

    const std::uint8_t state_nibble = static_cast<std::uint8_t>(snap.state) & 0x0FU;
    const std::uint8_t fault_nibble = snap.fault_flags & 0x0FU;
    frame[0] = static_cast<std::uint8_t>((state_nibble << 4U) | fault_nibble);

    // Clamp temperature to int8_t [-40..125] degC
    std::int32_t temp_c = snap.temp_cdeg / 100;
    if (temp_c < -40) temp_c = -40;
    if (temp_c > 125) temp_c = 125;
    frame[1] = static_cast<std::uint8_t>(static_cast<std::int8_t>(temp_c));

    // Forward power in 0.1 W units (clamped to 6553.5 W)
    const std::uint32_t fwd_dec_w = snap.fwd_power_mw / 100U;
    const std::uint16_t fwd_u16 =
        (fwd_dec_w > 65535U) ? 65535U : static_cast<std::uint16_t>(fwd_dec_w);
    frame[2] = static_cast<std::uint8_t>((fwd_u16 >> 8U) & 0xFFU);
    frame[3] = static_cast<std::uint8_t>(fwd_u16 & 0xFFU);

    // VSWR in milli-units (clamped to 65.535:1)
    const std::uint16_t vswr_u16 =
        (snap.vswr_milli > 65535U) ? 65535U : static_cast<std::uint16_t>(snap.vswr_milli);
    frame[4] = static_cast<std::uint8_t>((vswr_u16 >> 8U) & 0xFFU);
    frame[5] = static_cast<std::uint8_t>(vswr_u16 & 0xFFU);

    // Drain current in 0.2 A steps (200 mA per LSB, up to 51.0 A)
    const std::uint32_t curr_step = snap.drain_current_ma / 200U;
    frame[6] = (curr_step > 255U) ? 255U : static_cast<std::uint8_t>(curr_step);

    frame[7] = crc8(frame.data(), 7U);
    return frame;
}

bool CanTelemetryCodec::decode(const std::array<std::uint8_t, kFrameSize>& frame,
                               TelemetrySnapshot& out) noexcept {
    if (crc8(frame.data(), 7U) != frame[7]) {
        return false;
    }

    const std::uint8_t state_val = (frame[0] >> 4U) & 0x0FU;
    if (state_val > static_cast<std::uint8_t>(AmpState::FaultLockout)) {
        return false;
    }

    out.state = static_cast<AmpState>(state_val);
    out.fault_flags = frame[0] & 0x0FU;
    out.temp_cdeg = static_cast<std::int32_t>(static_cast<std::int8_t>(frame[1])) * 100;

    const std::uint16_t fwd_dec_w =
        static_cast<std::uint16_t>((static_cast<std::uint16_t>(frame[2]) << 8U) | frame[3]);
    out.fwd_power_mw = static_cast<std::uint32_t>(fwd_dec_w) * 100U;

    out.vswr_milli =
        static_cast<std::uint32_t>((static_cast<std::uint16_t>(frame[4]) << 8U) | frame[5]);
    out.drain_current_ma = static_cast<std::uint32_t>(frame[6]) * 200U;
    return true;
}

}  // namespace amp
