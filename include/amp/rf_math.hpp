#pragma once

#include <cstdint>

namespace amp::rf_math {

/// Deterministic integer square root for fixed-point RF calculations.
inline std::uint32_t isqrt_u64(std::uint64_t value) noexcept {
    if (value == 0ULL) {
        return 0U;
    }
    std::uint64_t x = value;
    std::uint64_t y = (x + 1ULL) >> 1U;
    while (y < x) {
        x = y;
        y = (x + value / x) >> 1U;
    }
    return static_cast<std::uint32_t>(x);
}

/// Computes VSWR in milli-units (e.g., 1500 = 1.500:1) using Q16 fixed-point math.
/// Avoids floating-point in deterministic real-time protection paths.
inline std::uint32_t compute_vswr_milli(std::uint32_t fwd_mw,
                                        std::uint32_t rev_mw) noexcept {
    constexpr std::uint32_t kMaxVswrMilli = 99999U;
    constexpr std::uint32_t kMinFwdThresholdMw = 100U;

    if (fwd_mw < kMinFwdThresholdMw) {
        return 1000U;  // Below directional coupler noise floor: nominal 1.000:1
    }
    if (rev_mw >= fwd_mw) {
        return kMaxVswrMilli;  // Open/short load fault
    }

    // gamma_q16 = floor(sqrt((rev_mw << 32) / fwd_mw))
    const std::uint64_t ratio_q32 =
        (static_cast<std::uint64_t>(rev_mw) << 32U) / fwd_mw;
    const std::uint32_t gamma_q16 = isqrt_u64(ratio_q32);
    constexpr std::uint32_t kOneQ16 = 1U << 16U;

    if (gamma_q16 >= kOneQ16) {
        return kMaxVswrMilli;
    }

    const std::uint64_t num = static_cast<std::uint64_t>(kOneQ16 + gamma_q16) * 1000ULL;
    const std::uint32_t den = kOneQ16 - gamma_q16;
    const std::uint64_t vswr = num / den;
    return (vswr > kMaxVswrMilli) ? kMaxVswrMilli : static_cast<std::uint32_t>(vswr);
}

/// Linearly scales a 12-bit ADC count [0..4095] to full-scale physical units.
inline std::uint32_t scale_adc12(std::uint16_t raw_counts,
                                 std::uint32_t full_scale_units) noexcept {
    constexpr std::uint32_t kAdcMax = 4095U;
    const std::uint32_t clamped = (raw_counts > kAdcMax) ? kAdcMax : raw_counts;
    return static_cast<std::uint32_t>(
        (static_cast<std::uint64_t>(clamped) * full_scale_units) / kAdcMax);
}

}  // namespace amp::rf_math
