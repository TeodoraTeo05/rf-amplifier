#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

namespace amp {

enum class ScpiCommandType : std::uint8_t {
    Invalid = 0,
    IdnQuery,
    OutpOn,
    OutpOff,
    OutpQuery,
    PowerSet,
    PowerQuery,
    MeasFwdQuery,
    MeasRevQuery,
    MeasVswrQuery,
    MeasTempQuery,
    MeasCurrQuery,
    SystStatQuery,
    SystErrQuery,
    SystFaultClear
};

struct ScpiCommand {
    ScpiCommandType type{ScpiCommandType::Invalid};
    std::uint16_t arg_u16{0};
};

/// Deterministic zero-allocation SCPI line parser for UART/Ethernet control.
class ScpiParser {
public:
    static constexpr std::size_t kMaxLineLen = 64U;

    /// Feeds one byte from UART; returns true when a complete '\n' or '\r' line is parsed.
    bool feed_byte(std::uint8_t byte, ScpiCommand& out_cmd) noexcept;

    /// Parses a null-terminated command string directly.
    static ScpiCommand parse_line(const char* line, std::size_t len) noexcept;

    void reset() noexcept;

private:
    std::array<char, kMaxLineLen> buf_{};
    std::size_t len_{0};
    bool overflow_{false};
};

}  // namespace amp
