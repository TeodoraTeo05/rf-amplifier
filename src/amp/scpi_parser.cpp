#include "amp/scpi_parser.hpp"

namespace amp {

namespace {

char to_upper_ascii(char c) noexcept {
    if (c >= 'a' && c <= 'z') {
        return static_cast<char>(c - ('a' - 'A'));
    }
    return c;
}

bool equals_ci(const char* a, std::size_t len_a, const char* b) noexcept {
    std::size_t i = 0U;
    while (i < len_a && b[i] != '\0') {
        if (to_upper_ascii(a[i]) != to_upper_ascii(b[i])) {
            return false;
        }
        ++i;
    }
    return (i == len_a) && (b[i] == '\0');
}

bool starts_with_ci(const char* a, std::size_t len_a, const char* prefix) noexcept {
    std::size_t i = 0U;
    while (prefix[i] != '\0') {
        if (i >= len_a || to_upper_ascii(a[i]) != to_upper_ascii(prefix[i])) {
            return false;
        }
        ++i;
    }
    return true;
}

bool parse_u16(const char* s, std::size_t len, std::uint16_t& out) noexcept {
    if (len == 0U) {
        return false;
    }
    std::uint32_t acc = 0U;
    for (std::size_t i = 0U; i < len; ++i) {
        if (s[i] < '0' || s[i] > '9') {
            return false;
        }
        acc = (acc * 10U) + static_cast<std::uint32_t>(s[i] - '0');
        if (acc > 65535U) {
            return false;
        }
    }
    out = static_cast<std::uint16_t>(acc);
    return true;
}

}  // namespace

void ScpiParser::reset() noexcept {
    len_ = 0U;
    overflow_ = false;
}

bool ScpiParser::feed_byte(std::uint8_t byte, ScpiCommand& out_cmd) noexcept {
    const char ch = static_cast<char>(byte);
    if (ch == '\n' || ch == '\r') {
        if (len_ == 0U && !overflow_) {
            return false;
        }
        if (overflow_) {
            reset();
            out_cmd = ScpiCommand{ScpiCommandType::Invalid, 0U};
            return true;
        }
        out_cmd = parse_line(buf_.data(), len_);
        reset();
        return true;
    }

    if (len_ < kMaxLineLen) {
        buf_[len_++] = ch;
    } else {
        overflow_ = true;
    }
    return false;
}

ScpiCommand ScpiParser::parse_line(const char* line, std::size_t len) noexcept {
    while (len > 0U && (line[0] == ' ' || line[0] == '\t')) {
        ++line;
        --len;
    }
    while (len > 0U && (line[len - 1U] == ' ' || line[len - 1U] == '\t')) {
        --len;
    }

    if (equals_ci(line, len, "*IDN?")) return {ScpiCommandType::IdnQuery, 0U};
    if (equals_ci(line, len, "OUTP ON") || equals_ci(line, len, "OUTP 1")) {
        return {ScpiCommandType::OutpOn, 0U};
    }
    if (equals_ci(line, len, "OUTP OFF") || equals_ci(line, len, "OUTP 0")) {
        return {ScpiCommandType::OutpOff, 0U};
    }
    if (equals_ci(line, len, "OUTP?")) return {ScpiCommandType::OutpQuery, 0U};
    if (equals_ci(line, len, "POW:SET?")) return {ScpiCommandType::PowerQuery, 0U};
    if (equals_ci(line, len, "MEAS:POW:FWD?")) return {ScpiCommandType::MeasFwdQuery, 0U};
    if (equals_ci(line, len, "MEAS:POW:REV?")) return {ScpiCommandType::MeasRevQuery, 0U};
    if (equals_ci(line, len, "MEAS:VSWR?")) return {ScpiCommandType::MeasVswrQuery, 0U};
    if (equals_ci(line, len, "MEAS:TEMP?")) return {ScpiCommandType::MeasTempQuery, 0U};
    if (equals_ci(line, len, "MEAS:CURR?")) return {ScpiCommandType::MeasCurrQuery, 0U};
    if (equals_ci(line, len, "SYST:STAT?")) return {ScpiCommandType::SystStatQuery, 0U};
    if (equals_ci(line, len, "SYST:ERR?")) return {ScpiCommandType::SystErrQuery, 0U};
    if (equals_ci(line, len, "SYST:FAULT:CLEAR")) return {ScpiCommandType::SystFaultClear, 0U};

    constexpr const char* kPowPrefix = "POW:SET ";
    constexpr std::size_t kPowPrefixLen = 8U;
    if (starts_with_ci(line, len, kPowPrefix)) {
        std::uint16_t watts = 0U;
        if (parse_u16(line + kPowPrefixLen, len - kPowPrefixLen, watts)) {
            return {ScpiCommandType::PowerSet, watts};
        }
    }

    return {ScpiCommandType::Invalid, 0U};
}

}  // namespace amp
