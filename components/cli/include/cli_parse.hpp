#pragma once
// Strict argument parsing for the console. NO ESP-IDF includes (host-testable).
//
// These replace std::stoi / std::stof: ESP-IDF builds with C++ exceptions off, so a
// throw from those on a typo would abort() the board instead of printing an error.

#include <cerrno>
#include <cmath>
#include <cstdio>
#include <cstdlib>

#include "protocol.hpp"

namespace cli::parse {

// Whole string must be a decimal integer within [lo, hi].
inline bool to_int(const char *s, long lo, long hi, int &out)
{
    if (s == nullptr || *s == '\0') return false;
    char *end = nullptr;
    errno = 0;
    const long v = std::strtol(s, &end, 10);
    if (errno != 0 || end == s || *end != '\0' || v < lo || v > hi) return false;
    out = static_cast<int>(v);
    return true;
}

// Whole string must be a finite float. NaN/inf are refused: the command wrapper uses NaN
// to mean "argument missing".
inline bool to_float(const char *s, float &out)
{
    if (s == nullptr || *s == '\0') return false;
    char *end = nullptr;
    errno = 0;
    const float v = std::strtof(s, &end);
    if (errno != 0 || end == s || *end != '\0' || !std::isfinite(v)) return false;
    out = v;
    return true;
}

// A motor name: "m1".."m4" (any case) or just "1".."4". out is 1..4.
inline bool to_motor(const char *s, int &out)
{
    if (s == nullptr) return false;
    if ((s[0] == 'm' || s[0] == 'M') && s[1] != '\0') ++s;
    int v = 0;
    if (!to_int(s, 1, 4, v)) return false;
    out = v;
    return true;
}

// "AA:BB:CC:DD:EE:FF" (case-insensitive, exactly six fields of at most 0xFF, nothing after).
inline bool to_mac(const char *s, cmd::Mac &out)
{
    if (s == nullptr) return false;
    unsigned b[6];
    char tail;
    const int n = std::sscanf(s, "%x:%x:%x:%x:%x:%x%c", &b[0], &b[1], &b[2], &b[3], &b[4], &b[5], &tail);
    if (n != 6) return false;                       // too few fields, or junk after the sixth
    for (unsigned v : b) if (v > 0xFF) return false;
    for (int i = 0; i < 6; i++) out[i] = static_cast<uint8_t>(b[i]);
    return true;
}

}  // namespace cli::parse
