// arduinoEmu - small helpers the library's headers share.
// SPDX-License-Identifier: MIT
#ifndef ARDUINOEMU_UTIL_H
#define ARDUINOEMU_UTIL_H

#include <cmath>
#include <cstdarg>
#include <cstdint>
#include <cstdio>
#include <string>

namespace arduinoemu {

static const uint32_t ELF_MACHINE_ARM = 40;
static const uint32_t ELF_SHT_NOBITS = 8;
static const uint32_t AVR_DATA_BASE = 0x800000, AVR_DATA_SPAN = 0x10000;   // avr-gcc ELF files: SRAM byte n is 0x800000 + n

namespace detail {

inline std::string strf(const char *f, ...) __attribute__((format(printf, 1, 2)));
inline std::string strf(const char *f, ...) {
    char b[1024];
    va_list ap;
    va_start(ap, f);
    vsnprintf(b, sizeof b, f, ap);
    va_end(ap);
    return b;
}

// a duration with its unit: "1.5s", "250ms", "8.68us"
inline std::string fmt_time(double s) {
    double a = std::fabs(s);
    if (a >= 0.9995) return strf("%.3gs", s); // (0.9995 ms rounds to "1ms", not "1e+03us")
    if (a >= 0.9995e-3) return strf("%.3gms", s * 1e3);
    return strf("%.3gus", s * 1e6);
}

} // namespace detail
} // namespace arduinoemu

#endif
