// arduinoEmu - what the front end (debugger, scope, watches, the program and its tests) shares beyond the library:
// the POSIX headers for the terminal and the pseudo-terminal, a monotonic clock, and the library's text helpers.
// Header-only, included by one translation unit per program.
#ifndef ARDUINOEMU_UI_UTIL_H
#define ARDUINOEMU_UI_UTIL_H

#define _XOPEN_SOURCE_EXTENDED 1
#define _DARWIN_C_SOURCE 1
#define _DEFAULT_SOURCE 1

#include <cctype>
#include <cerrno>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <algorithm>
#include <deque>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include <fcntl.h>
#include <termios.h>
#include <time.h>
#include <poll.h>
#include <signal.h>
#include <unistd.h>
#ifdef __APPLE__
#include <util.h>
#else
#include <pty.h>
#endif

#include "arduinoemu/util.h"

using arduinoemu::detail::strf;
using arduinoemu::detail::fmt_time;

static inline double mono() {
    timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return ts.tv_sec + ts.tv_nsec * 1e-9;
}

#endif
