# nanoemu — Specification (SDD)

**What it is.** nanoemu is an AVR emulator and debugger for the terminal. It runs unmodified Arduino / avr-gcc
firmware (`.elf`, `.hex`, `.bin`) for the Arduino Nano (ATmega328P), the Arduino Mega 2560 (ATmega2560) and the
ATtiny2313 / 2313A, and shows the board, the source line being run, the variables in scope, the CPU, memory,
peripherals, a serial console and an oscilloscope / logic analyzer with FFT and waterfall.

**Status (2026-12-08).** The interface is built on Graphicx (submodule `external/Graphicx`). Three chips. A DWARF
variable viewer (Locals / Watches / Globals). **Verified:** `make test` runs 104 checks with 0 failures, also under
AddressSanitizer and UndefinedBehaviorSanitizer after a clean build. The three example firmwares run at real time or
faster in a normal build. The screens in `docs/img/` were captured from a real terminal with `gfx-snap`. **Not
verified:** a Linux build of this version; real hardware comparisons beyond the examples.

This file is normative: a change of behaviour, options, file layout or tests is written here first.

**Repository:** github.com/solariun/nanoemu. **Author:** Gustavo Campos. **Contributors:** Alissa Fujimoto
(ATtiny2313 support, `--freq`). **License:** MIT.

### Changelog

| Date | Change |
|---|---|
| 2026-12-08 | **CI fix.** `make CXXFLAGS=...` replaced the whole variable, so the Graphicx include path was lost and CI failed on `graphicx/actions.h`. The required flags (`-std=c++11`, `-MMD -MP`, the Graphicx includes) now live in `NANO_FLAGS`, which is always added; `CXXFLAGS` only carries optimisation and warnings. The CI checks out submodules, no longer installs ncurses, and also runs `make test` and the Mega and ATtiny2313 examples. |
| 2026-12-08 | **Graphicx interface, scope, variable viewer, Mega 2560, ATtiny2313, logos.** The ncurses UI was replaced by Graphicx widgets (D2). **Scope:** a LogicView with labelled lanes. It has a toggle to expand to the whole screen (`x`), triggers (edge/level, auto/normal/single, position), cursors A/B, history panning and per-channel measurements. **FFT and waterfall** of the selected channel, digital pins included (§4). **Variables:** a Locals tab with function/inline scopes, arguments, locals, statics, user and core globals, expandable structs/arrays, change highlighting and DWARF 2–5 location lists (`src/dwarf.h`, §5). It sits alongside Watches and Globals. **Arduino Mega 2560:** 22-bit PC, EIND/RAMPZ, ELPM/EIJMP/EICALL, ports A..L, Timers 3–5, ADC0..15, INT0..7, PCINT0..2, and its board picture. **Board menu** and `--mcu` to choose the chip; auto-detection from the `.elf` `e_flags`. **ATtiny2313 / 2313A support and `--freq`, contributed by Alissa Fujimoto** (branch `feat/attiny2313`; merged by hand into the McuConfig tables, together with the 20-DIP picture and duty on any toggling pin). **Logos** in `logos/` from `tools/logo.cpp` (`make logos`). **README** rewritten with screenshots. **Makefile:** `git submodule update --init --recursive` before every build; `UPDATE=0` skips it. Tests: `tests/test_nanoemu.cpp`, 104 checks. |

## 1. Goals and constraints

- **D1.** Strict C++11 (`-std=c++11 -Wall -Wextra -pedantic`), no third-party libraries. Graphicx is the user's own
  library, used as a submodule.
- **D2.** Every screen element is a Graphicx widget. A missing feature is added to Graphicx itself, with tests and
  REFERENCE.md, never patched locally.
- **D3.** Firmware is run unmodified; anything the emulator does not model is a documented limit (README "Boards").
- **D4.** Headless (`-H`), serial-only (`--serial`) and UI modes share one emulator core; the self-test drives the UI
  offscreen through Graphicx's TestScreen.
- **D5.** Clean under AddressSanitizer and UndefinedBehaviorSanitizer (a clean build; the flags come from
  `CXXFLAGS`).

## 2. Layout

| File | Role |
|---|---|
| `nanoemu.cpp` | `main`: options, chip choice (`--mcu`, `.elf` e_flags, default Nano), `--freq`, run modes |
| `src/emu.h` | `McuConfig` tables per chip, `set_mcu`, `class Nano` (CPU, I/O, timers, USART, ADC, EEPROM, interrupts), loaders, symbols, line tables, disassembler |
| `src/dwarf.h` | `dwarf::Info`: DWARF types, globals/statics, scopes, location expressions, value formatting |
| `src/scope.h` | pin and variable logs, sampling, FFT, triggers, measurements |
| `src/watch.h` | watched variables and their write logs |
| `src/debugger.h` | the Graphicx UI, menus, board pictures, the loops |
| `tests/test_nanoemu.cpp` | the self-test |
| `tools/logo.cpp`, `logos/` | the logo generator and its output |
| `examples/` | demo, blink, asmtest (Nano), mega, attiny2313 |

## 3. Chips

A global `const McuConfig* mcu` selects the chip; `set_mcu()` also sets the memory sizes and the scope log length.
All chip differences are table driven: pins (`pin_map`, `pin_names`), ports, UART registers, ADC pins, timers, vector
names and count, and the PC width (`pc22`). Chip-specific I/O lives in `io_write_2560()` / `irq_pending_2560()` and
the ATtiny2313 branches.

| Chip | Flash | SRAM | EEPROM | Vectors | Pins |
|---|---|---|---|---|---|
| ATmega328P | 32 KB | 2 KB | 1 KB | 26 | 20 (D0..D13, A0..A5), plus A6, A7 analog only |
| ATmega2560 | 256 KB | 8 KB | 4 KB | 57 | 70 (D0..D53, A0..A15) |
| ATtiny2313 | 2 KB | 128 B | 128 B | 19 | 18 (D0..D17) |

The Board menu calls `switch_board()`: it selects the chip, builds a new machine, resets the logs and reloads the
firmware. Firmware built for another chip loads with a warning.

## 4. Scope

Channels are the active pins, ADC inputs being converted, and scope-enabled watches. The selected channel has
measurements, a Hann-windowed FFT of the visible window in dB and a waterfall of successive FFTs. For a digital
channel, the FFT input is its 0/1 level. `x` expands the scope to the whole screen and back.

## 5. Variables

`dwarf::Info::load()` reads `.debug_info`, `.debug_abbrev`, `.debug_str`, `.debug_line_str`, `.debug_loc`,
`.debug_loclists`, `.debug_ranges` and `.debug_rnglists`. `scope_at(pc)` gives the innermost-first chain of
functions, inlined subroutines and blocks. `locate()` evaluates the location expression: registers (AVR DWARF
register 32 is SP), `fbreg`, pieces and `stack_value`. `entry_value` is reported as optimized out. Data addresses are
0x800000 + n.

The Locals tree has one group per function or inlined scope, with blocks merged into it. Parameters come first, then
locals, then statics of the chain, the sketch's globals, and the core/library globals (closed). Values that changed
are highlighted for one second. A global's group is decided by whether its name appears in the user's source files.

## 6. Build

`make` runs `git submodule sync --recursive` and `git submodule update --init --recursive` first, unless
`UPDATE=0`. `GRAPHICX=path` uses another Graphicx checkout. Targets: `nanoemu` (default), `test`, `examples`,
`logos`, `clean`.

## 7. Tests

`make test` builds and runs `bin/test_nanoemu`. It checks:

- the CPU and peripherals on the examples;
- the scope maths (frequency, duty, FFT peak);
- chip detection;
- ATtiny2313 output, baud rate and `--freq`;
- on the Mega: far tables via ELPM, Timers 3–5 PWM, ADC8, INT0/INT4 and the running light;
- the UI offscreen: board pictures, the Globals and Locals tabs (including struct expansion and statics after a board
  switch).

The run must report 0 failures; under ASan/UBSan, no sanitizer report.
