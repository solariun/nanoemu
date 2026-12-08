<p align="center">
  <picture>
    <source media="(prefers-color-scheme: dark)" srcset="logos/nanoemu-logo-on-dark.svg">
    <img alt="nanoemu" src="logos/nanoemu-logo-on-light.svg" width="440">
  </picture>
</p>

An **AVR emulator and debugger for the terminal**: Arduino Nano (ATmega328P), Arduino Mega 2560 (ATmega2560) and
ATtiny2313 / 2313A. It runs the firmware you build with the Arduino tools (`.hex`, `.elf` or `.bin`) and shows the
board, the source line being executed, the **variables in scope** (locals, arguments, statics, globals), the
registers, memory, peripherals and a serial console. At the bottom is an **oscilloscope / logic analyzer** with
triggers, cursors, measurements, and an FFT and waterfall of any channel, digital pins included.

Strict C++11, no third-party libraries. The interface is built with [Graphicx](https://github.com/solariun/Graphicx)
widgets (a git submodule).

![nanoemu running the demo sketch](docs/img/nanoemu.png)

## Build

```bash
git clone --recursive https://github.com/solariun/nanoemu.git
cd nanoemu
make            # fetches / updates the submodules first, then builds ./nanoemu
make test       # the self-test (emulator, scope maths, the UI offscreen)
```

- Every `make` first runs `git submodule update --init --recursive`. Use `make UPDATE=0` to leave the submodules alone,
  for example offline or while you work inside `external/Graphicx`.
- `GRAPHICX=path` builds against another Graphicx checkout.
- Sanitizers: `make clean && CXXFLAGS="-O1 -g -fsanitize=address,undefined" make test`. Clean first, because a build
  that mixes instrumented and plain objects gives false reports.

macOS and Linux. Use a terminal of at least 110×34; 180×50 or larger looks best.

## Run

```bash
./nanoemu examples/demo/demo.elf              # Nano: the demo sketch
./nanoemu examples/mega/mega.elf              # Mega 2560: picked from the .elf by itself
./nanoemu examples/attiny2313/tiny.elf        # ATtiny2313: also picked from the .elf
./nanoemu --mcu mega firmware.hex             # a .hex has no architecture: say which chip
./nanoemu --freq 20M firm.elf                 # a clock other than 16 MHz (the firmware's F_CPU)
./nanoemu -b loop sketch.ino.elf              # stop when loop() is reached
./nanoemu -b main.ino:42 -b 0x1a4 firm.elf    # breakpoints by file:line or byte address
./nanoemu -w fade -w presses:u32 demo.elf     # watch variables from the start
./nanoemu --serial firm.hex                   # no UI: real time, serial ↔ stdin/stdout, Ctrl-C stops
./nanoemu -c --speed 0 -H 5 firm.hex          # the same as fast as possible, stop after 5 simulated s
./nanoemu -H 2 -i "ping" firm.hex             # headless: 2 s simulated, serial → stdout (good for CI)
```

`./nanoemu -h` lists every option.

## Boards

| Board | Chip | Select it with | Emulated |
|---|---|---|---|
| Arduino Nano (default) | ATmega328P | `--mcu nano` | 32 KB flash, 2 KB SRAM, 1 KB EEPROM; ports B C D; Timer0/1/2; USART0; ADC0..7; INT0/1, PCINT0..2; watchdog; SPI/TWI stubs |
| Arduino Mega 2560 | ATmega2560 | `--mcu mega`, an avr6 `.elf` | 256 KB flash (3-byte return addresses, `EIJMP`/`EICALL`, `ELPM` with `RAMPZ`), 8 KB SRAM, 4 KB EEPROM; ports A..L (D0..D53, A0..A15); Timer0..5; USART0; ADC0..15; INT0..7, PCINT0..2 |
| ATtiny2313 / 2313A | ATtiny2313 | `--mcu attiny2313`, an avr25 `.elf` | 2 KB flash, 128 B SRAM, 128 B EEPROM; ports A B D; Timer0/1; USART; INT0/1, PCINT (port B); watchdog |

The **Board** menu switches the chip while the program runs. It builds a new machine and reloads the firmware on it.
When the firmware was built for another chip, a notice says which one.

![Arduino Mega 2560](docs/img/mega.png)

Not emulated on the Mega: USART1..3, the C channels of Timers 1, 3, 4 and 5 (D44 does not show PWM), and real SPI/TWI
devices. The ATtiny2313A runs on the ATtiny2313 model; its extra pin-change vectors (ports A and D) are not emulated.

### ATtiny2313 pinout

ATtiny2313 support and `--freq` were contributed by **Alissa Fujimoto** (branch `feat/attiny2313`).

The board becomes the 20-pin DIP. The PINS panel and the scope name the pins D0..D17:

```
                  ┌───────┬─┬───────┐
 PA2 (RESET) D17 ─┤ 1     └─┘    20 ├─ VCC
 PD0 (RXD)   D0  ─┤ 2            19 ├─ D14 PB7 (SCK)
 PD1 (TXD)   D1  ─┤ 3            18 ├─ D13 PB6 (MISO)
 PA1 (XTAL2) D16 ─┤ 4            17 ├─ D12 PB5 (MOSI)
 PA0 (XTAL1) D15 ─┤ 5   ATtiny   16 ├─ D11 PB4 (OC1B)
 PD2 (INT0)  D2  ─┤ 6    2313    15 ├─ D10 PB3 (OC1A)
 PD3 (INT1)  D3  ─┤ 7            14 ├─ D9  PB2 (OC0A)
 PD4 (T0)    D4  ─┤ 8            13 ├─ D8  PB1 (AIN1)
 PD5 (OC0B)  D5  ─┤ 9            12 ├─ D7  PB0 (AIN0)
 GND             ─┤ 10           11 ├─ D6  PD6 (ICP)
                  └─────────────────┘
```

Emulated: GPIO and pull-ups on every pin, the USART on PD0/PD1, INT0/INT1 on PD2/PD3, PWM on OC0A, OC0B, OC1A and
OC1B, and pin-change interrupts on PB0..PB7. RESET, XTAL, T0, ICP, AIN and USI are not emulated, so those pins are
plain GPIO. PA2 is the reset pin unless the RSTDISBL fuse is set; nanoemu treats it as GPIO.

![ATtiny2313 running examples/attiny2313](docs/img/attiny2313.png)

### The clock

The clock is 16 MHz unless `--freq` says otherwise (`--freq 20M`, `8M`, `16000000`). Pass the firmware's `F_CPU`:
a 20 MHz build run at 16 MHz has its delays, timers and baud rate 20 % slow (9600 baud shows as 7692).

## The screen

- **Left:** CPU state (PC, SP, SREG, cycles, time, rate), the 32 registers and X/Y/Z, and the disassembly from the PC.
- **Centre:**
  - the board picture, with live pin levels, PWM duty and ADC voltages;
  - the **SOURCE** panel with the line of your code being run;
  - **VARIABLES**, with three tabs: Locals, Watches and Globals;
  - the **SERIAL** console with an input line.
- **Right:** the pins table, memory (an SRAM map, ROM and EEPROM use) and the peripherals (timers, UART, ADC,
  watchdog, interrupts).
- **Bottom:** the scope.

### Variables: Locals, Watches, Globals

![The Locals view stopped in loop() on the Mega](docs/img/locals.png)

**Locals** works like the variables view of a desktop debugger. It reads the `.elf`'s DWARF information and shows
what is in scope at the PC:

- **One group per function.** It starts with the innermost function. Functions the compiler inlined have their own
  group, marked with the line they were inlined at. Lexical blocks are merged into their function.
- **Arguments, then locals.** Each shows its value, type and where it lives (`@r24` for a register, `@21F6` for a stack
  or SRAM address). A variable that is not live at the PC shows why, for example `<optimized out>` or `<not live here>`.
- **The statics of those functions, then the sketch's globals.** The Arduino core's globals are in a separate group,
  closed by default.
- **Structs, classes, unions and arrays expand** (→ or a click on ▸) to their members and elements. Pointers show the
  address and the value they point to (a `char*` shows its string). Enums show their names; bit fields work.
- **Changed values** are highlighted for a second.
- **Enter** on a global or static adds it to the watches.

It understands DWARF 2 to 5, including the mix avr-gcc emits with `-flto`: location lists, frame bases, register
pairs and pieces. Locals need an `.elf` built with `-g`, which is what the Arduino tools build.

**Watches** are variables you choose (`w`, or `-w` on the command line): `name[:type]` or `0xADDR[:type|bytes]`, with
types u8 i8 u16 i16 u32 i32 float hex str. A short name such as `fade` finds `loop()::fade`. Every write to a watched
variable is logged, so a numeric watch can be a scope channel with its FFT, statistics and triggers (Enter toggles
that). `e` edits the value in RAM, `y` changes the type, Delete removes it.

**Globals** lists every SRAM symbol in the `.elf` with its value; Enter watches one.

### The scope

![The scope expanded, with the FFT and waterfall of a PWM pin](docs/img/scope.png)

The lanes are the active pins (outputs, PWM, UART, pins that changed), the ADC inputs being converted, and the watched
variables you put on the scope. `g` shows every channel. Select a channel with ↑↓ or a click; the panel on the right
then shows:

- **Measurements:** level, frequency, period, duty, crest (high time) with its spread, low time, edges and the last
  edge. A PWM pin also shows its timer, mode, prescaler and OCR/TOP, and the frequency those settings should give. An
  analog channel or variable shows min/max/mean/RMS/peak-to-peak; TX/RX show the baud rate and byte counts.
- **FFT** of the visible window, digital channels included: Hann window, dB, with the peak frequency.
- **Waterfall:** the FFT over time.

Controls (the buttons above the lanes do the same):

| Key | |
|---|---|
| `x` | expand the scope to the whole screen and back |
| `[` `]` | time/div, 1 µs to 2 s |
| `t` | trigger edge: off, rising, falling, both. It acts on the selected channel; for an analog channel or variable it is a level crossing |
| `m` | trigger mode: auto, normal, single |
| `o` | arm a single capture |
| `p` | trigger position: 10, 50 or 90 % |
| `h` | stop / run the display |
| `u` | cursors A and B (← → move A, Shift+← → move B); the panel shows Δt and 1/Δt |
| `z` | FFT and waterfall on/off |
| PgUp PgDn | pan back through history; Home returns to live |
| wheel | time/div |

## Keys

`?` or F1 shows them all, and every action is also in the menus.

| Key | Action |
|---|---|
| Space | run / pause |
| `s` / `n` | tap: one instruction. Hold: run slowly (0.0001× by default, `--hold-speed`) until released; a breakpoint still stops it |
| `r` | restart (hard reset; flash and EEPROM kept) |
| `b` | toggle a breakpoint: `function`, `file:line`, `line` or `0xADDR`; empty clears all |
| `+` / `-` | simulation speed, from 0.001× to 10× or max |
| `l` / F5 | reload the firmware from disk; `f` opens another |
| `v` / `a` | source panel on/off / also show Arduino's own code |
| `i` / `c` | type to the serial port / clear the console |
| `w` `e` `y` Delete | watch, edit, retype, remove a variable |
| ↑ ↓ ← → Enter | PINS: select a pin, drive it LOW/HIGH or change an ADC voltage, cycle float/HIGH/LOW |
| `q` | quit |

The serial port is also a pseudo-terminal; its path, such as `/dev/ttys004`, is in the SERIAL title, so
`screen /dev/ttys004 115200` works.

## Memory

The MEMORY panel shows a block map of the SRAM, coloured by `.data`, `.bss`, heap, stack, the stack's peak, or free.
Under it are totals, stack and heap sizes, ROM use against the space a sketch may use (the bootloader is reserved),
and EEPROM use. The regions come from the `.elf`; with only a `.hex`, the map shows the bytes written so far.

On the ATmega328P, `--ram 8K` and `--flash 64K` (or `128K`) give it more memory for tests.

## Getting firmware

nanoemu does not need a compiler: build with the Arduino tools.

- **Arduino IDE:** choose the board, then *Sketch → Export Compiled Binary*; load the `.elf` or `.hex` from `build/`.
- **arduino-cli:** `arduino-cli compile --fqbn arduino:avr:nano --output-dir out sketch/` (or
  `arduino:avr:mega:cpu=atmega2560`), then `./nanoemu out/sketch.ino.elf`.

Load the `.elf` when you can: it gives the source view, the Locals, the memory map and the variable names. A `.hex`
with its `.elf` beside it works too.

| Example | |
|---|---|
| `examples/demo` | Nano sketch: blink, PWM fade on every PWM pin, ADC, an INT0 button counter, an EEPROM boot counter, serial echo |
| `examples/mega` | Mega sketch: Timer3..5 PWM, ADC8+, INT4 on D2 and INT0 on D21, a running light on port A, tables past 64 KB read with `ELPM`, struct locals |
| `examples/attiny2313` | ATtiny2313 program in C: UART greeting and ticks, port patterns |
| `examples/blink` | blink plus serial output |
| `examples/asmtest` | a self-test in AVR assembly (prebuilt `.hex`) |

`make examples` rebuilds the sketches with arduino-cli. On Apple Silicon, `tools/build-avr-toolchain.sh` builds a
native avr-gcc (binutils 2.43, gcc 14.2, avr-libc 2.2.1) into `~/.local/avr`, which `make examples` then uses.

## Code layout

| File | |
|---|---|
| `nanoemu.cpp` | `main`: options, picking the chip, the run modes |
| `src/emu.h` | the chips (`McuConfig`: Nano, Mega, ATtiny2313), `class Nano` (CPU, I/O, timers, USART, ADC, EEPROM, interrupts), the ELF loader, symbols and line tables, the disassembler |
| `src/dwarf.h` | DWARF variables: types, globals, function scopes, location expressions |
| `src/scope.h` | sampling, FFT, triggers, measurements |
| `src/watch.h` | watched variables |
| `src/debugger.h` | the Graphicx interface and the real-time, headless and serial loops |
| `tests/test_nanoemu.cpp` | the self-test |
| `tools/logo.cpp` | generates `logos/` (`make logos`) |

[spec.md](spec.md) describes the design and keeps the change log.

## Credits

- ATtiny2313 / 2313A support and `--freq`: **Alissa Fujimoto** (`feat/attiny2313`).

## License

MIT
