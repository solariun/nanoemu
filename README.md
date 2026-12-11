<p align="center">
  <picture>
    <source media="(prefers-color-scheme: dark)" srcset="logos/arduinoemu-logo-on-dark.svg">
    <img alt="arduinoEmu" src="logos/arduinoemu-logo-on-light.svg" width="440">
  </picture>
</p>

A **microcontroller emulator and debugger for the terminal**: Arduino Nano (ATmega328P), Arduino Mega 2560
(ATmega2560), ATtiny2313 / 2313A, **Arduino Zero / Genuino Zero (ATSAMD21G18A, ARM Cortex-M0+)** and **Arduino Due
(ATSAM3X8E, ARM Cortex-M3)**. It runs the firmware you build with the Arduino tools (`.hex`, `.elf` or `.bin`) and shows the
board, the source line being executed, the **variables in scope** (locals, arguments, statics, globals), the
registers, memory, peripherals and a serial console. At the bottom is an **oscilloscope / logic analyzer** with
triggers, cursors, measurements, and an FFT and waterfall of any channel, digital pins included.

Strict C++11, no third-party libraries. The interface is built with [Graphicx](https://github.com/solariun/Graphicx)
widgets (a git submodule). The emulated boards are a **library** you can use from your own program (see
[Use the boards from your program](#use-the-boards-from-your-program)).

![arduinoEmu running the demo sketch](docs/img/arduinoemu.png)

## Build

```bash
git clone --recursive https://github.com/solariun/arduinoEmu.git
cd arduinoemu
make            # fetches / updates the submodules first, then builds ./arduinoemu
make lib        # only the library: build/lib/libarduinoemu.a (needs no Graphicx)
make test       # the self-tests (ARM core, malformed files, emulator, scope maths, the UI offscreen, the library)
```

- Every `make` first runs `git submodule update --init --recursive`. Use `make UPDATE=0` to leave the submodules alone,
  for example offline or while you work inside `external/Graphicx`.
- `GRAPHICX=path` builds against another Graphicx checkout.
- Sanitizers: `make clean && CXXFLAGS="-O1 -g -fsanitize=address,undefined" make test`. Clean first, because a build
  that mixes instrumented and plain objects gives false reports.

macOS and Linux. Use a terminal of at least 110×34; 180×50 or larger looks best.

## Run

```bash
./arduinoemu examples/demo/demo.elf              # Nano: the demo sketch
./arduinoemu examples/mega/mega.elf              # Mega 2560: picked from the .elf by itself
./arduinoemu examples/attiny2313/tiny.elf        # ATtiny2313: also picked from the .elf
./arduinoemu examples/zero/zero.elf              # Arduino Zero (ARM): picked from the .elf
./arduinoemu examples/due/due.bin                # Arduino Due: a .bin takes its board from due.elf beside it
./arduinoemu --mcu mega firmware.hex             # a .hex with no .elf beside it: say which board
./arduinoemu --freq 20M firm.elf                 # a clock other than 16 MHz (the firmware's F_CPU)
./arduinoemu -b loop sketch.ino.elf              # stop when loop() is reached
./arduinoemu -b main.ino:42 -b 0x1a4 firm.elf    # breakpoints by file:line or byte address
./arduinoemu -w fade -w presses:u32 demo.elf     # watch variables from the start
./arduinoemu --serial firm.hex                   # no UI: real time, serial ↔ stdin/stdout, Ctrl-C stops
./arduinoemu -c --speed 0 -H 5 firm.hex          # the same as fast as possible, stop after 5 simulated s
./arduinoemu -H 2 -i "ping" firm.hex             # headless: 2 s simulated, serial → stdout (good for CI)
```

`./arduinoemu -h` lists every option.

## Boards

| Board | Chip | Select it with | Emulated |
|---|---|---|---|
| Arduino Nano (default) | ATmega328P | `--mcu nano` | 32 KB flash, 2 KB SRAM, 1 KB EEPROM; ports B C D; Timer0/1/2; USART0; ADC0..7; INT0/1, PCINT0..2; watchdog; SPI/TWI stubs |
| Arduino Mega 2560 | ATmega2560 | `--mcu mega`, an avr6 `.elf` | 256 KB flash (3-byte return addresses, `EIJMP`/`EICALL`, `ELPM` with `RAMPZ`), 8 KB SRAM, 4 KB EEPROM; ports A..L (D0..D53, A0..A15); Timer0..5; USART0; ADC0..15; INT0..7, PCINT0..2 |
| ATtiny2313 / 2313A | ATtiny2313 | `--mcu attiny2313`, an avr25 `.elf` | 2 KB flash, 128 B SRAM, 128 B EEPROM; ports A B D; Timer0/1; USART; INT0/1, PCINT (port B); watchdog |
| Arduino Zero / Genuino Zero | ATSAMD21G18A, Cortex-M0+, 48 MHz | `--mcu zero` (`genuino_zero`, `samd21`), an ARM `.elf` | 256 KB flash (sketch after the 8 KB bootloader), 32 KB SRAM; every ARMv6-M instruction; NVIC, SysTick; PORT A/B; `Serial` = SERCOM5, `Serial1` = SERCOM0 on D0/D1; TCC0..2 and TC3..5 PWM (732 Hz); 12-bit ADC read as 10-bit, 0..3.3 V; DAC; EIC interrupts |
| Arduino Due | ATSAM3X8E, Cortex-M3, 84 MHz | `--mcu due` (`sam3x8e`), an ARM `.elf` loaded at 0x80000 | 512 KB flash, 96 KB SRAM; ARMv7-M Thumb-2 (divide, bitfields, IT, LDREX/STREX); NVIC with BASEPRI/FAULTMASK, SysTick; PIO A..D; `Serial` = UART on D0/D1, `Serial1..3` = USART0/1/3; PWM controller (1 kHz) and TC PWM; 12-bit ADC, 0..3.3 V; DACC; PIO interrupts |

The **Board** menu switches the board while the program runs. It builds a new machine and reloads the firmware on it.
When the firmware was built for another board, a notice says which one.

![Arduino Mega 2560](docs/img/mega.png)

Not emulated on the Mega: USART1..3, the C channels of Timers 1, 3, 4 and 5 (D44 does not show PWM), and real SPI/TWI
devices. The ATtiny2313A runs on the ATtiny2313 model; its extra pin-change vectors (ports A and D) are not emulated.

### Arduino Zero and Arduino Due

![Arduino Zero stopped at a breakpoint](docs/img/zero.png)

![Arduino Due stopped at the same line](docs/img/due.png)

The same debugger as on the AVR boards: board picture, source line, breakpoints, Locals / Watches / Globals, memory
map, scope with FFT, disassembly (Thumb / Thumb-2) and the Cortex-M registers (r0..r15, xPSR, the active stack,
BASEPRI / FAULTMASK on the Due, PRIMASK in the flags line). Analog values are 0..3.3 V.

Not emulated on the ARM boards: `SerialUSB` (the native USB port; use `Serial`), SPI / I2C devices (the registers
take traffic, reads give 0xFF), DMA, RTC / RTT alarms, CAN, flash writes from the firmware, and cycle-exact timing
(each instruction costs its documented base cycles, with no flash wait states; millis, PWM and baud rates come from
the peripheral counters, so they are exact for the simulated clock). An instruction the core does not have stops the
run with `HardFault: undefined instruction at 0x…` instead of entering the firmware's HardFault loop. On the Due, a
pin that nothing drives keeps its last level, as a real floating pin does for a while.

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
plain GPIO. PA2 is the reset pin unless the RSTDISBL fuse is set; arduinoEmu treats it as GPIO.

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

arduinoEmu does not need a compiler: build with the Arduino tools.

- **Arduino IDE:** choose the board, then *Sketch → Export Compiled Binary*; load the `.elf` or `.hex` from `build/`.
- **arduino-cli:** `arduino-cli compile --fqbn arduino:avr:nano --output-dir out sketch/` (or
  `arduino:avr:mega:cpu=atmega2560`, `arduino:samd:arduino_zero_native`, `arduino:sam:arduino_due_x`), then
  `./arduinoemu out/sketch.ino.elf`. The Zero and Due cores are `arduino-cli core install arduino:samd arduino:sam`
  (about 215 MB with their ARM compiler).

Load the `.elf` when you can: it gives the source view, the Locals, the memory map and the variable names. A `.hex`
with its `.elf` beside it works too.

| Example | |
|---|---|
| `examples/demo` | Nano sketch: blink, PWM fade on every PWM pin, ADC, an INT0 button counter, an EEPROM boot counter, serial echo |
| `examples/mega` | Mega sketch: Timer3..5 PWM, ADC8+, INT4 on D2 and INT0 on D21, a running light on port A, tables past 64 KB read with `ELPM`, struct locals |
| `examples/attiny2313` | ATtiny2313 program in C: UART greeting and ticks, port patterns |
| `examples/blink` | blink plus serial output |
| `examples/zero`, `examples/due` | the same sketch for the Zero and the Due: serial println and echo, millis, analogRead, PWM on D9, blink, a D2 interrupt counter, a struct local |
| `examples/api` | a C++ program that runs several boards with the library (below) |
| `examples/asmtest` | a self-test in AVR assembly (prebuilt `.hex`) |

`make examples` rebuilds the sketches with arduino-cli. On Apple Silicon, `tools/build-avr-toolchain.sh` builds a
native avr-gcc (binutils 2.43, gcc 14.2, avr-libc 2.2.1) into `~/.local/avr`, which `make examples` then uses.

## Use the boards from your program

Every board is a `arduinoemu::Machine`. Your program asks for one, loads firmware into it, runs it for as long as it
likes, and reads or drives what a test bench would: serial bytes, pin levels and their history, analog inputs, memory.
There are no global variables, so any number of boards can run side by side (two boards wired by their serial ports,
say).

```mermaid
flowchart LR
  P["your program"] -->|"create_machine(BOARD_ZERO)"| M["Machine"]
  M -->|"load(.elf/.hex/.bin)"| M
  P -->|"run_until(cycles)"| M
  P -->|"rxq.push_back(byte), ext[pin] = 0/1, adcv[ch]"| M
  M -->|"txout, level(pin), pcount / measure(), peek(addr)"| P
```

```cpp
#include "arduinoemu/machine.h"

int main() {
    std::unique_ptr<arduinoemu::Machine> m = arduinoemu::create_machine(arduinoemu::BOARD_DUE);
    std::string err;
    int size;
    if (!m->load("examples/due/due.elf", err, size)) return 1;
    m->reset(true);
    m->rxq.push_back('x');                         // a byte arrives on Serial
    m->run_until((uint64_t)(0.5 * m->f_cpu));      // half a simulated second
    printf("%s", m->txout.c_str());                // what the sketch printed
    printf("D13 is %d, toggled %llu times\n", m->level(13), (unsigned long long)m->pcount[13]);
}
```

Build it with `make lib`, then `c++ -std=c++11 -Iinclude my.cpp build/lib/libarduinoemu.a`.
`examples/api/two_boards.cpp` runs a Nano, a Zero and a Due in one process (`make bin/api_example`).
`include/arduinoemu/machine.h` lists the whole interface; `include/arduinoemu/arm_cpu.h` is the Cortex-M core alone, for
a chip of your own (implement `arm::Bus`).

## Code layout

| File | |
|---|---|
| `arduinoemu.cpp` | `main`: options, picking the board, the run modes |
| `include/arduinoemu/`, `src/lib/` | **the library**: `machine.h` (the API), `avr.h` (Nano, Mega, ATtiny2313), `arm_cpu.h` (Cortex-M0+/M3), `arm_machine.h`, `samd21.cpp` (Zero), `sam3x.cpp` (Due), `debug_info.h` (ELF symbols, lines), `dwarf.h` (variables, call frames) |
| `src/scope.h` | sampling, FFT, triggers, measurements |
| `src/watch.h` | watched variables |
| `src/debugger.h` | the Graphicx interface and the real-time, headless and serial loops |
| `tests/test_arduinoemu.cpp`, `tests/test_thumb.cpp`, `tests/test_hostile.cpp` | the self-tests (the Thumb cases come from `tools/gen_thumb_tests.py`, the malformed files in `tests/hostile/` from `tools/gen_hostile.py`) |
| `tools/logo.cpp` | generates `logos/` (`make logos`) |

[spec.md](spec.md) describes the design and keeps the change log.

## Credits

- ATtiny2313 / 2313A support and `--freq`: **Alissa Fujimoto** (`feat/attiny2313`).

## License

MIT
