// arduinoEmu - Arduino Nano (ATmega328P), Arduino Mega (ATmega2560), ATtiny2313, Arduino Zero (ATSAMD21G18A) and
// Arduino Due (ATSAM3X8E) emulator with a terminal debugger.
// ATtiny2313 support and --freq: contributed by Alissa Fujimoto (feat/attiny2313).
//
// C++11, no third-party libraries; the user interface is built with Graphicx (external/Graphicx).
//   make            (see the Makefile; GRAPHICX=path to use another Graphicx checkout)
//
// Loads .bin (raw flash image), .hex (Intel HEX) or .elf firmware.
// The machines are the library's (include/arduinoemu, build/lib/libarduinoemu.a): AVR (AVRe+, timers, USART, ADC,
// GPIO, interrupts, EEPROM, watchdog, sleep) and ARM Cortex-M0+ / M3 (Thumb-2, NVIC, SysTick, the SAMD21's
// PORT / SERCOM / TCC / TC / ADC / DAC / EIC and the SAM3X's PIO / UART / USART / TC / PWM / ADC / DACC).
// UI: CPU/registers/disassembly (left),
// board, source, variables and serial console + PTY (center), pins, memory and
// peripherals (right), and an oscilloscope / logic analyzer with FFT and
// waterfall (bottom, or the whole screen).
//
// Files: src/ui_util.h (POSIX, clock), src/scope.h (sampling, FFT, triggers), src/watch.h (watched variables),
// src/debugger.h (the UI and the loops); the machines and the debug information come from the library.

#include "src/ui_util.h"
#include "src/scope.h"
#include "src/watch.h"
#include "src/debugger.h"

static void usage(const char *p) {
    fprintf(stderr,
            "usage: %s [options] firmware.{bin,hex,elf}\n"
            "  --mcu TYPE   nano / atmega328p (default), mega / atmega2560, attiny2313 (also for the attiny2313a),\n"
            "               zero / genuino_zero / samd21 / atsamd21g18a (Arduino Zero, 48 MHz Cortex-M0+),\n"
            "               due / sam3x8e / atsam3x8e (Arduino Due, 84 MHz Cortex-M3);\n"
            "               an .elf selects its board by itself (avr5 Nano, avr6 Mega, avr25 ATtiny2313, ARM by its\n"
            "               load address: Due at 0x80000, else Zero), and so does the .elf next to a .hex or .bin;\n"
            "               otherwise the Nano. The Board menu in the TUI switches at run time.\n"
            "               A Zero .bin is placed after its 8K bootloader\n"
            "  --freq HZ    (AVR boards) CPU clock, e.g. 20M, 8M or 16000000 (default 16M)\n"
            "  -c, --serial run without the TUI, in real time: serial TX to stdout, stdin to serial RX;\n"
            "               stops on Ctrl-C, a breakpoint, or after -H SECONDS\n"
            "  --speed X    with --serial: speed factor (1 = real time, 0 = as fast as possible)\n"
            "  --hold-speed X  speed while 's' is held down in the TUI (default 0.0001; 0 = the current speed)\n"
            "  -H SECONDS   headless: run SECONDS of simulated time as fast as possible, serial to stdout\n"
            "  -i TEXT      (headless/serial) bytes to send to the serial RX line at start\n"
            "  -b WHERE     breakpoint: function | file:line | 0xADDR (repeatable)\n"
            "  -w WATCH     watch a variable: name[:type] or 0xADDR[:type|bytes] (repeatable; TUI)\n"
            "  -S DIR       extra directory to search for source files (repeatable)\n"
            "  -p           start paused\n"
            "  --ram BYTES  (ATmega328P) test with more SRAM than the 328P's 2K (e.g. 4096, 8K; multiple of 256, max 65280)\n"
            "  --flash SIZE test with more flash than 32K: 64K or 128K\n",
            p);
}

static const double MIN_FREQ = 1e3, MAX_FREQ = 1e8;
static const long MIN_RAM = 2048, MAX_RAM = 0xFF00, RAM_STEP = 256;

// size in bytes: 4096, 8K, 64k
static long parse_size(const char *t) {
    char *e = 0;
    long v = strtol(t, &e, 10);
    if (e && (*e == 'k' || *e == 'K')) v *= 1024;
    return v;
}

// "20M", "20MHz", "8000k", "16000000" -> Hz
static double parse_freq(const char *t) {
    char *e = 0;
    double v = strtod(t, &e);
    if (e && (*e == 'm' || *e == 'M')) v *= 1e6;
    else if (e && (*e == 'k' || *e == 'K')) v *= 1e3;
    return v;
}

int main(int argc, char **argv) {
    double hsecs = -1;
    std::string inject, file;
    std::vector<std::string> bps, dirs, watch_specs;
    bool start_paused = false, serial_only = false;
    double speed = 1, hold_speed = 0.0001;
    int board = -1;
    double freq = 0;
    long ram = 0, flash = 0;
    for (int i = 1; i < argc; i++) {
        std::string a = argv[i];
        if (a == "-H" && i + 1 < argc) hsecs = atof(argv[++i]);
        else if (a == "-i" && i + 1 < argc) inject = argv[++i];
        else if (a == "-b" && i + 1 < argc) bps.push_back(argv[++i]);
        else if (a == "-w" && i + 1 < argc) watch_specs.push_back(argv[++i]);
        else if (a == "-S" && i + 1 < argc) dirs.push_back(argv[++i]);
        else if (a == "-p") start_paused = true;
        else if (a == "-c" || a == "--serial") serial_only = true;
        else if (a == "--speed" && i + 1 < argc) speed = atof(argv[++i]);
        else if (a == "--hold-speed" && i + 1 < argc) hold_speed = atof(argv[++i]);
        else if (a == "--mcu" && i + 1 < argc) {
            board = arduinoemu::find_board(argv[++i]);
            if (board < 0) {
                fprintf(stderr, "--mcu: atmega328p (nano), atmega2560 (mega), attiny2313 / attiny2313a, zero (atsamd21g18a) or due (atsam3x8e)\n");
                return 1;
            }
        } else if (a == "--freq" && i + 1 < argc) {
            freq = parse_freq(argv[++i]);
            if (freq < MIN_FREQ || freq > MAX_FREQ) { fprintf(stderr, "--freq: a clock such as 20M, 8M or 16000000\n"); return 1; }
        }
        else if (a == "--ram" && i + 1 < argc) ram = parse_size(argv[++i]);
        else if (a == "--flash" && i + 1 < argc) flash = parse_size(argv[++i]);
        else if (a == "-h" || a == "--help") { usage(argv[0]); return 0; }
        else if (a[0] == '-') { usage(argv[0]); return 1; }
        else file = a;
    }
    if (board < 0 && !file.empty()) board = arduinoemu::elf_board(file);
    if (board < 0 && !file.empty()) {   // a .hex / .bin: the .elf next to it, as arduino-cli leaves them, names the board
        size_t dot = file.rfind('.');
        board = arduinoemu::elf_board((dot == std::string::npos ? file : file.substr(0, dot)) + ".elf");
    }
    if (board < 0) board = arduinoemu::BOARD_NANO;
    arduinoemu::Options o;
    if ((ram || flash) && board != arduinoemu::BOARD_NANO) { fprintf(stderr, "--ram and --flash: ATmega328P only\n"); return 1; }
    if (freq && arduinoemu::BOARDS[board].arch != arduinoemu::ARCH_AVR) { fprintf(stderr, "--freq: AVR boards only\n"); return 1; }
    o.f_cpu = freq;
    if (ram) {
        if (ram < MIN_RAM || ram > MAX_RAM || ram % RAM_STEP) { fprintf(stderr, "--ram: 2048 to 65280 bytes, a multiple of 256 (e.g. 4096, 8K)\n"); return 1; }
        o.ram_bytes = (uint32_t)ram;
    }
    if (flash) {
        if (flash != 32768 && flash != 65536 && flash != 131072) { fprintf(stderr, "--flash: 32K, 64K or 128K\n"); return 1; }
        o.flash_bytes = (uint32_t)flash;
    }
    static Debugger *pdbg = new Debugger((arduinoemu::Board)board, o); // large (pin logs), so on the heap
    Debugger &d = *pdbg;
    d.bp_specs = bps;
    d.src_dirs = dirs;
    d.hold_speed = hold_speed;
    if (!file.empty() && !d.load(file)) {
        fprintf(stderr, "%s\n", d.msg.c_str());
        return 1;
    }
    for (size_t i = 0; i < watch_specs.size(); i++)
        if (!d.add_watch(watch_specs[i])) { fprintf(stderr, "%s\n", d.msg.c_str()); return 1; }
    if (serial_only) {
        if (file.empty()) { usage(argv[0]); return 1; }
        return d.run_serial(hsecs, speed, inject);
    }
    if (hsecs >= 0) {
        if (file.empty()) { usage(argv[0]); return 1; }
        return d.run_headless(hsecs, inject);
    }
    d.m->paused = start_paused || file.empty();
    return d.run_tui();
}
