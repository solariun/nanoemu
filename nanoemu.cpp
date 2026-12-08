// nanoemu - Arduino Nano (ATmega328P), Arduino Mega (ATmega2560) and ATtiny2313 emulator with a terminal debugger.
// ATtiny2313 support and --freq: contributed by Alissa Fujimoto (feat/attiny2313).
//
// C++11, no third-party libraries; the user interface is built with Graphicx (external/Graphicx).
//   make            (see the Makefile; GRAPHICX=path to use another Graphicx checkout)
//
// Loads .bin (raw flash image), .hex (Intel HEX) or .elf firmware.
// Emulates: full AVRe+ instruction set, Timer0/1/2 (normal, CTC, fast PWM,
// phase-correct PWM, OC pin output), USART0 (bit-accurate TX waveform),
// ADC, GPIO with pull-ups, INT0/INT1, pin-change interrupts, EEPROM,
// watchdog, SPI/TWI stubs, sleep. UI: CPU/registers/disassembly (left),
// board, source, variables and serial console + PTY (center), pins, memory and
// peripherals (right), and an oscilloscope / logic analyzer with FFT and
// waterfall (bottom, or the whole screen).
//
// Files: src/emu.h (the MCU, debug info, disassembler), src/scope.h (sampling, FFT,
// triggers), src/watch.h (watched variables), src/debugger.h (the UI and the loops).

#include "src/emu.h"
#include "src/scope.h"
#include "src/watch.h"
#include "src/debugger.h"

static void usage(const char *p) {
    fprintf(stderr,
            "usage: %s [options] firmware.{bin,hex,elf}\n"
            "  --mcu TYPE   nano / atmega328p (default), mega / atmega2560, attiny2313 (also for the attiny2313a);\n"
            "               an .elf built for avr6 (Mega) or avr25 (ATtiny2313) selects it by itself;\n"
            "               the Board menu in the TUI switches at run time\n"
            "  --freq HZ    CPU clock, e.g. 20M, 8M or 16000000 (default 16M)\n"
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
    int mcu_type = -1;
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
            mcu_type = find_mcu(argv[++i]);
            if (mcu_type < 0) { fprintf(stderr, "--mcu: atmega328p (nano), atmega2560 (mega), attiny2313 or attiny2313a\n"); return 1; }
        } else if (a == "--freq" && i + 1 < argc) {
            F_CPU = parse_freq(argv[++i]);
            if (F_CPU < 1e3 || F_CPU > 1e8) { fprintf(stderr, "--freq: a clock such as 20M, 8M or 16000000\n"); return 1; }
        }
        else if (a == "--ram" && i + 1 < argc) ram = parse_size(argv[++i]);
        else if (a == "--flash" && i + 1 < argc) flash = parse_size(argv[++i]);
        else if (a == "-h" || a == "--help") { usage(argv[0]); return 0; }
        else if (a[0] == '-') { usage(argv[0]); return 1; }
        else file = a;
    }
    if (mcu_type < 0 && !file.empty()) mcu_type = elf_mcu(file);
    set_mcu(mcu_type < 0 ? MCU_ATMEGA328P : (McuType)mcu_type);
    if ((ram || flash) && mcu->type != MCU_ATMEGA328P) { fprintf(stderr, "--ram and --flash: ATmega328P only\n"); return 1; }
    if (ram) {
        if (ram < 2048 || ram > 0xFF00 || ram % 256) { fprintf(stderr, "--ram: 2048 to 65280 bytes, a multiple of 256 (e.g. 4096, 8K)\n"); return 1; }
        RAM_END = 0x100 + (int)ram;
    }
    if (flash) {
        if (flash != 32768 && flash != 65536 && flash != 131072) { fprintf(stderr, "--flash: 32K, 64K or 128K\n"); return 1; }
        FLASH_WORDS = (int)(flash / 2);
        PC_MASK = FLASH_WORDS - 1;
    }
    static Debugger *pdbg = new Debugger; // built after the sizes are known; large (pin logs), so on the heap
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
    d.m.paused = start_paused || file.empty();
    return d.run_tui();
}
