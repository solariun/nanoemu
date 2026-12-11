// arduinoEmu - the public API: one emulated board (class Machine), the boards it knows (BoardInfo), firmware
// loading and the pin history every board keeps. A program makes a board with create_machine(), loads
// firmware, runs it with run_until() and reads its serial output (txout), pins (level, pin logs) and memory
// (peek). Several machines can live in one process: nothing here is global except the constant board table.
// SPDX-License-Identifier: MIT
#ifndef ARDUINOEMU_MACHINE_H
#define ARDUINOEMU_MACHINE_H

#include <cstdint>
#include <deque>
#include <memory>
#include <string>
#include <utility>
#include <vector>

namespace dwarf { struct Machine; }

namespace arduinoemu {

static const int MAX_PINS = 70;     // the Mega's and the Due's 70 pins
static const int MAX_ADC = 16;
static const int ADC_FULL = 1023;   // analog inputs are set as 0..ADC_FULL of the board's VDD (each chip scales to its ADC)

enum Board { BOARD_NANO = 0, BOARD_TINY2313, BOARD_MEGA, BOARD_ZERO, BOARD_DUE, NUM_BOARDS };
enum Arch { ARCH_AVR, ARCH_ARM };

struct BoardInfo {
    Board id;
    Arch arch;
    const char *board_name;         // "Arduino Zero"
    const char *chip_name;          // "ATSAMD21G18A"
    const char *aliases;            // names --mcu accepts, space separated
    double f_cpu;                   // default clock, Hz
    uint32_t flash_base, flash_size, boot_bytes;  // code space (bytes), bootloader reserved at its start or end
    uint32_t ram_start, ram_end;    // SRAM as data addresses: [ram_start, ram_end)
    uint32_t ee_size;               // EEPROM bytes (0: none)
    int npins;
    const char *const *pin_names;
    const char *port_letters;       // per port index
    int adc_pin0, nadc;             // first analog pin and ADC channels shown
    double vdd;                     // the pins' supply and the ADC full scale shown in the UI (V)
    int num_irqs;                   // vectors (AVR) or exception numbers (ARM: 16 + IRQs)
    const char *const *irq_names;
};

extern const BoardInfo BOARDS[NUM_BOARDS];
int find_board(const std::string &name);    // "nano", "mega", "zero", "sam3x8e", ... -> Board, or -1
int elf_board(const std::string &path);     // the board an .elf was built for, or -1

struct Options {
    double f_cpu = 0;              // 0: the board's own
    uint32_t ram_bytes = 0;        // ATmega328P tests: more SRAM (0: the chip's)
    uint32_t flash_bytes = 0;      // ATmega328P tests: more flash
};

// A firmware file's contents: the bytes to place in flash, by address
struct Segment { uint32_t addr; std::vector<uint8_t> data; };
bool read_firmware(const std::string &path, uint32_t bin_base, std::vector<Segment> &segs, std::string &err);

// Pulse statistics of a pin over a window (seconds and Hz)
struct Pulses {
    double freq, period, duty;
    double hi_avg, hi_min, hi_max;
    double lo_avg;
    int rises, falls, highs, lows;
    uint64_t last_edge;            // cycle of the last edge in the window (0 = none)
};

// One line of a pin's detail (the debugger's measurements box): hw marks the hardware behind the pin
// (the timer, its compare value, the frequency it should give)
struct PinRow {
    std::string key, value;
    bool hw;
    PinRow(const std::string &k, const std::string &v, bool h) : key(k), value(v), hw(h) {}
};

// A serial port as the debugger shows it
struct SerialInfo {
    std::string name;              // "Serial", "Serial1", "SerialUSB"
    bool tx_on, rx_on;
    double baud;
    uint64_t txn, rxn;
};

class Machine {
public:
    explicit Machine(const BoardInfo &b, const Options &o);
    virtual ~Machine() {}
    Machine(const Machine &) = delete;
    Machine &operator=(const Machine &) = delete;

    const BoardInfo &board;
    double f_cpu;
    uint32_t flash_size, ram_start, ram_end;      // ram_end: one past the last SRAM byte
    uint32_t plog_len;                            // pin-log entries per pin (a power of two)

    // ---- run state
    uint64_t cycles = 0, instrs = 0;
    bool paused = false;
    std::string event;                            // set when the machine stops on its own

    // ---- firmware
    bool load(const std::string &path, std::string &err, int &size);   // size: the firmware's bytes
    virtual void set_flash(const std::vector<uint8_t> &image) = 0;     // flash_size bytes from flash_base
    virtual void reset(bool hard) = 0;            // hard: power-on (counters and logs cleared too)
    virtual void step() = 0;                      // one instruction
    virtual void run_until(uint64_t target) = 0;  // until cycles >= target, a breakpoint or a stop
    virtual uint32_t pc_addr() const = 0;         // byte address of the next instruction
    virtual uint32_t sp_addr() const = 0;
    virtual bool is_sleeping() const = 0;

    // ---- breakpoints: one flag per 2 bytes of code from board.flash_base
    std::vector<uint8_t> bp;
    void set_bp(uint32_t addr, bool on) { uint32_t i = (addr - board.flash_base) / 2; if (i < bp.size()) bp[i] = on; }
    bool has_bp(uint32_t addr) const { uint32_t i = (addr - board.flash_base) / 2; return i < bp.size() && bp[i]; }
    void clear_bps() { std::fill(bp.begin(), bp.end(), 0); }
    const uint8_t *user_map = 0;                  // per 2 bytes of code: 1 when its source is user code
    int64_t last_user_pc = -1;                    // last address run in user code (byte address)

    // ---- pins
    int8_t ext[MAX_PINS];                         // external drive: -1 float, 0, 1
    uint16_t adcv[MAX_ADC];                       // analog inputs, 0..ADC_FULL of vdd
    virtual int level(int pin) const = 0;
    virtual std::string pin_mode(int pin) const = 0;   // "OUT", "IN", "IN_PU", "PWM", "TX", "RX", "ADC", "DAC"
    virtual bool pwm_active(int pin) const = 0;
    virtual void pins_changed() = 0;              // after ext[] changed
    virtual std::string pin_port_name(int pin) const = 0;  // "PB5", "PA17"
    virtual bool is_output(int pin) const = 0;
    virtual void pin_detail(int /*pin*/, std::vector<PinRow> &/*rows*/) const {}   // UART figures, the timer behind a PWM pin
    double adc_volts(int ch) const { return adcv[ch] * board.vdd / ADC_FULL; }
    virtual int adc_channel_now() const { return -1; }  // the analog input being converted (-1: none)

    // pin history: (cycle << 1 | level) per edge, a ring of plog_len
    std::vector<uint64_t> plog[MAX_PINS];
    uint64_t pcount[MAX_PINS];
    void plog_push(int i, int lvl, uint64_t at) { plog[i][pcount[i] & (plog_len - 1)] = (at << 1) | (uint64_t)lvl; pcount[i]++; }
    uint64_t log_idx(int i, uint64_t t) const;
    uint64_t ev_cyc(int i, uint64_t k) const { return plog[i][k & (plog_len - 1)] >> 1; }
    int ev_lvl(int i, uint64_t k) const { return (int)(plog[i][k & (plog_len - 1)] & 1); }
    int level_at(int i, uint64_t t) const;
    void measure(int i, uint64_t ta, uint64_t tb, double &freq, double &duty) const;
    Pulses pulses(int i, uint64_t ta, uint64_t tb) const;

    // ---- the serial console: the board's Serial; others are listed by serial_ports()
    std::string txout;                            // bytes sent since the caller last drained it
    std::deque<uint8_t> rxq;                      // bytes waiting to be received
    virtual std::vector<SerialInfo> serial_ports() const = 0;
    virtual int console_bit_cycles() const = 0;   // cycles per bit of the console port (0: off)

    // ---- memory
    virtual uint8_t peek(uint32_t addr) const = 0;   // data space, no side effects
    virtual void poke(uint32_t addr, uint8_t v) = 0;
    virtual uint8_t peek_code(uint32_t addr) const = 0;
    virtual bool is_touched(uint32_t addr) const = 0;  // an SRAM byte written since reset
    virtual void set_wmark(uint32_t addr, bool on) = 0; // a write to this SRAM byte calls on_watch
    virtual void clear_wmarks() = 0;
    void (*on_watch)(void *ctx, uint32_t addr) = 0;
    void *watch_ctx = 0;
    virtual uint32_t min_sp_addr() const = 0;     // the lowest SP seen since reset
    virtual void eeprom_use(int &used, int &size, uint32_t &writes) const { used = size = 0; writes = 0; }

    // ---- interrupts
    virtual uint64_t irq_hits(int v) const = 0;  // v < board.num_irqs
    virtual int last_irq_vec() const = 0;
    virtual bool irq_enabled() const = 0;         // global enable (AVR I, ARM !PRIMASK)

    // ---- the debugger's panels
    virtual std::string regs_text() const = 0;    // registers (Graphicx rich text)
    virtual std::string cpu_flags_text() const = 0;
    virtual std::string periph_text() const = 0;  // timers, UARTs, ADC, ...
    typedef std::string (*SymbolFn)(void *ctx, uint32_t addr);       // a code address -> "<name+off>" or ""
    virtual int disasm(uint32_t addr, std::string &out, SymbolFn sym = 0, void *ctx = 0) const = 0; // length in bytes
    virtual void dwarf_state(dwarf::Machine &dm) const = 0;          // registers and memory for DWARF

protected:
    void init_logs();
};

std::unique_ptr<Machine> create_machine(Board b, const Options &o = Options());

} // namespace arduinoemu

#endif
