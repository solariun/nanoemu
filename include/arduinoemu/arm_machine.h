// arduinoEmu - what the ARM boards share: a Cortex-M core on a chip model (arm::Bus), the run loop, the
// register view, plain peripheral registers that just hold what was written, and the console port.
// SPDX-License-Identifier: MIT
#ifndef ARDUINOEMU_ARM_MACHINE_H
#define ARDUINOEMU_ARM_MACHINE_H

#include "arduinoemu/arm_cpu.h"
#include "arduinoemu/machine.h"

#include <map>

namespace arduinoemu {

// One UART transmitter line, bit by bit: start bit, 8 data bits LSB first, stop bit. Bit edges are kept on an
// exact (fractional) time line so long transfers do not drift.
struct TxShift {
    bool busy = false;
    int lvl = 1;                    // the TX line now
    uint8_t byte = 0;               // the byte on the line
    uint64_t next = UINT64_MAX;     // cycle of the next bit edge
    void start(uint8_t v, uint64_t now, double bit_cycles) {
        byte = v;
        sh = (uint16_t)((v << 1) | STOP_BIT);
        bits = FRAME_BITS;
        busy = true;
        bitc = bit_cycles;
        exact = (double)now;
        edge();
    }
    // at 'next': true when the stop bit has ended (the frame is done, the line idles high)
    bool due() {
        if (--bits == 0) { busy = false; lvl = 1; next = UINT64_MAX; return true; }
        edge();
        return false;
    }

private:
    static const int FRAME_BITS = 10;
    static const uint16_t STOP_BIT = 1u << 9;
    uint16_t sh = 0;
    int bits = 0;
    double bitc = 0, exact = 0;
    void edge() { lvl = sh & 1; sh >>= 1; exact += bitc; next = (uint64_t)(exact + 0.5); }
};

// A byte arriving on a receiver: it lands one frame (10 bits) after it starts.
struct RxFrame {
    bool busy = false;
    uint8_t byte = 0;
    uint64_t at = UINT64_MAX;
    void start(uint8_t v, uint64_t now, double bit_cycles) { byte = v; busy = true; at = now + (uint64_t)(10 * bit_cycles + 0.5); }
    void done() { busy = false; at = UINT64_MAX; }
};

class ArmMachine : public Machine, public arm::Bus {
public:
    ArmMachine(const BoardInfo &b, const Options &o, arm::Profile p, int nirqs, int prio_bits);

    arm::Cpu cpu;

    // ---- Machine
    void step() override;
    void run_until(uint64_t target) override;
    uint32_t pc_addr() const override { return cpu.r[15]; }
    uint32_t sp_addr() const override { return cpu.r[13]; }
    bool is_sleeping() const override { return cpu.sleeping; }
    void set_flash(const std::vector<uint8_t> &image) override;
    uint8_t peek(uint32_t a) const override { return cpu.peek(a); }
    void poke(uint32_t a, uint8_t v) override { uint32_t o = a - cpu.ram_base; if (o < cpu.ram.size()) cpu.ram[o] = v; }
    uint8_t peek_code(uint32_t a) const override { return cpu.peek(a); }
    bool is_touched(uint32_t a) const override { uint32_t o = a - cpu.ram_base; return o < cpu.touched.size() && cpu.touched[o]; }
    void set_wmark(uint32_t a, bool on) override { uint32_t o = a - cpu.ram_base; if (o < cpu.wmark.size()) cpu.wmark[o] = on; }
    void clear_wmarks() override { std::fill(cpu.wmark.begin(), cpu.wmark.end(), 0); }
    uint32_t min_sp_addr() const override { return cpu.min_sp; }
    uint64_t irq_hits(int v) const override { return v >= 0 && v < (int)cpu.exc_count.size() ? cpu.exc_count[v] : 0; }
    int last_irq_vec() const override { return cpu.last_exc; }
    bool irq_enabled() const override { return !(cpu.primask & 1); }
    std::string regs_text() const override;
    std::string cpu_flags_text() const override;
    int disasm(uint32_t addr, std::string &out, SymbolFn sym = 0, void *ctx = 0) const override;
    void dwarf_state(dwarf::Machine &dm) const override;

    // ---- arm::Bus
    void ram_watch(uint32_t addr) override { if (on_watch) on_watch(watch_ctx, addr); }

protected:
    void arm_reset(bool hard);       // the core and the common state; the chip resets its peripherals
    // registers that only keep what the firmware wrote (clock trees, power control, unmodelled peripherals)
    std::map<uint32_t, uint32_t> store;
    uint32_t store_read(uint32_t a, int size) const;
    void store_write(uint32_t a, uint32_t v, int size);
    // the pin levels the board exposes: (port, bit) per pin, the levels last logged
    virtual void chip_pins(uint64_t at) = 0;   // recompute the levels, log the edges at cycle 'at'
    void log_pin(int pin, int lvl, uint64_t at) { if (lvl != pin_lv[pin]) { pin_lv[pin] = (int8_t)lvl; plog_push(pin, lvl, at); } }
    int8_t pin_lv[MAX_PINS];
    // console bytes from more than one port (Serial and SerialUSB)
    void console_out(uint8_t c) { txout.push_back((char)c); }
};

} // namespace arduinoemu

#endif
