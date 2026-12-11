// arduinoEmu - the ARM boards' common part: run loop, registers view, plain registers, flash image.
// SPDX-License-Identifier: MIT
#include "arduinoemu/arm_machine.h"
#include "arduinoemu/dwarf.h"

#include <cstdarg>
#include <cstdio>
#include <cstring>

namespace arduinoemu {

static std::string fmt(const char *f, ...) __attribute__((format(printf, 1, 2)));
static std::string fmt(const char *f, ...) {
    char b[512];
    va_list ap;
    va_start(ap, f);
    vsnprintf(b, sizeof b, f, ap);
    va_end(ap);
    return b;
}

ArmMachine::ArmMachine(const BoardInfo &b, const Options &o, arm::Profile p, int nirqs, int prio_bits)
    : Machine(b, o), cpu(*this, p, nirqs, prio_bits) {
    init_logs();
    cpu.flash.assign(flash_size, 0xFF);
    cpu.flash_base = b.flash_base;
    cpu.ram_base = b.ram_start;
    cpu.ram.assign(b.ram_end - b.ram_start, 0);
    cpu.touched.assign(cpu.ram.size(), 0);
    cpu.wmark.assign(cpu.ram.size(), 0);
    cpu.bp = &bp[0];
    cpu.bp_n = (uint32_t)bp.size();
    for (int i = 0; i < MAX_PINS; i++) pin_lv[i] = -1;
}

static const uint32_t VT_ALIGN = 128, VT_PROBE = 8;   // vector tables sit on 128-byte boundaries; SP + reset vector

void ArmMachine::set_flash(const std::vector<uint8_t> &image) {
    cpu.flash = image;
    // the reset vector table: the lowest 128-byte block that holds one (an initial SP inside SRAM and a Thumb
    // reset vector inside flash). The Zero's sketch sits after its 8 KB bootloader: with no bootloader in the
    // image that is the first such block; with one, the emulator starts the sketch as the bootloader would.
    auto word = [&](uint32_t a) { return image[a] | image[a + 1] << 8 | image[a + 2] << 16 | (uint32_t)image[a + 3] << 24; };
    auto valid = [&](uint32_t a) {
        uint32_t spv = word(a), rv = word(a + 4);
        return spv > ram_start && spv <= ram_end && (rv & 1) && rv - 1 >= board.flash_base && rv - 1 < board.flash_base + image.size();
    };
    uint32_t vt = 0;
    if (board.boot_bytes + VT_PROBE <= image.size() && valid(board.boot_bytes)) vt = board.boot_bytes;
    else
        for (uint32_t a = 0; a + VT_PROBE <= image.size(); a += VT_ALIGN)
            if (valid(a)) { vt = a; break; }
    cpu.vtor = board.flash_base + vt;
}

void ArmMachine::arm_reset(bool hard) {
    std::fill(cpu.ram.begin(), cpu.ram.end(), 0);
    store.clear();
    txout.clear();
    rxq.clear();
    if (hard) {
        cycles = instrs = 0;
        cpu.cycles = cpu.instrs = 0;
        for (int i = 0; i < MAX_PINS; i++) { pcount[i] = 0; pin_lv[i] = -1; }
        std::fill(cpu.exc_count.begin(), cpu.exc_count.end(), 0);
        cpu.last_exc = 0;
        last_user_pc = -1;
        cpu.last_user = -1;
    }
    uint32_t vt = cpu.vtor;
    cpu.reset();
    cpu.vtor = vt;
    cpu.user_map = user_map;
}

void ArmMachine::step() {
    cpu.user_map = user_map;
    cpu.break_hit = false;
    cpu.step();
    cycles = cpu.cycles;
    instrs = cpu.instrs;
    last_user_pc = cpu.last_user;
    if (!cpu.fault.empty()) { paused = true; event = cpu.fault; cpu.fault.clear(); }
    if (cpu.reset_req) { cpu.reset_req = false; reset(false); event = "reset by the firmware (AIRCR.SYSRESETREQ)"; }
}

void ArmMachine::run_until(uint64_t target) {
    cpu.user_map = user_map;
    cpu.break_hit = false;
    while (cpu.cycles < target && !paused) {
        cpu.run_until(target);
        cycles = cpu.cycles;
        instrs = cpu.instrs;
        last_user_pc = cpu.last_user;
        if (!cpu.fault.empty()) { paused = true; event = cpu.fault; cpu.fault.clear(); break; }
        if (cpu.break_hit) { paused = true; event = fmt("breakpoint at 0x%04X", cpu.r[15]); break; }
        if (cpu.reset_req) { cpu.reset_req = false; reset(false); event = "reset by the firmware (AIRCR.SYSRESETREQ)"; }
    }
    cycles = cpu.cycles;
    instrs = cpu.instrs;
}

uint32_t ArmMachine::store_read(uint32_t a, int size) const {
    std::map<uint32_t, uint32_t>::const_iterator it = store.find(a & ~3u);
    uint32_t w = it == store.end() ? 0 : it->second;
    uint32_t sh = 8 * (a & 3);
    return size == 4 ? w : (w >> sh) & (size == 2 ? 0xFFFF : 0xFF);
}
void ArmMachine::store_write(uint32_t a, uint32_t v, int size) {
    uint32_t &w = store[a & ~3u];
    if (size == 4) { w = v; return; }
    uint32_t sh = 8 * (a & 3), m = (size == 2 ? 0xFFFFu : 0xFFu) << sh;
    w = (w & ~m) | ((v << sh) & m);
}

std::string ArmMachine::cpu_flags_text() const {
    std::string s;
    const char *fl = "NZCVQ";
    bool on[5] = {cpu.n, cpu.z, cpu.c, cpu.v, cpu.q};
    for (int i = 0; i < 5; i++) s += on[i] ? fmt("[good][b]%c[/b][/] ", fl[i]) : fmt("[dim]%c[/] ", fl[i]);
    s += (cpu.primask & 1) ? "[warn]PRIMASK[/]" : "[dim]primask[/]";
    return s;
}

std::string ArmMachine::regs_text() const {
    static const char *nm[16] = {"r0", "r1", "r2", "r3", "r4", "r5", "r6", "r7", "r8", "r9", "r10", "r11", "r12", "sp", "lr", "pc"};
    std::string r;
    for (int i = 0; i < 8; i++) r += fmt("[dim]%-3s[/] %08X  [dim]%-3s[/] %08X\n", nm[i], cpu.r[i], nm[i + 8], cpu.r[i + 8]);
    // one more line: xPSR and the mode; the other stack pointer and the masks only when in use
    bool psp_on = cpu.ipsr == 0 && (cpu.control & 2);
    r += fmt("[dim]xPSR %08X %s", cpu.xpsr(), cpu.ipsr ? fmt("exc %d", (int)cpu.ipsr).c_str() : "thread");
    if (psp_on) r += fmt(" MSP %08X", cpu.msp);
    else if (cpu.control & 2) r += fmt(" PSP %08X", cpu.psp);
    if (cpu.basepri) r += fmt(" BPRI %02X", cpu.basepri);
    if (cpu.faultmask & 1) r += " FMASK";
    return r + "[/]";
}

int ArmMachine::disasm(uint32_t addr, std::string &out, SymbolFn sym, void *ctx) const {
    int n = arm::disasm_thumb(const_cast<arm::Cpu &>(cpu), addr, out);
    // a branch target gets its symbol
    if (sym) {
        size_t k = out.rfind("0x");
        if (k != std::string::npos && (out.compare(0, 1, "b") == 0 || out.compare(0, 2, "cb") == 0)) {
            uint32_t t = (uint32_t)strtoul(out.c_str() + k, 0, 16);
            std::string s = sym(ctx, t);
            if (!s.empty()) out += " <" + s + ">";
        }
    }
    return n;
}

void ArmMachine::dwarf_state(dwarf::Machine &dm) const {
    dm.reg_bytes = 4;
    dm.nregs = 16;
    for (int i = 0; i < 16; i++) dm.regs[i] = cpu.r[i];
    dm.sp_reg = 13;
    dm.sp = cpu.r[13];
    dm.pc = cpu.r[15];
    dm.data_base = 0;
    dm.mem = this;
    dm.byte_fn = [](const void *ctx, uint32_t a) -> uint8_t { return static_cast<const ArmMachine *>(ctx)->cpu.peek(a); };
}

} // namespace arduinoemu
