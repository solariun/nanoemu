// arduinoEmu - the ARM Cortex-M core (ARMv6-M / ARMv7-M Thumb and Thumb-2), NVIC, SysTick and SCB.
// Reference: ARMv7-M Architecture Reference Manual (DDI 0403E), ARMv6-M (DDI 0419E).
// SPDX-License-Identifier: MIT
#include "arduinoemu/arm_cpu.h"

#include <cstdio>
#include <cstring>

namespace arduinoemu {
namespace arm {

static const uint32_t SCS_BASE = 0xE000E000, SCS_END = 0xE000F000;
static const uint32_t EXC_RETURN_MIN = 0xFFFFFFF0;
static const int PRIO_THREAD = 256;           // the execution priority with nothing active
static const uint32_t CPUID_M0P = 0x410CC601, CPUID_M3 = 0x412FC231;
static const uint32_t CCR_STKALIGN = 0x200;
static const uint32_t XPSR_ALIGN = 0x200;     // stacked xPSR bit 9: the frame was realigned
static const int ENTRY_CYCLES_V6M = 15, ENTRY_CYCLES_V7M = 12;

static inline uint32_t ror32(uint32_t v, int s) { s &= 31; return s ? (v >> s) | (v << (32 - s)) : v; }
static inline int32_t sext(uint32_t v, int nbits) { uint32_t m = 1u << (nbits - 1); return (int32_t)((v ^ m) - m); }

Cpu::Cpu(Bus &b, Profile p, int nirq, int pbits) : profile(p), num_irqs(nirq), prio_bits(pbits), bus(b) {
    int n = EXC_IRQ0 + nirq;
    pend.assign(n, 0); act.assign(n, 0); en.assign(n, 0); line.assign(n, 0); prio.assign(n, 0);
    exc_count.assign(n, 0);
    memset(r, 0, sizeof r);
}

// ------------------------------------------------------------------ reset
void Cpu::reset() {
    memset(r, 0, sizeof r);
    n = z = c = v = q = false;
    itstate = 0;
    primask = faultmask = basepri = control = 0;
    ipsr = 0;
    sleeping = event_reg = false;
    std::fill(pend.begin(), pend.end(), 0);
    std::fill(act.begin(), act.end(), 0);
    std::fill(en.begin(), en.end(), 0);
    std::fill(prio.begin(), prio.end(), 0);
    std::fill(touched.begin(), touched.end(), 0);
    scr = shcsr = cfsr = hfsr = 0;
    ccr = CCR_STKALIGN;
    aircr_prigroup = 0;
    st_csr = st_rvr = 0;
    st_base = cycles; st_start = 0;
    st_next = UINT64_MAX;
    next_event = bus_next < st_next ? bus_next : st_next;
    excl_addr = 0xFFFFFFFF;
    fault.clear();
    break_hit = false;
    msp = read(vtor, 4) & ~3u;
    psp = 0;
    r[13] = msp;
    min_sp = msp;
    r[14] = 0xFFFFFFFF;
    r[15] = read(vtor + 4, 4) & ~1u;
    dirty = true;
}

// ------------------------------------------------------------------ memory
uint8_t Cpu::peek(uint32_t a) const {
    uint32_t o = a - ram_base;
    if (o < ram.size()) return ram[o];
    o = a - flash_base;
    if (o < flash.size()) return flash[o];
    return 0;
}

uint32_t Cpu::read(uint32_t a, int size) {
    uint32_t o = a - ram_base;
    if (o < ram.size() && o + size <= ram.size()) {
        const uint8_t *p = &ram[o];
        return size == 4 ? (uint32_t)p[0] | p[1] << 8 | p[2] << 16 | (uint32_t)p[3] << 24 : size == 2 ? (uint32_t)(p[0] | p[1] << 8) : p[0];
    }
    o = a - flash_base;
    if (o < flash.size() && o + size <= flash.size()) {
        const uint8_t *p = &flash[o];
        return size == 4 ? (uint32_t)p[0] | p[1] << 8 | p[2] << 16 | (uint32_t)p[3] << 24 : size == 2 ? (uint32_t)(p[0] | p[1] << 8) : p[0];
    }
    if (a >= SCS_BASE && a < SCS_END) {
        uint32_t w = scs_read(a & ~3u);
        return size == 4 ? w : (w >> (8 * (a & 3))) & (size == 2 ? 0xFFFF : 0xFF);
    }
    return bus.read(a, size);
}

void Cpu::write(uint32_t a, uint32_t val, int size) {
    uint32_t o = a - ram_base;
    if (o < ram.size() && o + size <= ram.size()) {
        for (int i = 0; i < size; i++) {
            ram[o + i] = (uint8_t)(val >> (8 * i));
            touched[o + i] = 1;
            if (wmark[o + i]) bus.ram_watch(a + i);
        }
        if (excl_addr != 0xFFFFFFFF && (a & ~7u) == (excl_addr & ~7u)) excl_addr = 0xFFFFFFFF;
        return;
    }
    if (a >= SCS_BASE && a < SCS_END) {
        if (size == 4) scs_write(a, val);
        else { // byte / halfword: the NVIC priority bytes are the case that matters
            uint32_t w = scs_read(a & ~3u), sh = 8 * (a & 3), m = (size == 2 ? 0xFFFFu : 0xFFu) << sh;
            if ((a & ~3u) >= 0xE000E400 && (a & ~3u) < 0xE000E500) scs_write(a & ~3u, (w & ~m) | ((val << sh) & m));
            else if ((a & ~3u) >= 0xE000ED18 && (a & ~3u) <= 0xE000ED20) scs_write(a & ~3u, (w & ~m) | ((val << sh) & m));
            else scs_write(a & ~3u, (val << sh) & m);
        }
        return;
    }
    if (a - flash_base < flash.size()) return; // flash is written by the controller's commands only
    bus.write(a, val, size);
}

uint16_t Cpu::fetch16(uint32_t a) {
    uint32_t o = a - flash_base;
    if (o < flash.size() && o + 1 < flash.size()) return (uint16_t)(flash[o] | flash[o + 1] << 8);
    return (uint16_t)read(a, 2);
}

// ------------------------------------------------------------------ SysTick
uint32_t Cpu::systick_value() const {
    if (!(st_csr & 1)) return st_start;
    uint64_t el = cycles - st_base;
    if (el <= st_start) return st_start - (uint32_t)el;
    uint64_t period = (uint64_t)st_rvr + 1, k = el - st_start;
    return (uint32_t)((period - k % period) % period);
}
void Cpu::st_reload(uint32_t value) { st_base = cycles; st_start = value; st_schedule(); }
void Cpu::st_schedule() {
    if (!(st_csr & 1) || !st_rvr) st_next = UINT64_MAX;
    else st_next = st_base + (st_start ? st_start : (uint64_t)st_rvr + 1);
    next_event = bus_next < st_next ? bus_next : st_next;
}
void Cpu::service_events() {
    for (int guard = 0; guard < 64 && cycles >= next_event; guard++) {
        if (cycles >= st_next) {
            while (st_next <= cycles) {
                st_csr |= 0x10000;
                if (st_csr & 2) pend_exc(EXC_SYSTICK);
                st_base = st_next; st_start = 0;
                st_next = st_base + (uint64_t)st_rvr + 1;
            }
        }
        next_event = bus_next < st_next ? bus_next : st_next;
        if (cycles >= bus_next) { bus_next = UINT64_MAX; bus.service(cycles); }
        next_event = bus_next < st_next ? bus_next : st_next;
    }
}

// ------------------------------------------------------------------ SCS registers
uint32_t Cpu::scs_read(uint32_t a) {
    uint32_t off = a - SCS_BASE;
    if (off >= 0x100 && off < 0x300) {
        int kind = (off - 0x100) >> 7, word = ((off - 0x100) & 0x7F) >> 2; // 0 ISER, 1 ICER, 2 ISPR, 3 ICPR, 4 IABR
        uint32_t v = 0;
        for (int b = 0; b < 32; b++) {
            int e = EXC_IRQ0 + word * 32 + b;
            if (e >= (int)en.size()) break;
            bool bit = kind <= 1 ? en[e] : kind <= 3 ? pend[e] : act[e];
            if (bit) v |= 1u << b;
        }
        return v;
    }
    if (off >= 0x400 && off < 0x400 + (uint32_t)num_irqs + 3) {
        uint32_t v = 0;
        for (int i = 0; i < 4; i++) {
            int e = EXC_IRQ0 + (off - 0x400) + i;
            if (e < (int)prio.size()) v |= (uint32_t)prio[e] << (8 * i);
        }
        return v;
    }
    switch (a) {
    case 0xE000E010: { uint32_t v = st_csr; st_csr &= ~0x10000u; return v; }
    case 0xE000E014: return st_rvr;
    case 0xE000E018: return systick_value();
    case 0xE000E01C: return st_calib;
    case 0xE000ED00: return profile == V6M ? CPUID_M0P : CPUID_M3;
    case 0xE000ED04: { // ICSR
        uint32_t v = ipsr & 0x1FF;
        int best = 0;
        for (size_t e = 1; e < pend.size(); e++) if (pend[e]) { best = (int)e; break; }
        v |= (uint32_t)best << 12;
        if (best >= EXC_IRQ0) v |= 1u << 22;
        if (pend[EXC_SYSTICK]) v |= 1u << 26;
        if (pend[EXC_PENDSV]) v |= 1u << 28;
        if (pend[EXC_NMI]) v |= 1u << 31;
        return v;
    }
    case 0xE000ED08: return vtor;
    case 0xE000ED0C: return 0xFA050000 | (aircr_prigroup << 8);
    case 0xE000ED10: return scr;
    case 0xE000ED14: return ccr;
    case 0xE000ED18: return (uint32_t)prio[4] | prio[5] << 8 | prio[6] << 16;
    case 0xE000ED1C: return (uint32_t)prio[11] << 24;
    case 0xE000ED20: return (uint32_t)prio[14] << 16 | (uint32_t)prio[15] << 24;
    case 0xE000ED24: return shcsr;
    case 0xE000ED28: return cfsr;
    case 0xE000ED2C: return hfsr;
    case 0xE000E004: return (uint32_t)(num_irqs + 31) / 32 - 1; // ICTR
    }
    return 0;
}

void Cpu::scs_write(uint32_t a, uint32_t val) {
    uint32_t off = a - SCS_BASE;
    if (off >= 0x100 && off < 0x300) {
        int kind = (off - 0x100) >> 7, word = ((off - 0x100) & 0x7F) >> 2;
        for (int b = 0; b < 32; b++) {
            if (!(val & (1u << b))) continue;
            int e = EXC_IRQ0 + word * 32 + b;
            if (e >= (int)en.size()) break;
            if (kind == 0) en[e] = 1;
            else if (kind == 1) en[e] = 0;
            else if (kind == 2) pend[e] = 1;
            else if (kind == 3) pend[e] = 0;
        }
        dirty = true;
        return;
    }
    uint8_t pm = (uint8_t)(0xFF << (8 - prio_bits));
    if (off >= 0x400 && off < 0x400 + (uint32_t)num_irqs + 3) {
        for (int i = 0; i < 4; i++) {
            int e = EXC_IRQ0 + (off - 0x400) + i;
            if (e < (int)prio.size()) prio[e] = (uint8_t)(val >> (8 * i)) & pm;
        }
        dirty = true;
        return;
    }
    switch (a) {
    case 0xE000E010: st_csr = (st_csr & 0x10000) | (val & 7); st_reload(systick_value()); break;
    case 0xE000E014: st_rvr = val & 0xFFFFFF; st_schedule(); break;
    case 0xE000E018: st_csr &= ~0x10000u; st_reload(0); break;
    case 0xE000ED04: // ICSR
        if (val & (1u << 31)) pend[EXC_NMI] = 1;
        if (val & (1u << 28)) pend[EXC_PENDSV] = 1;
        if (val & (1u << 27)) pend[EXC_PENDSV] = 0;
        if (val & (1u << 26)) pend[EXC_SYSTICK] = 1;
        if (val & (1u << 25)) pend[EXC_SYSTICK] = 0;
        dirty = true;
        break;
    case 0xE000ED08: vtor = val & 0xFFFFFF80; break;
    case 0xE000ED0C:
        if ((val >> 16) == 0x05FA) {
            if (profile == V7M) aircr_prigroup = (val >> 8) & 7;
            if (val & 4) reset_req = true;
        }
        break;
    case 0xE000ED10: scr = val & 0x16; break;
    case 0xE000ED14: ccr = (val & 0x31A) | CCR_STKALIGN; break;
    case 0xE000ED18: prio[4] = val & pm; prio[5] = (val >> 8) & pm; prio[6] = (val >> 16) & pm; dirty = true; break;
    case 0xE000ED1C: prio[11] = (val >> 24) & pm; dirty = true; break;
    case 0xE000ED20: prio[14] = (val >> 16) & pm; prio[15] = (val >> 24) & pm; dirty = true; break;
    case 0xE000ED24: shcsr = val; break;
    case 0xE000ED28: cfsr &= ~val; break;
    case 0xE000ED2C: hfsr &= ~val; break;
    case 0xE000EF00: if (profile == V7M) { int e = EXC_IRQ0 + (int)(val & 0x1FF); if (e < (int)pend.size()) { pend[e] = 1; dirty = true; } } break; // STIR
    }
}

void Cpu::set_irq_line(int irq, bool level) {
    int e = EXC_IRQ0 + irq;
    if (e >= (int)line.size()) return;
    if (level && !line[e]) { pend[e] = 1; dirty = true; }
    else if (level && !pend[e] && !act[e]) { pend[e] = 1; dirty = true; }
    line[e] = level;
}

// ------------------------------------------------------------------ exceptions
int Cpu::exc_prio(int e) const {
    if (e == EXC_RESET) return -3;
    if (e == EXC_NMI) return -2;
    if (e == EXC_HARDFAULT) return -1;
    int p = prio[e];
    if (profile == V7M) { // group priority: PRIGROUP splits off the subpriority bits
        uint32_t sub = (2u << aircr_prigroup) - 1;
        p &= ~sub & 0xFF;
    }
    return p;
}
int Cpu::exec_prio() const {
    int pr = PRIO_THREAD;
    for (size_t e = 1; e < act.size(); e++)
        if (act[e]) { int p = exc_prio((int)e); if (p < pr) pr = p; }
    if (profile == V7M && basepri) {
        uint32_t sub = (2u << aircr_prigroup) - 1;
        int b = (int)(basepri & ~sub & 0xFF);
        if (b < pr) pr = b;
    }
    if (primask & 1) pr = pr < 0 ? pr : 0;
    if (faultmask & 1) pr = -1;
    return pr;
}
void Cpu::check_exceptions() {
    dirty = false;
    int best = 0, bp = PRIO_THREAD, raw = PRIO_THREAD;
    for (size_t e = 2; e < pend.size(); e++) {
        if (!pend[e] || (e >= (size_t)EXC_IRQ0 && !en[e])) continue;
        int p = exc_prio((int)e);
        if (p < bp) { bp = p; best = (int)e; }
    }
    if (!best) return;
    // WFI wakes on any pending interrupt that would preempt without PRIMASK
    int noprim = PRIO_THREAD;
    for (size_t e = 1; e < act.size(); e++) if (act[e]) { int p = exc_prio((int)e); if (p < noprim) noprim = p; }
    raw = noprim;
    if (sleeping && bp < raw) sleeping = false;
    if (bp < exec_prio()) { sleeping = false; enter(best); }
}

void Cpu::enter(int e) {
    uint32_t ret = npc;
    bool thread_psp = ipsr == 0 && (control & 2);
    uint32_t sp = r[13];
    uint32_t xp = xpsr();
    if ((ccr & CCR_STKALIGN) && (sp & 4)) { sp -= 4; xp |= XPSR_ALIGN; }
    uint32_t frame[8] = {r[0], r[1], r[2], r[3], r[12], r[14], ret, xp};
    sp -= 32;
    for (int i = 0; i < 8; i++) write(sp + 4 * i, frame[i], 4);
    if (thread_psp) psp = sp; else msp = sp;
    r[14] = ipsr ? 0xFFFFFFF1 : thread_psp ? 0xFFFFFFFD : 0xFFFFFFF9;
    ipsr = (uint32_t)e;
    control &= ~2u;
    r[13] = msp;
    if (msp < min_sp && msp - ram_base < ram.size()) min_sp = msp;
    itstate = 0;
    pend[e] = 0;
    act[e] = 1;
    exc_count[e]++;
    last_exc = e;
    npc = r[15] = read(vtor + 4 * e, 4) & ~1u;
    cycles += profile == V6M ? ENTRY_CYCLES_V6M : ENTRY_CYCLES_V7M;
    dirty = true;
}

void Cpu::exc_return(uint32_t er) {
    int e = (int)(ipsr & 0x1FF);
    if (e > 0 && e < (int)act.size()) {
        act[e] = 0;
        if (e >= EXC_IRQ0 && line[e]) pend[e] = 1;
    }
    bool to_thread = (er & 0xF) != 1, use_psp = (er & 0xF) == 0xD;
    msp = r[13]; // handler mode runs on MSP
    uint32_t sp = use_psp ? psp : msp;
    uint32_t f[8];
    for (int i = 0; i < 8; i++) f[i] = read(sp + 4 * i, 4);
    sp += 32;
    if (f[7] & XPSR_ALIGN) sp += 4;
    r[0] = f[0]; r[1] = f[1]; r[2] = f[2]; r[3] = f[3]; r[12] = f[4]; r[14] = f[5];
    npc = f[6] & ~1u;
    uint32_t xp = f[7];
    n = xp >> 31 & 1; z = xp >> 30 & 1; c = xp >> 29 & 1; v = xp >> 28 & 1; q = xp >> 27 & 1;
    itstate = (uint8_t)(((xp >> 25) & 3) | ((xp >> 8) & 0xFC));
    ipsr = to_thread ? 0 : (xp & 0x1FF);
    // a stacked xPSR is guest memory: an exception number this chip does not have would index past the
    // NVIC tables (the silicon raises an INVPC UsageFault; here the core stops with the address)
    if (ipsr >= act.size()) {
        ipsr = 0;
        char b[128];
        snprintf(b, sizeof b, "HardFault: exception return to invalid exception number %u at 0x%08X", (unsigned)(xp & 0x1FF), cur);
        fault = b;
        npc = cur;
        return;
    }
    if (use_psp) { psp = sp; control |= 2; r[13] = psp; }
    else { msp = sp; if (to_thread) control &= ~2u; r[13] = msp; }
    cycles += profile == V6M ? ENTRY_CYCLES_V6M : ENTRY_CYCLES_V7M;
    dirty = true;
}

uint32_t Cpu::xpsr() const {
    uint32_t x = (uint32_t)n << 31 | (uint32_t)z << 30 | (uint32_t)c << 29 | (uint32_t)v << 28 | (uint32_t)q << 27;
    x |= 1u << 24; // T
    x |= (uint32_t)(itstate & 3) << 25 | (uint32_t)(itstate >> 2) << 10;
    return x | (ipsr & 0x1FF);
}

void Cpu::take_fault(const char *why) {
    if (ipsr == EXC_HARDFAULT || ipsr == EXC_NMI) { // a fault in the HardFault handler: lockup
        char b[128];
        snprintf(b, sizeof b, "lockup: %s at 0x%08X inside the HardFault handler", why, cur);
        fault = b;
        npc = cur;
        return;
    }
    char b[128];
    snprintf(b, sizeof b, "HardFault: %s at 0x%08X", why, cur);
    fault = b;
    hfsr |= 0x40000000;
    npc = cur; // the stacked return address is the faulting instruction
    pend[EXC_HARDFAULT] = 1;
    enter(EXC_HARDFAULT);
}
void Cpu::undefined() { cfsr |= 0x10000; take_fault("undefined instruction"); }

// ------------------------------------------------------------------ helpers
bool Cpu::cond(int cc) const {
    switch (cc) {
    case 0: return z;
    case 1: return !z;
    case 2: return c;
    case 3: return !c;
    case 4: return n;
    case 5: return !n;
    case 6: return v;
    case 7: return !v;
    case 8: return c && !z;
    case 9: return !c || z;
    case 10: return n == v;
    case 11: return n != v;
    case 12: return !z && n == v;
    case 13: return z || n != v;
    default: return true;
    }
}
void Cpu::it_advance() {
    if ((itstate & 7) == 0) itstate = 0;
    else itstate = (uint8_t)((itstate & 0xE0) | ((itstate << 1) & 0x1F));
}

void Cpu::bx(uint32_t a) {
    if (ipsr && a >= EXC_RETURN_MIN) { exc_return(a); return; }
    if (!(a & 1)) { cfsr |= 0x20000; take_fault("branch to ARM state (bit 0 clear)"); return; }
    branch(a);
}
void Cpu::set_sp(uint32_t v) { r[13] = v & ~3u; }

uint32_t Cpu::add_c(uint32_t a, uint32_t b, bool cin, bool setf) {
    uint64_t u = (uint64_t)a + b + cin;
    uint32_t res = (uint32_t)u;
    if (setf) {
        n = res >> 31; z = res == 0; c = u >> 32;
        v = ((~(a ^ b)) & (a ^ res)) >> 31;
    }
    return res;
}

uint32_t Cpu::shift_c(uint32_t val, int type, int amount, bool &cout) const {
    cout = c;
    switch (type) {
    case 0: // LSL
        if (amount == 0) return val;
        if (amount < 32) { cout = (val >> (32 - amount)) & 1; return val << amount; }
        cout = amount == 32 ? (val & 1) : 0;
        return 0;
    case 1: // LSR
        if (amount == 0) return val;
        if (amount < 32) { cout = (val >> (amount - 1)) & 1; return val >> amount; }
        cout = amount == 32 ? (val >> 31) : 0;
        return 0;
    case 2: // ASR
        if (amount == 0) return val;
        if (amount < 32) { cout = (val >> (amount - 1)) & 1; return (uint32_t)((int32_t)val >> amount); }
        cout = val >> 31;
        return (val >> 31) ? 0xFFFFFFFF : 0;
    case 3: // ROR
        if (amount == 0) return val;
        { uint32_t res = ror32(val, amount & 31); cout = res >> 31; return res; }
    default: // RRX
        cout = val & 1;
        return (val >> 1) | ((uint32_t)c << 31);
    }
}
// shift by an immediate as encoded: type 0..3 with imm5 (LSR/ASR #0 mean 32, ROR #0 means RRX)
static inline void decode_imm_shift(int type, int imm5, int &t, int &amt) {
    t = type; amt = imm5;
    if ((type == 1 || type == 2) && imm5 == 0) amt = 32;
    if (type == 3 && imm5 == 0) { t = 4; amt = 1; }
}

uint32_t Cpu::expand_imm_c(uint32_t imm12, bool &cout) const {
    cout = c;
    uint32_t imm8 = imm12 & 0xFF;
    if ((imm12 >> 10) == 0) {
        switch ((imm12 >> 8) & 3) {
        case 0: return imm8;
        case 1: return imm8 << 16 | imm8;
        case 2: return imm8 << 24 | imm8 << 8;
        default: return imm8 * 0x01010101u;
        }
    }
    uint32_t res = ror32(0x80 | (imm12 & 0x7F), (int)(imm12 >> 7));
    cout = res >> 31;
    return res;
}

// Thumb-2 data processing (modified immediate / shifted register): opc is bits 8..5 of the first halfword
void Cpu::dp(int opc, int rd, uint32_t a, uint32_t b, bool setf, bool cout) {
    uint32_t res = 0;
    bool logical = true, write = true;
    switch (opc) {
    case 0: res = a & b; if (rd == 15 && setf) write = false; break;            // AND / TST
    case 1: res = a & ~b; break;                                                // BIC
    case 2: res = a | b; break;                                                 // ORR / MOV
    case 3: res = a | ~b; break;                                                // ORN / MVN
    case 4: res = a ^ b; if (rd == 15 && setf) write = false; break;            // EOR / TEQ
    case 8: res = add_c(a, b, false, setf); logical = false; if (rd == 15 && setf) write = false; break; // ADD / CMN
    case 10: res = add_c(a, b, c, setf); logical = false; break;                // ADC
    case 11: res = add_c(a, ~b, c, setf); logical = false; break;               // SBC
    case 13: res = add_c(a, ~b, true, setf); logical = false; if (rd == 15 && setf) write = false; break; // SUB / CMP
    case 14: res = add_c(b, ~a, true, setf); logical = false; break;            // RSB
    default: undefined(); return;
    }
    if (logical && setf) { nz(res); c = cout; }
    if (!write) return;
    if (rd == 13) set_sp(res);
    else if (rd == 15) undefined();
    else r[rd] = res;
}

void Cpu::ldst(bool load, int size, bool sign, int rt, uint32_t addr) {
    if (load) {
        uint32_t val = read(addr, size);
        if (sign) val = size == 1 ? (uint32_t)(int8_t)val : (uint32_t)(int16_t)val;
        if (rt == 15) load_pc(val);
        else if (rt == 13) set_sp(val);
        else r[rt] = val;
    } else {
        write(addr, rt == 15 ? cur + 4 : r[rt], size);
    }
    extra += 1;
}

void Cpu::ldm(int rn, uint32_t list, bool wb, bool db) {
    int cnt = __builtin_popcount(list);
    uint32_t a = db ? r[rn] - 4 * cnt : r[rn];
    uint32_t start = a;
    uint32_t pcv = 0;
    bool has_pc = false;
    for (int i = 0; i < 16; i++) {
        if (!(list & (1u << i))) continue;
        uint32_t val = read(a, 4);
        a += 4;
        if (i == 15) { has_pc = true; pcv = val; }
        else if (i == 13) set_sp(val);
        else r[i] = val;
    }
    if (wb && !(list & (1u << rn))) r[rn] = db ? start : a;
    if (wb && rn == 13) r[13] = db ? start : a;
    extra += cnt;
    if (has_pc) load_pc(pcv);
}
void Cpu::stm(int rn, uint32_t list, bool wb, bool db) {
    int cnt = __builtin_popcount(list);
    uint32_t a = db ? r[rn] - 4 * cnt : r[rn];
    uint32_t start = a;
    for (int i = 0; i < 16; i++) {
        if (!(list & (1u << i))) continue;
        write(a, i == 15 ? cur + 4 : r[i], 4);
        a += 4;
    }
    if (wb) r[rn] = db ? start : a;
    extra += cnt;
}

// ------------------------------------------------------------------ special registers
uint32_t Cpu::read_sysreg(int sysm) const {
    switch (sysm) {
    case 0: case 1: case 2: case 3: case 5: case 6: case 7: {
        uint32_t v = 0;
        if (!(sysm & 4)) v |= xpsr() & 0xF8000000;
        if (sysm & 1) v |= ipsr & 0x1FF;
        return v;
    }
    case 8: return ipsr == 0 && (control & 2) ? msp : r[13];
    case 9: return ipsr == 0 && (control & 2) ? r[13] : psp;
    case 16: return primask & 1;
    case 17: case 18: return profile == V7M ? basepri : 0;
    case 19: return profile == V7M ? faultmask & 1 : 0;
    case 20: return control & 3;
    }
    return 0;
}
void Cpu::write_sysreg(int sysm, uint32_t val, int mask) {
    bool psp_active = ipsr == 0 && (control & 2);
    switch (sysm) {
    case 0: case 1: case 2: case 3:
        if (mask & 2) { n = val >> 31 & 1; z = val >> 30 & 1; c = val >> 29 & 1; v = val >> 28 & 1; q = val >> 27 & 1; }
        break;
    case 8: if (psp_active) msp = val & ~3u; else r[13] = val & ~3u; break;
    case 9: if (psp_active) r[13] = val & ~3u; else psp = val & ~3u; break;
    case 16: primask = val & 1; dirty = true; break;
    case 17: if (profile == V7M) { basepri = val & (0xFF << (8 - prio_bits)) & 0xFF; dirty = true; } break;
    case 18: if (profile == V7M) { uint32_t b = val & (0xFF << (8 - prio_bits)) & 0xFF; if (b && (!basepri || b < basepri)) basepri = b; dirty = true; } break;
    case 19: if (profile == V7M && ipsr != EXC_NMI) { faultmask = val & 1; dirty = true; } break;
    case 20:
        if (ipsr == 0) {
            bool want_psp = val & 2;
            if (want_psp != psp_active) {
                if (want_psp) { msp = r[13]; r[13] = psp; } else { psp = r[13]; r[13] = msp; }
            }
            control = (control & ~2u) | (val & 2);
        }
        control = (control & ~1u) | (val & 1);
        break;
    }
}

// ------------------------------------------------------------------ execution
int Cpu::step() {
    uint64_t c0 = cycles;
    if (dirty) check_exceptions();
    if (sleeping) {
        cycles = next_event > cycles ? next_event : cycles + 1;
        if (cycles >= next_event) service_events();
        if (dirty) check_exceptions();
        return (int)(cycles - c0);
    }
    cur = r[15];
    uint16_t h1 = fetch16(cur);
    extra = 0;
    bool wide = (h1 >> 11) >= 0x1D;
    npc = cur + (wide ? 4 : 2);
    r[15] = cur + 4; // the value an instruction reads as PC
    bool run = true;
    itb = in_it();
    if (itb) {
        run = cond(itstate >> 4);
        it_advance();
    }
    if (wide) {
        uint16_t h2 = fetch16(cur + 2);
        if (run) exec32(h1, h2);
    } else if (run) exec16(h1);
    r[15] = npc;
    instrs++;
    cycles += 1 + extra;
    if (r[13] < min_sp && r[13] - ram_base < ram.size()) min_sp = r[13];
    if (cycles >= next_event) service_events();
    uint32_t o = (r[15] - flash_base) >> 1;
    if (o < bp_n) {
        if (bp[o]) break_hit = true;
        if (user_map && user_map[o]) last_user = r[15];
    }
    return (int)(cycles - c0);
}

void Cpu::run_until(uint64_t target, volatile bool *stop) {
    while (cycles < target && fault.empty() && !break_hit && !(stop && *stop)) {
        if (sleeping && !dirty) {
            uint64_t to = next_event < target ? next_event : target;
            cycles = to > cycles ? to : cycles + 1;
            if (cycles >= next_event) service_events();
            continue;
        }
        step();
    }
}

// ---- 16-bit Thumb
void Cpu::exec16(uint16_t op) {
    bool setf = !itb; // the 16-bit forms set flags only outside an IT block
    switch (op >> 12) {
    case 0x0: case 0x1: {
        int rd = op & 7, rm = (op >> 3) & 7, sh = (op >> 11) & 3;
        if (sh < 3) { // LSL / LSR / ASR #imm5
            int t, amt;
            decode_imm_shift(sh, (op >> 6) & 31, t, amt);
            bool co;
            uint32_t res = shift_c(r[rm], t, amt, co);
            r[rd] = res;
            if (setf) { nz(res); c = co; }
        } else {
            int rn = (op >> 3) & 7;
            uint32_t b = (op & 0x400) ? (uint32_t)((op >> 6) & 7) : r[(op >> 6) & 7];
            r[rd] = (op & 0x200) ? add_c(r[rn], ~b, true, setf) : add_c(r[rn], b, false, setf);
        }
        break;
    }
    case 0x2: case 0x3: {
        int rd = (op >> 8) & 7;
        uint32_t imm = op & 0xFF;
        switch ((op >> 11) & 3) {
        case 0: r[rd] = imm; if (setf) nz(imm); break;                 // MOVS
        case 1: add_c(r[rd], ~imm, true, true); break;                  // CMP
        case 2: r[rd] = add_c(r[rd], imm, false, setf); break;          // ADDS
        case 3: r[rd] = add_c(r[rd], ~imm, true, setf); break;          // SUBS
        }
        break;
    }
    case 0x4:
        if ((op >> 10) == 0x10) { // data processing
            int rd = op & 7, rm = (op >> 3) & 7;
            uint32_t a = r[rd], b = r[rm], res;
            bool co = c;
            switch ((op >> 6) & 15) {
            case 0: res = a & b; r[rd] = res; if (setf) nz(res); break;
            case 1: res = a ^ b; r[rd] = res; if (setf) nz(res); break;
            case 2: res = shift_c(a, 0, b & 0xFF, co); r[rd] = res; if (setf) { nz(res); c = co; } break;
            case 3: res = shift_c(a, 1, b & 0xFF, co); r[rd] = res; if (setf) { nz(res); c = co; } break;
            case 4: res = shift_c(a, 2, b & 0xFF, co); r[rd] = res; if (setf) { nz(res); c = co; } break;
            case 5: r[rd] = add_c(a, b, c, setf); break;
            case 6: r[rd] = add_c(a, ~b, c, setf); break;
            case 7: res = shift_c(a, 3, b & 0xFF, co); r[rd] = res; if (setf) { nz(res); c = co; } break;
            case 8: nz(a & b); break;                                   // TST
            case 9: r[rd] = add_c(~b, 0, true, setf); break;            // RSBS (NEG)
            case 10: add_c(a, ~b, true, true); break;                   // CMP
            case 11: add_c(a, b, false, true); break;                   // CMN
            case 12: res = a | b; r[rd] = res; if (setf) nz(res); break;
            case 13: res = a * b; r[rd] = res; if (setf) nz(res); break;
            case 14: res = a & ~b; r[rd] = res; if (setf) nz(res); break;
            default: res = ~b; r[rd] = res; if (setf) nz(res); break;
            }
        } else if ((op >> 10) == 0x11) { // special data, branch and exchange
            int rd = (op & 7) | ((op >> 4) & 8), rm = (op >> 3) & 15;
            uint32_t b = r[rm];
            switch ((op >> 8) & 3) {
            case 0: { // ADD (high registers)
                uint32_t res = r[rd] + b;
                if (rd == 15) branch(res); else if (rd == 13) set_sp(res); else r[rd] = res;
                break;
            }
            case 1: add_c(r[rd], ~b, true, true); break; // CMP
            case 2: if (rd == 15) branch(b); else if (rd == 13) set_sp(b); else r[rd] = b; break; // MOV
            default:
                if (op & 0x80) { uint32_t t = b; r[14] = (cur + 2) | 1; if (!(t & 1)) { take_fault("BLX to ARM state"); break; } branch(t); } // BLX
                else bx(b);
            }
        } else { // LDR literal
            uint32_t a = ((cur + 4) & ~3u) + (op & 0xFF) * 4;
            r[(op >> 8) & 7] = read(a, 4);
            extra += 1;
        }
        break;
    case 0x5: { // load / store, register offset
        int rt = op & 7, rn = (op >> 3) & 7, rm = (op >> 6) & 7;
        uint32_t a = r[rn] + r[rm];
        switch ((op >> 9) & 7) {
        case 0: ldst(false, 4, false, rt, a); break;
        case 1: ldst(false, 2, false, rt, a); break;
        case 2: ldst(false, 1, false, rt, a); break;
        case 3: ldst(true, 1, true, rt, a); break;
        case 4: ldst(true, 4, false, rt, a); break;
        case 5: ldst(true, 2, false, rt, a); break;
        case 6: ldst(true, 1, false, rt, a); break;
        default: ldst(true, 2, true, rt, a); break;
        }
        break;
    }
    case 0x6: case 0x7: { // LDR/STR (B) immediate
        int rt = op & 7, rn = (op >> 3) & 7, imm = (op >> 6) & 31;
        bool byte = op & 0x1000, load = op & 0x800;
        ldst(load, byte ? 1 : 4, false, rt, r[rn] + (byte ? imm : imm * 4));
        break;
    }
    case 0x8: { // LDRH/STRH immediate
        int rt = op & 7, rn = (op >> 3) & 7, imm = (op >> 6) & 31;
        ldst(op & 0x800, 2, false, rt, r[rn] + imm * 2);
        break;
    }
    case 0x9: // SP-relative
        ldst(op & 0x800, 4, false, (op >> 8) & 7, r[13] + (op & 0xFF) * 4);
        break;
    case 0xA: // ADR / ADD rd, SP, #imm
        r[(op >> 8) & 7] = (op & 0x800) ? r[13] + (op & 0xFF) * 4 : ((cur + 4) & ~3u) + (op & 0xFF) * 4;
        break;
    case 0xB:
        switch ((op >> 8) & 15) {
        case 0x0:
            if (op & 0x80) set_sp(r[13] - (op & 0x7F) * 4); else set_sp(r[13] + (op & 0x7F) * 4);
            break;
        case 0x1: case 0x3: case 0x9: case 0xB: { // CBZ / CBNZ
            if (profile == V6M) { undefined(); break; }
            int rn = op & 7;
            uint32_t off = ((op >> 3) & 31) * 2 | ((op >> 9) & 1) * 64;
            bool nonzero = op & 0x800;
            if ((r[rn] != 0) == nonzero) branch(cur + 4 + off);
            break;
        }
        case 0x2: {
            int rd = op & 7, rm = (op >> 3) & 7;
            uint32_t m = r[rm];
            switch ((op >> 6) & 3) {
            case 0: r[rd] = (uint32_t)(int16_t)m; break;
            case 1: r[rd] = (uint32_t)(int8_t)m; break;
            case 2: r[rd] = m & 0xFFFF; break;
            default: r[rd] = m & 0xFF; break;
            }
            break;
        }
        case 0x4: case 0x5: { // PUSH
            uint32_t list = (op & 0xFF) | ((op & 0x100) ? 0x4000 : 0);
            stm(13, list, true, true);
            break;
        }
        case 0x6:
            if ((op & 0xFFE8) == 0xB660) { // CPSIE / CPSID
                bool dis = op & 0x10;
                if (op & 2) primask = dis;
                if ((op & 1) && profile == V7M) faultmask = dis;
                dirty = true;
            } else undefined();
            break;
        case 0xA: {
            int rd = op & 7, rm = (op >> 3) & 7;
            uint32_t m = r[rm];
            switch ((op >> 6) & 3) {
            case 0: r[rd] = __builtin_bswap32(m); break;
            case 1: r[rd] = ((m >> 8) & 0x00FF00FF) | ((m << 8) & 0xFF00FF00); break;
            case 3: r[rd] = (uint32_t)(int16_t)(((m >> 8) & 0xFF) | ((m & 0xFF) << 8)); break;
            default: undefined();
            }
            break;
        }
        case 0xC: case 0xD: { // POP
            uint32_t list = (op & 0xFF) | ((op & 0x100) ? 0x8000 : 0);
            ldm(13, list, true, false);
            break;
        }
        case 0xE: { // BKPT
            char b[64];
            snprintf(b, sizeof b, "BKPT #%d at 0x%08X", op & 0xFF, cur);
            fault = b;
            npc = cur;
            break;
        }
        case 0xF:
            if (op & 0xF) { // IT
                if (profile == V6M) { undefined(); break; }
                itstate = (uint8_t)(op & 0xFF);
            } else { // hints
                switch ((op >> 4) & 15) {
                case 1: break;                                      // YIELD
                case 2: if (event_reg) event_reg = false; else sleeping = true; dirty = true; break; // WFE
                case 3: sleeping = true; dirty = true; break;       // WFI
                case 4: event_reg = true; break;                    // SEV
                default: break;                                     // NOP
                }
            }
            break;
        default: undefined();
        }
        break;
    case 0xC: { // LDM / STM
        int rn = (op >> 8) & 7;
        uint32_t list = op & 0xFF;
        if (op & 0x800) ldm(rn, list, !(list & (1u << rn)), false);
        else stm(rn, list, true, false);
        break;
    }
    case 0xD: {
        int cc = (op >> 8) & 15;
        if (cc == 15) { pend[EXC_SVCALL] = 1; dirty = true; extra = 0; npc = cur + 2; if (exc_prio(EXC_SVCALL) < exec_prio()) enter(EXC_SVCALL); else take_fault("SVC with priority masked"); break; }
        if (cc == 14) { undefined(); break; }
        if (cond(cc)) branch(cur + 4 + (uint32_t)(sext(op & 0xFF, 8) * 2));
        break;
    }
    case 0xE:
        branch(cur + 4 + (uint32_t)(sext(op & 0x7FF, 11) * 2));
        break;
    default: undefined();
    }
}

// ---- 32-bit Thumb-2
void Cpu::exec32(uint16_t h1, uint16_t h2) {
    int op1 = (h1 >> 11) & 3;
    // ARMv6-M: BL, MSR, MRS, DMB, DSB, ISB only
    if (op1 == 2 && (h2 & 0x8000)) {
        int op = (h1 >> 4) & 0x7F, o1 = (h2 >> 12) & 7;
        if ((o1 & 5) == 5 || (o1 & 5) == 1) { // BL (o1 = 1x1) or B.W (0x1)
            uint32_t s = (h1 >> 10) & 1, j1 = (h2 >> 13) & 1, j2 = (h2 >> 11) & 1;
            uint32_t i1 = !(j1 ^ s), i2 = !(j2 ^ s);
            uint32_t imm = s << 24 | i1 << 23 | i2 << 22 | (uint32_t)(h1 & 0x3FF) << 12 | (uint32_t)(h2 & 0x7FF) << 1;
            int32_t off = sext(imm, 25);
            if (o1 & 4) { r[14] = (cur + 4) | 1; branch(cur + 4 + off); extra += 1; }
            else { if (profile == V6M) { undefined(); return; } branch(cur + 4 + off); }
            return;
        }
        if ((o1 & 5) == 0) {
            if ((op & 0x38) != 0x38) { // B<cond>.W
                if (profile == V6M) { undefined(); return; }
                uint32_t s = (h1 >> 10) & 1, j1 = (h2 >> 13) & 1, j2 = (h2 >> 11) & 1;
                uint32_t imm = s << 20 | j2 << 19 | j1 << 18 | (uint32_t)(h1 & 0x3F) << 12 | (uint32_t)(h2 & 0x7FF) << 1;
                if (cond((h1 >> 6) & 15)) branch(cur + 4 + sext(imm, 21));
                return;
            }
            if ((op & 0x7E) == 0x38) { write_sysreg(h2 & 0xFF, r[h1 & 15], (h2 >> 10) & 3); return; } // MSR
            if ((op & 0x7E) == 0x3E) { r[(h2 >> 8) & 15] = read_sysreg(h2 & 0xFF); return; }     // MRS
            if (op == 0x3A) { // hints
                if (profile == V6M) { undefined(); return; }
                switch (h2 & 0xFF) {
                case 2: if (event_reg) event_reg = false; else sleeping = true; dirty = true; break;
                case 3: sleeping = true; dirty = true; break;
                case 4: event_reg = true; break;
                default: break;
                }
                return;
            }
            if (op == 0x3B) { // CLREX, DSB, DMB, ISB
                if (((h2 >> 4) & 15) == 2) excl_addr = 0xFFFFFFFF;
                return;
            }
        }
        if (op == 0x7F && o1 == 2) { undefined(); return; } // UDF.W
        undefined();
        return;
    }
    if (profile == V6M) { undefined(); return; }

    if (op1 == 1) {
        if ((h1 & 0x0640) == 0x0000) { // load / store multiple
            int op = (h1 >> 7) & 3, rn = h1 & 15;
            bool w = h1 & 0x20, l = h1 & 0x10;
            uint32_t list = h2 & 0xDFFF;
            if (op == 1) { if (l) ldm(rn, list, w, false); else stm(rn, list, w, false); }
            else if (op == 2) { if (l) ldm(rn, list, w, true); else stm(rn, list, w, true); }
            else undefined();
            return;
        }
        if ((h1 & 0x0640) == 0x0040) { // load/store dual, exclusive, table branch
            int o1 = (h1 >> 7) & 3, o2 = (h1 >> 4) & 3, o3 = (h2 >> 4) & 15;
            int rn = h1 & 15, rt = (h2 >> 12) & 15, rd = (h2 >> 8) & 15;
            uint32_t base = rn == 15 ? (cur + 4) & ~3u : r[rn];
            if (o1 == 0 && o2 == 0) { // STREX
                uint32_t a = base + (h2 & 0xFF) * 4;
                if (excl_addr == a) { write(a, r[rt], 4); r[rd] = 0; } else r[rd] = 1;
                excl_addr = 0xFFFFFFFF;
                return;
            }
            if (o1 == 0 && o2 == 1) { uint32_t a = base + (h2 & 0xFF) * 4; r[rt] = read(a, 4); excl_addr = a; return; } // LDREX
            if ((o1 & 2) || (o2 & 2)) { // LDRD / STRD
                bool p = h1 & 0x100, u = h1 & 0x80, w = h1 & 0x20, l = h1 & 0x10;
                uint32_t off = (h2 & 0xFF) * 4;
                uint32_t addr = u ? base + off : base - off;
                uint32_t a = p ? addr : base;
                int rt2 = rd;
                if (l) { uint32_t v0 = read(a, 4), v1 = read(a + 4, 4); r[rt] = v0; r[rt2] = v1; }
                else { write(a, r[rt], 4); write(a + 4, r[rt2], 4); }
                if (w) r[rn] = addr;
                extra += 2;
                return;
            }
            if (o1 == 1 && o2 == 0) { // STREXB / STREXH
                int rd2 = h2 & 15, size = o3 == 4 ? 1 : 2;
                if (excl_addr == base) { write(base, r[rt], size); r[rd2] = 0; } else r[rd2] = 1;
                excl_addr = 0xFFFFFFFF;
                return;
            }
            if (o1 == 1 && o2 == 1) {
                int rm = h2 & 15;
                if (o3 == 0 || o3 == 1) { // TBB / TBH
                    uint32_t off = o3 ? read(base + r[rm] * 2, 2) : read(base + r[rm], 1);
                    branch(cur + 4 + off * 2);
                    extra += 1;
                    return;
                }
                if (o3 == 4 || o3 == 5) { r[rt] = read(base, o3 == 4 ? 1 : 2); excl_addr = base; return; } // LDREXB / H
            }
            undefined();
            return;
        }
        if ((h1 & 0x0600) == 0x0200) { // data processing, shifted register
            int opc = (h1 >> 5) & 15, rn = h1 & 15, rd = (h2 >> 8) & 15, rm = h2 & 15;
            bool s = h1 & 0x10;
            int t, amt;
            decode_imm_shift((h2 >> 4) & 3, ((h2 >> 12) & 7) << 2 | ((h2 >> 6) & 3), t, amt);
            bool co;
            uint32_t b = shift_c(r[rm], t, amt, co);
            if (opc == 6) { undefined(); return; } // PKHBT (not ARMv7-M)
            uint32_t a = rn == 15 ? 0 : r[rn];
            if (rn == 15 && opc == 2) a = 0;      // MOV / shift aliases: ORR with Rn = PC
            if (rn == 15 && opc == 3) a = 0;      // MVN: ORN with Rn = PC
            dp(opc, rd, a, b, s, co);
            return;
        }
        undefined(); // coprocessor
        return;
    }
    if (op1 == 2) {
        int rd = (h2 >> 8) & 15, rn = h1 & 15;
        uint32_t imm12 = (uint32_t)((h1 >> 10) & 1) << 11 | (uint32_t)((h2 >> 12) & 7) << 8 | (h2 & 0xFF);
        if (!(h1 & 0x200)) { // modified immediate
            int opc = (h1 >> 5) & 15;
            bool s = h1 & 0x10, co;
            uint32_t b = expand_imm_c(imm12, co);
            uint32_t a = (rn == 15 && (opc == 2 || opc == 3)) ? 0 : r[rn];
            dp(opc, rd, a, b, s, co);
            return;
        }
        int op = (h1 >> 4) & 31;
        int lsb = ((h2 >> 12) & 7) << 2 | ((h2 >> 6) & 3);
        switch (op) {
        case 0: { uint32_t a = rn == 15 ? (cur + 4) & ~3u : r[rn]; uint32_t res = a + imm12; if (rd == 13) set_sp(res); else r[rd] = res; return; } // ADDW / ADR
        case 10: { uint32_t a = rn == 15 ? (cur + 4) & ~3u : r[rn]; uint32_t res = a - imm12; if (rd == 13) set_sp(res); else r[rd] = res; return; } // SUBW / ADR
        case 4: r[rd] = (uint32_t)(h1 & 15) << 12 | imm12; return;                                            // MOVW
        case 12: r[rd] = (r[rd] & 0xFFFF) | ((uint32_t)(h1 & 15) << 12 | imm12) << 16; return;               // MOVT
        case 16: case 18: case 24: case 26: { // SSAT / USAT
            bool uns = op >= 24;
            int sat = h2 & 31; // USAT: 0..31 bits; SSAT: sat + 1 bits
            int t = (h1 & 0x20) ? 2 : 0, amt = lsb;
            if (t == 2 && amt == 0) amt = 32;
            bool co;
            int64_t val = (int32_t)shift_c(r[rn], t, amt, co);
            int64_t lo = uns ? 0 : -((int64_t)1 << sat), hi = uns ? ((int64_t)1 << sat) - 1 : ((int64_t)1 << sat) - 1;
            int64_t res = val < lo ? lo : val > hi ? hi : val;
            if (res != val) q = true;
            r[rd] = (uint32_t)res;
            return;
        }
        case 20: case 28: { // SBFX / UBFX
            int width = (h2 & 31) + 1;
            uint32_t f = width >= 32 ? r[rn] >> lsb : (r[rn] >> lsb) & ((1u << width) - 1);
            if (op == 20 && width < 32) f = (uint32_t)sext(f, width);
            r[rd] = f;
            return;
        }
        case 22: { // BFI / BFC
            int msb = h2 & 31;
            if (msb < lsb) { undefined(); return; }
            int width = msb - lsb + 1;
            uint32_t mask = (width >= 32 ? 0xFFFFFFFF : ((1u << width) - 1)) << lsb;
            uint32_t src = rn == 15 ? 0 : r[rn] << lsb;
            r[rd] = (r[rd] & ~mask) | (src & mask);
            return;
        }
        }
        undefined();
        return;
    }
    // op1 == 3
    int rt = (h2 >> 12) & 15, rn = h1 & 15;
    int hi7 = (h1 >> 4) & 0x7F; // bits 10..4
    {
        if ((hi7 & 0x60) == 0x00) { // single loads and stores (bits 10:9 = 00)
            bool load = h1 & 0x10, sign = h1 & 0x100, imm12f = h1 & 0x80;
            int sz = (h1 >> 5) & 3;
            if (sz == 3) { undefined(); return; }
            int size = 1 << sz;
            if (!load && sign) { undefined(); return; }
            if (load && rt == 15 && size < 4) { extra += 1; return; } // PLD / PLI hints
            uint32_t addr;
            if (rn == 15) { // literal (loads only)
                if (!load) { undefined(); return; }
                uint32_t base = (cur + 4) & ~3u, off = h2 & 0xFFF;
                addr = (h1 & 0x80) ? base + off : base - off;
                ldst(true, size, sign, rt, addr);
                return;
            }
            if (imm12f) { ldst(load, size, sign, rt, r[rn] + (h2 & 0xFFF)); return; }
            if (h2 & 0x800) { // imm8 with P/U/W (and T: unprivileged, run as normal)
                bool p = h2 & 0x400, u = h2 & 0x200, w = h2 & 0x100;
                uint32_t off = h2 & 0xFF;
                uint32_t a = u ? r[rn] + off : r[rn] - off;
                uint32_t ea = p ? a : r[rn];
                if (w && rn == rt && load) { ldst(true, size, sign, rt, ea); return; }
                if (load) {
                    uint32_t val = read(ea, size);
                    if (sign) val = size == 1 ? (uint32_t)(int8_t)val : (uint32_t)(int16_t)val;
                    if (w) { if (rn == 13) set_sp(a); else r[rn] = a; }
                    if (rt == 15) load_pc(val); else if (rt == 13) set_sp(val); else r[rt] = val;
                    extra += 1;
                } else {
                    write(ea, r[rt], size);
                    if (w) { if (rn == 13) set_sp(a); else r[rn] = a; }
                    extra += 1;
                }
                return;
            }
            if ((h2 & 0xFC0) == 0) { // register offset, LSL #0..3
                uint32_t a = r[rn] + (r[h2 & 15] << ((h2 >> 4) & 3));
                ldst(load, size, sign, rt, a);
                return;
            }
            undefined();
            return;
        }
    }
    if ((hi7 & 0x70) == 0x20) { // data processing (register)
        int o1 = (h1 >> 4) & 15, o2 = (h2 >> 4) & 15, rd = (h2 >> 8) & 15, rm = h2 & 15;
        if ((o1 & 8) == 0 && o2 == 0) { // LSL / LSR / ASR / ROR (register)
            bool co;
            uint32_t res = shift_c(r[rn], (o1 >> 1) & 3, r[rm] & 0xFF, co);
            r[rd] = res;
            if (o1 & 1) { nz(res); c = co; }
            return;
        }
        if ((o1 & 8) == 0 && (o2 & 8)) { // extend with rotation
            if (rn != 15) { undefined(); return; } // SXTAH etc.: DSP extension
            uint32_t m = ror32(r[rm], ((h2 >> 4) & 3) * 8);
            switch (o1) {
            case 0: r[rd] = (uint32_t)(int16_t)m; return;
            case 1: r[rd] = m & 0xFFFF; return;
            case 4: r[rd] = (uint32_t)(int8_t)m; return;
            case 5: r[rd] = m & 0xFF; return;
            }
            undefined();
            return;
        }
        if ((o1 & 0xC) == 8 && (o2 & 0xC) == 8) { // misc
            uint32_t m = r[rm];
            int k = ((o1 & 3) << 2) | (o2 & 3);
            switch (k) {
            case 0x4: r[rd] = __builtin_bswap32(m); return;
            case 0x5: r[rd] = ((m >> 8) & 0x00FF00FF) | ((m << 8) & 0xFF00FF00); return;
            case 0x6: { uint32_t x = m, o = 0; for (int i = 0; i < 32; i++) { o = (o << 1) | (x & 1); x >>= 1; } r[rd] = o; return; } // RBIT
            case 0x7: r[rd] = (uint32_t)(int16_t)(((m >> 8) & 0xFF) | ((m & 0xFF) << 8)); return;
            case 0xC: r[rd] = m ? (uint32_t)__builtin_clz(m) : 32; return;
            }
            undefined();
            return;
        }
        undefined();
        return;
    }
    if ((hi7 & 0x78) == 0x30) { // multiply, multiply accumulate
        int o1 = (h1 >> 4) & 7, o2 = (h2 >> 4) & 3, ra = (h2 >> 12) & 15, rd = (h2 >> 8) & 15, rm = h2 & 15;
        if (o1 == 0 && o2 == 0) { r[rd] = r[rn] * r[rm] + (ra == 15 ? 0 : r[ra]); return; } // MUL / MLA
        if (o1 == 0 && o2 == 1) { r[rd] = r[ra] - r[rn] * r[rm]; return; }                   // MLS
        undefined();
        return;
    }
    if ((hi7 & 0x78) == 0x38) { // long multiply, divide
        int o1 = (h1 >> 4) & 7, o2 = (h2 >> 4) & 15, lo = (h2 >> 12) & 15, hi = (h2 >> 8) & 15, rm = h2 & 15;
        uint32_t a = r[rn], b = r[rm];
        switch (o1) {
        case 0: if (o2 == 0) { int64_t p = (int64_t)(int32_t)a * (int32_t)b; r[lo] = (uint32_t)p; r[hi] = (uint32_t)(p >> 32); extra += 2; return; } break;
        case 1: if (o2 == 15) { r[hi] = b == 0 ? 0 : (a == 0x80000000 && b == 0xFFFFFFFF) ? a : (uint32_t)((int32_t)a / (int32_t)b); extra += 6; return; } break;
        case 2: if (o2 == 0) { uint64_t p = (uint64_t)a * b; r[lo] = (uint32_t)p; r[hi] = (uint32_t)(p >> 32); extra += 2; return; } break;
        case 3: if (o2 == 15) { r[hi] = b == 0 ? 0 : a / b; extra += 6; return; } break;
        case 4: if (o2 == 0) { int64_t acc = (int64_t)((uint64_t)r[hi] << 32 | r[lo]); acc += (int64_t)(int32_t)a * (int32_t)b; r[lo] = (uint32_t)acc; r[hi] = (uint32_t)((uint64_t)acc >> 32); extra += 3; return; } break;
        case 6: if (o2 == 0) { uint64_t acc = (uint64_t)r[hi] << 32 | r[lo]; acc += (uint64_t)a * b; r[lo] = (uint32_t)acc; r[hi] = (uint32_t)(acc >> 32); extra += 3; return; } break;
        }
        undefined();
        return;
    }
    undefined();
}

} // namespace arm
} // namespace arduinoemu
