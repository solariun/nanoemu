// arduinoEmu - the ARM Cortex-M core: ARMv6-M (Cortex-M0+) and ARMv7-M (Cortex-M3) Thumb / Thumb-2, with the
// System Control Space every Cortex-M has (NVIC, SysTick, SCB). A chip model (arm::Bus) supplies the memory
// map and the peripherals; the core reaches flash and SRAM directly through the regions the bus declares.
// SPDX-License-Identifier: MIT
#ifndef ARDUINOEMU_ARM_CPU_H
#define ARDUINOEMU_ARM_CPU_H

#include <cstdint>
#include <string>
#include <vector>

namespace arduinoemu {
namespace arm {

// What a chip model gives the core: its peripherals (everything that is not flash, SRAM or the SCS) and the
// timeline of their events.
class Bus {
public:
    virtual ~Bus() {}
    virtual uint32_t read(uint32_t addr, int size) = 0;          // size 1, 2 or 4
    virtual void write(uint32_t addr, uint32_t v, int size) = 0;
    // called when cycles reach the cycle the bus last asked for (Cpu::set_bus_event); does the due work
    virtual void service(uint64_t now) = 0;
    // a write to an SRAM byte marked in Cpu::wmark
    virtual void ram_watch(uint32_t addr) {}
};

enum Profile { V6M, V7M };

// Exception numbers
enum { EXC_RESET = 1, EXC_NMI = 2, EXC_HARDFAULT = 3, EXC_MEMMANAGE = 4, EXC_BUSFAULT = 5, EXC_USAGEFAULT = 6,
       EXC_SVCALL = 11, EXC_DEBUGMON = 12, EXC_PENDSV = 14, EXC_SYSTICK = 15, EXC_IRQ0 = 16 };

class Cpu {
public:
    Cpu(Bus &bus, Profile profile, int num_irqs, int prio_bits);

    // ---- architectural state
    uint32_t r[16];                 // r13 is the active stack pointer; the other one is in msp / psp
    bool n = false, z = false, c = false, v = false, q = false;
    uint8_t itstate = 0;            // IT block state (ITSTATE<7:0>)
    uint32_t msp = 0, psp = 0;      // the banked stack pointers (the active one is r[13])
    uint32_t primask = 0, faultmask = 0, basepri = 0, control = 0;
    uint32_t ipsr = 0;              // the exception being handled (0 = thread mode)
    bool sleeping = false, event_reg = false;
    uint64_t cycles = 0, instrs = 0;
    std::string fault;              // set when the core stops on its own (lockup, BKPT, unknown instruction)

    // ---- memory the core reaches directly
    std::vector<uint8_t> flash;     // from flash_base
    uint32_t flash_base = 0;
    std::vector<uint8_t> ram;       // from ram_base
    uint32_t ram_base = 0x20000000;
    std::vector<uint8_t> touched;   // per SRAM byte: written since reset
    std::vector<uint8_t> wmark;     // per SRAM byte: a write calls Bus::ram_watch
    uint32_t min_sp = 0xFFFFFFFF;   // lowest SP seen (stack peak)

    // ---- the System Control Space
    Profile profile;
    int num_irqs, prio_bits;
    uint32_t vtor = 0;
    uint32_t aircr_prigroup = 0, scr = 0, ccr = 0x200, shcsr = 0, cfsr = 0, hfsr = 0;
    uint32_t st_csr = 0, st_rvr = 0;  // SysTick control and reload
    uint32_t st_calib = 0;
    std::vector<uint8_t> pend, act, en, line, prio; // per exception number
    std::vector<uint64_t> exc_count;
    int last_exc = 0;

    void reset();                   // loads SP and PC from the vector table at vtor
    int step();                     // one instruction (or exception entry, or a sleep until the next event)
    void run_until(uint64_t target, volatile bool *stop = 0);

    uint32_t pc() const { return r[15]; }   // the address of the next instruction
    uint32_t xpsr() const;
    void set_irq_line(int irq, bool level);  // a peripheral's interrupt request (level)
    void pend_exc(int exc) { pend[exc] = 1; dirty = true; }
    void set_bus_event(uint64_t at) { bus_next = at; next_event = at < st_next ? at : st_next; }
    uint32_t systick_value() const;
    const uint8_t *bp = 0;          // per halfword of flash: a breakpoint (the owner's array)
    uint32_t bp_n = 0;
    bool break_hit = false;
    const uint8_t *user_map = 0;    // per halfword of flash: user code (the debugger's)
    int64_t last_user = -1;         // the last user-code address run
    bool reset_req = false;         // AIRCR.SYSRESETREQ: the chip model resets

    // memory as the program sees it (SCS included); used by the debugger and the tests
    uint32_t read(uint32_t a, int size);
    void write(uint32_t a, uint32_t v, int size);
    uint8_t peek(uint32_t a) const; // no side effects: flash, SRAM only (else 0)

private:
    Bus &bus;
    bool dirty = true;              // exceptions to re-evaluate before the next instruction
    uint64_t st_base = 0;           // SysTick: the cycle CVR was last loaded with st_start
    uint32_t st_start = 0;
    uint64_t st_next = UINT64_MAX, bus_next = UINT64_MAX, next_event = UINT64_MAX;
    uint32_t excl_addr = 0xFFFFFFFF;// LDREX monitor
    int extra = 0;                  // cycles added by the instruction being run
    bool itb = false;               // the instruction being run is inside an IT block

    uint16_t fetch16(uint32_t a);
    uint32_t scs_read(uint32_t a);
    void scs_write(uint32_t a, uint32_t v);
    void st_reload(uint32_t value);
    void st_schedule();
    void service_events();

    // helpers
    bool cond(int c) const;
    bool in_it() const { return (itstate & 0xF) != 0; }
    void it_advance();
    uint32_t cur = 0, npc = 0;      // the instruction being run, and the address of the next one
    void branch(uint32_t a) { npc = a & ~1u; extra += profile == V6M ? 1 : 2; }
    void bx(uint32_t a);            // interworking / exception return
    void load_pc(uint32_t a) { bx(a); }
    void set_sp(uint32_t v);
    void nz(uint32_t res) { n = res >> 31; z = res == 0; }
    uint32_t add_c(uint32_t a, uint32_t b, bool cin, bool setf);
    uint32_t shift_c(uint32_t v, int type, int amount, bool &cout) const;
    uint32_t expand_imm_c(uint32_t imm12, bool &cout) const;
    void exec16(uint16_t op);
    void exec32(uint16_t h1, uint16_t h2);
    void dp(int opc, int rd, uint32_t a, uint32_t b, bool setf, bool cout);
    void ldst(bool load, int size, bool sign, int rt, uint32_t addr);
    void ldm(int rn, uint32_t list, bool wb, bool db);
    void stm(int rn, uint32_t list, bool wb, bool db);
    void undefined();
    void take_fault(const char *why);

    // exceptions
    int exc_prio(int e) const;
    int exec_prio() const;
    void check_exceptions();
    void enter(int e);
    void exc_return(uint32_t exc_ret);
    uint32_t read_sysreg(int sysm) const;
    void write_sysreg(int sysm, uint32_t v, int mask);
};

// Thumb disassembly of the instruction at a (returns its length, 2 or 4)
int disasm_thumb(Cpu &cpu, uint32_t a, std::string &out);

} // namespace arm
} // namespace arduinoemu

#endif
