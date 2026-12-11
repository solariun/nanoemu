// arduinoEmu - tests of the Cortex-M core alone (no chip): small Thumb / Thumb-2 programs (tests/thumb_cases.h,
// assembled by tools/gen_thumb_tests.py) run on the library's arm::Cpu over a bus of flash and SRAM; each must
// end on its BKPT with the registers, flags and memory given. Then the disassembler's text for a few encodings.
#include "arduinoemu/arm_cpu.h"

#include <cstdio>
#include <cstring>
#include <string>

using arduinoemu::arm::Bus;
using arduinoemu::arm::Cpu;

struct RegVal { int reg; uint32_t val; };
struct MemVal { uint32_t addr, val; };
struct ThumbCase {
    const char *name;
    bool v7m;
    const uint8_t *code;
    size_t size;
    int nstart;
    RegVal start[8];
    int nwant;
    RegVal want[10];
    const char *flags;     // the NZCVQ flags set at the end, the others clear (0: not checked)
    int nmem;
    MemVal mem[4];
    int ipsr;              // -1: not checked
    const char *stop;      // how the run ends (a prefix of the core's fault text)
};
struct DisasmCase { uint8_t bytes[4]; int size; const char *text; };

#include "thumb_cases.h"

static const uint32_t RAM_BASE = 0x20000000, RAM_SIZE = 0x10000, FLASH_SIZE = 0x1000;
static const int NUM_IRQS = 32, PRIO_BITS = 2;
static const uint64_t MAX_CYCLES = 100000;

// flash and SRAM live in the core; nothing else answers
class NullBus : public Bus {
public:
    uint32_t read(uint32_t, int) override { return 0; }
    void write(uint32_t, uint32_t, int) override {}
    void service(uint64_t) override {}
};

static int checks = 0, failures = 0;
static void check(bool ok, const std::string &what, const std::string &detail = std::string()) {
    checks++;
    if (!ok) failures++;
    printf("%s  %s%s%s\n", ok ? "PASS" : "FAIL", what.c_str(), detail.empty() ? "" : "  -- ", detail.c_str());
}

static std::string flags_of(const Cpu &c) {
    std::string f;
    if (c.n) f += 'N';
    if (c.z) f += 'Z';
    if (c.c) f += 'C';
    if (c.v) f += 'V';
    if (c.q) f += 'Q';
    return f;
}

static void run_case(const ThumbCase &t) {
    NullBus bus;
    Cpu cpu(bus, t.v7m ? arduinoemu::arm::V7M : arduinoemu::arm::V6M, NUM_IRQS, PRIO_BITS);
    cpu.flash.assign(FLASH_SIZE, 0xFF);
    memcpy(&cpu.flash[0], t.code, t.size);
    cpu.ram.assign(RAM_SIZE, 0);
    cpu.ram_base = RAM_BASE;
    cpu.touched.assign(RAM_SIZE, 0);
    cpu.wmark.assign(RAM_SIZE, 0);
    cpu.reset();
    for (int i = 0; i < t.nstart; i++) cpu.r[t.start[i].reg] = t.start[i].val;
    cpu.run_until(MAX_CYCLES);
    std::string why;
    if (cpu.fault.compare(0, strlen(t.stop), t.stop) != 0) why += "stopped: " + cpu.fault + " ";
    for (int i = 0; i < t.nwant; i++)
        if (cpu.r[t.want[i].reg] != t.want[i].val) {
            char b[96];
            snprintf(b, sizeof b, "r%d=0x%08X want 0x%08X ", t.want[i].reg, cpu.r[t.want[i].reg], t.want[i].val);
            why += b;
        }
    if (t.flags && flags_of(cpu) != t.flags) why += "flags " + flags_of(cpu) + " want " + t.flags + " ";
    for (int i = 0; i < t.nmem; i++) {
        uint32_t v = cpu.read(t.mem[i].addr, 4);
        if (v != t.mem[i].val) {
            char b[96];
            snprintf(b, sizeof b, "[0x%08X]=0x%08X want 0x%08X ", t.mem[i].addr, v, t.mem[i].val);
            why += b;
        }
    }
    if (t.ipsr >= 0 && (int)cpu.ipsr != t.ipsr) why += "ipsr " + std::to_string(cpu.ipsr) + " ";
    check(why.empty(), std::string(t.v7m ? "M3  " : "M0+ ") + t.name, why);
}

static void run_disasm(const DisasmCase &d) {
    NullBus bus;
    Cpu cpu(bus, arduinoemu::arm::V7M, NUM_IRQS, PRIO_BITS);
    cpu.flash.assign(FLASH_SIZE, 0xFF);
    memcpy(&cpu.flash[0], d.bytes, d.size);
    std::string out;
    int n = arduinoemu::arm::disasm_thumb(cpu, 0, out);
    check(out == d.text && n == d.size, std::string("disasm: ") + d.text, out);
}

int main() {
    for (size_t i = 0; i < sizeof CASES / sizeof CASES[0]; i++) run_case(CASES[i]);
    for (size_t i = 0; i < sizeof DISASM / sizeof DISASM[0]; i++) run_disasm(DISASM[i]);
    printf("%d checks, %d failures\n", checks, failures);
    return failures ? 1 : 0;
}
