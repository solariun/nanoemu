// arduinoEmu - malformed inputs (spec §8.6). Each one once crashed, hung or exhausted memory in a loader; each must
// now end with a bounded result. The ELF files come from tools/gen_hostile.py; the DWARF cases are built here.
// Run under AddressSanitizer / UndefinedBehaviorSanitizer for the full proof (README "Build").
#include "arduinoemu/machine.h"
#include "arduinoemu/debug_info.h"
#include "arduinoemu/dwarf.h"
#include "arduinoemu/util.h"
#include <cstdio>
#include <string>
#include <vector>

using namespace arduinoemu;
using arduinoemu::detail::strf;

static int checks = 0, failures = 0;
static void check(bool ok, const std::string &name, const std::string &detail = "") {
    checks++;
    if (!ok) failures++;
    printf("%s  %s%s%s\n", ok ? "PASS" : "FAIL", name.c_str(), detail.empty() ? "" : "  -- ", detail.c_str());
}

static const char *const DIR = "tests/hostile/";
static const uint32_t ZERO_SKETCH = 0x2000;
static const uint32_t ZERO_FLASH = 0x40000, ZERO_RAM_LO = 0x20000000, ZERO_RAM_HI = 0x20008000;
static const size_t MAX_SANE_LOAD = 16u << 20;

static size_t load_bytes(const std::vector<Segment> &segs) {
    size_t n = 0;
    for (size_t i = 0; i < segs.size(); i++) n += segs[i].data.size();
    return n;
}

static void firmware_files() {
    std::vector<Segment> segs;
    std::string err;
    bool ok = read_firmware(std::string(DIR) + "fw_phes0.elf", ZERO_SKETCH, segs, err);
    check(ok && load_bytes(segs) == 0, "ELF: program headers of size 0 (65535 overlapping copies) load nothing",
          strf("%zu bytes", load_bytes(segs)));
    segs.clear();
    ok = read_firmware(std::string(DIR) + "fw_manyload.elf", ZERO_SKETCH, segs, err);
    check(!ok && load_bytes(segs) <= MAX_SANE_LOAD, "ELF: 600 segments of the whole file are refused", err);
    segs.clear();
    ok = read_firmware(std::string(DIR) + "fw_secpast.elf", ZERO_SKETCH, segs, err);
    check(ok && load_bytes(segs) <= 4096, "ELF: a segment and a section past the end of the file are clipped to it",
          strf("%zu bytes", load_bytes(segs)));
}

static void debug_files() {
    const char *names[] = {"dbg_nobits.elf", "dbg_lineloop.elf", "dbg_v5nf0.elf"};
    const char *what[] = {"a NOBITS .debug_line with a wild offset", "a line program whose length wraps the pointer",
                          "a DWARF 5 line header with no entry format and 2^62 entries"};
    for (size_t i = 0; i < sizeof names / sizeof names[0]; i++) {
        DebugInfo d;
        std::string err;
        d.load(std::string(DIR) + names[i], err, 0, ZERO_FLASH, ZERO_RAM_LO, ZERO_RAM_HI);
        check(d.rows.empty(), std::string("debug info: ") + what[i] + " gives no lines");
    }
}

// ---- in-memory DWARF: one compile unit of version `ver` around `dies`, with its abbreviations
typedef std::vector<uint8_t> Bytes;
static void put32(Bytes &b, uint32_t v) { for (int i = 0; i < 4; i++) b.push_back((uint8_t)(v >> (8 * i))); }
static void put16(Bytes &b, uint32_t v) { b.push_back((uint8_t)v); b.push_back((uint8_t)(v >> 8)); }
static const uint32_t CU_HEADER = 11;   // DWARF 2-4: length 4, version 2, abbrev offset 4, address size 1
static const uint8_t ADDR_SIZE = 4;
static Bytes unit(int ver, const Bytes &dies) {
    Bytes b;
    put32(b, (uint32_t)(dies.size() + CU_HEADER - 4));
    put16(b, (uint32_t)ver);
    put32(b, 0);
    b.push_back(ADDR_SIZE);
    b.insert(b.end(), dies.begin(), dies.end());
    return b;
}
static dwarf::Section section(const Bytes &b) {
    dwarf::Section s;
    s.data = b.empty() ? 0 : &b[0];
    s.size = (uint32_t)b.size();
    return s;
}
static void load(dwarf::Info &info, int ver, const Bytes &abbrev, const Bytes &dies, const Bytes &loc = Bytes()) {
    static Bytes none;
    static Bytes u, a, l;   // kept alive: dwarf::Info points into them
    u = unit(ver, dies);
    a = abbrev;
    l = loc;
    info.load(section(u), section(a), section(none), section(none), section(l), section(none), section(none), section(none));
}

static void dwarf_cases() {
    // a subprogram (low_pc, high_pc) holding a variable whose location is a block4 of length 0xFFFFFFF0
    const uint8_t sub_var_block4[] = {1, 0x2e, 1, 0x11, 0x01, 0x12, 0x01, 0, 0, 2, 0x34, 0, 0x03, 0x08, 0x02, 0x04, 0, 0, 0};
    const uint8_t sub_var_loc[] = {1, 0x2e, 1, 0x11, 0x01, 0x12, 0x01, 0, 0, 2, 0x34, 0, 0x03, 0x08, 0x02, 0x06, 0, 0, 0};
    {
        dwarf::Info info;
        Bytes dies(1, 1);
        put32(dies, 0x100); put32(dies, 0x200);
        dies.push_back(2); dies.push_back('x'); dies.push_back(0);
        put32(dies, 0xFFFFFFF0); dies.push_back(0x91); dies.push_back(0);
        load(info, 4, Bytes(sub_var_block4, sub_var_block4 + sizeof sub_var_block4), dies);
        check(true, "DWARF: a block attribute longer than its section is clamped");
    }
    {
        dwarf::Info info;
        Bytes dies(1, 1), loc;
        put32(dies, 0x100); put32(dies, 0x200);
        dies.push_back(2); dies.push_back('x'); dies.push_back(0); put32(dies, 0); dies.push_back(0);
        put32(loc, 0x100); put32(loc, 0x200); put16(loc, 0xFFFF);
        load(info, 3, Bytes(sub_var_loc, sub_var_loc + sizeof sub_var_loc), dies, loc);
        check(true, "DWARF: a .debug_loc entry longer than its section is clamped");
    }
    {
        const uint8_t ab[] = {1, 0x24, 0, 0x03, 0x16, 0, 0, 0};
        dwarf::Info info;
        Bytes dies(1, 1);
        dies.insert(dies.end(), 100000, 0x16);
        load(info, 4, Bytes(ab, ab + sizeof ab), dies);
        check(true, "DWARF: DW_FORM_indirect pointing to itself 100000 times does not recurse");
    }
    {
        const uint8_t ab[] = {1, 0x0f, 0, 0x49, 0x13, 0, 0, 0};   // a pointer type whose DW_AT_type is itself
        dwarf::Info info;
        Bytes dies(1, 1);
        put32(dies, CU_HEADER);
        load(info, 4, Bytes(ab, ab + sizeof ab), dies);
        bool ok = !info.types.empty();
        std::string name = ok ? info.type_name(0) : "";
        check(ok && name.size() < 256 && info.size_of(0) < 256, "DWARF: a pointer to itself has a bounded name and size", name);
    }
    {
        // 524289 base types, then a struct with a member: the member's type reference must land on the member
        const uint8_t ab[] = {1, 0x24, 0, 0, 0, 2, 0x13, 1, 0, 0, 3, 0x0d, 0, 0x49, 0x13, 0, 0, 0};
        const size_t many = 524289;
        dwarf::Info info;
        Bytes dies(many, 1);
        dies.push_back(2); dies.push_back(3); put32(dies, CU_HEADER); dies.push_back(0);
        load(info, 4, Bytes(ab, ab + sizeof ab), dies);
        bool ok = info.types.size() == many + 1 && info.types[many].members.size() == 1 && info.types[many].members[0].type == 0;
        check(ok, "DWARF: a member's type is found past 524288 types (no packed index overflow)",
              strf("%zu types", info.types.size()));
    }
}

int main() {
    firmware_files();
    debug_files();
    dwarf_cases();
    printf("%d checks, %d failures\n", checks, failures);
    return failures ? 1 : 0;
}
