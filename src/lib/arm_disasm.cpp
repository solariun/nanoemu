// arduinoEmu - Thumb / Thumb-2 disassembly (UAL syntax) for the debugger's CODE panel.
// SPDX-License-Identifier: MIT
#include "arduinoemu/arm_cpu.h"

#include <cstdarg>
#include <cstdio>

namespace arduinoemu {
namespace arm {

static const char *const REG[16] = {"r0", "r1", "r2", "r3", "r4", "r5", "r6", "r7", "r8", "r9", "r10", "r11", "r12", "sp", "lr", "pc"};
static const char *const CC[16] = {"eq", "ne", "cs", "cc", "mi", "pl", "vs", "vc", "hi", "ls", "ge", "lt", "gt", "le", "", ""};
static const char *const SHIFT[4] = {"lsl", "lsr", "asr", "ror"};

static std::string f(const char *fm, ...) __attribute__((format(printf, 1, 2)));
static std::string f(const char *fm, ...) {
    char b[160];
    va_list ap;
    va_start(ap, fm);
    vsnprintf(b, sizeof b, fm, ap);
    va_end(ap);
    return b;
}
static int32_t sx(uint32_t v, int n) { uint32_t m = 1u << (n - 1); return (int32_t)((v ^ m) - m); }
static std::string reglist(uint32_t l) {
    std::string s = "{";
    for (int i = 0; i < 16; i++)
        if (l & (1u << i)) { if (s.size() > 1) s += ", "; s += REG[i]; }
    return s + "}";
}
static uint32_t expand(uint32_t imm12) {
    uint32_t imm8 = imm12 & 0xFF;
    if ((imm12 >> 10) == 0) {
        switch ((imm12 >> 8) & 3) {
        case 0: return imm8;
        case 1: return imm8 << 16 | imm8;
        case 2: return imm8 << 24 | imm8 << 8;
        default: return imm8 * 0x01010101u;
        }
    }
    uint32_t v = 0x80 | (imm12 & 0x7F), r = imm12 >> 7;
    return (v >> r) | (v << (32 - r));
}
static std::string shift_txt(int type, int imm5) {
    if (type == 0 && imm5 == 0) return "";
    if (type == 3 && imm5 == 0) return ", rrx";
    if ((type == 1 || type == 2) && imm5 == 0) imm5 = 32;
    return f(", %s #%d", SHIFT[type], imm5);
}

static std::string dis16(uint32_t a, uint16_t op) {
    int rd = op & 7, rm = (op >> 3) & 7;
    switch (op >> 12) {
    case 0x0: case 0x1: {
        int sh = (op >> 11) & 3;
        if (sh < 3) {
            int imm = (op >> 6) & 31;
            if (sh == 0 && imm == 0) return f("movs %s, %s", REG[rd], REG[rm]);
            return f("%ss %s, %s, #%d", SHIFT[sh], REG[rd], REG[rm], imm ? imm : 32);
        }
        bool sub = op & 0x200;
        if (op & 0x400) return f("%s %s, %s, #%d", sub ? "subs" : "adds", REG[rd], REG[rm], (op >> 6) & 7);
        return f("%s %s, %s, %s", sub ? "subs" : "adds", REG[rd], REG[rm], REG[(op >> 6) & 7]);
    }
    case 0x2: case 0x3: {
        static const char *n[4] = {"movs", "cmp", "adds", "subs"};
        return f("%s %s, #%d", n[(op >> 11) & 3], REG[(op >> 8) & 7], op & 0xFF);
    }
    case 0x4:
        if ((op >> 10) == 0x10) {
            static const char *n[16] = {"ands", "eors", "lsls", "lsrs", "asrs", "adcs", "sbcs", "rors", "tst", "rsbs", "cmp", "cmn", "orrs", "muls", "bics", "mvns"};
            int o = (op >> 6) & 15;
            if (o == 9) return f("rsbs %s, %s, #0", REG[rd], REG[rm]);
            return f("%s %s, %s", n[o], REG[rd], REG[rm]);
        }
        if ((op >> 10) == 0x11) {
            int d = (op & 7) | ((op >> 4) & 8), m = (op >> 3) & 15;
            switch ((op >> 8) & 3) {
            case 0: return f("add %s, %s", REG[d], REG[m]);
            case 1: return f("cmp %s, %s", REG[d], REG[m]);
            case 2: return m == 8 && d == 8 ? std::string("nop") : f("mov %s, %s", REG[d], REG[m]);
            default: return f("%s %s", (op & 0x80) ? "blx" : "bx", REG[m]);
            }
        }
        return f("ldr %s, [pc, #%d]  ; 0x%08X", REG[(op >> 8) & 7], (op & 0xFF) * 4, ((a + 4) & ~3u) + (op & 0xFF) * 4);
    case 0x5: {
        static const char *n[8] = {"str", "strh", "strb", "ldrsb", "ldr", "ldrh", "ldrb", "ldrsh"};
        return f("%s %s, [%s, %s]", n[(op >> 9) & 7], REG[rd], REG[rm], REG[(op >> 6) & 7]);
    }
    case 0x6: case 0x7: {
        bool b = op & 0x1000, l = op & 0x800;
        int imm = (op >> 6) & 31;
        return f("%s%s %s, [%s, #%d]", l ? "ldr" : "str", b ? "b" : "", REG[rd], REG[rm], b ? imm : imm * 4);
    }
    case 0x8: return f("%s %s, [%s, #%d]", (op & 0x800) ? "ldrh" : "strh", REG[rd], REG[rm], ((op >> 6) & 31) * 2);
    case 0x9: return f("%s %s, [sp, #%d]", (op & 0x800) ? "ldr" : "str", REG[(op >> 8) & 7], (op & 0xFF) * 4);
    case 0xA:
        if (op & 0x800) return f("add %s, sp, #%d", REG[(op >> 8) & 7], (op & 0xFF) * 4);
        return f("adr %s, 0x%08X", REG[(op >> 8) & 7], ((a + 4) & ~3u) + (op & 0xFF) * 4);
    case 0xB:
        switch ((op >> 8) & 15) {
        case 0x0: return f("%s sp, #%d", (op & 0x80) ? "sub" : "add", (op & 0x7F) * 4);
        case 0x1: case 0x3: case 0x9: case 0xB:
            return f("%s %s, 0x%08X", (op & 0x800) ? "cbnz" : "cbz", REG[op & 7], a + 4 + (((op >> 3) & 31) * 2 | ((op >> 9) & 1) * 64));
        case 0x2: { static const char *n[4] = {"sxth", "sxtb", "uxth", "uxtb"}; return f("%s %s, %s", n[(op >> 6) & 3], REG[rd], REG[rm]); }
        case 0x4: case 0x5: return "push " + reglist((op & 0xFF) | ((op & 0x100) ? 0x4000 : 0));
        case 0x6: return f("cps%s %s%s", (op & 0x10) ? "id" : "ie", (op & 2) ? "i" : "", (op & 1) ? "f" : "");
        case 0xA: { static const char *n[4] = {"rev", "rev16", "?", "revsh"}; return f("%s %s, %s", n[(op >> 6) & 3], REG[rd], REG[rm]); }
        case 0xC: case 0xD: return "pop " + reglist((op & 0xFF) | ((op & 0x100) ? 0x8000 : 0));
        case 0xE: return f("bkpt #%d", op & 0xFF);
        case 0xF:
            if (op & 0xF) {
                int fc = (op >> 4) & 15, mask = op & 15;
                std::string t = "it";
                int tz = __builtin_ctz(mask);
                for (int i = 3; i > tz; i--) t += (((mask >> i) & 1) == (fc & 1)) ? "t" : "e";
                return t + " " + CC[fc];
            } else {
                static const char *n[5] = {"nop", "yield", "wfe", "wfi", "sev"};
                int h = (op >> 4) & 15;
                return h < 5 ? n[h] : "nop";
            }
        }
        return "?";
    case 0xC: return f("%s %s!, %s", (op & 0x800) ? "ldmia" : "stmia", REG[(op >> 8) & 7], reglist(op & 0xFF).c_str());
    case 0xD: {
        int c = (op >> 8) & 15;
        if (c == 15) return f("svc #%d", op & 0xFF);
        if (c == 14) return f("udf #%d", op & 0xFF);
        return f("b%s 0x%08X", CC[c], a + 4 + (uint32_t)(sx(op & 0xFF, 8) * 2));
    }
    case 0xE: return f("b 0x%08X", a + 4 + (uint32_t)(sx(op & 0x7FF, 11) * 2));
    }
    return "?";
}

static const char *sysreg(int s) {
    switch (s) {
    case 0: return "apsr"; case 1: return "iapsr"; case 2: return "eapsr"; case 3: return "xpsr"; case 5: return "ipsr";
    case 6: return "epsr"; case 7: return "iepsr"; case 8: return "msp"; case 9: return "psp"; case 16: return "primask";
    case 17: return "basepri"; case 18: return "basepri_max"; case 19: return "faultmask"; case 20: return "control";
    }
    return "?";
}

static std::string dis32(uint32_t a, uint16_t h1, uint16_t h2) {
    int op1 = (h1 >> 11) & 3, rn = h1 & 15, rd = (h2 >> 8) & 15, rt = (h2 >> 12) & 15, rm = h2 & 15;
    static const char *DP[16] = {"and", "bic", "orr", "orn", "eor", "?", "pkh", "?", "add", "?", "adc", "sbc", "?", "sub", "rsb", "?"};
    if (op1 == 2 && (h2 & 0x8000)) {
        int o1 = (h2 >> 12) & 7, op = (h1 >> 4) & 0x7F;
        if ((o1 & 5) == 5 || (o1 & 5) == 1) {
            uint32_t s = (h1 >> 10) & 1, j1 = (h2 >> 13) & 1, j2 = (h2 >> 11) & 1, i1 = !(j1 ^ s), i2 = !(j2 ^ s);
            uint32_t imm = s << 24 | i1 << 23 | i2 << 22 | (uint32_t)(h1 & 0x3FF) << 12 | (uint32_t)(h2 & 0x7FF) << 1;
            return f("%s 0x%08X", (o1 & 4) ? "bl" : "b.w", a + 4 + (uint32_t)sx(imm, 25));
        }
        if ((o1 & 5) == 0) {
            if ((op & 0x38) != 0x38) {
                uint32_t s = (h1 >> 10) & 1, j1 = (h2 >> 13) & 1, j2 = (h2 >> 11) & 1;
                uint32_t imm = s << 20 | j2 << 19 | j1 << 18 | (uint32_t)(h1 & 0x3F) << 12 | (uint32_t)(h2 & 0x7FF) << 1;
                return f("b%s.w 0x%08X", CC[(h1 >> 6) & 15], a + 4 + (uint32_t)sx(imm, 21));
            }
            if ((op & 0x7E) == 0x38) return f("msr %s, %s", sysreg(h2 & 0xFF), REG[rn]);
            if ((op & 0x7E) == 0x3E) return f("mrs %s, %s", REG[rd], sysreg(h2 & 0xFF));
            if (op == 0x3A) { static const char *n[5] = {"nop.w", "yield.w", "wfe.w", "wfi.w", "sev.w"}; return (h2 & 0xFF) < 5 ? n[h2 & 0xFF] : "nop.w"; }
            if (op == 0x3B) { static const char *n[7] = {"?", "?", "clrex", "?", "dsb", "dmb", "isb"}; int k = (h2 >> 4) & 15; return k < 7 ? n[k] : "?"; }
        }
        return "udf.w";
    }
    if (op1 == 1) {
        if ((h1 & 0x0640) == 0) {
            int op = (h1 >> 7) & 3;
            bool w = h1 & 0x20, l = h1 & 0x10;
            if (rn == 13 && w && op == 2 && !l) return "push.w " + reglist(h2);
            if (rn == 13 && w && op == 1 && l) return "pop.w " + reglist(h2);
            return f("%s%s %s%s, %s", l ? "ldm" : "stm", op == 2 ? "db" : "ia", REG[rn], w ? "!" : "", reglist(h2).c_str());
        }
        if ((h1 & 0x0640) == 0x0040) {
            int o1 = (h1 >> 7) & 3, o2 = (h1 >> 4) & 3, o3 = (h2 >> 4) & 15;
            if (o1 == 0 && o2 == 0) return f("strex %s, %s, [%s, #%d]", REG[rd], REG[rt], REG[rn], (h2 & 0xFF) * 4);
            if (o1 == 0 && o2 == 1) return f("ldrex %s, [%s, #%d]", REG[rt], REG[rn], (h2 & 0xFF) * 4);
            if ((o1 & 2) || (o2 & 2)) {
                bool p = h1 & 0x100, u = h1 & 0x80, w = h1 & 0x20, l = h1 & 0x10;
                int off = (h2 & 0xFF) * 4;
                if (p) return f("%s %s, %s, [%s, #%s%d]%s", l ? "ldrd" : "strd", REG[rt], REG[rd], REG[rn], u ? "" : "-", off, w ? "!" : "");
                return f("%s %s, %s, [%s], #%s%d", l ? "ldrd" : "strd", REG[rt], REG[rd], REG[rn], u ? "" : "-", off);
            }
            if (o1 == 1 && o2 == 1 && o3 <= 1) return f("%s [%s, %s%s]", o3 ? "tbh" : "tbb", REG[rn], REG[rm], o3 ? ", lsl #1" : "");
            if (o1 == 1 && o2 == 1) return f("ldrex%s %s, [%s]", o3 == 4 ? "b" : "h", REG[rt], REG[rn]);
            if (o1 == 1 && o2 == 0) return f("strex%s %s, %s, [%s]", o3 == 4 ? "b" : "h", REG[rm], REG[rt], REG[rn]);
            return "?";
        }
        if ((h1 & 0x0600) == 0x0200) {
            int opc = (h1 >> 5) & 15, type = (h2 >> 4) & 3, imm5 = ((h2 >> 12) & 7) << 2 | ((h2 >> 6) & 3);
            bool s = h1 & 0x10;
            std::string sh = shift_txt(type, imm5);
            if (rn == 15 && opc == 2) {
                if (sh.empty()) return f("mov%s.w %s, %s", s ? "s" : "", REG[rd], REG[rm]);
                if (type == 3 && imm5 == 0) return f("rrx%s %s, %s", s ? "s" : "", REG[rd], REG[rm]);
                return f("%s%s.w %s, %s, #%d", SHIFT[type], s ? "s" : "", REG[rd], REG[rm], imm5 ? imm5 : 32);
            }
            if (rn == 15 && opc == 3) return f("mvn%s %s, %s%s", s ? "s" : "", REG[rd], REG[rm], sh.c_str());
            if (rd == 15 && s && (opc == 0 || opc == 4 || opc == 8 || opc == 13)) {
                static const char *t[16] = {"tst", 0, 0, 0, "teq", 0, 0, 0, "cmn", 0, 0, 0, 0, "cmp", 0, 0};
                return f("%s.w %s, %s%s", t[opc], REG[rn], REG[rm], sh.c_str());
            }
            return f("%s%s.w %s, %s, %s%s", DP[opc], s ? "s" : "", REG[rd], REG[rn], REG[rm], sh.c_str());
        }
        return "cdp";
    }
    if (op1 == 2) {
        uint32_t imm12 = (uint32_t)((h1 >> 10) & 1) << 11 | (uint32_t)((h2 >> 12) & 7) << 8 | (h2 & 0xFF);
        if (!(h1 & 0x200)) {
            int opc = (h1 >> 5) & 15;
            bool s = h1 & 0x10;
            uint32_t v = expand(imm12);
            if (rn == 15 && opc == 2) return f("mov%s.w %s, #%u", s ? "s" : "", REG[rd], v);
            if (rn == 15 && opc == 3) return f("mvn%s %s, #%u", s ? "s" : "", REG[rd], v);
            if (rd == 15 && s && (opc == 0 || opc == 4 || opc == 8 || opc == 13)) {
                static const char *t[16] = {"tst", 0, 0, 0, "teq", 0, 0, 0, "cmn", 0, 0, 0, 0, "cmp", 0, 0};
                return f("%s.w %s, #%u", t[opc], REG[rn], v);
            }
            return f("%s%s.w %s, %s, #%u", DP[opc], s ? "s" : "", REG[rd], REG[rn], v);
        }
        int op = (h1 >> 4) & 31, lsb = ((h2 >> 12) & 7) << 2 | ((h2 >> 6) & 3);
        uint32_t imm16 = (uint32_t)(h1 & 15) << 12 | imm12;
        switch (op) {
        case 0: return rn == 15 ? f("adr.w %s, 0x%08X", REG[rd], ((a + 4) & ~3u) + imm12) : f("addw %s, %s, #%u", REG[rd], REG[rn], imm12);
        case 10: return rn == 15 ? f("adr.w %s, 0x%08X", REG[rd], ((a + 4) & ~3u) - imm12) : f("subw %s, %s, #%u", REG[rd], REG[rn], imm12);
        case 4: return f("movw %s, #%u", REG[rd], imm16);
        case 12: return f("movt %s, #%u", REG[rd], imm16);
        case 16: case 18: return f("ssat %s, #%d, %s", REG[rd], (h2 & 31) + 1, REG[rn]);
        case 24: case 26: return f("usat %s, #%d, %s", REG[rd], h2 & 31, REG[rn]);
        case 20: return f("sbfx %s, %s, #%d, #%d", REG[rd], REG[rn], lsb, (h2 & 31) + 1);
        case 28: return f("ubfx %s, %s, #%d, #%d", REG[rd], REG[rn], lsb, (h2 & 31) + 1);
        case 22: return rn == 15 ? f("bfc %s, #%d, #%d", REG[rd], lsb, (h2 & 31) - lsb + 1) : f("bfi %s, %s, #%d, #%d", REG[rd], REG[rn], lsb, (h2 & 31) - lsb + 1);
        }
        return "?";
    }
    int hi7 = (h1 >> 4) & 0x7F;
    if ((hi7 & 0x60) == 0) {
        bool load = h1 & 0x10, sign = h1 & 0x100;
        int sz = (h1 >> 5) & 3;
        const char *sfx = sz == 0 ? "b" : sz == 1 ? "h" : "";
        std::string mn = std::string(load ? "ldr" : "str") + (sign ? "s" : "") + sfx;
        if (load && rt == 15 && sz < 2) return "pld";
        if (rn == 15) return f("%s.w %s, [pc, #%s%d]  ; 0x%08X", mn.c_str(), REG[rt], (h1 & 0x80) ? "" : "-", h2 & 0xFFF,
                               (h1 & 0x80) ? ((a + 4) & ~3u) + (h2 & 0xFFF) : ((a + 4) & ~3u) - (h2 & 0xFFF));
        if (h1 & 0x80) return f("%s.w %s, [%s, #%d]", mn.c_str(), REG[rt], REG[rn], h2 & 0xFFF);
        if (h2 & 0x800) {
            bool p = h2 & 0x400, u = h2 & 0x200, w = h2 & 0x100;
            if (p && !w) return f("%s %s, [%s, #%s%d]", mn.c_str(), REG[rt], REG[rn], u ? "" : "-", h2 & 0xFF);
            if (p) return f("%s %s, [%s, #%s%d]!", mn.c_str(), REG[rt], REG[rn], u ? "" : "-", h2 & 0xFF);
            return f("%s %s, [%s], #%s%d", mn.c_str(), REG[rt], REG[rn], u ? "" : "-", h2 & 0xFF);
        }
        int sh = (h2 >> 4) & 3;
        return sh ? f("%s.w %s, [%s, %s, lsl #%d]", mn.c_str(), REG[rt], REG[rn], REG[rm], sh) : f("%s.w %s, [%s, %s]", mn.c_str(), REG[rt], REG[rn], REG[rm]);
    }
    if ((hi7 & 0x70) == 0x20) {
        int o1 = (h1 >> 4) & 15, o2 = (h2 >> 4) & 15;
        if ((o1 & 8) == 0 && o2 == 0) return f("%s%s.w %s, %s, %s", SHIFT[(o1 >> 1) & 3], (o1 & 1) ? "s" : "", REG[rd], REG[rn], REG[rm]);
        if ((o1 & 8) == 0 && (o2 & 8)) {
            static const char *n[6] = {"sxth", "uxth", "?", "?", "sxtb", "uxtb"};
            int rot = (h2 >> 4) & 3;
            return o1 < 6 ? f("%s.w %s, %s%s", n[o1], REG[rd], REG[rm], rot ? f(", ror #%d", rot * 8).c_str() : "") : std::string("?");
        }
        if ((o1 & 0xC) == 8 && (o2 & 0xC) == 8) {
            int k = ((o1 & 3) << 2) | (o2 & 3);
            const char *n = k == 4 ? "rev.w" : k == 5 ? "rev16.w" : k == 6 ? "rbit" : k == 7 ? "revsh.w" : k == 12 ? "clz" : "?";
            return f("%s %s, %s", n, REG[rd], REG[rm]);
        }
        return "?";
    }
    if ((hi7 & 0x78) == 0x30) {
        int o2 = (h2 >> 4) & 3, ra = rt;
        if (o2 == 0 && ra == 15) return f("mul %s, %s, %s", REG[rd], REG[rn], REG[rm]);
        if (o2 == 0) return f("mla %s, %s, %s, %s", REG[rd], REG[rn], REG[rm], REG[ra]);
        if (o2 == 1) return f("mls %s, %s, %s, %s", REG[rd], REG[rn], REG[rm], REG[ra]);
        return "?";
    }
    if ((hi7 & 0x78) == 0x38) {
        static const char *n[8] = {"smull", "sdiv", "umull", "udiv", "smlal", "?", "umlal", "?"};
        int o1 = (h1 >> 4) & 7;
        if (o1 == 1 || o1 == 3) return f("%s %s, %s, %s", n[o1], REG[rd], REG[rn], REG[rm]);
        return f("%s %s, %s, %s, %s", n[o1], REG[rt], REG[rd], REG[rn], REG[rm]);
    }
    return "?";
}

int disasm_thumb(Cpu &cpu, uint32_t a, std::string &out) {
    uint16_t h1 = (uint16_t)(cpu.peek(a) | cpu.peek(a + 1) << 8);
    if ((h1 >> 11) >= 0x1D) {
        uint16_t h2 = (uint16_t)(cpu.peek(a + 2) | cpu.peek(a + 3) << 8);
        out = dis32(a, h1, h2);
        return 4;
    }
    out = dis16(a, h1);
    return 2;
}

} // namespace arm
} // namespace arduinoemu
