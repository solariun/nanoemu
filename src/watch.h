// arduinoEmu - the variable viewer's model: watched variables (a symbol from the .elf or a RAM address) with a
// type, their live value as text and as a number, writes from the UI, and a ValueLog of every value the
// firmware stored, recorded through the machine's write hook (each write to one of the variable's bytes), which
// the scope draws as an analog channel. Header-only, after scope.h.
#ifndef ARDUINOEMU_WATCH_H
#define ARDUINOEMU_WATCH_H

#include "scope.h"
#include "arduinoemu/debug_info.h"

enum WType { W_AUTO, W_U8, W_I8, W_U16, W_I16, W_U32, W_I32, W_F32, W_HEX, W_STR, NWTYPES };
static const char *const WTYPE_NAME[NWTYPES] = {"auto", "u8", "i8", "u16", "i16", "u32", "i32", "float", "hex", "str"};

struct Watch {
    std::string name;     // symbol name, or the address as written
    uint32_t addr = 0;    // data address, in the machine's SRAM
    int size = 1;         // bytes
    WType type = W_AUTO;
    bool scope = true;    // shown as a scope channel
    scope::ValueLog log;  // every value the firmware stored (cycle, value)
    double shown = NAN;   // the value the UI showed last (to mark changes)
    double changed_at = -1;  // mono() time the UI saw it change

    // the type used to read it: auto is u8 / u16 / u32 by size, hex for other sizes
    WType eff() const {
        if (type != W_AUTO) return type;
        return size == 1 ? W_U8 : size == 2 ? W_U16 : size == 4 ? W_U32 : W_HEX;
    }
    int width() const { // bytes the type reads
        switch (eff()) {
        case W_U8: case W_I8: return 1;
        case W_U16: case W_I16: return 2;
        case W_U32: case W_I32: case W_F32: return 4;
        default: return std::max(1, size);
        }
    }
    bool numeric() const { WType t = eff(); return t != W_HEX && t != W_STR; }
    bool inside(uint32_t a) const { return a >= addr && a < addr + std::max(size, width()); }
    bool valid(const arduinoemu::Machine &m) const { return addr >= m.ram_start && addr + width() <= m.ram_end; }

    uint32_t raw(const arduinoemu::Machine &m) const {
        uint32_t v = 0;
        for (int i = 0; i < width() && i < 4; i++) v |= (uint32_t)m.peek(addr + i) << (8 * i);
        return v;
    }
    // the value as a number (NaN for hex / str)
    double value(const arduinoemu::Machine &m) const {
        if (!valid(m)) return NAN;
        uint32_t v = raw(m);
        switch (eff()) {
        case W_U8: return (uint8_t)v;
        case W_I8: return (int8_t)v;
        case W_U16: return (uint16_t)v;
        case W_I16: return (int16_t)v;
        case W_U32: return v;
        case W_I32: return (int32_t)v;
        case W_F32: { float f; memcpy(&f, &v, 4); return f; }
        default: return NAN;
        }
    }
    std::string text(const arduinoemu::Machine &m) const {
        if (!valid(m)) return "(outside RAM)";
        WType t = eff();
        if (t == W_HEX) {
            std::string o;
            for (int i = 0; i < width() && i < 16; i++) o += strf("%s%02X", i ? " " : "", m.peek(addr + i));
            return o + (width() > 16 ? " ..." : "");
        }
        if (t == W_STR) {
            std::string o = "\"";
            for (int i = 0; i < width() && addr + i < m.ram_end && i < 64; i++) {
                uint8_t c = m.peek(addr + i);
                if (!c) break;
                o += (c >= 32 && c < 127) ? (char)c : '.';
            }
            return o + "\"";
        }
        double v = value(m);
        if (t == W_F32) return strf("%g", v);
        uint32_t r = raw(m);
        int hexw = width() * 2;
        return strf("%.0f  0x%0*X", v, hexw, r);
    }
    // the full-scale amplitude for the FFT's dB (half the type's range; 0 = relative to the signal)
    double full_scale() const {
        switch (eff()) {
        case W_U8: case W_I8: return 127.5;
        case W_U16: case W_I16: return 32767.5;
        default: return 0;
        }
    }
};

// Parses "name", "name:type", "0x1A0", "0x1A0:u16", "0x1A0:4" (4 bytes, hex) into a watch.
inline bool parse_watch(const std::string &spec, const arduinoemu::DebugInfo &dbg, const arduinoemu::Machine &m, Watch &w, std::string &err) {
    std::string s = spec, ty;
    while (!s.empty() && isspace((unsigned char)s[0])) s.erase(0, 1);
    while (!s.empty() && isspace((unsigned char)s[s.size() - 1])) s.erase(s.size() - 1);
    size_t c = s.rfind(':');
    if (c != std::string::npos && c + 1 < s.size() && s.find("::") != c - 1 && (c + 1 >= s.size() || s[c + 1] != ':')) {
        ty = s.substr(c + 1);
        s = s.substr(0, c);
    }
    if (s.empty()) { err = "empty watch"; return false; }
    w = Watch();
    if (s.size() > 2 && s[0] == '0' && (s[1] == 'x' || s[1] == 'X')) {
        char *e = 0;
        unsigned long a = strtoul(s.c_str() + 2, &e, 16);
        if (!e || *e || a < m.ram_start || a >= m.ram_end) {
            err = strf("address %s outside SRAM (0x%X..0x%X)", s.c_str(), m.ram_start, m.ram_end - 1);
            return false;
        }
        w.addr = (uint32_t)a;
        w.size = 1;
        w.name = strf(m.board.arch == arduinoemu::ARCH_ARM ? "0x%08X" : "0x%04X", (unsigned)a);
    } else {
        const arduinoemu::Symbol *found = 0;
        for (size_t k = 0; k < dbg.objs.size() && !found; k++)
            if (dbg.objs[k].name == s) found = &dbg.objs[k];
        for (size_t k = 0; k < dbg.objs.size() && !found; k++) { // "count" finds "loop()::count" and "count.0"
            std::string n = dbg.objs[k].name;
            size_t q = n.rfind("::");
            if (q != std::string::npos) n = n.substr(q + 2);
            size_t d = n.find('.');
            if (d != std::string::npos) n = n.substr(0, d);
            if (n == s) found = &dbg.objs[k];
        }
        if (!found) { err = dbg.objs.empty() ? "no symbols (load the .elf), use 0xADDR" : "no variable named " + s; return false; }
        if (found->addr < m.ram_start || found->addr >= m.ram_end) { err = s + " is not in SRAM"; return false; }
        w.addr = found->addr;
        w.size = std::max<uint32_t>(1, found->size);
        w.name = found->name;
    }
    if (!ty.empty()) {
        char *e = 0;
        long n = strtol(ty.c_str(), &e, 10);
        if (e && !*e && n > 0 && n <= 64) { w.size = (int)n; w.type = n == 1 || n == 2 || n == 4 ? W_AUTO : W_HEX; }
        else {
            int t = -1;
            for (int k = 0; k < NWTYPES; k++)
                if (ty == WTYPE_NAME[k]) t = k;
            if (ty == "f32") t = W_F32;
            if (t < 0) { err = "unknown type " + ty + " (u8 i8 u16 i16 u32 i32 float hex str, or a byte count)"; return false; }
            w.type = (WType)t;
            if (w.width() > w.size && (w.type != W_HEX && w.type != W_STR)) w.size = w.width();
        }
    }
    if (!w.valid(m)) { err = "the variable does not fit in SRAM"; return false; }
    return true;
}

// Writes a value typed in the UI ("42", "-3", "0x1F", "1.5") into the variable's bytes.
// A write from the UI goes through the machine's write hook too, so the variable's log records it.
inline void poke_watched(arduinoemu::Machine &m, uint32_t a, uint8_t v) {
    m.poke(a, v);
    if (m.on_watch) m.on_watch(m.watch_ctx, a);
}
inline bool write_watch(arduinoemu::Machine &m, const Watch &w, const std::string &text, std::string &err) {
    if (!w.valid(m)) { err = "outside RAM"; return false; }
    if (w.eff() == W_STR) {
        for (int i = 0; i < w.width(); i++) poke_watched(m, w.addr + i, i < (int)text.size() ? (uint8_t)text[i] : 0);
        return true;
    }
    char *e = 0;
    uint32_t bits;
    if (w.eff() == W_F32) {
        float f = strtof(text.c_str(), &e);
        if (!e || *e || text.empty()) { err = "not a number: " + text; return false; }
        memcpy(&bits, &f, 4);
    } else {
        long long v = strtoll(text.c_str(), &e, 0);
        if (!e || *e || text.empty()) { err = "not a number: " + text; return false; }
        bits = (uint32_t)v;
    }
    for (int i = 0; i < std::min(4, w.width()); i++) poke_watched(m, w.addr + i, (bits >> (8 * i)) & 0xFF);
    return true;
}

// The watch list, connected to a machine's write hook: every firmware write into a watched variable appends
// its new value to that watch's log.
class Watches {
public:
    std::vector<Watch> list;
    arduinoemu::Machine *m = 0;

    void attach(arduinoemu::Machine &mach) {
        m = &mach;
        m->on_watch = &Watches::hook;
        m->watch_ctx = this;
        remark();
    }
    // marks every watched byte for the hook (after the list changes)
    void remark() {
        if (!m) return;
        m->clear_wmarks();
        for (size_t i = 0; i < list.size(); i++) {
            Watch &w = list[i];
            if (!w.valid(*m) || !w.numeric()) continue;
            for (int b = 0; b < w.width(); b++) m->set_wmark(w.addr + b, true);
            w.log.push(m->cycles, w.value(*m)); // the value it has now
        }
    }
    void add(const Watch &w) { list.push_back(w); remark(); }
    void remove(size_t i) { if (i < list.size()) { list.erase(list.begin() + i); remark(); } }
    // after a reset (cycles back to 0): the logs start again
    void reset_logs() {
        for (size_t i = 0; i < list.size(); i++) list[i].log.clear();
        remark();
    }
    static void hook(void *ctx, uint32_t a) {
        Watches *self = (Watches *)ctx;
        for (size_t i = 0; i < self->list.size(); i++) {
            Watch &w = self->list[i];
            if (w.numeric() && a >= w.addr && a < w.addr + w.width()) w.log.push(self->m->cycles, w.value(*self->m));
        }
    }
};

#endif
