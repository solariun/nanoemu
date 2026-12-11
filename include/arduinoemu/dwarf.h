// ============================================================================
//  arduinoEmu - DWARF variables: types, globals, function locals and their
//  locations, so the debugger can show the variables in scope at the PC.
//  SPDX-License-Identifier: MIT
// ----------------------------------------------------------------------------
//  What this file does
//  -------------------
//  Reads .debug_info / .debug_abbrev (DWARF 2..5, including the mix that
//  avr-gcc emits with -flto), the location lists (.debug_loc, .debug_loclists)
//  and range lists (.debug_ranges, .debug_rnglists), and keeps:
//
//    * types     base, pointer, reference, typedef, const / volatile,
//                struct / class / union with members, enum, array
//    * globals   variables with a fixed SRAM address (file globals and
//                function statics)
//    * scopes    functions, inlined functions and lexical blocks with their
//                PC ranges, and the parameters / locals declared in them
//
//  scope_at(pc) gives the chain of scopes containing a PC (innermost first);
//  locate() evaluates a variable's location expression against the machine
//  (registers r0..r31, SP, SRAM) and read_bytes() fetches its bytes.  format()
//  turns bytes + type into text ("42", "0x0123 → 0x1F", "{x=1, y=2}") and
//  children() lists struct members / array elements for a tree view.
//
//  Addresses: code is in bytes.  AVR: data addresses 0x800000 + n are SRAM
//  index n, and a variable that lives in registers takes as many consecutive
//  registers as its size (avr-gcc's convention) unless the expression gives
//  DW_OP_piece parts.  ARM: data addresses are bus addresses, registers are
//  32 bits, and frame bases use DW_OP_call_frame_cfa (Machine::cfa, which the
//  caller computes from .debug_frame).
// ============================================================================
#ifndef ARDUINOEMU_DWARF_H
#define ARDUINOEMU_DWARF_H

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <map>
#include <string>
#include <vector>

namespace dwarf {

// --------------------------------------------------------------- reading --
struct Cursor {
    const uint8_t *p, *end;
    bool ok() const { return p < end; }
    uint8_t u8() { return p < end ? *p++ : 0; }
    uint16_t u16() { uint16_t v = u8(); return v | (uint16_t)u8() << 8; }
    uint32_t u32() { uint32_t v = u16(); return v | (uint32_t)u16() << 16; }
    uint64_t u64() { uint64_t v = u32(); return v | (uint64_t)u32() << 32; }
    uint64_t un(int n) { return n == 1 ? u8() : n == 2 ? u16() : n == 4 ? u32() : n == 8 ? u64() : 0; }
    uint64_t uleb() {
        uint64_t v = 0;
        int s = 0;
        while (p < end) { uint8_t b = *p++; if (s < 64) v |= (uint64_t)(b & 0x7F) << s; s += 7; if (!(b & 0x80)) break; }
        return v;
    }
    int64_t sleb() {
        int64_t v = 0;
        int s = 0;
        uint8_t b = 0;
        while (p < end) { b = *p++; if (s < 64) v |= (int64_t)(b & 0x7F) << s; s += 7; if (!(b & 0x80)) break; }
        if (s < 64 && (b & 0x40)) v |= -((int64_t)1 << s);
        return v;
    }
    std::string cstr() {
        const uint8_t *s = p;
        while (p < end && *p) p++;
        std::string r((const char *)s, p - s);
        if (p < end) p++;
        return r;
    }
    void skip(uint64_t n) { p = n > (uint64_t)(end - p) ? end : p + n; }
};

struct Section {
    const uint8_t *data = 0;
    uint32_t size = 0;
};

// ----------------------------------------------------------------- model --
enum Kind { K_NONE, K_BASE, K_POINTER, K_REF, K_TYPEDEF, K_CONST, K_VOLATILE, K_STRUCT, K_UNION, K_ENUM, K_ARRAY, K_FUNC };
enum Enc { E_NONE, E_ADDR = 1, E_BOOL = 2, E_FLOAT = 4, E_SIGNED = 5, E_SCHAR = 6, E_UNSIGNED = 7, E_UCHAR = 8, E_UTF = 0x10 };

struct Member {
    std::string name;
    int type = -1;
    uint32_t offset = 0;
    int bit_size = 0, bit_offset = 0; // bit fields (offset from the start of the member's storage, LSB first)
};

struct Type {
    Kind kind = K_NONE;
    std::string name;
    uint32_t size = 0;
    int enc = 0;
    int target = -1;                 // pointer / ref / typedef / cv / array element / enum base
    std::vector<Member> members;     // struct / union
    std::vector<std::pair<int64_t, std::string> > enums;
    std::vector<uint32_t> dims;      // array dimensions (0 = unknown)
};

// A location: an expression valid over [lo, hi) of flash byte addresses
// (lo == hi == 0: everywhere).
struct LocRange {
    uint32_t lo, hi;
    std::vector<uint8_t> expr;
};

struct Var {
    std::string name;
    int type = -1;
    bool param = false, has_const = false, artificial = false;
    int64_t const_value = 0;
    std::vector<LocRange> locs;      // empty: optimized out
    uint32_t decl_line = 0;
};

struct Scope {
    enum { FUNC, INLINED, BLOCK } kind = FUNC;
    std::string name;                // function name (inlined: the inlined function)
    std::vector<std::pair<uint32_t, uint32_t> > ranges; // flash bytes [lo, hi)
    std::vector<Var> vars;
    std::vector<LocRange> frame_base;
    int parent = -1;                 // enclosing scope
    int cu = -1;
    uint32_t call_line = 0;
    bool contains(uint32_t pc) const {
        for (size_t i = 0; i < ranges.size(); i++) if (pc >= ranges[i].first && pc < ranges[i].second) return true;
        return false;
    }
};

struct Global {
    std::string name, owner;         // owner: the function of a static local ("" = file scope)
    uint32_t addr = 0;               // SRAM index
    int type = -1;
    int cu = -1;
};

// What a location expression evaluated to.
struct Piece {
    enum { MEM, REG, VALUE, NONE } kind = NONE;
    uint32_t addr = 0;               // MEM: SRAM index; REG: register number
    uint32_t size = 0;               // bytes (0 = the rest of the variable)
    uint64_t value = 0;              // VALUE
};
struct Location {
    std::vector<Piece> pieces;
    std::string error;               // non-empty: not available (optimized out, unsupported...)
    bool ok() const { return error.empty() && !pieces.empty(); }
    bool memory() const { return ok() && pieces.size() == 1 && pieces[0].kind == Piece::MEM; }
};

// The machine state a location expression reads.  AVR: 32 one-byte registers (a value spans consecutive
// registers), DWARF register 32 is SP, data addresses are 0x800000 + n.  ARM: 16 four-byte registers, r13 is
// SP, data addresses are the bus addresses; the frame base is usually the CFA (from .debug_frame).
struct Machine {
    uint32_t regs[32] = {0};
    int nregs = 0, reg_bytes = 1, sp_reg = 32;
    uint32_t sp = 0, pc = 0;
    uint32_t data_base = 0;          // the DWARF address of data address 0 (AVR 0x800000)
    uint32_t mem_lo = 0, mem_hi = 0; // readable data addresses (for pointers)
    bool have_cfa = false;
    uint32_t cfa = 0;
    const void *mem = 0;
    uint8_t (*byte_fn)(const void *ctx, uint32_t addr) = 0;
    uint8_t byte(uint32_t a) const { return byte_fn ? byte_fn(mem, a) : 0; }
    bool readable(uint32_t a, uint32_t n) const { return a >= mem_lo && a + n <= mem_hi; }
    // a register's value (AVR: the pair r, r+1; register 32 is SP)
    int64_t regval(int r) const {
        if (r == sp_reg) return sp;
        if (r < 0 || r >= nregs) return 0;
        if (reg_bytes == 1) return (int64_t)(regs[r] | (r + 1 < nregs ? regs[r + 1] << 8 : 0));
        return (int64_t)regs[r];
    }
    // byte k of a value held in registers from r up
    uint8_t reg_byte(int r, uint32_t k) const {
        if (r == sp_reg) return (uint8_t)(sp >> (8 * (k & 3)));
        if (reg_bytes == 1) { int q = r + (int)k; return q >= 0 && q < nregs ? (uint8_t)regs[q] : 0; }
        int q = r + (int)(k / 4);
        return q >= 0 && q < nregs ? (uint8_t)(regs[q] >> (8 * (k % 4))) : 0;
    }
    // a DWARF data address -> the machine's data address
    uint32_t data_addr(int64_t a) const {
        if (data_base) return (uint32_t)(a >= (int64_t)data_base ? a - data_base : a & 0xFFFF);
        return (uint32_t)a;
    }
};

class Info {
public:
    // where globals live in DWARF addresses (AVR: SRAM at 0x800000; ARM: the SRAM's own range)
    uint32_t data_base = 0x800000, data_lo = 0x800000, data_hi = 0x810000;
    std::vector<Type> types;
    std::vector<Scope> scopes;
    std::vector<Global> globals;
    std::vector<std::string> cu_names;
    std::string error;

    void clear() { types.clear(); scopes.clear(); globals.clear(); cu_names.clear(); cu_start.clear(); error.clear(); type_at.clear(); }
    bool empty() const { return scopes.empty() && globals.empty(); }

    // ---------------------------------------------------------- parsing --
    bool load(Section info, Section abbrev, Section str, Section line_str, Section loc, Section loclists,
              Section ranges, Section rnglists) {
        clear();
        sec_str = str; sec_line_str = line_str; sec_loc = loc; sec_loclists = loclists; sec_ranges = ranges; sec_rnglists = rnglists;
        if (!info.data) return true;   // no .debug_info: nothing to read
        Cursor c = {info.data, info.data + info.size};
        while (c.end - c.p >= 11) {
            const uint8_t *unit = c.p;
            uint32_t len = c.u32();
            if (len == 0xFFFFFFFF || len < 7 || len > (uint32_t)(c.end - c.p)) { error = "unsupported .debug_info unit"; break; }
            Cursor u = {c.p, c.p + len};
            c.p += len;
            Unit cu;
            cu.start = unit;
            cu.version = u.u16();
            if (cu.version < 2 || cu.version > 5) continue;
            uint32_t aoff;
            if (cu.version >= 5) {
                int ut = u.u8();
                cu.addr_size = u.u8();
                aoff = u.u32();
                if (ut == 2 || ut == 6) u.skip(12);      // type units: signature + type offset
                else if (ut == 4 || ut == 5) u.skip(8);  // skeleton / split: dwo id
                if (ut != 1 && ut != 3) continue;        // only full / partial compile units
            } else {
                aoff = u.u32();
                cu.addr_size = u.u8();
            }
            if (aoff >= abbrev.size) continue;
            parse_abbrevs(abbrev, aoff, cu.abbrevs);
            cu.base = info.data;
            parse_unit(cu, u);
        }
        resolve();
        sec_str = sec_line_str = sec_loc = sec_loclists = sec_ranges = sec_rnglists = Section(); // they point into the caller's buffer
        return error.empty();
    }

    // Scopes containing pc, innermost first.
    std::vector<int> scope_at(uint32_t pc) const {
        int best = -1;
        size_t depth = 0;
        for (size_t i = 0; i < scopes.size(); i++) {
            if (!scopes[i].contains(pc)) continue;
            size_t d = 0;
            for (int p = scopes[i].parent; p >= 0; p = scopes[p].parent) d++;
            if (best < 0 || d > depth) { best = (int)i; depth = d; }
        }
        std::vector<int> r;
        for (int s = best; s >= 0; s = scopes[s].parent) r.push_back(s);
        return r;
    }
    // The function (outermost non-inlined scope) of a chain.
    int function_of(const std::vector<int> &chain) const {
        for (size_t i = chain.size(); i-- > 0;) if (scopes[chain[i]].kind == Scope::FUNC) return chain[i];
        return -1;
    }

    // ------------------------------------------------------------ types --
    // Strips typedefs and const / volatile.
    static const int MAX_TYPE_DEPTH = 32;   // typedef / pointer / array chains deeper than this are crafted (or cyclic)
    int strip(int t) const {
        for (int n = 0; t >= 0 && n < MAX_TYPE_DEPTH; n++) {
            Kind k = types[t].kind;
            if (k != K_TYPEDEF && k != K_CONST && k != K_VOLATILE) return t;
            t = types[t].target;
        }
        return t;
    }
    uint32_t size_of(int t, int depth = 0) const {
        if (depth > MAX_TYPE_DEPTH) return 0;     // a type that contains itself: crafted DWARF
        for (int n = 0; t >= 0 && n < MAX_TYPE_DEPTH; n++) {
            const Type &ty = types[t];
            if (ty.kind == K_ARRAY) {
                uint32_t e = size_of(ty.target, depth + 1), total = e;
                for (size_t i = 0; i < ty.dims.size(); i++) total *= ty.dims[i];
                return ty.size ? ty.size : total;
            }
            if (ty.size || (ty.kind != K_TYPEDEF && ty.kind != K_CONST && ty.kind != K_VOLATILE)) return ty.size ? ty.size : (ty.kind == K_POINTER || ty.kind == K_REF ? 2 : 0);
            t = ty.target;
        }
        return 0;
    }
    std::string type_name(int t, int depth = 0) const {
        if (t < 0) return "void";
        if (depth > MAX_TYPE_DEPTH) return "...";
        const Type &ty = types[t];
        switch (ty.kind) {
        case K_POINTER: return type_name(ty.target, depth + 1) + "*";
        case K_REF: return type_name(ty.target, depth + 1) + "&";
        case K_CONST: return "const " + type_name(ty.target, depth + 1);
        case K_VOLATILE: return "volatile " + type_name(ty.target, depth + 1);
        case K_ARRAY: {
            std::string s = type_name(ty.target, depth + 1);
            for (size_t i = 0; i < ty.dims.size(); i++) s += ty.dims[i] ? "[" + std::to_string(ty.dims[i]) + "]" : "[]";
            return s;
        }
        case K_STRUCT: return ty.name.empty() ? "struct {...}" : ty.name;
        case K_UNION: return ty.name.empty() ? "union {...}" : ty.name;
        case K_ENUM: return ty.name.empty() ? "enum {...}" : ty.name;
        case K_FUNC: return "fn";
        default: return ty.name.empty() ? "?" : ty.name;
        }
    }

    // ------------------------------------------------------- locations --
    // The expression valid at pc ("" when none).
    static const std::vector<uint8_t> *expr_at(const std::vector<LocRange> &v, uint32_t pc) {
        for (size_t i = 0; i < v.size(); i++)
            if ((v[i].lo == 0 && v[i].hi == 0) || (pc >= v[i].lo && pc < v[i].hi)) return &v[i].expr;
        return 0;
    }

    // Evaluates a variable's location at pc.  `fb_scope`: the function scope
    // (for DW_OP_fbreg).
    Location locate(const Var &v, int fb_scope, uint32_t pc, const Machine &m) const {
        Location L;
        if (v.has_const) {
            Piece p;
            p.kind = Piece::VALUE;
            p.value = (uint64_t)v.const_value;
            L.pieces.push_back(p);
            return L;
        }
        const std::vector<uint8_t> *e = expr_at(v.locs, pc);
        if (!e) { L.error = v.locs.empty() ? "optimized out" : "not live here"; return L; }
        int64_t fb = 0;
        bool have_fb = false;
        if (fb_scope >= 0) {
            const std::vector<uint8_t> *fe = expr_at(scopes[fb_scope].frame_base, pc);
            if (fe) {
                Location f = eval(*fe, m, 0, false, L.error, scopes[fb_scope].cu);
                if (f.pieces.size() == 1 && f.pieces[0].kind == Piece::MEM) { fb = f.pieces[0].addr; have_fb = true; }
                else if (f.pieces.size() == 1 && f.pieces[0].kind == Piece::REG) {
                    int r = (int)f.pieces[0].addr;
                    fb = m.regval(r);
                    have_fb = true;
                }
                L.error.clear();
            }
        }
        return eval(*e, m, fb, have_fb, L.error, fb_scope >= 0 ? scopes[fb_scope].cu : -1);
    }

    // Reads `n` bytes of a located variable (false when unavailable).
    // known (optional): per byte, 1 when a piece gave it, 0 for a piece with no location (a struct's padding,
    // or a member the compiler dropped at this PC: the formatter shows that one as <optimized out>)
    static const uint32_t MAX_VALUE_BYTES = 64 * 1024;   // larger than any variable of the boards' RAM
    static bool read_bytes(const Location &L, uint32_t n, const Machine &m, std::vector<uint8_t> &out, std::vector<uint8_t> *known = 0) {
        out.clear();
        n = std::min(n, MAX_VALUE_BYTES);
        if (known) known->clear();
        if (!L.ok()) return false;
        bool any = false;
        for (size_t i = 0; i < L.pieces.size() && out.size() < n; i++) {
            const Piece &p = L.pieces[i];
            uint32_t want = p.size ? p.size : n - (uint32_t)out.size();
            any = any || p.kind != Piece::NONE;
            for (uint32_t k = 0; k < want && out.size() < n; k++) {
                switch (p.kind) {
                case Piece::MEM: out.push_back(m.byte(p.addr + k)); break;
                case Piece::REG: out.push_back(m.reg_byte((int)p.addr, k)); break;
                case Piece::VALUE: out.push_back(k < 8 ? (uint8_t)(p.value >> (8 * k)) : 0); break;
                default: out.push_back(0); break;
                }
                if (known) known->push_back(p.kind != Piece::NONE);
            }
        }
        if (!any) return false;
        if (known) known->resize(n, 1);
        while (out.size() < n) out.push_back(0);
        return true;
    }

    // ------------------------------------------------------ formatting --
    // One-line value of `type` from its bytes.  `depth` limits nesting in
    // aggregates.
    // all of [off, off + size) known (no mask: everything is)
    static bool known_range(const uint8_t *known, uint32_t n, uint32_t off, uint32_t size) {
        if (!known) return true;
        for (uint32_t k = off; k < off + size && k < n; k++) if (!known[k]) return false;
        return true;
    }
    std::string format(int type, const uint8_t *b, uint32_t n, const Machine &m, int depth = 0, const uint8_t *known = 0) const {
        int t = strip(type);
        if (t < 0) return "?";
        const Type &ty = types[t];
        switch (ty.kind) {
        case K_BASE: return format_base(ty, b, n);
        case K_ENUM: {
            int64_t v = (int64_t)load_int(b, std::min<uint32_t>(n, ty.size ? ty.size : 1), true);
            for (size_t i = 0; i < ty.enums.size(); i++) if (ty.enums[i].first == v) return ty.enums[i].second;
            return std::to_string((long long)v);
        }
        case K_POINTER:
        case K_REF: {
            uint32_t a = (uint32_t)load_int(b, std::min<uint32_t>(n, 4), false);
            char buf[64];
            if (!a) return ty.kind == K_REF ? "0x0000" : "nullptr";
            int tt = strip(ty.target);
            std::string s = std::string(ty.kind == K_REF ? "@" : "") ;
            snprintf(buf, sizeof buf, m.data_base ? "0x%04X" : "0x%08X", a);
            s += buf;
            // char*: show the string; other pointees: their value
            if (tt >= 0 && types[tt].kind == K_BASE && types[tt].name == "char" && m.readable(a, 1))  // char*, not uint8_t*
                return s + " " + quote(m, a, 24);
            uint32_t ts = size_of(ty.target);
            if (tt >= 0 && ts && ts <= 8 && m.readable(a, ts) && depth == 0 && types[tt].kind != K_STRUCT && types[tt].kind != K_UNION) {
                std::vector<uint8_t> v(ts);
                for (uint32_t k = 0; k < ts; k++) v[k] = m.byte(a + k);
                return s + " → " + format(ty.target, &v[0], ts, m, depth + 1);
            }
            return s;
        }
        case K_ARRAY: {
            int et = ty.target;
            uint32_t es = size_of(et);
            int st = strip(et);
            uint32_t count = ty.dims.empty() ? 0 : ty.dims[0];
            if (ty.dims.size() > 1 && es) {
                // treat as array of rows
                es = n / std::max<uint32_t>(1, count);
            }
            if (st >= 0 && types[st].kind == K_BASE && es == 1 && (types[st].enc == E_SCHAR || types[st].enc == E_UCHAR) && ty.dims.size() == 1) {
                std::string s = "\"";
                for (uint32_t i = 0; i < n && b[i]; i++) s += esc_char(b[i]);
                return s + "\"";
            }
            if (depth > 1) return "[...]";
            std::string s = "[";
            for (uint32_t i = 0; i < count && es && (i + 1) * es <= n; i++) {
                if (i) s += ", ";
                if (i >= 8) { s += "..."; break; }
                if (ty.dims.size() > 1) s += "[...]";
                else s += format(et, b + i * es, es, m, depth + 1);
            }
            return s + "]";
        }
        case K_STRUCT:
        case K_UNION: {
            if (depth > 1) return "{...}";
            std::string s = "{";
            for (size_t i = 0; i < ty.members.size(); i++) {
                if (i) s += ", ";
                if (i >= 6) { s += "..."; break; }
                const Member &mb = ty.members[i];
                bool have = known_range(known, n, mb.offset, mb.bit_size ? 1 : std::max<uint32_t>(1, size_of(mb.type)));
                s += (mb.name.empty() ? "?" : mb.name) + "=" + (have ? member_value(mb, b, n, m, depth + 1) : std::string("<optimized out>"));
            }
            return s + "}";
        }
        case K_FUNC: return "fn";
        default: return "?";
        }
    }

    // Value of one member (handles bit fields).
    std::string member_value(const Member &mb, const uint8_t *b, uint32_t n, const Machine &m, int depth) const {
        uint32_t ms = size_of(mb.type);
        if (mb.offset >= n) return "?";
        if (mb.bit_size) {
            uint32_t bytes = std::min<uint32_t>(ms ? ms : 1, n - mb.offset);
            uint64_t raw = load_int(b + mb.offset, bytes, false);
            uint64_t v = (raw >> mb.bit_offset) & ((mb.bit_size >= 64) ? ~0ull : ((1ull << mb.bit_size) - 1));
            return std::to_string((unsigned long long)v);
        }
        return format(mb.type, b + mb.offset, std::min(ms, n - mb.offset), m, depth);
    }

    // Children of an aggregate value, for a tree: (name, type, byte offset).
    struct Child { std::string name; int type; uint32_t offset; const Member *member; };
    std::vector<Child> children(int type, uint32_t n) {
        std::vector<Child> r;
        int t = strip(type);
        if (t < 0) return r;
        const Type &ty = types[t];
        if (ty.kind == K_STRUCT || ty.kind == K_UNION) {
            for (size_t i = 0; i < ty.members.size(); i++) {
                Child c = {ty.members[i].name.empty() ? "?" : ty.members[i].name, ty.members[i].type, ty.members[i].offset, &ty.members[i]};
                r.push_back(c);
            }
        } else if (ty.kind == K_ARRAY && !ty.dims.empty()) {
            uint32_t count = ty.dims[0], es = count ? n / count : 0;
            int et = ty.target;
            int sub = -1;
            if (ty.dims.size() > 1) {
                // a row of a multi-dimensional array: synthesize its type
                sub = row_type(t);
                et = sub;
            }
            for (uint32_t i = 0; i < count && i < 256 && es; i++) {
                Child c = {"[" + std::to_string(i) + "]", et, i * es, 0};
                r.push_back(c);
            }
        }
        return r;
    }
    bool aggregate(int type) const {
        int t = strip(type);
        if (t < 0) return false;
        Kind k = types[t].kind;
        if (k == K_STRUCT || k == K_UNION) return !types[t].members.empty();
        if (k == K_ARRAY) {
            int st = strip(types[t].target);
            bool str = st >= 0 && types[st].kind == K_BASE && types[st].size == 1 && (types[st].enc == E_SCHAR || types[st].enc == E_UCHAR) && types[t].dims.size() == 1;
            return !types[t].dims.empty() && types[t].dims[0] && !str;
        }
        return false;
    }

    static uint64_t load_int(const uint8_t *b, uint32_t n, bool sign) {
        uint64_t v = 0;
        n = std::min<uint32_t>(n, 8);
        for (uint32_t i = 0; i < n; i++) v |= (uint64_t)b[i] << (8 * i);
        if (sign && n && n < 8 && (b[n - 1] & 0x80)) v |= ~0ull << (8 * n);
        return v;
    }

private:
    struct Abbrev {
        uint32_t tag;
        bool children;
        std::vector<std::pair<uint32_t, uint32_t> > attrs; // (name, form)
        std::vector<int64_t> implicit;                     // DW_FORM_implicit_const values
    };
    struct Unit {
        const uint8_t *start = 0, *base = 0;
        int version = 0, addr_size = 4;
        std::map<uint64_t, Abbrev> abbrevs;
        uint32_t low_pc = 0;
        int index = -1;
    };
    // An attribute value.
    struct Val {
        uint32_t form = 0;
        uint64_t u = 0;
        int64_t s = 0;
        const uint8_t *block = 0;
        uint32_t len = 0;
        std::string str;
    };
    // Everything recorded for one DIE (kept only for the ones we need).
    struct Die {
        uint32_t tag = 0;
        std::map<uint32_t, Val> at;
        bool has(uint32_t a) const { return at.count(a) != 0; }
    };

    Section sec_str, sec_line_str, sec_loc, sec_loclists, sec_ranges, sec_rnglists;
    std::map<uint32_t, int> type_at;                    // .debug_info offset -> types index
    std::vector<uint32_t> cu_start;                     // per unit: its header's .debug_info offset (typed operations
                                                        // name base types relative to it)
    std::map<uint32_t, Die> dies;                       // offset -> die (types, subprograms, vars: for origins)
    struct PendingVar { int scope; uint32_t die; };
    std::vector<PendingVar> pending_vars;
    struct PendingGlobal { uint32_t die; int cu; uint32_t owner; bool local; }; // owner: the enclosing subprogram DIE
    std::vector<PendingGlobal> pending_globals;
    std::vector<std::pair<int, uint32_t> > pending_type_refs; // a type's target, filled in resolve()
    struct PendingMember { int type; size_t member; uint32_t ref; };
    std::vector<PendingMember> pending_member_refs;          // a struct member's type, filled in resolve()

    static void parse_abbrevs(Section s, uint32_t off, std::map<uint64_t, Abbrev> &out) {
        Cursor c = {s.data + off, s.data + s.size};
        while (c.ok()) {
            uint64_t code = c.uleb();
            if (!code) break;
            Abbrev a;
            a.tag = (uint32_t)c.uleb();
            a.children = c.u8() != 0;
            for (;;) {
                uint32_t n = (uint32_t)c.uleb(), f = (uint32_t)c.uleb();
                int64_t ic = 0;
                if (f == 0x21) ic = c.sleb();
                if (!n && !f) break;
                a.attrs.push_back(std::make_pair(n, f));
                a.implicit.push_back(ic);
                if (!c.ok()) break;
            }
            out[code] = a;
        }
    }

    std::string str_at(Section s, uint64_t o) const {
        if (o >= s.size) return "";
        const char *p = (const char *)s.data + o;
        return std::string(p, strnlen(p, s.size - o));
    }

    // a block attribute: its length is clamped to the bytes the section has
    static void block(Cursor &c, uint64_t len, Val &v) {
        uint64_t left = (uint64_t)(c.end - c.p);
        v.len = (uint32_t)std::min(len, left);
        v.block = c.p;
        c.skip(v.len);
    }
    // Reads one attribute value; false on an unknown form.
    bool read_val(Cursor &c, const Unit &u, uint32_t form, int64_t implicit, Val &v) {
        v.form = form;
        int off_size = 4;
        switch (form) {
        case 0x01: v.u = c.un(u.addr_size); break;                 // addr
        case 0x03: block(c, c.u16(), v); break;
        case 0x04: block(c, c.u32(), v); break;
        case 0x05: v.u = c.u16(); v.s = (int16_t)v.u; break;
        case 0x06: v.u = c.u32(); v.s = (int32_t)v.u; break;
        case 0x07: v.u = c.u64(); v.s = (int64_t)v.u; break;
        case 0x08: v.str = c.cstr(); break;
        case 0x09: case 0x18: block(c, c.uleb(), v); break;
        case 0x0a: block(c, c.u8(), v); break;
        case 0x0b: v.u = c.u8(); v.s = (int8_t)v.u; break;
        case 0x0c: v.u = c.u8(); break;
        case 0x0d: v.s = c.sleb(); v.u = (uint64_t)v.s; break;
        case 0x0e: v.u = c.un(off_size); v.str = str_at(sec_str, v.u); break;
        case 0x0f: v.u = c.uleb(); v.s = (int64_t)v.u; break;
        case 0x10: v.u = c.un(u.version <= 2 ? u.addr_size : off_size); break;   // ref_addr: absolute
        case 0x11: v.u = c.u8() + (u.start - u.base); break;
        case 0x12: v.u = c.u16() + (u.start - u.base); break;
        case 0x13: v.u = c.u32() + (u.start - u.base); break;
        case 0x14: v.u = c.u64() + (u.start - u.base); break;
        case 0x15: v.u = c.uleb() + (u.start - u.base); break;
        case 0x16: {   // indirect: the form follows; an indirect to an indirect is not valid DWARF
            uint32_t f = (uint32_t)c.uleb();
            return f != 0x16 && read_val(c, u, f, implicit, v);
        }
        case 0x17: v.u = c.un(off_size); break;                  // sec_offset
        case 0x19: v.u = 1; break;                                 // flag_present
        case 0x1a: case 0x22: case 0x23: v.u = c.uleb(); break;   // strx / loclistx / rnglistx (no base support)
        case 0x1c: v.u = c.u32(); break;
        case 0x1d: v.u = c.un(off_size); break;
        case 0x1e: c.skip(16); break;
        case 0x1f: v.u = c.un(off_size); v.str = str_at(sec_line_str, v.u); break;
        case 0x20: v.u = c.u64(); break;
        case 0x21: v.s = implicit; v.u = (uint64_t)implicit; break;
        case 0x24: v.u = c.u64(); break;
        case 0x25: v.u = c.u8(); break;
        case 0x26: v.u = c.u16(); break;
        case 0x27: v.u = c.u16() | (uint32_t)c.u8() << 16; break;
        case 0x28: v.u = c.u32(); break;
        case 0x29: v.u = c.u8(); break;
        case 0x2a: v.u = c.u16(); break;
        case 0x2b: v.u = c.u16() | (uint32_t)c.u8() << 16; break;
        case 0x2c: v.u = c.u32(); break;
        default: return false;
        }
        return true;
    }

    static bool is_ref(uint32_t form) { return (form >= 0x10 && form <= 0x15); }
    static bool is_block(uint32_t form) { return form == 0x03 || form == 0x04 || form == 0x09 || form == 0x0a || form == 0x18; }
    static bool is_loclist(const Val &v, int version) {
        return v.form == 0x17 || (version < 4 && (v.form == 0x06 || v.form == 0x07));
    }

    enum {
        T_ARRAY = 0x01, T_CLASS = 0x02, T_ENUM = 0x04, T_PARAM = 0x05, T_BLOCK = 0x0b, T_MEMBER = 0x0d, T_POINTER = 0x0f,
        T_REF = 0x10, T_CU = 0x11, T_STRUCT = 0x13, T_SUBROUTINE = 0x15, T_TYPEDEF = 0x16, T_UNION = 0x17,
        T_INLINED = 0x1d, T_SUBRANGE = 0x21, T_BASE = 0x24, T_CONST = 0x26, T_ENUMERATOR = 0x28, T_SUBPROGRAM = 0x2e,
        T_VARIABLE = 0x34, T_VOLATILE = 0x35, T_RESTRICT = 0x37, T_NAMESPACE = 0x39, T_RVREF = 0x42, T_PARTIAL = 0x3c,
        T_ATOMIC = 0x47
    };
    enum {
        A_LOCATION = 0x02, A_NAME = 0x03, A_BYTE_SIZE = 0x0b, A_BIT_OFFSET = 0x0c, A_BIT_SIZE = 0x0d, A_LOW_PC = 0x11,
        A_HIGH_PC = 0x12, A_CONST_VALUE = 0x1c, A_UPPER_BOUND = 0x2f, A_ABSTRACT_ORIGIN = 0x31, A_ARTIFICIAL = 0x34,
        A_COUNT = 0x37, A_MEMBER_LOC = 0x38, A_DECL_LINE = 0x3b, A_DECLARATION = 0x3c, A_ENCODING = 0x3e,
        A_FRAME_BASE = 0x40, A_SPECIFICATION = 0x47, A_TYPE = 0x49, A_RANGES = 0x55, A_CALL_LINE = 0x59,
        A_DATA_BIT_OFFSET = 0x6b
    };

    static bool is_type_tag(uint32_t t) {
        return t == T_ARRAY || t == T_CLASS || t == T_ENUM || t == T_POINTER || t == T_REF || t == T_STRUCT || t == T_SUBROUTINE ||
               t == T_TYPEDEF || t == T_UNION || t == T_BASE || t == T_CONST || t == T_VOLATILE || t == T_RESTRICT || t == T_RVREF ||
               t == T_ATOMIC;
    }

    // Walks one unit's DIE tree.
    void parse_unit(Unit &u, Cursor c) {
        struct Frame { uint32_t tag; int scope; int type; uint32_t fn; };
        std::vector<Frame> stack;
        int cu_index = (int)cu_names.size();
        cu_names.push_back("");
        cu_start.push_back((uint32_t)(u.start - u.base));
        u.index = cu_index;
        while (c.ok()) {
            uint32_t off = (uint32_t)(c.p - u.base);
            uint64_t code = c.uleb();
            if (!code) {
                if (!stack.empty()) stack.pop_back();
                continue;
            }
            std::map<uint64_t, Abbrev>::const_iterator ai = u.abbrevs.find(code);
            if (ai == u.abbrevs.end()) { error = "bad abbreviation code"; return; }
            const Abbrev &a = ai->second;
            Die d;
            d.tag = a.tag;
            for (size_t i = 0; i < a.attrs.size(); i++) {
                Val v;
                if (!read_val(c, u, a.attrs[i].second, a.implicit[i], v)) { error = "unknown DWARF form"; return; }
                d.at[a.attrs[i].first] = v;
            }
            int parent_scope = -1, parent_type = -1;
            uint32_t parent_tag = 0;
            uint32_t fn = 0;
            if (!stack.empty()) { parent_scope = stack.back().scope; parent_type = stack.back().type; parent_tag = stack.back().tag; fn = stack.back().fn; }
            int my_scope = parent_scope, my_type = -1;

            if (d.tag == T_CU || d.tag == T_PARTIAL) {
                if (d.has(A_LOW_PC)) u.low_pc = (uint32_t)d.at[A_LOW_PC].u;
                if (d.has(A_NAME)) cu_names[cu_index] = d.at[A_NAME].str;
            } else if (is_type_tag(d.tag)) {
                my_type = add_type(off, d);
            } else if (d.tag == T_MEMBER && parent_type >= 0) {
                Member mb;
                if (d.has(A_NAME)) mb.name = d.at[A_NAME].str;
                if (d.has(A_MEMBER_LOC)) {
                    const Val &v = d.at[A_MEMBER_LOC];
                    if (is_block(v.form)) {
                        Cursor e = {v.block, v.block + v.len};
                        if (e.u8() == 0x23) mb.offset = (uint32_t)e.uleb();  // DW_OP_plus_uconst
                    } else mb.offset = (uint32_t)v.u;
                }
                if (d.has(A_DATA_BIT_OFFSET)) {
                    uint64_t bo = d.at[A_DATA_BIT_OFFSET].u;
                    mb.offset = (uint32_t)(bo / 8);
                    mb.bit_offset = (int)(bo % 8);
                }
                if (d.has(A_BIT_SIZE)) {
                    mb.bit_size = (int)d.at[A_BIT_SIZE].u;
                    if (d.has(A_BIT_OFFSET) && !d.has(A_DATA_BIT_OFFSET)) {
                        // DWARF 2/3 big-endian-style bit offset from the MSB of the storage unit
                        uint32_t storage = d.has(A_BYTE_SIZE) ? (uint32_t)d.at[A_BYTE_SIZE].u : 1;
                        mb.bit_offset = (int)(storage * 8 - d.at[A_BIT_OFFSET].u - mb.bit_size);
                    }
                }
                types[parent_type].members.push_back(mb);
                if (d.has(A_TYPE)) {
                    PendingMember pm = {parent_type, types[parent_type].members.size() - 1, (uint32_t)d.at[A_TYPE].u};
                    pending_member_refs.push_back(pm);
                }
            } else if (d.tag == T_ENUMERATOR && parent_type >= 0) {
                int64_t v = d.has(A_CONST_VALUE) ? d.at[A_CONST_VALUE].s : 0;
                if (d.has(A_CONST_VALUE) && (d.at[A_CONST_VALUE].form == 0x0f)) v = (int64_t)d.at[A_CONST_VALUE].u;
                types[parent_type].enums.push_back(std::make_pair(v, d.has(A_NAME) ? d.at[A_NAME].str : std::string("?")));
            } else if (d.tag == T_SUBRANGE && parent_type >= 0) {
                uint32_t n = 0;
                if (d.has(A_COUNT)) n = (uint32_t)d.at[A_COUNT].u;
                else if (d.has(A_UPPER_BOUND) && !is_ref(d.at[A_UPPER_BOUND].form)) n = (uint32_t)d.at[A_UPPER_BOUND].u + 1;
                types[parent_type].dims.push_back(n);
            } else if (d.tag == T_SUBPROGRAM || d.tag == T_INLINED || d.tag == T_BLOCK) {
                dies[off] = d;
                std::vector<std::pair<uint32_t, uint32_t> > rg = pc_ranges(u, d);
                if (!rg.empty()) {
                    Scope s;
                    s.kind = d.tag == T_SUBPROGRAM ? Scope::FUNC : d.tag == T_INLINED ? Scope::INLINED : Scope::BLOCK;
                    s.ranges = rg;
                    s.parent = parent_scope;
                    s.cu = cu_index;
                    if (d.has(A_CALL_LINE)) s.call_line = (uint32_t)d.at[A_CALL_LINE].u;
                    if (d.has(A_FRAME_BASE)) s.frame_base = locations(u, d.at[A_FRAME_BASE]);
                    s.name = name_of(off);   // resolved again in resolve() (origins may come later)
                    pending_scope_names.push_back(std::make_pair((int)scopes.size(), off));
                    scopes.push_back(s);
                    my_scope = (int)scopes.size() - 1;
                }
                if (d.tag == T_SUBPROGRAM) {
                    fn = off;
                    if (rg.empty()) my_scope = -2;  // abstract instance / declaration: its variables are not live code
                }
            } else if (d.tag == T_VARIABLE || d.tag == T_PARAM) {
                dies[off] = d;
                // fixed address -> global (file scope or function static)
                bool fixed = false;
                if (d.has(A_LOCATION) && is_block(d.at[A_LOCATION].form)) {
                    const Val &v = d.at[A_LOCATION];
                    if (v.len >= 1 && v.block[0] == 0x03) fixed = true;
                }
                if (fixed && d.tag == T_VARIABLE) {
                    PendingGlobal g = {off, cu_index, fn, parent_scope >= 0 || parent_scope == -2};
                    pending_globals.push_back(g);
                } else if (parent_scope >= 0 && (parent_tag == T_SUBPROGRAM || parent_tag == T_INLINED || parent_tag == T_BLOCK)) {
                    PendingVar pv = {parent_scope, off};
                    pending_vars.push_back(pv);
                    // keep the location now (needs the unit)
                    Var v;
                    v.param = d.tag == T_PARAM;
                    if (d.has(A_LOCATION)) v.locs = locations(u, d.at[A_LOCATION]);
                    if (d.has(A_CONST_VALUE) && !is_block(d.at[A_CONST_VALUE].form)) { v.has_const = true; v.const_value = d.at[A_CONST_VALUE].s; }
                    if (d.has(A_ARTIFICIAL)) v.artificial = d.at[A_ARTIFICIAL].u != 0;
                    var_locs[off] = v;
                }
            }
            if (a.children) {
                Frame f = {d.tag, my_scope, my_type, fn};
                stack.push_back(f);
            }
        }
    }
    std::map<uint32_t, Var> var_locs;
    std::vector<std::pair<int, uint32_t> > pending_scope_names;

    int add_type(uint32_t off, const Die &d) {
        Type t;
        switch (d.tag) {
        case T_BASE: t.kind = K_BASE; break;
        case T_POINTER: t.kind = K_POINTER; break;
        case T_REF: case T_RVREF: t.kind = K_REF; break;
        case T_TYPEDEF: t.kind = K_TYPEDEF; break;
        case T_CONST: t.kind = K_CONST; break;
        case T_VOLATILE: case T_RESTRICT: case T_ATOMIC: t.kind = d.tag == T_VOLATILE ? K_VOLATILE : K_TYPEDEF; break;
        case T_STRUCT: case T_CLASS: t.kind = K_STRUCT; break;
        case T_UNION: t.kind = K_UNION; break;
        case T_ENUM: t.kind = K_ENUM; break;
        case T_ARRAY: t.kind = K_ARRAY; break;
        case T_SUBROUTINE: t.kind = K_FUNC; break;
        }
        std::map<uint32_t, Val>::const_iterator it;
        if ((it = d.at.find(A_NAME)) != d.at.end()) t.name = it->second.str;
        if ((it = d.at.find(A_BYTE_SIZE)) != d.at.end()) t.size = (uint32_t)it->second.u;
        if ((it = d.at.find(A_ENCODING)) != d.at.end()) t.enc = (int)it->second.u;
        if (t.kind == K_POINTER && !t.size) t.size = 2;
        int idx = (int)types.size();
        types.push_back(t);
        type_at[off] = idx;
        if ((it = d.at.find(A_TYPE)) != d.at.end()) pending_type_refs.push_back(std::make_pair(idx, (uint32_t)it->second.u));
        // a declaration (struct Foo;) whose definition is elsewhere: resolved by name in resolve()
        return idx;
    }

    // [lo, hi) code ranges of a DIE.
    std::vector<std::pair<uint32_t, uint32_t> > pc_ranges(const Unit &u, Die &d) const {
        std::vector<std::pair<uint32_t, uint32_t> > r;
        if (d.has(A_LOW_PC) && d.has(A_HIGH_PC)) {
            uint32_t lo = (uint32_t)d.at[A_LOW_PC].u;
            const Val &h = d.at[A_HIGH_PC];
            uint32_t hi = h.form == 0x01 ? (uint32_t)h.u : lo + (uint32_t)h.u;
            if (hi > lo) r.push_back(std::make_pair(lo, hi));
        } else if (d.has(A_RANGES)) {
            uint64_t o = d.at[A_RANGES].u;
            uint32_t base = u.low_pc;
            if (u.version >= 5) {
                if (o >= sec_rnglists.size) return r;
                Cursor c = {sec_rnglists.data + o, sec_rnglists.data + sec_rnglists.size};
                while (c.ok()) {
                    int k = c.u8();
                    if (k == 0) break;
                    if (k == 1) { c.uleb(); continue; }
                    if (k == 2) { c.uleb(); c.uleb(); continue; }
                    if (k == 3) { c.uleb(); c.uleb(); continue; }
                    if (k == 4) { uint32_t a = (uint32_t)c.uleb(), b = (uint32_t)c.uleb(); r.push_back(std::make_pair(base + a, base + b)); continue; }
                    if (k == 5) { base = (uint32_t)c.un(u.addr_size); continue; }
                    if (k == 6) { uint32_t a = (uint32_t)c.un(u.addr_size), b = (uint32_t)c.un(u.addr_size); r.push_back(std::make_pair(a, b)); continue; }
                    if (k == 7) { uint32_t a = (uint32_t)c.un(u.addr_size), l = (uint32_t)c.uleb(); r.push_back(std::make_pair(a, a + l)); continue; }
                    break;
                }
            } else {
                if (o >= sec_ranges.size) return r;
                Cursor c = {sec_ranges.data + o, sec_ranges.data + sec_ranges.size};
                uint64_t all = u.addr_size == 2 ? 0xFFFF : 0xFFFFFFFF;
                while (c.ok()) {
                    uint64_t a = c.un(u.addr_size), b = c.un(u.addr_size);
                    if (!a && !b) break;
                    if (a == all) { base = (uint32_t)b; continue; }
                    r.push_back(std::make_pair(base + (uint32_t)a, base + (uint32_t)b));
                }
            }
        }
        for (size_t i = 0; i < r.size();) { if (r[i].second <= r[i].first) r.erase(r.begin() + i); else i++; }
        return r;
    }

    // A location attribute: one expression or a location list.
    std::vector<LocRange> locations(const Unit &u, const Val &v) const {
        std::vector<LocRange> r;
        if (is_block(v.form)) {
            LocRange l = {0, 0, std::vector<uint8_t>(v.block, v.block + v.len)};
            r.push_back(l);
            return r;
        }
        if (!is_loclist(v, u.version) && v.form != 0x22) return r;
        uint64_t o = v.u;
        uint32_t base = u.low_pc;
        if (u.version >= 5) {
            if (v.form == 0x22 || o >= sec_loclists.size) return r;
            Cursor c = {sec_loclists.data + o, sec_loclists.data + sec_loclists.size};
            while (c.ok()) {
                int k = c.u8();
                uint32_t lo = 0, hi = 0;
                bool have = true;
                if (k == 0) break;
                else if (k == 1) { c.uleb(); continue; }
                else if (k == 2 || k == 3) { c.uleb(); c.uleb(); have = false; }
                else if (k == 4) { lo = base + (uint32_t)c.uleb(); hi = base + (uint32_t)c.uleb(); }
                else if (k == 5) { lo = 0; hi = 0xFFFFFFFF; }
                else if (k == 6) { base = (uint32_t)c.un(u.addr_size); continue; }
                else if (k == 7) { lo = (uint32_t)c.un(u.addr_size); hi = (uint32_t)c.un(u.addr_size); }
                else if (k == 8) { lo = (uint32_t)c.un(u.addr_size); hi = lo + (uint32_t)c.uleb(); }
                else break;
                uint32_t n = (uint32_t)std::min<uint64_t>(c.uleb(), (uint64_t)(c.end - c.p));
                const uint8_t *e = c.p;
                c.skip(n);
                if (have && hi > lo) { LocRange l = {lo, hi, std::vector<uint8_t>(e, e + n)}; r.push_back(l); }
            }
        } else {
            if (o >= sec_loc.size) return r;
            Cursor c = {sec_loc.data + o, sec_loc.data + sec_loc.size};
            uint64_t all = u.addr_size == 2 ? 0xFFFF : 0xFFFFFFFF;
            while (c.ok()) {
                uint64_t a = c.un(u.addr_size), b = c.un(u.addr_size);
                if (!a && !b) break;
                if (a == all) { base = (uint32_t)b; continue; }
                uint32_t n = std::min<uint32_t>(c.u16(), (uint32_t)(c.end - c.p));
                const uint8_t *e = c.p;
                c.skip(n);
                if (b > a) { LocRange l = {base + (uint32_t)a, base + (uint32_t)b, std::vector<uint8_t>(e, e + n)}; r.push_back(l); }
            }
        }
        return r;
    }

    // Name through abstract_origin / specification chains.
    std::string name_of(uint32_t off) const {
        for (int n = 0; n < 8; n++) {
            std::map<uint32_t, Die>::const_iterator it = dies.find(off);
            if (it == dies.end()) return "";
            const Die &d = it->second;
            std::map<uint32_t, Val>::const_iterator a = d.at.find(A_NAME);
            if (a != d.at.end()) return a->second.str;
            if ((a = d.at.find(A_ABSTRACT_ORIGIN)) != d.at.end()) off = (uint32_t)a->second.u;
            else if ((a = d.at.find(A_SPECIFICATION)) != d.at.end()) off = (uint32_t)a->second.u;
            else return "";
        }
        return "";
    }
    // An attribute through abstract_origin / specification chains.
    const Val *attr_of(uint32_t off, uint32_t name) const {
        for (int n = 0; n < 8; n++) {
            std::map<uint32_t, Die>::const_iterator it = dies.find(off);
            if (it == dies.end()) return 0;
            const Die &d = it->second;
            std::map<uint32_t, Val>::const_iterator a = d.at.find(name);
            if (a != d.at.end()) return &a->second;
            if ((a = d.at.find(A_ABSTRACT_ORIGIN)) != d.at.end()) off = (uint32_t)a->second.u;
            else if ((a = d.at.find(A_SPECIFICATION)) != d.at.end()) off = (uint32_t)a->second.u;
            else return 0;
        }
        return 0;
    }
    int type_ref(uint32_t off) const {
        std::map<uint32_t, int>::const_iterator it = type_at.find(off);
        return it == type_at.end() ? -1 : it->second;
    }

    void resolve() {
        for (size_t i = 0; i < pending_type_refs.size(); i++)
            types[pending_type_refs[i].first].target = type_ref(pending_type_refs[i].second);
        for (size_t i = 0; i < pending_member_refs.size(); i++) {
            const PendingMember &pm = pending_member_refs[i];
            types[pm.type].members[pm.member].type = type_ref(pm.ref);
        }
        // array byte size; struct declarations: use the definition with the same name
        std::map<std::string, int> defs;
        for (size_t i = 0; i < types.size(); i++)
            if ((types[i].kind == K_STRUCT || types[i].kind == K_UNION) && !types[i].members.empty() && !types[i].name.empty()) defs[types[i].name] = (int)i;
        for (size_t i = 0; i < types.size(); i++) {
            Type &t = types[i];
            if ((t.kind == K_STRUCT || t.kind == K_UNION) && t.members.empty() && !t.name.empty() && defs.count(t.name)) {
                int d = defs[t.name];
                t.members = types[d].members;
                if (!t.size) t.size = types[d].size;
            }
        }
        for (size_t i = 0; i < pending_scope_names.size(); i++) scopes[pending_scope_names[i].first].name = name_of(pending_scope_names[i].second);
        for (size_t i = 0; i < pending_vars.size(); i++) {
            const PendingVar &p = pending_vars[i];
            Var v = var_locs[p.die];
            v.name = name_of(p.die);
            const Val *t = attr_of(p.die, A_TYPE);
            v.type = t ? type_ref((uint32_t)t->u) : -1;
            const Val *dl = attr_of(p.die, A_DECL_LINE);
            v.decl_line = dl ? (uint32_t)dl->u : 0;
            const Val *art = attr_of(p.die, A_ARTIFICIAL);
            if (art && art->u) v.artificial = true;
            if (!v.has_const && v.locs.empty()) {
                const Val *cv = attr_of(p.die, A_CONST_VALUE);
                if (cv && !is_block(cv->form)) { v.has_const = true; v.const_value = cv->s; }
            }
            if (v.name.empty()) continue;
            scopes[p.scope].vars.push_back(v);
        }
        std::map<uint32_t, bool> seen;
        for (size_t i = 0; i < pending_globals.size(); i++) {
            const PendingGlobal &p = pending_globals[i];
            const Die &d = dies[p.die];
            const Val &lv = d.at.find(A_LOCATION)->second;
            Cursor e = {lv.block + 1, lv.block + lv.len};
            uint32_t a = (uint32_t)e.un(4);
            if (lv.len == 3) { Cursor e2 = {lv.block + 1, lv.block + 3}; a = e2.u16(); }
            if (a < data_lo || a >= data_hi) continue;
            Global g;
            g.name = name_of(p.die);
            if (g.name.empty()) continue;
            g.addr = a - data_base;
            const Val *t = attr_of(p.die, A_TYPE);
            g.type = t ? type_ref((uint32_t)t->u) : -1;
            if (p.local) { g.owner = name_of(p.owner); if (g.owner.empty()) g.owner = "?"; }
            g.cu = p.cu;
            if (seen[g.addr * 1u] && g.owner.empty()) continue;
            seen[g.addr] = true;
            globals.push_back(g);
        }
        pending_type_refs.clear(); pending_member_refs.clear(); pending_vars.clear(); pending_globals.clear(); pending_scope_names.clear();
        var_locs.clear(); dies.clear();
    }

    // ------------------------------------------------- expressions --
    // A stack entry: an integer, or (after DW_OP_convert / DW_OP_const_type to a float base type, as gcc writes
    // for a value it computes, such as raw * 3.3f / 1023) a float of 4 or 8 bytes.
    struct Sv {
        int64_t i = 0;
        double f = 0;
        int fsize = 0;                 // 0: integer
        Sv(int64_t v = 0) : i(v) {}
        operator int64_t &() { return i; }
        operator int64_t() const { return i; }
        static Sv real(double v, int size) { Sv s; s.f = v; s.fsize = size; s.i = (int64_t)v; return s; }
        uint64_t bits() const {        // the value as its bytes (a piece of a variable)
            if (fsize == 4) { float x = (float)f; uint32_t b; memcpy(&b, &x, 4); return b; }
            if (fsize == 8) { uint64_t b; memcpy(&b, &f, 8); return b; }
            return (uint64_t)i;
        }
        double num() const { return fsize ? f : (double)i; }
    };
    // a base type named by its offset in the unit (0: the generic integer)
    const Type *base_type(int cu, uint64_t off) const {
        if (!off || cu < 0 || cu >= (int)cu_start.size()) return 0;
        std::map<uint32_t, int>::const_iterator it = type_at.find(cu_start[cu] + (uint32_t)off);
        return it == type_at.end() ? 0 : &types[it->second];
    }
    // a value to a base type: a float, or an integer cut to the type's size (and sign-extended if signed)
    static Sv convert(const Sv &v, const Type *t) {
        if (t && t->enc == E_FLOAT) return Sv::real(v.num(), t->size == 8 ? 8 : 4);
        int64_t i = v.fsize ? (int64_t)v.f : v.i;
        if (t && t->size > 0 && t->size < 8) {
            uint64_t mask = ((uint64_t)1 << (8 * t->size)) - 1;
            uint64_t u = (uint64_t)i & mask;
            bool sgn = t->enc == E_SIGNED || t->enc == E_SCHAR;
            if (sgn && (u >> (8 * t->size - 1)) & 1) u |= ~mask;
            i = (int64_t)u;
        }
        return Sv(i);
    }

    Location eval(const std::vector<uint8_t> &x, const Machine &m, int64_t fb, bool have_fb, std::string &err, int cu = -1) const {
        Location L;
        std::vector<Sv> st;
        Cursor c = {x.empty() ? 0 : &x[0], x.empty() ? 0 : &x[0] + x.size()};
        int reg = -1;              // pending register location
        bool stack_value = false;
        Piece pending;
        bool have_pending = false;
        auto regval = [&](int r) -> int64_t { return m.regval(r); };
        while (c.ok()) {
            uint8_t op = c.u8();
            if (op >= 0x30 && op <= 0x4f) { st.push_back(op - 0x30); continue; }              // lit
            if (op >= 0x50 && op <= 0x6f) { reg = op - 0x50; continue; }                       // reg
            if (op >= 0x70 && op <= 0x8f) { st.push_back(regval(op - 0x70) + c.sleb()); continue; } // breg
            switch (op) {
            case 0x03: st.push_back((int64_t)c.u32()); break;                                  // addr
            case 0x06: if (!st.empty()) { uint32_t a = m.data_addr(st.back()); int64_t v = 0; for (int k = 0; k < (m.data_base ? 2 : 4); k++) v |= (int64_t)m.byte(a + k) << (8 * k); st.back() = v; } break; // deref (an address)
            case 0x08: st.push_back(c.u8()); break;
            case 0x09: st.push_back((int8_t)c.u8()); break;
            case 0x0a: st.push_back(c.u16()); break;
            case 0x0b: st.push_back((int16_t)c.u16()); break;
            case 0x0c: st.push_back(c.u32()); break;
            case 0x0d: st.push_back((int32_t)c.u32()); break;
            case 0x0e: st.push_back((int64_t)c.u64()); break;
            case 0x0f: st.push_back((int64_t)c.u64()); break;
            case 0x10: st.push_back((int64_t)c.uleb()); break;
            case 0x11: st.push_back(c.sleb()); break;
            case 0x12: if (!st.empty()) st.push_back(st.back()); break;                        // dup
            case 0x13: if (!st.empty()) st.pop_back(); break;                                   // drop
            case 0x14: if (st.size() >= 2) st.push_back(st[st.size() - 2]); break;              // over
            case 0x16: if (st.size() >= 2) std::swap(st[st.size() - 1], st[st.size() - 2]); break; // swap
            case 0x1a: case 0x1b: case 0x1c: case 0x1d: case 0x1e: case 0x21: case 0x22: case 0x24: case 0x25: case 0x26: case 0x27: {
                if (st.size() < 2) break;
                if (st.back().fsize || st[st.size() - 2].fsize) {                           // float arithmetic
                    Sv bv = st.back(); st.pop_back();
                    Sv &av = st.back();
                    int sz = std::max(av.fsize, bv.fsize);
                    double a = av.num(), b = bv.num();
                    if (op == 0x1b) av = Sv::real(b ? a / b : 0, sz);
                    else if (op == 0x1c) av = Sv::real(a - b, sz);
                    else if (op == 0x1e) av = Sv::real(a * b, sz);
                    else if (op == 0x22) av = Sv::real(a + b, sz);
                    else { err = "unsupported float operation"; L.pieces.clear(); return L; }
                    break;
                }
                int64_t b = st.back(); st.pop_back();
                int64_t &a = st.back();
                switch (op) {
                case 0x1a: a &= b; break;
                case 0x1b: a = !b ? 0 : b == -1 ? (int64_t)(0 - (uint64_t)a) : a / b; break;   // (INT64_MIN / -1 traps)
                case 0x1c: a = (int64_t)((uint64_t)a - (uint64_t)b); break;   // wrapping, as the DWARF stack is
                case 0x1d: a = !b || b == -1 ? 0 : a % b; break;
                case 0x1e: a = (int64_t)((uint64_t)a * (uint64_t)b); break;
                case 0x21: a |= b; break;
                case 0x22: a = (int64_t)((uint64_t)a + (uint64_t)b); break;
                case 0x24: a = (int64_t)((uint64_t)a << (b & 63)); break;
                case 0x25: a = (int64_t)((uint64_t)a >> (b & 63)); break;
                case 0x26: a >>= (b & 63); break;
                case 0x27: a ^= b; break;
                }
                break;
            }
            case 0x1f: if (!st.empty()) st.back() = st.back().fsize ? Sv::real(-st.back().f, st.back().fsize) : Sv(-st.back().i); break;
            case 0x29: case 0x2a: case 0x2b: case 0x2c: case 0x2d: case 0x2e: {                // eq ge gt le lt ne
                if (st.size() < 2) break;
                Sv bv = st.back(); st.pop_back();
                Sv &av = st.back();
                bool fl = av.fsize || bv.fsize;
                double a = fl ? av.num() : 0, b = fl ? bv.num() : 0;
                int64_t ai = av.i, bi = bv.i;
                bool r = op == 0x29 ? (fl ? a == b : ai == bi) : op == 0x2a ? (fl ? a >= b : ai >= bi)
                       : op == 0x2b ? (fl ? a > b : ai > bi) : op == 0x2c ? (fl ? a <= b : ai <= bi)
                       : op == 0x2d ? (fl ? a < b : ai < bi) : (fl ? a != b : ai != bi);
                av = Sv(r ? 1 : 0);
                break;
            }
            case 0xa4: case 0xf4: {                                                              // const_type
                const Type *t = base_type(cu, c.uleb());
                uint32_t n = c.u8();
                uint64_t bits = 0;
                for (uint32_t k = 0; k < n; k++) { uint8_t b = c.u8(); if (k < 8) bits |= (uint64_t)b << (8 * k); }
                if (t && t->enc == E_FLOAT && n == 4) { float f; uint32_t b32 = (uint32_t)bits; memcpy(&f, &b32, 4); st.push_back(Sv::real(f, 4)); }
                else if (t && t->enc == E_FLOAT && n == 8) { double d; memcpy(&d, &bits, 8); st.push_back(Sv::real(d, 8)); }
                else st.push_back(convert(Sv((int64_t)bits), t));
                break;
            }
            case 0xa8: case 0xf7: {                                                              // convert
                const Type *t = base_type(cu, c.uleb());
                if (!st.empty()) st.back() = convert(st.back(), t);
                break;
            }
            case 0xa9: case 0xf9: {                                                              // reinterpret
                const Type *t = base_type(cu, c.uleb());
                if (st.empty()) break;
                uint64_t bits = st.back().bits();
                if (t && t->enc == E_FLOAT && t->size == 4) { float f; uint32_t b32 = (uint32_t)bits; memcpy(&f, &b32, 4); st.back() = Sv::real(f, 4); }
                else if (t && t->enc == E_FLOAT && t->size == 8) { double d; memcpy(&d, &bits, 8); st.back() = Sv::real(d, 8); }
                else st.back() = convert(Sv((int64_t)bits), t);
                break;
            }
            case 0x20: if (!st.empty()) st.back() = ~st.back(); break;
            case 0x23: if (!st.empty()) st.back() += (int64_t)c.uleb(); else st.push_back((int64_t)c.uleb()); break; // plus_uconst
            case 0x90: reg = (int)c.uleb(); break;                                              // regx
            case 0x91: if (!have_fb) { err = "no frame base"; L.pieces.clear(); return L; } st.push_back(fb + c.sleb()); break; // fbreg
            case 0x92: { int r = (int)c.uleb(); st.push_back(regval(r) + c.sleb()); break; }   // bregx
            case 0x93: {                                                                         // piece
                Piece p;
                uint32_t n = (uint32_t)c.uleb();
                p.size = n;
                if (reg >= 0) { p.kind = Piece::REG; p.addr = (uint32_t)reg; }
                else if (!st.empty()) {
                    if (stack_value) { p.kind = Piece::VALUE; p.value = st.back().bits(); }
                    else { p.kind = Piece::MEM; p.addr = m.data_addr(st.back()); }
                } else p.kind = Piece::NONE;                                                    // optimized-out part
                L.pieces.push_back(p);
                reg = -1; st.clear(); stack_value = false;
                break;
            }
            case 0x94: { int n = c.u8(); if (!st.empty()) { uint32_t a = m.data_addr(st.back()); uint64_t v = 0; for (int k = 0; k < n && k < 8; k++) v |= (uint64_t)m.byte(a + k) << (8 * k); st.back() = (int64_t)v; } break; } // deref_size
            case 0x96: break;                                                                   // nop
            case 0x9c: if (!m.have_cfa) { err = "no call frame information"; L.pieces.clear(); return L; } st.push_back(m.cfa); break; // call_frame_cfa
            case 0x9e: {                                                                         // implicit_value
                uint32_t n = (uint32_t)c.uleb();
                Piece p; p.kind = Piece::VALUE; p.size = n;
                for (uint32_t k = 0; k < n; k++) { uint8_t b = c.u8(); if (k < 8) p.value |= (uint64_t)b << (8 * k); }
                pending = p; have_pending = true;
                break;
            }
            case 0x9f: stack_value = true; break;                                               // stack_value
            case 0xa3: case 0xf3: err = "entry value (optimized out)"; L.pieces.clear(); return L;
            default: err = "unsupported location"; L.pieces.clear(); return L;
            }
            (void)pending;
        }
        if (have_pending) { L.pieces.push_back(pending); return L; }
        if (!L.pieces.empty()) {
            // trailing piece-less part (rare) ignored
            return L;
        }
        Piece p;
        if (reg >= 0) { p.kind = Piece::REG; p.addr = (uint32_t)reg; }
        else if (!st.empty()) {
            if (stack_value) { p.kind = Piece::VALUE; p.value = st.back().bits(); }
            else { p.kind = Piece::MEM; p.addr = m.data_addr(st.back()); }
        } else { err = "optimized out"; return L; }
        L.pieces.push_back(p);
        return L;
    }

    static std::string esc_char(uint8_t ch) {
        if (ch == '\n') return "\\n";
        if (ch == '\r') return "\\r";
        if (ch == '\t') return "\\t";
        if (ch == '"') return "\\\"";
        if (ch == '\\') return "\\\\";
        if (ch < 32 || ch >= 127) { char b[8]; snprintf(b, sizeof b, "\\x%02X", ch); return b; }
        return std::string(1, (char)ch);
    }
    static std::string quote(const Machine &m, uint32_t a, int max) {
        std::string s = "\"";
        for (int i = 0; i < max; i++) {
            uint8_t ch = m.byte(a + i);
            if (!ch) return s + "\"";
            s += esc_char(ch);
        }
        return s + "...\"";
    }
    static std::string format_base(const Type &ty, const uint8_t *b, uint32_t n) {
        uint32_t sz = std::min<uint32_t>(ty.size ? ty.size : n, n);
        char buf[64];
        switch (ty.enc) {
        case E_BOOL: return load_int(b, sz, false) ? "true" : "false";
        case E_FLOAT: {
            if (sz == 4) { float f; memcpy(&f, b, 4); snprintf(buf, sizeof buf, "%g", (double)f); return buf; }
            if (sz == 8) { double d; memcpy(&d, b, 8); snprintf(buf, sizeof buf, "%g", d); return buf; }
            return "?";
        }
        case E_SCHAR: case E_UCHAR: {
            int64_t v = (int64_t)load_int(b, sz, ty.enc == E_SCHAR);
            uint8_t ch = b[0];
            if (sz == 1 && ch >= 32 && ch < 127) snprintf(buf, sizeof buf, "%lld '%s'", (long long)v, esc_char(ch).c_str());
            else snprintf(buf, sizeof buf, "%lld", (long long)v);
            return buf;
        }
        case E_SIGNED: snprintf(buf, sizeof buf, "%lld", (long long)(int64_t)load_int(b, sz, true)); return buf;
        case E_UNSIGNED: case E_ADDR: case E_UTF: default:
            snprintf(buf, sizeof buf, "%llu", (unsigned long long)load_int(b, sz, false)); return buf;
        }
    }

    int row_type(int arr) {
        // synthesize "element[dims 1..]" once per array type (cached by index)
        std::map<int, int>::iterator it = rows_cache.find(arr);
        if (it != rows_cache.end()) return it->second;
        Type t = types[arr];
        t.dims.erase(t.dims.begin());
        t.size = 0;
        types.push_back(t);
        int idx = (int)types.size() - 1;
        rows_cache[arr] = idx;
        return idx;
    }
    std::map<int, int> rows_cache;

};

// ------------------------------------------------------------ call frames --
// The canonical frame address (CFA) at a code address, from .debug_frame (DWARF 2..4 call frame information):
// the value SP had at the call. gcc for ARM gives local variables the frame base DW_OP_call_frame_cfa, so the
// variable viewer needs it. Only the CFA rule is tracked (register + offset); the other registers' rules are
// read and skipped. A frame whose CFA is an expression has no answer.
class Frames {
public:
    void clear() { fdes.clear(); cies.clear(); }
    bool empty() const { return fdes.empty(); }

    void load(Section sec) {
        clear();
        Cursor c = {sec.data, sec.data + sec.size};
        while (c.end - c.p >= 4) {
            const uint8_t *start = c.p;
            uint32_t len = c.u32();
            if (len == 0 || len == 0xFFFFFFFFu || len > (uint32_t)(c.end - c.p)) break;   // (64-bit DWARF: not used here)
            const uint8_t *next = c.p + len;
            Cursor e = {c.p, next};
            uint32_t id = e.u32();
            if (id == CIE_ID) {
                Cie ci;
                int ver = e.u8();
                std::string aug = e.cstr();
                if (ver >= 4) { e.u8(); e.u8(); }                    // address size, segment selector size
                ci.code_align = (uint32_t)e.uleb();
                ci.data_align = e.sleb();
                if (ver == 1) e.u8(); else e.uleb();                 // return address register
                ci.ok = aug.empty();                                  // .debug_frame CIEs carry no augmentation
                ci.ins = e.p;
                ci.ins_end = next;
                cies[(uint32_t)(start - sec.data)] = ci;
            } else {
                Fde f;
                f.cie = id;
                f.lo = e.u32();
                f.hi = f.lo + e.u32();
                f.ins = e.p;
                f.ins_end = next;
                fdes.push_back(f);
            }
            c.p = next;
        }
    }

    // the CFA for the machine's PC and registers
    bool cfa(const Machine &m, uint32_t &out) const {
        for (size_t i = 0; i < fdes.size(); i++) {
            const Fde &f = fdes[i];
            if (m.pc < f.lo || m.pc >= f.hi) continue;
            std::map<uint32_t, Cie>::const_iterator ci = cies.find(f.cie);
            if (ci == cies.end() || !ci->second.ok) return false;
            Rule r;
            std::vector<Rule> saved;
            uint32_t loc = f.lo;
            if (!run(ci->second, ci->second.ins, ci->second.ins_end, m.pc, loc, r, saved)) return false;
            if (!run(ci->second, f.ins, f.ins_end, m.pc, loc, r, saved)) return false;
            if (!r.valid) return false;
            out = (uint32_t)(m.regval(r.reg) + r.off);
            return true;
        }
        return false;
    }

private:
    static const uint32_t CIE_ID = 0xFFFFFFFFu;
    struct Cie {
        uint32_t code_align = 1;
        int64_t data_align = 1;
        bool ok = false;
        const uint8_t *ins = 0, *ins_end = 0;
    };
    struct Fde {
        uint32_t cie, lo, hi;
        const uint8_t *ins, *ins_end;
    };
    struct Rule {
        bool valid = false;
        int reg = 0;
        int64_t off = 0;
    };
    std::map<uint32_t, Cie> cies;   // by section offset
    std::vector<Fde> fdes;

    // runs instructions until the location passes pc; false on what cannot be followed
    static bool run(const Cie &ci, const uint8_t *p, const uint8_t *end, uint32_t pc, uint32_t &loc, Rule &r,
                    std::vector<Rule> &saved) {
        Cursor c = {p, end};
        while (c.p < c.end) {
            uint8_t op = c.u8(), hi = op & 0xC0, lo = op & 0x3F;
            uint32_t adv = 0;
            if (hi == 0x40) adv = lo;                                // DW_CFA_advance_loc
            else if (hi == 0x80) { c.uleb(); continue; }             // DW_CFA_offset
            else if (hi == 0xC0) continue;                           // DW_CFA_restore
            else switch (op) {
            case 0x00: continue;                                     // nop
            case 0x01: {                                             // set_loc
                uint32_t a = c.u32();
                if (a > pc) return true;
                loc = a;
                continue;
            }
            case 0x02: adv = c.u8(); break;                          // advance_loc1
            case 0x03: adv = c.u16(); break;                         // advance_loc2
            case 0x04: adv = c.u32(); break;                         // advance_loc4
            case 0x05: c.uleb(); c.uleb(); continue;                 // offset_extended
            case 0x06: case 0x07: case 0x08: c.uleb(); continue;     // restore_extended, undefined, same_value
            case 0x09: c.uleb(); c.uleb(); continue;                 // register
            case 0x0A: saved.push_back(r); continue;                 // remember_state
            case 0x0B: if (!saved.empty()) { r = saved.back(); saved.pop_back(); } continue; // restore_state
            case 0x0C: r.valid = true; r.reg = (int)c.uleb(); r.off = (int64_t)c.uleb(); continue; // def_cfa
            case 0x0D: r.reg = (int)c.uleb(); continue;              // def_cfa_register
            case 0x0E: r.off = (int64_t)c.uleb(); continue;          // def_cfa_offset
            case 0x0F: return false;                                 // def_cfa_expression
            case 0x10: case 0x16: c.uleb(); c.skip(c.uleb()); continue; // expression, val_expression
            case 0x11: c.uleb(); c.sleb(); continue;                 // offset_extended_sf
            case 0x12: r.valid = true; r.reg = (int)c.uleb(); r.off = c.sleb() * ci.data_align; continue; // def_cfa_sf
            case 0x13: r.off = c.sleb() * ci.data_align; continue;   // def_cfa_offset_sf
            case 0x14: c.uleb(); c.uleb(); continue;                 // val_offset
            case 0x15: c.uleb(); c.sleb(); continue;                 // val_offset_sf
            case 0x2E: c.uleb(); continue;                           // GNU_args_size
            case 0x2F: c.uleb(); c.uleb(); continue;                 // GNU_negative_offset_extended
            default: return false;
            }
            uint64_t nl = (uint64_t)loc + (uint64_t)adv * ci.code_align;
            if (nl > pc) return true;
            loc = (uint32_t)nl;
        }
        return true;
    }
};

}  // namespace dwarf

#endif
