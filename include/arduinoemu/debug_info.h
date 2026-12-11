// arduinoEmu - debug information from an .elf: function and object symbols, the DWARF line tables (v2..v5)
// mapped onto the code, the RAM sections, and the variables (dwarf.h). AVR and ARM (Thumb) images.
// SPDX-License-Identifier: MIT
#ifndef ARDUINOEMU_DEBUG_INFO_H
#define ARDUINOEMU_DEBUG_INFO_H

#include "arduinoemu/dwarf.h"
#include "arduinoemu/util.h"

#include <cxxabi.h>
#include <sys/stat.h>

#include <algorithm>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <map>
#include <string>
#include <vector>

namespace arduinoemu {

static const int STT_OBJECT = 1, STT_FUNC = 2;

struct Symbol {
    uint32_t addr, size; // code byte address (functions) or data address (objects)
    std::string name, mangled;
};

static inline std::string demangle(const std::string &s) {
    int st = 0;
    char *d = abi::__cxa_demangle(s.c_str(), 0, 0, &st);
    if (st == 0 && d) { std::string r(d); free(d); return r; }
    return s;
}
static inline std::string base_name(const std::string &p) {
    size_t k = p.rfind('/');
    return k == std::string::npos ? p : p.substr(k + 1);
}
static inline std::string dir_name(const std::string &p) {
    size_t k = p.rfind('/');
    return k == std::string::npos ? "." : p.substr(0, k);
}
static inline bool file_exists(const std::string &p) {
    struct stat st;
    return stat(p.c_str(), &st) == 0 && S_ISREG(st.st_mode);
}
static inline std::string short_name(const std::string &d) {
    size_t k = d.find('(');
    return k == std::string::npos ? d : d.substr(0, k);
}

class DebugInfo {
public:
    dwarf::Info vars;                    // types, globals, function scopes and locals (.debug_info)
    dwarf::Frames frames;                // call frame information (.debug_frame): the CFA at a PC
    struct Row { uint32_t addr; int file, line; bool end; };
    std::string elf;
    std::vector<Symbol> funcs, objs;
    std::vector<Row> rows;               // sorted by address
    std::vector<std::string> files;      // global file table
    std::vector<int32_t> word_row;       // per 2 code bytes from code_base -> row index or -1
    std::vector<uint8_t> user_word;      // per 2 code bytes from code_base -> 1 when its line is in user code
    bool arm = false;                    // an ARM (Thumb) image: real data addresses, Thumb bit in function symbols
    uint32_t code_base = 0, code_bytes = 0;
    std::vector<uint8_t> file_user;      // per file: 1 = user code, 0 = Arduino/toolchain internals
    struct Region { uint32_t start, size; };
    std::map<std::string, Region> ram_sec; // .data .bss .noinit, as data-space addresses
    std::map<std::string, uint32_t> marks; // __heap_start, __brkval, ... (data-space addresses)
    std::vector<std::string> search;     // extra directories to look for sources
    std::map<int, std::vector<std::string> > src;
    std::map<int, std::string> src_path;

    void clear() {
        elf.clear(); funcs.clear(); objs.clear(); rows.clear(); files.clear();
        word_row.clear(); user_word.clear(); file_user.clear(); src.clear(); src_path.clear(); fidx.clear();
        ram_sec.clear(); marks.clear(); vars.clear(); frames.clear(); file_data.clear();
    }
    bool loaded() const { return !elf.empty(); }
    bool has_lines() const { return !rows.empty(); }

    // Arduino core and libraries, avr-libc, GCC runtime, generated sketch wrapper, or no real path
    static bool is_internal(const std::string &p) {
        static const char *pat[] = {"/Arduino15/", "/arduino15/", "/.arduino15/", "/arduino/sketches/",
                                    "/Arduino/libraries/", "/arduino/libraries/", "/arduino-sketch-", "/arduino_build_",
                                    "/avr/include/", "avr-libc", "/libgcc/", "/gcc/avr/", "/arm-none-eabi/", "newlib",
                                    "/CMSIS/", "/libsam/"};
        if (p.empty() || p[0] != '/') return true;
        for (size_t i = 0; i < sizeof pat / sizeof pat[0]; i++)
            if (p.find(pat[i]) != std::string::npos) return true;
        return false;
    }
    bool is_user_row(int r) const { return r >= 0 && file_user[rows[r].file]; }

    int row_at(uint32_t byteaddr) const {
        uint32_t w = (byteaddr - code_base) >> 1;
        return w < word_row.size() ? word_row[w] : -1;
    }
    const Symbol *func_at(uint32_t a) const {
        size_t lo = 0, hi = funcs.size();
        while (lo < hi) { size_t m = (lo + hi) / 2; if (funcs[m].addr <= a) lo = m + 1; else hi = m; }
        if (!lo) return 0;
        const Symbol &s = funcs[lo - 1];
        return a < s.addr + std::max<uint32_t>(s.size, 2) ? &s : 0;
    }
    std::string where(uint32_t a) const {
        const Symbol *s = func_at(a);
        if (!s) return "";
        return a == s->addr ? s->name : detail::strf("%s+0x%X", s->name.c_str(), a - s->addr);
    }
    static const Symbol *find_in(const std::vector<Symbol> &v, const std::string &n) {
        for (size_t i = 0; i < v.size(); i++)
            if (v[i].name == n || v[i].mangled == n || short_name(v[i].name) == n) return &v[i];
        return 0;
    }
    std::string loc(int r) const {
        if (r < 0) return "";
        return detail::strf("%s:%d", base_name(files[rows[r].file]).c_str(), rows[r].line);
    }

    // source text of a file (cached); null when it can't be found
    const std::vector<std::string> *source(int f, std::string &path) {
        if (f < 0 || f >= (int)files.size()) return 0;
        std::map<int, std::vector<std::string> >::iterator it = src.find(f);
        if (it == src.end()) {
            std::vector<std::string> cand(1, files[f]);
            for (size_t i = 0; i < search.size(); i++) cand.push_back(search[i] + "/" + base_name(files[f]));
            std::string found;
            for (size_t i = 0; i < cand.size() && found.empty(); i++) if (file_exists(cand[i])) found = cand[i];
            std::vector<std::string> lines;
            if (!found.empty()) {
                FILE *fp = fopen(found.c_str(), "r");
                char buf[4096];
                while (fp && fgets(buf, sizeof buf, fp)) {
                    std::string l;
                    for (char *c = buf; *c && *c != '\n' && *c != '\r'; c++) {
                        if (*c == '\t') l.append(4 - l.size() % 4, ' ');
                        else l.push_back(*c);
                    }
                    lines.push_back(l);
                }
                if (fp) fclose(fp);
            }
            src_path[f] = found;
            it = src.insert(std::make_pair(f, lines)).first;
        }
        path = src_path[f].empty() ? files[f] : src_path[f];
        return src_path[f].empty() ? 0 : &it->second;
    }

    // breakpoint spec: 0xADDR | function | file:line | line (in curfile)
    bool resolve(const std::string &spec, int curfile, uint32_t &addr, std::string &err) const {
        if (spec.size() > 2 && spec[0] == '0' && (spec[1] == 'x' || spec[1] == 'X')) {
            addr = (uint32_t)strtoul(spec.c_str(), 0, 16);
            return true;
        }
        std::string file;
        int line = -1;
        size_t colon = spec.rfind(':');
        bool digits = !spec.empty() && spec.find_first_not_of("0123456789") == std::string::npos;
        if (digits) line = atoi(spec.c_str());
        else if (colon != std::string::npos && colon + 1 < spec.size() &&
                 spec.find_first_not_of("0123456789", colon + 1) == std::string::npos) {
            file = spec.substr(0, colon);
            line = atoi(spec.c_str() + colon + 1);
        }
        if (line > 0) {
            if (file.empty() && curfile < 0) { err = "no current source file for line " + spec; return false; }
            for (int l = line; l < line + 20; l++) {
                uint32_t best = UINT32_MAX;
                for (size_t i = 0; i < rows.size(); i++) {
                    const Row &r = rows[i];
                    if (r.end || r.line != l) continue;
                    bool match = file.empty() ? r.file == curfile
                                              : (files[r.file] == file || base_name(files[r.file]) == base_name(file));
                    if (match && r.addr < best) best = r.addr;
                }
                if (best != UINT32_MAX) { addr = best; return true; }
            }
            err = "no code at " + spec;
            return false;
        }
        const Symbol *s = find_in(funcs, spec);
        if (s) { addr = s->addr; return true; }
        err = "unknown location: " + spec;
        return false;
    }

    // code: [base, base + bytes) of the machine it runs on (the line and user-code maps cover it)
    bool load(const std::string &path, std::string &err, uint32_t base, uint32_t bytes, uint32_t ram_lo, uint32_t ram_hi) {
        clear();
        code_base = base;
        code_bytes = bytes;
        std::vector<uint8_t> b;
        FILE *f = fopen(path.c_str(), "rb");
        if (!f) { err = detail::strf("cannot open %s", path.c_str()); return false; }
        uint8_t tmp[65536];
        size_t n;
        while ((n = fread(tmp, 1, sizeof tmp, f)) > 0) b.insert(b.end(), tmp, tmp + n);
        fclose(f);
        if (b.size() < 52 || memcmp(&b[0], "\x7f" "ELF", 4) || b[4] != 1) { err = "not an ELF32 file"; return false; }
        auto u16 = [&](size_t o) -> uint32_t { return o + 2 <= b.size() ? (b[o] | b[o + 1] << 8) : 0; };
        auto u32 = [&](size_t o) -> uint32_t { return u16(o) | u16(o + 2) << 16; };
        arm = u16(18) == ELF_MACHINE_ARM;
        // data addresses: AVR puts SRAM at 0x800000 + n in its ELF files; ARM uses the bus addresses
        uint32_t dbase = arm ? 0 : AVR_DATA_BASE, dlo = arm ? ram_lo : AVR_DATA_BASE, dhi = arm ? ram_hi : AVR_DATA_BASE + AVR_DATA_SPAN;
        vars.data_base = dbase;
        vars.data_lo = dlo;
        vars.data_hi = dhi;
        // size: the bytes in the file (0 for SHT_NOBITS or a section past the end); msize: in memory
        struct Sec { uint32_t name, type, addr, off, size, link, msize; std::string sname; };
        std::vector<Sec> sec;
        uint32_t shoff = u32(32), shes = u16(46), shn = u16(48), shstr = u16(50);
        if (!shes || shoff + (uint64_t)shn * shes > b.size()) { err = "bad ELF section table"; return false; }
        for (uint32_t i = 0; i < shn; i++) {
            size_t h = shoff + i * shes;
            Sec s = {u32(h), u32(h + 4), u32(h + 12), u32(h + 16), u32(h + 20), u32(h + 24), 0, ""};
            s.msize = s.size;
            if (s.type == ELF_SHT_NOBITS || (uint64_t)s.off + s.size > b.size()) s.size = 0; // (.bss has no file data)
            sec.push_back(s);
        }
        auto cstr = [&](const Sec *s, uint64_t o) -> std::string {
            if (!s || o >= s->size) return "";
            const char *p = (const char *)&b[s->off + o];
            return std::string(p, strnlen(p, s->size - o));
        };
        if (shstr < sec.size())
            for (size_t i = 0; i < sec.size(); i++) sec[i].sname = cstr(&sec[shstr], sec[i].name);
        for (size_t i = 0; i < sec.size(); i++) {
            const Sec &x = sec[i];
            if ((x.sname == ".data" || x.sname == ".bss" || x.sname == ".noinit") && x.addr >= dlo && x.addr < dhi) {
                Region r = {x.addr - dbase, x.msize};
                ram_sec[x.sname] = r;
            }
        }
        auto find = [&](const char *nm) -> const Sec * {
            for (size_t i = 0; i < sec.size(); i++) if (sec[i].sname == nm && sec[i].size) return &sec[i];
            return 0;
        };

        // symbols
        for (size_t i = 0; i < sec.size(); i++) {
            if (sec[i].type != 2 || sec[i].link >= sec.size()) continue; // SHT_SYMTAB
            const Sec &st = sec[i], &ss = sec[sec[i].link];
            for (uint32_t o = st.off; o + 16 <= st.off + st.size; o += 16) {
                uint32_t val = u32(o + 4), sz = u32(o + 8);
                int type = b[o + 12] & 0xF;
                std::string nm = cstr(&ss, u32(o));
                if (nm.empty()) continue;
                Symbol s = {val, sz, demangle(nm), nm};
                if (val >= dlo && val < dhi && (nm == "__heap_start" || nm == "__brkval" || nm == "__malloc_margin" ||
                                                nm == "__malloc_heap_start" || nm == "__malloc_heap_end"))
                    marks[nm] = val - dbase;
                if (type == STT_FUNC && arm) { s.addr &= ~1u; funcs.push_back(s); }          // Thumb bit
                else if (type == STT_FUNC && val < AVR_DATA_BASE) funcs.push_back(s);
                else if (type == STT_OBJECT && val >= dlo && val < dhi) { s.addr = val - dbase; objs.push_back(s); }
            }
        }
        std::sort(funcs.begin(), funcs.end(), [](const Symbol &a, const Symbol &c) { return a.addr < c.addr || (a.addr == c.addr && a.size > c.size); });
        funcs.erase(std::unique(funcs.begin(), funcs.end(), [](const Symbol &a, const Symbol &c) { return a.addr == c.addr; }), funcs.end());

        // line tables
        const Sec *dl = find(".debug_line");
        auto blob = [&](const Sec *s) { Blob o = {s ? &b[s->off] : 0, s ? s->size : 0}; return o; };
        if (dl) parse_lines(&b[dl->off], dl->size, blob(find(".debug_line_str")), blob(find(".debug_str")));
        auto dsec = [&](const char *nm) { const Sec *x = find(nm); dwarf::Section o; if (x) { o.data = &b[x->off]; o.size = x->size; } return o; };
        vars.load(dsec(".debug_info"), dsec(".debug_abbrev"), dsec(".debug_str"), dsec(".debug_line_str"), dsec(".debug_loc"),
                  dsec(".debug_loclists"), dsec(".debug_ranges"), dsec(".debug_rnglists"));
        frames.load(dsec(".debug_frame"));
        file_data.swap(b);                   // frames points into the file's bytes: keep them
        std::stable_sort(rows.begin(), rows.end(), [](const Row &a, const Row &c) { return a.addr < c.addr || (a.addr == c.addr && a.end && !c.end); });
        for (size_t i = 0; i < files.size(); i++) file_user.push_back(!is_internal(files[i]));
        uint32_t nwords = code_bytes / 2;
        word_row.assign(nwords, -1);
        for (size_t i = 0; i < rows.size();) {
            // rows sharing an address (inlined code: loop() into main(), millis() into loop()):
            // the last one in user code wins, otherwise the last one
            size_t j = i, pick = SIZE_MAX, last = SIZE_MAX;
            for (; j < rows.size() && rows[j].addr == rows[i].addr; j++) {
                if (rows[j].end || rows[j].file < 0) continue;
                last = j;
                if (file_user[rows[j].file]) pick = j;
            }
            if (pick == SIZE_MAX) pick = last;
            if (pick != SIZE_MAX) {
                uint32_t a1 = j < rows.size() ? rows[j].addr : rows[i].addr + 2;
                for (uint32_t a = rows[i].addr; a < a1; a += 2) {
                    uint32_t w = (a - code_base) / 2;
                    if (a < code_base || w >= nwords) break;
                    word_row[w] = (int32_t)pick;
                }
            }
            i = j;
        }
        user_word.assign(nwords, 0);
        for (uint32_t w = 0; w < nwords; w++) user_word[w] = is_user_row(word_row[w]);
        elf = path;
        return true;
    }

private:
    std::vector<uint8_t> file_data;
    std::map<std::string, int> fidx;
    int file_id(const std::string &p) {
        std::map<std::string, int>::iterator it = fidx.find(p);
        if (it != fidx.end()) return it->second;
        files.push_back(p);
        return fidx[p] = (int)files.size() - 1;
    }

    struct Rd {
        const uint8_t *p, *e;
        uint8_t u8() { return p < e ? *p++ : (p = e, 0); }
        uint32_t u16() { uint32_t v = u8(); return v | (uint32_t)u8() << 8; }
        uint32_t u32() { uint32_t v = u16(); return v | u16() << 16; }
        uint64_t u64() { uint64_t v = u32(); return v | (uint64_t)u32() << 32; }
        uint64_t uleb() { uint64_t r = 0; int s = 0; uint8_t c; do { c = u8(); if (s < 64) r |= (uint64_t)(c & 0x7F) << s; s += 7; } while ((c & 0x80) && p < e); return r; }
        int64_t sleb() { int64_t r = 0; int s = 0; uint8_t c; do { c = u8(); if (s < 64) r |= (int64_t)(c & 0x7F) << s; s += 7; } while ((c & 0x80) && p < e); if (s < 64 && (c & 0x40)) r |= -((int64_t)1 << s); return r; }
        std::string str() { std::string s; while (p < e && *p) s += (char)*p++; if (p < e) p++; return s; }
        void skip(uint64_t n) { p = (uint64_t)(e - p) < n ? e : p + n; }
    };

    struct Blob {
        const uint8_t *p;
        uint32_t n;
        std::string at(uint64_t o) const {
            if (!p || o >= n) return "";
            const char *c = (const char *)p + o;
            return std::string(c, strnlen(c, n - o));
        }
    };

    void parse_lines(const uint8_t *data, uint32_t size, Blob lstr, Blob dstr) {
        Rd all = {data, data + size};
        while (all.p + 4 <= all.e) {
            uint64_t len = all.u32();
            bool off64 = false;
            if (len == 0xFFFFFFFFu) { len = all.u64(); off64 = true; }
            if (len > (uint64_t)(all.e - all.p)) break;
            const uint8_t *end = all.p + len;
            Rd r = {all.p, end};
            all.p = end;
            int ver = r.u16();
            if (ver < 2 || ver > 5) continue;
            if (ver >= 5) { r.u8(); r.u8(); }
            uint64_t hlen = off64 ? r.u64() : r.u32();
            if (hlen > (uint64_t)(end - r.p)) continue;
            const uint8_t *prog = r.p + hlen;
            int minlen = r.u8();
            if (ver >= 4) r.u8();
            bool def_stmt = r.u8();
            int lbase = (int8_t)r.u8();
            int lrange = r.u8(), obase = r.u8();
            if (!lrange) continue;
            std::vector<int> oplen(obase > 0 ? obase : 1, 0);
            for (int i = 1; i < obase; i++) oplen[i] = r.u8();
            std::vector<std::string> dirs;
            std::vector<int> fmap;
            auto join = [](const std::string &d, const std::string &f) {
                return (f.empty() || f[0] == '/' || d.empty()) ? f : d + "/" + f;
            };
            if (ver >= 5) {
                // entry-format driven tables
                auto table = [&](std::vector<std::pair<std::string, uint64_t> > &out) {
                    int nf = r.u8();
                    std::vector<std::pair<uint64_t, uint64_t> > fmt;
                    for (int i = 0; i < nf; i++) { uint64_t ct = r.uleb(); fmt.push_back(std::make_pair(ct, r.uleb())); }
                    uint64_t cnt = r.uleb();
                    if (fmt.empty()) cnt = 0;   // entries with no fields would read nothing: a crafted header
                    for (uint64_t k = 0; k < cnt && r.p < r.e; k++) {
                        std::string path;
                        uint64_t dir = 0;
                        for (size_t j = 0; j < fmt.size(); j++) {
                            std::string s;
                            uint64_t num = 0;
                            switch (fmt[j].second) {
                            case 0x08: s = r.str(); break;                                                     // string
                            case 0x1f: s = lstr.at(off64 ? r.u64() : r.u32()); break;                         // line_strp
                            case 0x0e: s = dstr.at(off64 ? r.u64() : r.u32()); break;                         // strp
                            case 0x0f: num = r.uleb(); break;
                            case 0x0b: num = r.u8(); break;
                            case 0x05: num = r.u16(); break;
                            case 0x06: num = r.u32(); break;
                            case 0x07: num = r.u64(); break;
                            case 0x1e: r.skip(16); break;
                            case 0x09: r.skip(r.uleb()); break;
                            default: r.p = r.e; break; // unsupported form: give up on this unit
                            }
                            if (fmt[j].first == 1) path = s;
                            else if (fmt[j].first == 2) dir = num;
                        }
                        out.push_back(std::make_pair(path, dir));
                    }
                };
                std::vector<std::pair<std::string, uint64_t> > d5, f5;
                table(d5);
                for (size_t i = 0; i < d5.size(); i++) dirs.push_back(d5[i].first);
                table(f5);
                for (size_t i = 0; i < f5.size(); i++)
                    fmap.push_back(file_id(join(f5[i].second < dirs.size() ? dirs[f5[i].second] : "", f5[i].first)));
            } else {
                dirs.push_back("");
                for (;;) { std::string d = r.str(); if (d.empty()) break; dirs.push_back(d); }
                fmap.push_back(-1);
                for (;;) {
                    std::string fn = r.str();
                    if (fn.empty()) break;
                    uint64_t di = r.uleb(); r.uleb(); r.uleb();
                    fmap.push_back(file_id(join(di < dirs.size() ? dirs[di] : "", fn)));
                }
            }
            // line number program
            r.p = prog;
            uint64_t addr = 0;
            int file = 1, line = 1;
            bool stmt = def_stmt;
            (void)stmt;
            auto emit = [&](bool endseq) {
                int g = (file >= 0 && file < (int)fmap.size()) ? fmap[file] : -1;
                if (g >= 0 || endseq) { Row w = {(uint32_t)addr, g, line, endseq}; rows.push_back(w); }
            };
            while (r.p < r.e) {
                int op = r.u8();
                if (op >= obase) {
                    int adj = op - obase;
                    addr += (uint64_t)(adj / lrange) * minlen;
                    line += lbase + adj % lrange;
                    emit(false);
                } else if (op == 0) {
                    uint64_t l = r.uleb();
                    if (l > (uint64_t)(r.e - r.p)) break;
                    const uint8_t *next = r.p + l;
                    int sub = l ? r.u8() : 0;
                    if (sub == 1) { emit(true); addr = 0; file = 1; line = 1; stmt = def_stmt; }
                    else if (sub == 2) { addr = 0; for (uint64_t k = 0; k + 1 < l && k < 8; k++) addr |= (uint64_t)r.u8() << (8 * k); }
                    r.p = next;
                } else switch (op) {
                    case 1: emit(false); break;
                    case 2: addr += r.uleb() * minlen; break;
                    case 3: line += (int)r.sleb(); break;
                    case 4: file = (int)r.uleb(); break;
                    case 5: r.uleb(); break;
                    case 6: stmt = !stmt; break;
                    case 7: break;
                    case 8: addr += (uint64_t)((255 - obase) / lrange) * minlen; break;
                    case 9: addr += r.u16(); break;
                    default: { for (int k = 0; k < oplen[op]; k++) r.uleb(); } break;
                }
            }
        }
    }
};


} // namespace arduinoemu

#endif
