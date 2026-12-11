// arduinoEmu - what every board shares: the board table, firmware files, the pin history.
// SPDX-License-Identifier: MIT
#include "arduinoemu/machine.h"
#include "arduinoemu/boards.h"

#include <algorithm>
#include <cctype>
#include <cerrno>
#include <cstdio>
#include <cstdlib>
#include <cstring>

namespace arduinoemu {

static const uint32_t ELF_MACHINE_ARM = 40;
static const uint32_t DUE_FLASH = 0x80000, DUE_FLASH_END = 0x100000;
static const uint32_t PLOG_BIG = 1u << 17, PLOG_SMALL = 1u << 15; // pin-log entries: 70-pin boards get fewer
static const int PLOG_SMALL_PINS = 40;

const BoardInfo BOARDS[NUM_BOARDS] = {
    {BOARD_NANO, ARCH_AVR, "Arduino Nano", "ATmega328P", "nano atmega328p", 16e6, 0, 32768, 2048, 0x100, 0x900, 1024,
     20, PIN_NAME_328P, "BCD", 14, 8, 5.0, 26, IRQ_NAMES_328P},
    {BOARD_TINY2313, ARCH_AVR, "ATtiny2313", "ATtiny2313", "attiny2313 attiny2313a tiny", 16e6, 0, 2048, 0, 0x60, 0xE0, 128,
     18, PIN_NAME_2313, "BAD", 99, 0, 5.0, 19, IRQ_NAMES_2313},
    {BOARD_MEGA, ARCH_AVR, "Arduino Mega 2560", "ATmega2560", "mega mega2560 atmega2560", 16e6, 0, 262144, 8192, 0x200, 0x2200,
     4096, 70, PIN_NAME_2560, "ABCDEFGHJKL", 54, 16, 5.0, 57, IRQ_NAMES_2560},
    {BOARD_ZERO, ARCH_ARM, "Arduino Zero", "ATSAMD21G18A", "zero genuino_zero samd21 atsamd21g18a", 48e6, 0, 262144, 8192,
     0x20000000, 0x20008000, 0, 27, PIN_NAME_ZERO, "AB", 14, 6, 3.3, 16 + 28, IRQ_NAMES_ZERO},
    {BOARD_DUE, ARCH_ARM, "Arduino Due", "ATSAM3X8E", "due sam3x8e atsam3x8e", 84e6, 0x80000, 524288, 0,
     0x20070000, 0x20088000, 0, 70, PIN_NAME_DUE, "ABCD", 54, 12, 3.3, 16 + 45, IRQ_NAMES_DUE},
};

int find_board(const std::string &name) {
    std::string l = name;
    for (size_t i = 0; i < l.size(); i++) l[i] = (char)tolower((unsigned char)l[i]);
    for (int b = 0; b < NUM_BOARDS; b++) {
        std::string a = std::string(" ") + BOARDS[b].aliases + " ";
        if (a.find(" " + l + " ") != std::string::npos) return b;
    }
    return -1;
}

static uint32_t le16(const uint8_t *p) { return (uint32_t)p[0] | (uint32_t)p[1] << 8; }
static uint32_t le32(const uint8_t *p) { return le16(p) | le16(p + 2) << 16; }

static bool slurp(const std::string &path, std::vector<uint8_t> &buf, std::string &err) {
    FILE *f = fopen(path.c_str(), "rb");
    if (!f) { char b[512]; snprintf(b, sizeof b, "cannot open %s: %s", path.c_str(), strerror(errno)); err = b; return false; }
    uint8_t tmp[65536];
    size_t n;
    while ((n = fread(tmp, 1, sizeof tmp, f)) > 0) buf.insert(buf.end(), tmp, tmp + n);
    fclose(f);
    return true;
}

// AVR: the e_flags machine (avr5 Nano, avr6 Mega, avr25 ATtiny2313). ARM: a load at 0x80000 is the Due.
int elf_board(const std::string &path) {
    std::vector<uint8_t> b;
    std::string err;
    if (!slurp(path, b, err) || b.size() < 52 || b[0] != 0x7F || b[1] != 'E' || b[2] != 'L' || b[3] != 'F') return -1;
    uint32_t mach = le16(&b[18]);
    if (mach == ELF_MACHINE_ARM) {
        uint32_t phoff = le32(&b[28]), phes = le16(&b[42]), phn = le16(&b[44]);
        for (uint32_t i = 0; i < phn; i++) {
            size_t ph = phoff + (size_t)i * phes;
            if (ph + 32 > b.size()) break;
            if (le32(&b[ph]) != 1 || !le32(&b[ph + 16])) continue;
            uint32_t pa = le32(&b[ph + 12]);
            if (pa >= DUE_FLASH && pa < DUE_FLASH_END) return BOARD_DUE;
        }
        return BOARD_ZERO;
    }
    int arch = b[36] & 0x7F;
    return arch == 25 ? BOARD_TINY2313 : arch == 6 ? BOARD_MEGA : arch == 5 ? BOARD_NANO : -1;
}

static const uint32_t PT_LOAD = 1, SHT_NOBITS = 8, SHF_ALLOC = 2;
static const uint32_t ELF32_PHDR_SIZE = 32, ELF32_SHDR_SIZE = 40;
static const size_t MAX_IMAGE_BYTES = 16u << 20;   // far above any board's flash: a larger load is not firmware

bool read_firmware(const std::string &path, uint32_t bin_base, std::vector<Segment> &segs, std::string &err) {
    std::vector<uint8_t> buf;
    segs.clear();
    if (!slurp(path, buf, err)) return false;
    std::string ext;
    size_t dot = path.rfind('.');
    if (dot != std::string::npos) ext = path.substr(dot);
    for (size_t i = 0; i < ext.size(); i++) ext[i] = (char)tolower((unsigned char)ext[i]);

    if (buf.size() > 52 && buf[0] == 0x7F && buf[1] == 'E' && buf[2] == 'L' && buf[3] == 'F') {
        uint32_t phoff = le32(&buf[28]), phes = le16(&buf[42]), phn = le16(&buf[44]);
        uint32_t shoff = le32(&buf[32]), shes = le16(&buf[46]), shn = le16(&buf[48]);
        if (phes < ELF32_PHDR_SIZE) phn = 0;          // overlapping headers: a crafted file
        if (shes < ELF32_SHDR_SIZE) shn = 0;
        size_t total = 0;
        for (uint32_t i = 0; i < phn; i++) {
            size_t ph = phoff + (size_t)i * phes;
            if (ph + 32 > buf.size()) break;
            if (le32(&buf[ph]) != PT_LOAD) continue;
            uint32_t off = le32(&buf[ph + 4]), paddr = le32(&buf[ph + 12]), fsz = le32(&buf[ph + 16]);
            if (!fsz || off >= buf.size()) continue;
            fsz = (uint32_t)std::min<uint64_t>(fsz, buf.size() - off);   // the segment's bytes in the file
            // a segment can start with the ELF and program headers and padding (arm-none-eabi-ld puts the
            // Zero's .text at 0x2000 in a segment from address 0): load from its first section's bytes
            uint64_t first = (uint64_t)off + fsz;
            for (uint32_t k = 0; k < shn; k++) {
                size_t sh = shoff + (size_t)k * shes;
                if (sh + 40 > buf.size()) break;
                uint32_t type = le32(&buf[sh + 4]), flags = le32(&buf[sh + 8]), so = le32(&buf[sh + 16]), ssz = le32(&buf[sh + 20]);
                if (type == SHT_NOBITS || !(flags & SHF_ALLOC) || !ssz) continue;
                if (so >= off && (uint64_t)so < (uint64_t)off + fsz) first = std::min<uint64_t>(first, so);
            }
            if (first >= (uint64_t)off + fsz) first = off;    // (no section table: the whole segment)
            Segment s;
            s.addr = paddr + (uint32_t)(first - off);
            s.data.assign(buf.begin() + (size_t)first, buf.begin() + (size_t)off + fsz);
            total += s.data.size();
            if (total > MAX_IMAGE_BYTES) { err = "the .elf loads more than " + std::to_string(MAX_IMAGE_BYTES >> 20) + " MB: not firmware"; return false; }
            segs.push_back(s);
        }
    } else if (ext == ".hex" || (!buf.empty() && buf[0] == ':')) {
        std::string s(buf.begin(), buf.end());
        uint32_t base = 0;
        size_t p = 0;
        int line = 0;
        while ((p = s.find(':', p)) != std::string::npos) {
            line++;
            auto hx = [&](size_t o) -> int {
                if (o + 2 > s.size() || !isxdigit((unsigned char)s[o]) || !isxdigit((unsigned char)s[o + 1])) return -1;
                return (int)strtol(s.substr(o, 2).c_str(), 0, 16);
            };
            char eb[64];
            int cnt = hx(p + 1), ah = hx(p + 3), al = hx(p + 5), ty = hx(p + 7);
            if (cnt < 0 || ah < 0 || al < 0 || ty < 0) { snprintf(eb, sizeof eb, "bad HEX record at line %d", line); err = eb; return false; }
            int sum = cnt + ah + al + ty;
            std::vector<uint8_t> d;
            for (int i = 0; i < cnt; i++) {
                int v = hx(p + 9 + 2 * i);
                if (v < 0) { snprintf(eb, sizeof eb, "bad HEX data at line %d", line); err = eb; return false; }
                d.push_back((uint8_t)v);
                sum += v;
            }
            int ck = hx(p + 9 + 2 * cnt);
            if (ck < 0 || ((sum + ck) & 0xFF)) { snprintf(eb, sizeof eb, "HEX checksum error at line %d", line); err = eb; return false; }
            uint32_t addr = base + (uint32_t)((ah << 8) | al);
            if (ty == 0) {
                if (!segs.empty() && segs.back().addr + segs.back().data.size() == addr)
                    segs.back().data.insert(segs.back().data.end(), d.begin(), d.end());
                else { Segment g; g.addr = addr; g.data = d; segs.push_back(g); }
            } else if (ty == 1) break;
            else if (ty == 2 && cnt == 2) base = (uint32_t)((d[0] << 8) | d[1]) << 4;
            else if (ty == 4 && cnt == 2) base = (uint32_t)((d[0] << 8) | d[1]) << 16;
            p += 11 + 2 * (size_t)cnt;
        }
    } else {
        Segment g;
        g.addr = bin_base;
        g.data = buf;
        segs.push_back(g);
    }
    return true;
}

// ------------------------------------------------------------------ Machine
Machine::Machine(const BoardInfo &b, const Options &o)
    : board(b), f_cpu(o.f_cpu > 0 ? o.f_cpu : b.f_cpu), flash_size(o.flash_bytes ? o.flash_bytes : b.flash_size),
      ram_start(b.ram_start), ram_end(o.ram_bytes ? b.ram_start + o.ram_bytes : b.ram_end), plog_len(b.npins > PLOG_SMALL_PINS ? PLOG_SMALL : PLOG_BIG) {
    for (int i = 0; i < MAX_PINS; i++) { ext[i] = -1; pcount[i] = 0; }
    static const uint16_t ADC_DEFAULT[MAX_ADC] = {512, 256, 768, 1023, 0, 100, 600, 900, 512, 256, 768, 1023, 0, 100, 600, 900};
    memcpy(adcv, ADC_DEFAULT, sizeof adcv);
}

void Machine::init_logs() {
    for (int i = 0; i < MAX_PINS; i++) plog[i].assign(i < board.npins ? plog_len : 1, 0);
    bp.assign(flash_size / 2, 0);
}

bool Machine::load(const std::string &path, std::string &err, int &size) {
    std::vector<Segment> segs;
    // an ARM .bin starts after a bootloader that sits at the start of flash (the Zero's 8 KB); AVR boot sections sit at the end
    uint32_t bin_base = board.flash_base + (board.arch == ARCH_ARM ? board.boot_bytes : 0);
    if (!read_firmware(path, bin_base, segs, err)) return false;
    std::vector<uint8_t> img(flash_size, 0xFF);
    uint32_t lo = 0xFFFFFFFF, hi = 0;
    for (size_t k = 0; k < segs.size(); k++) {
        const Segment &s = segs[k];
        bool bin = segs.size() == 1 && s.addr == bin_base && path.size() > 4 && (path.substr(path.size() - 4) == ".bin" || path.substr(path.size() - 4) == ".BIN");
        if (bin && s.data.size() > flash_size - (bin_base - board.flash_base)) {
            char b[96];
            snprintf(b, sizeof b, "image too large (%zu > %u bytes)", s.data.size(), flash_size - (bin_base - board.flash_base));
            err = b;
            return false;
        }
        for (size_t i = 0; i < s.data.size(); i++) {
            uint32_t a = s.addr + (uint32_t)i - board.flash_base;
            if (s.addr + i < board.flash_base || a >= flash_size) continue;
            img[a] = s.data[i];
            lo = std::min(lo, a);
            hi = std::max(hi, a + 1);
        }
    }
    if (hi == 0) { err = "firmware is empty"; return false; }
    set_flash(img);
    size = (int)(board.arch == ARCH_AVR ? hi : hi - lo);
    return true;
}

uint64_t Machine::log_idx(int i, uint64_t t) const { // #events with cycle <= t
    uint64_t lo = pcount[i] > plog_len ? pcount[i] - plog_len : 0, hi = pcount[i];
    while (lo < hi) {
        uint64_t m = (lo + hi) / 2;
        if (ev_cyc(i, m) <= t) lo = m + 1; else hi = m;
    }
    return lo;
}
int Machine::level_at(int i, uint64_t t) const {
    uint64_t oldest = pcount[i] > plog_len ? pcount[i] - plog_len : 0;
    if (pcount[i] == 0) return level(i);
    uint64_t k = log_idx(i, t);
    if (k == oldest) return !ev_lvl(i, oldest);
    return ev_lvl(i, k - 1);
}
static const uint64_t MEASURE_MAX_EDGES = 20000;
void Machine::measure(int i, uint64_t ta, uint64_t tb, double &freq, double &duty) const {
    freq = 0; duty = 0;
    if (tb <= ta) return;
    uint64_t k0 = log_idx(i, ta), k1 = log_idx(i, tb);
    if (k1 - k0 > MEASURE_MAX_EDGES) { k0 = k1 - MEASURE_MAX_EDGES; ta = ev_cyc(i, k0); k0++; }
    int lvl = level_at(i, ta);
    uint64_t t = ta, high = 0, first = 0, last = 0;
    int rises = 0;
    for (uint64_t k = k0; k < k1; k++) {
        uint64_t c = ev_cyc(i, k);
        if (lvl) high += c - t;
        t = c;
        lvl = ev_lvl(i, k);
        if (lvl) { if (!rises) first = c; last = c; rises++; }
    }
    if (lvl) high += tb - t;
    duty = (double)high / (double)(tb - ta);
    if (rises >= 2 && last > first) freq = (rises - 1) * f_cpu / (double)(last - first);
}
Pulses Machine::pulses(int i, uint64_t ta, uint64_t tb) const {
    Pulses r;
    memset(&r, 0, sizeof r);
    if (tb <= ta) return r;
    uint64_t k0 = log_idx(i, ta), k1 = log_idx(i, tb);
    if (k1 - k0 > MEASURE_MAX_EDGES) { k0 = k1 - MEASURE_MAX_EDGES; ta = ev_cyc(i, k0); k0++; }
    int lvl = level_at(i, ta);
    uint64_t t = ta, high = 0, first_rise = 0, last_rise = 0, hsum = 0, lsum = 0;
    uint64_t hmin = UINT64_MAX, hmax = 0;
    bool bounded = false;
    for (uint64_t k = k0; k < k1; k++) {
        uint64_t c = ev_cyc(i, k);
        uint64_t len = c - t;
        if (lvl) high += len;
        if (bounded) {
            if (lvl) { hsum += len; r.highs++; hmin = std::min(hmin, len); hmax = std::max(hmax, len); }
            else { lsum += len; r.lows++; }
        }
        t = c;
        lvl = ev_lvl(i, k);
        bounded = true;
        r.last_edge = c;
        if (lvl) { if (!r.rises) first_rise = c; last_rise = c; r.rises++; } else r.falls++;
    }
    if (lvl) high += tb - t;
    r.duty = (double)high / (double)(tb - ta);
    if (r.rises >= 2 && last_rise > first_rise) {
        r.period = (double)(last_rise - first_rise) / f_cpu / (r.rises - 1);
        r.freq = 1 / r.period;
    }
    if (r.highs) { r.hi_avg = (double)hsum / f_cpu / r.highs; r.hi_min = (double)hmin / f_cpu; r.hi_max = (double)hmax / f_cpu; }
    if (r.lows) r.lo_avg = (double)lsum / f_cpu / r.lows;
    return r;
}

std::unique_ptr<Machine> create_machine(Board b, const Options &o) {
    switch (BOARDS[b].arch) {
    case ARCH_AVR: return make_avr(b, o);
    default: return b == BOARD_ZERO ? make_samd21(o) : make_sam3x(o);
    }
}

} // namespace arduinoemu
