// arduinoEmu - the AVR core's out-of-line parts: the debugger's panels (registers, peripherals, a pin's
// timer), the serial port, the DWARF view of the machine, and the disassembler.
// SPDX-License-Identifier: MIT
#include "arduinoemu/avr.h"
#include "arduinoemu/dwarf.h"

#include <cmath>

namespace arduinoemu {

using detail::strf;

static const char *const TIMER_KIND[4] = {"NORM", "CTC", "FPWM", "PCPWM"};

std::string Avr::cpu_flags_text() const {
    std::string s = "SREG ";
    const char *fl = "ITHSVNZC";
    for (int i = 0; i < 8; i++) {
        bool on = ram[SREG_A] & (0x80 >> i);
        s += on ? strf("[good][b]%c[/b][/] ", fl[i]) : strf("[dim]%c[/] ", fl[i]);
    }
    return s;
}

std::string Avr::regs_text() const {
    std::string r;
    for (int i = 0; i < 8; i++) {
        for (int c = 0; c < 4; c++) r += strf("%s[dim]%02d[/] %02X", c ? " " : "", i + c * 8, ram[i + c * 8]);
        r += "\n";
    }
    r += strf("[dim]X %04X  Y %04X  Z %04X[/]", reg16(26), reg16(28), reg16(30));
    return r;
}

std::string Avr::periph_text() const {
    std::string s;
    for (int i = 0; i < mcu->num_timers; i++) {
        const Timer &t = tm[i];
        int kind; uint16_t top; bool toc;
        timer_mode(t, kind, top, toc);
        int cs = ram[t.tccrb] & 7;
        std::string pre = cs ? (t.div[cs] ? strf("/%d", t.div[cs]) : std::string("ext")) : std::string("off");
        uint16_t cnt = t.wide ? r16(t.tcnt) : ram[t.tcnt];
        uint16_t oa = t.wide ? r16(t.ocra) : ram[t.ocra], ob = t.wide ? r16(t.ocrb) : ram[t.ocrb];
        std::string l = strf("%s %-5s %-5s C%-5u A%-5u B%u", t.name, TIMER_KIND[kind], pre.c_str(), cnt, oa, ob);
        s += (cs ? l : "[dim]" + l + "[/]") + "\n";
    }
    uint8_t b = ram[mcu->ucsrb];
    std::string u = strf("UART %s%s %.0f baud%s", b & 8 ? "TX " : "", b & 0x10 ? "RX " : "", baud(), ram[mcu->ucsra] & 2 ? " U2X" : "");
    s += ((b & 0x18) ? u : "[dim]" + u + "[/]") + "\n";
    if (mcu->has_adc) {
        static const char *refs[4] = {"AREF", "AVCC", "?", "1V1"};
        uint8_t ad = ram[ADCSRA];
        std::string a = strf("ADC  %s mux %d ref %s%s", ad & 0x80 ? "on " : "off", ram[ADMUX] & 0xF, refs[ram[ADMUX] >> 6], ad & 0x40 ? " busy" : "");
        s += ((ad & 0x80) ? a : "[dim]" + a + "[/]") + "\n";
    } else {
        uint8_t ac = ram[0x28]; // ACSR
        std::string a = strf("ACMP %s out %d", (ac & 0x80) ? "off" : "on", (ac >> 5) & 1);
        s += ((ac & 0x80) ? "[dim]" + a + "[/]" : a) + "\n";
    }
    uint8_t wd = ram[mcu->wdtcsr];
    s += strf("EEPROM wr %u  WDT %s\n", ee_writes, wd & 0x48 ? strf("%s%s p%d", wd & 8 ? "R" : "", wd & 0x40 ? "I" : "", (wd & 7) | ((wd >> 2) & 8)).c_str() : "off");
    if (mcu->type == MCU_ATMEGA328P)
        s += strf("[dim]SPI %s  TWI %s  SLEEP %s[/]\n", ram[SPCR] & 0x40 ? "on" : "off", ram[TWCR] & 4 ? "on" : "off", ram[SMCR] & 1 ? "en" : "off");
    else
        s += strf("[dim]USI %s  SLEEP %s[/]\n", (ram[0x2D] & 0x30) ? "on" : "off", (ram[0x55] & 0x20) ? "en" : "off");
    s += strf("IRQ  I=%d last %s\n", (ram[SREG_A] >> 7) & 1, last_irq ? mcu->irq_names[last_irq] : "-");
    std::string ic;
    for (int v = 1; v < mcu->num_irqs; v++)
        if (irq_count[v]) ic += strf("%s:%llu ", mcu->irq_names[v], (unsigned long long)irq_count[v]);
    if (!ic.empty()) s += "[dim]" + ic + "[/]";
    return s;
}

std::vector<SerialInfo> Avr::serial_ports() const {
    SerialInfo i;
    uint8_t b = ram[mcu->ucsrb];
    i.name = "Serial";
    i.tx_on = b & 0x08;
    i.rx_on = b & 0x10;
    i.baud = (b & 0x18) ? baud() : 0;
    i.txn = us.txn;
    i.rxn = us.rxn;
    return std::vector<SerialInfo>(1, i);
}

void Avr::pin_detail(int pin, std::vector<PinRow> &rows) const {
    int p = pin_port(pin), b = pin_bit(pin);
    std::string md = pin_mode(pin);
    if (md == "TX" || md == "RX") {
        int bc = uart_bitcyc();
        rows.push_back(PinRow("baud", strf("%.0f  8N1%s", baud(), ram[mcu->ucsra] & 2 ? " U2X" : ""), false));
        rows.push_back(PinRow("bit", detail::fmt_time(bc / f_cpu) + "  byte " + detail::fmt_time(10 * bc / f_cpu), false));
        rows.push_back(PinRow("bytes", strf("TX %llu  RX %llu", (unsigned long long)us.txn, (unsigned long long)us.rxn), false));
        return;
    }
    for (int t = 0; t < mcu->num_timers; t++)
        for (int ch = 0; ch < 2; ch++) {
            const Timer &T = tm[t];
            if ((ch ? T.pb : T.pa) != p || (ch ? T.bb : T.ba) != b || !oc_connected(T, ch)) continue;
            int kind; uint16_t top; bool toc;
            timer_mode(T, kind, top, toc);
            int cs = ram[T.tccrb] & 7, dv = cs ? T.div[cs] : 0;
            uint16_t ocr = T.wide ? r16(ch ? T.ocrb : T.ocra) : ram[ch ? T.ocrb : T.ocra];
            rows.push_back(PinRow("timer", strf("%s OC%c %s /%d", T.name, ch ? 'B' : 'A', TIMER_KIND[kind], dv), true));
            rows.push_back(PinRow("ocr", strf("%u of TOP %u", ocr, top), true));
            if (dv) {
                double ef = kind == K_PC ? f_cpu / (2.0 * dv * top) : kind == K_CTC ? f_cpu / (2.0 * dv * (top + 1)) : f_cpu / ((double)dv * (top + 1));
                rows.push_back(PinRow("expect", strf("%.2f Hz", ef), true));
            }
        }
}

static uint8_t avr_byte(const void *ctx, uint32_t a) { return static_cast<const Avr *>(ctx)->peek(a); }

void Avr::dwarf_state(dwarf::Machine &dm) const {
    dm.nregs = 32;
    dm.reg_bytes = 1;
    dm.sp_reg = 32;
    for (int i = 0; i < 32; i++) dm.regs[i] = ram[i];
    dm.sp = sp();
    dm.pc = pc * 2;
    dm.data_base = AVR_DATA_BASE;
    dm.mem_lo = 0;
    dm.mem_hi = (uint32_t)ram.size();
    dm.mem = this;
    dm.byte_fn = avr_byte;
}

static std::string io_name(int a) {
    static const struct { int a; const char *n; } t[] = {
        {0x23, "PINB"}, {0x24, "DDRB"}, {0x25, "PORTB"}, {0x26, "PINC"}, {0x27, "DDRC"}, {0x28, "PORTC"},
        {0x29, "PIND"}, {0x2A, "DDRD"}, {0x2B, "PORTD"}, {0x35, "TIFR0"}, {0x36, "TIFR1"}, {0x37, "TIFR2"},
        {0x3B, "PCIFR"}, {0x3C, "EIFR"}, {0x3D, "EIMSK"}, {0x3E, "GPIOR0"}, {0x3F, "EECR"}, {0x40, "EEDR"},
        {0x41, "EEARL"}, {0x42, "EEARH"}, {0x44, "TCCR0A"}, {0x45, "TCCR0B"}, {0x46, "TCNT0"}, {0x47, "OCR0A"},
        {0x48, "OCR0B"}, {0x4C, "SPCR"}, {0x4D, "SPSR"}, {0x4E, "SPDR"}, {0x53, "SMCR"}, {0x54, "MCUSR"},
        {0x55, "MCUCR"}, {0x5D, "SPL"}, {0x5E, "SPH"}, {0x5F, "SREG"}};
    for (size_t i = 0; i < sizeof t / sizeof t[0]; i++) if (t[i].a == a) return t[i].n;
    return detail::strf("0x%02X", a - 0x20);
}

// one instruction at word address a; returns its length in words
static int disasm_avr(const Avr &m, uint32_t a, std::string &o, Machine::SymbolFn symfn, void *ctx) {
    const uint32_t PC_MASK = m.pc_mask;
    auto sym = [&](uint32_t byteaddr) -> std::string {
        if (!symfn) return "";
        std::string w = symfn(ctx, byteaddr);
        return w.empty() ? "" : " <" + w + ">";
    };
    uint16_t op = m.flash[a & PC_MASK], nx = m.flash[(a + 1) & PC_MASK];
    int d = (op >> 4) & 0x1F, r = (op & 0xF) | ((op >> 5) & 0x10), dh = 16 + ((op >> 4) & 0xF);
    int K = ((op >> 4) & 0xF0) | (op & 0xF);
    static const char *alu[4][4] = {{"", "cpc", "sbc", "add"}, {"cpse", "cp", "sub", "adc"},
                                    {"and", "eor", "or", "mov"}, {"", "", "", ""}};
    static const char *imm[5] = {"cpi", "sbci", "subi", "ori", "andi"};
    static const char *one[8] = {"com", "neg", "swap", "inc", "?", "asr", "lsr", "ror"};
    static const char *brs[2][8] = {{"brcs", "breq", "brmi", "brvs", "brlt", "brhs", "brts", "brie"},
                                    {"brcc", "brne", "brpl", "brvc", "brge", "brhc", "brtc", "brid"}};
    static const char *fl = "cznvshti";
    int words = 1;
    switch (op >> 12) {
    case 0x0: case 0x1: case 0x2: {
        int g = op >> 12, s = (op >> 10) & 3;
        if (g == 0 && s == 0) {
            if (op == 0) o = "nop";
            else if ((op >> 8) == 1) o = detail::strf("movw r%d,r%d", ((op >> 4) & 0xF) * 2, (op & 0xF) * 2);
            else if ((op >> 8) == 2) o = detail::strf("muls r%d,r%d", dh, 16 + (op & 0xF));
            else {
                static const char *mm[4] = {"mulsu", "fmul", "fmuls", "fmulsu"};
                o = detail::strf("%s r%d,r%d", mm[((op >> 6) & 2) | ((op >> 3) & 1)], 16 + ((op >> 4) & 7), 16 + (op & 7));
            }
        } else if (d == r && g == 0 && s == 3) o = detail::strf("lsl r%d", d);
        else if (d == r && g == 1 && s == 3) o = detail::strf("rol r%d", d);
        else if (d == r && g == 2 && s == 1) o = detail::strf("clr r%d", d);
        else if (d == r && g == 2 && s == 0) o = detail::strf("tst r%d", d);
        else o = detail::strf("%s r%d,r%d", alu[g][s], d, r);
        break;
    }
    case 0x3: case 0x4: case 0x5: case 0x6: case 0x7:
        o = detail::strf("%s r%d,0x%02X", imm[(op >> 12) - 3], dh, K);
        break;
    case 0x8: case 0xA: {
        int q = (op & 7) | ((op >> 7) & 0x18) | ((op >> 8) & 0x20);
        char p = (op & 8) ? 'Y' : 'Z';
        std::string ptr = q ? detail::strf("%c+%d", p, q) : std::string(1, p);
        o = (op & 0x200) ? detail::strf("st%s %s,r%d", q ? "d" : "", ptr.c_str(), d) : detail::strf("ld%s r%d,%s", q ? "d" : "", d, ptr.c_str());
        break;
    }
    case 0x9: {
        int g = (op >> 9) & 7, lo = op & 0xF;
        if (g <= 1) {
            bool st = g;
            static const char *pm[16] = {"", "Z+", "-Z", "", "Z", "Z+", "Z", "Z+", "", "Y+", "-Y", "", "X", "X+", "-X", ""};
            if (lo == 0) { o = st ? detail::strf("sts 0x%04X,r%d", nx, d) : detail::strf("lds r%d,0x%04X", d, nx); words = 2; }
            else if (lo == 0xF) o = detail::strf("%s r%d", st ? "push" : "pop", d);
            else if (lo >= 4 && lo <= 7 && !st) o = detail::strf("%s r%d,%s", lo < 6 ? "lpm" : "elpm", d, pm[lo]);
            else if (*pm[lo]) o = st ? detail::strf("st %s,r%d", pm[lo], d) : detail::strf("ld r%d,%s", d, pm[lo]);
            else o = detail::strf(".word 0x%04X", op);
        } else if (g == 2) {
            if (lo < 8 && lo != 4) o = detail::strf("%s r%d", one[lo], d);
            else if (lo == 0xA) o = detail::strf("dec r%d", d);
            else if (lo >= 0xC) {
                uint32_t k = ((uint32_t)(((op >> 3) & 0x3E) | (op & 1)) << 16) | nx;
                o = detail::strf("%s 0x%04X", (lo & 2) ? "call" : "jmp", k * 2) + sym(k * 2);
                words = 2;
            } else if (lo == 8 && !(op & 0x100)) o = detail::strf("%s%c", (op & 0x80) ? "cl" : "se", fl[(op >> 4) & 7]);
            else switch (op) {
                case 0x9508: o = "ret"; break;
                case 0x9518: o = "reti"; break;
                case 0x9588: o = "sleep"; break;
                case 0x9598: o = "break"; break;
                case 0x95A8: o = "wdr"; break;
                case 0x95C8: o = "lpm"; break;
                case 0x95E8: o = "spm"; break;
                case 0x9409: o = "ijmp"; break;
                case 0x9509: o = "icall"; break;
                case 0x9419: o = "eijmp"; break;
                case 0x9519: o = "eicall"; break;
                default: o = detail::strf(".word 0x%04X", op);
            }
        } else if (g == 3) o = detail::strf("%s r%d,%d", (op & 0x100) ? "sbiw" : "adiw", 24 + ((op >> 3) & 6), ((op >> 2) & 0x30) | (op & 0xF));
        else if (g <= 5) {
            static const char *bi[4] = {"cbi", "sbic", "sbi", "sbis"};
            o = detail::strf("%s %s,%d", bi[(op >> 8) & 3], io_name(0x20 + ((op >> 3) & 0x1F)).c_str(), op & 7);
        } else o = detail::strf("mul r%d,r%d", d, r);
        break;
    }
    case 0xB: {
        std::string io = io_name(0x20 + (((op >> 5) & 0x30) | (op & 0xF)));
        o = (op & 0x800) ? detail::strf("out %s,r%d", io.c_str(), d) : detail::strf("in r%d,%s", d, io.c_str());
        break;
    }
    case 0xC: case 0xD: {
        int k = (int16_t)(op << 4) >> 4;
        uint32_t t = ((a + 1 + k) & PC_MASK) * 2;
        o = detail::strf("%s 0x%04X", (op >> 12) == 0xC ? "rjmp" : "rcall", t) + ((op >> 12) == 0xD ? sym(t) : std::string());
        break;
    }
    case 0xE: o = K == 0xFF ? detail::strf("ser r%d", dh) : detail::strf("ldi r%d,0x%02X", dh, K); break;
    case 0xF: {
        int s = (op >> 10) & 3, b = op & 7;
        if (s <= 1) o = detail::strf("%s 0x%04X", brs[s][b], ((a + 1 + ((int8_t)(((op >> 3) & 0x7F) << 1) >> 1)) & PC_MASK) * 2);
        else if (s == 2) o = detail::strf("%s r%d,%d", (op & 0x200) ? "bst" : "bld", d, b);
        else o = detail::strf("%s r%d,%d", (op & 0x200) ? "sbrs" : "sbrc", d, b);
        break;
    }
    }
    return words;
}

int Avr::disasm(uint32_t addr, std::string &out, SymbolFn sym, void *ctx) const { return 2 * disasm_avr(*this, addr / 2, out, sym, ctx); }

std::unique_ptr<Machine> make_avr(Board b, const Options &o) { return std::unique_ptr<Machine>(new Avr(b, o)); }

} // namespace arduinoemu
