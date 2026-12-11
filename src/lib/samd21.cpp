// arduinoEmu - the ATSAMD21G18A on the Arduino Zero: PORT, SERCOM USART, TC3..5, TCC0..2, ADC, DAC, EIC, and the
// clock / power registers the Arduino core polls (they report ready at once). Peripherals run from the 48 MHz
// GCLK0, as the core sets them up. Events (timer edges, UART bits, ADC results) are scheduled, not polled.
// Reference: SAM D21 datasheet (DS40001882), ArduinoCore-samd 1.8.x.
// SPDX-License-Identifier: MIT
#include "arduinoemu/arm_machine.h"
#include "arduinoemu/boards.h"

#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <cstring>

namespace arduinoemu {

namespace {

std::string fmt(const char *f, ...) __attribute__((format(printf, 1, 2)));
std::string fmt(const char *f, ...) {
    char b[256];
    va_list ap;
    va_start(ap, f);
    vsnprintf(b, sizeof b, f, ap);
    va_end(ap);
    return b;
}

// ---- memory map
const uint32_t PORT_BASE = 0x41004400, PORT_IOBUS = 0x60000000, PORT_GROUP = 0x80;
const uint32_t SERCOM_BASE = 0x42000800, SERCOM_STRIDE = 0x400;
const uint32_t TCC_BASE = 0x42002000, TIMER_STRIDE = 0x400;   // TCC0..2 then TC3..5, one stride apart
const uint32_t ADC_BASE = 0x42004000, DAC_BASE = 0x42004800, EIC_BASE = 0x40001800;
const uint32_t SYSCTRL_PCLKSR = 0x4000080C, GCLK_STATUS = 0x40000C01, PM_RCAUSE = 0x40000438;
const uint32_t NVMCTRL_INTFLAG = 0x41004014, NVM_CAL_LO = 0x00800000, NVM_CAL_HI = 0x00810000;
const uint32_t USB_BASE = 0x41005000;
const uint32_t PCLKSR_READY = 0x000189DF;   // every oscillator / DFLL / DPLL ready and locked, no BOD detection
const int NSERCOM = 6, NTCC = 3, NTC = 3, NPORT = 2;
const int CONSOLE_SERCOM = 5;

// ---- interrupts
enum { IRQ_EIC = 4, IRQ_USB = 7, IRQ_SERCOM0 = 9, IRQ_TCC0 = 15, IRQ_TC3 = 18, IRQ_ADC = 23, IRQ_DAC = 25, NIRQ = 28 };
const int PRIO_BITS = 2;

// ---- the board: Arduino pin -> (port, bit), ADC input -> AIN
const int8_t PIN_MAP[27][2] = {
    {0, 11}, {0, 10}, {0, 14}, {0, 9}, {0, 8}, {0, 15}, {0, 20}, {0, 21}, {0, 6}, {0, 7}, {0, 18}, {0, 16}, {0, 19}, {0, 17},
    {0, 2}, {1, 8}, {1, 9}, {0, 4}, {0, 5}, {1, 2}, {0, 22}, {0, 23}, {0, 12}, {1, 10}, {1, 11}, {1, 3}, {0, 27}};
const int ADC_AIN[6] = {0, 2, 3, 4, 5, 10};
// SERCOM USART pins used by the variant: TX (PAD2) and RX (PAD3), (port, bit); -1: not on the board
const int8_t SERCOM_TX[NSERCOM][2] = {{0, 10}, {-1, 0}, {-1, 0}, {-1, 0}, {-1, 0}, {1, 22}};
const int8_t SERCOM_RX[NSERCOM][2] = {{0, 11}, {-1, 0}, {-1, 0}, {-1, 0}, {-1, 0}, {1, 23}};

// Waveform outputs: per (port, bit), the timer and WO index on peripheral function E (TC/TCC) and F (TCC alt).
// Timer index: 0..2 TCC0..2, 3..5 TC3..5 (TC6/TC7 are not on the G18A); -1 none.
struct WoMap { int8_t port, bit, e_tmr, e_wo, f_tmr, f_wo; };
const WoMap WO_MAP[] = {
    {0, 4, 0, 0, -1, 0}, {0, 5, 0, 1, -1, 0}, {0, 6, 1, 0, -1, 0}, {0, 7, 1, 1, -1, 0},
    {0, 8, 0, 0, 1, 2}, {0, 9, 0, 1, 1, 3}, {0, 10, 1, 0, 0, 2}, {0, 11, 1, 1, 0, 3},
    {0, 12, 2, 0, 0, 6}, {0, 13, 2, 1, 0, 7}, {0, 14, 3, 0, 0, 4}, {0, 15, 3, 1, 0, 5},
    {0, 16, 2, 0, 0, 6}, {0, 17, 2, 1, 0, 7}, {0, 18, 3, 0, 0, 2}, {0, 19, 3, 1, 0, 3},
    {0, 20, -1, 0, 0, 6}, {0, 21, -1, 0, 0, 7}, {0, 22, 4, 0, 0, 4}, {0, 23, 4, 1, 0, 5},
    {0, 24, 5, 0, 1, 2}, {0, 25, 5, 1, 1, 3}, {1, 8, 4, 0, -1, 0}, {1, 9, 4, 1, -1, 0},
    {1, 10, 5, 0, 0, 4}, {1, 11, 5, 1, 0, 5}, {0, 30, 1, 0, -1, 0}, {0, 31, 1, 1, -1, 0}};
const int PMUX_A = 0, PMUX_C = 2, PMUX_D = 3, PMUX_E = 4, PMUX_F = 5;

const uint16_t TC_PRESC[8] = {1, 2, 4, 8, 16, 64, 256, 1024};

} // namespace

class Samd21 : public ArmMachine {
public:
    explicit Samd21(const Options &o) : ArmMachine(BOARDS[BOARD_ZERO], o, arm::V6M, NIRQ, PRIO_BITS) {
        for (int p = 0; p < NPORT; p++) for (int b = 0; b < 32; b++) bitpin[p][b] = -1;
        for (int i = 0; i < 27; i++) bitpin[PIN_MAP[i][0]][PIN_MAP[i][1]] = (int8_t)i;
        reset(true);
    }

    // ------------------------------------------------------------------ state
    struct Port { uint32_t dir, out, lv; uint8_t pincfg[32], pmux[16]; } port[NPORT];
    int8_t bitpin[NPORT][32];

    struct Uart {
        uint32_t ctrla, ctrlb, baud;
        uint8_t inten, intflag;
        uint16_t txbuf, rxdata;
        bool txfull;
        double bitc;                // cycles per bit
        TxShift tx;
        RxFrame rx;
        uint64_t txn, rxn;
    } us[NSERCOM];

    // TC (16 / 8 bit) and TCC: counting from 'base', one tick per 'presc' cycles, period top + 1
    struct Tmr {
        bool tcc;
        uint32_t ctrla, wave, per, perb, cc[4], ccb[4], drvctrl, ctrlb;
        uint8_t ccb_valid, per_valid;
        uint32_t inten, intflag;
        bool on;
        uint64_t base;              // the cycle the current period started
        uint32_t presc, top;
        int nevt;                   // events per period (0 = overflow, then the matches)
        uint8_t wo;                 // waveform outputs WO[0..7] (TC: 0..1)
        uint64_t next;              // next event cycle
        int next_kind;              // -1 overflow, 0..3 compare match
    } tm[NTCC + NTC];

    struct Adc {
        uint8_t ctrla, refctrl, avgctrl, sampctrl, intenset, intflag, swtrig;
        uint16_t ctrlb, result;
        uint32_t inputctrl;
        uint64_t done_at;
        int last_ch;
    } adc;

    struct Dac { uint8_t ctrla, ctrlb; uint16_t data; } dac;

    struct Eic { uint8_t ctrl; uint32_t inten, intflag, config[2]; } eic;

    // ------------------------------------------------------------------ Machine
    void reset(bool hard) override {
        arm_reset(hard);
        memset(port, 0, sizeof port);
        for (int i = 0; i < NSERCOM; i++) us[i] = Uart();
        memset(tm, 0, sizeof tm);
        for (int i = 0; i < NTCC + NTC; i++) { tm[i].tcc = i < NTCC; tm[i].next = UINT64_MAX; }
        memset(&adc, 0, sizeof adc);
        adc.done_at = UINT64_MAX;
        adc.last_ch = -1;
        memset(&dac, 0, sizeof dac);
        memset(&eic, 0, sizeof eic);
        chip_pins(cycles);
        schedule();
    }

    // ------------------------------------------------------------------ pins
    // the level a port bit drives (or floats to), and whether a peripheral owns it
    int periph_drive(int p, int b, std::string *what) const {
        const Port &P = port[p];
        if (!(P.pincfg[b] & 1)) return -1;
        int fn = (P.pmux[b >> 1] >> ((b & 1) * 4)) & 0xF;
        if (fn == PMUX_E || fn == PMUX_F) {
            for (size_t k = 0; k < sizeof WO_MAP / sizeof WO_MAP[0]; k++) {
                const WoMap &w = WO_MAP[k];
                if (w.port != p || w.bit != b) continue;
                int t = fn == PMUX_E ? w.e_tmr : w.f_tmr, wo = fn == PMUX_E ? w.e_wo : w.f_wo;
                if (t < 0) return -1;
                if (what) *what = "PWM";
                return (tm[t].wo >> wo) & 1;
            }
            return -1;
        }
        if (fn == PMUX_C || fn == PMUX_D)
            for (int s = 0; s < NSERCOM; s++)
                if (SERCOM_TX[s][0] == p && SERCOM_TX[s][1] == b && (us[s].ctrla & 2) && (us[s].ctrlb & (1u << 16))) {
                    if (what) *what = "TX";
                    return us[s].tx.lvl;
                }
        return -1;
    }
    int bit_level(int p, int b) const {
        int d = periph_drive(p, b, 0);
        if (d >= 0) return d;
        const Port &P = port[p];
        if (P.dir & (1u << b)) return (P.out >> b) & 1;
        int pin = bitpin[p][b];
        if (pin >= 0 && ext[pin] >= 0) return ext[pin];
        if (P.pincfg[b] & 4) return (P.out >> b) & 1; // pull-up / pull-down by OUT
        if (SERCOM_RX[CONSOLE_SERCOM][0] == p && SERCOM_RX[CONSOLE_SERCOM][1] == b) return 1; // the EDBG drives RX idle high
        return 0;
    }
    void chip_pins(uint64_t at) override {
        for (int p = 0; p < NPORT; p++) {
            uint32_t lv = 0;
            for (int b = 0; b < 32; b++) if (bit_level(p, b)) lv |= 1u << b;
            uint32_t ch = lv ^ port[p].lv;
            port[p].lv = lv;
            if (ch) eic_edges(p, ch, lv);
            for (int b = 0; b < 32; b++) {
                int pin = bitpin[p][b];
                if (pin >= 0) log_pin(pin, (lv >> b) & 1, at);
            }
        }
    }
    void pins_changed() override { chip_pins(cycles); }
    int level(int pin) const override { return (port[PIN_MAP[pin][0]].lv >> PIN_MAP[pin][1]) & 1; }
    bool is_output(int pin) const override {
        int p = PIN_MAP[pin][0], b = PIN_MAP[pin][1];
        return (port[p].dir >> b) & 1 || periph_drive(p, b, 0) >= 0;
    }
    bool pwm_active(int pin) const override {
        std::string w;
        return periph_drive(PIN_MAP[pin][0], PIN_MAP[pin][1], &w) >= 0 && w == "PWM";
    }
    std::string pin_mode(int pin) const override {
        int p = PIN_MAP[pin][0], b = PIN_MAP[pin][1];
        std::string w;
        if (periph_drive(p, b, &w) >= 0) return w;
        for (int s = 0; s < NSERCOM; s++)
            if (SERCOM_RX[s][0] == p && SERCOM_RX[s][1] == b && (port[p].pincfg[b] & 1) && (us[s].ctrlb & (1u << 17))) return "RX";
        if (pin == 14 && (dac.ctrla & 2)) return "DAC";
        if ((port[p].dir >> b) & 1) return "OUT";
        int ch = adc_channel_of_pin(pin);
        if (ch >= 0 && (adc.ctrla & 2) && adc.last_ch == ch) return "ADC";
        if ((port[p].pincfg[b] & 4) && ((port[p].out >> b) & 1)) return "IN_PU";
        return "IN";
    }
    std::string pin_port_name(int pin) const override { return fmt("P%c%02d", "AB"[PIN_MAP[pin][0]], PIN_MAP[pin][1]); }
    int adc_channel_now() const override { return (adc.ctrla & 2) ? adc.last_ch : -1; }
    int adc_channel_of_pin(int pin) const { return pin >= 14 && pin < 20 ? pin - 14 : -1; }

    // ------------------------------------------------------------------ serial
    std::vector<SerialInfo> serial_ports() const override {
        std::vector<SerialInfo> v;
        const char *nm[NSERCOM] = {"Serial1", 0, 0, 0, 0, "Serial"};
        for (int s = NSERCOM - 1; s >= 0; s--) {
            if (!nm[s]) continue;
            SerialInfo i;
            i.name = nm[s];
            i.tx_on = (us[s].ctrla & 2) && (us[s].ctrlb & (1u << 16));
            i.rx_on = (us[s].ctrla & 2) && (us[s].ctrlb & (1u << 17));
            i.baud = us[s].bitc > 0 ? f_cpu / us[s].bitc : 0;
            i.txn = us[s].txn;
            i.rxn = us[s].rxn;
            v.push_back(i);
        }
        return v;
    }
    int console_bit_cycles() const override { return (us[CONSOLE_SERCOM].ctrla & 2) ? (int)lround(us[CONSOLE_SERCOM].bitc) : 0; }

    double uart_bitc(const Uart &u) const {
        // CTRLA.SAMPR: oversampling 16 / 8 / 3, arithmetic (f = fref / S * (1 - BAUD / 65536)) or
        // fractional (f = fref / (S * (BAUD + FP / 8)), the Arduino core's choice)
        int sampr = (int)((u.ctrla >> 13) & 7);
        double S = sampr < 2 ? 16 : sampr < 4 ? 8 : 3;
        double fb;
        if (sampr == 1 || sampr == 3) {
            double div = S * ((u.baud & 0x1FFF) + ((u.baud >> 13) & 7) / 8.0);
            fb = div > 0 ? f_cpu / div : 0;
        } else fb = f_cpu / S * (1.0 - u.baud / 65536.0);
        return fb > 0 ? f_cpu / fb : 0;
    }
    void uart_irq(int s) { cpu.set_irq_line(IRQ_SERCOM0 + s, (us[s].intflag & us[s].inten) != 0); }
    void uart_tx_due(int s, uint64_t at) {
        Uart &u = us[s];
        if (u.tx.due()) {
            u.txn++;
            if (s == CONSOLE_SERCOM) console_out(u.tx.byte);
            if (u.txfull) {          // the buffered byte follows at once
                u.txfull = false;
                u.intflag |= 1;      // DRE
                u.tx.start((uint8_t)u.txbuf, at, u.bitc);
            } else u.intflag |= 2;   // TXC
            uart_irq(s);
        }
        chip_pins(at);
    }
    void uart_rx_poll(int s) {
        Uart &u = us[s];
        if (s != CONSOLE_SERCOM || u.rx.busy || rxq.empty() || !(u.ctrla & 2) || !(u.ctrlb & (1u << 17)) || (u.intflag & 4)) return;
        u.rx.start(rxq.front(), cycles, u.bitc > 0 ? u.bitc : uart_bitc(u));
        rxq.pop_front();
    }

    // ------------------------------------------------------------------ timers
    // TC: 16-bit MAX 0xFFFF, 8-bit PER; MFRQ: CC0 is the top. TCC: PER (MFRQ: CC0).
    void tmr_setup(int i, uint64_t now) {
        Tmr &t = tm[i];
        bool en = t.ctrla & 2;
        if (!en) { t.on = false; t.next = UINT64_MAX; return; }
        t.presc = TC_PRESC[(t.ctrla >> 8) & 7];
        int wg = t.tcc ? (int)(t.wave & 7) : (int)((t.ctrla >> 5) & 3);
        int mode = t.tcc ? 0 : (int)((t.ctrla >> 2) & 3);
        uint32_t max = t.tcc ? 0xFFFFFF : mode == 1 ? 0xFF : mode == 2 ? 0xFFFFFFFF : 0xFFFF;
        if (wg == 1) t.top = t.cc[0];
        else if (t.tcc) t.top = t.per;
        else t.top = mode == 1 ? (t.per & 0xFF) : max;
        if (!t.on) { t.on = true; t.base = now; }
        tmr_next(i, now);
    }
    uint64_t period(const Tmr &t) const { return ((uint64_t)t.top + 1) * t.presc; }
    uint32_t tmr_count(const Tmr &t) const {
        if (!t.on) return 0;
        uint64_t el = cycles - t.base;
        return (uint32_t)((el / t.presc) % ((uint64_t)t.top + 1));
    }
    int nchan(const Tmr &t) const { return t.tcc ? 4 : 2; }
    void tmr_next(int i, uint64_t now) {
        Tmr &t = tm[i];
        uint64_t per = period(t);
        while (t.base + per <= now) t.base += per; // catch up (the period start at or before now)
        uint64_t best = t.base + per;
        int kind = -1;
        for (int c = 0; c < nchan(t); c++) {
            if (t.cc[c] > t.top) continue;
            uint64_t at = t.base + (uint64_t)t.cc[c] * t.presc;
            if (at > now && at < best) { best = at; kind = c; }
        }
        t.next = best;
        t.next_kind = kind;
    }
    void tmr_set_wo(Tmr &t, int c, int lvl) {
        int pol = t.tcc ? (int)((t.wave >> (16 + c)) & 1) : 0;
        for (int w = 0; w < (t.tcc ? 8 : 2); w++) {
            if ((t.tcc ? w % 4 : w) != c) continue;
            int inv = t.tcc ? (int)((t.drvctrl >> (16 + w)) & 1) : 0;
            int v = (lvl ^ pol ^ inv) & 1;
            if (v) t.wo |= 1 << w; else t.wo &= ~(1 << w);
        }
    }
    void tmr_event(int i, uint64_t at) {
        Tmr &t = tm[i];
        int wg = t.tcc ? (int)(t.wave & 7) : (int)((t.ctrla >> 5) & 3);
        if (t.next_kind < 0) { // overflow / update: a new period
            t.base = at;
            if (t.tcc) {
                if (!(t.ctrlb & 2)) { // LUPD clear: the buffers take effect
                    for (int c = 0; c < 4; c++) if (t.ccb_valid & (1 << c)) t.cc[c] = t.ccb[c];
                    if (t.per_valid) t.per = t.perb;
                    t.ccb_valid = t.per_valid = 0;
                    if (wg != 1) t.top = t.per;
                }
                t.intflag |= 1;
            } else t.intflag |= 1;
            if (wg == 2 || wg == 3) for (int c = 0; c < nchan(t); c++) tmr_set_wo(t, c, t.cc[c] != 0);
            else if (wg == 0) for (int c = 0; c < nchan(t); c++) tmr_set_wo(t, c, !((t.wo >> c) & 1));
        } else {
            int c = t.next_kind;
            t.intflag |= t.tcc ? (1u << (16 + c)) : (1u << (4 + c));
            if (wg == 2 || wg == 3) { if (t.cc[c] != 0) tmr_set_wo(t, c, 0); }
            else if (wg == 1 && c == 0) tmr_set_wo(t, 0, !((t.wo >> 0) & 1));
        }
        cpu.set_irq_line(i < NTCC ? IRQ_TCC0 + i : IRQ_TC3 + (i - NTCC), (t.intflag & t.inten) != 0);
        tmr_next(i, at);
        chip_pins(at);
    }

    // ------------------------------------------------------------------ ADC
    void adc_start() {
        if (!(adc.ctrla & 2)) return;
        int presc = 4 << ((adc.ctrlb >> 8) & 7);
        int bits = adc_bits();
        int samp = (adc.sampctrl & 0x3F) + 1;
        adc.done_at = cycles + (uint64_t)presc * (uint64_t)((samp + 1) / 2 + bits / 2 + 1);
        schedule();
    }
    int adc_bits() const { static const int b[4] = {12, 16, 10, 8}; return b[(adc.ctrlb >> 4) & 3]; }
    void adc_done() {
        adc.done_at = UINT64_MAX;
        int mux = (int)(adc.inputctrl & 0x1F);
        double vin = 0;
        int ch = -1;
        for (int k = 0; k < 6; k++) if (ADC_AIN[k] == mux) ch = k;
        adc.last_ch = ch;
        if (ch >= 0) vin = adc_volts(ch);
        else if (mux == 0x19) vin = 1.1;                       // bandgap
        else if (mux == 0x1B || mux == 0x1A) vin = board.vdd / 4; // scaled I/O / core supply
        static const double ref_v[3] = {1.0, 3.3 / 1.48, 3.3 / 2};
        int refsel = adc.refctrl & 0xF;
        double vref = refsel < 3 ? ref_v[refsel] : board.vdd;
        int g = (int)((adc.inputctrl >> 24) & 0xF);
        double gain = g == 0xF ? 0.5 : (double)(1 << (g > 4 ? 4 : g));
        int bits = adc_bits() == 16 ? 12 : adc_bits();
        double full = (1 << bits) - 1;
        double r = vin * gain / vref * full;
        adc.result = (uint16_t)(r < 0 ? 0 : r > full ? full : lround(r));
        adc.intflag |= 1;
        cpu.set_irq_line(IRQ_ADC, (adc.intflag & adc.intenset) != 0);
    }

    // ------------------------------------------------------------------ EIC
    void eic_edges(int p, uint32_t ch, uint32_t lv) {
        if (!(eic.ctrl & 2)) return;
        for (int b = 0; b < 32; b++) {
            if (!(ch & (1u << b))) continue;
            const Port &P = port[p];
            if (!(P.pincfg[b] & 1) || ((P.pmux[b >> 1] >> ((b & 1) * 4)) & 0xF) != PMUX_A) continue;
            int n = b & 15;
            int sense = (int)((eic.config[n >> 3] >> ((n & 7) * 4)) & 7);
            bool rise = (lv >> b) & 1;
            if (sense == 3 || (sense == 1 && rise) || (sense == 2 && !rise) || (sense == 4 && rise) || (sense == 5 && !rise))
                eic.intflag |= 1u << n;
        }
        cpu.set_irq_line(IRQ_EIC, (eic.intflag & eic.inten) != 0);
    }

    // ------------------------------------------------------------------ scheduling
    void schedule() {
        uint64_t n = UINT64_MAX;
        for (int s = 0; s < NSERCOM; s++) {
            if (us[s].tx.next < n) n = us[s].tx.next;
            if (us[s].rx.at < n) n = us[s].rx.at;
        }
        for (int i = 0; i < NTCC + NTC; i++) if (tm[i].on && tm[i].next < n) n = tm[i].next;
        if (adc.done_at < n) n = adc.done_at;
        if (!rxq.empty() && n == UINT64_MAX) n = cycles + 1000; // console input waiting for the receiver to be enabled
        cpu.set_bus_event(n);
    }
    void service(uint64_t now) override {
        for (int guard = 0; guard < 100000; guard++) {
            uint64_t best = UINT64_MAX;
            int who = -1;
            for (int s = 0; s < NSERCOM; s++) {
                if (us[s].tx.next < best) { best = us[s].tx.next; who = s; }
                if (us[s].rx.at < best) { best = us[s].rx.at; who = 100 + s; }
            }
            for (int i = 0; i < NTCC + NTC; i++) if (tm[i].on && tm[i].next < best) { best = tm[i].next; who = 200 + i; }
            if (adc.done_at < best) { best = adc.done_at; who = 300; }
            if (best > now) break;
            if (who < 100) uart_tx_due(who, best);
            else if (who < 200) {
                Uart &u = us[who - 100];
                u.rxdata = u.rx.byte;
                u.rx.done();
                u.intflag |= 4;
                u.rxn++;
                uart_irq(who - 100);
            } else if (who < 300) tmr_event(who - 200, best);
            else adc_done();
        }
        for (int s = 0; s < NSERCOM; s++) uart_rx_poll(s);
        schedule();
    }

    // ------------------------------------------------------------------ bus
    uint32_t read(uint32_t a, int size) override {
        if ((a >= PORT_BASE && a < PORT_BASE + NPORT * PORT_GROUP) || (a >= PORT_IOBUS && a < PORT_IOBUS + NPORT * PORT_GROUP))
            return port_read(a, size);
        if (a >= SERCOM_BASE && a < SERCOM_BASE + NSERCOM * SERCOM_STRIDE) return sercom_read((a - SERCOM_BASE) / SERCOM_STRIDE, (a - SERCOM_BASE) % SERCOM_STRIDE, size);
        if (a >= TCC_BASE && a < TCC_BASE + (NTCC + NTC) * TIMER_STRIDE) return tmr_read((a - TCC_BASE) / TIMER_STRIDE, (a - TCC_BASE) % TIMER_STRIDE, size);
        if (a >= ADC_BASE && a < ADC_BASE + 0x40) return adc_read(a - ADC_BASE, size);
        if (a >= DAC_BASE && a < DAC_BASE + 0x10) return dac_read(a - DAC_BASE, size);
        if (a >= EIC_BASE && a < EIC_BASE + 0x20) return eic_read(a - EIC_BASE, size);
        if ((a & ~3u) == (SYSCTRL_PCLKSR & ~3u)) return size == 4 ? PCLKSR_READY : (PCLKSR_READY >> (8 * (a & 3))) & 0xFF;
        if (a == GCLK_STATUS) return 0;
        if ((a & ~3u) == PM_RCAUSE) return a == PM_RCAUSE ? 1 : 0; // power-on reset
        if (a == NVMCTRL_INTFLAG) return 1;                         // READY
        if (a >= NVM_CAL_LO && a < NVM_CAL_HI) return size == 4 ? 0xFFFFFFFF : size == 2 ? 0xFFFF : 0xFF; // calibration rows: defaults
        if (a >= USB_BASE && a < USB_BASE + 0x200) return usb_read(a - USB_BASE, size);
        return store_read(a, size);
    }
    void write(uint32_t a, uint32_t v, int size) override {
        if ((a >= PORT_BASE && a < PORT_BASE + NPORT * PORT_GROUP) || (a >= PORT_IOBUS && a < PORT_IOBUS + NPORT * PORT_GROUP)) { port_write(a, v, size); return; }
        if (a >= SERCOM_BASE && a < SERCOM_BASE + NSERCOM * SERCOM_STRIDE) { sercom_write((a - SERCOM_BASE) / SERCOM_STRIDE, (a - SERCOM_BASE) % SERCOM_STRIDE, v, size); return; }
        if (a >= TCC_BASE && a < TCC_BASE + (NTCC + NTC) * TIMER_STRIDE) { tmr_write((a - TCC_BASE) / TIMER_STRIDE, (a - TCC_BASE) % TIMER_STRIDE, v, size); return; }
        if (a >= ADC_BASE && a < ADC_BASE + 0x40) { adc_write(a - ADC_BASE, v, size); return; }
        if (a >= DAC_BASE && a < DAC_BASE + 0x10) { dac_write(a - DAC_BASE, v, size); return; }
        if (a >= EIC_BASE && a < EIC_BASE + 0x20) { eic_write(a - EIC_BASE, v, size); return; }
        if (a >= USB_BASE && a < USB_BASE + 0x200) { usb_write(a - USB_BASE, v, size); return; }
        store_write(a, v, size);
    }

    // byte-lane helpers: registers kept as 32-bit words per aligned offset
    static uint32_t lane(uint32_t word, uint32_t off, int size) {
        uint32_t sh = 8 * (off & 3);
        return size == 4 ? word : (word >> sh) & (size == 2 ? 0xFFFF : 0xFF);
    }

    // ---- PORT
    uint32_t port_read(uint32_t a, int size) {
        uint32_t base = a >= PORT_IOBUS ? PORT_IOBUS : PORT_BASE;
        int g = (int)((a - base) / PORT_GROUP);
        uint32_t off = (a - base) % PORT_GROUP;
        Port &P = port[g];
        uint32_t w = 0, o = off & ~3u;
        if (o <= 0x0C) w = P.dir;
        else if (o <= 0x1C) w = P.out;
        else if (o == 0x20) w = P.lv;
        else if (o >= 0x30 && o < 0x40) { memcpy(&w, &P.pmux[o - 0x30], 4); }
        else if (o >= 0x40 && o < 0x60) { memcpy(&w, &P.pincfg[o - 0x40], 4); }
        return lane(w, off, size);
    }
    void port_write(uint32_t a, uint32_t v, int size) {
        uint32_t base = a >= PORT_IOBUS ? PORT_IOBUS : PORT_BASE;
        int g = (int)((a - base) / PORT_GROUP);
        uint32_t off = (a - base) % PORT_GROUP;
        Port &P = port[g];
        uint32_t m = (size == 4 ? 0xFFFFFFFFu : size == 2 ? 0xFFFFu : 0xFFu) << (8 * (off & 3));
        uint32_t x = (v << (8 * (off & 3))) & m;
        switch (off & ~3u) {
        case 0x00: P.dir = (P.dir & ~m) | x; break;
        case 0x04: P.dir &= ~x; break;
        case 0x08: P.dir |= x; break;
        case 0x0C: P.dir ^= x; break;
        case 0x10: P.out = (P.out & ~m) | x; break;
        case 0x14: P.out &= ~x; break;
        case 0x18: P.out |= x; break;
        case 0x1C: P.out ^= x; break;
        case 0x28: { // WRCONFIG
            uint32_t mask = v & 0xFFFF;
            int hi = (v >> 31) & 1;
            for (int b = 0; b < 16; b++) {
                if (!(mask & (1u << b))) continue;
                int bit = b + 16 * hi;
                if (v & (1u << 30)) P.pincfg[bit] = (uint8_t)(((v >> 16) & 0x7) | ((v >> 16) & 0x40));
                if (v & (1u << 28)) {
                    uint8_t &pm = P.pmux[bit >> 1];
                    int sh = (bit & 1) * 4;
                    pm = (uint8_t)((pm & ~(0xF << sh)) | (((v >> 24) & 0xF) << sh));
                }
            }
            break;
        }
        default:
            if (off >= 0x30 && off < 0x40) for (int i = 0; i < size; i++) P.pmux[off - 0x30 + i] = (uint8_t)(v >> (8 * i));
            else if (off >= 0x40 && off < 0x60) for (int i = 0; i < size; i++) P.pincfg[off - 0x40 + i] = (uint8_t)(v >> (8 * i));
        }
        chip_pins(cycles);
    }

    // ---- SERCOM (USART; SPI / I2C registers just hold values)
    uint32_t sercom_read(int s, uint32_t off, int size) {
        Uart &u = us[s];
        switch (off) {
        case 0x00: return lane(u.ctrla, off, size);
        case 0x02: return lane(u.ctrla, off, size);
        case 0x04: case 0x06: return lane(u.ctrlb, off, size);
        case 0x0C: return u.baud;
        case 0x14: case 0x16: return u.inten;
        case 0x18: return u.intflag;
        case 0x1A: return 0;           // STATUS
        case 0x1C: return 0;           // SYNCBUSY
        case 0x28: {                   // DATA: reading takes the received byte
            uint16_t d = u.rxdata;
            u.intflag &= ~4;
            uart_irq(s);
            uart_rx_poll(s);
            schedule();
            return d;
        }
        }
        return store_read(SERCOM_BASE + s * SERCOM_STRIDE + off, size);
    }
    void sercom_write(int s, uint32_t off, uint32_t v, int size) {
        Uart &u = us[s];
        switch (off) {
        case 0x00:
            if (size == 4 || size == 2 || size == 1) {
                uint32_t nv = size == 4 ? v : (u.ctrla & ~(size == 2 ? 0xFFFFu : 0xFFu)) | v;
                if (nv & 1) { // SWRST
                    uint64_t txn = u.txn, rxn = u.rxn;
                    u = Uart();
                    u.txn = txn; u.rxn = rxn;
                } else u.ctrla = nv;
                u.bitc = uart_bitc(u);
                if ((u.ctrla & 2) && !(u.intflag & 1) && !u.txfull) u.intflag |= 1; // DRE when enabled
            }
            break;
        case 0x02: u.ctrla = (u.ctrla & 0xFFFF) | (v << 16); break;
        case 0x04: u.ctrlb = size == 4 ? v : (u.ctrlb & ~0xFFFFu) | (v & 0xFFFF); break;
        case 0x06: u.ctrlb = (u.ctrlb & 0xFFFF) | (v << 16); break;
        case 0x0C: u.baud = v & 0xFFFF; u.bitc = uart_bitc(u); break;
        case 0x14: u.inten &= ~v; uart_irq(s); break;
        case 0x16: u.inten |= v; uart_irq(s); break;
        case 0x18: u.intflag &= ~(v & 0xBA); uart_irq(s); break; // TXC, RXS, CTSIC, RXBRK, ERROR clear by writing one
        case 0x28: // DATA
            if (!(u.ctrla & 2) || !(u.ctrlb & (1u << 16))) break;
            if (!u.tx.busy) { u.tx.start((uint8_t)v, cycles, u.bitc > 0 ? u.bitc : uart_bitc(u)); u.intflag |= 1; chip_pins(cycles); }
            else if (!u.txfull) { u.txbuf = (uint16_t)v; u.txfull = true; u.intflag &= ~1; }
            u.intflag &= ~2;
            uart_irq(s);
            schedule();
            break;
        default: store_write(SERCOM_BASE + s * SERCOM_STRIDE + off, v, size);
        }
        if (s == CONSOLE_SERCOM) { uart_rx_poll(s); schedule(); }
    }

    // ---- TC / TCC
    uint32_t tmr_read(int i, uint32_t off, int size) {
        Tmr &t = tm[i];
        uint32_t base = TCC_BASE + i * TIMER_STRIDE;
        if (t.tcc) {
            switch (off & ~3u) {
            case 0x00: return lane(t.ctrla, off, size);
            case 0x04: return lane(t.ctrlb, off, size);
            case 0x08: return 0; // SYNCBUSY
            case 0x18: return lane(t.drvctrl, off, size);
            case 0x24: case 0x28: return lane(t.inten, off, size);
            case 0x2C: return lane(t.intflag, off, size);
            case 0x30: return 0; // STATUS
            case 0x34: return tmr_count(t);
            case 0x3C: return lane(t.wave, off, size);
            case 0x40: return t.per;
            case 0x44: case 0x48: case 0x4C: case 0x50: return t.cc[(off - 0x44) / 4];
            case 0x6C: return t.perb;
            case 0x70: case 0x74: case 0x78: case 0x7C: return t.ccb[(off - 0x70) / 4];
            }
            return store_read(base + off, size);
        }
        int mode = (int)((t.ctrla >> 2) & 3);
        switch (off) {
        case 0x00: return lane(t.ctrla, off, size);
        case 0x0C: case 0x0D: return t.inten;
        case 0x0E: return t.intflag;
        case 0x0F: return 0; // STATUS (SYNCBUSY clear)
        case 0x10: return tmr_count(t);
        case 0x14: return t.per;
        }
        if (mode == 1 && off >= 0x18 && off < 0x1A) return t.cc[off - 0x18];
        if (mode != 1 && off >= 0x18 && off < 0x1C) return t.cc[(off - 0x18) / 2];
        return store_read(base + off, size);
    }
    void tmr_write(int i, uint32_t off, uint32_t v, int size) {
        Tmr &t = tm[i];
        uint32_t base = TCC_BASE + i * TIMER_STRIDE;
        if (t.tcc) {
            switch (off & ~3u) {
            case 0x00:
                if (v & 1) { bool tcc = t.tcc; memset(&t, 0, sizeof t); t.tcc = tcc; t.next = UINT64_MAX; break; }
                t.ctrla = size == 4 ? v : (t.ctrla & ~0xFFu) | (v & 0xFF);
                break;
            case 0x04: // CTRLBCLR / CTRLBSET (bytes)
                if (off == 0x04) t.ctrlb &= ~v; else t.ctrlb |= v;
                break;
            case 0x18: t.drvctrl = v; break;
            case 0x24: t.inten &= ~v; break;
            case 0x28: t.inten |= v; break;
            case 0x2C: t.intflag &= ~v; break;
            case 0x34: t.base = cycles - (uint64_t)v * (t.presc ? t.presc : 1); break;
            case 0x3C: t.wave = v; break;
            case 0x40: t.per = v & 0xFFFFFF; break;
            case 0x44: case 0x48: case 0x4C: case 0x50: t.cc[(off - 0x44) / 4] = v & 0xFFFFFF; break;
            case 0x6C: t.perb = v & 0xFFFFFF; t.per_valid = 1; break;
            case 0x70: case 0x74: case 0x78: case 0x7C: t.ccb[(off - 0x70) / 4] = v & 0xFFFFFF; t.ccb_valid |= (uint8_t)(1 << ((off - 0x70) / 4)); break;
            default: store_write(base + off, v, size);
            }
            cpu.set_irq_line(IRQ_TCC0 + i, (t.intflag & t.inten) != 0);
        } else {
            int mode = (int)((t.ctrla >> 2) & 3);
            switch (off) {
            case 0x00: case 0x01: {
                uint32_t nv = size >= 2 ? (v & 0xFFFF) : off == 0 ? (t.ctrla & 0xFF00) | (v & 0xFF) : (t.ctrla & 0xFF) | (v << 8);
                if (nv & 1) { memset(&t, 0, sizeof t); t.next = UINT64_MAX; break; }
                t.ctrla = nv;
                break;
            }
            case 0x0C: t.inten &= ~v; break;
            case 0x0D: t.inten |= v; break;
            case 0x0E: t.intflag &= ~v; break;
            case 0x10: t.base = cycles - (uint64_t)(v & 0xFFFF) * (t.presc ? t.presc : 1); break;
            case 0x14: t.per = v; break;
            default:
                if (mode == 1 && off >= 0x18 && off < 0x1A) t.cc[off - 0x18] = v & 0xFF;
                else if (mode != 1 && off >= 0x18 && off < 0x1C) t.cc[(off - 0x18) / 2] = v & 0xFFFF;
                else store_write(base + off, v, size);
            }
            cpu.set_irq_line(IRQ_TC3 + (i - NTCC), (t.intflag & t.inten) != 0);
        }
        tmr_setup(i, cycles);
        chip_pins(cycles);
        schedule();
    }

    // ---- ADC
    uint32_t adc_read(uint32_t off, int size) {
        switch (off) {
        case 0x00: return adc.ctrla;
        case 0x01: return adc.refctrl;
        case 0x02: return adc.avgctrl;
        case 0x03: return adc.sampctrl;
        case 0x04: return adc.ctrlb;
        case 0x0C: return adc.swtrig;
        case 0x10: return adc.inputctrl;
        case 0x11: return (adc.inputctrl >> 8) & 0xFF;
        case 0x16: case 0x17: return adc.intenset;
        case 0x18: return adc.intflag;
        case 0x19: return 0; // STATUS: SYNCBUSY clear
        case 0x1A: { adc.intflag &= ~1; cpu.set_irq_line(IRQ_ADC, false); return adc.result; }
        }
        return store_read(ADC_BASE + off, size);
    }
    void adc_write(uint32_t off, uint32_t v, int size) {
        switch (off) {
        case 0x00: if (v & 1) { memset(&adc, 0, sizeof adc); adc.done_at = UINT64_MAX; adc.last_ch = -1; } else adc.ctrla = (uint8_t)v; break;
        case 0x01: adc.refctrl = (uint8_t)v; break;
        case 0x02: adc.avgctrl = (uint8_t)v; break;
        case 0x03: adc.sampctrl = (uint8_t)v; break;
        case 0x04: adc.ctrlb = (uint16_t)v; break;
        case 0x0C: if (v & 2) adc_start(); break; // START (FLUSH ignored)
        case 0x10:
            if (size == 4) adc.inputctrl = v;
            else if (size == 2) adc.inputctrl = (adc.inputctrl & 0xFFFF0000) | (v & 0xFFFF);
            else adc.inputctrl = (adc.inputctrl & ~0xFFu) | (v & 0xFF);
            break;
        case 0x11: adc.inputctrl = (adc.inputctrl & ~0xFF00u) | ((v & 0xFF) << 8); break;
        case 0x13: adc.inputctrl = (adc.inputctrl & 0x00FFFFFF) | ((v & 0xFF) << 24); break;
        case 0x16: adc.intenset &= (uint8_t)~v; break;
        case 0x17: adc.intenset |= (uint8_t)v; break;
        case 0x18: adc.intflag &= (uint8_t)~v; break;
        default: store_write(ADC_BASE + off, v, size);
        }
        cpu.set_irq_line(IRQ_ADC, (adc.intflag & adc.intenset) != 0);
        schedule();
    }

    // ---- DAC
    uint32_t dac_read(uint32_t off, int size) {
        switch (off) {
        case 0x00: return dac.ctrla;
        case 0x01: return dac.ctrlb;
        case 0x07: return 0; // STATUS
        case 0x08: return dac.data;
        }
        return store_read(DAC_BASE + off, size);
    }
    void dac_write(uint32_t off, uint32_t v, int size) {
        switch (off) {
        case 0x00: dac.ctrla = (v & 1) ? 0 : (uint8_t)v; break;
        case 0x01: dac.ctrlb = (uint8_t)v; break;
        case 0x08: dac.data = (uint16_t)(v & 0x3FF); break;
        default: store_write(DAC_BASE + off, v, size);
        }
    }

    // ---- EIC
    uint32_t eic_read(uint32_t off, int size) {
        switch (off) {
        case 0x00: return eic.ctrl;
        case 0x01: return 0; // STATUS
        case 0x08: case 0x0C: return lane(eic.inten, off, size);
        case 0x10: return lane(eic.intflag, off, size);
        case 0x18: return eic.config[0];
        case 0x1C: return eic.config[1];
        }
        return store_read(EIC_BASE + off, size);
    }
    void eic_write(uint32_t off, uint32_t v, int size) {
        switch (off) {
        case 0x00: if (v & 1) memset(&eic, 0, sizeof eic); else eic.ctrl = (uint8_t)v; break;
        case 0x08: eic.inten &= ~v; break;
        case 0x0C: eic.inten |= v; break;
        case 0x10: eic.intflag &= ~v; break;
        case 0x18: eic.config[0] = v; break;
        case 0x1C: eic.config[1] = v; break;
        default: store_write(EIC_BASE + off, v, size);
        }
        // level sense: a pin already at its level raises the flag at once
        for (int p = 0; p < NPORT; p++) eic_levels(p);
        cpu.set_irq_line(IRQ_EIC, (eic.intflag & eic.inten) != 0);
    }
    void eic_levels(int p) {
        if (!(eic.ctrl & 2)) return;
        for (int b = 0; b < 32; b++) {
            const Port &P = port[p];
            if (!(P.pincfg[b] & 1) || ((P.pmux[b >> 1] >> ((b & 1) * 4)) & 0xF) != PMUX_A) continue;
            int n = b & 15, sense = (int)((eic.config[n >> 3] >> ((n & 7) * 4)) & 7);
            bool hi = (P.lv >> b) & 1;
            if ((sense == 4 && hi) || (sense == 5 && !hi)) eic.intflag |= 1u << n;
        }
    }

    // ---- USB (no host attached: the controller resets and enables, nothing is ever received)
    uint32_t usb_read(uint32_t off, int size) {
        if (off == 0x02) return 0; // SYNCBUSY
        return store_read(USB_BASE + off, size);
    }
    void usb_write(uint32_t off, uint32_t v, int size) {
        if (off == 0x00 && (v & 1)) { // SWRST
            for (std::map<uint32_t, uint32_t>::iterator it = store.lower_bound(USB_BASE); it != store.end() && it->first < USB_BASE + 0x200;) store.erase(it++);
            return;
        }
        store_write(USB_BASE + off, v, size);
    }

    // ------------------------------------------------------------------ the debugger's panels
    std::string periph_text() const override {
        std::string s;
        static const char *wgn[8] = {"NFRQ", "MFRQ", "NPWM", "?", "DSCRIT", "DSBOT", "DSBOTH", "DSTOP"};
        static const char *tn[NTCC + NTC] = {"TCC0", "TCC1", "TCC2", "TC3", "TC4", "TC5"};
        for (int i = 0; i < NTCC + NTC; i++) {
            const Tmr &t = tm[i];
            int wg = t.tcc ? (int)(t.wave & 7) : (int)((t.ctrla >> 5) & 3);
            // one line per timer, short enough for the panel: name, waveform/prescaler, count, top, CC0/CC1
            std::string l = fmt("%-4s %s/%u C%u T%u cc%u/%u", tn[i], wgn[wg], t.on ? t.presc : 0, tmr_count(t), t.on ? t.top : 0, t.cc[0], t.cc[1]);
            s += (t.on ? l : "[dim]" + l + "[/]") + "\n";
        }
        static const char *sn[NSERCOM] = {"Serial1 SERCOM0", "SERCOM1", "SERCOM2", "SERCOM3", "SERCOM4", "Serial  SERCOM5"};
        static const int order[NSERCOM] = {5, 0, 1, 2, 3, 4};   // Serial, Serial1, then any other SERCOM in use
        for (int k = 0; k < NSERCOM; k++) {
            int si = order[k];
            if (si != 0 && si != 5 && !(us[si].ctrla & 2)) continue;
            const Uart &u = us[si];
            bool on = u.ctrla & 2;
            std::string l = fmt("%s %s%s%.0f baud tx %llu rx %llu", sn[si], (u.ctrlb & (1u << 16)) ? "TX " : "", (u.ctrlb & (1u << 17)) ? "RX " : "",
                                u.bitc > 0 ? f_cpu / u.bitc : 0.0, (unsigned long long)u.txn, (unsigned long long)u.rxn);
            s += (on ? l : "[dim]" + l + "[/]") + "\n";
        }
        std::string a = fmt("ADC  %s AIN%u %d-bit ref %u%s", (adc.ctrla & 2) ? "on " : "off", adc.inputctrl & 0x1F, adc_bits(), adc.refctrl & 0xF,
                            adc.done_at != UINT64_MAX ? " busy" : "");
        s += ((adc.ctrla & 2) ? a : "[dim]" + a + "[/]") + "\n";
        if (dac.ctrla & 2) s += fmt("DAC  %u (%.3f V)\n", dac.data, dac.data * board.vdd / 1023);
        s += fmt("EIC  %s flags %04X en %04X\n", (eic.ctrl & 2) ? "on" : "off", eic.intflag & 0xFFFF, eic.inten & 0xFFFF);
        s += fmt("SysTick %s reload %u val %u\n", (cpu.st_csr & 1) ? "on" : "off", cpu.st_rvr, cpu.systick_value());
        s += fmt("IRQ  %s last %s\n", (cpu.primask & 1) ? "masked" : "on", board.irq_names[cpu.last_exc]);
        std::string ic;
        for (int v = 1; v < board.num_irqs; v++)
            if (cpu.exc_count[v]) ic += fmt("%s:%llu ", board.irq_names[v], (unsigned long long)cpu.exc_count[v]);
        if (!ic.empty()) s += "[dim]" + ic + "[/]";
        return s;
    }
    void pin_detail(int pin, std::vector<PinRow> &rows) const override {
        int p = PIN_MAP[pin][0], b = PIN_MAP[pin][1];
        const Port &P = port[p];
        int fn = (P.pmux[b >> 1] >> ((b & 1) * 4)) & 0xF;
        rows.push_back(PinRow("port", fmt("DIR %d OUT %d PINCFG %02X%s", (int)((P.dir >> b) & 1), (int)((P.out >> b) & 1), P.pincfg[b],
                                                  (P.pincfg[b] & 1) ? fmt(" PMUX %c", 'A' + fn).c_str() : ""), false));
        if (!(P.pincfg[b] & 1) || (fn != PMUX_E && fn != PMUX_F)) return;
        for (size_t k = 0; k < sizeof WO_MAP / sizeof WO_MAP[0]; k++) {
            const WoMap &w = WO_MAP[k];
            if (w.port != p || w.bit != b) continue;
            int ti = fn == PMUX_E ? w.e_tmr : w.f_tmr, wo = fn == PMUX_E ? w.e_wo : w.f_wo;
            if (ti < 0) return;
            static const char *tn[NTCC + NTC] = {"TCC0", "TCC1", "TCC2", "TC3", "TC4", "TC5"};
            const Tmr &t = tm[ti];
            int c = t.tcc ? wo % 4 : wo;
            rows.push_back(PinRow("timer", fmt("%s WO[%d] CC%d /%u", tn[ti], wo, c, t.presc), true));
            rows.push_back(PinRow("cc", fmt("%u of TOP %u", t.cc[c], t.top), true));
            if (t.on) rows.push_back(PinRow("expect", fmt("%.2f Hz  %.1f %%", f_cpu / (double)period(t), 100.0 * t.cc[c] / ((double)t.top + 1)), true));
        }
    }
};

std::unique_ptr<Machine> make_samd21(const Options &o) { return std::unique_ptr<Machine>(new Samd21(o)); }

} // namespace arduinoemu
