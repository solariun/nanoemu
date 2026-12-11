// arduinoEmu - the ATSAM3X8E on the Arduino Due: PIO A..D, UART (Serial) and USART0/1/3 (Serial1..3), TC0..TC8,
// PWM, ADC, DACC, and the clock / flash registers the core polls (they report ready at once). The USB
// controller has no host: it reports its clock usable and never sees a reset. Events are scheduled, not polled.
// Reference: SAM3X / SAM3A datasheet (Atmel-11057), ArduinoCore-sam 1.6.x.
// SPDX-License-Identifier: MIT
#include "arduinoemu/arm_machine.h"
#include "arduinoemu/boards.h"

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
const uint32_t PIO_BASE = 0x400E0E00, PIO_STRIDE = 0x200;
const uint32_t UART_BASE = 0x400E0800;
const uint32_t USART_BASE = 0x40098000, USART_STRIDE = 0x4000;
const uint32_t TC_BASE = 0x40080000, TC_BLOCK = 0x4000, TC_CH = 0x40;
const uint32_t PWM_BASE = 0x40094000, PWM_CH_BASE = 0x200, PWM_CH = 0x20;
const uint32_t ADC_BASE = 0x400C0000, DACC_BASE = 0x400C8000;
const uint32_t PMC_BASE = 0x400E0600, EEFC0_FSR = 0x400E0A08, EEFC1_FSR = 0x400E0C08;
const uint32_t RSTC_CR = 0x400E1A00, UOTGHS_BASE = 0x400AC000;
const uint32_t PMC_SR_READY = 0x000307CB;  // MOSCXTS LOCKA MCKRDY LOCKU OSCSELS PCKRDY0..2 MOSCSELS MOSCRCS
const uint32_t RSTC_KEY = 0xA5u << 24, RSTC_PROCRST = 1;
const uint32_t UOTGHS_SR = 0x804, UOTGHS_SR_CLKUSABLE = 1u << 14, UOTGHS_DEVEPTISR = 0x130;
const uint32_t UOTGHS_EP_READY = (1u << 18) | 1;   // CFGOK, TXINI
const int NPIO = 4, NUSART = 4, NTC = 9, NPWM = 8, NADC = 16;

// ---- interrupts (peripheral id = IRQ number)
enum { IRQ_UART = 8, IRQ_PIOA = 11, IRQ_USART0 = 17, IRQ_TC0 = 27, IRQ_PWM = 36, IRQ_ADC = 37, IRQ_DACC = 38, NIRQ = 45 };
const int PRIO_BITS = 4;

// ---- the board: Arduino pin -> (port, bit)
const int8_t PIN_MAP[70][2] = {
    {0, 8}, {0, 9}, {1, 25}, {2, 28}, {2, 26}, {2, 25}, {2, 24}, {2, 23}, {2, 22}, {2, 21},       // D0..D9
    {2, 29}, {3, 7}, {3, 8}, {1, 27}, {3, 4}, {3, 5}, {0, 13}, {0, 12}, {0, 11}, {0, 10},         // D10..D19
    {1, 12}, {1, 13}, {1, 26}, {0, 14}, {0, 15}, {3, 0}, {3, 1}, {3, 2}, {3, 3}, {3, 6},          // D20..D29
    {3, 9}, {0, 7}, {3, 10}, {2, 1}, {2, 2}, {2, 3}, {2, 4}, {2, 5}, {2, 6}, {2, 7},              // D30..D39
    {2, 8}, {2, 9}, {0, 19}, {0, 20}, {2, 19}, {2, 18}, {2, 17}, {2, 16}, {2, 15}, {2, 14},       // D40..D49
    {2, 13}, {2, 12}, {1, 21}, {1, 14},                                                           // D50..D53
    {0, 16}, {0, 24}, {0, 23}, {0, 22}, {0, 6}, {0, 4}, {0, 3}, {0, 2}, {1, 17}, {1, 18}, {1, 19}, {1, 20}, // A0..A11
    {1, 15}, {1, 16}, {0, 1}, {0, 0}};                                                            // DAC0 DAC1 CANRX CANTX
const int ADC_PIN0 = 54, NANALOG = 12, DAC0_PIN = 66;
// ADC channel -> analog input index (A0 is AD7, ..., A11 is AD13); -1: not on a header pin
const int8_t ADC_INPUT[NADC] = {7, 6, 5, 4, 3, 2, 1, 0, -1, -1, 8, 9, 10, 11, -1, -1};
const int ADC_TEMP = 15;

// U(S)ARTs: 0 = UART (Serial), 1..3 = USART0, USART1, USART3 (Serial1..3); TX / RX (port, bit, peripheral B?)
struct UartPins { int8_t tx_port, tx_bit, rx_port, rx_bit, periph_b; };
const UartPins UART_PINS[NUSART] = {{0, 9, 0, 8, 0}, {0, 11, 0, 10, 0}, {0, 13, 0, 12, 0}, {3, 4, 3, 5, 1}};
const uint32_t UART_ADDR[NUSART] = {UART_BASE, USART_BASE, USART_BASE + USART_STRIDE, USART_BASE + 3 * USART_STRIDE};
const int UART_IRQ[NUSART] = {IRQ_UART, IRQ_USART0, IRQ_USART0 + 1, IRQ_USART0 + 3};
const char *const UART_NAME[NUSART] = {"Serial  UART", "Serial1 USART0", "Serial2 USART1", "Serial3 USART3"};
const int CONSOLE = 0;

// timer outputs on peripheral B: (port, bit) -> TC channel, A (0) or B (1)
struct TioPin { int8_t port, bit, ch, ab; };
const TioPin TIO_PINS[] = {
    {1, 25, 0, 0}, {1, 27, 0, 1}, {0, 2, 1, 0}, {0, 3, 1, 1}, {0, 5, 2, 0}, {0, 6, 2, 1},
    {1, 0, 3, 0}, {1, 1, 3, 1}, {1, 2, 4, 0}, {1, 3, 4, 1}, {1, 4, 5, 0}, {1, 5, 5, 1},
    {2, 25, 6, 0}, {2, 26, 6, 1}, {2, 28, 7, 0}, {2, 29, 7, 1}, {3, 7, 8, 0}, {3, 8, 8, 1}};
// PWM outputs on peripheral B: (port, bit) -> channel, high (0) or low (1) output
struct PwmPin { int8_t port, bit, ch, low; };
const PwmPin PWM_PINS[] = {
    {2, 2, 0, 1}, {2, 3, 0, 0}, {2, 4, 1, 1}, {2, 5, 1, 0}, {2, 6, 2, 1}, {2, 7, 2, 0}, {2, 8, 3, 1}, {2, 9, 3, 0},
    {2, 21, 4, 1}, {2, 22, 5, 1}, {2, 23, 6, 1}, {2, 24, 7, 1}, {2, 18, 6, 0}, {2, 19, 5, 0}, {2, 20, 4, 0}};

const uint32_t TC_DIV[4] = {2, 8, 32, 128};       // TIMER_CLOCK1..4 = MCK / n (5: slow clock 32768 Hz)
const double SLOW_CLOCK = 32768;
const int ADC_CONV_CLOCKS = 21;                  // per channel, after tracking (approximation)

} // namespace

class Sam3x : public ArmMachine {
public:
    explicit Sam3x(const Options &o) : ArmMachine(BOARDS[BOARD_DUE], o, arm::V7M, NIRQ, PRIO_BITS) {
        for (int p = 0; p < NPIO; p++) for (int b = 0; b < 32; b++) bitpin[p][b] = -1;
        for (int i = 0; i < board.npins; i++) bitpin[PIN_MAP[i][0]][PIN_MAP[i][1]] = (int8_t)i;
        reset(true);
    }

    // ------------------------------------------------------------------ state
    struct Pio {
        uint32_t psr, osr, odsr, owsr, absr, pusr, imr, isr, aimmr, elsr, frlhsr, lv;
    } pio[NPIO];
    int8_t bitpin[NPIO][32];

    struct Uart {
        uint32_t mr, brgr, imr;
        bool rx_en, tx_en;
        uint8_t rhr, thr;
        bool rxrdy, thr_full, ovre;
        double bitc;
        TxShift tx;
        RxFrame rx;
        uint64_t txn, rxn;
    } us[NUSART];

    struct Tc {
        uint32_t cmr, ra, rb, rc, sr, imr;
        bool clk_en, running;
        uint64_t base, next;
        uint32_t div;            // cycles per count
        int next_kind;           // 0 RA, 1 RB, 2 RC, 3 overflow
        int tioa, tiob;
    } tc[NTC];

    struct PwmCh {
        uint32_t cmr, cdty, cdtyupd, cprd, cprdupd;
        bool upd_dty, upd_prd;
        uint64_t base, next;
        bool at_period;          // the next event is the period end (else the duty match)
        int oc;                  // OCx
    } pw[NPWM];
    uint32_t pwm_clk, pwm_sr, pwm_imr1, pwm_isr1;

    struct Adc {
        uint32_t mr, chsr, imr, isr, lcdr, emr, cgr;
        uint16_t cdr[NADC];
        uint64_t done_at;
        int last_ch;
    } adc;

    struct Dacc { uint32_t mr, chsr; uint16_t val[2]; } dacc;

    // ------------------------------------------------------------------ Machine
    void reset(bool hard) override {
        arm_reset(hard);
        for (int p = 0; p < NPIO; p++) {
            pio[p] = Pio();
            pio[p].psr = 0xFFFFFFFF;            // every line a plain I/O
            pio[p].pusr = 0;                    // pull-ups on (PUSR bit 0 = enabled)
        }
        for (int i = 0; i < NUSART; i++) us[i] = Uart();
        for (int i = 0; i < NTC; i++) { tc[i] = Tc(); tc[i].next = UINT64_MAX; }
        for (int i = 0; i < NPWM; i++) { pw[i] = PwmCh(); pw[i].next = UINT64_MAX; }
        pwm_clk = pwm_sr = pwm_imr1 = pwm_isr1 = 0;
        adc = Adc();
        adc.done_at = UINT64_MAX;
        adc.last_ch = -1;
        dacc = Dacc();
        for (int p = 0; p < NPIO; p++) {                 // the levels out of reset are no edges: nothing latched
            pio[p].lv = 0;
            for (int b = 0; b < 32; b++) if (bit_level(p, b)) pio[p].lv |= 1u << b;
        }
        chip_pins(cycles);
        schedule();
    }

    // ------------------------------------------------------------------ pins
    int periph_drive(int p, int b, std::string *what) const {
        const Pio &P = pio[p];
        if (P.psr & (1u << b)) return -1;
        bool sel_b = (P.absr >> b) & 1;
        for (int u = 0; u < NUSART; u++) {
            const UartPins &up = UART_PINS[u];
            if (up.tx_port == p && up.tx_bit == b && (bool)up.periph_b == sel_b && us[u].tx_en) { if (what) *what = "TX"; return us[u].tx.lvl; }
        }
        if (!sel_b) return -1;
        for (size_t k = 0; k < sizeof TIO_PINS / sizeof TIO_PINS[0]; k++) {
            const TioPin &t = TIO_PINS[k];
            if (t.port != p || t.bit != b) continue;
            const Tc &c = tc[t.ch];
            bool out = (c.cmr >> 15) & 1 && (t.ab == 0 || ((c.cmr >> 10) & 3) != 0); // waveform; TIOB an output unless EEVT is TIOB
            if (!out) return -1;
            if (what) *what = "PWM";
            return t.ab ? c.tiob : c.tioa;
        }
        for (size_t k = 0; k < sizeof PWM_PINS / sizeof PWM_PINS[0]; k++) {
            const PwmPin &w = PWM_PINS[k];
            if (w.port != p || w.bit != b) continue;
            if (what) *what = "PWM";
            if (!((pwm_sr >> w.ch) & 1)) return 0;
            return w.low ? !pw[w.ch].oc : pw[w.ch].oc;
        }
        return -1;
    }
    int bit_level(int p, int b) const {
        int d = periph_drive(p, b, 0);
        if (d >= 0) return d;
        const Pio &P = pio[p];
        if ((P.psr & P.osr) & (1u << b)) return (P.odsr >> b) & 1;
        int pin = bitpin[p][b];
        if (pin >= 0 && ext[pin] >= 0) return ext[pin];
        if (!((P.pusr >> b) & 1)) return 1;                          // pull-up
        if (p == UART_PINS[CONSOLE].rx_port && b == UART_PINS[CONSOLE].rx_bit) return 1; // the USB bridge drives RX idle high
        // nothing drives it: a floating line keeps its level (its capacitance). The core's init() turns every
        // pull-up off; reading 0 at once would latch a false edge in PIO_ISR for the first attachInterrupt()
        return (P.lv >> b) & 1;
    }
    void chip_pins(uint64_t at) override {
        for (int p = 0; p < NPIO; p++) {
            uint32_t lv = 0;
            for (int b = 0; b < 32; b++) if (bit_level(p, b)) lv |= 1u << b;
            uint32_t ch = lv ^ pio[p].lv;
            pio[p].lv = lv;
            if (ch) pio_edges(p, ch, lv);
            for (int b = 0; b < 32; b++) {
                int pin = bitpin[p][b];
                if (pin >= 0) log_pin(pin, (lv >> b) & 1, at);
            }
        }
    }
    void pins_changed() override { chip_pins(cycles); }
    int level(int pin) const override { return (pio[PIN_MAP[pin][0]].lv >> PIN_MAP[pin][1]) & 1; }
    bool is_output(int pin) const override {
        int p = PIN_MAP[pin][0], b = PIN_MAP[pin][1];
        return ((pio[p].psr & pio[p].osr) >> b) & 1 || periph_drive(p, b, 0) >= 0;
    }
    bool pwm_active(int pin) const override {
        std::string w;
        return periph_drive(PIN_MAP[pin][0], PIN_MAP[pin][1], &w) >= 0 && w == "PWM";
    }
    std::string pin_mode(int pin) const override {
        int p = PIN_MAP[pin][0], b = PIN_MAP[pin][1];
        std::string w;
        if (periph_drive(p, b, &w) >= 0) return w;
        const Pio &P = pio[p];
        if (!((P.psr >> b) & 1))
            for (int u = 0; u < NUSART; u++)
                if (UART_PINS[u].rx_port == p && UART_PINS[u].rx_bit == b && us[u].rx_en) return "RX";
        if (pin == DAC0_PIN || pin == DAC0_PIN + 1) if ((dacc.chsr >> (pin - DAC0_PIN)) & 1) return "DAC";
        if (((P.psr & P.osr) >> b) & 1) return "OUT";
        if (pin >= ADC_PIN0 && pin < ADC_PIN0 + NANALOG) for (int c = 0; c < NADC; c++)
            if (ADC_INPUT[c] == pin - ADC_PIN0 && ((adc.chsr >> c) & 1)) return "ADC";
        if (!((P.pusr >> b) & 1)) return "IN_PU";
        return "IN";
    }
    int adc_channel_now() const override { return adc.last_ch >= 0 && ((adc.chsr >> adc.last_ch) & 1) ? ADC_INPUT[adc.last_ch] : -1; }
    std::string pin_port_name(int pin) const override { return fmt("P%c%02d", "ABCD"[PIN_MAP[pin][0]], PIN_MAP[pin][1]); }

    // ------------------------------------------------------------------ PIO interrupts
    void pio_edges(int p, uint32_t ch, uint32_t lv) {
        Pio &P = pio[p];
        for (int b = 0; b < 32; b++) {
            if (!(ch & (1u << b))) continue;
            bool hi = (lv >> b) & 1;
            bool add = !((P.aimmr >> b) & 1) || ((P.frlhsr >> b) & 1) == (uint32_t)hi; // any edge, or the selected one / level
            if (add) P.isr |= 1u << b;
        }
        cpu.set_irq_line(IRQ_PIOA + p, (P.isr & P.imr) != 0);
    }
    void pio_levels(int p) {
        Pio &P = pio[p];
        uint32_t lvl = P.aimmr & P.elsr;       // level-sensitive lines
        for (int b = 0; b < 32; b++)
            if ((lvl >> b) & 1 && ((P.lv >> b) & 1) == ((P.frlhsr >> b) & 1)) P.isr |= 1u << b;
        cpu.set_irq_line(IRQ_PIOA + p, (P.isr & P.imr) != 0);
    }

    // ------------------------------------------------------------------ serial
    std::vector<SerialInfo> serial_ports() const override {
        std::vector<SerialInfo> v;
        for (int u = 0; u < NUSART; u++) {
            SerialInfo i;
            i.name = std::string(UART_NAME[u]).substr(0, 7);
            while (!i.name.empty() && i.name[i.name.size() - 1] == ' ') i.name.erase(i.name.size() - 1);
            i.tx_on = us[u].tx_en;
            i.rx_on = us[u].rx_en;
            i.baud = us[u].bitc > 0 ? f_cpu / us[u].bitc : 0;
            i.txn = us[u].txn;
            i.rxn = us[u].rxn;
            v.push_back(i);
        }
        return v;
    }
    int console_bit_cycles() const override { return us[CONSOLE].tx_en ? (int)(us[CONSOLE].bitc + 0.5) : 0; }
    double uart_bitc(int u) const {
        // UART: MCK / (16 CD); USART: MCK / (8 (2 - OVER) (CD + FP / 8))
        const Uart &x = us[u];
        uint32_t cd = x.brgr & 0xFFFF;
        if (!cd) return 0;
        if (u == 0) return 16.0 * cd;
        double over = (x.mr >> 19) & 1 ? 8 : 16;
        return over * (cd + ((x.brgr >> 16) & 7) / 8.0);
    }
    uint32_t uart_sr(int u) const {
        const Uart &x = us[u];
        uint32_t sr = 0;
        if (x.rxrdy) sr |= 1;
        if (x.tx_en && !x.thr_full) sr |= 2;                       // TXRDY
        if (x.ovre) sr |= 1u << 5;
        if (x.tx_en && !x.thr_full && !x.tx.busy) sr |= 1u << 9;   // TXEMPTY
        return sr;
    }
    void uart_irq(int u) { cpu.set_irq_line(UART_IRQ[u], (uart_sr(u) & us[u].imr) != 0); }
    void uart_tx_due(int u, uint64_t at) {
        Uart &x = us[u];
        if (x.tx.due()) {
            x.txn++;
            if (u == CONSOLE) console_out(x.tx.byte);
            if (x.thr_full) { x.thr_full = false; x.tx.start(x.thr, at, x.bitc); }
            uart_irq(u);
        }
        chip_pins(at);
    }
    void uart_rx_poll() {
        Uart &x = us[CONSOLE];
        if (x.rx.busy || rxq.empty() || !x.rx_en || x.rxrdy || x.bitc <= 0) return;
        x.rx.start(rxq.front(), cycles, x.bitc);
        rxq.pop_front();
    }
    uint32_t uart_read(int u, uint32_t off) {
        Uart &x = us[u];
        switch (off) {
        case 0x04: return x.mr;
        case 0x10: return x.imr;
        case 0x14: return uart_sr(u);
        case 0x18: {
            uint8_t d = x.rhr;
            x.rxrdy = false;
            uart_irq(u);
            if (u == CONSOLE) { uart_rx_poll(); schedule(); }
            return d;
        }
        case 0x20: return x.brgr;
        }
        return store_read(UART_ADDR[u] + off, 4);
    }
    void uart_write(int u, uint32_t off, uint32_t v) {
        Uart &x = us[u];
        switch (off) {
        case 0x00: // CR
            if (v & (1u << 2)) { x.rxrdy = false; x.rx.done(); }   // RSTRX
            if (v & (1u << 3)) { x.thr_full = false; }              // RSTTX
            if (v & (1u << 4)) x.rx_en = true;
            if (v & (1u << 5)) x.rx_en = false;
            if (v & (1u << 6)) x.tx_en = true;
            if (v & (1u << 7)) x.tx_en = false;
            if (v & (1u << 8)) x.ovre = false;                      // RSTSTA
            break;
        case 0x04: x.mr = v; x.bitc = uart_bitc(u); break;
        case 0x08: x.imr |= v; break;
        case 0x0C: x.imr &= ~v; break;
        case 0x1C: // THR
            if (!x.tx_en) break;
            if (!x.tx.busy) x.tx.start((uint8_t)v, cycles, x.bitc);
            else if (!x.thr_full) { x.thr = (uint8_t)v; x.thr_full = true; }
            break;
        case 0x20: x.brgr = v; x.bitc = uart_bitc(u); break;
        default: store_write(UART_ADDR[u] + off, v, 4);
        }
        uart_irq(u);
        if (u == CONSOLE) uart_rx_poll();
        chip_pins(cycles);
        schedule();
    }

    // ------------------------------------------------------------------ TC
    bool tc_wave(const Tc &c) const { return (c.cmr >> 15) & 1; }
    uint32_t tc_top(const Tc &c) const {
        bool rc_trig = tc_wave(c) ? ((c.cmr >> 13) & 3) == 2 : (c.cmr >> 14) & 1; // WAVSEL UP_RC / CPCTRG
        return rc_trig ? c.rc : 0xFFFFFFFF;
    }
    uint32_t tc_count(const Tc &c) const {
        if (!c.running) return 0;
        return (uint32_t)(((cycles - c.base) / c.div) % ((uint64_t)tc_top(c) + 1));
    }
    void tc_setup(int i) {
        Tc &c = tc[i];
        int clks = (int)(c.cmr & 7);
        c.div = clks < 4 ? TC_DIV[clks] : (uint32_t)(f_cpu / SLOW_CLOCK + 0.5);
        tc_next(i, cycles);
    }
    void tc_next(int i, uint64_t now) {
        Tc &c = tc[i];
        if (!c.running) { c.next = UINT64_MAX; return; }
        uint64_t per = ((uint64_t)tc_top(c) + 1) * c.div;
        while (c.base + per <= now) c.base += per;
        uint64_t best = c.base + per;
        int kind = 3;
        uint32_t cmp[3] = {c.ra, c.rb, c.rc};
        for (int k = 0; k < 3; k++) {
            if (cmp[k] > tc_top(c) || (k < 2 && !tc_wave(c))) continue;
            uint64_t at = c.base + (uint64_t)cmp[k] * c.div;
            if (at > now && at < best) { best = at; kind = k; }
        }
        c.next = best;
        c.next_kind = kind;
    }
    static void tc_act(int &lvl, uint32_t act) { if (act == 1) lvl = 1; else if (act == 2) lvl = 0; else if (act == 3) lvl = !lvl; }
    void tc_match(Tc &c, int k) {
        c.sr |= 1u << (2 + k);                                                // CPAS CPBS CPCS
        if (!tc_wave(c)) return;
        if (k == 0) tc_act(c.tioa, (c.cmr >> 16) & 3);
        if (k == 1) tc_act(c.tiob, (c.cmr >> 24) & 3);
        if (k == 2) { tc_act(c.tioa, (c.cmr >> 18) & 3); tc_act(c.tiob, (c.cmr >> 26) & 3); }
    }
    void tc_event(int i, uint64_t at) {
        Tc &c = tc[i];
        if (c.next_kind == 3) {                                               // a new period: the count is 0
            c.base = at;
            if (tc_top(c) == 0xFFFFFFFF) c.sr |= 1;                           // COVFS (UP_RC wraps silently)
            uint32_t cmp[3] = {c.ra, c.rb, c.rc};
            for (int k = 0; k < 3; k++) if (cmp[k] == 0 && (k == 2 || tc_wave(c))) tc_match(c, k);
        } else tc_match(c, c.next_kind);
        cpu.set_irq_line(IRQ_TC0 + i, (c.sr & c.imr) != 0);
        tc_next(i, at);
        chip_pins(at);
    }
    uint32_t tc_read(int i, uint32_t off) {
        Tc &c = tc[i];
        switch (off) {
        case 0x04: return c.cmr;
        case 0x10: return tc_count(c);
        case 0x14: return c.ra;
        case 0x18: return c.rb;
        case 0x1C: return c.rc;
        case 0x20: {
            uint32_t s = c.sr | (c.clk_en ? 1u << 16 : 0) | (uint32_t)c.tioa << 17 | (uint32_t)c.tiob << 18;
            c.sr = 0;
            cpu.set_irq_line(IRQ_TC0 + i, false);
            return s;
        }
        case 0x2C: return c.imr;
        }
        return store_read(TC_BASE + (i / 3) * TC_BLOCK + (i % 3) * TC_CH + off, 4);
    }
    void tc_write(int i, uint32_t off, uint32_t v) {
        Tc &c = tc[i];
        switch (off) {
        case 0x00: // CCR
            if (v & 1) c.clk_en = true;
            if (v & 2) { c.clk_en = false; c.running = false; }
            if ((v & 4) && c.clk_en) {          // SWTRG: restart from 0
                c.running = true;
                c.base = cycles;
                if (tc_wave(c)) { tc_act(c.tioa, (c.cmr >> 22) & 3); tc_act(c.tiob, (c.cmr >> 30) & 3); }
            }
            break;
        case 0x04: c.cmr = v; break;
        case 0x14: c.ra = v; break;
        case 0x18: c.rb = v; break;
        case 0x1C: c.rc = v; break;
        case 0x24: c.imr |= v; break;
        case 0x28: c.imr &= ~v; break;
        default: store_write(TC_BASE + (i / 3) * TC_BLOCK + (i % 3) * TC_CH + off, v, 4);
        }
        tc_setup(i);
        cpu.set_irq_line(IRQ_TC0 + i, (c.sr & c.imr) != 0);
        chip_pins(cycles);
        schedule();
    }

    // ------------------------------------------------------------------ PWM (left-aligned)
    uint64_t pwm_tick(const PwmCh &c) const {
        uint32_t cpre = c.cmr & 0xF;
        if (cpre <= 10) return 1ull << cpre;
        uint32_t div = cpre == 11 ? pwm_clk & 0xFF : (pwm_clk >> 16) & 0xFF;
        uint32_t pre = cpre == 11 ? (pwm_clk >> 8) & 0xF : (pwm_clk >> 24) & 0xF;
        return div ? (uint64_t)div << pre : 0;
    }
    // CPOL 0: OCx low for CDTY counts, then high to the period end; CPOL 1 the inverse
    void pwm_period(int i, uint64_t at) {
        PwmCh &c = pw[i];
        if (c.upd_dty) { c.cdty = c.cdtyupd; c.upd_dty = false; }
        if (c.upd_prd) { c.cprd = c.cprdupd; c.upd_prd = false; }
        c.base = at;
        int pol = (c.cmr >> 9) & 1;
        c.oc = c.cdty ? pol : !pol;
        pwm_isr1 |= 1u << i;
        pwm_schedule(i, at);
    }
    void pwm_schedule(int i, uint64_t now) {
        PwmCh &c = pw[i];
        uint64_t t = pwm_tick(c);
        if (!((pwm_sr >> i) & 1) || !t || !c.cprd) { c.next = UINT64_MAX; return; }
        uint64_t duty_at = c.base + (uint64_t)c.cdty * t, end = c.base + (uint64_t)c.cprd * t;
        if (c.cdty && c.cdty < c.cprd && duty_at > now) { c.next = duty_at; c.at_period = false; }
        else { c.next = end; c.at_period = true; }
    }
    void pwm_event(int i, uint64_t at) {
        PwmCh &c = pw[i];
        if (c.at_period) pwm_period(i, at);
        else { c.oc = !((c.cmr >> 9) & 1); pwm_schedule(i, at); }
        cpu.set_irq_line(IRQ_PWM, (pwm_isr1 & pwm_imr1) != 0);
        chip_pins(at);
    }
    uint32_t pwm_read(uint32_t off) {
        if (off >= PWM_CH_BASE && off < PWM_CH_BASE + NPWM * PWM_CH) {
            int i = (int)((off - PWM_CH_BASE) / PWM_CH);
            const PwmCh &c = pw[i];
            switch ((off - PWM_CH_BASE) % PWM_CH) {
            case 0x00: return c.cmr;
            case 0x04: return c.cdty;
            case 0x0C: return c.cprd;
            case 0x14: { uint64_t t = pwm_tick(c); return t && c.next != UINT64_MAX ? (uint32_t)((cycles - c.base) / t) : 0; }
            }
        }
        switch (off) {
        case 0x00: return pwm_clk;
        case 0x0C: return pwm_sr;
        case 0x18: return pwm_imr1;
        case 0x1C: { uint32_t r = pwm_isr1; pwm_isr1 = 0; cpu.set_irq_line(IRQ_PWM, false); return r; }
        }
        return store_read(PWM_BASE + off, 4);
    }
    void pwm_write(uint32_t off, uint32_t v) {
        if (off >= PWM_CH_BASE && off < PWM_CH_BASE + NPWM * PWM_CH) {
            int i = (int)((off - PWM_CH_BASE) / PWM_CH);
            PwmCh &c = pw[i];
            switch ((off - PWM_CH_BASE) % PWM_CH) {
            case 0x00: c.cmr = v; break;
            case 0x04: c.cdty = v & 0xFFFF; break;
            case 0x08: c.cdtyupd = v & 0xFFFF; c.upd_dty = true; break;
            case 0x0C: c.cprd = v & 0xFFFF; break;
            case 0x10: c.cprdupd = v & 0xFFFF; c.upd_prd = true; break;
            default: store_write(PWM_BASE + off, v, 4);
            }
            if (!((pwm_sr >> i) & 1)) c.oc = (c.cmr >> 9) & 1;
            pwm_schedule(i, cycles);
        } else switch (off) {
            case 0x00: pwm_clk = v; break;
            case 0x04:
                for (int i = 0; i < NPWM; i++)
                    if ((v >> i) & 1 && !((pwm_sr >> i) & 1)) { pwm_sr |= 1u << i; pwm_period(i, cycles); }
                break;
            case 0x08:
                for (int i = 0; i < NPWM; i++)
                    if ((v >> i) & 1) { pwm_sr &= ~(1u << i); pw[i].next = UINT64_MAX; }
                break;
            case 0x10: pwm_imr1 |= v; break;
            case 0x14: pwm_imr1 &= ~v; break;
            default: store_write(PWM_BASE + off, v, 4);
            }
        cpu.set_irq_line(IRQ_PWM, (pwm_isr1 & pwm_imr1) != 0);
        chip_pins(cycles);
        schedule();
    }

    // ------------------------------------------------------------------ ADC (12-bit, 0..3.3 V)
    void adc_start() {
        int n = 0;
        for (int c = 0; c < NADC; c++) n += (adc.chsr >> c) & 1;
        if (!n) return;
        uint32_t presc = (adc.mr >> 8) & 0xFF, track = (adc.mr >> 24) & 0xF;
        uint64_t adc_clk = 2ull * (presc + 1);
        adc.done_at = cycles + (uint64_t)n * adc_clk * (track + 1 + ADC_CONV_CLOCKS);
    }
    void adc_done() {
        adc.done_at = UINT64_MAX;
        bool low = (adc.mr >> 4) & 1;
        double full = low ? 1023 : 4095;
        for (int c = 0; c < NADC; c++) {
            if (!((adc.chsr >> c) & 1)) continue;
            double vin = c == ADC_TEMP ? 0.8 : ADC_INPUT[c] >= 0 ? adc_volts(ADC_INPUT[c]) : 0;
            double r = vin / board.vdd * full;
            adc.cdr[c] = (uint16_t)(r < 0 ? 0 : r > full ? full : r + 0.5);
            adc.isr |= 1u << c;
            adc.lcdr = adc.cdr[c] | ((adc.emr >> 24) & 1 ? (uint32_t)c << 12 : 0);   // CHNB only with EMR.TAG
            adc.last_ch = c;
        }
        adc.isr |= 1u << 24;                       // DRDY
        cpu.set_irq_line(IRQ_ADC, (adc.isr & adc.imr) != 0);
    }
    uint32_t adc_read(uint32_t off) {
        switch (off) {
        case 0x04: return adc.mr;
        case 0x18: return adc.chsr;
        case 0x20: { adc.isr &= ~(1u << 24); cpu.set_irq_line(IRQ_ADC, (adc.isr & adc.imr) != 0); return adc.lcdr; }
        case 0x2C: return adc.imr;
        case 0x30: return adc.isr;
        case 0x40: return adc.emr;
        case 0x48: return adc.cgr;
        }
        if (off >= 0x50 && off < 0x50 + 4 * NADC) {
            int c = (int)(off - 0x50) / 4;
            adc.isr &= ~(1u << c);
            return adc.cdr[c];
        }
        return store_read(ADC_BASE + off, 4);
    }
    void adc_write(uint32_t off, uint32_t v) {
        switch (off) {
        case 0x00: if (v & 1) { uint64_t d = UINT64_MAX; adc = Adc(); adc.done_at = d; adc.last_ch = -1; } if (v & 2) adc_start(); break;
        case 0x04: adc.mr = v; break;
        case 0x10: adc.chsr |= v & 0xFFFF; break;
        case 0x14: adc.chsr &= ~v; break;
        case 0x24: adc.imr |= v; break;
        case 0x28: adc.imr &= ~v; break;
        case 0x40: adc.emr = v; break;
        case 0x48: adc.cgr = v; break;
        default: store_write(ADC_BASE + off, v, 4);
        }
        cpu.set_irq_line(IRQ_ADC, (adc.isr & adc.imr) != 0);
        schedule();
    }

    // ------------------------------------------------------------------ DACC (12-bit; the Due's output spans 1/6..5/6 of 3.3 V)
    uint32_t dacc_read(uint32_t off) {
        switch (off) {
        case 0x04: return dacc.mr;
        case 0x18: return dacc.chsr;
        case 0x30: return 3;            // TXRDY, EOC: a conversion takes no time here
        }
        return store_read(DACC_BASE + off, 4);
    }
    void dacc_write(uint32_t off, uint32_t v) {
        switch (off) {
        case 0x00: if (v & 1) dacc = Dacc(); break;
        case 0x04: dacc.mr = v; break;
        case 0x10: dacc.chsr |= v & 3; break;
        case 0x14: dacc.chsr &= ~v; break;
        case 0x20: dacc.val[(dacc.mr >> 16) & 1] = (uint16_t)(v & 0xFFF); break;
        default: store_write(DACC_BASE + off, v, 4);
        }
    }
    double dac_volts(int ch) const { return board.vdd / 6 + dacc.val[ch] / 4095.0 * board.vdd * 4 / 6; }

    // ------------------------------------------------------------------ PIO registers
    uint32_t pio_read(int p, uint32_t off) {
        Pio &P = pio[p];
        switch (off) {
        case 0x08: return P.psr;
        case 0x18: return P.osr;
        case 0x38: return P.odsr;
        case 0x3C: return P.lv;
        case 0x48: return P.imr;
        case 0x4C: { uint32_t r = P.isr; P.isr = 0; pio_levels(p); return r; }
        case 0x68: return P.pusr;
        case 0x70: return P.absr;
        case 0xA8: return P.owsr;
        case 0xB8: return P.aimmr;
        case 0xC8: return P.elsr;
        case 0xD8: return P.frlhsr;
        }
        return store_read(PIO_BASE + p * PIO_STRIDE + off, 4);
    }
    void pio_write(int p, uint32_t off, uint32_t v) {
        Pio &P = pio[p];
        switch (off) {
        case 0x00: P.psr |= v; break;
        case 0x04: P.psr &= ~v; break;
        case 0x10: P.osr |= v; break;
        case 0x14: P.osr &= ~v; break;
        case 0x30: P.odsr |= v; break;
        case 0x34: P.odsr &= ~v; break;
        case 0x38: P.odsr = (P.odsr & ~P.owsr) | (v & P.owsr); break;
        case 0x40: P.imr |= v; break;
        case 0x44: P.imr &= ~v; break;
        case 0x60: P.pusr |= v; break;      // PUDR: pull-up off
        case 0x64: P.pusr &= ~v; break;     // PUER
        case 0x70: P.absr = v; break;
        case 0xA0: P.owsr |= v; break;
        case 0xA4: P.owsr &= ~v; break;
        case 0xB0: P.aimmr |= v; break;
        case 0xB4: P.aimmr &= ~v; break;
        case 0xC0: P.elsr &= ~v; break;     // ESR: edge
        case 0xC4: P.elsr |= v; break;      // LSR: level
        case 0xD0: P.frlhsr &= ~v; break;   // FELLSR: falling / low
        case 0xD4: P.frlhsr |= v; break;    // REHLSR: rising / high
        default: store_write(PIO_BASE + p * PIO_STRIDE + off, v, 4);
        }
        chip_pins(cycles);
        pio_levels(p);
    }

    // ------------------------------------------------------------------ scheduling
    void schedule() {
        uint64_t n = adc.done_at;
        for (int u = 0; u < NUSART; u++) { if (us[u].tx.next < n) n = us[u].tx.next; if (us[u].rx.at < n) n = us[u].rx.at; }
        for (int i = 0; i < NTC; i++) if (tc[i].next < n) n = tc[i].next;
        for (int i = 0; i < NPWM; i++) if (pw[i].next < n) n = pw[i].next;
        cpu.set_bus_event(n);
    }
    void service(uint64_t now) override {
        for (;;) {
            uint64_t best = adc.done_at;
            int who = 300;
            for (int u = 0; u < NUSART; u++) {
                if (us[u].tx.next < best) { best = us[u].tx.next; who = u; }
                if (us[u].rx.at < best) { best = us[u].rx.at; who = 100 + u; }
            }
            for (int i = 0; i < NTC; i++) if (tc[i].next < best) { best = tc[i].next; who = 200 + i; }
            for (int i = 0; i < NPWM; i++) if (pw[i].next < best) { best = pw[i].next; who = 400 + i; }
            if (best > now) break;
            if (who < 100) uart_tx_due(who, best);
            else if (who < 200) {
                Uart &x = us[who - 100];
                if (x.rxrdy) x.ovre = true;
                x.rhr = x.rx.byte;
                x.rxrdy = true;
                x.rx.done();
                x.rxn++;
                uart_irq(who - 100);
            } else if (who < 300) tc_event(who - 200, best);
            else if (who == 300) adc_done();
            else pwm_event(who - 400, best);
        }
        uart_rx_poll();
        schedule();
    }

    // ------------------------------------------------------------------ bus
    uint32_t read(uint32_t a, int size) override {
        uint32_t w = read32(a & ~3u);
        uint32_t sh = 8 * (a & 3);
        return size == 4 ? w : (w >> sh) & (size == 2 ? 0xFFFF : 0xFF);
    }
    uint32_t read32(uint32_t a) {
        if (a >= PIO_BASE && a < PIO_BASE + NPIO * PIO_STRIDE) return pio_read((int)((a - PIO_BASE) / PIO_STRIDE), (a - PIO_BASE) % PIO_STRIDE);
        for (int u = 0; u < NUSART; u++) if (a >= UART_ADDR[u] && a < UART_ADDR[u] + 0x100) return uart_read(u, a - UART_ADDR[u]);
        if (a >= TC_BASE && a < TC_BASE + 3 * TC_BLOCK) {
            uint32_t blk = (a - TC_BASE) / TC_BLOCK, off = (a - TC_BASE) % TC_BLOCK;
            if (off < 3 * TC_CH) return tc_read((int)(blk * 3 + off / TC_CH), off % TC_CH);
        }
        if (a >= PWM_BASE && a < PWM_BASE + 0x400) return pwm_read(a - PWM_BASE);
        if (a >= ADC_BASE && a < ADC_BASE + 0x100) return adc_read(a - ADC_BASE);
        if (a >= DACC_BASE && a < DACC_BASE + 0x100) return dacc_read(a - DACC_BASE);
        if (a == PMC_BASE + 0x68) return PMC_SR_READY;
        if (a == PMC_BASE + 0x18) return store_read(PMC_BASE + 0x18, 4); // PCSR0
        if (a == EEFC0_FSR || a == EEFC1_FSR) return 1;                     // FRDY
        if (a == UOTGHS_BASE + UOTGHS_SR) return UOTGHS_SR_CLKUSABLE;
        if (a >= UOTGHS_BASE + UOTGHS_DEVEPTISR && a < UOTGHS_BASE + UOTGHS_DEVEPTISR + 0x28) return UOTGHS_EP_READY;
        return store_read(a, 4);
    }
    void write(uint32_t a, uint32_t v, int size) override {
        if (size != 4) { // narrow stores into peripheral registers: merge into the word
            uint32_t sh = 8 * (a & 3), m = (size == 2 ? 0xFFFFu : 0xFFu) << sh;
            uint32_t w = (store_read(a & ~3u, 4) & ~m) | ((v << sh) & m);
            a &= ~3u;
            v = w;
        }
        if (a >= PIO_BASE && a < PIO_BASE + NPIO * PIO_STRIDE) { pio_write((int)((a - PIO_BASE) / PIO_STRIDE), (a - PIO_BASE) % PIO_STRIDE, v); return; }
        for (int u = 0; u < NUSART; u++) if (a >= UART_ADDR[u] && a < UART_ADDR[u] + 0x100) { uart_write(u, a - UART_ADDR[u], v); return; }
        if (a >= TC_BASE && a < TC_BASE + 3 * TC_BLOCK) {
            uint32_t blk = (a - TC_BASE) / TC_BLOCK, off = (a - TC_BASE) % TC_BLOCK;
            if (off < 3 * TC_CH) { tc_write((int)(blk * 3 + off / TC_CH), off % TC_CH, v); return; }
        }
        if (a >= PWM_BASE && a < PWM_BASE + 0x400) { pwm_write(a - PWM_BASE, v); return; }
        if (a >= ADC_BASE && a < ADC_BASE + 0x100) { adc_write(a - ADC_BASE, v); return; }
        if (a >= DACC_BASE && a < DACC_BASE + 0x100) { dacc_write(a - DACC_BASE, v); return; }
        if (a == PMC_BASE + 0x10) { store_write(PMC_BASE + 0x18, store_read(PMC_BASE + 0x18, 4) | v, 4); return; }   // PCER0
        if (a == PMC_BASE + 0x14) { store_write(PMC_BASE + 0x18, store_read(PMC_BASE + 0x18, 4) & ~v, 4); return; }  // PCDR0
        if (a == RSTC_CR && (v & 0xFF000000u) == RSTC_KEY && (v & RSTC_PROCRST)) { cpu.reset_req = true; return; }
        store_write(a, v, 4);
    }

    // ------------------------------------------------------------------ the debugger's panels
    std::string periph_text() const override {
        std::string s;
        for (int i = 0; i < NTC; i++) {
            const Tc &c = tc[i];
            if (!c.clk_en && !c.cmr) continue;
            std::string l = fmt("TC%d  %s /%-4u C%-8u RA%-7u RB%-7u RC%u", i, tc_wave(c) ? "wave" : "capt", c.div, tc_count(c), c.ra, c.rb, c.rc);
            s += (c.running ? l : "[dim]" + l + "[/]") + "\n";
        }
        for (int i = 0; i < NPWM; i++) {
            const PwmCh &c = pw[i];
            if (!((pwm_sr >> i) & 1)) continue;
            s += fmt("PWM%d /%llu duty %u of %u (%.0f Hz)\n", i, (unsigned long long)pwm_tick(c), c.cdty, c.cprd,
                     pwm_tick(c) && c.cprd ? f_cpu / (double)(pwm_tick(c) * c.cprd) : 0.0);
        }
        if (s.empty()) s = "[dim]timers off[/]\n";
        for (int u = 0; u < NUSART; u++) {
            const Uart &x = us[u];
            bool on = x.tx_en || x.rx_en;
            std::string l = fmt("%s %s%s%.0f baud tx %llu rx %llu", UART_NAME[u], x.tx_en ? "TX " : "", x.rx_en ? "RX " : "",
                                x.bitc > 0 ? f_cpu / x.bitc : 0.0, (unsigned long long)x.txn, (unsigned long long)x.rxn);
            s += (on ? l : "[dim]" + l + "[/]") + "\n";
        }
        std::string a = fmt("ADC  ch %04X last AD%d %d-bit%s", adc.chsr, adc.last_ch, (adc.mr >> 4) & 1 ? 10 : 12, adc.done_at != UINT64_MAX ? " busy" : "");
        s += (adc.chsr ? a : "[dim]" + a + "[/]") + "\n";
        if (dacc.chsr) s += fmt("DACC %u (%.3f V) %u (%.3f V)\n", dacc.val[0], dac_volts(0), dacc.val[1], dac_volts(1));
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
        const Pio &P = pio[p];
        rows.push_back(PinRow("pio", fmt("%s OUT %d ODSR %d PU %d", (P.psr >> b) & 1 ? "PIO" : ((P.absr >> b) & 1 ? "periph B" : "periph A"),
                                                 (int)((P.osr >> b) & 1), (int)((P.odsr >> b) & 1), (int)!((P.pusr >> b) & 1)), false));
        if ((P.psr >> b) & 1 || !((P.absr >> b) & 1)) return;
        for (size_t k = 0; k < sizeof TIO_PINS / sizeof TIO_PINS[0]; k++) {
            const TioPin &t = TIO_PINS[k];
            if (t.port != p || t.bit != b) continue;
            const Tc &c = tc[t.ch];
            uint32_t cmp = t.ab ? c.rb : c.ra;
            rows.push_back(PinRow("timer", fmt("TC%d TIO%c /%u", t.ch, t.ab ? 'B' : 'A', c.div), true));
            rows.push_back(PinRow("compare", fmt("R%c %u of RC %u", t.ab ? 'B' : 'A', cmp, c.rc), true));
            if (c.running && c.rc) rows.push_back(PinRow("expect", fmt("%.2f Hz  %.1f %%", f_cpu / ((double)c.div * (c.rc + 1)), 100.0 * cmp / (c.rc + 1)), true));
        }
        for (size_t k = 0; k < sizeof PWM_PINS / sizeof PWM_PINS[0]; k++) {
            const PwmPin &w = PWM_PINS[k];
            if (w.port != p || w.bit != b) continue;
            const PwmCh &c = pw[w.ch];
            rows.push_back(PinRow("pwm", fmt("PWM%c%d /%llu", w.low ? 'L' : 'H', w.ch, (unsigned long long)pwm_tick(c)), true));
            rows.push_back(PinRow("duty", fmt("%u of %u", c.cdty, c.cprd), true));
            if (pwm_tick(c) && c.cprd)
                rows.push_back(PinRow("expect", fmt("%.2f Hz  %.1f %%", f_cpu / (double)(pwm_tick(c) * c.cprd),
                                                            100.0 * (w.low ? c.cdty : c.cprd - c.cdty) / c.cprd), true));
        }
    }
};

std::unique_ptr<Machine> make_sam3x(const Options &o) { return std::unique_ptr<Machine>(new Sam3x(o)); }

} // namespace arduinoemu
