// arduinoEmu - the AVR core: the ATmega328P (Arduino Nano), ATmega2560 (Arduino Mega) and ATtiny2313 as one
// class Avr. Everything a chip differs in is a McuConfig; nothing is global, so several can run at once.
// The full instruction set (AVRe+), Timer0..5, USART0 (bit-accurate TX), ADC, GPIO with pull-ups, external and
// pin-change interrupts, EEPROM, watchdog, SPI / TWI stubs, sleep.
// SPDX-License-Identifier: MIT
#ifndef ARDUINOEMU_AVR_H
#define ARDUINOEMU_AVR_H

#include "arduinoemu/boards.h"
#include "arduinoemu/machine.h"
#include "arduinoemu/util.h"

#include <algorithm>
#include <cstdarg>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

namespace arduinoemu {


enum McuType { MCU_ATMEGA328P = 0, MCU_ATTINY2313, MCU_ATMEGA2560 };
static const int MAX_PORTS = 11; // the Mega's A..L

// What differs between the supported chips (data-space addresses)
struct McuConfig {
    McuType type;
    const char *display_name;
    int flash_words;
    uint32_t pc_mask;
    int ram_start, ram_end; // first SRAM address, RAMEND + 1
    int ee_size;
    int boot_bytes;
    int npins;
    bool has_sph, has_adc;
    int num_timers;
    int num_irqs;
    const char *const *irq_names;
    const char *const *pin_names;
    const char *port_letters; // per port index
    int a_ddr[MAX_PORTS], a_port[MAX_PORTS];
    int ucsra, ucsrb, ucsrc, ubrrl, ubrrh;
    int eecr, eedr, eearl, eearh;
    int wdtcsr, mcusr;
    int nports;                  // ports in a_ddr / a_port / port_letters
    int uart_port;               // port of the USART0 pins (RX bit 0, TX bit 1)
    int adc_pin0, nadc;          // first analog pin index (A0) and ADC channels
    bool pc22;                   // 22-bit PC: return addresses are 3 bytes, EIND / RAMPZ exist
    const int8_t (*pin_map)[2];  // per pin: (port, bit); null = the formula in pin_port() / pin_bit()
};

enum { FC = 1, FZ = 2, FN = 4, FV = 8, FS = 16, FH = 32, FT = 64, FI = 128 };

enum IoReg {
    PINB = 0x23, DDRB, PORTB, PINC, DDRC, PORTC, PIND, DDRD, PORTD,
    TIFR0 = 0x35, TIFR1, TIFR2, PCIFR = 0x3B, EIFR, EIMSK, GPIOR0,
    EECR = 0x3F, EEDR, EEARL, EEARH,
    SPCR = 0x4C, SPSR, SPDR, SMCR = 0x53, MCUSR, MCUCR, SPL = 0x5D, SPH, SREG_A,
    WDTCSR = 0x60, PCICR = 0x68, EICRA, PCMSK0 = 0x6B, PCMSK1, PCMSK2,
    TIMSK0 = 0x6E, TIMSK1, TIMSK2,
    ADCL = 0x78, ADCH, ADCSRA, ADCSRB, ADMUX,
    TCCR1A = 0x80, TCCR1B, TCCR1C, TCNT1L = 0x84, TCNT1H, ICR1L, ICR1H,
    OCR1AL, OCR1AH, OCR1BL, OCR1BH,
    TWBR = 0xB8, TWSR, TWAR, TWDR, TWCR,
    UCSR0A = 0xC0, UCSR0B, UCSR0C, UBRR0L = 0xC4, UBRR0H, UDR0
};

// Arduino Mega 2560: D0..D53, then A0..A15 (D54..D69). Port index: A=0 B=1 C=2 D=3 E=4 F=5 G=6 H=7 J=8 K=9 L=10
static const int8_t PIN_MAP_2560[70][2] = {
    {4, 0}, {4, 1}, {4, 4}, {4, 5}, {6, 5}, {4, 3}, {7, 3}, {7, 4}, {7, 5}, {7, 6},          // D0..D9
    {1, 4}, {1, 5}, {1, 6}, {1, 7}, {8, 1}, {8, 0}, {7, 1}, {7, 0}, {3, 3}, {3, 2},          // D10..D19
    {3, 1}, {3, 0}, {0, 0}, {0, 1}, {0, 2}, {0, 3}, {0, 4}, {0, 5}, {0, 6}, {0, 7},          // D20..D29
    {2, 7}, {2, 6}, {2, 5}, {2, 4}, {2, 3}, {2, 2}, {2, 1}, {2, 0}, {3, 7}, {6, 2},          // D30..D39
    {6, 1}, {6, 0}, {10, 7}, {10, 6}, {10, 5}, {10, 4}, {10, 3}, {10, 2}, {10, 1}, {10, 0},  // D40..D49
    {1, 3}, {1, 2}, {1, 1}, {1, 0},                                                          // D50..D53
    {5, 0}, {5, 1}, {5, 2}, {5, 3}, {5, 4}, {5, 5}, {5, 6}, {5, 7},                          // A0..A7: PF0..7
    {9, 0}, {9, 1}, {9, 2}, {9, 3}, {9, 4}, {9, 5}, {9, 6}, {9, 7}};                         // A8..A15: PK0..7

// The ATtiny2313A runs on the ATtiny2313 model: the extra PCINT vectors of the A are not emulated
// (indexed by McuType)
static const McuConfig MCU_CONFIGS[3] = {
    {MCU_ATMEGA328P, "ATmega328P", 16384, 0x3FFF, 0x0100, 0x0900, 1024, 2048, 20, true, true, 3, 26,
     IRQ_NAMES_328P, PIN_NAME_328P, "BCD", {0x24, 0x27, 0x2A}, {0x25, 0x28, 0x2B},
     0xC0, 0xC1, 0xC2, 0xC4, 0xC5, 0x3F, 0x40, 0x41, 0x42, 0x60, 0x54, 3, 2, 14, 8, false, 0},
    {MCU_ATTINY2313, "ATtiny2313", 1024, 0x03FF, 0x0060, 0x00E0, 128, 0, 18, false, false, 2, 19,
     IRQ_NAMES_2313, PIN_NAME_2313, "BAD", {0x37, 0x3A, 0x31}, {0x38, 0x3B, 0x32},
     0x2B, 0x2A, 0x23, 0x29, 0x22, 0x3C, 0x3D, 0x3E, 0, 0x41, 0x54, 3, 2, 99, 0, false, 0},
    // Timers 3..5's channel C, USART1..3 and the TWI / SPI hardware are not emulated
    {MCU_ATMEGA2560, "ATmega2560", 131072, 0x1FFFF, 0x0200, 0x2200, 4096, 8192, 70, true, true, 6, 57,
     IRQ_NAMES_2560, PIN_NAME_2560, "ABCDEFGHJKL",
     {0x21, 0x24, 0x27, 0x2A, 0x2D, 0x30, 0x33, 0x101, 0x104, 0x107, 0x10A},
     {0x22, 0x25, 0x28, 0x2B, 0x2E, 0x31, 0x34, 0x102, 0x105, 0x108, 0x10B},
     0xC0, 0xC1, 0xC2, 0xC4, 0xC5, 0x3F, 0x40, 0x41, 0x42, 0x60, 0x54, 11, 4, 54, 16, true, PIN_MAP_2560},
};

//  The microcontroller
// ============================================================================

class Avr : public Machine {
public:
    const McuConfig *mcu;
    int flash_words;
    uint32_t pc_mask;
    uint32_t ram_end_default;          // the stack top the firmware's startup code sets (RAMEND + 1)

    // Pin <-> port mapping (port index: 0=B, 1=C, 2=D on the Nano; 0=B, 1=A, 2=D on the ATtiny2313,
    // whose pins 0..6 are PD0..PD6, 7..14 PB0..PB7, 15..17 PA0..PA2)
    int pin_port(int i) const {
        if (mcu->pin_map) return mcu->pin_map[i][0];
        if (mcu->type == MCU_ATMEGA328P) return i < 8 ? 2 : i < 14 ? 0 : 1;
        return i < 7 ? 2 : i < 15 ? 0 : 1;
    }
    int pin_bit(int i) const {
        if (mcu->pin_map) return mcu->pin_map[i][1];
        if (mcu->type == MCU_ATMEGA328P) return i < 8 ? i : i < 14 ? i - 8 : i - 14;
        return i < 7 ? i : i < 15 ? i - 7 : i - 15;
    }
    int port_pin(int p, int b) const {
        if (mcu->pin_map) {
            for (int i = 0; i < mcu->npins; i++)
                if (mcu->pin_map[i][0] == p && mcu->pin_map[i][1] == b) return i;
            return -1;
        }
        if (mcu->type == MCU_ATMEGA328P) {
            if (p == 2) return b;
            if (b >= 6) return -1;
            return p == 0 ? 8 + b : 14 + b;
        }
        if (p == 2) return b <= 6 ? b : -1;
        if (p == 0) return 7 + b;
        return b <= 2 ? 15 + b : -1;
    }
    int A_DDR(int p) const { return mcu->a_ddr[p]; }
    int A_PORT(int p) const { return mcu->a_port[p]; }

    // ---- core state ----
    std::vector<uint16_t> flash;
    std::vector<uint8_t> ram;
    std::vector<uint8_t> touched;  // per SRAM byte: written at least once since reset
    uint16_t min_sp = 0xFFFF;      // lowest stack pointer seen since reset (stack peak)
    uint8_t eeprom[4096];
    uint32_t pc = 0;
    bool sleeping = false, irq_inhibit = false;

    // Watches: a write to an SRAM byte marked in wmark calls on_watch(watch_ctx, address) after it is stored.
    std::vector<uint8_t> wmark;
    uint64_t irq_count[57] = {0};
    int last_irq = 0;

    // ---- pins ----
    uint8_t lv[MAX_PORTS] = {0};       // level on the wire per port
    uint8_t ovr_mask[MAX_PORTS] = {0}; // peripheral-driven bits
    uint8_t ovr_val[MAX_PORTS] = {0};

    // ---- timers ----
    enum { K_NORMAL, K_CTC, K_FAST, K_PC };
    struct Timer {
        const char *name;
        bool wide;
        uint16_t tccra, tccrb, tcnt, ocra, ocrb, timsk, tifr;
        int pa, ba, pb, bb; // OC pins
        const uint16_t *div;
        uint32_t pre;
        int dir;
        uint8_t oc;
        uint8_t flag_a, flag_b, flag_ovf;
        uint16_t icr;
    };
    Timer tm[6];
    uint8_t t16temp = 0;

    // ---- usart ----
    struct {
        uint8_t txbuf = 0, cur = 0, rxd = 0;
        bool txfull = false, shifting = false;
        uint16_t sh = 0;
        int bits = 0;
        int32_t cnt = 0;
        uint64_t rxnext = 0, txn = 0, rxn = 0;
    } us;

    // ---- misc peripherals ----
    int32_t adc_cnt = 0;
    bool adc_first = true;
    uint64_t ee_mpe_until = 0;
    int32_t ee_busy = 0;
    uint32_t ee_writes = 0;
    uint64_t wdt_cnt = 0;

    Avr(Board bd, const Options &o) : Machine(BOARDS[bd], o) {
        mcu = &MCU_CONFIGS[bd == BOARD_TINY2313 ? MCU_ATTINY2313 : bd == BOARD_MEGA ? MCU_ATMEGA2560 : MCU_ATMEGA328P];
        flash_words = (int)(flash_size / 2);
        pc_mask = (uint32_t)flash_words - 1;
        ram_end_default = (uint32_t)mcu->ram_end;
        init_logs();
        static const uint16_t div01[8] = {0, 1, 8, 64, 256, 1024, 0, 0};
        static const uint16_t div2[8] = {0, 1, 8, 32, 64, 128, 256, 1024};
        if (mcu->type == MCU_ATMEGA328P) {
            Timer t0 = {"T0", false, 0x44, 0x45, 0x46, 0x47, 0x48, TIMSK0, TIFR0, 2, 6, 2, 5, div01, 0, 1, 0, 2, 4, 1, 0};
            Timer t1 = {"T1", true, 0x80, 0x81, 0x84, 0x88, 0x8A, TIMSK1, TIFR1, 0, 1, 0, 2, div01, 0, 1, 0, 2, 4, 1, 0x86};
            Timer t2 = {"T2", false, 0xB0, 0xB1, 0xB2, 0xB3, 0xB4, TIMSK2, TIFR2, 0, 3, 2, 3, div2, 0, 1, 0, 2, 4, 1, 0};
            tm[0] = t0; tm[1] = t1; tm[2] = t2;
        } else if (mcu->type == MCU_ATMEGA2560) {
            // OC pins (port, bit): OC0A PB7 OC0B PG5, OC1A PB5 OC1B PB6, OC2A PB4 OC2B PH6,
            // OC3A PE3 OC3B PE4, OC4A PH3 OC4B PH4, OC5A PL3 OC5B PL4
            Timer t0 = {"T0", false, 0x44, 0x45, 0x46, 0x47, 0x48, TIMSK0, TIFR0, 1, 7, 6, 5, div01, 0, 1, 0, 2, 4, 1, 0};
            Timer t1 = {"T1", true, 0x80, 0x81, 0x84, 0x88, 0x8A, TIMSK1, TIFR1, 1, 5, 1, 6, div01, 0, 1, 0, 2, 4, 1, 0x86};
            Timer t2 = {"T2", false, 0xB0, 0xB1, 0xB2, 0xB3, 0xB4, TIMSK2, TIFR2, 1, 4, 7, 6, div2, 0, 1, 0, 2, 4, 1, 0};
            Timer t3 = {"T3", true, 0x90, 0x91, 0x94, 0x98, 0x9A, 0x71, 0x38, 4, 3, 4, 4, div01, 0, 1, 0, 2, 4, 1, 0x96};
            Timer t4 = {"T4", true, 0xA0, 0xA1, 0xA4, 0xA8, 0xAA, 0x72, 0x39, 7, 3, 7, 4, div01, 0, 1, 0, 2, 4, 1, 0xA6};
            Timer t5 = {"T5", true, 0x120, 0x121, 0x124, 0x128, 0x12A, 0x73, 0x3A, 10, 3, 10, 4, div01, 0, 1, 0, 2, 4, 1, 0x126};
            tm[0] = t0; tm[1] = t1; tm[2] = t2; tm[3] = t3; tm[4] = t4; tm[5] = t5;
        } else {
            Timer t0 = {"T0", false, 0x50, 0x53, 0x52, 0x56, 0x5C, 0x59, 0x58, 0, 2, 2, 5, div01, 0, 1, 0, 1, 4, 2, 0};
            Timer t1 = {"T1", true, 0x4F, 0x4E, 0x4C, 0x4A, 0x48, 0x59, 0x58, 0, 3, 0, 4, div01, 0, 1, 0, 0x40, 0x20, 0x80, 0x44};
            tm[0] = t0; tm[1] = t1;
        }
        flash.assign(flash_words, 0xFFFF);
        ram.assign(ram_end, 0);
        touched.assign(ram_end, 0);
        wmark.assign(ram_end, 0);
        memset(eeprom, 0xFF, sizeof eeprom);
        reset(0x01, true);
    }

    // ------------------------------------------------------------------ reset
    void reset(uint8_t mcusr, bool hard) {
        std::fill(ram.begin(), ram.end(), 0);
        std::fill(touched.begin(), touched.end(), 0);
        ram[SPL] = (ram_end - 1) & 0xFF; if (mcu->has_sph) ram[SPH] = (ram_end - 1) >> 8;
        min_sp = ram_end - 1;
        ram[mcu->ucsra] = 0x20; ram[mcu->ucsrc] = 0x06;
        if (mcu->type != MCU_ATTINY2313) ram[TWSR] = 0xF8;
        ram[mcu->mcusr] = mcusr;
        pc = 0; sleeping = irq_inhibit = false;
        if (hard) last_user_pc = -1;
        for (int i = 0; i < mcu->num_timers; i++) { tm[i].pre = 0; tm[i].dir = 1; tm[i].oc = 0; }
        us = decltype(us)();
        rxq.clear();
        adc_cnt = 0; adc_first = true; ee_busy = 0; wdt_cnt = 0;
        memset(ovr_val, 0, 3);
        ovr_val[2] |= 2; // TX idles high
        if (hard) {
            cycles = instrs = 0;
            memset(pcount, 0, sizeof pcount);
            memset(irq_count, 0, sizeof irq_count);
            last_irq = 0;
            memset(lv, 0, 3);
        }
        update_overrides();
        pins_changed();
    }

    // ---------------------------------------------------------- firmware
    void set_flash(const std::vector<uint8_t> &img) override {
        for (int i = 0; i < flash_words; i++) flash[i] = (uint16_t)(img[2 * i] | (img[2 * i + 1] << 8));
    }

    // ================================================================== pins
    uint8_t port_level(int p) const {
        uint8_t ddr = ram[A_DDR(p)], port = ram[A_PORT(p)];
        uint8_t outm = ddr, outv = (port & ~ovr_mask[p]) | (ovr_val[p] & ovr_mask[p]);
        if (p == mcu->uart_port && (ram[mcu->ucsrb] & 0x08)) outm |= 2;
        uint8_t em = 0, ev = 0;
        for (int b = 0; b < 8; b++) {
            int i = port_pin(p, b);
            if (i >= 0 && ext[i] >= 0) { em |= 1 << b; if (ext[i]) ev |= 1 << b; }
        }
        uint8_t pu = (ram[MCUCR] & (mcu->type == MCU_ATTINY2313 ? 0x80 : 0x10)) ? 0 : port; // PUD
        uint8_t inv = (ev & em) | (pu & ~em);
        if (p == mcu->uart_port && (ram[mcu->ucsrb] & 0x10) && !(em & 1)) inv |= 1; // RX idles high
        return (outv & outm) | (inv & ~outm);
    }

    void pins_changed() override {
        static const uint8_t msk[3] = {PCMSK0, PCMSK1, PCMSK2};
        bool tiny = mcu->type == MCU_ATTINY2313; // PCMSK 0x40 (port B), GIMSK 0x5B, EIFR 0x5A; ISC bits in MCUCR
        bool mega = mcu->type == MCU_ATMEGA2560;
        for (int p = 0; p < mcu->nports; p++) {
            uint8_t n = port_level(p), ch = n ^ lv[p];
            if (!ch) continue;
            lv[p] = n;
            for (int b = 0; b < 8; b++)
                if (ch & (1 << b)) { int i = port_pin(p, b); if (i >= 0) plog_push(i, (n >> b) & 1, cycles); }
            if (mega) { mega_pin_irqs(p, n, ch); continue; }
            if (tiny) { if (p == 0 && (ch & ram[0x40]) && (ram[0x5B] & 0x20)) ram[0x5A] |= 0x20; }
            else if ((ch & ram[msk[p]]) && (ram[PCICR] & (1 << p))) ram[PCIFR] |= 1 << p;
            if (p == 2)
                for (int k = 0; k < 2; k++) {
                    uint8_t bit = 4 << k;
                    if (!(ch & bit)) continue;
                    int isc = (ram[tiny ? MCUCR : EICRA] >> (2 * k)) & 3;
                    bool rising = n & bit;
                    if (isc == 1 || (isc == 2 && !rising) || (isc == 3 && rising)) ram[tiny ? 0x5A : EIFR] |= tiny ? 0x40 << k : 1 << k;
                }
        }
    }

    // ATmega2560: PCINT0 = port B, PCINT1 = PE0 + PJ0..6, PCINT2 = port K; INT0..3 on PD0..3 (EICRA),
    // INT4..7 on PE4..7 (EICRB)
    void mega_pin_irqs(int p, uint8_t n, uint8_t ch) {
        uint8_t pc = 0;
        if (p == 1) pc = ch & ram[PCMSK0] ? 1 : 0;
        else if (p == 4) pc = (ch & 1) && (ram[PCMSK1] & 1) ? 2 : 0;
        else if (p == 8) pc = ((ch << 1) & ram[PCMSK1] & 0xFE) ? 2 : 0;
        else if (p == 9) pc = ch & ram[PCMSK2] ? 4 : 0;
        if (pc && (ram[PCICR] & pc)) ram[PCIFR] |= pc;
        if (p != 3 && p != 4) return;
        for (int k = 0; k < 4; k++) {
            int bit = p == 3 ? k : k + 4, irq = p == 3 ? k : k + 4;
            if (!(ch & (1 << bit))) continue;
            int isc = (ram[p == 3 ? EICRA : 0x6A] >> (2 * k)) & 3;
            bool rising = n & (1 << bit);
            if (isc == 1 || (isc == 2 && !rising) || (isc == 3 && rising)) ram[EIFR] |= 1 << irq;
        }
    }

    // ================================================================ timers
    void timer_mode(const Timer &t, int &kind, uint16_t &top, bool &toc) const {
        uint8_t a = ram[t.tccra], b = ram[t.tccrb];
        toc = false;
        if (!t.wide) {
            uint16_t ocra = ram[t.ocra];
            switch ((a & 3) | ((b >> 1) & 4)) {
            case 1: kind = K_PC; top = 0xFF; break;
            case 2: kind = K_CTC; top = ocra; toc = true; break;
            case 3: kind = K_FAST; top = 0xFF; break;
            case 5: kind = K_PC; top = ocra; toc = true; break;
            case 7: kind = K_FAST; top = ocra; toc = true; break;
            default: kind = K_NORMAL; top = 0xFF;
            }
        } else {
            static const uint8_t kinds[16] = {K_NORMAL, K_PC, K_PC, K_PC, K_CTC, K_FAST, K_FAST, K_FAST,
                                              K_PC, K_PC, K_PC, K_PC, K_CTC, K_NORMAL, K_FAST, K_FAST};
            int w = (a & 3) | ((b >> 1) & 0xC);
            uint16_t ocra = r16(t.ocra), icr = t.icr ? r16(t.icr) : 0;
            const uint16_t tops[16] = {0xFFFF, 0xFF, 0x1FF, 0x3FF, ocra, 0xFF, 0x1FF, 0x3FF,
                                       icr, ocra, icr, ocra, icr, 0xFFFF, icr, ocra};
            kind = kinds[w];
            top = tops[w];
            toc = (w == 4 || w == 9 || w == 11 || w == 15);
        }
    }

    uint16_t r16(int a) const { return ram[a] | (ram[a + 1] << 8); }
    void w16(int a, uint16_t v) { ram[a] = v & 0xFF; ram[a + 1] = v >> 8; }

    void oc_set(Timer &t, int ch, int lvl) { // lvl: 0, 1, 2=toggle
        uint8_t bit = ch ? 2 : 1, old = t.oc;
        if (lvl == 2) t.oc ^= bit; else if (lvl) t.oc |= bit; else t.oc &= ~bit;
        if (t.oc == old) return;
        int p = ch ? t.pb : t.pa, b = ch ? t.bb : t.ba;
        if (t.oc & bit) ovr_val[p] |= 1 << b; else ovr_val[p] &= ~(1 << b);
        if (ovr_mask[p] & (1 << b)) pins_changed();
    }

    void compare_match(Timer &t, int ch, int kind, bool up, bool toc) {
        ram[t.tifr] |= ch ? t.flag_b : t.flag_a;
        int com = (ram[t.tccra] >> (ch ? 4 : 6)) & 3;
        if (!com) return;
        if (kind <= K_CTC) oc_set(t, ch, com == 1 ? 2 : com == 2 ? 0 : 1);
        else if (com == 1) { if (ch == 0 && toc) oc_set(t, 0, 2); }
        else if (kind == K_FAST) oc_set(t, ch, com == 3);
        else oc_set(t, ch, com == 2 ? !up : up);
    }

    void timer_count(Timer &t, int kind, uint16_t top, bool toc) {
        uint16_t max = t.wide ? 0xFFFF : 0xFF;
        uint16_t cnt = t.wide ? r16(t.tcnt) : ram[t.tcnt];
        // compare match: TCNT == OCR during this timer clock, output updates on its edge
        bool up = kind != K_PC || t.dir >= 0;
        uint16_t oa = t.wide ? r16(t.ocra) : ram[t.ocra], ob = t.wide ? r16(t.ocrb) : ram[t.ocrb];
        if (cnt == oa) compare_match(t, 0, kind, up, toc);
        if (cnt == ob) compare_match(t, 1, kind, up, toc);
        if (kind == K_PC) {
            if (top == 0) cnt = 0;
            else if (t.dir >= 0) { cnt++; if (cnt >= top) { cnt = top; t.dir = -1; } }
            else { cnt--; if (cnt == 0) { t.dir = 1; ram[t.tifr] |= t.flag_ovf; } }
        } else if (cnt == top) {
            cnt = 0;
            if (kind != K_CTC || top == max) ram[t.tifr] |= t.flag_ovf;
            if (kind == K_FAST)
                for (int ch = 0; ch < 2; ch++) {
                    int com = (ram[t.tccra] >> (ch ? 4 : 6)) & 3;
                    if (com == 2) oc_set(t, ch, 1); else if (com == 3) oc_set(t, ch, 0);
                }
        } else if (cnt == max) { cnt = 0; ram[t.tifr] |= t.flag_ovf; }
        else cnt++;
        if (t.wide) w16(t.tcnt, cnt); else ram[t.tcnt] = (uint8_t)cnt;
    }

    void timer_run(Timer &t, int c) {
        int cs = ram[t.tccrb] & 7;
        if (!cs || !t.div[cs]) return;
        uint16_t dv = t.div[cs];
        t.pre += c;
        if (t.pre < dv) return;
        int kind; uint16_t top; bool toc;
        timer_mode(t, kind, top, toc);
        while (t.pre >= dv) { t.pre -= dv; timer_count(t, kind, top, toc); }
    }

    bool oc_connected(const Timer &t, int ch) const {
        int kind; uint16_t top; bool toc;
        timer_mode(t, kind, top, toc);
        int com = (ram[t.tccra] >> (ch ? 4 : 6)) & 3;
        return com && (kind <= K_CTC || com >= 2 || (ch == 0 && toc));
    }

    void update_overrides() {
        uint8_t m[MAX_PORTS] = {0};
        for (int i = 0; i < mcu->num_timers; i++)
            for (int ch = 0; ch < 2; ch++)
                if (oc_connected(tm[i], ch)) m[ch ? tm[i].pb : tm[i].pa] |= 1 << (ch ? tm[i].bb : tm[i].ba);
        if (ram[mcu->ucsrb] & 0x08) m[mcu->uart_port] |= 2;
        memcpy(ovr_mask, m, sizeof m);
    }

    // ================================================================= usart
    int32_t uart_bitcyc() const {
        int ubrr = ((ram[mcu->ubrrh] & 0xF) << 8) | ram[mcu->ubrrl];
        return (ram[mcu->ucsra] & 2 ? 8 : 16) * (ubrr + 1);
    }
    double baud() const { return f_cpu / uart_bitcyc(); }
    void tx_line(int l) {
        int u = mcu->uart_port;
        uint8_t o = ovr_val[u];
        if (l) ovr_val[u] |= 2; else ovr_val[u] &= ~2;
        if (o != ovr_val[u]) pins_changed();
    }
    void uart_start(uint8_t v) {
        us.cur = v; us.sh = (uint16_t)(v << 1) | 0x200; us.bits = 10;
        us.cnt = uart_bitcyc(); us.shifting = true; tx_line(0);
    }
    void uart_write(uint8_t v) {
        if (!(ram[mcu->ucsrb] & 0x08)) return;
        if (!us.shifting) uart_start(v);
        else if (!us.txfull) { us.txbuf = v; us.txfull = true; ram[mcu->ucsra] &= ~0x20; }
    }
    void uart_tick(int c) {
        if (us.shifting) {
            us.cnt -= c;
            while (us.shifting && us.cnt <= 0) {
                us.sh >>= 1;
                if (--us.bits == 0) {
                    txout.push_back((char)us.cur);
                    us.txn++;
                    if (us.txfull) {
                        int32_t rem = us.cnt;
                        us.txfull = false; ram[mcu->ucsra] |= 0x20;
                        uart_start(us.txbuf);
                        us.cnt += rem;
                    } else { us.shifting = false; ram[mcu->ucsra] |= 0x40; tx_line(1); }
                } else { tx_line(us.sh & 1); us.cnt += uart_bitcyc(); }
            }
        }
        if (!rxq.empty() && (ram[mcu->ucsrb] & 0x10) && !(ram[mcu->ucsra] & 0x80) && cycles >= us.rxnext) {
            us.rxd = rxq.front(); rxq.pop_front();
            ram[mcu->ucsra] |= 0x80;
            us.rxnext = cycles + 10 * uart_bitcyc();
            us.rxn++;
        }
    }

    // =================================================================== adc
    // the selected single-ended input (0..nadc-1), 0x80 = temperature sensor, 0x81 = 1.1 V bandgap, else -1
    int adc_channel() const {
        int mux = ram[ADMUX] & 0x1F;
        if (mcu->type == MCU_ATMEGA2560) {
            if (mux == 0x1E) return 0x81;
            return mux < 8 ? mux + ((ram[ADCSRB] & 0x08) ? 8 : 0) : -1; // MUX5 selects ADC8..15
        }
        mux &= 0xF;
        return mux < 8 ? mux : mux == 8 ? 0x80 : mux == 14 ? 0x81 : -1;
    }
    void adc_start() {
        static const int d[8] = {2, 2, 4, 8, 16, 32, 64, 128};
        adc_cnt = d[ram[ADCSRA] & 7] * (adc_first ? 25 : 13);
        adc_first = false;
    }
    void adc_write(uint8_t v) {
        uint8_t o = ram[ADCSRA], n = (v & ~0x10) | (o & 0x10);
        if (v & 0x10) n &= ~0x10;
        if (!(n & 0x80)) { n &= ~0x40; adc_cnt = 0; }
        if (o & 0x40) n |= 0x40; // can't abort a running conversion
        ram[ADCSRA] = n;
        if ((n & 0xC0) == 0xC0 && !(o & 0x40)) adc_start();
    }
    void adc_tick(int c) {
        adc_cnt -= c;
        if (adc_cnt > 0) return;
        int mux = adc_channel();
        double vin = mux < mcu->nadc ? adcv[mux] * 5.0 / 1023 : mux == 0x80 ? 0.314 : mux == 0x81 ? 1.1 : 0;
        double vref = (ram[ADMUX] >> 6) == 3 ? 1.1 : 5.0;
        int r = (int)lround(vin / vref * 1023);
        if (r > 1023) r = 1023;
        if (ram[ADMUX] & 0x20) r <<= 6;
        ram[ADCL] = r & 0xFF; ram[ADCH] = r >> 8;
        ram[ADCSRA] |= 0x10;
        if ((ram[ADCSRA] & 0x20) && (ram[ADCSRB] & 7) == 0) adc_start();
        else { ram[ADCSRA] &= ~0x40; adc_cnt = 0; }
    }

    // ================================================================ eeprom
    void ee_write(uint8_t v) {
        uint8_t o = ram[mcu->eecr], n = (o & 0x02) | (v & 0x38);
        uint16_t a = (ram[mcu->eearl] | (mcu->eearh ? ram[mcu->eearh] << 8 : 0)) & (mcu->ee_size - 1);
        if (v & 0x04) { n |= 0x04; ee_mpe_until = cycles + 4; }
        if ((v & 0x02) && (o & 0x04) && !(o & 0x02) && cycles <= ee_mpe_until) {
            int mode = (n >> 4) & 3;
            eeprom[a] = mode == 0 ? ram[mcu->eedr] : mode == 1 ? 0xFF : (eeprom[a] & ram[mcu->eedr]);
            n = (n | 0x02) & ~0x04;
            ee_busy = (int32_t)(f_cpu * 0.0034); // 3.4 ms
            ee_writes++;
        }
        if (v & 0x01) ram[mcu->eedr] = eeprom[a];
        ram[mcu->eecr] = n;
    }

    // =================================================================== twi
    // A bus with no devices: every address gets NACK.
    void twi_write(uint8_t v) {
        if (!(v & 0x04)) { ram[TWCR] = v & 0x7F; return; }
        if (!(v & 0x80)) { ram[TWCR] = (ram[TWCR] & 0x80) | (v & 0x7F); return; }
        uint8_t pres = ram[TWSR] & 3, s;
        if (v & 0x20) s = 0x08;                                   // START
        else if (v & 0x10) { ram[TWCR] = v & ~0x90; ram[TWSR] = 0xF8 | pres; return; } // STOP
        else { s = ram[TWSR] & 0xF8; s = (s == 0x08 || s == 0x10) ? ((ram[TWDR] & 1) ? 0x48 : 0x20) : 0x30; }
        ram[TWSR] = s | pres;
        ram[TWCR] = v | 0x80;
    }

    // ============================================================ io access
    bool w1c(uint16_t a) const {
        if (mcu->type == MCU_ATMEGA2560 && ((a >= 0x38 && a <= 0x3A) || a == 0x20 || a == 0x2C || a == 0x2F || a == 0x32 ||
                                           a == 0x100 || a == 0x103 || a == 0x106 || a == 0x109)) return true;
        if (mcu->type == MCU_ATTINY2313) return a == 0x36 || a == 0x39 || a == 0x30 || a == 0x58 || a == 0x5A;
        return a == PINB || a == PINC || a == PIND || a == TIFR0 || a == TIFR1 || a == TIFR2 || a == PCIFR || a == EIFR;
    }

    uint8_t io_read(uint16_t a) {
        if (mcu->type == MCU_ATTINY2313) return io_read_2313(a);
        if (mcu->type == MCU_ATMEGA2560) {
            for (int p = 0; p < mcu->nports; p++) if (a == mcu->a_ddr[p] - 1) return lv[p]; // PINx
            for (int i = 3; i < 6; i++) {
                const Timer &t = tm[i];
                if (a == t.tcnt || a == t.icr) { t16temp = ram[a + 1]; return ram[a]; }
                if (a == t.tcnt + 1 || a == t.icr + 1) return t16temp;
            }
        }
        switch (a) {
        case PINB: return lv[0];
        case PINC: return lv[1];
        case PIND: return lv[2];
        case TCNT1L: case ICR1L: t16temp = ram[a + 1]; return ram[a];
        case TCNT1H: case ICR1H: return t16temp;
        case UDR0: ram[UCSR0A] &= ~0x80; return us.rxd;
        case SPDR: ram[SPSR] &= ~0x80; return 0xFF;
        default: return ram[a];
        }
    }

    void io_write(uint16_t a, uint8_t v) {
        if (mcu->type == MCU_ATTINY2313) { io_write_2313(a, v); return; }
        if (mcu->type == MCU_ATMEGA2560 && io_write_2560(a, v)) return;
        switch (a) {
        case PINB: case PINC: case PIND: ram[a + 2] ^= v; pins_changed(); return;
        case DDRB: case PORTB: case DDRC: case PORTC: case DDRD: case PORTD: case MCUCR:
            ram[a] = v; pins_changed(); return;
        case TIFR0: case TIFR1: case TIFR2: case PCIFR: case EIFR: ram[a] &= ~v; return;
        case 0x44: case 0x45: case 0x80: case 0x81: case 0xB0: case 0xB1:
            ram[a] = (a == 0x45 || a == 0xB1) ? (v & 0x0F) : v;
            update_overrides(); pins_changed(); return;
        case TCNT1H: case ICR1H: case OCR1AH: case OCR1BH: t16temp = v; return;
        case TCNT1L: case ICR1L: case OCR1AL: case OCR1BL: ram[a] = v; ram[a + 1] = t16temp; return;
        case UDR0: uart_write(v); return;
        case UCSR0A: { uint8_t o = (ram[a] & 0xFC) | (v & 3); if (v & 0x40) o &= ~0x40; ram[a] = o; return; }
        case UCSR0B: ram[a] = (v & ~0x02) | (ram[a] & 0x02); update_overrides(); pins_changed(); return;
        case ADCSRA: adc_write(v); return;
        case ADCL: case ADCH: return;
        case EECR: ee_write(v); return;
        case WDTCSR: {
            uint8_t n = (v & 0x7F) | (ram[a] & 0x80);
            if (v & 0x80) n &= ~0x80;
            ram[a] = n; wdt_cnt = 0; return;
        }
        case SPDR: ram[a] = v; ram[SPSR] |= 0x80; return;
        case SPL: case SPH: ram[a] = v; sp_written(); return;
        case SPSR: ram[a] = (ram[a] & 0xFE) | (v & 1); return;
        case TWCR: twi_write(v); return;
        default: ram[a] = v;
        }
    }

    // ATmega2560: the registers it does not share with the 328P (ports, Timers 3..5, EICRB); true when handled
    bool io_write_2560(uint16_t a, uint8_t v) {
        for (int p = 0; p < mcu->nports; p++) {
            if (a == mcu->a_ddr[p] - 1) { ram[a + 2] ^= v; pins_changed(); return true; } // PINx toggles PORTx
            if (a == mcu->a_ddr[p] || a == mcu->a_port[p]) { ram[a] = v; pins_changed(); return true; }
        }
        if (a >= 0x38 && a <= 0x3A) { ram[a] &= ~v; return true; } // TIFR3..5
        if (a == 0x5B || a == 0x5C) { ram[a] = v & (a == 0x5C ? 0x01 : 0x03); return true; } // RAMPZ, EIND
        for (int i = 3; i < 6; i++) {
            const Timer &t = tm[i];
            if (a == t.tccra || a == t.tccrb) { ram[a] = a == t.tccrb ? (v & 0x1F) : v; update_overrides(); pins_changed(); return true; }
            if (a == t.tcnt + 1 || a == t.icr + 1 || a == t.ocra + 1 || a == t.ocrb + 1) { t16temp = v; return true; }
            if (a == t.tcnt || a == t.icr || a == t.ocra || a == t.ocrb) { ram[a] = v; ram[a + 1] = t16temp; return true; }
        }
        return false;
    }

    // ATtiny2313: PINB 0x36, PINA 0x39, PIND 0x30 (DDR, PORT follow), TIFR 0x58, EIFR 0x5A, UDR 0x2C
    uint8_t io_read_2313(uint16_t a) {
        switch (a) {
        case 0x36: return lv[0];
        case 0x39: return lv[1];
        case 0x30: return lv[2];
        case 0x4C: case 0x44: t16temp = ram[a + 1]; return ram[a]; // TCNT1L, ICR1L
        case 0x4D: case 0x45: return t16temp;                      // TCNT1H, ICR1H
        case 0x2C: ram[0x2B] &= ~0x80; return us.rxd;              // UDR
        default: return ram[a];
        }
    }

    void io_write_2313(uint16_t a, uint8_t v) {
        switch (a) {
        case 0x36: case 0x39: case 0x30: ram[a + 2] ^= v; pins_changed(); return; // PINx toggles PORTx
        case 0x37: case 0x38: case 0x3A: case 0x3B: case 0x31: case 0x32: case MCUCR:
            ram[a] = v; pins_changed(); return;
        case 0x58: case 0x5A: ram[a] &= ~v; return;
        case 0x50: case 0x53: case 0x4F: case 0x4E: // TCCR0A, TCCR0B, TCCR1A, TCCR1B
            ram[a] = a == 0x53 ? (v & 0x0F) : v;
            update_overrides(); pins_changed(); return;
        case 0x4D: case 0x45: case 0x4B: case 0x49: t16temp = v; return;                       // TCNT1H, ICR1H, OCR1AH, OCR1BH
        case 0x4C: case 0x44: case 0x4A: case 0x48: ram[a] = v; ram[a + 1] = t16temp; return; // their low bytes
        case 0x2C: uart_write(v); return;
        case 0x2B: { uint8_t o = (ram[a] & 0xFC) | (v & 3); if (v & 0x40) o &= ~0x40; ram[a] = o; return; }
        case 0x2A: ram[a] = (v & ~0x02) | (ram[a] & 0x02); update_overrides(); pins_changed(); return;
        case 0x3C: ee_write(v); return;
        case 0x41: {
            uint8_t n = (v & 0x7F) | (ram[a] & 0x80);
            if (v & 0x80) n &= ~0x80;
            ram[a] = n; wdt_cnt = 0; return;
        }
        case SPL: ram[a] = v; sp_written(); return;
        default: ram[a] = v;
        }
    }

    inline uint8_t rd(uint16_t a) {
        if (a < 0x20 || (a >= ram_start && a < ram_end)) return ram[a];
        if (a < ram_start) return io_read(a);
        return 0;
    }
    inline void wr(uint16_t a, uint8_t v) {
        if (a < 0x20) ram[a] = v;
        else if (a >= ram_start && a < ram_end) {
            ram[a] = v;
            touched[a] = 1;
            if (wmark[a] && on_watch) on_watch(watch_ctx, a);
        } else if (a < ram_start) io_write(a, v);
    }

    // ============================================================ cpu helpers
    uint8_t &SREG() { return ram[SREG_A]; }
    uint16_t sp() const { return mcu->has_sph ? (ram[SPL] | (ram[SPH] << 8)) : ram[SPL]; }
    void set_sp(uint16_t s) { ram[SPL] = s & 0xFF; if (mcu->has_sph) ram[SPH] = s >> 8; if (s < min_sp) min_sp = s; }
    // after a write to SPL/SPH: firmware built for the 328P sets SP to 0x08FF at startup; with --ram,
    // that becomes the real top so the stack and malloc() can use the extra RAM
    void sp_written() {
        uint16_t s = sp();
        if (ram_end > ram_end_default && s == ram_end_default - 1) { s = ram_end - 1; ram[SPL] = s & 0xFF; ram[SPH] = s >> 8; }
        if (s < min_sp && s >= ram_start) min_sp = s;
    }
    void push8(uint8_t v) { uint16_t s = sp(); wr(s, v); set_sp(s - 1); }
    uint8_t pop8() { uint16_t s = sp() + 1; set_sp(s); return rd(s); }
    void push16(uint16_t v) { push8(v & 0xFF); push8(v >> 8); }
    uint16_t pop16() { uint8_t h = pop8(), l = pop8(); return l | (h << 8); }
    // return addresses: 3 bytes on 22-bit-PC parts (the Mega 2560)
    void push_pc(uint32_t v) { push8(v & 0xFF); push8((v >> 8) & 0xFF); if (mcu->pc22) push8((v >> 16) & 0xFF); }
    uint32_t pop_pc() {
        uint32_t h = mcu->pc22 ? pop8() : 0;
        uint8_t m = pop8(), l = pop8();
        return l | (m << 8) | (h << 16);
    }
    // ELPM: RAMPZ:Z on the Mega
    uint32_t zx() const { return reg16(30) | (mcu->pc22 ? (uint32_t)ram[0x5B] << 16 : 0); }
    void set_zx(uint32_t z) { set_reg16(30, z & 0xFFFF); if (mcu->pc22) ram[0x5B] = (z >> 16) & 0xFF; }
    uint16_t reg16(int n) const { return ram[n] | (ram[n + 1] << 8); }
    void set_reg16(int n, uint16_t v) { ram[n] = v & 0xFF; ram[n + 1] = v >> 8; }
    uint8_t lpm(uint32_t z) const { return (flash[(z >> 1) & pc_mask] >> ((z & 1) * 8)) & 0xFF; }
    static bool is32(uint16_t op) { return (op & 0xFC0F) == 0x9000 || (op & 0xFE0C) == 0x940C; }

    static uint8_t nzs(uint8_t s, uint8_t r) {
        s &= ~(FN | FZ | FS);
        if (r & 0x80) s |= FN;
        if (!r) s |= FZ;
        if (((s >> 2) ^ (s >> 3)) & 1) s |= FS;
        return s;
    }
    uint8_t do_add(uint8_t d, uint8_t r, int c) {
        uint8_t R = d + r + c;
        uint8_t cr = (d & r) | (r & ~R) | (~R & d);
        uint8_t s = SREG() & (FI | FT);
        if (cr & 0x80) s |= FC;
        if (cr & 0x08) s |= FH;
        if (((d & r & ~R) | (~d & ~r & R)) & 0x80) s |= FV;
        SREG() = nzs(s, R);
        return R;
    }
    uint8_t do_sub(uint8_t d, uint8_t r, int c, bool keepz) {
        uint8_t R = d - r - c;
        uint8_t br = (~d & r) | (r & R) | (R & ~d);
        uint8_t z = SREG() & FZ;
        uint8_t s = SREG() & (FI | FT);
        if (br & 0x80) s |= FC;
        if (br & 0x08) s |= FH;
        if (((d & ~r & ~R) | (~d & r & R)) & 0x80) s |= FV;
        s = nzs(s, R);
        if (keepz && !z) s &= ~FZ;
        SREG() = s;
        return R;
    }
    void logic(uint8_t r) { SREG() = nzs(SREG() & ~FV, r); }
    void set_mul(uint16_t r, int c) {
        ram[0] = r & 0xFF; ram[1] = r >> 8;
        uint8_t s = SREG() & ~(FC | FZ);
        if (c) s |= FC;
        if (!r) s |= FZ;
        SREG() = s;
    }

    // =========================================================== instruction
    int step_cpu() {
        uint16_t op = flash[pc & pc_mask];
        uint32_t npc = pc + 1;
        int cyc = 1;
        int d = (op >> 4) & 0x1F, r = (op & 0xF) | ((op >> 5) & 0x10);
        int dh = 16 + ((op >> 4) & 0xF);
        uint8_t K = ((op >> 4) & 0xF0) | (op & 0xF);
        instrs++;
#define SKIP() do { int w_ = is32(flash[npc & pc_mask]) ? 2 : 1; npc += w_; cyc += w_; } while (0)
        switch (op >> 12) {
        case 0x0:
            switch ((op >> 10) & 3) {
            case 0:
                switch ((op >> 8) & 3) {
                case 0: break; // NOP
                case 1: { int a = ((op >> 4) & 0xF) * 2, b = (op & 0xF) * 2; ram[a] = ram[b]; ram[a + 1] = ram[b + 1]; break; }
                case 2: { int32_t p = (int8_t)ram[dh] * (int8_t)ram[16 + (op & 0xF)]; set_mul((uint16_t)p, (p >> 15) & 1); cyc = 2; break; }
                case 3: {
                    int a = 16 + ((op >> 4) & 7), b = 16 + (op & 7);
                    int32_t p;
                    switch (((op >> 6) & 2) | ((op >> 3) & 1)) {
                    case 0: p = (int8_t)ram[a] * (int32_t)ram[b]; set_mul((uint16_t)p, (p >> 15) & 1); break; // MULSU
                    case 1: p = ram[a] * ram[b]; set_mul((uint16_t)(p << 1), (p >> 15) & 1); break;              // FMUL
                    case 2: p = (int8_t)ram[a] * (int8_t)ram[b]; set_mul((uint16_t)(p << 1), (p >> 15) & 1); break; // FMULS
                    default: p = (int8_t)ram[a] * (int32_t)ram[b]; set_mul((uint16_t)(p << 1), (p >> 15) & 1); break; // FMULSU
                    }
                    cyc = 2;
                    break;
                }
                }
                break;
            case 1: do_sub(ram[d], ram[r], SREG() & FC, true); break;            // CPC
            case 2: ram[d] = do_sub(ram[d], ram[r], SREG() & FC, true); break;   // SBC
            case 3: ram[d] = do_add(ram[d], ram[r], 0); break;                   // ADD
            }
            break;
        case 0x1:
            switch ((op >> 10) & 3) {
            case 0: if (ram[d] == ram[r]) SKIP(); break;                        // CPSE
            case 1: do_sub(ram[d], ram[r], 0, false); break;                    // CP
            case 2: ram[d] = do_sub(ram[d], ram[r], 0, false); break;           // SUB
            case 3: ram[d] = do_add(ram[d], ram[r], SREG() & FC); break;        // ADC
            }
            break;
        case 0x2:
            switch ((op >> 10) & 3) {
            case 0: ram[d] &= ram[r]; logic(ram[d]); break;
            case 1: ram[d] ^= ram[r]; logic(ram[d]); break;
            case 2: ram[d] |= ram[r]; logic(ram[d]); break;
            case 3: ram[d] = ram[r]; break;
            }
            break;
        case 0x3: do_sub(ram[dh], K, 0, false); break;                          // CPI
        case 0x4: ram[dh] = do_sub(ram[dh], K, SREG() & FC, true); break;       // SBCI
        case 0x5: ram[dh] = do_sub(ram[dh], K, 0, false); break;                // SUBI
        case 0x6: ram[dh] |= K; logic(ram[dh]); break;                          // ORI
        case 0x7: ram[dh] &= K; logic(ram[dh]); break;                          // ANDI
        case 0x8: case 0xA: {                                                   // LDD/STD
            int q = (op & 7) | ((op >> 7) & 0x18) | ((op >> 8) & 0x20);
            uint16_t a = reg16((op & 8) ? 28 : 30) + q;
            if (op & 0x200) wr(a, ram[d]); else ram[d] = rd(a);
            cyc = 2;
            break;
        }
        case 0x9:
            switch ((op >> 9) & 7) {
            case 0: case 1: {
                bool st = op & 0x200;
                cyc = 2;
                switch (op & 0xF) {
                case 0x0: { uint16_t a = flash[npc & pc_mask]; npc++; if (st) wr(a, ram[d]); else ram[d] = rd(a); break; }
                case 0x1: case 0x2: case 0x9: case 0xA: case 0xC: case 0xD: case 0xE: {
                    int pr = (op & 0xF) >= 0xC ? 26 : (op & 0x8) ? 28 : 30;
                    uint16_t a = reg16(pr);
                    int m = op & 3;
                    if (m == 2) a--;
                    if (st) wr(a, ram[d]); else ram[d] = rd(a);
                    if (m == 1) a++;
                    if (m) set_reg16(pr, a);
                    break;
                }
                case 0x4: case 0x5:                                                                 // LPM Rd, Z(+)
                    if (!st) { uint16_t z = reg16(30); ram[d] = lpm(z); if (op & 1) set_reg16(30, z + 1); cyc = 3; }
                    break;
                case 0x6: case 0x7:                                                                 // ELPM Rd, Z(+)
                    if (!st) { uint32_t z = zx(); ram[d] = lpm(z); if (op & 1) set_zx(z + 1); cyc = 3; }
                    break;
                case 0xF: if (st) push8(ram[d]); else ram[d] = pop8(); break;
                default: break;
                }
                break;
            }
            case 2: {
                int lo = op & 0xF;
                if (lo < 8 && lo != 4) {
                    uint8_t v = ram[d], R = v, s = SREG();
                    switch (lo) {
                    case 0: R = ~v; s = (s & ~FV) | FC; break;                                       // COM
                    case 1: R = 0 - v; s &= ~(FH | FV | FC); if ((R | v) & 8) s |= FH; if (R == 0x80) s |= FV; if (R) s |= FC; break; // NEG
                    case 2: R = (v << 4) | (v >> 4); break;                                         // SWAP
                    case 3: R = v + 1; s &= ~FV; if (R == 0x80) s |= FV; break;                     // INC
                    case 5: case 6: case 7:                                                         // ASR LSR ROR
                        R = lo == 5 ? (v >> 1) | (v & 0x80) : lo == 6 ? v >> 1 : (v >> 1) | ((s & FC) << 7);
                        s &= ~(FC | FV);
                        if (v & 1) s |= FC;
                        if (((R >> 7) ^ v) & 1) s |= FV;
                        break;
                    }
                    if (lo != 2) s = nzs(s, R);
                    ram[d] = R;
                    SREG() = s;
                } else if (lo == 0xA) {                                                              // DEC
                    uint8_t R = ram[d] - 1, s = SREG() & ~FV;
                    if (R == 0x7F) s |= FV;
                    SREG() = nzs(s, R);
                    ram[d] = R;
                } else if (lo >= 0xC) {                                                              // JMP/CALL
                    uint32_t k = ((uint32_t)(((op >> 3) & 0x3E) | (op & 1)) << 16) | flash[npc & pc_mask];
                    npc++;
                    if (lo & 2) { push_pc(npc); cyc = mcu->pc22 ? 5 : 4; } else cyc = 3;
                    npc = k;
                } else if (lo == 8) {
                    if (!(op & 0x100)) {                                                             // BSET/BCLR
                        int b = (op >> 4) & 7;
                        if (op & 0x80) SREG() &= ~(1 << b);
                        else { SREG() |= 1 << b; if (b == 7) irq_inhibit = true; }
                    } else switch (op) {
                        case 0x9508: npc = pop_pc(); cyc = mcu->pc22 ? 5 : 4; break;                // RET
                        case 0x9518: npc = pop_pc(); SREG() |= FI; irq_inhibit = true; cyc = 4; break; // RETI
                        case 0x9588: { if (mcu->type != MCU_ATTINY2313 ? (ram[SMCR] & 1) : (ram[0x55] & 0x20)) sleeping = true; } break; // SLEEP
                        case 0x9598: paused = true; event = detail::strf("BREAK instruction at 0x%04X", pc * 2); break;
                        case 0x95A8: wdt_cnt = 0; break;                                             // WDR
                        case 0x95C8: ram[0] = lpm(reg16(30)); cyc = 3; break;                        // LPM
                        case 0x95D8: ram[0] = lpm(zx()); cyc = 3; break;                             // ELPM
                        default: break;                                                              // SPM: ignored
                    }
                } else if (lo == 9) {
                    uint32_t ez = reg16(30) | (uint32_t)(mcu->pc22 ? ram[0x5C] : 0) << 16;           // EIND:Z
                    if (op == 0x9409) { npc = reg16(30); cyc = 2; }                                  // IJMP
                    else if (op == 0x9509) { push_pc(npc); npc = reg16(30); cyc = 3; }               // ICALL
                    else if (op == 0x9419) { npc = ez; cyc = 2; }                                    // EIJMP
                    else if (op == 0x9519) { push_pc(npc); npc = ez; cyc = 4; }                      // EICALL
                }
                break;
            }
            case 3: {                                                                                // ADIW/SBIW
                int rr = 24 + ((op >> 3) & 6);
                uint8_t k = ((op >> 2) & 0x30) | (op & 0xF);
                uint16_t v = reg16(rr), R;
                uint8_t s = SREG() & ~(FC | FZ | FN | FV | FS);
                if (!(op & 0x100)) { R = v + k; if (~v & R & 0x8000) s |= FV; if (~R & v & 0x8000) s |= FC; }
                else { R = v - k; if (v & ~R & 0x8000) s |= FV; if (R & ~v & 0x8000) s |= FC; }
                if (R & 0x8000) s |= FN;
                if (!R) s |= FZ;
                if (((s >> 2) ^ (s >> 3)) & 1) s |= FS;
                SREG() = s;
                set_reg16(rr, R);
                cyc = 2;
                break;
            }
            case 4: case 5: {                                                                        // CBI SBIC SBI SBIS
                uint16_t a = 0x20 + ((op >> 3) & 0x1F);
                uint8_t bit = 1 << (op & 7);
                switch ((op >> 8) & 3) {
                case 0: if (!w1c(a)) wr(a, rd(a) & ~bit); cyc = 2; break;
                case 1: if (!(rd(a) & bit)) SKIP(); break;
                case 2: if (w1c(a)) wr(a, bit); else wr(a, rd(a) | bit); cyc = 2; break;
                case 3: if (rd(a) & bit) SKIP(); break;
                }
                break;
            }
            default: { uint16_t p = ram[d] * ram[r]; set_mul(p, p >> 15); cyc = 2; break; }       // MUL
            }
            break;
        case 0xB: {                                                                                  // IN/OUT
            uint16_t a = 0x20 + (((op >> 5) & 0x30) | (op & 0xF));
            if (op & 0x800) wr(a, ram[d]); else ram[d] = rd(a);
            break;
        }
        case 0xC: npc = pc + 1 + ((int16_t)(op << 4) >> 4); cyc = 2; break;                        // RJMP
        case 0xD: push_pc(pc + 1); npc = pc + 1 + ((int16_t)(op << 4) >> 4); cyc = 3; break;        // RCALL
        case 0xE: ram[dh] = K; break;                                                                // LDI
        case 0xF: {
            int b = op & 7;
            switch ((op >> 10) & 3) {
            case 0: case 1: {                                                                        // BRBS/BRBC
                bool set = (SREG() >> b) & 1;
                if (set != (bool)((op >> 10) & 1)) { npc += (int8_t)(((op >> 3) & 0x7F) << 1) >> 1; cyc = 2; }
                break;
            }
            case 2:
                if (op & 0x200) { if (ram[d] & (1 << b)) SREG() |= FT; else SREG() &= ~FT; }          // BST
                else { if (SREG() & FT) ram[d] |= 1 << b; else ram[d] &= ~(1 << b); }                // BLD
                break;
            case 3: if (((ram[d] >> b) & 1) == ((op >> 9) & 1)) SKIP(); break;                     // SBRC/SBRS
            }
            break;
        }
        }
#undef SKIP
        pc = npc & pc_mask;
        return cyc;
    }

    // ============================================================ interrupts
    int irq_pending() const {
        if (mcu->type == MCU_ATTINY2313) return irq_pending_2313();
        if (mcu->type == MCU_ATMEGA2560) return irq_pending_2560();
        if ((ram[EIMSK] & 1) && (((ram[EICRA] & 3) == 0) ? !(lv[2] & 4) : (ram[EIFR] & 1))) return 1;
        if ((ram[EIMSK] & 2) && ((((ram[EICRA] >> 2) & 3) == 0) ? !(lv[2] & 8) : (ram[EIFR] & 2))) return 2;
        uint8_t f = ram[PCIFR] & ram[PCICR];
        if (f & 1) return 3;
        if (f & 2) return 4;
        if (f & 4) return 5;
        if ((ram[WDTCSR] & 0xC0) == 0xC0) return 6;
        f = ram[TIFR2] & ram[TIMSK2];
        if (f & 2) return 7;
        if (f & 4) return 8;
        if (f & 1) return 9;
        f = ram[TIFR1] & ram[TIMSK1];
        if (f & 0x20) return 10;
        if (f & 2) return 11;
        if (f & 4) return 12;
        if (f & 1) return 13;
        f = ram[TIFR0] & ram[TIMSK0];
        if (f & 2) return 14;
        if (f & 4) return 15;
        if (f & 1) return 16;
        if ((ram[SPCR] & 0x80) && (ram[SPSR] & 0x80)) return 17;
        uint8_t a = ram[UCSR0A], b = ram[UCSR0B];
        if ((a & 0x80) && (b & 0x80)) return 18;
        if ((a & 0x20) && (b & 0x20)) return 19;
        if ((a & 0x40) && (b & 0x40)) return 20;
        if ((ram[ADCSRA] & 0x18) == 0x18) return 21;
        if ((ram[EECR] & 0x08) && !(ram[EECR] & 0x02)) return 22;
        if ((ram[TWCR] & 0x81) == 0x81) return 24;
        return 0;
    }

    // ATmega2560: vectors in priority order (lowest number first)
    int irq_pending_2560() const {
        uint8_t em = ram[EIMSK];
        for (int k = 0; k < 8; k++) {
            if (!(em & (1 << k))) continue;
            int isc = (ram[k < 4 ? EICRA : 0x6A] >> (2 * (k & 3))) & 3;
            bool low = k < 4 ? !(lv[3] & (1 << k)) : !(lv[4] & (1 << k));
            if (isc == 0 ? low : (ram[EIFR] & (1 << k))) return 1 + k;
        }
        uint8_t f = ram[PCIFR] & ram[PCICR];
        if (f & 1) return 9;
        if (f & 2) return 10;
        if (f & 4) return 11;
        if ((ram[WDTCSR] & 0xC0) == 0xC0) return 12;
        f = ram[TIFR2] & ram[TIMSK2];
        if (f & 2) return 13;
        if (f & 4) return 14;
        if (f & 1) return 15;
        f = ram[TIFR1] & ram[TIMSK1];
        if (f & 0x20) return 16;
        if (f & 2) return 17;
        if (f & 4) return 18;
        if (f & 8) return 19;
        if (f & 1) return 20;
        f = ram[TIFR0] & ram[TIMSK0];
        if (f & 2) return 21;
        if (f & 4) return 22;
        if (f & 1) return 23;
        if ((ram[SPCR] & 0x80) && (ram[SPSR] & 0x80)) return 24;
        uint8_t a = ram[UCSR0A], b = ram[UCSR0B];
        if ((a & 0x80) && (b & 0x80)) return 25;
        if ((a & 0x20) && (b & 0x20)) return 26;
        if ((a & 0x40) && (b & 0x40)) return 27;
        if ((ram[ADCSRA] & 0x18) == 0x18) return 29;
        if ((ram[EECR] & 0x08) && !(ram[EECR] & 0x02)) return 30;
        static const int base[3] = {31, 41, 46}; // Timer3, 4, 5: CAPT, COMPA, COMPB, COMPC, OVF
        for (int i = 0; i < 3; i++) {
            f = ram[0x38 + i] & ram[0x71 + i];
            if (f & 0x20) return base[i];
            if (f & 2) return base[i] + 1;
            if (f & 4) return base[i] + 2;
            if (f & 8) return base[i] + 3;
            if (f & 1) return base[i] + 4;
            if (i == 0 && (ram[TWCR] & 0x81) == 0x81) return 39;
        }
        return 0;
    }
    void clear_irq_2560(int v) {
        static const uint8_t tb[5] = {0x20, 2, 4, 8, 1};
        if (v <= 8) { int k = v - 1; if ((ram[k < 4 ? EICRA : 0x6A] >> (2 * (k & 3))) & 3) ram[EIFR] &= ~(1 << k); }
        else if (v <= 11) ram[PCIFR] &= ~(1 << (v - 9));
        else if (v == 12) { ram[WDTCSR] &= ~0x80; if (ram[WDTCSR] & 0x08) ram[WDTCSR] &= ~0x40; }
        else if (v <= 15) ram[TIFR2] &= ~(v == 13 ? 2 : v == 14 ? 4 : 1);
        else if (v <= 20) ram[TIFR1] &= ~tb[v - 16];
        else if (v <= 23) ram[TIFR0] &= ~(v == 21 ? 2 : v == 22 ? 4 : 1);
        else if (v == 24) ram[SPSR] &= ~0x80;
        else if (v == 27) ram[UCSR0A] &= ~0x40;
        else if (v == 29) ram[ADCSRA] &= ~0x10;
        else if (v >= 31 && v <= 35) ram[0x38] &= ~tb[v - 31];
        else if (v >= 41 && v <= 45) ram[0x39] &= ~tb[v - 41];
        else if (v >= 46 && v <= 50) ram[0x3A] &= ~tb[v - 46];
    }

    int irq_pending_2313() const {
        if (ram[0x5B] & 0x40) { // INT0 (GIMSK bit 6)
            int isc = ram[0x55] & 3;
            if (isc == 0 ? !(lv[2] & 4) : (ram[0x5A] & 0x40)) return 1;
        }
        if (ram[0x5B] & 0x80) { // INT1 (GIMSK bit 7)
            int isc = (ram[0x55] >> 2) & 3;
            if (isc == 0 ? !(lv[2] & 8) : (ram[0x5A] & 0x80)) return 2;
        }
        if ((ram[0x59] & 0x08) && (ram[0x58] & 0x08)) return 3; // TIMER1_CAPT
        if ((ram[0x59] & 0x40) && (ram[0x58] & 0x40)) return 4; // TIMER1_COMPA
        if ((ram[0x59] & 0x80) && (ram[0x58] & 0x80)) return 5; // TIMER1_OVF
        if ((ram[0x59] & 0x02) && (ram[0x58] & 0x02)) return 6; // TIMER0_OVF
        uint8_t a = ram[0x2B], b = ram[0x2A]; // UCSRA, UCSRB
        if ((a & 0x80) && (b & 0x80)) return 7; // USART_RX
        if ((a & 0x20) && (b & 0x20)) return 8; // USART_UDRE
        if ((a & 0x40) && (b & 0x40)) return 9; // USART_TX
        if ((ram[0x28] & 0x08) && (ram[0x28] & 0x10)) return 10; // ANALOG_COMP
        if ((ram[0x5B] & 0x20) && (ram[0x5A] & 0x20)) return 11; // PCINT
        if ((ram[0x59] & 0x20) && (ram[0x58] & 0x20)) return 12; // TIMER1_COMPB
        if ((ram[0x59] & 0x01) && (ram[0x58] & 0x01)) return 13; // TIMER0_COMPA
        if ((ram[0x59] & 0x04) && (ram[0x58] & 0x04)) return 14; // TIMER0_COMPB
        if ((ram[0x3C] & 0x08) && !(ram[0x3C] & 0x02)) return 17; // EE_READY
        if ((ram[0x41] & 0xC0) == 0xC0) return 18; // WDT_OVERFLOW
        return 0;
    }

    void take_irq(int v) {
        static const uint8_t tbit[] = {2, 4, 1, 0x20, 2, 4, 1, 2, 4, 1};
        if (mcu->type == MCU_ATTINY2313) clear_irq_2313(v);
        else if (mcu->type == MCU_ATMEGA2560) clear_irq_2560(v);
        else if (v <= 2) { if ((ram[EICRA] >> (2 * (v - 1))) & 3) ram[EIFR] &= ~(1 << (v - 1)); }
        else if (v <= 5) ram[PCIFR] &= ~(1 << (v - 3));
        else if (v == 6) { ram[WDTCSR] &= ~0x80; if (ram[WDTCSR] & 0x08) ram[WDTCSR] &= ~0x40; }
        else if (v <= 9) ram[TIFR2] &= ~tbit[v - 7];
        else if (v <= 13) ram[TIFR1] &= ~tbit[v - 7];
        else if (v <= 16) ram[TIFR0] &= ~tbit[v - 7];
        else if (v == 17) ram[SPSR] &= ~0x80;
        else if (v == 20) ram[UCSR0A] &= ~0x40;
        else if (v == 21) ram[ADCSRA] &= ~0x10;
        push_pc(pc);
        SREG() &= ~FI;
        pc = mcu->type == MCU_ATTINY2313 ? v : v * 2; // a vector is 1 word (RJMP) on the ATtiny, 2 (JMP) on the 328P
        irq_count[v]++;
        last_irq = v;
    }

    void clear_irq_2313(int v) {
        if (v == 1) { if (ram[0x55] & 3) ram[0x5A] &= ~0x40; } // INTF0
        else if (v == 2) { if (ram[0x55] & 0x0C) ram[0x5A] &= ~0x80; } // INTF1
        else if (v == 3) ram[0x58] &= ~0x08; // ICF1
        else if (v == 4) ram[0x58] &= ~0x40; // OCF1A
        else if (v == 5) ram[0x58] &= ~0x80; // TOV1
        else if (v == 6) ram[0x58] &= ~0x02; // TOV0
        else if (v == 9) ram[0x2B] &= ~0x40; // TXC in UCSRA
        else if (v == 10) ram[0x28] &= ~0x10; // ACI in ACSR
        else if (v == 11) ram[0x5A] &= ~0x20; // PCIF in EIFR
        else if (v == 12) ram[0x58] &= ~0x20; // OCF1B
        else if (v == 13) ram[0x58] &= ~0x01; // OCF0A
        else if (v == 14) ram[0x58] &= ~0x04; // OCF0B
        else if (v == 18) { ram[0x41] &= ~0x80; if (ram[0x41] & 0x08) ram[0x41] &= ~0x40; } // WDT
    }

    // ================================================================= clock
    void tick(int c) {
        cycles += c;
        for (int i = 0; i < mcu->num_timers; i++) timer_run(tm[i], c);
        if (us.shifting || !rxq.empty()) uart_tick(c);
        if (mcu->has_adc && adc_cnt > 0) adc_tick(c);
        if (ee_busy > 0 && (ee_busy -= c) <= 0) { ee_busy = 0; ram[mcu->eecr] &= ~0x02; }
        if ((ram[mcu->eecr] & 0x04) && cycles > ee_mpe_until) ram[mcu->eecr] &= ~0x04;
        uint8_t w = ram[mcu->wdtcsr];
        if (w & 0x48) {
            wdt_cnt += c;
            int p = (w & 7) | ((w >> 2) & 8);
            if (p > 9) p = 9;
            if (wdt_cnt >= (uint64_t)(f_cpu * 0.016) << p) { // 2048 cycles of the 128 kHz oscillator
                wdt_cnt = 0;
                if (w & 0x40) ram[mcu->wdtcsr] |= 0x80;
                else { reset(0x08, false); event = "watchdog reset"; }
            }
        }
    }

    // executes one instruction (or one sleep slice) plus a pending interrupt
    void step() override {
        bool slept = sleeping;
        tick(sleeping ? 4 : step_cpu());
        if (irq_inhibit) irq_inhibit = false;
        else if (SREG() & FI) {
            int v = irq_pending();
            if (v) { sleeping = false; take_irq(v); tick(slept ? 8 : 4); }
        }
        if (user_map && user_map[pc]) last_user_pc = (int64_t)pc * 2;
        if (bp[pc]) { paused = true; event = detail::strf("breakpoint at 0x%04X", pc * 2); }
    }

    void run_until(uint64_t target) override {
        while (cycles < target && !paused) step();
    }

    bool pwm_active(int i) const override {
        int p = pin_port(i), b = pin_bit(i);
        return (ovr_mask[p] & ram[A_DDR(p)] & (1 << b)) && !(p == mcu->uart_port && b == 1);
    }

    std::string pin_mode(int i) const override {
        int p = pin_port(i), b = pin_bit(i);
        uint8_t m = 1 << b, pud = mcu->type == MCU_ATTINY2313 ? 0x80 : 0x10;
        if (i == 1 && (ram[mcu->ucsrb] & 0x08)) return "TX";
        if (i == 0 && (ram[mcu->ucsrb] & 0x10)) return "RX";
        if (pwm_active(i)) return "PWM";
        if (ram[A_DDR(p)] & m) return "OUT";
        if (mcu->has_adc && i >= mcu->adc_pin0 && (ram[ADCSRA] & 0x80) && adc_channel() == i - mcu->adc_pin0) return "ADC";
        if (ram[A_PORT(p)] & m && !(ram[MCUCR] & pud)) return "IN_PU";
        return "IN";
    }

    // ================================================================ the Machine interface
    void reset(bool hard) override { reset(0x01, hard); }
    uint32_t pc_addr() const override { return pc * 2; }
    uint32_t sp_addr() const override { return sp(); }
    bool is_sleeping() const override { return sleeping; }
    int level(int pin) const override { return (lv[pin_port(pin)] >> pin_bit(pin)) & 1; }
    std::string pin_port_name(int pin) const override { return detail::strf("P%c%d", mcu->port_letters[pin_port(pin)], pin_bit(pin)); }
    bool is_output(int pin) const override { return (ram[A_DDR(pin_port(pin))] >> pin_bit(pin)) & 1; }
    void pin_detail(int pin, std::vector<PinRow> &rows) const override;
    int adc_channel_now() const override { return mcu->has_adc && (ram[ADCSRA] & 0x80) ? adc_channel() : -1; }
    std::vector<SerialInfo> serial_ports() const override;
    int console_bit_cycles() const override { return (ram[mcu->ucsrb] & 0x18) ? uart_bitcyc() : 0; }
    uint8_t peek(uint32_t a) const override { return a < ram.size() ? ram[a] : 0; }
    void poke(uint32_t a, uint8_t v) override { if (a < ram.size()) ram[a] = v; }
    uint8_t peek_code(uint32_t a) const override { return a / 2 < flash.size() ? (uint8_t)(flash[a / 2] >> ((a & 1) * 8)) : 0xFF; }
    bool is_touched(uint32_t a) const override { return a < touched.size() && touched[a]; }
    void set_wmark(uint32_t a, bool on) override { if (a < wmark.size()) wmark[a] = on; }
    void clear_wmarks() override { std::fill(wmark.begin(), wmark.end(), 0); }
    uint32_t min_sp_addr() const override { return min_sp; }
    void eeprom_use(int &used, int &size, uint32_t &writes) const override {
        used = 0;
        for (int i = 0; i < mcu->ee_size; i++) used += eeprom[i] != 0xFF;
        size = mcu->ee_size;
        writes = ee_writes;
    }
    uint64_t irq_hits(int v) const override { return v >= 0 && v < mcu->num_irqs ? irq_count[v] : 0; }
    int last_irq_vec() const override { return last_irq; }
    bool irq_enabled() const override { return (ram[SREG_A] >> 7) & 1; }
    std::string regs_text() const override;
    std::string cpu_flags_text() const override;
    std::string periph_text() const override;
    int disasm(uint32_t addr, std::string &out, SymbolFn sym = 0, void *ctx = 0) const override;
    void dwarf_state(dwarf::Machine &dm) const override;
};

} // namespace arduinoemu

#endif
