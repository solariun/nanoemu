// nanoemu - the emulated Arduino Nano: constants, the ATmega328P (class
// Nano), the ELF / DWARF debug information (class DebugInfo) and the
// disassembler.  No user interface here: src/debugger.h draws it with
// Graphicx, nanoemu.cpp runs it.  Header-only, included by one
// translation unit per program (nanoemu.cpp, tests/test_nanoemu.cpp).
#ifndef NANOEMU_EMU_H
#define NANOEMU_EMU_H

#define _XOPEN_SOURCE_EXTENDED 1
#define _DARWIN_C_SOURCE 1
#define _DEFAULT_SOURCE 1

#include <cctype>
#include <cerrno>
#include <cmath>
#include <cstdarg>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <algorithm>
#include <deque>
#include <map>
#include <string>
#include <vector>

#include <fcntl.h>
#include <termios.h>
#include <time.h>
#include <poll.h>
#include <signal.h>
#include <unistd.h>
#ifdef __APPLE__
#include <util.h>
#else
#include <pty.h>
#endif
#include <cxxabi.h>
#include <sys/stat.h>

#include "dwarf.h"

// ============================================================================
//  Constants & helpers
// ============================================================================

static double F_CPU = 16000000.0; // --freq

enum McuType { MCU_ATMEGA328P = 0, MCU_ATTINY2313, MCU_ATMEGA2560 };

static const int MAX_PINS = 70;  // the Mega's D0..D53 + A0..A15
static const int MAX_PORTS = 11; // the Mega's A..L
// pin-toggle history per pin (a power of two): 128K edges, 32K on the Mega (70 pins)
static uint32_t PLOG = 1u << 17;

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

static inline double mono() {
    timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return ts.tv_sec + ts.tv_nsec * 1e-9;
}

static inline std::string strf(const char *fmt, ...) {
    char b[1024];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(b, sizeof b, fmt, ap);
    va_end(ap);
    return b;
}

static inline std::string fmt_time(double s) {
    double a = fabs(s);
    if (a >= 0.9995) return strf("%.3gs", s); // (0.9995 ms rounds to "1ms", not "1e+03us")
    if (a >= 0.9995e-3) return strf("%.3gms", s * 1e3);
    return strf("%.3gus", s * 1e6);
}

static const char *IRQ_NAMES_328P[26] = {
    "RESET", "INT0", "INT1", "PCINT0", "PCINT1", "PCINT2", "WDT",
    "TIMER2_COMPA", "TIMER2_COMPB", "TIMER2_OVF", "TIMER1_CAPT",
    "TIMER1_COMPA", "TIMER1_COMPB", "TIMER1_OVF", "TIMER0_COMPA",
    "TIMER0_COMPB", "TIMER0_OVF", "SPI_STC", "USART_RX", "USART_UDRE",
    "USART_TX", "ADC", "EE_READY", "ANALOG_COMP", "TWI", "SPM_READY"};

static const char *IRQ_NAMES_2313[19] = {
    "RESET", "INT0", "INT1", "TIMER1_CAPT", "TIMER1_COMPA", "TIMER1_OVF",
    "TIMER0_OVF", "USART_RX", "USART_UDRE", "USART_TX", "ANALOG_COMP",
    "PCINT", "TIMER1_COMPB", "TIMER0_COMPA", "TIMER0_COMPB", "USI_START",
    "USI_OVERFLOW", "EE_READY", "WDT_OVERFLOW"};

static const char *PIN_NAME_328P[20] = {
    "D0", "D1", "D2", "D3", "D4", "D5", "D6", "D7", "D8", "D9",
    "D10", "D11", "D12", "D13", "A0", "A1", "A2", "A3", "A4", "A5"};

static const char *IRQ_NAMES_2560[57] = {
    "RESET", "INT0", "INT1", "INT2", "INT3", "INT4", "INT5", "INT6", "INT7", "PCINT0", "PCINT1", "PCINT2", "WDT",
    "TIMER2_COMPA", "TIMER2_COMPB", "TIMER2_OVF", "TIMER1_CAPT", "TIMER1_COMPA", "TIMER1_COMPB", "TIMER1_COMPC",
    "TIMER1_OVF", "TIMER0_COMPA", "TIMER0_COMPB", "TIMER0_OVF", "SPI_STC", "USART0_RX", "USART0_UDRE", "USART0_TX",
    "ANALOG_COMP", "ADC", "EE_READY", "TIMER3_CAPT", "TIMER3_COMPA", "TIMER3_COMPB", "TIMER3_COMPC", "TIMER3_OVF",
    "USART1_RX", "USART1_UDRE", "USART1_TX", "TWI", "SPM_READY", "TIMER4_CAPT", "TIMER4_COMPA", "TIMER4_COMPB",
    "TIMER4_COMPC", "TIMER4_OVF", "TIMER5_CAPT", "TIMER5_COMPA", "TIMER5_COMPB", "TIMER5_COMPC", "TIMER5_OVF",
    "USART2_RX", "USART2_UDRE", "USART2_TX", "USART3_RX", "USART3_UDRE", "USART3_TX"};

// Arduino Mega 2560: D0..D53, then A0..A15 (D54..D69). Port index: A=0 B=1 C=2 D=3 E=4 F=5 G=6 H=7 J=8 K=9 L=10
static const char *PIN_NAME_2560[70] = {
    "D0", "D1", "D2", "D3", "D4", "D5", "D6", "D7", "D8", "D9", "D10", "D11", "D12", "D13", "D14", "D15", "D16", "D17",
    "D18", "D19", "D20", "D21", "D22", "D23", "D24", "D25", "D26", "D27", "D28", "D29", "D30", "D31", "D32", "D33", "D34",
    "D35", "D36", "D37", "D38", "D39", "D40", "D41", "D42", "D43", "D44", "D45", "D46", "D47", "D48", "D49", "D50", "D51",
    "D52", "D53", "A0", "A1", "A2", "A3", "A4", "A5", "A6", "A7", "A8", "A9", "A10", "A11", "A12", "A13", "A14", "A15"};
static const int8_t PIN_MAP_2560[70][2] = {
    {4, 0}, {4, 1}, {4, 4}, {4, 5}, {6, 5}, {4, 3}, {7, 3}, {7, 4}, {7, 5}, {7, 6},          // D0..D9
    {1, 4}, {1, 5}, {1, 6}, {1, 7}, {8, 1}, {8, 0}, {7, 1}, {7, 0}, {3, 3}, {3, 2},          // D10..D19
    {3, 1}, {3, 0}, {0, 0}, {0, 1}, {0, 2}, {0, 3}, {0, 4}, {0, 5}, {0, 6}, {0, 7},          // D20..D29
    {2, 7}, {2, 6}, {2, 5}, {2, 4}, {2, 3}, {2, 2}, {2, 1}, {2, 0}, {3, 7}, {6, 2},          // D30..D39
    {6, 1}, {6, 0}, {10, 7}, {10, 6}, {10, 5}, {10, 4}, {10, 3}, {10, 2}, {10, 1}, {10, 0},  // D40..D49
    {1, 3}, {1, 2}, {1, 1}, {1, 0},                                                          // D50..D53
    {5, 0}, {5, 1}, {5, 2}, {5, 3}, {5, 4}, {5, 5}, {5, 6}, {5, 7},                          // A0..A7: PF0..7
    {9, 0}, {9, 1}, {9, 2}, {9, 3}, {9, 4}, {9, 5}, {9, 6}, {9, 7}};                         // A8..A15: PK0..7

static const char *PIN_NAME_2313[18] = {
    "D0", "D1", "D2", "D3", "D4", "D5", "D6",
    "D7", "D8", "D9", "D10", "D11", "D12", "D13", "D14",
    "D15", "D16", "D17"};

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

// Memory sizes: the chip's own; --flash / --ram enlarge them for tests (set before Nano is built)
static const McuConfig *mcu = &MCU_CONFIGS[0];
static int FLASH_WORDS = 16384;
static uint32_t PC_MASK = 0x3FFF;
static int SRAM_START = 0x0100;
static int RAM_END = 0x0900;
static int RAM_END_DEFAULT = 0x0900; // the stack top the firmware's startup code sets (RAMEND + 1)
static int BOOT_BYTES = 2048;

static inline void set_mcu(McuType type) {
    mcu = &MCU_CONFIGS[(int)type];
    FLASH_WORDS = mcu->flash_words;
    PC_MASK = mcu->pc_mask;
    SRAM_START = mcu->ram_start;
    RAM_END = RAM_END_DEFAULT = mcu->ram_end;
    BOOT_BYTES = mcu->boot_bytes;
    PLOG = type == MCU_ATMEGA2560 ? 1u << 15 : 1u << 17;
}

static inline int find_mcu(std::string l) {
    for (size_t i = 0; i < l.size(); i++) l[i] = tolower((unsigned char)l[i]);
    if (l == "atmega328p" || l == "nano") return MCU_ATMEGA328P;
    if (l == "attiny2313" || l == "attiny2313a" || l == "tiny") return MCU_ATTINY2313;
    if (l == "atmega2560" || l == "mega" || l == "mega2560") return MCU_ATMEGA2560;
    return -1;
}

// The MCU an .elf was built for, from the machine field of e_flags: avr25 (ATtiny2313 and kin), avr6 (ATmega2560);
// else -1
static inline int elf_mcu(const std::string &path) {
    uint8_t h[40];
    FILE *f = fopen(path.c_str(), "rb");
    if (!f) return -1;
    size_t n = fread(h, 1, sizeof h, f);
    fclose(f);
    if (n < sizeof h || h[0] != 0x7F || h[1] != 'E' || h[2] != 'L' || h[3] != 'F') return -1;
    int arch = h[36] & 0x7F;
    return arch == 25 ? MCU_ATTINY2313 : arch == 6 ? MCU_ATMEGA2560 : arch == 5 ? MCU_ATMEGA328P : -1;
}

// Pin <-> port mapping (port index: 0=B, 1=C, 2=D on the Nano; 0=B, 1=A, 2=D on the ATtiny2313,
// whose pins 0..6 are PD0..PD6, 7..14 PB0..PB7, 15..17 PA0..PA2)
static inline int pin_port(int i) {
    if (mcu->pin_map) return mcu->pin_map[i][0];
    if (mcu->type == MCU_ATMEGA328P) return i < 8 ? 2 : i < 14 ? 0 : 1;
    return i < 7 ? 2 : i < 15 ? 0 : 1;
}
static inline int pin_bit(int i) {
    if (mcu->pin_map) return mcu->pin_map[i][1];
    if (mcu->type == MCU_ATMEGA328P) return i < 8 ? i : i < 14 ? i - 8 : i - 14;
    return i < 7 ? i : i < 15 ? i - 7 : i - 15;
}
static inline int port_pin(int p, int b) {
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

static inline int A_DDR(int p) { return mcu->a_ddr[p]; }
static inline int A_PORT(int p) { return mcu->a_port[p]; }

// ============================================================================
//  The microcontroller
// ============================================================================

class Nano {
public:
    // ---- core state ----
    std::vector<uint16_t> flash;
    std::vector<uint8_t> ram;
    std::vector<uint8_t> touched;  // per SRAM byte: written at least once since reset
    uint16_t min_sp = 0xFFFF;      // lowest stack pointer seen since reset (stack peak)
    uint8_t eeprom[4096];
    uint32_t pc = 0;
    uint64_t cycles = 0, instrs = 0;
    bool sleeping = false, irq_inhibit = false;
    bool paused = false;
    std::string event;   // set when execution stops on its own

    std::vector<uint8_t> bpw; // breakpoint flag per flash word
    // Watches (the variable viewer and the scope's variable channels): a write to an SRAM byte marked in
    // wmark calls on_watch(watch_ctx, address) after the byte is stored.
    std::vector<uint8_t> wmark;
    void (*on_watch)(void *ctx, uint16_t addr) = 0;
    void *watch_ctx = 0;
    const uint8_t *user_map = 0;  // per flash word: 1 when its source is user code (set by the UI)
    int last_user_pc = -1;        // last word address executed in user code
    uint64_t irq_count[57] = {0};
    int last_irq = 0;

    // ---- pins ----
    uint8_t lv[MAX_PORTS] = {0};       // level on the wire per port
    uint8_t ovr_mask[MAX_PORTS] = {0}; // peripheral-driven bits
    uint8_t ovr_val[MAX_PORTS] = {0};
    int8_t ext[MAX_PINS];               // external drive: -1 float, 0, 1
    uint16_t adcv[16] = {512, 256, 768, 1023, 0, 100, 600, 900, 512, 256, 768, 1023, 0, 100, 600, 900};
    std::vector<uint64_t> plog[MAX_PINS]; // (cycle<<1)|level, ring
    uint64_t pcount[MAX_PINS] = {0};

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
    std::deque<uint8_t> rxq;
    std::string txout; // bytes emitted since the UI last drained it

    // ---- misc peripherals ----
    int32_t adc_cnt = 0;
    bool adc_first = true;
    uint64_t ee_mpe_until = 0;
    int32_t ee_busy = 0;
    uint32_t ee_writes = 0;
    uint64_t wdt_cnt = 0;

    Nano() {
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
        flash.assign(FLASH_WORDS, 0xFFFF);
        ram.assign(RAM_END, 0);
        touched.assign(RAM_END, 0);
        wmark.assign(RAM_END, 0);
        memset(eeprom, 0xFF, sizeof eeprom);
        for (int i = 0; i < MAX_PINS; i++) { ext[i] = -1; plog[i].resize(PLOG); }
        bpw.assign(FLASH_WORDS, 0);
        reset(0x01, true);
    }

    // ------------------------------------------------------------------ reset
    void reset(uint8_t mcusr, bool hard) {
        std::fill(ram.begin(), ram.end(), 0);
        std::fill(touched.begin(), touched.end(), 0);
        ram[SPL] = (RAM_END - 1) & 0xFF; if (mcu->has_sph) ram[SPH] = (RAM_END - 1) >> 8;
        min_sp = RAM_END - 1;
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

    // ---------------------------------------------------------- firmware load
    bool load(const std::string &path, std::string &err, int &size) {
        FILE *f = fopen(path.c_str(), "rb");
        if (!f) { err = strf("cannot open %s: %s", path.c_str(), strerror(errno)); return false; }
        std::vector<uint8_t> buf;
        uint8_t tmp[65536];
        size_t n;
        while ((n = fread(tmp, 1, sizeof tmp, f)) > 0) buf.insert(buf.end(), tmp, tmp + n);
        fclose(f);
        std::vector<uint8_t> img(FLASH_WORDS * 2, 0xFF);
        int top = 0;
        std::string ext;
        size_t dot = path.rfind('.');
        if (dot != std::string::npos) ext = path.substr(dot);
        for (size_t i = 0; i < ext.size(); i++) ext[i] = tolower(ext[i]);

        if (buf.size() > 52 && buf[0] == 0x7F && buf[1] == 'E' && buf[2] == 'L' && buf[3] == 'F') {
            auto u16 = [&](size_t o) { return (uint32_t)buf[o] | (uint32_t)buf[o + 1] << 8; };
            auto u32 = [&](size_t o) { return u16(o) | u16(o + 2) << 16; };
            uint32_t phoff = u32(28), phes = u16(42), phn = u16(44);
            for (uint32_t i = 0; i < phn; i++) {
                size_t ph = phoff + i * phes;
                if (ph + 32 > buf.size()) break;
                if (u32(ph) != 1) continue; // PT_LOAD
                uint32_t off = u32(ph + 4), paddr = u32(ph + 12), fsz = u32(ph + 16);
                if (paddr >= 0x800000) continue;
                for (uint32_t k = 0; k < fsz && off + k < buf.size(); k++)
                    if (paddr + k < img.size()) { img[paddr + k] = buf[off + k]; top = std::max(top, (int)(paddr + k + 1)); }
            }
        } else if (ext == ".hex" || (!buf.empty() && buf[0] == ':')) {
            std::string s(buf.begin(), buf.end());
            uint32_t base = 0;
            size_t p = 0;
            int line = 0;
            while ((p = s.find(':', p)) != std::string::npos) {
                line++;
                auto hx = [&](size_t o) -> int {
                    if (o + 2 > s.size() || !isxdigit(s[o]) || !isxdigit(s[o + 1])) return -1;
                    return (int)strtol(s.substr(o, 2).c_str(), 0, 16);
                };
                int cnt = hx(p + 1), ah = hx(p + 3), al = hx(p + 5), ty = hx(p + 7);
                if (cnt < 0 || ah < 0 || al < 0 || ty < 0) { err = strf("bad HEX record at line %d", line); return false; }
                int sum = cnt + ah + al + ty;
                std::vector<uint8_t> d;
                for (int i = 0; i < cnt; i++) { int v = hx(p + 9 + 2 * i); if (v < 0) { err = strf("bad HEX data at line %d", line); return false; } d.push_back(v); sum += v; }
                int ck = hx(p + 9 + 2 * cnt);
                if (ck < 0 || ((sum + ck) & 0xFF)) { err = strf("HEX checksum error at line %d", line); return false; }
                uint32_t addr = (ah << 8) | al;
                if (ty == 0) {
                    for (int i = 0; i < cnt; i++) {
                        uint32_t a = base + addr + i;
                        if (a < img.size()) { img[a] = d[i]; top = std::max(top, (int)a + 1); }
                    }
                } else if (ty == 1) break;
                else if (ty == 2 && cnt == 2) base = ((d[0] << 8) | d[1]) << 4;
                else if (ty == 4 && cnt == 2) base = ((d[0] << 8) | d[1]) << 16;
                p += 11 + 2 * cnt;
            }
        } else {
            if (buf.size() > img.size()) { err = strf("image too large (%zu > %d bytes)", buf.size(), FLASH_WORDS * 2); return false; }
            std::copy(buf.begin(), buf.end(), img.begin());
            top = (int)buf.size();
        }
        if (top == 0) { err = "firmware is empty"; return false; }
        for (int i = 0; i < FLASH_WORDS; i++) flash[i] = img[2 * i] | (img[2 * i + 1] << 8);
        size = top;
        return true;
    }

    // ================================================================== pins
    void plog_push(int i, int level) {
        plog[i][pcount[i] % PLOG] = (cycles << 1) | (uint64_t)level;
        pcount[i]++;
    }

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

    void pins_changed() {
        static const uint8_t msk[3] = {PCMSK0, PCMSK1, PCMSK2};
        bool tiny = mcu->type == MCU_ATTINY2313; // PCMSK 0x40 (port B), GIMSK 0x5B, EIFR 0x5A; ISC bits in MCUCR
        bool mega = mcu->type == MCU_ATMEGA2560;
        for (int p = 0; p < mcu->nports; p++) {
            uint8_t n = port_level(p), ch = n ^ lv[p];
            if (!ch) continue;
            lv[p] = n;
            for (int b = 0; b < 8; b++)
                if (ch & (1 << b)) { int i = port_pin(p, b); if (i >= 0) plog_push(i, (n >> b) & 1); }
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

    int level(int pin) const { return (lv[pin_port(pin)] >> pin_bit(pin)) & 1; }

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
    double baud() const { return F_CPU / uart_bitcyc(); }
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
            ee_busy = (int32_t)(F_CPU * 0.0034); // 3.4 ms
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
    static bool w1c(uint16_t a) {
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
        if (a < 0x20 || (a >= SRAM_START && a < RAM_END)) return ram[a];
        if (a < SRAM_START) return io_read(a);
        return 0;
    }
    inline void wr(uint16_t a, uint8_t v) {
        if (a < 0x20) ram[a] = v;
        else if (a >= SRAM_START && a < RAM_END) {
            ram[a] = v;
            touched[a] = 1;
            if (wmark[a] && on_watch) on_watch(watch_ctx, a);
        } else if (a < SRAM_START) io_write(a, v);
    }

    // ============================================================ cpu helpers
    uint8_t &SREG() { return ram[SREG_A]; }
    uint16_t sp() const { return mcu->has_sph ? (ram[SPL] | (ram[SPH] << 8)) : ram[SPL]; }
    void set_sp(uint16_t s) { ram[SPL] = s & 0xFF; if (mcu->has_sph) ram[SPH] = s >> 8; if (s < min_sp) min_sp = s; }
    // after a write to SPL/SPH: firmware built for the 328P sets SP to 0x08FF at startup; with --ram,
    // that becomes the real top so the stack and malloc() can use the extra RAM
    void sp_written() {
        uint16_t s = sp();
        if (RAM_END > RAM_END_DEFAULT && s == RAM_END_DEFAULT - 1) { s = RAM_END - 1; ram[SPL] = s & 0xFF; ram[SPH] = s >> 8; }
        if (s < min_sp && s >= SRAM_START) min_sp = s;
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
    uint8_t lpm(uint32_t z) const { return (flash[(z >> 1) & PC_MASK] >> ((z & 1) * 8)) & 0xFF; }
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
        uint16_t op = flash[pc & PC_MASK];
        uint32_t npc = pc + 1;
        int cyc = 1;
        int d = (op >> 4) & 0x1F, r = (op & 0xF) | ((op >> 5) & 0x10);
        int dh = 16 + ((op >> 4) & 0xF);
        uint8_t K = ((op >> 4) & 0xF0) | (op & 0xF);
        instrs++;
#define SKIP() do { int w_ = is32(flash[npc & PC_MASK]) ? 2 : 1; npc += w_; cyc += w_; } while (0)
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
                case 0x0: { uint16_t a = flash[npc & PC_MASK]; npc++; if (st) wr(a, ram[d]); else ram[d] = rd(a); break; }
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
                    uint32_t k = ((uint32_t)(((op >> 3) & 0x3E) | (op & 1)) << 16) | flash[npc & PC_MASK];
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
                        case 0x9598: paused = true; event = strf("BREAK instruction at 0x%04X", pc * 2); break;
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
        pc = npc & PC_MASK;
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
            if (wdt_cnt >= (uint64_t)(F_CPU * 0.016) << p) { // 2048 cycles of the 128 kHz oscillator
                wdt_cnt = 0;
                if (w & 0x40) ram[mcu->wdtcsr] |= 0x80;
                else { reset(0x08, false); event = "watchdog reset"; }
            }
        }
    }

    // executes one instruction (or one sleep slice) plus a pending interrupt
    void step() {
        bool slept = sleeping;
        tick(sleeping ? 4 : step_cpu());
        if (irq_inhibit) irq_inhibit = false;
        else if (SREG() & FI) {
            int v = irq_pending();
            if (v) { sleeping = false; take_irq(v); tick(slept ? 8 : 4); }
        }
        if (user_map && user_map[pc]) last_user_pc = pc;
        if (bpw[pc]) { paused = true; event = strf("breakpoint at 0x%04X", pc * 2); }
    }

    void run_until(uint64_t target) {
        while (cycles < target && !paused) step();
    }

    // ============================================================= pin log
    uint64_t log_idx(int i, uint64_t t) const { // #events with cycle <= t
        uint64_t lo = pcount[i] > PLOG ? pcount[i] - PLOG : 0, hi = pcount[i];
        while (lo < hi) {
            uint64_t m = (lo + hi) / 2;
            if ((plog[i][m % PLOG] >> 1) <= t) lo = m + 1; else hi = m;
        }
        return lo;
    }
    uint64_t ev_cyc(int i, uint64_t k) const { return plog[i][k % PLOG] >> 1; }
    int ev_lvl(int i, uint64_t k) const { return plog[i][k % PLOG] & 1; }
    int level_at(int i, uint64_t t) const {
        uint64_t oldest = pcount[i] > PLOG ? pcount[i] - PLOG : 0;
        if (pcount[i] == 0) return level(i);
        uint64_t k = log_idx(i, t);
        if (k == oldest) return !ev_lvl(i, oldest);
        return ev_lvl(i, k - 1);
    }
    // frequency (Hz) and duty (0..1) of a pin over [ta, tb]
    void measure(int i, uint64_t ta, uint64_t tb, double &freq, double &duty) const {
        freq = 0; duty = 0;
        if (tb <= ta) return;
        uint64_t k0 = log_idx(i, ta), k1 = log_idx(i, tb);
        if (k1 - k0 > 20000) { k0 = k1 - 20000; ta = ev_cyc(i, k0) ; k0++; }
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
        duty = (double)high / (tb - ta);
        if (rises >= 2 && last > first) freq = (rises - 1) * F_CPU / (last - first);
    }
    // Pulse statistics of a pin over [ta, tb]. Only pulses with both edges inside the window count
    // for the averages; duty includes the partial ones at the window's ends.
    struct Pulses {
        double freq, period, duty;         // Hz, seconds, 0..1
        double hi_avg, hi_min, hi_max;     // high time per pulse (the crest), seconds
        double lo_avg;                     // low time between pulses, seconds
        int rises, falls, highs, lows;
        uint64_t last_edge;                // cycle of the last edge in the window (0 = none)
    };
    Pulses pulses(int i, uint64_t ta, uint64_t tb) const {
        Pulses r;
        memset(&r, 0, sizeof r);
        if (tb <= ta) return r;
        uint64_t k0 = log_idx(i, ta), k1 = log_idx(i, tb);
        if (k1 - k0 > 20000) { k0 = k1 - 20000; ta = ev_cyc(i, k0); k0++; }
        int lvl = level_at(i, ta);
        uint64_t t = ta, high = 0, first_rise = 0, last_rise = 0, hsum = 0, lsum = 0;
        uint64_t hmin = UINT64_MAX, hmax = 0;
        bool bounded = false; // the current segment started at an edge inside the window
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
        r.duty = (double)high / (tb - ta);
        if (r.rises >= 2 && last_rise > first_rise) {
            r.period = (last_rise - first_rise) / F_CPU / (r.rises - 1);
            r.freq = 1 / r.period;
        }
        if (r.highs) { r.hi_avg = hsum / F_CPU / r.highs; r.hi_min = hmin / F_CPU; r.hi_max = hmax / F_CPU; }
        if (r.lows) r.lo_avg = lsum / F_CPU / r.lows;
        return r;
    }

    bool pwm_active(int i) const {
        int p = pin_port(i), b = pin_bit(i);
        return (ovr_mask[p] & ram[A_DDR(p)] & (1 << b)) && !(p == mcu->uart_port && b == 1);
    }

    std::string pin_mode(int i) const {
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
};

// ============================================================================
//  Debug info: ELF symbols + DWARF (v2..v5) line tables
// ============================================================================

struct Symbol {
    uint32_t addr, size; // flash byte address (functions) or data address (objects)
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
    struct Row { uint32_t addr; int file, line; bool end; };
    std::string elf;
    std::vector<Symbol> funcs, objs;
    std::vector<Row> rows;               // sorted by address
    std::vector<std::string> files;      // global file table
    std::vector<int32_t> word_row;       // flash word -> row index or -1
    std::vector<uint8_t> user_word;      // flash word -> 1 when its line is in user code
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
        ram_sec.clear(); marks.clear(); vars.clear();
    }
    bool loaded() const { return !elf.empty(); }
    bool has_lines() const { return !rows.empty(); }

    // Arduino core and libraries, avr-libc, GCC runtime, generated sketch wrapper, or no real path
    static bool is_internal(const std::string &p) {
        static const char *pat[] = {"/Arduino15/", "/arduino15/", "/.arduino15/", "/arduino/sketches/",
                                    "/Arduino/libraries/", "/arduino/libraries/", "/arduino-sketch-", "/arduino_build_",
                                    "/avr/include/", "avr-libc", "/libgcc/", "/gcc/avr/"};
        if (p.empty() || p[0] != '/') return true;
        for (size_t i = 0; i < sizeof pat / sizeof pat[0]; i++)
            if (p.find(pat[i]) != std::string::npos) return true;
        return false;
    }
    bool is_user_row(int r) const { return r >= 0 && file_user[rows[r].file]; }

    int row_at(uint32_t byteaddr) const {
        uint32_t w = byteaddr >> 1;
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
        return a == s->addr ? s->name : strf("%s+0x%X", s->name.c_str(), a - s->addr);
    }
    static const Symbol *find_in(const std::vector<Symbol> &v, const std::string &n) {
        for (size_t i = 0; i < v.size(); i++)
            if (v[i].name == n || v[i].mangled == n || short_name(v[i].name) == n) return &v[i];
        return 0;
    }
    std::string loc(int r) const {
        if (r < 0) return "";
        return strf("%s:%d", base_name(files[rows[r].file]).c_str(), rows[r].line);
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

    bool load(const std::string &path, std::string &err) {
        clear();
        std::vector<uint8_t> b;
        FILE *f = fopen(path.c_str(), "rb");
        if (!f) { err = strf("cannot open %s", path.c_str()); return false; }
        uint8_t tmp[65536];
        size_t n;
        while ((n = fread(tmp, 1, sizeof tmp, f)) > 0) b.insert(b.end(), tmp, tmp + n);
        fclose(f);
        if (b.size() < 52 || memcmp(&b[0], "\x7f" "ELF", 4) || b[4] != 1) { err = "not an ELF32 file"; return false; }
        auto u16 = [&](size_t o) -> uint32_t { return o + 2 <= b.size() ? (b[o] | b[o + 1] << 8) : 0; };
        auto u32 = [&](size_t o) -> uint32_t { return u16(o) | u16(o + 2) << 16; };
        struct Sec { uint32_t name, type, addr, off, size, link; std::string sname; };
        std::vector<Sec> sec;
        uint32_t shoff = u32(32), shes = u16(46), shn = u16(48), shstr = u16(50);
        if (!shes || shoff + (uint64_t)shn * shes > b.size()) { err = "bad ELF section table"; return false; }
        for (uint32_t i = 0; i < shn; i++) {
            size_t h = shoff + i * shes;
            Sec s = {u32(h), u32(h + 4), u32(h + 12), u32(h + 16), u32(h + 20), u32(h + 24), ""};
            if (s.type != 8 && (uint64_t)s.off + s.size > b.size()) s.size = 0; // SHT_NOBITS (.bss) has no file data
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
            if ((x.sname == ".data" || x.sname == ".bss" || x.sname == ".noinit") && x.addr >= 0x800000 && x.addr < 0x810000) {
                Region r = {x.addr - 0x800000, x.size};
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
                if (val >= 0x800000 && val < 0x810000 && (nm == "__heap_start" || nm == "__brkval" || nm == "__malloc_margin" ||
                                                          nm == "__malloc_heap_start" || nm == "__malloc_heap_end"))
                    marks[nm] = val - 0x800000;
                if (type == 2 && val < 0x800000) funcs.push_back(s);
                else if (type == 1 && val >= 0x800000 && val < 0x810000) { s.addr = val - 0x800000; objs.push_back(s); }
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
        std::stable_sort(rows.begin(), rows.end(), [](const Row &a, const Row &c) { return a.addr < c.addr || (a.addr == c.addr && a.end && !c.end); });
        for (size_t i = 0; i < files.size(); i++) file_user.push_back(!is_internal(files[i]));
        word_row.assign(FLASH_WORDS, -1);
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
                for (uint32_t a = rows[i].addr; a < a1 && a / 2 < (uint32_t)FLASH_WORDS; a += 2) word_row[a / 2] = (int32_t)pick;
            }
            i = j;
        }
        user_word.assign(FLASH_WORDS, 0);
        for (int w = 0; w < FLASH_WORDS; w++) user_word[w] = is_user_row(word_row[w]);
        elf = path;
        return true;
    }

private:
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
            const uint8_t *prog = r.p + hlen;
            if (prog > end) continue;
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
                    const uint8_t *next = r.p + l;
                    if (next > r.e) break;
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

// ============================================================================
//  Disassembler
// ============================================================================

static inline std::string io_name(int a) {
    static const struct { int a; const char *n; } t[] = {
        {0x23, "PINB"}, {0x24, "DDRB"}, {0x25, "PORTB"}, {0x26, "PINC"}, {0x27, "DDRC"}, {0x28, "PORTC"},
        {0x29, "PIND"}, {0x2A, "DDRD"}, {0x2B, "PORTD"}, {0x35, "TIFR0"}, {0x36, "TIFR1"}, {0x37, "TIFR2"},
        {0x3B, "PCIFR"}, {0x3C, "EIFR"}, {0x3D, "EIMSK"}, {0x3E, "GPIOR0"}, {0x3F, "EECR"}, {0x40, "EEDR"},
        {0x41, "EEARL"}, {0x42, "EEARH"}, {0x44, "TCCR0A"}, {0x45, "TCCR0B"}, {0x46, "TCNT0"}, {0x47, "OCR0A"},
        {0x48, "OCR0B"}, {0x4C, "SPCR"}, {0x4D, "SPSR"}, {0x4E, "SPDR"}, {0x53, "SMCR"}, {0x54, "MCUSR"},
        {0x55, "MCUCR"}, {0x5D, "SPL"}, {0x5E, "SPH"}, {0x5F, "SREG"}};
    for (size_t i = 0; i < sizeof t / sizeof t[0]; i++) if (t[i].a == a) return t[i].n;
    return strf("0x%02X", a - 0x20);
}

static inline int disasm(const Nano &m, uint32_t a, std::string &o, const DebugInfo *dbg = 0) {
    auto sym = [&](uint32_t byteaddr) -> std::string {
        if (!dbg) return "";
        std::string w = dbg->where(byteaddr);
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
            else if ((op >> 8) == 1) o = strf("movw r%d,r%d", ((op >> 4) & 0xF) * 2, (op & 0xF) * 2);
            else if ((op >> 8) == 2) o = strf("muls r%d,r%d", dh, 16 + (op & 0xF));
            else {
                static const char *mm[4] = {"mulsu", "fmul", "fmuls", "fmulsu"};
                o = strf("%s r%d,r%d", mm[((op >> 6) & 2) | ((op >> 3) & 1)], 16 + ((op >> 4) & 7), 16 + (op & 7));
            }
        } else if (d == r && g == 0 && s == 3) o = strf("lsl r%d", d);
        else if (d == r && g == 1 && s == 3) o = strf("rol r%d", d);
        else if (d == r && g == 2 && s == 1) o = strf("clr r%d", d);
        else if (d == r && g == 2 && s == 0) o = strf("tst r%d", d);
        else o = strf("%s r%d,r%d", alu[g][s], d, r);
        break;
    }
    case 0x3: case 0x4: case 0x5: case 0x6: case 0x7:
        o = strf("%s r%d,0x%02X", imm[(op >> 12) - 3], dh, K);
        break;
    case 0x8: case 0xA: {
        int q = (op & 7) | ((op >> 7) & 0x18) | ((op >> 8) & 0x20);
        char p = (op & 8) ? 'Y' : 'Z';
        std::string ptr = q ? strf("%c+%d", p, q) : std::string(1, p);
        o = (op & 0x200) ? strf("st%s %s,r%d", q ? "d" : "", ptr.c_str(), d) : strf("ld%s r%d,%s", q ? "d" : "", d, ptr.c_str());
        break;
    }
    case 0x9: {
        int g = (op >> 9) & 7, lo = op & 0xF;
        if (g <= 1) {
            bool st = g;
            static const char *pm[16] = {"", "Z+", "-Z", "", "Z", "Z+", "Z", "Z+", "", "Y+", "-Y", "", "X", "X+", "-X", ""};
            if (lo == 0) { o = st ? strf("sts 0x%04X,r%d", nx, d) : strf("lds r%d,0x%04X", d, nx); words = 2; }
            else if (lo == 0xF) o = strf("%s r%d", st ? "push" : "pop", d);
            else if (lo >= 4 && lo <= 7 && !st) o = strf("%s r%d,%s", lo < 6 ? "lpm" : "elpm", d, pm[lo]);
            else if (*pm[lo]) o = st ? strf("st %s,r%d", pm[lo], d) : strf("ld r%d,%s", d, pm[lo]);
            else o = strf(".word 0x%04X", op);
        } else if (g == 2) {
            if (lo < 8 && lo != 4) o = strf("%s r%d", one[lo], d);
            else if (lo == 0xA) o = strf("dec r%d", d);
            else if (lo >= 0xC) {
                uint32_t k = ((uint32_t)(((op >> 3) & 0x3E) | (op & 1)) << 16) | nx;
                o = strf("%s 0x%04X", (lo & 2) ? "call" : "jmp", k * 2) + sym(k * 2);
                words = 2;
            } else if (lo == 8 && !(op & 0x100)) o = strf("%s%c", (op & 0x80) ? "cl" : "se", fl[(op >> 4) & 7]);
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
                default: o = strf(".word 0x%04X", op);
            }
        } else if (g == 3) o = strf("%s r%d,%d", (op & 0x100) ? "sbiw" : "adiw", 24 + ((op >> 3) & 6), ((op >> 2) & 0x30) | (op & 0xF));
        else if (g <= 5) {
            static const char *bi[4] = {"cbi", "sbic", "sbi", "sbis"};
            o = strf("%s %s,%d", bi[(op >> 8) & 3], io_name(0x20 + ((op >> 3) & 0x1F)).c_str(), op & 7);
        } else o = strf("mul r%d,r%d", d, r);
        break;
    }
    case 0xB: {
        std::string io = io_name(0x20 + (((op >> 5) & 0x30) | (op & 0xF)));
        o = (op & 0x800) ? strf("out %s,r%d", io.c_str(), d) : strf("in r%d,%s", d, io.c_str());
        break;
    }
    case 0xC: case 0xD: {
        int k = (int16_t)(op << 4) >> 4;
        uint32_t t = ((a + 1 + k) & PC_MASK) * 2;
        o = strf("%s 0x%04X", (op >> 12) == 0xC ? "rjmp" : "rcall", t) + ((op >> 12) == 0xD ? sym(t) : std::string());
        break;
    }
    case 0xE: o = K == 0xFF ? strf("ser r%d", dh) : strf("ldi r%d,0x%02X", dh, K); break;
    case 0xF: {
        int s = (op >> 10) & 3, b = op & 7;
        if (s <= 1) o = strf("%s 0x%04X", brs[s][b], ((a + 1 + ((int8_t)(((op >> 3) & 0x7F) << 1) >> 1)) & PC_MASK) * 2);
        else if (s == 2) o = strf("%s r%d,%d", (op & 0x200) ? "bst" : "bld", d, b);
        else o = strf("%s r%d,%d", (op & 0x200) ? "sbrs" : "sbrc", d, b);
        break;
    }
    }
    return words;
}

#endif
