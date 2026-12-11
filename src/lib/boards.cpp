// arduinoEmu - the boards' pin and interrupt names.
// SPDX-License-Identifier: MIT
#include "arduinoemu/boards.h"

namespace arduinoemu {

const char *const IRQ_NAMES_328P[26] = {
    "RESET", "INT0", "INT1", "PCINT0", "PCINT1", "PCINT2", "WDT",
    "TIMER2_COMPA", "TIMER2_COMPB", "TIMER2_OVF", "TIMER1_CAPT",
    "TIMER1_COMPA", "TIMER1_COMPB", "TIMER1_OVF", "TIMER0_COMPA",
    "TIMER0_COMPB", "TIMER0_OVF", "SPI_STC", "USART_RX", "USART_UDRE",
    "USART_TX", "ADC", "EE_READY", "ANALOG_COMP", "TWI", "SPM_READY"};

const char *const IRQ_NAMES_2313[19] = {
    "RESET", "INT0", "INT1", "TIMER1_CAPT", "TIMER1_COMPA", "TIMER1_OVF",
    "TIMER0_OVF", "USART_RX", "USART_UDRE", "USART_TX", "ANALOG_COMP",
    "PCINT", "TIMER1_COMPB", "TIMER0_COMPA", "TIMER0_COMPB", "USI_START",
    "USI_OVERFLOW", "EE_READY", "WDT_OVERFLOW"};

const char *const PIN_NAME_328P[20] = {
    "D0", "D1", "D2", "D3", "D4", "D5", "D6", "D7", "D8", "D9",
    "D10", "D11", "D12", "D13", "A0", "A1", "A2", "A3", "A4", "A5"};

const char *const IRQ_NAMES_2560[57] = {
    "RESET", "INT0", "INT1", "INT2", "INT3", "INT4", "INT5", "INT6", "INT7", "PCINT0", "PCINT1", "PCINT2", "WDT",
    "TIMER2_COMPA", "TIMER2_COMPB", "TIMER2_OVF", "TIMER1_CAPT", "TIMER1_COMPA", "TIMER1_COMPB", "TIMER1_COMPC",
    "TIMER1_OVF", "TIMER0_COMPA", "TIMER0_COMPB", "TIMER0_OVF", "SPI_STC", "USART0_RX", "USART0_UDRE", "USART0_TX",
    "ANALOG_COMP", "ADC", "EE_READY", "TIMER3_CAPT", "TIMER3_COMPA", "TIMER3_COMPB", "TIMER3_COMPC", "TIMER3_OVF",
    "USART1_RX", "USART1_UDRE", "USART1_TX", "TWI", "SPM_READY", "TIMER4_CAPT", "TIMER4_COMPA", "TIMER4_COMPB",
    "TIMER4_COMPC", "TIMER4_OVF", "TIMER5_CAPT", "TIMER5_COMPA", "TIMER5_COMPB", "TIMER5_COMPC", "TIMER5_OVF",
    "USART2_RX", "USART2_UDRE", "USART2_TX", "USART3_RX", "USART3_UDRE", "USART3_TX"};

const char *const PIN_NAME_2560[70] = {
    "D0", "D1", "D2", "D3", "D4", "D5", "D6", "D7", "D8", "D9", "D10", "D11", "D12", "D13", "D14", "D15", "D16", "D17",
    "D18", "D19", "D20", "D21", "D22", "D23", "D24", "D25", "D26", "D27", "D28", "D29", "D30", "D31", "D32", "D33", "D34",
    "D35", "D36", "D37", "D38", "D39", "D40", "D41", "D42", "D43", "D44", "D45", "D46", "D47", "D48", "D49", "D50", "D51",
    "D52", "D53", "A0", "A1", "A2", "A3", "A4", "A5", "A6", "A7", "A8", "A9", "A10", "A11", "A12", "A13", "A14", "A15"};

const char *const PIN_NAME_2313[18] = {
    "D0", "D1", "D2", "D3", "D4", "D5", "D6",
    "D7", "D8", "D9", "D10", "D11", "D12", "D13", "D14",
    "D15", "D16", "D17"};

// Arduino Zero: the Arduino pin numbers 0..26 (variant arduino_zero)
const char *const PIN_NAME_ZERO[27] = {
    "D0", "D1", "D2", "D3", "D4", "D5", "D6", "D7", "D8", "D9", "D10", "D11", "D12", "D13",
    "A0", "A1", "A2", "A3", "A4", "A5", "SDA", "SCL", "MISO", "MOSI", "SCK", "LED_RX", "LED_TX"};

// Arduino Due: D0..D53, A0..A11 (54..65), DAC0, DAC1, CANRX, CANTX (variant arduino_due_x)
const char *const PIN_NAME_DUE[70] = {
    "D0", "D1", "D2", "D3", "D4", "D5", "D6", "D7", "D8", "D9", "D10", "D11", "D12", "D13", "D14", "D15", "D16", "D17",
    "D18", "D19", "D20", "D21", "D22", "D23", "D24", "D25", "D26", "D27", "D28", "D29", "D30", "D31", "D32", "D33", "D34",
    "D35", "D36", "D37", "D38", "D39", "D40", "D41", "D42", "D43", "D44", "D45", "D46", "D47", "D48", "D49", "D50", "D51",
    "D52", "D53", "A0", "A1", "A2", "A3", "A4", "A5", "A6", "A7", "A8", "A9", "A10", "A11", "DAC0", "DAC1", "CANRX",
    "CANTX"};

#define CORTEX_M_EXC "-", "Reset", "NMI", "HardFault", "MemManage", "BusFault", "UsageFault", "-", "-", "-", "-", \
                     "SVCall", "DebugMon", "-", "PendSV", "SysTick"

const char *const IRQ_NAMES_ZERO[16 + 28] = {
    CORTEX_M_EXC, "PM", "SYSCTRL", "WDT", "RTC", "EIC", "NVMCTRL", "DMAC", "USB", "EVSYS", "SERCOM0", "SERCOM1",
    "SERCOM2", "SERCOM3", "SERCOM4", "SERCOM5", "TCC0", "TCC1", "TCC2", "TC3", "TC4", "TC5", "TC6", "TC7", "ADC", "AC",
    "DAC", "PTC", "I2S"};

const char *const IRQ_NAMES_DUE[16 + 45] = {
    CORTEX_M_EXC, "SUPC", "RSTC", "RTC", "RTT", "WDT", "PMC", "EFC0", "EFC1", "UART", "SMC", "-", "PIOA", "PIOB",
    "PIOC", "PIOD", "-", "-", "USART0", "USART1", "USART2", "USART3", "HSMCI", "TWI0", "TWI1", "SPI0", "-", "SSC",
    "TC0", "TC1", "TC2", "TC3", "TC4", "TC5", "TC6", "TC7", "TC8", "PWM", "ADC", "DACC", "DMAC", "UOTGHS", "TRNG",
    "EMAC", "CAN0", "CAN1"};

} // namespace arduinoemu
