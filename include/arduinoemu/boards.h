// arduinoEmu - the boards' name tables and the factories behind create_machine().
// SPDX-License-Identifier: MIT
#ifndef ARDUINOEMU_BOARDS_H
#define ARDUINOEMU_BOARDS_H

#include "arduinoemu/machine.h"

namespace arduinoemu {

extern const char *const PIN_NAME_328P[20];
extern const char *const PIN_NAME_2313[18];
extern const char *const PIN_NAME_2560[70];
extern const char *const PIN_NAME_ZERO[27];
extern const char *const PIN_NAME_DUE[70];
extern const char *const IRQ_NAMES_328P[26];
extern const char *const IRQ_NAMES_2313[19];
extern const char *const IRQ_NAMES_2560[57];
extern const char *const IRQ_NAMES_ZERO[16 + 28];
extern const char *const IRQ_NAMES_DUE[16 + 45];

std::unique_ptr<Machine> make_avr(Board b, const Options &o);
std::unique_ptr<Machine> make_samd21(const Options &o);
std::unique_ptr<Machine> make_sam3x(const Options &o);

} // namespace arduinoemu

#endif
