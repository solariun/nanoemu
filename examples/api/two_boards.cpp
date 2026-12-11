// arduinoEmu library example: two boards in one process, through the public API only (include/arduinoemu,
// build/lib/libarduinoemu.a). Each file's .elf picks its board; both run one simulated second side by side,
// in 10 ms slices, and the program prints what each one sent on its serial port and how often D13 toggled.
//   make bin/api_example && ./bin/api_example examples/blink/blink.elf examples/zero/zero.elf
#include "arduinoemu/machine.h"

#include <cstdio>
#include <memory>
#include <string>
#include <vector>

static const double SECONDS = 1.0, SLICE = 0.01;
static const int LED_PIN = 13;

int main(int argc, char **argv) {
    if (argc < 2) {
        fprintf(stderr, "usage: %s firmware.elf [firmware.elf ...]\n", argv[0]);
        return 2;
    }
    std::vector<std::unique_ptr<arduinoemu::Machine> > boards;
    for (int i = 1; i < argc; i++) {
        int b = arduinoemu::elf_board(argv[i]);
        if (b < 0) { fprintf(stderr, "%s: not an .elf arduinoemu knows\n", argv[i]); return 1; }
        std::unique_ptr<arduinoemu::Machine> m = arduinoemu::create_machine((arduinoemu::Board)b);
        std::string err;
        int size = 0;
        if (!m->load(argv[i], err, size)) { fprintf(stderr, "%s: %s\n", argv[i], err.c_str()); return 1; }
        m->reset(true);
        printf("%-28s %s (%s @ %g MHz), %d bytes\n", argv[i], m->board.board_name, m->board.chip_name, m->f_cpu / 1e6, size);
        boards.push_back(std::move(m));
    }
    std::vector<std::string> serial(boards.size());
    for (double t = SLICE; t <= SECONDS + SLICE / 2; t += SLICE)
        for (size_t k = 0; k < boards.size(); k++) {
            arduinoemu::Machine &m = *boards[k];
            m.run_until((uint64_t)(t * m.f_cpu));
            serial[k] += m.txout;   // the bytes sent since the last slice
            m.txout.clear();
        }
    int ok = 0;
    for (size_t k = 0; k < boards.size(); k++) {
        arduinoemu::Machine &m = *boards[k];
        uint64_t edges = m.pcount[LED_PIN];
        std::string first = serial[k].substr(0, serial[k].find('\n'));
        printf("%-18s serial %4zu bytes, first line \"%s\"; D13 %llu edges; %llu instructions\n", m.board.board_name,
               serial[k].size(), first.c_str(), (unsigned long long)edges, (unsigned long long)m.instrs);
        ok += !serial[k].empty() && edges > 1;
    }
    return ok == (int)boards.size() ? 0 : 1;
}
