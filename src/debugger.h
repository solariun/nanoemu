// arduinoEmu - the debugger: the terminal user interface (built from Graphicx widgets only), the input, the
// real-time pacing loop, and the headless and serial-only modes. It drives any arduinoemu::Machine (AVR or ARM
// boards) through the library's API. Header-only, included by one translation unit per program.
//
// Screen (normal):
//   menu bar + status line
//   CPU / REGISTERS / CODE | BOARD / SOURCE / VARIABLES / SERIAL | PINS / MEMORY / PERIPHERALS
//   SCOPE: control buttons; channel lanes (LogicView) | measurements | FFT over a waterfall
//   key hints (StatusBar)
// Expanded scope ('x', the [Expand] button, Enter on the lanes): the scope takes the whole body, analog lanes
// get taller and the FFT and waterfall get half the width.
#ifndef ARDUINOEMU_DEBUGGER_H
#define ARDUINOEMU_DEBUGGER_H

#include <graphicx/tui.h>

#include "arduinoemu/boards.h"
#include "arduinoemu/debug_info.h"
#include "arduinoemu/dwarf.h"
#include "arduinoemu/machine.h"
#include "watch.h"

#include <set>

using namespace arduinoemu;
namespace ui = gfx::ui;
using gfx::Rgb;

// pin kinds and their colours (the board, the pin table, the scope lanes)
enum { K_HI, K_LO, K_PWM, K_IN, K_INHI, K_DIM, K_PWR, K_SER, NK };
static const uint32_t KCOL[NK] = {0x40d060, 0xff5a50, 0xffd040, 0xc878ff, 0x40d0ff, 0x9aa0a8, 0xff5a50, 0x40c8ff};
static const uint32_t C_PCB = 0x1c3c8c, C_CHIP = 0x141414, C_USB = 0xd8d8d8, C_LEDON = 0xffd000, C_LEDOFF = 0x10286a,
                      C_PCBTXT = 0xe8e8f0, C_BLACK = 0x000000, NOCOL = 0xFFFFFFFFu;

static inline std::string hexcol(uint32_t c) { return strf("#%06x", c & 0xFFFFFF); }
static inline Rgb rgbof(uint32_t c) { return gfx::hex(c & 0xFFFFFF); }

// A grid of styled cells turned into RichText markup (backgrounds with [on #rrggbb]): the board picture and the
// RAM map are built with it and shown by a RichLabel.
struct CellGrid {
    int w, h;
    std::vector<std::string> ch;
    std::vector<uint32_t> fg, bg;
    std::vector<uint8_t> bold;
    CellGrid(int width, int height) : w(std::max(0, width)), h(std::max(0, height)) {
        ch.assign(w * h, " ");
        fg.assign(w * h, NOCOL);
        bg.assign(w * h, NOCOL);
        bold.assign(w * h, 0);
    }
    // s: UTF-8, one column per code point
    void put(int x, int y, const std::string &s, uint32_t f = NOCOL, uint32_t b = NOCOL, bool bd = false) {
        if (y < 0 || y >= h) return;
        for (size_t i = 0; i < s.size();) {
            size_t j = i + 1;
            while (j < s.size() && ((unsigned char)s[j] & 0xC0) == 0x80) j++;
            if (x >= 0 && x < w) {
                int k = y * w + x;
                ch[k] = s.substr(i, j - i);
                fg[k] = f;
                if (b != NOCOL) bg[k] = b;
                bold[k] = bd;
            }
            x++;
            i = j;
        }
    }
    void fill(int x, int y, int n, uint32_t b) {
        for (int i = 0; i < n; i++) put(x + i, y, " ", NOCOL, b);
    }
    std::string markup() const {
        std::string out;
        for (int y = 0; y < h; y++) {
            if (y) out += "\n";
            for (int x = 0; x < w;) {
                int k = y * w + x, e = x + 1;
                while (e < w && fg[y * w + e] == fg[k] && bg[y * w + e] == bg[k] && bold[y * w + e] == bold[k]) e++;
                std::string run;
                for (int i = x; i < e; i++) run += ch[y * w + i] == "[" ? "[[" : ch[y * w + i];
                std::string open, close;
                if (bg[k] != NOCOL) { open += "[on " + hexcol(bg[k]) + "]"; close = "[/on]" + close; }
                if (fg[k] != NOCOL) { open += "[" + hexcol(fg[k]) + "]"; close = "[/#]" + close; }
                if (bold[k]) { open += "[b]"; close = "[/b]" + close; }
                out += open + run + close;
                x = e;
            }
        }
        return out;
    }
};

struct HPin { const char *lbl; int pin; };
static const HPin TOP_HDR[15] = {{"D12", 12}, {"D11", 11}, {"D10", 10}, {"D9", 9}, {"D8", 8}, {"D7", 7}, {"D6", 6},
                                 {"D5", 5}, {"D4", 4}, {"D3", 3}, {"D2", 2}, {"GND", -1}, {"RST", -2}, {"RX0", 0}, {"TX1", 1}};
static const HPin BOT_HDR[15] = {{"D13", 13}, {"3V3", -3}, {"REF", -4}, {"A0", 14}, {"A1", 15}, {"A2", 16}, {"A3", 17},
                                 {"A4", 18}, {"A5", 19}, {"A6", -10}, {"A7", -11}, {"5V", -5}, {"RST", -2}, {"GND", -1}, {"VIN", -6}};

static const double SPEEDS[] = {0.001, 0.002, 0.005, 0.01, 0.02, 0.05, 0.1, 0.25, 0.5, 1, 2, 4, 10, 0};
static const int NSPEEDS = sizeof SPEEDS / sizeof SPEEDS[0];

// The Board menu, in menu order: one row per board (B7)
struct BoardMenuRow { Board board; const char *id, *label; };
static const BoardMenuRow BOARD_MENU[] = {
    {BOARD_NANO, "board_nano", "Arduino Nano (ATmega328P)"},
    {BOARD_MEGA, "board_mega", "Arduino Mega 2560 (ATmega2560)"},
    {BOARD_TINY2313, "board_tiny", "ATtiny2313 / 2313A"},
    {BOARD_ZERO, "board_zero", "Arduino Zero (ATSAMD21G18A)"},
    {BOARD_DUE, "board_due", "Arduino Due (ATSAM3X8E)"}};
static_assert(sizeof(BOARD_MENU) / sizeof(BOARD_MENU[0]) == NUM_BOARDS, "every board needs a Board menu row");

class Debugger {
public:
    std::unique_ptr<Machine> m;
    double user_freq = 0;              // --freq: the AVR boards' clock (0: the board's own)
    Options mopts;                     // --ram / --flash (ATmega328P tests)
    DebugInfo dbg;
    Watches watches;
    scope::ValueLog adclog[16];
    std::string fw_path;
    int fw_size = 0;
    bool quit = false;
    int speed_i = 9; // x1
    int sel = 13;    // the selected pin row (0..21: D0..A5, then A6 and A7)
    std::vector<std::string> bp_specs, src_dirs;
    bool show_source = true;
    bool show_internal = false; // 'a': also show Arduino/toolchain code in the SOURCE panel
    // 's': a tap steps one instruction; holding it runs. A terminal sends no key-release, so holding is seen
    // through the keyboard's auto-repeat, which is fast and regular: two gaps in a row under HOLD_GAP. Hand
    // tapping rarely does that, so quick taps still step. The release is a pause of twice the measured repeat
    // interval (bounded), so the run stops soon after the key comes up.
    static constexpr double HOLD_GAP = 0.12, RELEASE_MIN = 0.06, RELEASE_MAX = 0.20;
    double s_last = -1, s_gap1 = 1, s_gap2 = 1;
    bool s_hold = false, s_block = false;
    double hold_speed = 0.0001; // --hold-speed; 0 = the current speed
    double run_speed() const { return s_hold && hold_speed > 0 ? hold_speed : SPEEDS[speed_i]; }
    double release_gap() const { return std::max(RELEASE_MIN, std::min(RELEASE_MAX, 2 * std::max(s_gap1, s_gap2))); }
    int last_row = -1;
    std::string msg;
    double led_tx = -1, led_rx = -1, now = 0;
    double rate = 0, rate_t = 0;
    uint64_t rate_c = 0;
    int ptm = -1, pts = -1;
    std::string ptyname;
    bool headless = false;

    // ---- scope state
    enum { CH_PIN, CH_ADC, CH_VAR };
    struct ChanRef {
        int kind, idx;
        bool operator==(const ChanRef &o) const { return kind == o.kind && idx == o.idx; }
    };
    enum TrigMode { TM_AUTO, TM_NORMAL, TM_SINGLE };
    std::vector<ChanRef> chans;      // the lanes shown, top to bottom
    ChanRef selc = {CH_PIN, 13};     // the selected channel (FFT, waterfall, measurements, trigger source)
    int tdiv_i = 8;                  // 500 us/div
    scope::Edge trig_edge = scope::EDGE_OFF;
    int trig_mode = TM_AUTO;
    double trig_pos = 0.1;           // where the trigger sits in the window (0..1 from the left)
    bool trig_found = false;
    uint64_t trig_at = 0, last_trig_t1 = 0;
    bool have_last_trig = false;
    bool single_armed = false;
    uint64_t arm_cyc = 0;
    bool hold = false;               // the display frozen (Stop)
    uint64_t hold_t1 = 0;
    uint64_t pan = 0;                // cycles back from now (history)
    bool expanded = false, show_fft = true, cursors_on = false, all_ch = false;
    double cur_a = 0.3, cur_b = 0.7; // cursor positions, fractions of the window
    uint64_t win_t0 = 0, win_t1 = 0; // the window drawn last
    // the selected channel's analysis (FFT, stats), kept for the measurements and the tests
    std::vector<float> an_x;
    std::vector<double> an_db;
    double an_fs = 0, an_peak_f = 0, an_peak_db = -140;
    bool an_peak = false;
    scope::Stats an_stats;
    ChanRef wf_chan = {-1, -1};
    int wf_tdiv = -1;
    uint64_t wf_last_t1 = 0;
    static const int NFFT = 1024;

    // ---- widgets
    ui::App app;
    ui::Toolbar menu;
    ui::RichLabel info;
    ui::Panel cpuP, regsP, codeP, boardP, srcP, varsP, serialP, pinsP, memP, perP, scopeP;
    ui::RichLabel cpuL, regsL, codeL, boardL, srcL, memL, perL;
    ui::Tabs varTabs;
    ui::Table watchT, globT, pinsT;
    // Locals: the variables in scope at the PC (DWARF), as a tree
    enum { VT_LOCALS, VT_WATCHES, VT_GLOBALS };
    ui::TreeView localsT;
    std::set<std::string> loc_open;               // expanded node keys
    std::map<std::string, std::string> loc_prev;  // node key -> value shown last time
    std::map<std::string, double> loc_changed;    // node key -> when its value last changed
    std::map<std::string, std::string> loc_watch; // node key -> watch spec (Enter)
    std::vector<uint8_t> user_global;             // per dbg.vars.globals: named in user source
    ui::TextView serialV;
    ui::TextInput serialIn;
    ui::Button bExpand, bRun, bSingle, bTrig, bMode, bPos, bSlower, bTdiv, bFaster, bCursors, bFft, bAll, bWatch;
    ui::LogicView lv;
    ui::KeyValue meas;
    ui::Plot fftP;
    ui::Waterfall wf;
    ui::StatusBar status;
    std::vector<int> glob_index; // globT row -> dbg.objs index

    explicit Debugger(Board b = BOARD_NANO, const Options &o = Options())
        : m(create_machine(b, o)), mopts(o), app(gfx::theme("cyan")), serialV("", ui::Border::None), serialIn("i: type to the serial port") {
        user_freq = o.f_cpu;
        build();
        for (int i = 0; i < MAX_ADC; i++) adclog[i].push(0, m->adc_volts(i));
        watches.attach(*m);
    }
    Debugger(const Debugger &) = delete;
    Debugger &operator=(const Debugger &) = delete;

    void set_msg(const std::string &s, ui::Tone tone = ui::Tone::Normal) {
        msg = s;
        app.notify(s, 6, tone);
    }

    // ------------------------------------------------------------ firmware
    void reset_logs() {
        for (int i = 0; i < MAX_ADC; i++) { adclog[i].clear(); adclog[i].push(0, m->adc_volts(i)); }
        watches.reset_logs();
        have_last_trig = false;
        hold = false;
        pan = 0;
        wf.clear();
    }
    bool load(const std::string &path) {
        std::string err;
        int size = 0;
        if (!m->load(path, err, size)) { set_msg("load failed: " + err, ui::Tone::Bad); return false; }
        fw_path = path;
        fw_size = size;
        m->reset(true);
        m->paused = false;
        serialV.clear();
        std::string info_s = load_symbols(path);
        // watches by name follow the new symbols; ones that no longer resolve are dropped
        std::vector<Watch> keep;
        for (size_t i = 0; i < watches.list.size(); i++) {
            Watch w;
            std::string e;
            const Watch &o = watches.list[i];
            std::string spec = o.name + (o.type != W_AUTO ? ":" + std::string(WTYPE_NAME[o.type]) : "");
            if (parse_watch(spec, dbg, *m, w, e)) { w.scope = o.scope; keep.push_back(w); }
        }
        watches.list = keep;
        reset_logs();
        relayout(); // the SOURCE panel shows when the firmware has line information
        int built = elf_board(path);
        if (built >= 0 && built != m->board.id)
            set_msg(strf("%s was built for the %s: Board menu (or --mcu) to switch", base_name(path).c_str(), BOARDS[built].board_name), ui::Tone::Warn);
        else set_msg(strf("loaded %s (%d bytes) on the %s%s", path.c_str(), size, m->board.chip_name, info_s.c_str()));
        return true;
    }
    // Switches the emulated chip (Board menu): a fresh machine, the firmware reloaded on it.
    void switch_board(Board b) {
        if (b == m->board.id) return;
        Options o = b == BOARD_NANO ? mopts : Options();        // --ram / --flash are for the ATmega328P
        o.f_cpu = BOARDS[b].arch == ARCH_AVR ? user_freq : 0;   // --freq is for the AVR boards
        m = create_machine(b, o);
        watches.list.clear();
        watches.attach(*m);
        sel = std::min(sel, pin_rows() - 1);
        selc = ChanRef{CH_PIN, std::min(13, m->board.npins - 1)};
        pinsT.selected = sel;
        reset_logs();
        if (!fw_path.empty()) load(fw_path);
        else { relayout(); set_msg(strf("board: %s", board_title().c_str())); }
    }
    static bool is_elf(const std::string &p) {
        FILE *f = fopen(p.c_str(), "rb");
        char h[4] = {0, 0, 0, 0};
        if (f) { size_t n = fread(h, 1, 4, f); (void)n; fclose(f); }
        return !memcmp(h, "\x7f" "ELF", 4);
    }
    // symbols/lines from the .elf itself, or from a sibling .elf of a .hex/.bin
    std::string load_symbols(const std::string &path) {
        m->user_map = 0;
        user_global.clear();
        loc_prev.clear();
        loc_changed.clear();
        dbg.clear();
        last_row = -1;
        std::string ep = path;
        if (!is_elf(ep)) {
            size_t dot = path.rfind('.');
            ep = (dot == std::string::npos ? path : path.substr(0, dot)) + ".elf";
            if (!file_exists(ep) || !is_elf(ep)) ep.clear();
        }
        std::string inf;
        if (!ep.empty()) {
            std::string err;
            if (dbg.load(ep, err, m->board.flash_base, m->flash_size, m->ram_start, m->ram_end))
                inf = strf(", %zu symbols, %zu lines%s", dbg.funcs.size() + dbg.objs.size(), dbg.rows.size(),
                           ep != path ? strf(" from %s", base_name(ep).c_str()).c_str() : "");
            else inf = ", no debug info: " + err;
        }
        if (!dbg.user_word.empty()) m->user_map = &dbg.user_word[0];
        dbg.search = src_dirs;
        dbg.search.push_back(dir_name(path));
        apply_breakpoints();
        return inf;
    }
    int cur_file() const {
        int r = dbg.row_at(m->pc_addr());
        if (r < 0) r = last_row;
        return r >= 0 ? dbg.rows[r].file : -1;
    }
    std::string apply_breakpoints() {
        m->clear_bps();
        std::string errs;
        for (size_t i = 0; i < bp_specs.size(); i++) {
            uint32_t a;
            std::string e;
            if (dbg.resolve(bp_specs[i], cur_file(), a, e)) m->set_bp(a & ~1u, true);
            else errs += (errs.empty() ? "" : "; ") + e;
        }
        return errs;
    }
    int bp_count() const { int n = 0; for (size_t i = 0; i < m->bp.size(); i++) n += m->bp[i]; return n; }
    // code addresses as the CODE panel prints them: 4 hex digits on the AVR boards, 8 on the ARM boards
    const char *addr_fmt() const { return m->board.arch == ARCH_ARM ? "0x%08X" : "0x%04X"; }
    void toggle_breakpoint(const std::string &spec) {
        uint32_t a;
        std::string e;
        if (!dbg.resolve(spec, cur_file(), a, e)) { set_msg("breakpoint: " + e, ui::Tone::Bad); return; }
        uint32_t w = a & ~1u;
        if (m->has_bp(w)) { // remove every spec that lands on this address
            std::vector<std::string> keep;
            for (size_t i = 0; i < bp_specs.size(); i++) {
                uint32_t b2;
                std::string e2;
                if (!(dbg.resolve(bp_specs[i], cur_file(), b2, e2) && (b2 & ~1u) == w)) keep.push_back(bp_specs[i]);
            }
            bp_specs = keep;
            m->set_bp(w, false);
            set_msg("breakpoint removed at " + strf(addr_fmt(), w));
        } else {
            // store file:line specs with the file name so they survive a change of current file
            std::string sp = spec;
            if (spec.find_first_not_of("0123456789") == std::string::npos && cur_file() >= 0)
                sp = base_name(dbg.files[cur_file()]) + ":" + spec;
            bp_specs.push_back(sp);
            m->set_bp(w, true);
            std::string at = dbg.where(w), ln = dbg.loc(dbg.row_at(w));
            set_msg("breakpoint at " + strf(addr_fmt(), w) + strf(" %s %s", at.c_str(), ln.c_str()));
        }
    }
    void restart() {
        m->reset(true);
        m->paused = false;
        reset_logs();
        set_msg("restarted (hard reset)");
    }
    void set_adc(int ch, int v) {
        m->adcv[ch] = (uint16_t)std::max(0, std::min(ADC_FULL, v));
        adclog[ch].push(m->cycles, m->adc_volts(ch));
    }

    // --------------------------------------------------------------- serial
    void drain_tx() {
        if (m->txout.empty()) return;
        led_tx = now;
        if (headless) { fwrite(m->txout.data(), 1, m->txout.size(), stdout); fflush(stdout); }
        if (ptm >= 0) { ssize_t w = write(ptm, m->txout.data(), m->txout.size()); (void)w; }
        if (!headless) {
            std::string t;
            for (size_t i = 0; i < m->txout.size(); i++) {
                unsigned char c = m->txout[i];
                if (c == '\r') continue;
                t.push_back((c == '\n' || c == '\t' || (c >= 32 && c < 127)) ? (char)c : '.');
            }
            serialV.append(t);
        }
        m->txout.clear();
    }
    void send_serial(const std::string &s) {
        for (size_t i = 0; i < s.size(); i++) m->rxq.push_back((uint8_t)s[i]);
        led_rx = now;
    }
    void pty_open() {
        char name[256];
        if (openpty(&ptm, &pts, name, NULL, NULL) < 0) { ptm = pts = -1; return; }
        termios t;
        tcgetattr(pts, &t);
        cfmakeraw(&t);
        tcsetattr(pts, TCSANOW, &t);
        fcntl(ptm, F_SETFL, fcntl(ptm, F_GETFL) | O_NONBLOCK);
        ptyname = name;
    }
    void pty_poll() {
        if (ptm < 0) return;
        char b[512];
        ssize_t n = read(ptm, b, sizeof b);
        if (n > 0) send_serial(std::string(b, n));
    }
    // the console port (the board's Serial)
    SerialInfo console() const { return m->serial_ports()[0]; }
    double ram_baud() const { SerialInfo c = console(); return c.tx_on || c.rx_on ? c.baud : 0; }

    // ---------------------------------------------------------------- pins
    int pin_kind(int pin) const {
        if (pin < 0) return (pin == -3 || pin == -5 || pin == -6) ? K_PWR : K_DIM;
        std::string md = m->pin_mode(pin);
        if (md == "PWM") return K_PWM;
        if (md == "TX" || md == "RX") return K_SER;
        if (md == "OUT") return m->level(pin) ? K_HI : K_LO;
        return m->level(pin) ? K_INHI : K_IN;
    }
    bool is_uart_pin(int i) const { std::string md = m->pin_mode(i); return md == "TX" || md == "RX"; }
    // rows of the PINS table: every pin, then A6 and A7 (ADC-only inputs) on the Nano
    int pin_rows() const { return m->board.id == BOARD_NANO ? m->board.npins + NANO_ADC_ONLY : m->board.npins; }
    static const int NANO_ADC_ONLY = 2;   // A6, A7
    // the ADC channel of a PINS row / board pin (-1: none) and back
    int adc_of_row(int row) const { return (m->board.nadc > 0) && row >= m->board.adc_pin0 && row < m->board.adc_pin0 + m->board.nadc ? row - m->board.adc_pin0 : -1; }
    int row_of_adc(int ch) const { return m->board.adc_pin0 + ch; }
    void cycle_drive(int i) {
        if (i >= m->board.npins) return;
        m->ext[i] = m->ext[i] < 0 ? 1 : m->ext[i] == 1 ? 0 : -1;
        m->pins_changed();
    }
    // ←/→ on a pin: analog pins change the ADC voltage, digital pins are driven LOW / HIGH
    void nudge_pin(int dir) {
        int ch = adc_of_row(sel);
        if (ch >= 0) set_adc(ch, m->adcv[ch] + dir * 32);
        else { m->ext[sel] = dir > 0 ? 1 : 0; m->pins_changed(); }
    }
    void select_pin(int i) {
        sel = std::max(0, std::min(pin_rows() - 1, i));
        pinsT.selected = sel;
        selc = sel < m->board.npins ? ChanRef{CH_PIN, sel} : ChanRef{CH_ADC, adc_of_row(sel)};
    }

    // ===================================================================== UI
    void build() {
        ui::Actions &A = app.actions();
        A.add("run", "Run / pause", [this]() { m->paused = !m->paused; }).key(' ', "Space").group("Run")
            .label([this]() { return std::string(m->paused ? "Run" : "Pause"); });
        A.add("step", "Step (hold: run slowly)", [this]() { key_s(); }).key('s').key('n').group("Run");
        A.add("restart", "Restart (hard reset)", [this]() { restart(); }).key('r').key('R').group("Run");
        A.add("reload", "Reload firmware", [this]() {
            if (!fw_path.empty()) load(fw_path); else set_msg("no firmware loaded, press f");
        }).key('l').key(gfx::terminal::KeyF5).group("File");
        A.add("open", "Open firmware...", [this]() {
            app.ask("Open firmware", "File (.bin / .hex / .elf):", fw_path, [this](const std::string &p) { if (!p.empty()) load(p); });
        }).key('f').group("File");
        A.add("break", "Toggle breakpoint...", [this]() {
            app.ask("Breakpoint", "function | file:line | line | 0xADDR (empty clears all):", "", [this](const std::string &s) {
                if (s.empty()) { bp_specs.clear(); apply_breakpoints(); set_msg("all breakpoints cleared"); }
                else toggle_breakpoint(s);
            });
        }).key('b').group("Run");
        A.add("faster", "Faster", [this]() { if (speed_i < NSPEEDS - 1) speed_i++; }).key('+').key('=').group("Run");
        A.add("slower", "Slower", [this]() { if (speed_i > 0) speed_i--; }).key('-').key('_').group("Run");
        A.add("source", "Source panel", [this]() { show_source = !show_source; relayout(); }).key('v').group("View")
            .checked([this]() { return show_source; });
        A.add("internal", "Source: Arduino internals too", [this]() {
            show_internal = !show_internal;
            set_msg(show_internal ? "source: showing all code (Arduino core, libraries, avr-libc)" : "source: user code only");
        }).key('a').group("View").checked([this]() { return show_internal; });
        A.add("serial", "Type to serial", [this]() { app.focus(serialIn); }).key('i').group("Serial");
        A.add("clear", "Clear serial console", [this]() { serialV.clear(); }).key('c').group("Serial");
        A.add("quit", "Quit", [this]() { quit = true; app.quit(); }).key('q').key('Q').group("File");
        // scope
        A.add("expand", "Expand / restore the scope", [this]() { toggle_expand(); }).key('x').group("Scope")
            .checked([this]() { return expanded; });
        A.add("hold", "Stop / run the scope display", [this]() { toggle_hold(); }).key('h').group("Scope")
            .checked([this]() { return hold; });
        A.add("single", "Single capture", [this]() { arm_single(); }).key('o').group("Scope");
        A.add("trig", "Trigger edge (off, rise, fall, both)", [this]() { trig_edge = (scope::Edge)((trig_edge + 1) % 4); have_last_trig = false; })
            .key('t').group("Scope");
        A.add("tmode", "Trigger mode (auto, normal, single)", [this]() {
            trig_mode = (trig_mode + 1) % 3;
            if (trig_mode == TM_SINGLE) arm_single();
        }).key('m').group("Scope");
        A.add("tpos", "Trigger position (10, 50, 90 %)", [this]() { trig_pos = trig_pos < 0.3 ? 0.5 : trig_pos < 0.7 ? 0.9 : 0.1; })
            .key('p').group("Scope");
        A.add("tdiv+", "Time/div up", [this]() { if (scope::TDIV[tdiv_i] < 2 && tdiv_i < scope::NTDIV - 1) tdiv_i++; }).key(']').group("Scope");
        A.add("tdiv-", "Time/div down", [this]() { if (tdiv_i > 0) tdiv_i--; }).key('[').group("Scope");
        A.add("cursors", "Cursors A / B", [this]() { cursors_on = !cursors_on; }).key('u').group("Scope")
            .checked([this]() { return cursors_on; });
        A.add("fft", "FFT and waterfall", [this]() { show_fft = !show_fft; relayout(); }).key('z').group("Scope")
            .checked([this]() { return show_fft; });
        A.add("allch", "All channels / active only", [this]() { all_ch = !all_ch; }).key('g').group("Scope")
            .checked([this]() { return all_ch; });
        A.add("live", "Back to live (history pan off)", [this]() { pan = 0; }).key(gfx::terminal::KeyHome).group("Scope");
        // watches
        A.add("watch", "Watch a variable...", [this]() { ask_watch(""); }).key('w').group("Variables");
        A.add("wedit", "Edit the selected variable's value...", [this]() { edit_watch(); }).key('e').group("Variables");
        A.add("wtype", "Change the selected variable's type", [this]() { cycle_type(); }).key('y').group("Variables");
        A.add("wdel", "Remove the selected watch", [this]() { remove_watch(); }).key(gfx::terminal::KeyDelete).group("Variables");
        // board
        for (const BoardMenuRow &r : BOARD_MENU) {
            Board b = r.board;
            A.add(r.id, r.label, [this, b]() { switch_board(b); }).group("Board")
                .checked([this, b]() { return m->board.id == b; });
        }
        A.add("help", "Keys", [this]() { app.message("arduinoemu keys", app.actions().helpText(12)); }).key('?').key(gfx::terminal::KeyF1).group("Help");

        menu.bar = true;
        menu.menu("File", std::vector<std::string>{"open", "reload", "restart", "-", "quit"})
            .menu("Run", std::vector<std::string>{"run", "step", "break", "-", "faster", "slower"})
            .menu("View", std::vector<std::string>{"source", "internal", "-", "serial", "clear"})
            .menu("Board", [this](ui::Menu &bm) {
                std::vector<std::string> ids;
                for (const BoardMenuRow &r : BOARD_MENU) ids.push_back(r.id);
                ui::fillMenu(bm, app, ids);
                for (size_t i = 0; i < ids.size(); i++)
                    if (BOARD_MENU[i].board == m->board.id) bm.selected = (int)i;   // opens on the board in use (B7)
            })
            .menu("Scope", std::vector<std::string>{"expand", "hold", "single", "-", "trig", "tmode", "tpos", "-", "tdiv-", "tdiv+", "cursors", "fft", "allch", "live"})
            .menu("Variables", std::vector<std::string>{"watch", "wedit", "wtype", "wdel"})
            .action("help", "?");

        cpuP.title = "CPU";
        regsP.title = "REGISTERS";
        codeP.title = "CODE";
        boardP.title = board_title();
        srcP.title = "SOURCE";
        varsP.title = "VARIABLES";
        pinsP.title = "PINS";
        memP.title = "MEMORY";
        perP.title = "PERIPHERALS";
        scopeP.title = "SCOPE";
        ui::Panel *panels[] = {&cpuP, &regsP, &codeP, &boardP, &srcP, &varsP, &serialP, &pinsP, &memP, &perP, &scopeP};
        for (size_t i = 0; i < sizeof panels / sizeof panels[0]; i++) panels[i]->border = ui::Border::Single;

        varTabs.tabs = {"Locals", "Watches", "Globals"};
        localsT.indent = 2;
        localsT.onToggle = [this](ui::TreeNode &n) {
            // function groups, statics and globals start open: remember them closed; everything else open
            bool open_by_default = n.key.compare(0, 2, "f:") == 0 || n.key == "statics" || n.key == "globals";
            if (open_by_default) { if (n.expanded) loc_open.erase("closed:" + n.key); else loc_open.insert("closed:" + n.key); }
            else if (n.expanded) loc_open.insert(n.key);
            else loc_open.erase(n.key);
        };
        localsT.onActivate = [this](ui::TreeNode &n) {
            std::map<std::string, std::string>::iterator it = loc_watch.find(n.key);
            if (it == loc_watch.end()) { set_msg("only globals and statics can be watched (locals move between registers and the stack)"); return; }
            if (add_watch(it->second)) { varTabs.selected = VT_WATCHES; relayout(); }
        };
        localsT.tooltip = "→/← expand  Enter: watch a global or static";
        watchT.addColumn("NAME", 0);
        watchT.addColumn("ADDR", 6);
        watchT.addColumn("TYPE", 5);
        watchT.addColumn("VALUE", 0);
        watchT.addColumn("SCOPE", 5);
        globT.addColumn("NAME", 0);
        globT.addColumn("ADDR", 6);
        globT.addColumn("SIZE", 4, gfx::Align::Right);
        globT.addColumn("VALUE", 0);
        pinsT.addColumn("PIN", 4);
        pinsT.addColumn("PRT", 4);   // PB5 (AVR), PA17 / PC21 (ARM)
        pinsT.addColumn("MODE", 5);
        pinsT.addColumn("LV", 2);
        pinsT.addColumn("DRV", 3);
        pinsT.addColumn("ANALOG", 0);
        ui::Table *tables[] = {&watchT, &globT, &pinsT};
        for (int i = 0; i < 3; i++) { tables[i]->border = false; tables[i]->sortable = false; }
        pinsT.selected = sel;
        pinsT.onSelect = [this](int i) { select_pin(i); };
        pinsT.onActivate = [this](int i) { cycle_drive(i); };
        pinsT.tooltip = "↑↓ pin  Enter: drive float/HIGH/LOW  ←→ level or ADC voltage";
        watchT.onActivate = [this](int i) {
            if (i >= 0 && i < (int)watches.list.size()) watches.list[i].scope = !watches.list[i].scope;
        };
        watchT.onSelect = [this](int i) {
            if (i >= 0 && i < (int)watches.list.size() && watches.list[i].scope) selc = ChanRef{CH_VAR, i};
        };
        watchT.tooltip = "Enter: scope on/off  e: edit  y: type  Del: remove  w: add";
        globT.onActivate = [this](int i) {
            if (i < 0 || i >= (int)glob_index.size()) return;
            add_watch(dbg.objs[glob_index[i]].name);
            varTabs.selected = VT_WATCHES;
            relayout();
        };
        globT.tooltip = "Enter: watch this variable";
        varTabs.onChange = [this](int) { relayout(); };

        serialV.setMarkup(false);
        serialV.setMaxBytes(65536);
        serialV.placeholder = "(nothing received yet)";
        serialIn.onSubmit = [this](const std::string &s) { send_serial(s + "\n"); serialIn.setText(""); };
        serialIn.onCancel = [this]() { serialIn.setText(""); app.focus(lv); };

        ui::Button *bs[] = {&bExpand, &bRun, &bSingle, &bTrig, &bMode, &bPos, &bSlower, &bTdiv, &bFaster, &bCursors, &bFft, &bAll, &bWatch};
        for (size_t i = 0; i < sizeof bs / sizeof bs[0]; i++) { bs[i]->brackets = false; bs[i]->solid = true; }
        bSlower.padded = bFaster.padded = false;
        bTdiv.padded = true;
        bExpand.onPress = [this]() { toggle_expand(); };
        bRun.onPress = [this]() { toggle_hold(); };
        bSingle.onPress = [this]() { arm_single(); };
        bTrig.onPress = [this]() { app.trigger("trig"); };
        bMode.onPress = [this]() { app.trigger("tmode"); };
        bPos.onPress = [this]() { app.trigger("tpos"); };
        bSlower.onPress = [this]() { app.trigger("tdiv-"); };
        bFaster.onPress = [this]() { app.trigger("tdiv+"); };
        bTdiv.onPress = [this]() { app.trigger("tdiv+"); };
        bCursors.onPress = [this]() { app.trigger("cursors"); };
        bFft.onPress = [this]() { app.trigger("fft"); };
        bAll.onPress = [this]() { app.trigger("allch"); };
        bWatch.onPress = [this]() { app.trigger("watch"); };
        bSlower.label = "◂";
        bFaster.label = "▸";
        bExpand.tooltip = "x: the scope full screen and back";

        lv.setUnits("s");
        lv.onSelect = [this](int i) {
            if (i < 0 || i >= (int)chans.size()) return;
            selc = chans[i];
            if (selc.kind == CH_PIN) { sel = selc.idx; pinsT.selected = sel; }
            if (selc.kind == CH_ADC) { sel = row_of_adc(selc.idx); pinsT.selected = sel; }
            if (selc.kind == CH_VAR) watchT.selected = selc.idx;
        };
        lv.onActivate = [this](int) { toggle_expand(); };
        lv.onMouse = [this](double t, int, const ui::Event &e) { scope_mouse(t, e); };
        lv.tooltip = "↑↓ channel  ←→ cursor A  Shift+←→ cursor B  PgUp/PgDn history  Home live  wheel: time/div  Enter: expand";
        lv.formatTime = [](double t) { return fmt_time(fabs(t) < 1e-12 ? 0 : t); };

        meas.wrapValues = false;
        fftP.style = ui::Plot::Style::Shaded;
        fftP.setYRange(-100, 10);
        fftP.yTicks = 4;
        fftP.xTicks = 4;
        fftP.maxDecimation = true;
        fftP.formatX = [](double f) { return scope::fmt_hz(f); };
        fftP.formatY = [](double d) { return strf("%.0f", d); };
        wf.low = -90;
        wf.high = 0;

        status.showTooltips = true;
        app.autoFocus = false;
        app.eventFilter = [this](const ui::Event &e) { return filter(e); };
        relayout();
        app.focus(lv);
    }

    // Space runs / pauses everywhere but in a text field or a dialog; 's' keeps its hold timing.
    bool filter(const ui::Event &e) {
        if (e.type != gfx::terminal::EventType::Key || app.popupOpen() || app.focused() == &serialIn) return false;
        if (e.isChar(' ')) { m->paused = !m->paused; return true; }
        ui::Widget *f = app.focused();
        if (e.key == gfx::terminal::KeyLeft || e.key == gfx::terminal::KeyRight) {
            int dir = e.key == gfx::terminal::KeyRight ? 1 : -1;
            if (f == &pinsT) { nudge_pin(dir); return true; }
            if (f == &lv) { move_cursor(e.shift ? 1 : 0, dir); return true; }
        }
        if (f == &lv && (e.key == gfx::terminal::KeyPageUp || e.key == gfx::terminal::KeyPageDown)) {
            uint64_t half = window_cycles() / 2;
            if (e.key == gfx::terminal::KeyPageUp) pan += half;
            else pan = pan > half ? pan - half : 0;
            return true;
        }
        if (e.key == gfx::terminal::KeyEscape && f == &lv && cursors_on) { cursors_on = false; return true; }
        return false;
    }

    void relayout() {
        using ui::column;
        using ui::row;
        using ui::fixed;
        using ui::flex;
        using ui::fit;
        using ui::framed;
        ui::Layout top = row().add(menu, fixed(50)).add(info, flex());
        ui::Layout controls = row().gap(1);
        ui::Button *bs[] = {&bExpand, &bRun, &bSingle, &bTrig, &bMode, &bPos, &bSlower, &bTdiv, &bFaster, &bCursors, &bFft, &bAll, &bWatch};
        for (size_t i = 0; i < sizeof bs / sizeof bs[0]; i++) controls.add(*bs[i], fit());
        ui::Layout spectrum = column().add(fftP, flex()).add(wf, flex());
        ui::Layout analysis = row().gap(1).add(meas, fixed(34));
        if (show_fft) analysis.add(spectrum, flex());
        ui::Layout lanes = row().gap(1).add(lv, flex());
        int aw = show_fft ? (expanded ? 0 : 76) : 35;
        if (expanded) lanes.add(analysis, show_fft ? ui::percent(45) : fixed(35));
        else lanes.add(analysis, fixed(aw));
        ui::Layout scope = framed(scopeP, column().add(controls, fixed(1)).add(lanes, flex()));
        ui::Layout root = column().add(top, fixed(1));
        if (!expanded) {
            ui::Layout left = column().add(framed(cpuP, column().add(cpuL)), fixed(9)).add(framed(regsP, column().add(regsL)), fixed(11))
                                  .add(framed(codeP, column().add(codeL)), flex());
            ui::Layout vars = framed(varsP, column().add(varTabs, fixed(1)).add(varTabs.selected == VT_LOCALS ? ui::Layout(localsT) : varTabs.selected == VT_WATCHES ? ui::Layout(watchT) : ui::Layout(globT), flex()));
            ui::Layout center = column().add(framed(boardP, column().add(boardL)), fixed(board_rows() + 2));
            if (show_source && dbg.has_lines()) center.add(framed(srcP, column().add(srcL)), flex(1.2));
            center.add(vars, flex()).add(framed(serialP, column().add(serialV, flex()).add(serialIn, fixed(1))), flex());
            ui::Layout right = column().add(framed(pinsP, column().add(pinsT)), flex(1.4)).add(framed(memP, column().add(memL)), fixed(10))
                                   .add(framed(perP, column().add(perL)), flex());
            ui::Layout body = row().add(left, fixed(30)).add(center, flex()).add(right, fixed(40));
            root.add(body, flex()).add(scope, fixed(16));
        } else
            root.add(scope, flex());
        root.add(status, fixed(1));
        app.setLayout(root);
    }

    void toggle_expand() {
        expanded = !expanded;
        relayout();
        app.focus(lv);
    }
    void toggle_hold() {
        hold = !hold;
        if (hold) hold_t1 = win_t1;
        single_armed = false;
    }
    void arm_single() {
        trig_mode = TM_SINGLE;
        if (trig_edge == scope::EDGE_OFF) trig_edge = scope::EDGE_RISE;
        single_armed = true;
        hold = false;
        arm_cyc = m->cycles;
        set_msg("scope: armed, waiting for a trigger on " + chan_name(selc));
    }
    void move_cursor(int which, int dir) {
        cursors_on = true;
        double step = 1.0 / std::max(1, lv.traceColumns());
        double &c = which ? cur_b : cur_a;
        c = std::max(0.0, std::min(1.0, c + dir * step));
    }
    void scope_mouse(double t, const ui::Event &e) {
        using namespace gfx::terminal;
        if (e.button == MouseButton::WheelUp) { app.trigger("tdiv-"); return; }
        if (e.button == MouseButton::WheelDown) { app.trigger("tdiv+"); return; }
        if (!(lv.to > lv.from)) return;
        double f = (t - lv.from) / (lv.to - lv.from);
        if (e.button == MouseButton::Right && e.action == MouseAction::Press) { cursors_on = true; cur_b = f; }
        else if (e.action == MouseAction::Drag || (e.button == MouseButton::Left && e.action == MouseAction::Press && cursors_on)) cur_a = f;
    }
    uint64_t window_cycles() const { return (uint64_t)(10 * scope::TDIV[tdiv_i] * m->f_cpu); }

    // ------------------------------------------------------------- watches
    void ask_watch(const std::string &initial) {
        std::string hint = dbg.objs.empty() ? "no .elf symbols: give 0xADDR[:type]" : strf("%zu globals; types: u8 i8 u16 i16 u32 i32 float hex str", dbg.objs.size());
        app.ask("Watch", "name[:type] or 0xADDR[:type|bytes]:", initial, [this](const std::string &s) { add_watch(s); }, hint);
    }
    bool add_watch(const std::string &spec) {
        Watch w;
        std::string err;
        if (!parse_watch(spec, dbg, *m, w, err)) { set_msg("watch: " + err, ui::Tone::Bad); return false; }
        w.scope = w.numeric();
        watches.add(w);
        watchT.selected = (int)watches.list.size() - 1;
        if (w.scope) selc = ChanRef{CH_VAR, watchT.selected};
        set_msg(strf("watching %s at 0x%04X (%d bytes)", w.name.c_str(), w.addr, w.size));
        return true;
    }
    Watch *selected_watch() {
        int i = watchT.selected;
        return i >= 0 && i < (int)watches.list.size() ? &watches.list[i] : 0;
    }
    void edit_watch() {
        Watch *w = selected_watch();
        if (!w) { set_msg("no watch selected (w adds one)"); return; }
        int i = watchT.selected;
        app.ask("Set " + w->name, "new value:", "", [this, i](const std::string &s) {
            if (i >= (int)watches.list.size()) return;
            std::string err;
            if (!write_watch(*m, watches.list[i], s, err)) set_msg("set: " + err, ui::Tone::Bad);
        });
    }
    void cycle_type() {
        Watch *w = selected_watch();
        if (!w) return;
        w->type = (WType)((w->type + 1) % NWTYPES);
        if (w->width() > w->size && w->type != W_HEX && w->type != W_STR) w->size = w->width();
        w->log.clear();
        watches.remark();
        wf.clear();
    }
    void remove_watch() {
        int i = watchT.selected;
        if (i < 0 || i >= (int)watches.list.size()) return;
        if (selc.kind == CH_VAR && selc.idx >= i) selc = sel < m->board.npins ? ChanRef{CH_PIN, sel} : ChanRef{CH_ADC, adc_of_row(sel)};
        watches.remove(i);
        watchT.selected = std::min(i, (int)watches.list.size() - 1);
    }

    // ------------------------------------------------------------- refresh
    // Everything the widgets show, from the emulator's state; called before every frame.
    void update() {
        update_info();
        update_cpu();
        update_board();
        update_source();
        update_vars();
        update_pins();
        update_memory();
        update_periph();
        update_scope();
        update_status();
    }

    void update_info() {
        std::string st = m->paused ? "[warn][b]⏸ PAUSED[/b][/]" : s_hold ? strf("[good][b]▶ RUN s held x%g[/b][/]", run_speed())
                                                                         : "[good][b]▶ RUNNING[/b][/]";
        info.text = strf(" [b]arduinoEmu[/b] │ %s │ %s (%d bytes) │ %s │ speed %s │ %.0f%% realtime",
                         m->board.chip_name, ui::escapeRich(fw_path.empty() ? "(no firmware)" : base_name(fw_path)).c_str(), fw_size, st.c_str(),
                         SPEEDS[speed_i] ? strf("x%g", SPEEDS[speed_i]).c_str() : "max", rate / m->f_cpu * 100);
    }

    static std::string sym_name(void *ctx, uint32_t a) { return static_cast<Debugger *>(ctx)->dbg.where(a); }
    void update_cpu() {
        bool arm = m->board.arch == ARCH_ARM;
        std::string s = strf(arm ? "[b]PC %08X  SP %08X[/b]\n" : "[b]PC 0x%04X   SP 0x%04X[/b]\n", m->pc_addr(), m->sp_addr());
        s += m->cpu_flags_text();
        double sp = run_speed();
        s += strf("\nCYC  %llu\nTIME %.6f s\nINST %llu\nRATE %.2f MHz %s\n", (unsigned long long)m->cycles, m->cycles / m->f_cpu,
                  (unsigned long long)m->instrs, rate / 1e6, sp ? strf("(x%g)", sp).c_str() : "(max)");
        std::string st = m->paused ? "[warn][b]PAUSED[/b][/]" : s_hold ? strf("[good][b]RUN s held x%g[/b][/]", run_speed())
                                  : m->is_sleeping() ? "[accent][b]SLEEP[/b][/]" : "[good][b]RUNNING[/b][/]";
        int nbp = bp_count();
        s += st + (nbp ? strf("  [bad]%d breakpoint%s[/]", nbp, nbp > 1 ? "s" : "") : "");
        cpuL.text = s;
        regsL.text = m->regs_text();
        // disassembly from PC
        uint32_t pc = m->pc_addr(), lo = m->board.flash_base, hi = lo + m->flash_size;
        std::string fn = dbg.where(pc);
        codeP.title = fn.empty() ? "CODE" : "CODE " + fn;
        int rows = std::max(1, codeL.bounds.height), iw = std::max(10, codeL.bounds.width);
        std::string c;
        uint32_t a = pc;
        for (int i = 0; i < rows; i++) {
            const Symbol *sy = dbg.func_at(a);
            if (sy && sy->addr == a && i > 0) {
                c += "[warn]" + ui::escapeRich(" <" + sy->name + ">:") + "[/]\n";
                if (++i >= rows) break;
            }
            std::string dis;
            int n = m->disasm(a, dis, &Debugger::sym_name, this);
            bool bpa = m->has_bp(a);
            std::string line = strf(arm ? "%s%06X %s" : "%s%04X %s", bpa ? "*" : " ", a, dis.c_str());
            if (a == pc) c += "[r][b]" + ui::escapeRich(pad(line, iw)) + "[/b][/r]\n";
            else if (bpa) c += "[bad]" + ui::escapeRich(line) + "[/]\n";
            else c += ui::escapeRich(line) + "\n";
            a += (uint32_t)n;
            if (a >= hi) a = lo;
        }
        codeL.text = c;
    }
    static std::string pad(const std::string &s, int w) {
        int n = ui::columns(s);
        return n >= w ? s : s + std::string(w - n, ' ');
    }

    // The board picture, as markup with backgrounds (a RichLabel shows it).
    std::string board_title() const {
        switch (m->board.id) {
        case BOARD_NANO: return strf("ARDUINO NANO  ATmega328P @ %g MHz", m->f_cpu / 1e6);
        case BOARD_MEGA: return strf("ARDUINO MEGA 2560  ATmega2560 @ %g MHz", m->f_cpu / 1e6);
        case BOARD_ZERO: return strf("ARDUINO ZERO  ATSAMD21G18A Cortex-M0+ @ %g MHz  3.3 V", m->f_cpu / 1e6);
        case BOARD_DUE: return strf("ARDUINO DUE  ATSAM3X8E Cortex-M3 @ %g MHz  3.3 V", m->f_cpu / 1e6);
        default: return strf("%s  20-DIP @ %g MHz", m->board.chip_name, m->f_cpu / 1e6);
        }
    }
    // rows of the board picture
    int board_rows() const { return m->board.id == BOARD_MEGA || m->board.id == BOARD_DUE ? 15 : 12; }
    std::string board_markup(int W) const {
        if (m->board.id == BOARD_TINY2313) return dip_markup(W);
        if (m->board.id == BOARD_MEGA || m->board.id == BOARD_DUE) return mega_markup(W);
        if (m->board.id == BOARD_ZERO) return zero_markup(W);
        CellGrid g(W, 12);
        if (W < 30) return "";
        int sp = std::max(3, std::min(5, (W + 2 - 14) / 15));
        int bw = 15 * sp + 4;
        int bx = (W + 2 - bw) / 2 + 1, px0 = bx + 3;
        for (int r = 0; r < 7; r++) g.fill(bx, 2 + r, bw, C_PCB);
        for (int r = 0; r < 3; r++) g.put(bx - 4, 4 + r, r == 1 ? " USB  " : "      ", C_BLACK, C_USB);
        int cx = bx + bw / 2 - 7;
        g.put(cx, 4, "              ", C_PCBTXT, C_CHIP);
        g.put(cx, 5, "  ATMEGA328P  ", C_PCBTXT, C_CHIP, true);
        g.put(cx, 6, " o            ", C_PCBTXT, C_CHIP);
        g.put(cx - 9, 4, strf("[%gMHz]", m->f_cpu / 1e6), C_PCBTXT, C_CHIP);
        bool L = m->level(13), tx = now - led_tx < 0.06, rx = now - led_rx < 0.06;
        g.put(bx + 3, 3, "  ", NOCOL, L ? C_LEDON : C_LEDOFF);
        g.put(bx + 6, 3, "L", C_PCBTXT, C_PCB);
        g.put(bx + 9, 3, "  ", NOCOL, m->paused ? C_LEDOFF : C_LEDON);
        g.put(bx + 12, 3, "PWR", C_PCBTXT, C_PCB);
        g.put(bx + 3, 7, "  ", NOCOL, tx ? C_LEDON : C_LEDOFF);
        g.put(bx + 6, 7, "TX", C_PCBTXT, C_PCB);
        g.put(bx + 9, 7, "  ", NOCOL, rx ? C_LEDON : C_LEDOFF);
        g.put(bx + 12, 7, "RX", C_PCBTXT, C_PCB);
        int rx0 = bx + bw - 14;
        g.put(rx0, 4, "     ", C_BLACK, C_USB);
        g.put(rx0, 5, " (o) ", C_BLACK, C_USB, true);
        g.put(rx0, 6, "RESET", C_PCBTXT, C_PCB);
        for (int r = 0; r < 3; r++) g.put(bx + bw - 6, 4 + r, "○ ○", KCOL[K_DIM], C_PCB);
        g.put(bx + bw - 6, 3, "ICSP", C_PCBTXT, C_PCB);
        header(g, px0, sp, TOP_HDR, 15, 1, 2, 0, true);
        header(g, px0, sp, BOT_HDR, 15, 9, 8, 10, false);
        legend(g);
        return g.markup();
    }
    void legend(CellGrid &g, int y = 11) const {
        const struct { int k; const char *t; } lg[] = {{K_HI, "out HIGH"}, {K_LO, "out LOW"}, {K_PWM, "PWM"}, {K_INHI, "in HIGH"}, {K_IN, "in LOW"}, {K_SER, "UART"}};
        int lx = 1;
        for (int i = 0; i < 6; i++) {
            g.put(lx, y, "●", KCOL[lg[i].k], NOCOL, true);
            g.put(lx + 2, y, lg[i].t, KCOL[K_DIM]);
            lx += (int)strlen(lg[i].t) + 4;
        }
    }
    // Arduino Mega 2560: D0..D21 along the top, the D22..D53 double header (even above odd) on the right,
    // A0..A15 along the bottom. Narrow boards drop the "D" from the labels.
    std::string mega_markup(int W) const {
        CellGrid g(W, board_rows());
        if (W < 40) return "";
        int sp = std::max(3, std::min(5, (W - 4) / 22));
        int bw = 22 * sp + 2;
        int bx = std::max(0, (W - bw) / 2), px0 = bx + 1 + sp / 2;
        for (int r = 2; r <= 12; r++) g.fill(bx, r, bw, C_PCB);
        bool shortl = sp < 4;
        // the Due's long names on the analog row, when they would touch: DAC0 -> DA0, CANRX -> CRX
        static const char *const LONG_NAME[][2] = {{"DAC0", "DA0"}, {"DAC1", "DA1"}, {"CANRX", "CRX"}, {"CANTX", "CTX"}};
        auto row = [&](int first, int n, int step) {
            std::vector<HPin> v;
            for (int i = 0; i < n; i++) {
                int pin = first + i * step;
                const char *nm = m->board.pin_names[pin];
                if ((int)strlen(nm) >= sp)
                    for (size_t k = 0; k < sizeof LONG_NAME / sizeof LONG_NAME[0]; k++)
                        if (!strcmp(nm, LONG_NAME[k][0])) nm = LONG_NAME[k][1];
                v.push_back(HPin{shortl && nm[0] == 'D' && isdigit((unsigned char)nm[1]) ? nm + 1 : nm, pin});
            }
            return v;
        };
        std::vector<HPin> top = row(0, 22, 1), even = row(22, 16, 2), odd = row(23, 16, 2), an = row(54, 16, 1);
        header(g, px0, sp, &top[0], 22, 1, 2, 0, true);
        int ex = px0 + 6 * sp;
        header(g, ex, sp, &even[0], 16, 6, 7, -1, true);
        header(g, ex, sp, &odd[0], 16, 9, 8, -1, true);
        header(g, px0 + 6 * sp, sp, &an[0], 16, 12, 11, 13, false);
        g.put(px0 + 2 * sp, 3, "PWM 2-13", C_PCBTXT, C_PCB);
        g.put(px0 + 14 * sp, 3, "COMM 14-21", C_PCBTXT, C_PCB);
        if (m->board.id == BOARD_DUE) g.put(bx + 1, 10, "3.3V", C_PCBTXT, C_PCB);
        g.put(bx + 1, 12, "ANALOG IN", C_PCBTXT, C_PCB);
        // USB, LEDs and the chip on the left
        for (int r = 0; r < 3; r++) g.put(bx - 4 >= 0 ? bx - 4 : 0, 4 + r, r == 1 ? " USB  " : "      ", C_BLACK, C_USB);
        bool L = m->level(13), tx = now - led_tx < 0.06, rx = now - led_rx < 0.06;
        int lx = bx + 3;
        g.put(lx, 4, "  ", NOCOL, L ? C_LEDON : C_LEDOFF);
        g.put(lx + 3, 4, "L", C_PCBTXT, C_PCB);
        g.put(lx + 5, 4, "  ", NOCOL, tx ? C_LEDON : C_LEDOFF);
        g.put(lx + 8, 4, "TX", C_PCBTXT, C_PCB);
        g.put(lx + 11, 4, "  ", NOCOL, rx ? C_LEDON : C_LEDOFF);
        g.put(lx + 14, 4, "RX", C_PCBTXT, C_PCB);
        int cx = std::max(bx + 1, ex - 17);
        g.put(cx, 6, "              ", C_PCBTXT, C_CHIP);
        g.put(cx, 7, m->board.id == BOARD_DUE ? "  ATSAM3X8E   " : "  ATMEGA2560  ", C_PCBTXT, C_CHIP, true);
        g.put(cx, 8, strf(" o   [%gMHz]", m->f_cpu / 1e6) + std::string(std::max(0, 2 - (int)strf("%g", m->f_cpu / 1e6).size()), ' ') + " ", C_PCBTXT, C_CHIP);
        legend(g, 14);
        return g.markup();
    }

    // ATtiny2313: the 20-pin DIP, pin 1 top left (after Alissa's ATtiny2313 port)
    std::string dip_markup(int W) const {
        CellGrid g(W, 12);
        if (W < 30) return "";
        int sp = std::max(4, std::min(7, (W + 2 - 14) / 12));
        int bw = 10 * sp + 4;
        int bx = (W + 2 - bw) / 2, px0 = bx + 3;
        for (int r = 0; r < 5; r++) g.fill(bx, 3 + r, bw, C_CHIP);
        g.put(bx, 5, "( )", C_PCBTXT, C_CHIP);
        std::string label = m->board.chip_name;
        for (size_t i = 0; i < label.size(); i++) label[i] = (char)toupper((unsigned char)label[i]);
        int cx = bx + bw / 2 - (int)label.size() / 2;
        g.put(cx, 5, label, C_PCBTXT, C_CHIP, true);
        g.put(cx - 4, 4, strf("[%gMHz]", m->f_cpu / 1e6), C_PCBTXT, C_CHIP);
        bool tx = now - led_tx < 0.06, rx = now - led_rx < 0.06;
        g.put(bx + 4, 6, "  ", NOCOL, tx ? C_LEDON : C_LEDOFF);
        g.put(bx + 7, 6, "TX", C_PCBTXT, C_CHIP);
        g.put(bx + 10, 6, "  ", NOCOL, rx ? C_LEDON : C_LEDOFF);
        g.put(bx + 13, 6, "RX", C_PCBTXT, C_CHIP);
        static const HPin TOP[10] = {{"PA2", 17}, {"PD0", 0}, {"PD1", 1}, {"PA1", 16}, {"PA0", 15},
                                     {"PD2", 2}, {"PD3", 3}, {"PD4", 4}, {"PD5", 5}, {"GND", -1}}; // pins 1..10
        static const HPin BOT[10] = {{"VCC", -5}, {"PB7", 14}, {"PB6", 13}, {"PB5", 12}, {"PB4", 11},
                                     {"PB3", 10}, {"PB2", 9}, {"PB1", 8}, {"PB0", 7}, {"PD6", 6}}; // pins 20..11
        header(g, px0, sp, TOP, 10, 1, 2, 0, true);
        header(g, px0, sp, BOT, 10, 9, 8, 10, false);
        legend(g);
        return g.markup();
    }
    // Arduino Zero: the Uno R3 headers (SCL / SDA / AREF / D13..D0 on top; power and A0..A5 below), the
    // ATSAMD21G18A, the L LED and the TX / RX LEDs (pins the firmware drives, active low), the two USB ports
    static const int ZERO_LED_RX = 25, ZERO_LED_TX = 26;
    std::string zero_markup(int W) const {
        CellGrid g(W, 12);
        if (W < 40) return "";
        static const HPin TOP[18] = {{"SCL", 21}, {"SDA", 20}, {"REF", -4}, {"GND", -1}, {"D13", 13}, {"D12", 12}, {"D11", 11},
                                     {"D10", 10}, {"D9", 9}, {"D8", 8}, {"D7", 7}, {"D6", 6}, {"D5", 5}, {"D4", 4}, {"D3", 3},
                                     {"D2", 2}, {"TX", 1}, {"RX", 0}};
        static const HPin BOT[13] = {{"IOR", -3}, {"RST", -2}, {"3V3", -3}, {"5V", -5}, {"GND", -1}, {"GND", -1}, {"VIN", -6},
                                     {"A0", 14}, {"A1", 15}, {"A2", 16}, {"A3", 17}, {"A4", 18}, {"A5", 19}};
        int sp = std::max(2, std::min(5, (W - 6) / 18));
        int bw = 18 * sp + 2;
        int bx = std::max(0, (W - bw) / 2), px0 = bx + 1 + sp / 2;
        for (int r = 2; r <= 8; r++) g.fill(bx, r, bw, C_PCB);
        g.put(std::max(0, bx - 4), 3, " PROG ", C_BLACK, C_USB);
        g.put(std::max(0, bx - 4), 6, " NATV ", C_BLACK, C_USB);
        int cx = bx + bw / 2 - 7;
        g.put(cx, 4, "              ", C_PCBTXT, C_CHIP);
        g.put(cx, 5, " ATSAMD21G18A ", C_PCBTXT, C_CHIP, true);
        std::string mhz = strf(" o  [%gMHz]", m->f_cpu / 1e6);
        g.put(cx, 6, mhz + std::string(std::max(0, 14 - (int)mhz.size()), ' '), C_PCBTXT, C_CHIP);
        bool L = m->level(13), tx = !m->level(ZERO_LED_TX), rx = !m->level(ZERO_LED_RX);
        int lx = bx + 3;
        g.put(lx, 4, "  ", NOCOL, L ? C_LEDON : C_LEDOFF);
        g.put(lx + 3, 4, "L", C_PCBTXT, C_PCB);
        g.put(lx, 6, "  ", NOCOL, tx ? C_LEDON : C_LEDOFF);
        g.put(lx + 3, 6, "TX", C_PCBTXT, C_PCB);
        g.put(lx + 6, 6, "  ", NOCOL, rx ? C_LEDON : C_LEDOFF);
        g.put(lx + 9, 6, "RX", C_PCBTXT, C_PCB);
        g.put(bx + bw - 6, 4, "3.3V", C_PCBTXT, C_PCB);
        header(g, px0, sp, TOP, 18, 1, 2, 0, true);
        header(g, px0 + 5 * sp, sp, BOT, 13, 9, 8, 10, false);
        legend(g);
        return g.markup();
    }
    void header(CellGrid &g, int x0, int sp, const HPin *h, int n, int lblrow, int pinrow, int valrow, bool top) const {
        for (int i = 0; i < n; i++) {
            int px = x0 + i * sp, pin = h[i].pin, k = pin_kind(pin);
            const char *glyph = (pin >= 0 && m->level(pin)) ? "●" : (pin >= 0 ? "○" : "■");
            if (pin == -10 || pin == -11) glyph = "○";
            g.put(px, pinrow, glyph, KCOL[k], C_PCB, true);
            int len = (int)strlen(h[i].lbl);
            bool selp = pin == sel || (pin == -10 && sel == 20) || (pin == -11 && sel == 21);
            g.put(px - (len - 1) / 2, lblrow, h[i].lbl, selp ? C_BLACK : KCOL[k], selp ? KCOL[k] : NOCOL, selp);
            std::string v;
            if (!top && (m->board.nadc > 0) && (adc_of_row(pin) >= 0 || pin <= -10)) {
                int ch = pin >= 0 ? adc_of_row(pin) : (pin == -10 ? 6 : 7);
                double volts = m->adc_volts(ch);
                v = sp >= 5 ? strf("%.1fV", volts) : sp >= 4 ? strf("%.1f", volts) : "";
            } else if (pin == 0 || pin == 1) v = pin ? "TX" : "RX";
            else if (pin >= 0) { // duty over the last 100 ms, on a PWM pin or any pin that toggled in that time
                uint64_t win = (uint64_t)(m->f_cpu / 10), t0 = m->cycles > win ? m->cycles - win : 0;
                if (m->pwm_active(pin) || m->log_idx(pin, t0) != m->log_idx(pin, m->cycles)) {
                    double f, du;
                    m->measure(pin, t0, m->cycles, f, du);
                    v = strf("%d%%", (int)lround(du * 100));
                }
            }
            if (!v.empty()) g.put(px - ((int)v.size() - 1) / 2, valrow, v, KCOL[k]);
        }
    }
    void update_board() {
        boardP.title = board_title();
        boardL.text = board_markup(boardL.bounds.width);
    }

    // name used in source for a symbol: "loop()::count" -> "count", "count.0" -> "count"
    static std::string var_key(const std::string &n) {
        std::string k = n;
        size_t c = k.rfind("::");
        if (c != std::string::npos) k = k.substr(c + 2);
        size_t d = k.find('.');
        return d == std::string::npos ? k : k.substr(0, d);
    }
    std::string var_value(const Symbol &s) const {
        if (s.addr < m->ram_start || s.addr + s.size > m->ram_end || !s.size) return "?";
        uint8_t p[8];
        for (uint32_t i = 0; i < s.size && i < 8; i++) p[i] = m->peek(s.addr + i);
        if (s.size <= 4 && s.size != 3) {
            uint32_t v = 0;
            for (uint32_t i = 0; i < s.size; i++) v |= (uint32_t)p[i] << (8 * i);
            return strf("%u (0x%X)", v, v);
        }
        std::string o = "{";
        for (uint32_t i = 0; i < s.size && i < 8; i++) o += strf("%s%02X", i ? " " : "", p[i]);
        return o + (s.size > 8 ? " ...}" : "}");
    }
    // globals/statics named on a source line, with their current values
    std::string line_vars(const std::string &line) const {
        std::string out, seen = " ";
        for (size_t i = 0; i < line.size();) {
            if (!(isalpha((unsigned char)line[i]) || line[i] == '_')) { i++; continue; }
            size_t j = i;
            while (j < line.size() && (isalnum((unsigned char)line[j]) || line[j] == '_')) j++;
            std::string id = line.substr(i, j - i);
            i = j;
            if (seen.find(" " + id + " ") != std::string::npos) continue;
            seen += id + " ";
            for (size_t k = 0; k < dbg.objs.size(); k++)
                if (var_key(dbg.objs[k].name) == id) {
                    out += (out.empty() ? "" : "   ") + id + " = " + var_value(dbg.objs[k]);
                    break;
                }
        }
        return out;
    }
    void update_source() {
        if (!show_source || !dbg.has_lines()) return;
        std::string fn = dbg.where(m->pc_addr());
        int r = dbg.row_at(m->pc_addr());
        bool here = r >= 0;
        std::string note;
        if (!show_internal && !dbg.is_user_row(r)) {
            here = false;
            r = m->last_user_pc >= 0 ? dbg.row_at((uint32_t)m->last_user_pc) : -1;
            note = "  now in " + (fn.empty() ? strf(addr_fmt(), m->pc_addr()) : fn) + " (a: show)";
            fn.clear();
        } else if (here) last_row = r;
        else { r = last_row; note = " (last line with info)"; }
        if (r < 0) {
            srcP.title = "SOURCE";
            srcL.text = "[dim]" + ui::escapeRich(show_internal ? "no line info at " + strf(addr_fmt(), m->pc_addr()) + " " + fn
                                                                 : "no user code has run yet" + note) + "[/]";
            return;
        }
        const DebugInfo::Row &row = dbg.rows[r];
        std::string path;
        const std::vector<std::string> *lines = dbg.source(row.file, path);
        srcP.title = strf("SOURCE %s:%d  %s%s", base_name(path).c_str(), row.line, fn.c_str(), note.c_str());
        if (!lines) { srcL.text = "[warn]" + ui::escapeRich("source not found: " + path + "  (use -S DIR)") + "[/]"; return; }
        int iw = std::max(10, srcL.bounds.width), ih = std::max(1, srcL.bounds.height);
        std::string vars = row.line >= 1 && row.line <= (int)lines->size() ? line_vars((*lines)[row.line - 1]) : "";
        if (!vars.empty()) ih--;
        int top = std::max(1, std::min(row.line - ih / 2, (int)lines->size() - ih + 1));
        std::string s;
        for (int i = 0; i < ih; i++) {
            int ln = top + i;
            if (ln > (int)lines->size()) break;
            bool cur = ln == row.line;
            std::string t = strf("%c%5d  %s", cur ? '>' : ' ', ln, (*lines)[ln - 1].c_str());
            for (size_t k = 0; k < t.size(); k++) if (t[k] == '\t') t[k] = ' ';
            s += cur ? "[r][b]" + ui::escapeRich(pad(t, iw)) + "[/b][/r]\n" : ui::escapeRich(t) + "\n";
        }
        if (!vars.empty()) s += "[warn][b]" + ui::escapeRich(" " + vars) + "[/b][/]";
        srcL.text = s;
    }

    void update_vars() {
        double t = mono();
        watchT.rows.clear();
        for (size_t i = 0; i < watches.list.size(); i++) {
            Watch &w = watches.list[i];
            std::string txt = w.text(*m);
            double v = w.numeric() ? w.value(*m) : (double)std::hash<std::string>()(txt);
            if (!(v == w.shown) && !(std::isnan(v) && std::isnan(w.shown))) { if (!std::isnan(w.shown)) w.changed_at = t; w.shown = v; }
            bool fresh = w.changed_at >= 0 && t - w.changed_at < 1.0;
            watchT.rows.push_back({(fresh ? "● " : "  ") + w.name, strf("%04X", w.addr), WTYPE_NAME[w.eff()], txt,
                                   w.numeric() ? (w.scope ? "on" : "off") : "-"});
        }
        if (watchT.selected >= (int)watchT.rows.size()) watchT.selected = (int)watchT.rows.size() - 1;
        if (watchT.selected < 0 && !watchT.rows.empty()) watchT.selected = 0;
        varsP.title = strf("VARIABLES  %zu watched%s   w add  e edit  y type  Del remove  Enter scope", watches.list.size(),
                           dbg.objs.empty() ? "  (no .elf: watch 0xADDR)" : "");
        if (varTabs.selected == VT_LOCALS) update_locals();
        if (varTabs.selected == VT_GLOBALS) {
            globT.rows.clear();
            glob_index.clear();
            for (size_t k = 0; k < dbg.objs.size(); k++) {
                const Symbol &s = dbg.objs[k];
                if (s.addr < m->ram_start || s.addr >= m->ram_end) continue;
                globT.rows.push_back({s.name, strf(m->board.arch == ARCH_ARM ? "%08X" : "%04X", s.addr), strf("%u", s.size), var_value(s)});
                glob_index.push_back((int)k);
            }
            if (globT.rows.empty()) globT.rows.push_back({"(no symbols: load the .elf)", "", "", ""});
        }
    }

    // ---------------------------------------------------------------- locals
    // Which DWARF globals are the sketch's own: named somewhere in a user source file (cached per load).
    void classify_globals() {
        const dwarf::Info &V = dbg.vars;
        user_global.assign(V.globals.size(), 0);
        std::set<std::string> words;
        for (size_t f = 0; f < dbg.files.size(); f++) {
            if (!dbg.file_user[f]) continue;
            std::string path;
            const std::vector<std::string> *lines = dbg.source((int)f, path);
            if (!lines) continue;
            for (size_t l = 0; l < lines->size(); l++) {
                const std::string &t = (*lines)[l];
                for (size_t i = 0; i < t.size();) {
                    if (isalpha((unsigned char)t[i]) || t[i] == '_') {
                        size_t j = i;
                        while (j < t.size() && (isalnum((unsigned char)t[j]) || t[j] == '_')) j++;
                        words.insert(t.substr(i, j - i));
                        i = j;
                    } else i++;
                }
            }
        }
        for (size_t i = 0; i < V.globals.size(); i++) user_global[i] = words.count(V.globals[i].name) != 0;
    }
    dwarf::Machine dmachine() const {
        dwarf::Machine M;
        m->dwarf_state(M);
        M.have_cfa = dbg.frames.cfa(M, M.cfa);    // the call frame address (.debug_frame), ARM frame bases need it
        return M;
    }
    // One variable (and, when expanded, its members / elements) under `parent`.
    // known: per byte of `bytes`, 0 where the location gave nothing (empty: all known)
    void loc_node(ui::TreeNode &parent, const std::string &key, const std::string &name, int type, const std::vector<uint8_t> &bytes,
                  bool ok, const std::string &why, const std::string &where, double now_t, int depth = 0,
                  const std::vector<uint8_t> &known = std::vector<uint8_t>()) {
        dwarf::Info &V = dbg.vars;
        dwarf::Machine M = dmachine();
        uint32_t n = V.size_of(type);
        const uint8_t *km = known.empty() ? 0 : &known[0];
        std::string val = ok ? V.format(type, bytes.empty() ? 0 : &bytes[0], (uint32_t)bytes.size(), M, 0, km) : "<" + why + ">";
        std::map<std::string, std::string>::iterator pv = loc_prev.find(key);
        if (pv != loc_prev.end() && pv->second != val) loc_changed[key] = now_t;
        loc_prev[key] = val;
        bool fresh = loc_changed.count(key) && now_t - loc_changed[key] < 1.0;
        std::string label = name + " = " + val + "   " + V.type_name(type) + (where.empty() ? "" : "  @" + where);
        ui::TreeNode &node = parent.add(label, 0, key);
        if (!ok) node.setColor(gfx::hex(KCOL[K_DIM]));
        else if (fresh) node.setColor(gfx::hex(0xffb000));
        if (!ok || !V.aggregate(type) || depth > 6) return;
        node.expanded = loc_open.count(key) != 0;
        if (!node.expanded) { node.add("…", 0, key + "/…"); return; }
        std::vector<dwarf::Info::Child> kids = V.children(type, n);
        for (size_t i = 0; i < kids.size(); i++) {
            const dwarf::Info::Child &c = kids[i];
            uint32_t cs = V.size_of(c.type);
            std::vector<uint8_t> sub, subk;
            if (c.offset < bytes.size()) sub.assign(bytes.begin() + c.offset, bytes.begin() + std::min<size_t>(bytes.size(), c.offset + cs));
            if (c.offset < known.size()) subk.assign(known.begin() + c.offset, known.begin() + std::min<size_t>(known.size(), c.offset + cs));
            bool have = dwarf::Info::known_range(km, (uint32_t)bytes.size(), c.offset, std::max<uint32_t>(1, cs));
            if (c.member && c.member->bit_size) {
                std::string v = V.member_value(*c.member, &bytes[0], (uint32_t)bytes.size(), M, 1);
                node.add(c.name + " = " + v + "   " + V.type_name(c.type) + strf(" : %d", c.member->bit_size), 0, key + "/" + c.name);
                continue;
            }
            loc_node(node, key + "/" + c.name, c.name, c.type, sub, have, "optimized out", "", now_t, depth + 1, subk);
        }
    }
    void update_locals() {
        dwarf::Info &V = dbg.vars;
        double now_t = mono();
        std::string selkey = localsT.selectedNode() ? localsT.selectedNode()->key : "";
        localsT.select(nullptr);
        localsT.root.clear();
        loc_watch.clear();
        if (V.empty()) {
            localsT.root.leaf(dbg.loaded() ? "(no DWARF variables: build the .elf with -g)" : "(no .elf loaded: locals need its debug information)");
            return;
        }
        if (user_global.size() != V.globals.size()) classify_globals();
        dwarf::Machine M = dmachine();
        uint32_t pc = m->pc_addr();
        std::vector<int> chain = V.scope_at(pc);
        int fn = V.function_of(chain);
        std::string fname;
        std::set<std::string> in_chain;  // functions (inlined ones too) whose statics are in scope
        if (chain.empty()) {
            std::string w = dbg.where(pc);
            localsT.root.leaf("(" + strf(addr_fmt(), pc) + strf(" %s: no variable information here)", w.c_str())).setColor(gfx::hex(KCOL[K_DIM]));
        } else {
            // one group per function or inlined function, innermost first; the lexical blocks inside
            // one merge into its group (their variables first: they are the innermost)
            std::vector<int> pending;  // scope indexes whose variables go into the next group
            for (size_t ci = 0; ci < chain.size(); ci++) {
                const dwarf::Scope &sc = V.scopes[chain[ci]];
                pending.push_back(chain[ci]);
                if (sc.kind == dwarf::Scope::BLOCK && ci + 1 < chain.size()) continue;
                std::string title = (sc.name.empty() ? std::string("?") : sc.name) + "()";
                if (sc.kind == dwarf::Scope::INLINED) title += sc.call_line ? strf("  inlined at line %u", sc.call_line) : "  inlined";
                std::string gk = strf("f:%s:%zu", sc.name.c_str(), ci);
                ui::TreeNode &grp = localsT.root.add(title, 0, gk);
                grp.expanded = !loc_open.count("closed:" + gk);
                grp.setColor(gfx::hex(0x5fd7ff));
                for (size_t pi = 0; pi < pending.size(); pi++) {
                    const dwarf::Scope &vs = V.scopes[pending[pi]];
                    for (int pass = 0; pass < 2; pass++)  // parameters first
                        for (size_t k = 0; k < vs.vars.size(); k++) {
                            const dwarf::Var &v = vs.vars[k];
                            if (v.param != (pass == 0) || v.artificial || v.name.empty() || v.name.compare(0, 2, "__") == 0) continue;
                            dwarf::Location L = V.locate(v, fn, pc, M);
                            std::vector<uint8_t> b, known;
                            uint32_t n = V.size_of(v.type);
                            bool ok = dwarf::Info::read_bytes(L, n ? n : 1, M, b, &known);
                            std::string where;
                            if (L.memory()) where = strf("%04X", L.pieces[0].addr);
                            else if (ok && L.pieces[0].kind == dwarf::Piece::REG) where = strf("r%u", L.pieces[0].addr);
                            loc_node(grp, strf("v:%d:%s", pending[pi], v.name.c_str()), v.name, v.type, b, ok,
                                     L.error.empty() ? "unavailable" : L.error, where, now_t, 0, known);
                        }
                }
                pending.clear();
                if (!grp.hasChildren()) grp.label += "   (no locals)";
                if (sc.kind != dwarf::Scope::BLOCK && fname.empty()) fname = sc.name; // innermost function (inlined or not)
                in_chain.insert(sc.name);
            }
        }
        // statics of the current function, then the sketch's globals, then the rest (closed)
        ui::TreeNode *st = 0, *gl = 0, *core = 0;
        for (size_t i = 0; i < V.globals.size(); i++) {
            const dwarf::Global &g = V.globals[i];
            if (g.addr < m->ram_start || g.addr >= m->ram_end) continue;
            ui::TreeNode *into;
            if (!g.owner.empty()) {
                if (!in_chain.count(g.owner)) continue;
                if (!st) { st = &localsT.root.add("statics", 0, "statics"); st->expanded = !loc_open.count("closed:statics"); st->setColor(gfx::hex(0x5fd7ff)); }
                into = st;
            } else if (user_global[i]) {
                if (!gl) { gl = &localsT.root.add("globals", 0, "globals"); gl->expanded = !loc_open.count("closed:globals"); gl->setColor(gfx::hex(0x5fd7ff)); }
                into = gl;
            } else {
                if (!core) { core = &localsT.root.add("Arduino core / library globals", 0, "core"); core->expanded = loc_open.count("core") != 0; core->setColor(gfx::hex(KCOL[K_DIM])); }
                into = core;
                if (!core->expanded) { if (!core->hasChildren()) core->add("…", 0, "core/…"); continue; }
            }
            uint32_t n = V.size_of(g.type);
            std::vector<uint8_t> b;
            for (uint32_t k = 0; k < (n ? n : 1) && g.addr + k < m->ram_end; k++) b.push_back(m->peek(g.addr + k));
            std::string key = strf("g:%s:%s", g.owner.c_str(), g.name.c_str());
            loc_node(*into, key, g.owner.empty() ? g.name : g.owner + "()::" + g.name, g.type, b, true, "",
                     strf(m->board.arch == ARCH_ARM ? "%08X" : "%04X", g.addr), now_t);
            loc_watch[key] = g.name;
        }
        if (core) core->label = strf("Arduino core / library globals (%d)", (int)std::count_if(V.globals.begin(), V.globals.end(), [](const dwarf::Global &g) { return g.owner.empty(); }));
        if (!selkey.empty()) { ui::TreeNode *n = localsT.root.find(selkey); if (n) localsT.select(n); }
    }

    void update_pins() {
        pinsT.rows.clear();
        for (int i = 0; i < pin_rows(); i++) {
            if (i < m->board.npins) {
                const char *drv = m->ext[i] < 0 ? "-" : m->ext[i] ? "H" : "L";
                int ach = adc_of_row(i);
                std::string an = ach >= 0 ? strf("%4d %.2fV", m->adcv[ach], m->adc_volts(ach)) : "";
                pinsT.rows.push_back({m->board.pin_names[i], m->pin_port_name(i), m->pin_mode(i), strf("%d", m->level(i)), drv, an});
            } else {
                int ch = i - 14;
                pinsT.rows.push_back({strf("A%d", ch), "-", "ADC", "-", "-", strf("%4d %.2fV", m->adcv[ch], m->adc_volts(ch))});
            }
        }
        pinsT.selected = sel;
        pinsP.title = "PINS  ↑↓ ⏎ ←→";
    }

    // ------------------------------------------------------------ memory
    enum { M_FREE, M_PEAK, M_DATA, M_BSS, M_HEAP, M_STACK };
    struct MemInfo {
        int sram, data, bss, heap, stack, peak, used, avail;
        uint32_t data_lo, data_hi, bss_lo, bss_hi, heap_lo, heap_hi, sp;
        bool symbols;
    };
    MemInfo mem_info() const {
        MemInfo r;
        memset(&r, 0, sizeof r);
        uint32_t lo = m->ram_start, hi = m->ram_end;
        r.sram = (int)(hi - lo);
        r.sp = m->sp_addr();
        // the stack: from the top of SRAM down to SP (AVR: SP points at the next free byte, ARM: at the last pushed)
        uint32_t top = m->board.arch == ARCH_ARM ? hi : hi - 1;
        r.stack = r.sp < hi ? (int)(top - r.sp) : 0;
        r.peak = m->min_sp_addr() < hi ? (int)(top - m->min_sp_addr()) : 0;
        std::map<std::string, DebugInfo::Region>::const_iterator d = dbg.ram_sec.find(".data"),
            b = dbg.ram_sec.find(".bss"), n = dbg.ram_sec.find(".noinit");
        r.symbols = d != dbg.ram_sec.end() || b != dbg.ram_sec.end();
        if (r.symbols) {
            if (d != dbg.ram_sec.end()) { r.data_lo = d->second.start; r.data_hi = d->second.start + d->second.size; }
            r.bss_lo = r.bss_hi = r.data_hi;
            if (b != dbg.ram_sec.end()) { r.bss_lo = b->second.start; r.bss_hi = b->second.start + b->second.size; }
            if (n != dbg.ram_sec.end()) r.bss_hi = std::max(r.bss_hi, n->second.start + n->second.size); // .noinit counted with .bss
            std::map<std::string, uint32_t>::const_iterator hs = dbg.marks.find("__heap_start"), bv = dbg.marks.find("__brkval");
            r.heap_lo = hs != dbg.marks.end() ? hs->second : r.bss_hi;
            uint32_t brk = 0;   // __brkval (avr-libc) is 0 until the first malloc(); ARM boards: no heap mark, heap shown empty
            if (bv != dbg.marks.end() && bv->second + 1 < hi) brk = m->peek(bv->second) | m->peek(bv->second + 1) << 8;
            r.heap_hi = brk > r.heap_lo && brk < hi ? brk : r.heap_lo;
            r.data = r.data_hi - r.data_lo;
            r.bss = r.bss_hi - r.bss_lo;
            r.heap = r.heap_hi - r.heap_lo;
            r.used = r.data + r.bss + r.heap + r.stack;
            r.avail = r.sp + 1 > r.heap_hi ? (int)(r.sp + 1 - r.heap_hi) : 0; // gap between the heap and the stack
        } else {
            int used = 0;
            for (uint32_t a = lo; a < hi; a++) used += (m->is_touched(a) || a > r.sp);
            r.used = used;
            r.avail = r.sram - used;
        }
        return r;
    }
    int mem_class(uint32_t a, const MemInfo &mi) const {
        if (a > mi.sp) return M_STACK;
        if (mi.symbols) {
            if (a >= mi.data_lo && a < mi.data_hi) return M_DATA;
            if (a >= mi.bss_lo && a < mi.bss_hi) return M_BSS;
            if (a >= mi.heap_lo && a < mi.heap_hi) return M_HEAP;
        } else if (m->is_touched(a)) return M_DATA;
        return a > m->min_sp_addr() ? M_PEAK : M_FREE;
    }
    static std::string kb(int bytes) { return bytes >= 1024 && bytes % 1024 == 0 ? strf("%dK", bytes / 1024) : strf("%d", bytes); }
    void update_memory() {
        bool test = m->ram_end != m->board.ram_end || m->flash_size != m->board.flash_size;
        const int cols = std::max(8, std::min(32, memL.bounds.width - 2));
        const int rows = 2;
        int sram = (int)(m->ram_end - m->ram_start), bpc = (sram + cols * rows - 1) / (cols * rows);
        memP.title = test ? strf("MEMORY  test RAM %s ROM %s  %dB/cell", kb(sram).c_str(), kb((int)m->flash_size).c_str(), bpc)
                          : strf("MEMORY  %dB/cell", bpc);
        MemInfo mi = mem_info();
        static const int kcol[6] = {K_DIM, K_LO, K_INHI, K_IN, K_PWM, K_LO};
        std::string s = strf("[b]RAM %d B used %d free %d %d%%[/b]\n", mi.sram, mi.used, mi.avail, mi.sram ? (int)lround(100.0 * mi.used / mi.sram) : 0);
        for (int r = 0; r < rows; r++) {
            s += " ";
            for (int c = 0; c < cols; c++) {
                uint32_t a0 = m->ram_start + (uint32_t)(r * cols + c) * bpc;
                if (a0 >= m->ram_end) break;
                int cls = M_FREE;
                for (uint32_t a = a0; a < a0 + bpc && a < m->ram_end; a++) cls = std::max(cls, mem_class(a, mi));
                const char *g = cls == M_FREE ? "·" : cls == M_PEAK ? "▒" : "█";
                s += "[" + hexcol(KCOL[kcol[cls]]) + "]" + g + "[/#]";
            }
            s += "\n";
        }
        const struct { int cls; const char *g, *t; } lg[] = {{M_DATA, "█", mi.symbols ? "data" : "used"}, {M_BSS, "█", "bss"},
            {M_HEAP, "█", "heap"}, {M_STACK, "█", "stack"}, {M_PEAK, "▒", "peak"}, {M_FREE, "·", "free"}};
        s += " ";
        for (int i = 0; i < 6; i++) {
            if (!mi.symbols && (lg[i].cls == M_BSS || lg[i].cls == M_HEAP)) continue;
            s += "[" + hexcol(KCOL[kcol[lg[i].cls]]) + "]" + lg[i].g + "[/#][dim]" + lg[i].t + "[/] ";
        }
        s += "\n[dim]" + (mi.symbols ? strf(" stack %d (peak %d)  heap %d", mi.stack, mi.peak, mi.heap)
                                    : strf(" stack %d (peak %d)  no .elf", mi.stack, mi.peak)) + "[/]\n";
        // the bootloader: at the top of flash on the AVR boards, at its start on the ARM boards (the Zero's 8 KB)
        int total = (int)m->flash_size, bootb = (int)m->board.boot_bytes, maxsk = total - bootb;
        bool boot_low = m->board.arch == ARCH_ARM;
        int fw0 = boot_low ? bootb : 0;
        s += strf("[b]ROM %d/%d B %d%%  boot %s[/b]\n ", fw_size, maxsk, (int)lround(100.0 * fw_size / maxsk), kb(bootb).c_str());
        for (int c = 0; c < cols; c++) {
            int a0 = (int)((int64_t)c * total / cols);
            bool boot = boot_low ? a0 < bootb : a0 >= maxsk, used = a0 >= fw0 && a0 < fw0 + fw_size;
            s += boot ? "[" + hexcol(KCOL[K_DIM]) + "]▓[/#]" : used ? "[" + hexcol(KCOL[K_HI]) + "]█[/#]" : "[dim]·[/]";
        }
        int eu = 0, esz = 0;
        uint32_t ew = 0;
        m->eeprom_use(eu, esz, ew);
        if (esz) s += strf("\n[dim] EEPROM %d/%d B used  writes %u[/]", eu, esz, ew);
        else s += "\n[dim] no EEPROM[/]";
        memL.text = s;
    }

    void update_periph() {
        perL.text = m->periph_text();
        perL.wrap = true;
    }

    // ============================================================ the scope
    std::string chan_name(const ChanRef &c) const {
        if (c.kind == CH_PIN) return m->board.pin_names[c.idx];
        if (c.kind == CH_ADC) return strf("A%d~", c.idx);
        if (c.idx >= 0 && c.idx < (int)watches.list.size()) return var_key(watches.list[c.idx].name);
        return "?";
    }
    bool chan_analog(const ChanRef &c) const { return c.kind != CH_PIN; }
    bool chan_valid(const ChanRef &c) const {
        if (c.kind == CH_PIN) return c.idx >= 0 && c.idx < m->board.npins;
        if (c.kind == CH_ADC) return c.idx >= 0 && c.idx < m->board.nadc;
        return c.idx >= 0 && c.idx < (int)watches.list.size() && watches.list[c.idx].numeric() && watches.list[c.idx].scope;
    }
    const scope::ValueLog *chan_log(const ChanRef &c) const {
        if (c.kind == CH_ADC) return &adclog[c.idx];
        if (c.kind == CH_VAR) return &watches.list[c.idx].log;
        return 0;
    }
    // full-scale amplitude for the FFT's dB: digital 0..1 (0.5), ADC 0..VDD (VDD / 2: 2.5 V on the AVR boards,
    // 1.65 V on the 3.3 V boards), variables by type
    double chan_full(const ChanRef &c) const {
        if (c.kind == CH_PIN) return 0.5;
        if (c.kind == CH_ADC) return m->board.vdd / 2;
        return watches.list[c.idx].full_scale();
    }
    // the lanes: pins (all, or the active ones: outputs, PWM, UART and pins that changed), the ADC inputs (all, or
    // the one being converted), the watched variables shown on the scope; the selected channel always
    void build_channels() {
        chans.clear();
        for (int i = 0; i < m->board.npins; i++) {
            std::string md = m->pin_mode(i);
            bool active = all_ch || m->pcount[i] > 1 || md == "OUT" || md == "PWM" || md == "TX" || md == "RX" || m->ext[i] >= 0;
            if (active || (selc.kind == CH_PIN && selc.idx == i)) chans.push_back(ChanRef{CH_PIN, i});
        }
        for (int a = 0; a < ((m->board.nadc > 0) ? m->board.nadc : 0); a++) {
            bool active = all_ch || m->adc_channel_now() == a;
            if (active || (selc.kind == CH_ADC && selc.idx == a)) chans.push_back(ChanRef{CH_ADC, a});
        }
        for (size_t w = 0; w < watches.list.size(); w++)
            if (watches.list[w].numeric() && watches.list[w].scope) chans.push_back(ChanRef{CH_VAR, (int)w});
        if (!chan_valid(selc)) selc = ChanRef{CH_PIN, sel < m->board.npins ? sel : std::min(13, m->board.npins - 1)};
    }

    // the window [t0, t1) shown: live, panned back, held, or placed by the trigger
    void place_window(uint64_t &t0, uint64_t &t1) {
        uint64_t win = window_cycles();
        uint64_t live = m->cycles > pan ? m->cycles - pan : 0;
        trig_found = false;
        if (hold) {
            t1 = hold_t1;
        } else {
            t1 = live;
            if (trig_edge != scope::EDGE_OFF && chan_valid(selc)) {
                uint64_t after = (uint64_t)(win * (1 - trig_pos));
                uint64_t limit = live > after ? live - after : 0;
                uint64_t from = trig_mode == TM_SINGLE && single_armed ? arm_cyc : (limit > 64 * win ? limit - 64 * win : 0);
                uint64_t at = 0;
                bool ok;
                if (selc.kind == CH_PIN) ok = scope::pin_trigger(*m, selc.idx, trig_edge, from, limit, at);
                else ok = scope::log_trigger(*chan_log(selc), trig_level(selc), trig_edge, from, limit, at);
                if (ok) {
                    trig_found = true;
                    trig_at = at;
                    t1 = at + after;
                    last_trig_t1 = t1;
                    have_last_trig = true;
                    if (trig_mode == TM_SINGLE && single_armed) { single_armed = false; hold = true; hold_t1 = t1; set_msg("scope: triggered (single), h runs again"); }
                } else if (trig_mode == TM_NORMAL && have_last_trig) t1 = last_trig_t1;
                else if (trig_mode == TM_SINGLE && have_last_trig && !single_armed) t1 = last_trig_t1;
            }
        }
        t0 = t1 > win ? t1 - win : 0;
        if (t1 < win) t1 = t0 + win; // before enough history: the window starts at 0 and the future is empty
    }
    // the analog trigger level: the middle of what the channel did in the last few windows
    double trig_level(const ChanRef &c) {
        const scope::ValueLog *lg = chan_log(c);
        uint64_t win = window_cycles(), t1 = m->cycles, t0 = t1 > 4 * win ? t1 - 4 * win : 0;
        std::vector<float> x;
        scope::log_bins(*lg, t0, t1, 256, x);
        scope::Stats s = scope::stats(x, (t1 - t0) / m->f_cpu);
        return s.known ? (s.min + s.max) / 2 : 0;
    }

    void update_scope() {
        build_channels();
        uint64_t t0, t1;
        place_window(t0, t1);
        win_t0 = t0;
        win_t1 = t1;
        double secs = (t1 - t0) / m->f_cpu;
        int cols = lv.traceColumns() > 0 ? lv.traceColumns() : 100;
        // t = 0 is the trigger when there is one, else now
        double ref = (double)m->cycles;
        if (trig_edge != scope::EDGE_OFF && (trig_found || have_last_trig)) ref = t0 + trig_pos * (double)(t1 - t0);
        lv.setRange(((double)t0 - ref) / m->f_cpu, ((double)t1 - ref) / m->f_cpu);
        lv.channels.clear();
        int seli = -1;
        for (size_t k = 0; k < chans.size(); k++) {
            const ChanRef &c = chans[k];
            ui::LogicView::Channel ch(chan_name(c), chan_analog(c));
            ch.useColor = true;
            if (c.kind == CH_PIN) {
                int i = c.idx;
                ch.color = rgbof(KCOL[pin_kind(i) == K_LO ? K_HI : pin_kind(i)]);
                scope::pin_levels(*m, i, t0, t1, cols, ch.values, ch.changes);
                std::string md = m->pin_mode(i);
                if (is_uart_pin(i)) ch.info = md;
                else {
                    Pulses r = m->pulses(i, t0, std::min(t1, m->cycles));
                    ch.info = strf("%-4s %7s %3d%%", md == "IN_PU" ? "PU" : md.c_str(), scope::fmt_hz(r.freq).c_str(), (int)lround(r.duty * 100));
                }
            } else {
                const scope::ValueLog &lg = *chan_log(c);
                std::vector<float> avg;
                scope::log_bins(lg, t0, t1, cols * 2, avg, &ch.values);
                for (int b = 0; b < cols * 2; b++) // no data in the future
                    if (t0 + (uint64_t)((double)b * (t1 - t0) / (cols * 2)) > m->cycles) ch.values[b] = NAN;
                if (c.kind == CH_ADC) {
                    ch.lo = 0;
                    ch.hi = m->board.vdd;
                    ch.color = rgbof(0x40d0ff);
                    ch.info = strf("%.2fV", m->adc_volts(c.idx));
                } else {
                    const Watch &w = watches.list[c.idx];
                    ch.color = rgbof(0xffb040);
                    double v = w.value(*m);
                    ch.info = w.eff() == W_F32 ? strf("%g", v) : strf("%.0f", v);
                }
            }
            if (c == selc) seli = (int)k;
            lv.channels.push_back(ch);
        }
        lv.selected = seli;
        size_lanes();
        // cursors and the trigger mark
        lv.cursors.clear();
        Rgb warn = app.theme().warn, good = app.theme().good, bad = app.theme().bad;
        if (trig_edge != scope::EDGE_OFF && (trig_found || have_last_trig))
            lv.cursors.push_back(ui::LogicView::Cursor(lv.from + trig_pos * secs, bad, "T"));
        if (cursors_on) {
            lv.cursors.push_back(ui::LogicView::Cursor(lv.from + cur_a * secs, warn, "A"));
            lv.cursors.push_back(ui::LogicView::Cursor(lv.from + cur_b * secs, good, "B"));
        }
        analyse(t0, t1);
        update_scope_widgets(secs);
    }

    // lane heights: as tall as the rows allow (digital 1..3, analog 2..6 rows), so a few channels fill the scope
    void size_lanes() {
        int avail = lv.bounds.height - 1, nd = 0, na = 0;
        for (size_t i = 0; i < lv.channels.size(); i++) (lv.channels[i].analog ? na : nd)++;
        int dr = 1, ar = 2;
        for (int d = 3; d >= 1; d--) {
            int a = std::max(2, std::min(6, 2 * d));
            if (nd * d + na * a <= avail) { dr = d; ar = a; break; }
        }
        if (dr == 1 && na && nd + na * 3 <= avail) ar = 3;
        for (size_t i = 0; i < lv.channels.size(); i++) lv.channels[i].rows = lv.channels[i].analog ? ar : dr;
    }

    // the selected channel: its signal over the window (NFFT bins), statistics, spectrum, a waterfall row
    void analyse(uint64_t t0, uint64_t t1) {
        if (!chan_valid(selc)) { an_x.clear(); an_db.clear(); an_peak = false; return; }
        uint64_t e = std::min(t1, std::max(t0 + 1, m->cycles)); // only the part that has happened
        if (selc.kind == CH_PIN) scope::pin_duty(*m, selc.idx, t0, e, NFFT, an_x);
        else scope::log_bins(*chan_log(selc), t0, e, NFFT, an_x);
        double secs = (e - t0) / m->f_cpu;
        an_fs = NFFT / secs;
        an_stats = scope::stats(an_x, secs);
        scope::spectrum(an_x, chan_full(selc) > 0 ? chan_full(selc) : std::max(1e-9, (an_stats.max - an_stats.min) / 2), an_db);
        an_peak = scope::spectrum_peak(an_db, an_fs, an_peak_f, an_peak_db);
        if (!show_fft) return;
        if (!(wf_chan == selc) || wf_tdiv != tdiv_i) { wf.clear(); wf_chan = selc; wf_tdiv = tdiv_i; wf_last_t1 = 0; }
        if (t1 != wf_last_t1 && !an_db.empty()) {
            wf.addRow(std::vector<float>(an_db.begin(), an_db.end()));
            wf_last_t1 = t1;
        }
    }

    void update_scope_widgets(double secs) {
        std::string nm = chan_name(selc);
        // buttons
        bExpand.label = expanded ? "⤡ Restore" : "⤢ Expand";
        bExpand.active = expanded;
        bRun.label = hold ? "▶ Run" : "■ Stop";
        bRun.active = hold;
        bSingle.label = single_armed ? "Single: armed" : "Single";
        bSingle.active = single_armed;
        bTrig.label = std::string("Trig ") + scope::EDGE_NAME[trig_edge] + " " + nm;
        bTrig.active = trig_edge != scope::EDGE_OFF;
        static const char *modes[3] = {"auto", "normal", "single"};
        bMode.label = std::string("Mode ") + modes[trig_mode];
        bPos.label = strf("Pos %d%%", (int)lround(trig_pos * 100));
        bTdiv.label = fmt_time(scope::TDIV[tdiv_i]) + "/div";
        bCursors.label = "Cursors";
        bCursors.active = cursors_on;
        bFft.label = "FFT";
        bFft.active = show_fft;
        bAll.label = all_ch ? "All ch" : "Active ch";
        bAll.active = all_ch;
        bWatch.label = "+ Watch";
        std::string trig = trig_edge == scope::EDGE_OFF ? "free run"
                         : trig_found ? "trig'd" : (hold ? "held" : trig_mode == TM_AUTO ? "auto (no trigger)" : "waiting");
        scopeP.title = strf("SCOPE  %s/div  window %s  %s%s%s   ↑↓ channel  ←→ cursors  [ ] time/div  t trigger  x expand",
                            fmt_time(scope::TDIV[tdiv_i]).c_str(), fmt_time(secs).c_str(), trig.c_str(), hold ? "  STOPPED" : "",
                            pan ? ("  history -" + fmt_time(pan / m->f_cpu)).c_str() : "");
        // measurements
        meas.clear();
        meas.setKeyWidth(7);
        if (!chan_valid(selc)) { meas.add("", "select a channel"); return; }
        if (cursors_on) { // first: asked for
            meas.heading("CURSORS  " + nm);
            double ta = lv.from + cur_a * secs, tb = lv.from + cur_b * secs, dt = tb - ta;
            meas.add("A", fmt_time(ta) + "  " + value_at(cur_a), app.theme().warn);
            meas.add("B", fmt_time(tb) + "  " + value_at(cur_b), app.theme().good);
            meas.add("ΔT", fmt_time(dt) + (dt != 0 ? "  1/ΔT " + scope::fmt_hz(1 / fabs(dt)) : std::string()));
        }
        if (selc.kind == CH_PIN) pin_measures(selc.idx);
        else analog_measures();
        if (an_peak) {
            meas.heading("FFT");
            meas.add("peak", strf("%s  %.1f dB", scope::fmt_hz(an_peak_f).c_str(), an_peak_db), ui::Tone::Good);
            meas.add("res", strf("%s/bin  fs %s", scope::fmt_hz(an_fs / NFFT).c_str(), scope::fmt_hz(an_fs).c_str()));
        }
        if (trig_edge != scope::EDGE_OFF)
            meas.add("trig", strf("%s %s @%d%%%s", scope::EDGE_NAME[trig_edge], nm.c_str(), (int)lround(trig_pos * 100),
                                  selc.kind != CH_PIN ? strf(" lvl %.3g", trig_level(selc)).c_str() : ""));
        // FFT plot
        fftP.series.clear();
        fftP.markers.clear();
        if (!an_db.empty()) {
            fftP.setXRange(0, an_fs / 2);
            fftP.series.push_back(ui::Plot::Series(an_db, true));
            if (an_peak) fftP.markers.push_back(ui::Plot::Marker(an_peak_f, app.theme().warn, scope::fmt_hz(an_peak_f)));
        }
    }
    // the selected channel's value at a fraction of the window
    std::string value_at(double f) const {
        uint64_t t = win_t0 + (uint64_t)(f * (win_t1 - win_t0));
        if (t > m->cycles) return "-";
        if (selc.kind == CH_PIN) return strf("%d", m->level_at(selc.idx, t));
        double v = chan_log(selc)->at(t);
        return std::isnan(v) ? "-" : strf("%.4g", v);
    }
    void analog_measures() {
        const scope::Stats &s = an_stats;
        if (selc.kind == CH_ADC) {
            meas.heading(strf("A%d  ADC%d  0..%g V", selc.idx, selc.idx, m->board.vdd));
            meas.add("now", strf("%.3f V  (%d)", m->adc_volts(selc.idx), m->adcv[selc.idx]), ui::Tone::Good);
        } else {
            const Watch &w = watches.list[selc.idx];
            meas.heading(w.name + "  " + WTYPE_NAME[w.eff()] + strf("  @%04X", w.addr));
            meas.add("now", w.text(*m), ui::Tone::Good);
            meas.add("writes", strf("%llu logged", (unsigned long long)w.log.count));
        }
        if (!s.known) { meas.add("window", "no data"); return; }
        meas.add("min/max", strf("%.4g / %.4g", s.min, s.max));
        meas.add("p-p", strf("%.4g", s.max - s.min));
        meas.add("mean", strf("%.4g  rms %.4g", s.mean, s.rms));
        meas.add("freq", s.freq > 0 ? scope::fmt_hz(s.freq) + "  T " + fmt_time(1 / s.freq) : std::string("-"));
    }
    // the old pin detail box: level, frequency, duty, crest, edges; UART figures; the timer behind a PWM pin
    void pin_measures(int i) {
        std::string md = m->pin_mode(i);
        meas.heading(strf("%s  %s  %s", m->board.pin_names[i], m->pin_port_name(i).c_str(), md.c_str()));
        uint64_t t0 = win_t0, tend = std::min(win_t1, m->cycles);
        Pulses r = m->pulses(i, t0, tend);
        double win = (tend > t0 ? tend - t0 : 0) / m->f_cpu;
        bool uart = is_uart_pin(i);
        meas.add("level", strf("%d  %s", m->level(i), uart ? (md == "TX" ? "UART TX" : "UART RX")
                                         : m->is_output(i) ? "output" : m->ext[i] >= 0 ? "input, driven" : "input"), ui::Tone::Good);
        // the chip's own rows: the port and UART figures first, the hardware behind the pin (a timer) last
        std::vector<PinRow> rows;
        m->pin_detail(i, rows);
        for (size_t k = 0; k < rows.size(); k++)
            if (!rows[k].hw) meas.add(rows[k].key, rows[k].value);
        if (!uart) {
            meas.add("freq", r.freq > 0 ? strf("%.2f Hz  T %s", r.freq, fmt_time(r.period).c_str()) : std::string("- (under 2 periods)"));
            meas.add("duty", strf("%.1f %%", r.duty * 100));
            double dev = std::max(r.hi_max - r.hi_avg, r.hi_avg - r.hi_min);
            meas.add("crest", r.highs ? fmt_time(r.hi_avg) + " avg" + (dev > r.hi_avg * 0.01 ? " ±" + fmt_time(dev) : std::string("")) : std::string("-"));
            meas.add("low", r.lows ? fmt_time(r.lo_avg) + " avg" : "-");
        }
        meas.add("edges", strf("%d↑ %d↓  last %s", r.rises, r.falls,
                               r.last_edge ? (fmt_time((m->cycles - r.last_edge) / m->f_cpu) + " ago").c_str() : ("none in " + fmt_time(win)).c_str()));
        for (size_t k = 0; k < rows.size(); k++)
            if (rows[k].hw) meas.add(rows[k].key, rows[k].value, ui::Tone::Warn);
    }

    void update_status() {
        status.clear();
        const char *keys[][2] = {{"SPC", "run"}, {"s", "step"}, {"r", "reset"}, {"b", "break"}, {"w", "watch"}, {"x", "scope⤢"},
                                 {"t", "trig"}, {"[]", "t/div"}, {"u", "cursors"}, {"z", "FFT"}, {"TAB", "focus"}, {"i", "serial"},
                                 {"?", "keys"}, {"q", "quit"}};
        std::string s;
        for (size_t i = 0; i < sizeof keys / sizeof keys[0]; i++) s += strf(" %s %s ", keys[i][0], keys[i][1]);
        status.addRight(s);
        SerialInfo con = console();
        serialP.title = strf("%s  %.0f baud  TX %llu  RX %llu%s", con.name == "Serial" ? "SERIAL" : con.name.c_str(), ram_baud(),
                             (unsigned long long)con.txn, (unsigned long long)con.rxn,
                             ptyname.empty() ? "" : ("  pty " + ptyname).c_str());
    }

    // -------------------------------------------------------------- input
    void key_s() {
        double t = mono();
        s_gap2 = s_gap1;
        s_gap1 = s_last >= 0 ? t - s_last : 1;
        s_last = t;
        if (s_block) return;                                          // stopped at a breakpoint: wait for the release
        if (s_hold || (s_gap1 < HOLD_GAP && s_gap2 < HOLD_GAP)) {     // auto-repeat: the key is held down
            s_hold = true;
            m->paused = false;
            return;
        }
        m->paused = true;                                              // a tap: one instruction
        m->step();
    }

    // --------------------------------------------------------------- loops
    // One slice of real time: run the emulator for dt (at the current speed) for at most ~30 ms.
    void emulate(double dt) {
        if (m->paused) return;
        double sp = run_speed();
        uint64_t target = sp > 0 ? m->cycles + (uint64_t)(dt * m->f_cpu * sp) : UINT64_MAX;
        double deadline = mono() + 0.03;
        while (m->cycles < target && !m->paused && mono() < deadline)
            m->run_until(std::min(target, m->cycles + 50000));
    }
    void housekeeping() {
        if (s_hold && m->paused) { s_hold = false; s_block = true; } // a breakpoint stopped the held run
        if (!m->event.empty()) { set_msg(m->event, ui::Tone::Warn); m->event.clear(); }
        drain_tx();
        pty_poll();
        if (now - rate_t >= 0.5) {
            rate = m->cycles >= rate_c ? (m->cycles - rate_c) / (now - rate_t) : 0;
            rate_t = now;
            rate_c = m->cycles;
        }
    }
    int run_tui() {
        gfx::terminal::Session session;
        session.enableMouse(true);
        pty_open();
        double last = mono(), lastdraw = 0;
        rate_t = last;
        rate_c = m->cycles;
        std::string out;
        while (!quit && !app.quitting() && !gfx::terminal::Session::interrupted()) {
            now = mono();
            double dt = std::min(now - last, 0.1);
            last = now;
            emulate(dt);
            housekeeping();
            if (now - lastdraw >= 1.0 / 30) {
                update();
                out.clear();
                app.frame(out);
                session.write(out);
                lastdraw = now;
            }
            ui::Event e;
            if (session.readEvent(e, 10)) {
                app.dispatch(e);
                while (session.readEvent(e, 0)) app.dispatch(e);
            }
            // after reading every queued key, so repeats waiting in the buffer don't look like a release
            if ((s_hold || s_block) && mono() - s_last > release_gap()) { // 's' released
                if (s_hold) m->paused = true;
                s_hold = s_block = false;
            }
        }
        return 0;
    }

    // headless: run N simulated seconds as fast as possible, serial -> stdout
    int run_headless(double secs, const std::string &inject) {
        headless = true;
        if (!inject.empty()) send_serial(inject);
        uint64_t end = (uint64_t)(secs * m->f_cpu);
        double t0 = mono();
        while (m->cycles < end && !m->paused) { m->run_until(std::min(end, m->cycles + 100000)); now = mono(); drain_tx(); }
        drain_tx();
        print_stats(mono() - t0);
        return 0;
    }

    void print_stats(double el) {
        fprintf(stderr, "\n--- arduinoemu: %.3f s simulated in %.3f s (%.1fx realtime), %llu instructions\n",
                m->cycles / m->f_cpu, el, el > 0 ? m->cycles / m->f_cpu / el : 0.0, (unsigned long long)m->instrs);
        if (!m->event.empty()) fprintf(stderr, "--- %s\n", m->event.c_str());
        MemInfo mi = mem_info();
        fprintf(stderr, "--- memory: RAM %d B, used %d, free %d, stack %d (peak %d)%s; ROM %d of %d B\n", mi.sram, mi.used,
                mi.avail, mi.stack, mi.peak, mi.symbols ? strf(", data %d, bss %d, heap %d", mi.data, mi.bss, mi.heap).c_str() : "",
                fw_size, (int)(m->flash_size - m->board.boot_bytes));
        fprintf(stderr, "--- pins:");
        for (int i = 0; i < m->board.npins; i++) {
            double f = 0, d = 0;
            uint64_t win = (uint64_t)(m->f_cpu / 10);
            m->measure(i, m->cycles > win ? m->cycles - win : 0, m->cycles, f, d);
            fprintf(stderr, " %s=%d%s", m->board.pin_names[i], m->level(i), f > 0 ? strf("(%.0fHz,%d%%)", f, (int)lround(d * 100)).c_str() : "");
        }
        fprintf(stderr, "\n");
    }

    // serial only, no TUI: real-time run, UART TX -> stdout, stdin -> UART RX, until Ctrl-C
    // (or SECS simulated seconds, or a breakpoint). speed 0 = as fast as possible.
    static volatile sig_atomic_t &stop_req() { static volatile sig_atomic_t s = 0; return s; }
    static void on_sigint(int) { stop_req() = 1; }
    int run_serial(double secs, double speed, const std::string &inject) {
        headless = true;
        stop_req() = 0;
        signal(SIGINT, on_sigint);
        signal(SIGTERM, on_sigint);
        if (!inject.empty()) send_serial(inject);
        uint64_t end = secs > 0 ? (uint64_t)(secs * m->f_cpu) : UINT64_MAX;
        bool in_open = true;
        double t0 = mono(), last = t0;
        while (!stop_req() && m->cycles < end && !m->paused) {
            now = mono();
            double dt = std::min(now - last, 0.1);
            last = now;
            uint64_t target = speed > 0 ? m->cycles + (uint64_t)(dt * m->f_cpu * speed) : m->cycles + 400000;
            m->run_until(std::min(end, target));
            drain_tx();
            if (in_open) { // stdin -> RX
                pollfd pfd = {0, POLLIN, 0};
                if (poll(&pfd, 1, 0) > 0) {
                    char b[256];
                    ssize_t n = read(0, b, sizeof b);
                    if (n > 0) send_serial(std::string(b, n));
                    else in_open = false; // EOF: keep running, stop reading
                }
            }
            if (speed > 0) usleep(2000);
        }
        drain_tx();
        print_stats(mono() - t0);
        return 0;
    }
};
// (C++11: constexpr static members that std::max / std::min take by reference need a definition)
constexpr double Debugger::HOLD_GAP, Debugger::RELEASE_MIN, Debugger::RELEASE_MAX;
const int Debugger::NFFT;

#endif
