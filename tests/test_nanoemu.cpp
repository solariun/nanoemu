// nanoemu self-test: the scope's signal side (value logs, binning, FFT, triggers, statistics), the watched
// variables (parsing, types, the write hook, writes from the UI), and the Graphicx debugger run offscreen
// (TestScreen): the board menu (Nano / Mega / ATtiny2313), the Locals view (DWARF), the panels, the scope's expand toggle, the selected channel's FFT and waterfall (a digital pin
// and a variable), triggers and cursors, the variable viewer. Prints PASS / FAIL per check, returns nonzero
// on failure. Run from the repository root (it loads examples/demo/demo.elf):
//
//     make test
//     NANOEMU_SHOTS=/some/dir ./bin/test_nanoemu   # also saves screenshots of the UI as PNG
#include "../src/emu.h"
#include "../src/scope.h"
#include "../src/watch.h"
#include "../src/debugger.h"

static int checks = 0, failures = 0;

static void check(bool ok, const std::string &what, const std::string &detail = std::string()) {
    checks++;
    if (!ok) failures++;
    printf("%s  %s%s%s\n", ok ? "PASS" : "FAIL", what.c_str(), detail.empty() ? "" : "  -- ", detail.c_str());
}

static const char *DEMO = "examples/demo/demo.elf";

static void shot(ui::App &app, const char *name) {
    const char *dir = getenv("NANOEMU_SHOTS");
    if (!dir) return;
    std::string err;
    if (!ui::saveScreenshot(app, std::string(dir) + "/" + name + ".png", err)) printf("note: %s\n", err.c_str());
}

// ------------------------------------------------------------------- signal side
static void test_value_log() {
    scope::ValueLog lg(4);
    check(std::isnan(lg.at(100)), "log: empty is unknown");
    lg.push(10, 1);
    lg.push(10, 2); // same cycle: replaced
    lg.push(20, 2); // same value: nothing new
    lg.push(30, 5);
    check(lg.count == 2 && lg.at(15) == 2 && lg.at(30) == 5 && lg.at(1000) == 5 && std::isnan(lg.at(5)),
          "log: steps, same-cycle replace, equal values merged", strf("count %llu", (unsigned long long)lg.count));
    for (int i = 0; i < 10; i++) lg.push(100 + i * 10, i);
    check(lg.count == 12 && std::isnan(lg.at(150)) && lg.at(175) == 7 && lg.at(500) == 9, "log: ring keeps the newest, older is unknown");
    std::vector<float> avg, start;
    scope::ValueLog s;
    s.push(0, 0);
    s.push(500, 1);
    scope::log_bins(s, 0, 1000, 2, avg, &start);
    check(avg.size() == 2 && avg[0] == 0 && avg[1] == 1 && start[1] == 1, "bins: a step at the middle");
    scope::log_bins(s, 250, 750, 1, avg);
    check(fabs(avg[0] - 0.5) < 1e-6, "bins: the time average across a step", strf("%g", avg[0]));
}

static void test_fft() {
    const int n = 1024;
    std::vector<float> x(n);
    for (int i = 0; i < n; i++) x[i] = (float)(3 + 2 * sin(2 * M_PI * 64 * i / n)); // amplitude 2 at bin 64, offset 3
    std::vector<double> db;
    scope::spectrum(x, 2, db);
    double f, lvl;
    bool ok = scope::spectrum_peak(db, 1024.0, f, lvl);
    check(ok && fabs(f - 64) < 0.01 && fabs(lvl) < 0.2, "fft: a full-scale sine reads 0 dB at its frequency (DC removed)",
          strf("%g Hz %g dB", f, lvl));
    check(db[0] < -60, "fft: the mean is removed", strf("%g dB", db[0]));
    for (int i = 0; i < n; i++) x[i] = (float)sin(2 * M_PI * 100.5 * i / n);
    scope::spectrum(x, 1, db);
    scope::spectrum_peak(db, 1024.0, f, lvl);
    check(fabs(f - 100.5) < 0.1, "fft: the peak between two bins is interpolated", strf("%g", f));
    for (int i = 0; i < n; i++) x[i] = (i / 8) % 2 ? 1.f : 0.f; // a 0/1 square wave, period 16 samples
    scope::spectrum(x, 0.5, db);
    scope::spectrum_peak(db, 1024.0, f, lvl);
    check(fabs(f - 64) < 0.5 && fabs(lvl - 2.1) < 0.5, "fft: a 0/1 square wave's fundamental is 4/pi of full scale (+2.1 dB)",
          strf("%g Hz %g dB", f, lvl));
    check(db[64 * 3] > -20 && db[64 * 2] < -60, "fft: odd harmonics only");
    std::vector<float> bad(1000, 1.f);
    scope::spectrum(bad, 1, db);
    check(db.empty(), "fft: refuses a length that is not a power of two");
    scope::Stats st = scope::stats(x, 1.0);
    check(st.min == 0 && st.max == 1 && fabs(st.mean - 0.5) < 1e-9 && fabs(st.freq - 64) < 1, "stats: min max mean and frequency",
          strf("%g", st.freq));
}

static void test_log_trigger() {
    scope::ValueLog lg;
    lg.push(100, 0);
    lg.push(200, 10);
    lg.push(300, 0);
    lg.push(400, 10);
    uint64_t at = 0;
    check(scope::log_trigger(lg, 5, scope::EDGE_RISE, 0, 1000, at) && at == 400, "trigger: latest rising crossing");
    check(scope::log_trigger(lg, 5, scope::EDGE_FALL, 0, 1000, at) && at == 300, "trigger: latest falling crossing");
    check(scope::log_trigger(lg, 5, scope::EDGE_RISE, 0, 399, at) && at == 200, "trigger: before a limit");
    check(!scope::log_trigger(lg, 5, scope::EDGE_RISE, 250, 399, at), "trigger: none after `from`");
    check(!scope::log_trigger(lg, 50, scope::EDGE_BOTH, 0, 1000, at), "trigger: level never crossed");
}

// a Nano running the demo sketch for `secs`
static void run(Nano &m, double secs) { m.run_until(m.cycles + (uint64_t)(secs * F_CPU)); }

static void test_pins() {
    static Nano m;
    DebugInfo dbg;
    std::string err;
    int size;
    check(m.load(DEMO, err, size), "demo firmware loads", err);
    m.reset(0x01, true);
    run(m, 0.3);
    // D6: analogWrite(6, 64) on Timer0 fast PWM: 976.6 Hz, 25 %
    uint64_t t1 = m.cycles, t0 = t1 - (uint64_t)(0.01 * F_CPU);
    std::vector<float> duty, lvl;
    std::vector<uint16_t> ch;
    scope::pin_duty(m, 6, t0, t1, 1024, duty);
    double sum = 0;
    for (size_t i = 0; i < duty.size(); i++) sum += duty[i];
    check(fabs(sum / 1024 - 0.25) < 0.01, "pin duty: D6 averages 25 %", strf("%g", sum / 1024));
    scope::pin_levels(m, 6, t0, t1, 100, lvl, ch);
    int changes = 0;
    for (size_t i = 0; i < ch.size(); i++) changes += ch[i];
    check(changes >= 18 && changes <= 21, "pin levels: ~19.5 edges of a 977 Hz PWM in 10 ms", strf("%d", changes));
    scope::Stats st = scope::stats(duty, 0.01);
    std::vector<double> db;
    scope::spectrum(duty, 0.5, db);
    double f, l;
    scope::spectrum_peak(db, 1024 / 0.01, f, l);
    check(fabs(f - 976.6) < 60, "pin FFT: D6's fundamental near 976.6 Hz", strf("%g Hz %g dB", f, l));
    (void)st;
    uint64_t at = 0;
    check(scope::pin_trigger(m, 6, scope::EDGE_RISE, t0, t1, at) && m.level_at(6, at) == 1 && m.level_at(6, at - 1) == 0,
          "pin trigger: a rising edge of D6");
    check(scope::pin_trigger(m, 6, scope::EDGE_FALL, t0, t1, at) && m.level_at(6, at) == 0 && m.level_at(6, at - 1) == 1,
          "pin trigger: a falling edge of D6");
    check(!scope::pin_trigger(m, 7, scope::EDGE_BOTH, t0, t1, at), "pin trigger: an idle pin has none");
    // the window reaching into the future: no data there
    scope::pin_levels(m, 6, t1 - 1000, t1 + 1000, 10, lvl, ch);
    check(!std::isnan(lvl[2]) && std::isnan(lvl[8]), "pin levels: nothing after now");
}

// ----------------------------------------------------------------------- watches
static void test_watches() {
    static Nano m;
    DebugInfo dbg;
    std::string err;
    int size;
    m.load(DEMO, err, size);
    m.reset(0x01, true);
    check(dbg.load(DEMO, err), "demo .elf symbols", err);
    Watch w;
    check(parse_watch("presses", dbg, w, err) && w.size == 4 && w.eff() == W_U32 && w.addr >= 0x100, "watch: a global by name", err);
    check(parse_watch("fade", dbg, w, err) && w.name == "loop::fade" && w.size == 1, "watch: a function's static by its short name", err);
    check(parse_watch("loop::fade:i8", dbg, w, err) && w.type == W_I8, "watch: full name and a type", err);
    check(parse_watch("0x1c5:u16", dbg, w, err) && w.addr == 0x1c5 && w.width() == 2, "watch: an address with a type", err);
    check(parse_watch("0x200:6", dbg, w, err) && w.size == 6 && w.eff() == W_HEX, "watch: an address with a byte count is hex", err);
    check(!parse_watch("nosuchvar", dbg, w, err), "watch: an unknown name is refused", err);
    check(!parse_watch("0x50", dbg, w, err), "watch: an I/O address is refused", err);
    check(!parse_watch("presses:q7", dbg, w, err), "watch: an unknown type is refused", err);

    Watches ws;
    ws.attach(m);
    parse_watch("presses", dbg, w, err);
    ws.add(w);
    parse_watch("fade", dbg, w, err);
    ws.add(w);
    run(m, 0.05);
    uint64_t fades = ws.list[1].log.count;
    check(fades > 5, "watch hook: fade's writes logged while the sketch runs", strf("%llu", (unsigned long long)fades));
    // INT0 on D2 (FALLING, pull-up): drive it low to press the button
    uint64_t before = ws.list[0].log.count;
    m.ext[2] = 0;
    m.pins_changed();
    run(m, 0.01);
    m.ext[2] = -1;
    m.pins_changed();
    run(m, 0.01);
    check(ws.list[0].value(m) == 1 && ws.list[0].log.count > before && ws.list[0].log.last() == 1,
          "watch hook: presses++ from the INT0 interrupt is logged", strf("%g", ws.list[0].value(m)));
    check(ws.list[0].text(m) == "1  0x00000001", "watch: text with hex", ws.list[0].text(m));
    check(write_watch(m, ws.list[0], "0x10", err) && ws.list[0].value(m) == 16, "watch: write a value from the UI", err);
    Watch f;
    parse_watch("0x300:float", dbg, f, err);
    check(write_watch(m, f, "1.5", err) && f.value(m) == 1.5 && f.text(m) == "1.5", "watch: float write and read");
    Watch s;
    parse_watch("0x310:str", dbg, s, err);
    s.size = 8;
    write_watch(m, s, "hi", err);
    check(s.text(m) == "\"hi\"", "watch: a string", s.text(m));
    Watch i8;
    parse_watch("0x320:i8", dbg, i8, err);
    write_watch(m, i8, "-3", err);
    check(i8.value(m) == -3, "watch: a signed byte");
    ws.remove(0);
    check(ws.list.size() == 1 && !m.wmark[0x1c5], "watch: removing unmarks its bytes");
}

// ---------------------------------------------------------------------- the UI
static void frame(Debugger &d, ui::TestScreen &s) {
    d.update();
    s.frame();
    d.update(); // (widgets sized by the layout of the frame before)
    s.frame();
}

static void walk(ui::TreeNode &n, std::vector<ui::TreeNode *> &out) {
    for (size_t i = 0; i < n.count(); i++) { out.push_back(&n.child(i)); walk(n.child(i), out); }
}
static std::vector<ui::TreeNode *> all_nodes(ui::TreeNode &root) {
    std::vector<ui::TreeNode *> v;
    walk(root, v);
    return v;
}
static bool tree_has(ui::TreeNode &root, const std::string &text) {
    for (ui::TreeNode *n : all_nodes(root)) if (n->label.find(text) != std::string::npos) return true;
    return false;
}
static std::string tree_text(ui::TreeNode &root) {
    std::string s;
    for (ui::TreeNode *n : all_nodes(root)) s += n->label + " | ";
    return s.substr(0, 600);
}

// ------------------------------------------------------------------- other chips
static void test_mcus() {
    // ATtiny2313 (Alissa Fujimoto's port): the example's UART greeting at 9600 baud and the port pattern
    check(elf_mcu("examples/attiny2313/tiny.elf") == MCU_ATTINY2313 && elf_mcu("examples/mega/mega.elf") == MCU_ATMEGA2560 &&
              elf_mcu(DEMO) == MCU_ATMEGA328P, "mcu: the .elf's architecture picks the chip");
    set_mcu(MCU_ATTINY2313);
    {
        static Nano t;
        t = Nano();
        std::string err;
        int size = 0;
        check(t.load("examples/attiny2313/tiny.elf", err, size), "tiny2313: load", err);
        run(t, 0.35);
        check(t.txout.find("Hello from ATtiny2313!") != std::string::npos && t.txout.find("Tick") != std::string::npos,
              "tiny2313: USART output", t.txout.substr(0, 60));
        check(mcu->npins == 18 && std::fabs(t.baud() - 9615) < 5, "tiny2313: 18 pins, 9600 baud", strf("%g", t.baud()));
        check(t.level(7) + t.level(8) == 1, "tiny2313: port B pattern on D7/D8 (PB0/PB1)");
        F_CPU = 20e6; // --freq: the same UBRR is faster with a faster clock
        check(std::fabs(t.baud() - 12019) < 5, "--freq: the clock scales the baud rate", strf("%g", t.baud()));
        F_CPU = 16e6;
    }
    // Arduino Mega 2560
    set_mcu(MCU_ATMEGA2560);
    {
        static Nano g;
        g = Nano();
        std::string err;
        int size = 0;
        check(g.load("examples/mega/mega.elf", err, size) && size > 65536, "mega: load a 96 KB image", err);
        g.adcv[8] = 1023; // A8 at 5 V (ADC8: MUX5)
        run(g, 0.3);
        check(g.txout.find("far table sum = 44") != std::string::npos, "mega: ELPM reads past 64 KB (pgm_read_byte_far)", g.txout.substr(0, 80));
        check(g.txout.find("\n46") != std::string::npos || g.txout.find("46\r") != std::string::npos, "mega: RAMPZ:Z for a far table");
        check(g.txout.find("A8=5.00V") != std::string::npos, "mega: ADC8..15 through MUX5", g.txout.substr(g.txout.size() > 120 ? g.txout.size() - 120 : 0));
        double f, du;
        g.measure(5, g.cycles - 1600000, g.cycles, f, du);
        check(std::fabs(f - 490) < 10, "mega: Timer3 PWM on D5", strf("%g Hz", f));
        g.measure(46, g.cycles - 1600000, g.cycles, f, du);
        check(std::fabs(f - 490) < 10 && std::fabs(du - 0.75) < 0.02, "mega: Timer5 PWM on D46 (75 %)", strf("%g Hz %g", f, du));
        // INT4 on D2 and INT0 on D21: press each (pull-up, falling edge)
        g.ext[2] = 0; g.pins_changed(); run(g, 0.01); g.ext[2] = -1; g.pins_changed();
        g.ext[21] = 0; g.pins_changed(); run(g, 0.01); g.ext[21] = -1; g.pins_changed();
        g.ext[21] = 0; g.pins_changed(); run(g, 0.01); g.ext[21] = -1; g.pins_changed();
        run(g, 0.3);
        check(g.txout.find("D2=1 D21=2") != std::string::npos, "mega: INT4 (D2) and INT0 (D21)", g.txout.substr(g.txout.size() > 80 ? g.txout.size() - 80 : 0));
        check(g.level(22) + g.level(23) + g.level(24) + g.level(25) + g.level(26) + g.level(27) + g.level(28) + g.level(29) == 1,
              "mega: port A running light (D22..D29)");
    }
    set_mcu(MCU_ATMEGA328P);
}

static void test_ui() {
    static Debugger d;
    check(d.load(DEMO), "UI: load the demo", d.msg);
    d.m.run_until((uint64_t)(0.25 * F_CPU));
    d.drain_tx();
    ui::TestScreen screen(d.app, 180, 50);
    frame(d, screen);
    std::string t = screen.text();
    check(screen.contains("CPU") && screen.contains("REGISTERS") && screen.contains("ARDUINO NANO") && screen.contains("PINS") &&
              screen.contains("MEMORY") && screen.contains("PERIPHERALS") && screen.contains("VARIABLES") && screen.contains("SERIAL"),
          "UI: every panel is shown");
    check(screen.contains("SCOPE") && screen.contains("⤢ Expand") && screen.contains("FFT"), "UI: the scope with its buttons");
    check(screen.contains("ATMEGA328P") && screen.contains("D12"), "UI: the board picture");
    check(screen.contains("SOURCE demo.ino"), "UI: the source panel (the .elf has lines)");
    check(screen.contains("nanoemu demo"), "UI: serial text in the console");
    int x, y;
    check(screen.find("ATMEGA328P", x, y) && screen.at(x, y).bg == gfx::hex(C_CHIP), "UI: the board's chip has its background colour");
    shot(d.app, "normal");

    // select D6 (PWM 25 %): its lane, FFT peak near 977 Hz, a waterfall
    d.select_pin(6);
    frame(d, screen);
    int seli = d.lv.selected;
    check(seli >= 0 && d.lv.channels[seli].name == "D6", "scope: D6 selected in the lanes");
    check(d.an_peak && fabs(d.an_peak_f - 976.6) < 60, "scope: the selected pin's FFT peak", strf("%g Hz", d.an_peak_f));
    check(screen.contains("FFT") && screen.contains("peak"), "scope: measurements show the FFT peak");
    for (int i = 0; i < 4; i++) { d.m.run_until(d.m.cycles + 80000); frame(d, screen); }
    check(d.wf.history().height() > 0 && !d.wf.history().empty(), "scope: the waterfall gets rows");
    check(screen.contains("duty") && screen.contains("expect"), "scope: the pin's measurements (duty, timer)");

    // expand and restore with the button and the key
    check(screen.clickText("⤢ Expand"), "scope: the Expand button is clickable");
    frame(d, screen);
    check(d.expanded && !screen.contains("REGISTERS") && screen.contains("⤡ Restore"), "scope: expanded takes the whole body");
    int lanesExpanded = d.lv.bounds.height;
    shot(d.app, "expanded");
    screen.type("x");
    frame(d, screen);
    check(!d.expanded && screen.contains("REGISTERS") && d.lv.bounds.height < lanesExpanded, "scope: x restores it",
          strf("%d < %d", d.lv.bounds.height, lanesExpanded));

    // trigger on D6 rising: the window placed on an edge, t = 0 at the trigger
    screen.type("t");
    frame(d, screen);
    check(d.trig_edge == scope::EDGE_RISE && d.trig_found && d.m.level_at(6, d.trig_at) == 1 && d.m.level_at(6, d.trig_at - 1) == 0,
          "scope: rising-edge trigger found on the selected pin");
    check(d.lv.from < 0 && d.lv.to > 0 && fabs(d.lv.from / (d.lv.to - d.lv.from) + d.trig_pos) < 1e-6, "scope: t = 0 is the trigger");
    screen.type("t");
    screen.type("t");
    screen.type("t");
    check(d.trig_edge == scope::EDGE_OFF, "scope: t cycles back to off");

    // time/div
    int td = d.tdiv_i;
    screen.type("]");
    check(d.tdiv_i == td + 1, "scope: ] lengthens the time/div");
    screen.type("[");
    // cursors with the arrow keys on the focused scope
    d.app.focus(d.lv);
    screen.key(gfx::terminal::KeyRight);
    frame(d, screen);
    bool dt = false;
    for (size_t i = 0; i < d.meas.entries.size(); i++) dt |= d.meas.entries[i].key == "ΔT";
    check(d.cursors_on && d.lv.cursors.size() == 2 && dt && screen.contains("CURSORS"), "scope: ← → turn the cursors on and show ΔT");
    screen.key(gfx::terminal::KeyRight, true);
    check(d.cur_b > 0.7, "scope: Shift+→ moves cursor B");
    // hold
    screen.type("h");
    uint64_t held = d.win_t1;
    d.m.run_until(d.m.cycles + 100000);
    frame(d, screen);
    check(d.hold && d.win_t1 == held && screen.contains("STOPPED"), "scope: h stops the display");
    screen.type("h");
    frame(d, screen);
    check(!d.hold && d.win_t1 > held, "scope: h runs it again");

    // the variable viewer: watch presses and fade, press the button, see the values and the lane
    check(d.add_watch("presses") && d.add_watch("fade"), "vars: watch two variables", d.msg);
    frame(d, screen);
    check(screen.contains("loop::fade") && screen.contains("presses"), "vars: the watch table lists them");
    d.m.ext[2] = 0;
    d.m.pins_changed();
    d.m.run_until(d.m.cycles + 160000);
    d.m.ext[2] = -1;
    d.m.pins_changed();
    d.m.run_until(d.m.cycles + 160000);
    frame(d, screen);
    check(d.watchT.rows[0][3] == "1  0x00000001" && screen.contains("presses"), "vars: presses shows the press", d.watchT.rows[0][3]);
    bool lane = false;
    for (size_t i = 0; i < d.lv.channels.size(); i++) lane |= d.lv.channels[i].name == "fade" && d.lv.channels[i].analog;
    check(lane, "vars: a watched variable is an analog scope lane");
    // select fade: its FFT and stats come from the logged writes
    d.selc = Debugger::ChanRef{Debugger::CH_VAR, 1};
    d.tdiv_i = 15; // 100 ms/div: a second of the fade ramp
    d.m.run_until(d.m.cycles + (uint64_t)(3 * F_CPU));
    frame(d, screen);
    check(d.an_stats.known > 0 && d.an_stats.max > d.an_stats.min, "vars: the selected variable's statistics", strf("%g..%g", d.an_stats.min, d.an_stats.max));
    check(!d.an_db.empty() && screen.contains("writes"), "vars: the variable's spectrum and measurements");
    shot(d.app, "variable");
    // trigger on the variable (a level crossing)
    d.trig_edge = scope::EDGE_RISE;
    frame(d, screen);
    check(d.trig_found, "vars: a level trigger on the variable");
    d.trig_edge = scope::EDGE_OFF;
    // the type and removing
    d.watchT.selected = 1;
    d.cycle_type();
    check(d.watches.list[1].type == W_U8, "vars: y cycles the type");
    d.remove_watch();
    frame(d, screen);
    check(d.watches.list.size() == 1 && d.watchT.rows.size() == 1 && d.watchT.rows[0][0].find("presses") != std::string::npos, "vars: Del removes the watch");
    // globals tab lists every SRAM symbol
    d.varTabs.selected = Debugger::VT_GLOBALS;
    d.relayout();
    frame(d, screen);
    bool tm = false;
    for (size_t i = 0; i < d.globT.rows.size(); i++) tm |= d.globT.rows[i][0] == "timer0_millis";
    check(tm && screen.contains("Globals"), "vars: the Globals tab lists the .elf's variables");
    d.globT.onActivate(0);
    check(d.watches.list.size() == 2, "vars: Enter on a global watches it");
    // ADC: an analog channel for A0 follows the voltage set from the UI
    d.all_ch = true;
    d.select_pin(14 + 6); // A6 (ADC only)
    d.set_adc(6, 1023);
    d.m.run_until(d.m.cycles + 20000);
    frame(d, screen);
    check(d.selc.kind == Debugger::CH_ADC && d.an_stats.max > 4.9, "scope: an ADC channel in volts", strf("%g", d.an_stats.max));
    // a single capture on D6
    d.all_ch = false;
    d.select_pin(6);
    d.tdiv_i = 8;
    screen.type("o");
    frame(d, screen);
    check(d.single_armed && !d.hold, "scope: o arms a single capture");
    d.m.run_until(d.m.cycles + 200000);
    frame(d, screen);
    check(d.hold && !d.single_armed && d.have_last_trig && d.trig_at > d.arm_cyc && d.m.level_at(6, d.trig_at) == 1,
          "scope: the single capture freezes on a trigger after it was armed");
    // narrow terminal: still draws
    screen.resize(110, 34);
    frame(d, screen);
    check(screen.contains("SCOPE"), "UI: 110x34 still shows the scope");
    screen.resize(180, 50);

    // ---- Locals: the variables in scope at a breakpoint (DWARF)
    d.varTabs.selected = Debugger::VT_LOCALS;
    d.relayout();
    d.toggle_breakpoint("analogWrite");
    d.m.paused = false;
    d.m.run_until(d.m.cycles + (uint64_t)(0.5 * F_CPU));
    frame(d, screen);
    check(d.m.paused && screen.contains("analogWrite()"), "locals: the function at the breakpoint", d.m.event);
    check(tree_has(d.localsT.root, "pin = 3"), "locals: a parameter in a register (analogWrite's pin)", tree_text(d.localsT.root));
    check(tree_has(d.localsT.root, "presses = ") && tree_has(d.localsT.root, "globals"), "locals: the sketch's globals");
    check(tree_has(d.localsT.root, "Arduino core"), "locals: the core's globals in their own (closed) group");
    d.toggle_breakpoint("analogWrite");
    shot(d.app, "locals");

    // ---- the Board menu: switch to the Mega and stop in loop() with two struct locals
    d.switch_board(MCU_ATMEGA2560);
    check(mcu->type == MCU_ATMEGA2560 && d.m.flash.size() == 131072, "board: the Board menu switches to the Mega");
    check(d.load("examples/mega/mega.elf"), "board: load the Mega example", d.msg);
    frame(d, screen);
    check(screen.contains("ARDUINO MEGA 2560") && screen.contains("ATMEGA2560") && screen.contains("D53") && screen.contains("A15"),
          "board: the Mega board picture", screen.text().substr(0, 6000));
    d.toggle_breakpoint("mega.ino:64");
    d.m.paused = false;
    d.m.run_until(d.m.cycles + (uint64_t)(1.0 * F_CPU));
    frame(d, screen);
    check(d.m.paused && tree_has(d.localsT.root, "a0 = {raw=512") && tree_has(d.localsT.root, "Sample"),
          "locals: a struct local (Mega, loop())", tree_text(d.localsT.root));
    ui::TreeNode *a0 = 0;
    for (ui::TreeNode *n : all_nodes(d.localsT.root)) if (n->label.compare(0, 5, "a0 = ") == 0) a0 = n;
    if (a0) { d.localsT.setExpanded(*a0, true); frame(d, screen); }
    check(tree_has(d.localsT.root, "volts = 2.50"), "locals: expanding a struct shows its members", tree_text(d.localsT.root));
    check(tree_has(d.localsT.root, "statics") && tree_has(d.localsT.root, "loop()::step = "), "locals: the function's statics", tree_text(d.localsT.root));
    shot(d.app, "mega");
    d.switch_board(MCU_ATMEGA328P);
}

int main() {
    test_value_log();
    test_fft();
    test_log_trigger();
    test_pins();
    test_watches();
    test_mcus();
    test_ui();
    printf("%d checks, %d failures\n", checks, failures);
    return failures ? 1 : 0;
}
