// arduinoEmu - the oscilloscope's signal side, no drawing: value logs for analog channels, sampling a channel into
// bins over a time window (for the traces and the FFT), the FFT itself, trigger search and measurements.
// Time is in CPU cycles (f_cpu per second). Digital channels are the pin logs of a Machine (0/1 levels);
// analog channels are ValueLogs (ADC inputs set from the UI, watched variables written by the firmware).
// Header-only: included by one translation unit per program.
#ifndef ARDUINOEMU_SCOPE_H
#define ARDUINOEMU_SCOPE_H

#include "ui_util.h"

#include <complex>

#include "arduinoemu/machine.h"

namespace scope {

// ---------------------------------------------------------------- value log
// A step function of time: (cycle, value) entries in time order, the newest `cap` kept (a ring). The value
// holds from its cycle until the next entry; before the oldest kept entry the value is unknown (NaN).
struct ValueLog {
    std::vector<uint64_t> cyc;
    std::vector<double> val;
    uint64_t count = 0; // entries ever pushed
    size_t cap;
    explicit ValueLog(size_t capacity = 1u << 15) : cap(capacity ? capacity : 1) {}
    void clear() { cyc.clear(); val.clear(); count = 0; }
    uint64_t oldest() const { return count > cap ? count - cap : 0; }
    uint64_t c_at(uint64_t k) const { return cyc[k % cap]; }
    double v_at(uint64_t k) const { return val[k % cap]; }
    void push(uint64_t c, double v) {
        if (cyc.size() < cap) { cyc.resize(cap); val.resize(cap); }
        // same cycle: replace (a multi-byte variable written byte by byte in one instruction ...)
        if (count && c_at(count - 1) == c) { val[(count - 1) % cap] = v; return; }
        // equal value: nothing new, the step continues
        if (count && v_at(count - 1) == v) return;
        cyc[count % cap] = c;
        val[count % cap] = v;
        count++;
    }
    // number of entries with cycle <= t (absolute index, like Machine::log_idx)
    uint64_t index(uint64_t t) const {
        uint64_t lo = oldest(), hi = count;
        while (lo < hi) {
            uint64_t m = (lo + hi) / 2;
            if (c_at(m) <= t) lo = m + 1; else hi = m;
        }
        return lo;
    }
    double at(uint64_t t) const {
        uint64_t k = index(t);
        return k == oldest() ? NAN : v_at(k - 1);
    }
    double last() const { return count ? v_at(count - 1) : NAN; }
};

// ------------------------------------------------------------------ sampling
// Pin `i`'s level at the start of each of n bins over [t0, t1) and the level changes inside each bin
// (what LogicView draws). Bins before the oldest logged edge still get the level the log implies.
inline void pin_levels(const arduinoemu::Machine &m, int i, uint64_t t0, uint64_t t1, int n, std::vector<float> &level,
                       std::vector<uint16_t> &changes) {
    level.assign(n > 0 ? n : 0, NAN);
    changes.assign(level.size(), 0);
    if (n <= 0 || t1 <= t0) return;
    double per = (double)(t1 - t0) / n;
    uint64_t k = m.log_idx(i, t0), end = m.log_idx(i, t1);
    int lvl = m.level_at(i, t0);
    for (int b = 0; b < n; b++) {
        uint64_t be = t0 + (uint64_t)((b + 1) * per);
        level[b] = (float)lvl;
        unsigned c = 0;
        while (k < end && m.ev_cyc(i, k) < be) { lvl = m.ev_lvl(i, k); k++; c++; }
        changes[b] = (uint16_t)std::min(c, 65535u);
    }
    if (t1 > m.cycles) // the future (a window that ends after now): no data yet
        for (int b = 0; b < n; b++)
            if (t0 + (uint64_t)(b * per) > m.cycles) level[b] = NAN;
}

// The fraction of each of n bins over [t0, t1) that pin `i` spends high: the pin as a 0..1 signal,
// box-filtered (no aliasing from a fast PWM sampled sparsely). Used for the FFT of digital channels.
inline void pin_duty(const arduinoemu::Machine &m, int i, uint64_t t0, uint64_t t1, int n, std::vector<float> &out) {
    out.assign(n > 0 ? n : 0, 0.f);
    if (n <= 0 || t1 <= t0) return;
    double per = (double)(t1 - t0) / n;
    uint64_t k = m.log_idx(i, t0), end = m.log_idx(i, t1);
    int lvl = m.level_at(i, t0);
    double t = (double)t0;
    for (int b = 0; b < n; b++) {
        double be = t0 + (b + 1) * per, high = 0;
        while (k < end && (double)m.ev_cyc(i, k) < be) {
            double c = (double)m.ev_cyc(i, k);
            if (lvl) high += c - t;
            t = c;
            lvl = m.ev_lvl(i, k);
            k++;
        }
        if (lvl) high += be - t;
        t = be;
        out[b] = (float)(high / per);
    }
}

// A ValueLog's time average over each of n bins over [t0, t1) (NaN where unknown), and optionally its
// value at the start of each bin.
inline void log_bins(const ValueLog &lg, uint64_t t0, uint64_t t1, int n, std::vector<float> &avg,
                     std::vector<float> *start = 0) {
    avg.assign(n > 0 ? n : 0, NAN);
    if (start) start->assign(avg.size(), NAN);
    if (n <= 0 || t1 <= t0 || !lg.count) return;
    double per = (double)(t1 - t0) / n;
    uint64_t k = lg.index(t0);
    double v = k == lg.oldest() ? NAN : lg.v_at(k - 1);
    double t = (double)t0;
    for (int b = 0; b < n; b++) {
        double be = t0 + (b + 1) * per, sum = 0, known = 0;
        while (k < lg.count && (double)lg.c_at(k) <= t) { v = lg.v_at(k); k++; } // entries at the bin's start
        if (start) (*start)[b] = (float)v;
        while (k < lg.count && (double)lg.c_at(k) < be) {
            double c = (double)lg.c_at(k);
            if (!std::isnan(v)) { sum += v * (c - t); known += c - t; }
            t = c;
            v = lg.v_at(k);
            k++;
        }
        if (!std::isnan(v)) { sum += v * (be - t); known += be - t; }
        t = be;
        avg[b] = known > 0 ? (float)(sum / known) : NAN;
    }
}

// ----------------------------------------------------------------------- FFT
inline void fft(std::vector<std::complex<double> > &a) {
    size_t n = a.size();
    for (size_t i = 1, j = 0; i < n; i++) { // bit reversal
        size_t bit = n >> 1;
        for (; j & bit; bit >>= 1) j ^= bit;
        j ^= bit;
        if (i < j) std::swap(a[i], a[j]);
    }
    for (size_t len = 2; len <= n; len <<= 1) {
        double ang = -2 * M_PI / len;
        std::complex<double> wl(cos(ang), sin(ang));
        for (size_t i = 0; i < n; i += len) {
            std::complex<double> w(1);
            for (size_t j = 0; j < len / 2; j++) {
                std::complex<double> u = a[i + j], v = a[i + j + len / 2] * w;
                a[i + j] = u + v;
                a[i + j + len / 2] = u - v;
                w *= wl;
            }
        }
    }
}

// Spectrum of x (a power-of-two length, NaN counted as the mean) with a Hann window, the mean removed
// (AC coupled). db[k] for k = 0 .. n/2 - 1 is the amplitude at k * fs / n in dB relative to `full`, the peak
// amplitude of a full-scale sine (a sine of amplitude `full` reads 0 dB at its bin). Floors at -140 dB.
inline void spectrum(const std::vector<float> &x, double full, std::vector<double> &db) {
    size_t n = x.size();
    db.clear();
    if (n < 4 || (n & (n - 1))) return;
    double mean = 0;
    size_t known = 0;
    for (size_t i = 0; i < n; i++)
        if (!std::isnan(x[i])) { mean += x[i]; known++; }
    mean = known ? mean / known : 0;
    std::vector<std::complex<double> > a(n);
    for (size_t i = 0; i < n; i++) {
        double w = 0.5 - 0.5 * cos(2 * M_PI * i / n);
        a[i] = std::complex<double>(((std::isnan(x[i]) ? mean : x[i]) - mean) * w, 0);
    }
    fft(a);
    db.resize(n / 2);
    double norm = full > 0 ? full : 1;
    for (size_t k = 0; k < n / 2; k++) {
        double amp = 2 * std::abs(a[k]) / (n * 0.5); // Hann coherent gain 0.5
        db[k] = amp > 0 ? std::max(-140.0, 20 * log10(amp / norm)) : -140.0;
    }
}

// The strongest bin above DC (k >= 1), its frequency refined by a parabola through it and its neighbours.
inline bool spectrum_peak(const std::vector<double> &db, double fs, double &freq, double &level) {
    size_t n2 = db.size();
    if (n2 < 3) return false;
    size_t best = 1;
    for (size_t k = 2; k < n2; k++)
        if (db[k] > db[best]) best = k;
    level = db[best];
    double off = 0;
    if (best + 1 < n2) {
        double a = db[best - 1], b = db[best], c = db[best + 1], d = a - 2 * b + c;
        if (d < 0) off = std::max(-0.5, std::min(0.5, 0.5 * (a - c) / d));
    }
    freq = (best + off) * fs / (2.0 * n2);
    return level > -139;
}

// ------------------------------------------------------------------ triggers
enum Edge { EDGE_OFF, EDGE_RISE, EDGE_FALL, EDGE_BOTH };
static const char *const EDGE_NAME[4] = {"off", "rise", "fall", "both"};

// The latest edge of pin `i` of the kind asked for with from < cycle <= limit.
inline bool pin_trigger(const arduinoemu::Machine &m, int i, Edge e, uint64_t from, uint64_t limit, uint64_t &at) {
    if (e == EDGE_OFF || limit <= from) return false;
    uint64_t oldest = m.pcount[i] > m.plog_len ? m.pcount[i] - m.plog_len : 0;
    uint64_t k = m.log_idx(i, limit);
    while (k > oldest) {
        k--;
        uint64_t c = m.ev_cyc(i, k);
        if (c <= from) return false;
        int l = m.ev_lvl(i, k);
        if (e == EDGE_BOTH || (e == EDGE_RISE && l) || (e == EDGE_FALL && !l)) { at = c; return true; }
    }
    return false;
}

// The latest crossing of `level` by a ValueLog (rising: from below to at or above it) with from < cycle <= limit.
inline bool log_trigger(const ValueLog &lg, double level, Edge e, uint64_t from, uint64_t limit, uint64_t &at) {
    if (e == EDGE_OFF || limit <= from) return false;
    uint64_t k = lg.index(limit), oldest = lg.oldest();
    while (k > oldest + 1) {
        k--;
        uint64_t c = lg.c_at(k);
        if (c <= from) return false;
        double a = lg.v_at(k - 1), b = lg.v_at(k);
        bool rise = a < level && b >= level, fall = a >= level && b < level;
        if ((e == EDGE_RISE && rise) || (e == EDGE_FALL && fall) || (e == EDGE_BOTH && (rise || fall))) { at = c; return true; }
    }
    return false;
}

// --------------------------------------------------------------- measurements
struct Stats {
    double min, max, mean, rms, freq; // freq: from rising crossings of the middle, 0 = under two periods
    int known;                        // samples with data
};
// Statistics of n evenly spread samples over `seconds` (NaN samples skipped).
inline Stats stats(const std::vector<float> &x, double seconds) {
    Stats s;
    memset(&s, 0, sizeof s);
    double sum = 0, sq = 0;
    for (size_t i = 0; i < x.size(); i++) {
        if (std::isnan(x[i])) continue;
        if (!s.known) s.min = s.max = x[i];
        s.min = std::min(s.min, (double)x[i]);
        s.max = std::max(s.max, (double)x[i]);
        sum += x[i];
        sq += (double)x[i] * x[i];
        s.known++;
    }
    if (!s.known) return s;
    s.mean = sum / s.known;
    s.rms = sqrt(sq / s.known);
    double mid = (s.min + s.max) / 2, hyst = (s.max - s.min) * 0.1;
    if (s.max - s.min <= 0 || x.size() < 2) return s;
    int state = -1, rises = 0;
    size_t first = 0, last = 0;
    for (size_t i = 0; i < x.size(); i++) {
        if (std::isnan(x[i])) continue;
        if (x[i] > mid + hyst) {
            if (state == 0) { if (!rises) first = i; last = i; rises++; }
            state = 1;
        } else if (x[i] < mid - hyst) state = 0;
    }
    if (rises >= 2 && last > first) s.freq = (rises - 1) / (seconds * (double)(last - first) / x.size());
    return s;
}

// --------------------------------------------------------------- formatting
inline std::string fmt_hz(double f) {
    if (!(f > 0)) return "-";
    if (f >= 1e6) return strf("%.3gMHz", f / 1e6);
    if (f >= 1e3) return strf("%.3gkHz", f / 1e3);
    return strf("%.3gHz", f);
}
// a value with an SI prefix and unit, 3 significant digits ("2.5V", "130mV", "1.2k")
inline std::string fmt_si(double v, const char *unit) {
    double a = fabs(v);
    if (std::isnan(v)) return "-";
    if (a >= 1e6) return strf("%.3gM%s", v / 1e6, unit);
    if (a >= 1e3) return strf("%.3gk%s", v / 1e3, unit);
    if (a >= 1 || a == 0) return strf("%.3g%s", v, unit);
    if (a >= 1e-3) return strf("%.3gm%s", v * 1e3, unit);
    return strf("%.3gu%s", v * 1e6, unit);
}
// time per division steps: 1 us .. 2 s, 1-2-5
static const double TDIV[] = {1e-6, 2e-6, 5e-6, 1e-5, 2e-5, 5e-5, 1e-4, 2e-4, 5e-4, 1e-3, 2e-3, 5e-3,
                              1e-2, 2e-2, 5e-2, 0.1, 0.2, 0.5, 1, 2};
static const int NTDIV = sizeof TDIV / sizeof TDIV[0];

} // namespace scope

#endif
