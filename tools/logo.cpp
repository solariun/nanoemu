// ============================================================================
//  arduinoEmu - logo set generator (C++11, no libraries beyond Graphicx).
// ----------------------------------------------------------------------------
//  File:   tools/logo.cpp
//
//  Defines the arduinoemu mark (a landscape DIP chip with a square pulse turning
//  into one sine cycle inside) and the "arduinoEmu" wordmark (geometric strokes,
//  no font) once, as monoline geometry: line segments and circular arcs with
//  one stroke width, round caps and joins.  From that geometry it writes
//  every SVG (stroked paths, linearGradient for the trace) and rasterises
//  every PNG itself (distance to segment / arc <= half the stroke width,
//  4 x 4 supersampling, alpha = coverage, RGBA PNG via gfx::zlibCompress).
//  The terminal versions (.txt, .ans) come from gfx::render.
//
//      make logos            (builds bin/logo, writes logos/)
//      bin/logo [outdir]
// ============================================================================
#include <graphicx/graphicx.h>
#include <graphicx/png.h>

#include "font_data.h"  // Graphicx's 5x7 bitmap font (contact sheet labels)

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdint>
#include <fstream>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

namespace {

const double kPi = 3.14159265358979323846;

// ------------------------------------------------------------------ colors --

struct Col {
    double r, g, b;  // 0..1
};

Col hex(unsigned v) {
    Col c;
    c.r = ((v >> 16) & 255) / 255.0;
    c.g = ((v >> 8) & 255) / 255.0;
    c.b = (v & 255) / 255.0;
    return c;
}

std::string hexStr(const Col& c) {
    char buf[8];
    std::snprintf(buf, sizeof buf, "#%02X%02X%02X", (int)std::lround(c.r * 255), (int)std::lround(c.g * 255),
                  (int)std::lround(c.b * 255));
    return buf;
}

Col lerp(const Col& a, const Col& b, double t) {
    Col c;
    c.r = a.r + (b.r - a.r) * t;
    c.g = a.g + (b.g - a.g) * t;
    c.b = a.b + (b.b - a.b) * t;
    return c;
}

const Col kBgDark = hex(0x0E0E12);
const Col kBgLight = hex(0xF7F5F0);
const Col kInkDark = hex(0xF4F1EA);   // text on dark
const Col kInkLight = hex(0x121216);  // text on light
const Col kGrey = hex(0x7C8494);      // chip outline on transparent backgrounds
const Col kAmber = hex(0xFFB000);
const Col kTeal = hex(0x10E0B0);
const unsigned kAccents[8] = {0xFFB000, 0xFF7A1A, 0xFF4D6D, 0xE040A0, 0x8B5CF6, 0x3B82F6, 0x06B6D4, 0x10E0B0};

// ---------------------------------------------------------------- geometry --

// A piece of a stroke's centre line: a segment, or a circular arc from
// angle a0 sweeping by `sweep` radians (screen coordinates, y down: a
// positive sweep turns clockwise on screen, SVG sweep-flag 1).
struct Prim {
    bool arc;
    double x0, y0, x1, y1;           // segment
    double cx, cy, r, a0, sweep;     // arc
};

Prim seg(double x0, double y0, double x1, double y1) {
    Prim p = Prim();
    p.arc = false;
    p.x0 = x0, p.y0 = y0, p.x1 = x1, p.y1 = y1;
    return p;
}

Prim arc(double cx, double cy, double r, double a0deg, double sweepDeg) {
    Prim p = Prim();
    p.arc = true;
    p.cx = cx, p.cy = cy, p.r = r;
    p.a0 = a0deg * kPi / 180.0;
    p.sweep = sweepDeg * kPi / 180.0;
    p.x0 = cx + r * std::cos(p.a0);
    p.y0 = cy + r * std::sin(p.a0);
    p.x1 = cx + r * std::cos(p.a0 + p.sweep);
    p.y1 = cy + r * std::sin(p.a0 + p.sweep);
    return p;
}

double distSeg(const Prim& p, double x, double y) {
    double dx = p.x1 - p.x0, dy = p.y1 - p.y0;
    double l2 = dx * dx + dy * dy;
    double t = l2 > 0 ? ((x - p.x0) * dx + (y - p.y0) * dy) / l2 : 0;
    t = std::max(0.0, std::min(1.0, t));
    double ex = p.x0 + t * dx - x, ey = p.y0 + t * dy - y;
    return std::sqrt(ex * ex + ey * ey);
}

double distArc(const Prim& p, double x, double y) {
    double lo = p.sweep >= 0 ? p.a0 : p.a0 + p.sweep;
    double span = std::fabs(p.sweep);
    double dx = x - p.cx, dy = y - p.cy;
    double phi = std::atan2(dy, dx);
    double d = std::fmod(phi - lo, 2 * kPi);
    if (d < 0) d += 2 * kPi;
    if (d <= span + 1e-12) return std::fabs(std::sqrt(dx * dx + dy * dy) - p.r);
    double e0 = std::hypot(x - p.x0, y - p.y0), e1 = std::hypot(x - p.x1, y - p.y1);
    return std::min(e0, e1);
}

double primDist(const Prim& p, double x, double y) { return p.arc ? distArc(p, x, y) : distSeg(p, x, y); }

void primBox(const Prim& p, double& x0, double& y0, double& x1, double& y1) {
    if (p.arc) {
        x0 = p.cx - p.r, y0 = p.cy - p.r, x1 = p.cx + p.r, y1 = p.cy + p.r;
    } else {
        x0 = std::min(p.x0, p.x1), x1 = std::max(p.x0, p.x1);
        y0 = std::min(p.y0, p.y1), y1 = std::max(p.y0, p.y1);
    }
}

// Paint: a solid colour or a linear gradient between two points.
struct Paint {
    bool grad;
    Col c0, c1;
    double gx0, gy0, gx1, gy1;
    Col at(double x, double y) const {
        if (!grad) return c0;
        double dx = gx1 - gx0, dy = gy1 - gy0;
        double t = ((x - gx0) * dx + (y - gy0) * dy) / (dx * dx + dy * dy);
        return lerp(c0, c1, std::max(0.0, std::min(1.0, t)));
    }
};

Paint solid(const Col& c) {
    Paint p = Paint();
    p.grad = false;
    p.c0 = p.c1 = c;
    return p;
}

Paint linear(const Col& a, const Col& b, double x0, double y0, double x1, double y1) {
    Paint p = Paint();
    p.grad = true;
    p.c0 = a, p.c1 = b;
    p.gx0 = x0, p.gy0 = y0, p.gx1 = x1, p.gy1 = y1;
    return p;
}

enum LayerKind { kStroke, kRRect, kRadial, kText };

struct Layer {
    LayerKind kind;
    Paint paint;
    double opacity;
    // kStroke
    std::vector<Prim> prims;
    double width;
    // kRRect (filled)
    double x, y, w, h, rx;
    // kRadial: a soft glow, colour at (x, y) fading to nothing at radius w,
    //          clipped to the rectangle clip[0..3] (x, y, w, h)
    double clip[4];
    // kText: Graphicx 5x7 font, top-left (x, y), font pixel size w
    std::string text;
};

struct Scene {
    double w, h;  // the viewBox: 0 0 w h
    std::vector<Layer> layers;
};

Layer strokeLayer(const Paint& paint, double width) {
    Layer l = Layer();
    l.kind = kStroke;
    l.paint = paint;
    l.opacity = 1;
    l.width = width;
    return l;
}

Layer rrect(double x, double y, double w, double h, double rx, const Paint& paint, double opacity = 1) {
    Layer l = Layer();
    l.kind = kRRect;
    l.paint = paint;
    l.opacity = opacity;
    l.x = x, l.y = y, l.w = w, l.h = h, l.rx = rx;
    return l;
}

Layer radial(double cx, double cy, double radius, const Col& c, double opacity, double cw, double ch) {
    Layer l = Layer();
    l.clip[0] = 0, l.clip[1] = 0, l.clip[2] = cw, l.clip[3] = ch;
    l.kind = kRadial;
    l.paint = solid(c);
    l.opacity = opacity;
    l.x = cx, l.y = cy, l.w = radius;
    return l;
}

Layer textLayer(const std::string& s, double x, double y, double px, const Col& c, double opacity = 1) {
    Layer l = Layer();
    l.kind = kText;
    l.paint = solid(c);
    l.opacity = opacity;
    l.text = s;
    l.x = x, l.y = y, l.w = px;
    return l;
}

// Copies every layer of `src` into `dst`, scaled by s and moved by (tx, ty).
void place(Scene& dst, const Scene& src, double tx, double ty, double s) {
    for (size_t i = 0; i < src.layers.size(); ++i) {
        Layer l = src.layers[i];
        for (size_t k = 0; k < l.prims.size(); ++k) {
            Prim& p = l.prims[k];
            p.x0 = p.x0 * s + tx, p.y0 = p.y0 * s + ty, p.x1 = p.x1 * s + tx, p.y1 = p.y1 * s + ty;
            p.cx = p.cx * s + tx, p.cy = p.cy * s + ty, p.r *= s;
        }
        l.width *= s;
        l.clip[0] = l.clip[0] * s + tx, l.clip[1] = l.clip[1] * s + ty, l.clip[2] *= s, l.clip[3] *= s;
        l.x = l.x * s + tx, l.y = l.y * s + ty, l.w *= s, l.h *= s, l.rx *= s;
        if (l.paint.grad) {
            l.paint.gx0 = l.paint.gx0 * s + tx, l.paint.gy0 = l.paint.gy0 * s + ty;
            l.paint.gx1 = l.paint.gx1 * s + tx, l.paint.gy1 = l.paint.gy1 * s + ty;
        }
        dst.layers.push_back(l);
    }
}

// Ink bounding box of a scene's stroke layers.
void inkBox(const Scene& s, double& x0, double& y0, double& x1, double& y1) {
    x0 = y0 = 1e30, x1 = y1 = -1e30;
    for (size_t i = 0; i < s.layers.size(); ++i) {
        const Layer& l = s.layers[i];
        if (l.kind != kStroke) continue;
        for (size_t k = 0; k < l.prims.size(); ++k) {
            const Prim& p = l.prims[k];
            double a, b, c, d;
            if (p.arc) {
                // sample the arc for a tight box
                a = c = p.x0, b = d = p.y0;
                for (int j = 0; j <= 64; ++j) {
                    double t = p.a0 + p.sweep * j / 64.0;
                    double px = p.cx + p.r * std::cos(t), py = p.cy + p.r * std::sin(t);
                    a = std::min(a, px), c = std::max(c, px), b = std::min(b, py), d = std::max(d, py);
                }
            } else {
                primBox(p, a, b, c, d);
            }
            double hw = l.width / 2;
            x0 = std::min(x0, a - hw), y0 = std::min(y0, b - hw), x1 = std::max(x1, c + hw), y1 = std::max(y1, d + hw);
        }
    }
}

// -------------------------------------------------------------------- mark --

struct MarkParams {
    double W;             // stroke width
    double bodyW, bodyH;  // chip body (centre line)
    double rx;            // corner radius
    int pins;             // per side
    double pinPitch, pinLen;
    double notchR;
    double hi, lo;        // trace levels (y)
    double xs, xr, xf;    // trace: start, rising edge, falling edge
    double xc, xe;        // the cosine cycle: start, end
    bool simple;          // favicon: no falling edge, the cycle starts at the top
};

MarkParams markParams() {
    MarkParams m;
    m.W = 24;
    m.bodyW = 344, m.bodyH = 208, m.rx = 30;
    m.pins = 4, m.pinPitch = 80, m.pinLen = 38;
    m.notchR = 26;
    m.hi = -48, m.lo = 48;
    m.xs = -126, m.xr = -98, m.xf = -54, m.xc = -28, m.xe = 128;
    m.simple = false;
    return m;
}

// Simplified for 32 px: heavier stroke, three pins a side, bigger trace.
MarkParams faviconParams() {
    MarkParams m;
    m.W = 40;
    m.bodyW = 400, m.bodyH = 264, m.rx = 44;
    m.pins = 3, m.pinPitch = 120, m.pinLen = 38;
    m.notchR = 34;
    m.hi = -54, m.lo = 54;
    m.xs = -136, m.xr = -110, m.xf = -40, m.xc = -32, m.xe = 136;
    m.simple = false;
    return m;
}

// The mark centred on (0, 0): chip layer, then trace layer.
Scene buildMark(const MarkParams& m, const Col& chip, const Paint* traceSolid) {
    Scene s;
    double hx = m.bodyW / 2, hy = m.bodyH / 2, r = m.rx, n = m.notchR;
    Layer c = strokeLayer(solid(chip), m.W);
    // outline, clockwise from the notch top
    c.prims.push_back(seg(-hx, -n, -hx, -hy + r));
    c.prims.push_back(arc(-hx + r, -hy + r, r, 180, 90));
    c.prims.push_back(seg(-hx + r, -hy, hx - r, -hy));
    c.prims.push_back(arc(hx - r, -hy + r, r, 270, 90));
    c.prims.push_back(seg(hx, -hy + r, hx, hy - r));
    c.prims.push_back(arc(hx - r, hy - r, r, 0, 90));
    c.prims.push_back(seg(hx - r, hy, -hx + r, hy));
    c.prims.push_back(arc(-hx + r, hy - r, r, 90, 90));
    c.prims.push_back(seg(-hx, hy - r, -hx, n));
    c.prims.push_back(arc(-hx, 0, n, 90, -180));  // the notch, bulging inwards
    // pins
    for (int i = 0; i < m.pins; ++i) {
        double x = (i - (m.pins - 1) / 2.0) * m.pinPitch;
        c.prims.push_back(seg(x, -hy, x, -hy - m.pinLen));
        c.prims.push_back(seg(x, hy, x, hy + m.pinLen));
    }
    s.layers.push_back(c);

    // trace: low lead-in, square pulse, then one smooth cosine cycle low -> high -> low
    Paint tp = traceSolid ? *traceSolid
                          : linear(kAmber, kTeal, m.xs - m.W / 2, 0, m.xe + m.W / 2, 0);
    Layer t = strokeLayer(tp, m.W);
    t.prims.push_back(seg(m.xs, m.lo, m.xr, m.lo));
    t.prims.push_back(seg(m.xr, m.lo, m.xr, m.hi));
    t.prims.push_back(seg(m.xr, m.hi, m.xf, m.hi));
    double start = m.hi;
    if (!m.simple) {
        t.prims.push_back(seg(m.xf, m.hi, m.xf, m.lo));
        if (m.xc > m.xf) t.prims.push_back(seg(m.xf, m.lo, m.xc, m.lo));
        start = m.lo;
    }
    const int N = 64;
    double mid = (m.hi + m.lo) / 2, amp = (start - mid);
    double px = m.xc, py = start;
    for (int i = 1; i <= N; ++i) {
        double u = (double)i / N;
        double x = m.xc + (m.xe - m.xc) * u;
        double y = mid + amp * std::cos(2 * kPi * u);
        t.prims.push_back(seg(px, py, x, y));
        px = x, py = y;
    }
    s.layers.push_back(t);
    return s;
}

// ---------------------------------------------------------------- wordmark --

struct WordParams {
    double W;   // stroke width
    double xh;  // x-height (centre line, baseline to top)
    double straight, round;  // side bearings (ink gap contribution) of straight / round sides
};

WordParams wordParams() {
    WordParams p;
    p.W = 24;
    p.xh = 136;
    p.straight = 21;
    p.round = 13;
    return p;
}

// "arduinoEmu" with its baseline at y = 0 and the first stem's centre line at
// x = 0.  Returns the advance (x of the last stroke's centre line).
double buildWord(Layer& L, const WordParams& p) {
    const double xh = p.xh, r = xh / 2;
    const double a = 0.45 * xh;   // n / u arch radius
    const double b = 0.355 * xh;  // m arch radius
    const double asc = 1.45 * xh;   // d's ascender and E's cap height
    const double rs = 0.40 * xh;    // r's shoulder radius
    const double ew = 0.72 * xh;    // E's arm length (the middle arm is shorter)
    const double dot = xh + 1.9 * p.W;   // i's dot centre above the baseline
    // roundL / roundR: the glyph's side is a curve or open (narrower gap) rather than a stem
    struct G { char ch; bool roundL, roundR; };
    const G glyphs[] = {{'a', true, false}, {'r', false, true}, {'d', true, false}, {'u', false, false},
                        {'i', false, false}, {'n', false, false}, {'o', true, true}, {'E', false, true},
                        {'m', false, false}, {'u', false, false}};
    const int count = (int)(sizeof glyphs / sizeof glyphs[0]);
    double x = 0;
    for (int i = 0; i < count; ++i) {
        const G& g = glyphs[i];
        if (i > 0) {
            double gap = (glyphs[i - 1].roundR ? p.round : p.straight) + (g.roundL ? p.round : p.straight);
            x += gap + p.W;
        }
        double wdt = 0;
        switch (g.ch) {
            case 'n':
                L.prims.push_back(seg(x, 0, x, -xh));
                L.prims.push_back(arc(x + a, -xh + a, a, 180, 180));
                L.prims.push_back(seg(x + 2 * a, -xh + a, x + 2 * a, 0));
                wdt = 2 * a;
                break;
            case 'u':
                L.prims.push_back(seg(x, -xh, x, -a));
                L.prims.push_back(arc(x + a, -a, a, 180, -180));
                L.prims.push_back(seg(x + 2 * a, -xh, x + 2 * a, 0));
                wdt = 2 * a;
                break;
            case 'm':
                L.prims.push_back(seg(x, 0, x, -xh));
                L.prims.push_back(arc(x + b, -xh + b, b, 180, 180));
                L.prims.push_back(seg(x + 2 * b, -xh + b, x + 2 * b, 0));
                L.prims.push_back(arc(x + 3 * b, -xh + b, b, 180, 180));
                L.prims.push_back(seg(x + 4 * b, -xh + b, x + 4 * b, 0));
                wdt = 4 * b;
                break;
            case 'o':
                L.prims.push_back(arc(x + r, -r, r, 0, 360));
                wdt = 2 * r;
                break;
            case 'a':
                L.prims.push_back(arc(x + r, -r, r, 0, 360));
                L.prims.push_back(seg(x + 2 * r, -xh, x + 2 * r, 0));
                wdt = 2 * r;
                break;
            case 'e':
                L.prims.push_back(seg(x, -r, x + 2 * r, -r));
                L.prims.push_back(arc(x + r, -r, r, 0, -315));  // over the top, round to the lower right
                wdt = 2 * r;
                break;
            case 'r':
                L.prims.push_back(seg(x, 0, x, -xh));
                L.prims.push_back(arc(x + rs, -xh + rs, rs, 180, 90));   // the shoulder, from the stem to the top
                wdt = rs;
                break;
            case 'd':
                L.prims.push_back(arc(x + r, -r, r, 0, 360));
                L.prims.push_back(seg(x + 2 * r, -asc, x + 2 * r, 0));
                wdt = 2 * r;
                break;
            case 'i':
                L.prims.push_back(seg(x, 0, x, -xh));
                L.prims.push_back(seg(x, -dot, x, -dot));   // a round cap alone: the dot
                wdt = 0;
                break;
            case 'E':
                L.prims.push_back(seg(x, 0, x, -asc));
                L.prims.push_back(seg(x, -asc, x + ew, -asc));
                L.prims.push_back(seg(x, -asc / 2, x + 0.85 * ew, -asc / 2));
                L.prims.push_back(seg(x, 0, x + ew, 0));
                wdt = ew;
                break;
        }
        x += wdt;
    }
    return x;
}

Scene buildWordScene(const WordParams& p, const Col& ink) {
    Scene s;
    Layer L = strokeLayer(solid(ink), p.W);
    buildWord(L, p);
    s.layers.push_back(L);
    return s;
}

// --------------------------------------------------------------- variants --

struct Style {
    Col chip, ink;   // chip outline, wordmark
    bool mono;       // trace in `ink` too
};

Scene markScene(const MarkParams& m, const Style& st) {
    Paint mono = solid(st.ink);
    return buildMark(m, st.chip, st.mono ? &mono : 0);
}

// Moves a scene so its ink box starts at (pad, pad); sets w, h.
Scene framed(const Scene& s, double pad) {
    double x0, y0, x1, y1;
    inkBox(s, x0, y0, x1, y1);
    Scene out;
    place(out, s, pad - x0, pad - y0, 1);
    out.w = (x1 - x0) + 2 * pad;
    out.h = (y1 - y0) + 2 * pad;
    return out;
}

// Mark left, wordmark right, the x-height centred on the chip's centre.
Scene lockup(const Style& st) {
    MarkParams m = markParams();
    WordParams wp = wordParams();
    Scene mark = markScene(m, st);
    Scene word = buildWordScene(wp, st.ink);
    double mx0, my0, mx1, my1;
    inkBox(mark, mx0, my0, mx1, my1);
    Scene s;
    place(s, mark, 0, 0, 1);
    double gap = 0.30 * (mx1 - mx0);
    place(s, word, mx1 + gap + wp.W / 2, wp.xh / 2, 1);
    return s;
}

// Mark above, wordmark below, both centred.
Scene stacked(const Style& st) {
    MarkParams m = markParams();
    WordParams wp = wordParams();
    Scene mark = markScene(m, st);
    Scene word = buildWordScene(wp, st.ink);
    double mx0, my0, mx1, my1, wx0, wy0, wx1, wy1;
    inkBox(mark, mx0, my0, mx1, my1);
    inkBox(word, wx0, wy0, wx1, wy1);
    double markScale = 1.0;  // one stroke weight throughout
    Scene s;
    place(s, mark, 0, 0, markScale);
    double gap = 0.30 * (my1 - my0);
    place(s, word, -(wx0 + wx1) / 2, my1 * markScale + gap - wy0, 1);
    return s;
}

// ----------------------------------------------------------------- raster --

// Premultiplied RGBA, float.
struct Img {
    int w, h;
    std::vector<float> px;  // r g b a
    Img(int w_, int h_) : w(w_), h(h_), px((size_t)w_ * h_ * 4, 0.f) {}
    float* at(int x, int y) { return &px[((size_t)y * w + x) * 4]; }
};

bool fontPixel(char ch, int col, int row) {
    if (ch < 0x20 || ch > 0x7E || col < 0 || col > 4 || row < 0 || row > 6) return false;
    return (gfx::fontdata::kFont5x7[ch - 0x20][col] >> row) & 1;
}

double sdRoundRect(const Layer& l, double x, double y) {
    double cx = l.x + l.w / 2, cy = l.y + l.h / 2;
    double qx = std::fabs(x - cx) - (l.w / 2 - l.rx), qy = std::fabs(y - cy) - (l.h / 2 - l.rx);
    double ox = std::max(qx, 0.0), oy = std::max(qy, 0.0);
    return std::sqrt(ox * ox + oy * oy) + std::min(std::max(qx, qy), 0.0) - l.rx;
}

// Rasterises `s` into a w x h image (scene units scaled uniformly by w / s.w).
Img raster(const Scene& s, int W, int H) {
    Img img(W, H);
    const double scale = (double)W / s.w;
    const double inv = 1.0 / scale;
    const double hd = 0.75 * inv;  // a pixel's half diagonal in scene units (+ margin)
    const int SS = 4;
    for (size_t li = 0; li < s.layers.size(); ++li) {
        const Layer& l = s.layers[li];
        // pixel bounding box of the layer
        double bx0 = 0, by0 = 0, bx1 = s.w, by1 = s.h;
        std::vector<double> pb;  // per prim box (stroke)
        if (l.kind == kStroke) {
            bx0 = by0 = 1e30, bx1 = by1 = -1e30;
            double m = l.width / 2 + hd;
            for (size_t k = 0; k < l.prims.size(); ++k) {
                double a, b, c, d;
                primBox(l.prims[k], a, b, c, d);
                pb.push_back(a - m), pb.push_back(b - m), pb.push_back(c + m), pb.push_back(d + m);
                bx0 = std::min(bx0, a - m), by0 = std::min(by0, b - m);
                bx1 = std::max(bx1, c + m), by1 = std::max(by1, d + m);
            }
        } else if (l.kind == kRRect) {
            bx0 = l.x - hd, by0 = l.y - hd, bx1 = l.x + l.w + hd, by1 = l.y + l.h + hd;
        } else if (l.kind == kRadial) {
            bx0 = l.clip[0], by0 = l.clip[1], bx1 = l.clip[0] + l.clip[2], by1 = l.clip[1] + l.clip[3];
        } else if (l.kind == kText) {
            bx0 = l.x, by0 = l.y, bx1 = l.x + l.text.size() * 6 * l.w, by1 = l.y + 7 * l.w;
        }
        int px0 = std::max(0, (int)std::floor(bx0 * scale)), py0 = std::max(0, (int)std::floor(by0 * scale));
        int px1 = std::min(W - 1, (int)std::ceil(bx1 * scale)), py1 = std::min(H - 1, (int)std::ceil(by1 * scale));
        std::vector<int> near;
        for (int py = py0; py <= py1; ++py) {
            for (int pxl = px0; pxl <= px1; ++pxl) {
                double cx = (pxl + 0.5) * inv, cy = (py + 0.5) * inv;
                double cov = 0;
                if (l.kind == kStroke) {
                    near.clear();
                    for (size_t k = 0; k < l.prims.size(); ++k)
                        if (cx >= pb[k * 4] && cx <= pb[k * 4 + 2] && cy >= pb[k * 4 + 1] && cy <= pb[k * 4 + 3])
                            near.push_back((int)k);
                    if (near.empty()) continue;
                    double hw = l.width / 2, dc = 1e30;
                    for (size_t k = 0; k < near.size(); ++k) dc = std::min(dc, primDist(l.prims[near[k]], cx, cy));
                    if (dc > hw + hd) continue;
                    if (dc < hw - hd) {
                        cov = 1;
                    } else {
                        int in = 0;
                        for (int sy = 0; sy < SS; ++sy)
                            for (int sx = 0; sx < SS; ++sx) {
                                double x = (pxl + (sx + 0.5) / SS) * inv, y = (py + (sy + 0.5) / SS) * inv;
                                for (size_t k = 0; k < near.size(); ++k)
                                    if (primDist(l.prims[near[k]], x, y) <= hw) {
                                        ++in;
                                        break;
                                    }
                            }
                        cov = in / double(SS * SS);
                    }
                } else if (l.kind == kRRect) {
                    double dc = sdRoundRect(l, cx, cy);
                    if (dc > hd) continue;
                    if (dc < -hd) {
                        cov = 1;
                    } else {
                        int in = 0;
                        for (int sy = 0; sy < SS; ++sy)
                            for (int sx = 0; sx < SS; ++sx)
                                if (sdRoundRect(l, (pxl + (sx + 0.5) / SS) * inv, (py + (sy + 0.5) / SS) * inv) <= 0) ++in;
                        cov = in / double(SS * SS);
                    }
                } else if (l.kind == kRadial) {
                    double d = std::hypot(cx - l.x, cy - l.y) / l.w;
                    if (d >= 1 || cx < l.clip[0] || cy < l.clip[1] || cx > l.clip[0] + l.clip[2] ||
                        cy > l.clip[1] + l.clip[3])
                        continue;
                    double t = 1 - d;
                    cov = t * t * (3 - 2 * t);
                } else {  // text
                    int in = 0;
                    for (int sy = 0; sy < SS; ++sy)
                        for (int sx = 0; sx < SS; ++sx) {
                            double x = ((pxl + (sx + 0.5) / SS) * inv - l.x) / l.w;
                            double y = ((py + (sy + 0.5) / SS) * inv - l.y) / l.w;
                            if (x < 0 || y < 0) continue;
                            int ci = (int)(x / 6), col = (int)x - ci * 6, row = (int)y;
                            if (ci < (int)l.text.size() && fontPixel(l.text[ci], col, row)) ++in;
                        }
                    cov = in / double(SS * SS);
                }
                cov *= l.opacity;
                if (cov <= 0) continue;
                Col c = l.paint.at(cx, cy);
                float* d = img.at(pxl, py);
                float k = (float)(1 - cov);
                d[0] = (float)(c.r * cov) + d[0] * k;
                d[1] = (float)(c.g * cov) + d[1] * k;
                d[2] = (float)(c.b * cov) + d[2] * k;
                d[3] = (float)cov + d[3] * k;
            }
        }
    }
    return img;
}

// -------------------------------------------------------------------- PNG --

unsigned crcTable[256];

void initCrc() {
    for (unsigned n = 0; n < 256; ++n) {
        unsigned c = n;
        for (int k = 0; k < 8; ++k) c = (c & 1) ? 0xEDB88320u ^ (c >> 1) : c >> 1;
        crcTable[n] = c;
    }
}

unsigned crc(const std::string& data) {
    unsigned c = 0xFFFFFFFFu;
    for (size_t i = 0; i < data.size(); ++i) c = crcTable[(c ^ (unsigned char)data[i]) & 0xFF] ^ (c >> 8);
    return c ^ 0xFFFFFFFFu;
}

void be32(std::string& out, unsigned v) {
    out += (char)(v >> 24), out += (char)(v >> 16), out += (char)(v >> 8), out += (char)v;
}

void chunk(std::string& out, const char* type, const std::string& data) {
    be32(out, (unsigned)data.size());
    std::string td = std::string(type, 4) + data;
    out += td;
    be32(out, crc(td));
}

int paeth(int a, int b, int c) {
    int p = a + b - c, pa = std::abs(p - a), pb = std::abs(p - b), pc = std::abs(p - c);
    return (pa <= pb && pa <= pc) ? a : (pb <= pc ? b : c);
}

bool writePng(const std::string& path, Img& img) {
    const int W = img.w, H = img.h, stride = W * 4;
    std::vector<unsigned char> raw((size_t)H * stride);
    for (int y = 0; y < H; ++y)
        for (int x = 0; x < W; ++x) {
            float* p = img.at(x, y);
            unsigned char* o = &raw[(size_t)y * stride + x * 4];
            float a = std::min(1.f, std::max(0.f, p[3]));
            for (int c = 0; c < 3; ++c) {
                float v = a > 0 ? p[c] / a : 0.f;
                o[c] = (unsigned char)std::lround(std::min(1.f, std::max(0.f, v)) * 255);
            }
            o[3] = (unsigned char)std::lround(a * 255);
            if (o[3] == 0) o[0] = o[1] = o[2] = 0;
        }
    // filter each row with whichever of the five filters gives the smallest sum
    std::vector<unsigned char> filtered;
    filtered.reserve((size_t)H * (stride + 1));
    std::vector<unsigned char> best(stride), cand(stride);
    for (int y = 0; y < H; ++y) {
        const unsigned char* row = &raw[(size_t)y * stride];
        const unsigned char* up = y ? &raw[(size_t)(y - 1) * stride] : 0;
        long bestSum = -1;
        int bestF = 0;
        for (int f = 0; f < 5; ++f) {
            long sum = 0;
            for (int i = 0; i < stride; ++i) {
                int a = i >= 4 ? row[i - 4] : 0, b = up ? up[i] : 0, c = (up && i >= 4) ? up[i - 4] : 0;
                int pred = f == 0 ? 0 : f == 1 ? a : f == 2 ? b : f == 3 ? (a + b) / 2 : paeth(a, b, c);
                cand[i] = (unsigned char)(row[i] - pred);
                sum += cand[i] < 128 ? cand[i] : 256 - cand[i];
            }
            if (bestSum < 0 || sum < bestSum) bestSum = sum, bestF = f, best = cand;
        }
        filtered.push_back((unsigned char)bestF);
        filtered.insert(filtered.end(), best.begin(), best.end());
    }
    std::string out("\x89PNG\r\n\x1a\n", 8);
    std::string ihdr;
    be32(ihdr, W), be32(ihdr, H);
    ihdr += (char)8, ihdr += (char)6, ihdr += (char)0, ihdr += (char)0, ihdr += (char)0;
    chunk(out, "IHDR", ihdr);
    chunk(out, "IDAT", gfx::zlibCompress(filtered.data(), filtered.size()));
    chunk(out, "IEND", std::string());
    std::ofstream f(path.c_str(), std::ios::binary);
    f.write(out.data(), (std::streamsize)out.size());
    return (bool)f;
}

// -------------------------------------------------------------------- SVG --

std::string num(double v) {
    char buf[32];
    std::snprintf(buf, sizeof buf, "%.2f", v);
    std::string s(buf);
    if (s == "-0.00") s = "0.00";
    return s;
}

std::string pathData(const std::vector<Prim>& prims) {
    std::ostringstream d;
    double cx = 1e30, cy = 1e30;
    for (size_t i = 0; i < prims.size(); ++i) {
        const Prim& p = prims[i];
        if (std::fabs(p.x0 - cx) > 1e-6 || std::fabs(p.y0 - cy) > 1e-6) d << "M" << num(p.x0) << " " << num(p.y0);
        if (!p.arc) {
            d << "L" << num(p.x1) << " " << num(p.y1);
        } else {
            int sweep = p.sweep >= 0 ? 1 : 0;
            if (std::fabs(p.sweep) >= 2 * kPi - 1e-9) {  // full circle: two halves
                double mx = p.cx - (p.x0 - p.cx), my = p.cy - (p.y0 - p.cy);
                d << "A" << num(p.r) << " " << num(p.r) << " 0 0 " << sweep << " " << num(mx) << " " << num(my);
                d << "A" << num(p.r) << " " << num(p.r) << " 0 0 " << sweep << " " << num(p.x0) << " " << num(p.y0);
            } else {
                int large = std::fabs(p.sweep) > kPi + 1e-9 ? 1 : 0;
                d << "A" << num(p.r) << " " << num(p.r) << " 0 " << large << " " << sweep << " " << num(p.x1) << " "
                  << num(p.y1);
            }
        }
        cx = p.x1, cy = p.y1;
    }
    return d.str();
}

std::string svg(const Scene& s, int pxW, int pxH) {
    std::ostringstream o, defs, body;
    int gid = 0;
    for (size_t i = 0; i < s.layers.size(); ++i) {
        const Layer& l = s.layers[i];
        std::string fill;
        if (l.paint.grad) {
            ++gid;
            defs << "    <linearGradient id=\"g" << gid << "\" gradientUnits=\"userSpaceOnUse\" x1=\"" << num(l.paint.gx0)
                 << "\" y1=\"" << num(l.paint.gy0) << "\" x2=\"" << num(l.paint.gx1) << "\" y2=\"" << num(l.paint.gy1)
                 << "\"><stop offset=\"0\" stop-color=\"" << hexStr(l.paint.c0) << "\"/><stop offset=\"1\" stop-color=\""
                 << hexStr(l.paint.c1) << "\"/></linearGradient>\n";
            fill = "url(#g" + std::to_string(gid) + ")";
        } else {
            fill = hexStr(l.paint.c0);
        }
        std::string op = l.opacity < 1 ? " opacity=\"" + num(l.opacity) + "\"" : "";
        if (l.kind == kStroke) {
            body << "  <path fill=\"none\" stroke=\"" << fill << "\" stroke-width=\"" << num(l.width)
                 << "\" stroke-linecap=\"round\" stroke-linejoin=\"round\"" << op << " d=\"" << pathData(l.prims)
                 << "\"/>\n";
        } else if (l.kind == kRRect) {
            body << "  <rect x=\"" << num(l.x) << "\" y=\"" << num(l.y) << "\" width=\"" << num(l.w) << "\" height=\""
                 << num(l.h) << "\"";
            if (l.rx > 0) body << " rx=\"" << num(l.rx) << "\"";
            body << " fill=\"" << fill << "\"" << op << "/>\n";
        } else if (l.kind == kRadial) {
            ++gid;
            std::string c = hexStr(l.paint.c0);
            // smoothstep fall-off, approximated with a few stops
            defs << "    <radialGradient id=\"g" << gid << "\" gradientUnits=\"userSpaceOnUse\" cx=\"" << num(l.x)
                 << "\" cy=\"" << num(l.y) << "\" r=\"" << num(l.w) << "\">";
            for (int k = 0; k <= 4; ++k) {
                double d = k / 4.0, t = 1 - d, a = t * t * (3 - 2 * t) * l.opacity;
                defs << "<stop offset=\"" << num(d) << "\" stop-color=\"" << c << "\" stop-opacity=\"" << num(a)
                     << "\"/>";
            }
            defs << "</radialGradient>\n";
            body << "  <rect x=\"" << num(l.clip[0]) << "\" y=\"" << num(l.clip[1]) << "\" width=\"" << num(l.clip[2])
                 << "\" height=\"" << num(l.clip[3]) << "\" fill=\"url(#g" << gid
                 << ")\"/>\n";
        }
    }
    o << "<svg xmlns=\"http://www.w3.org/2000/svg\" width=\"" << pxW << "\" height=\"" << pxH << "\" viewBox=\"0 0 "
      << num(s.w) << " " << num(s.h) << "\" role=\"img\" aria-label=\"arduinoEmu\">\n";
    o << "  <title>arduinoEmu</title>\n";
    if (!defs.str().empty()) o << "  <defs>\n" << defs.str() << "  </defs>\n";
    o << body.str() << "</svg>\n";
    return o.str();
}

// ------------------------------------------------------------------ output --

std::string outDir = "logos";

bool writeFile(const std::string& name, const std::string& data) {
    std::ofstream f((outDir + "/" + name).c_str(), std::ios::binary);
    f << data;
    if (!f) std::cerr << "logo: cannot write " << outDir << "/" << name << "\n";
    return (bool)f;
}

void emit(const std::string& base, const Scene& s, int pngW, int svgW = 0) {
    int pngH = (int)std::lround(pngW * s.h / s.w);
    if (svgW <= 0) svgW = (int)std::lround(s.w);
    writeFile(base + ".svg", svg(s, svgW, (int)std::lround(svgW * s.h / s.w)));
    Img img = raster(s, pngW, pngH);
    if (!writePng(outDir + "/" + base + ".png", img)) std::cerr << "logo: cannot write " << base << ".png\n";
}

// The scope graticule: 10 x 8 divisions over the whole banner, faint, with
// minor ticks along the two centre axes.
void graticule(Scene& s, const Col& ink) {
    const double div = 80;
    const int nx = (int)(s.w / div), ny = (int)(s.h / div);
    double ox = (s.w - nx * div) / 2, oy = (s.h - ny * div) / 2;
    Layer grid = strokeLayer(solid(ink), 1.5);
    grid.opacity = 0.07;
    for (int i = 0; i <= nx; ++i) grid.prims.push_back(seg(ox + i * div, 0, ox + i * div, s.h));
    for (int j = 0; j <= ny; ++j) grid.prims.push_back(seg(0, oy + j * div, s.w, oy + j * div));
    s.layers.push_back(grid);
    Layer ticks = strokeLayer(solid(ink), 1.5);
    ticks.opacity = 0.14;
    double cx = s.w / 2, cy = s.h / 2;
    ticks.prims.push_back(seg(0, cy, s.w, cy));
    ticks.prims.push_back(seg(cx, 0, cx, s.h));
    for (double x = ox; x <= s.w; x += div / 5) ticks.prims.push_back(seg(x, cy - 6, x, cy + 6));
    for (double y = oy; y <= s.h; y += div / 5) ticks.prims.push_back(seg(cx - 6, y, cx + 6, y));
    s.layers.push_back(ticks);
}

Scene banner(bool dark) {
    Style st = {dark ? kInkDark : kInkLight, dark ? kInkDark : kInkLight, false};
    Scene s;
    s.w = 1280, s.h = 640;
    s.layers.push_back(rrect(0, 0, s.w, s.h, 0, solid(dark ? kBgDark : kBgLight)));
    s.layers.push_back(radial(s.w * 0.88, -s.h * 0.05, s.w * 0.62, kAmber, dark ? 0.16 : 0.18, s.w, s.h));
    s.layers.push_back(radial(s.w * 0.08, s.h * 1.06, s.w * 0.62, kTeal, dark ? 0.12 : 0.14, s.w, s.h));
    graticule(s, dark ? kInkDark : kInkLight);
    Scene lk = framed(lockup(st), 0);
    double sc = 860 / lk.w;
    place(s, lk, (s.w - lk.w * sc) / 2, (s.h - lk.h * sc) / 2, sc);
    return s;
}

Scene icon(bool dark, const MarkParams& m, double size, double rx, double inkW) {
    Style st = {dark ? kInkDark : kInkLight, dark ? kInkDark : kInkLight, false};
    Scene s;
    s.w = s.h = size;
    s.layers.push_back(rrect(0, 0, size, size, rx, solid(dark ? kBgDark : kBgLight)));
    Scene mk = markScene(m, st);
    double x0, y0, x1, y1;
    inkBox(mk, x0, y0, x1, y1);
    double sc = inkW / (x1 - x0);
    place(s, mk, size / 2 - (x0 + x1) / 2 * sc, size / 2 - (y0 + y1) / 2 * sc, sc);
    return s;
}

// Graphicx image of a scene composited over a background colour.
gfx::Image toGfx(const Img& img, const Col& bg) {
    gfx::Image out(img.w, img.h);
    for (int y = 0; y < img.h; ++y)
        for (int x = 0; x < img.w; ++x) {
            const float* p = &img.px[((size_t)y * img.w + x) * 4];
            double r = p[0] + bg.r * (1 - p[3]), g = p[1] + bg.g * (1 - p[3]), b = p[2] + bg.b * (1 - p[3]);
            out.set(x, y, gfx::rgb((std::uint8_t)std::lround(r * 255), (std::uint8_t)std::lround(g * 255),
                                   (std::uint8_t)std::lround(b * 255)));
        }
    return out;
}

// --------------------------------------------------------- contact sheet --

void tile(Scene& sheet, double x, double y, double w, double h, const Col& bg, const std::string& label,
          const Col& labelCol) {
    sheet.layers.push_back(rrect(x, y, w, h, 16, solid(bg)));
    sheet.layers.push_back(textLayer(label, x + 18, y + h - 30, 2, labelCol, 0.75));
}

// Places `s` (its whole viewBox) centred in a box, fitted to maxW x maxH.
void fitInto(Scene& dst, const Scene& s, double cx, double cy, double maxW, double maxH) {
    double sc = std::min(maxW / s.w, maxH / s.h);
    place(dst, s, cx - s.w * sc / 2, cy - s.h * sc / 2, sc);
}

}  // namespace

int main(int argc, char** argv) {
    if (argc > 1) outDir = argv[1];
    initCrc();

    const Style onDark = {kInkDark, kInkDark, false};
    const Style onLight = {kInkLight, kInkLight, false};
    const Style monoWhite = {kInkDark, kInkDark, true};
    const Style monoBlack = {kInkLight, kInkLight, true};
    const Style neutral = {kGrey, kGrey, false};
    const MarkParams m = markParams();

    // mark: transparent, neutral grey chip
    Scene mark;
    mark.w = mark.h = 512;
    {
        Scene mk = markScene(m, neutral);
        double x0, y0, x1, y1;
        inkBox(mk, x0, y0, x1, y1);
        double sc = 420 / (x1 - x0);
        place(mark, mk, 256 - (x0 + x1) / 2 * sc, 256 - (y0 + y1) / 2 * sc, sc);
    }
    emit("arduinoemu-mark", mark, 1024, 512);

    Scene iconDark = icon(true, m, 512, 112, 340), iconLight = icon(false, m, 512, 112, 340);
    emit("arduinoemu-icon-dark", iconDark, 1024, 512);
    emit("arduinoemu-icon-light", iconLight, 1024, 512);

    // favicon: simplified mark on the dark rounded square
    Scene fav = icon(true, faviconParams(), 32, 7, 27);
    writeFile("favicon.svg", svg(fav, 32, 32));
    {
        Img a = raster(fav, 32, 32), b = raster(fav, 64, 64);
        writePng(outDir + "/favicon-32.png", a);
        writePng(outDir + "/favicon-64.png", b);
    }

    const double pad = 64;
    Scene lkDark = framed(lockup(onDark), pad), lkLight = framed(lockup(onLight), pad);
    Scene lkMonoW = framed(lockup(monoWhite), pad), lkMonoB = framed(lockup(monoBlack), pad);
    emit("arduinoemu-logo-on-dark", lkDark, 1600);
    emit("arduinoemu-logo-on-light", lkLight, 1600);
    emit("arduinoemu-logo-mono-white", lkMonoW, 1600);
    emit("arduinoemu-logo-mono-black", lkMonoB, 1600);

    Scene stDark = framed(stacked(onDark), pad), stLight = framed(stacked(onLight), pad);
    emit("arduinoemu-stacked-on-dark", stDark, 960);
    emit("arduinoemu-stacked-on-light", stLight, 960);

    Scene bnDark = banner(true), bnLight = banner(false);
    emit("arduinoemu-banner-dark", bnDark, 1280);
    emit("arduinoemu-banner-light", bnLight, 1280);

    // terminal versions: the on-dark lockup on the dark background, 100 columns
    std::string txt;
    {
        Scene t = framed(lockup(onDark), 40);
        int w = 1000, h = (int)std::lround(w * t.h / t.w);
        gfx::Image gi = toGfx(raster(t, w, h), kBgDark);
        gfx::Options o;
        o.style = gfx::Style::Ascii;
        o.columns = 100;
        txt = gfx::render(gi, o);
        writeFile("arduinoemu-logo.txt", txt);
        gfx::Options b;
        b.style = gfx::Style::Blocks;
        b.colorMode = gfx::ColorMode::TrueColor;
        b.columns = 100;
        writeFile("arduinoemu-logo.ans", gfx::render(gi, b));
    }

    // contact sheet
    Scene sh;
    sh.w = 1600, sh.h = 1800;
    sh.layers.push_back(rrect(0, 0, sh.w, sh.h, 0, solid(kBgDark)));
    {
        Scene hd = framed(lockup(onDark), 0);
        fitInto(sh, hd, 60 + 130, 100, 260, 60);
        std::string cap = "logo set - monoline geometry, one stroke";
        sh.layers.push_back(textLayer(cap, sh.w - 60 - cap.size() * 12.0, 93, 2, kInkDark, 0.6));
    }
    const Col tileDark = hex(0x141419), tileGrey = hex(0x24242C);
    const Col lblD = kInkDark, lblL = kInkLight;
    double L = 56, G = 22, cw = (sh.w - 2 * L - G) / 2, qw = (cw - G) / 2;
    double y = 172, rh = 300;
    tile(sh, L, y, cw, rh, tileDark, "arduinoemu-logo-on-dark", lblD);
    fitInto(sh, lkDark, L + cw / 2, y + rh / 2 - 12, cw - 120, rh - 100);
    tile(sh, L + cw + G, y, cw, rh, kBgLight, "arduinoemu-logo-on-light", lblL);
    fitInto(sh, lkLight, L + cw + G + cw / 2, y + rh / 2 - 12, cw - 120, rh - 100);
    y += rh + G;
    {
        Layer g = rrect(L, y, cw, rh, 16, linear(hex(0xFF7A1A), hex(0x8B5CF6), L, y, L + cw, y + rh));
        sh.layers.push_back(g);
        sh.layers.push_back(textLayer("arduinoemu-logo-mono-white", L + 18, y + rh - 30, 2, kInkDark, 0.9));
        fitInto(sh, lkMonoW, L + cw / 2, y + rh / 2 - 12, cw - 120, rh - 100);
    }
    tile(sh, L + cw + G, y, cw, rh, kBgLight, "arduinoemu-logo-mono-black", lblL);
    fitInto(sh, lkMonoB, L + cw + G + cw / 2, y + rh / 2 - 12, cw - 120, rh - 100);
    y += rh + G;
    tile(sh, L, y, qw, rh, tileDark, "stacked-on-dark", lblD);
    fitInto(sh, stDark, L + qw / 2, y + rh / 2 - 14, qw - 60, rh - 90);
    tile(sh, L + qw + G, y, qw, rh, kBgLight, "stacked-on-light", lblL);
    fitInto(sh, stLight, L + qw + G + qw / 2, y + rh / 2 - 14, qw - 60, rh - 90);
    double x3 = L + cw + G;
    tile(sh, x3, y, qw, rh, tileGrey, "icon-dark / -light", lblD);
    fitInto(sh, iconDark, x3 + qw * 0.33, y + rh / 2 - 16, 150, 150);
    fitInto(sh, iconLight, x3 + qw * 0.77, y + rh / 2 - 16, 96, 96);
    double x4 = x3 + qw + G;
    tile(sh, x4, y, qw, rh, kBgLight, "mark - favicon", lblL);
    fitInto(sh, mark, x4 + qw * 0.27, y + rh / 2 - 16, 170, 170);
    fitInto(sh, fav, x4 + qw * 0.66, y + rh / 2 - 16, 64, 64);
    fitInto(sh, fav, x4 + qw * 0.86, y + rh / 2 - 16, 32, 32);
    y += rh + G;
    double bh = 340;
    tile(sh, L, y, cw, bh, tileDark, "arduinoemu-banner-dark - 1280x640", lblD);
    fitInto(sh, bnDark, L + cw / 2, y + bh / 2 - 14, cw - 80, bh - 70);
    tile(sh, L + cw + G, y, cw, bh, kBgLight, "arduinoemu-banner-light", lblL);
    fitInto(sh, bnLight, L + cw + G + cw / 2, y + bh / 2 - 14, cw - 80, bh - 70);
    y += bh + G;
    double th = sh.h - y - 40;
    tile(sh, L, y, cw, th, tileDark, "arduinoemu-logo.txt (also .ans in truecolor)", lblD);
    {
        std::vector<std::string> lines;
        std::istringstream in(txt);
        std::string ln;
        while (std::getline(in, ln)) lines.push_back(ln);
        double fpx = 1.1, lw = 100 * 6 * fpx, lh = 9 * fpx;
        double ty = y + (th - 30 - lines.size() * lh) / 2;
        for (size_t i = 0; i < lines.size(); ++i)
            sh.layers.push_back(textLayer(lines[i], L + (cw - lw) / 2, ty + i * lh, fpx, kInkDark, 0.9));
    }
    {
        double px = L + cw + G, sw = (cw - 5 * 14) / 4, shh = (th - 4 * 14 - 30) / 3;
        sh.layers.push_back(rrect(px, y, cw, th, 16, solid(tileDark)));
        sh.layers.push_back(textLayer("palette", px + 18, y + th - 30, 2, kInkDark, 0.75));
        for (int i = 0; i < 12; ++i) {
            int r = i / 4, c = i % 4;
            Col col;
            std::string name;
            if (i < 8) {
                col = hex(kAccents[i]);
                name = hexStr(col);
            } else {
                const Col cs[4] = {kInkDark, kInkLight, kBgDark, kBgLight};
                const char* nm[4] = {" ink", " ink", " bg", " bg"};
                col = cs[i - 8];
                name = hexStr(col) + nm[i - 8];
            }
            double sx = px + 14 + c * (sw + 14), sy = y + 14 + r * (shh + 14);
            sh.layers.push_back(rrect(sx, sy, sw, shh, 8, solid(col)));
            if (i >= 8) sh.layers.push_back(rrect(sx, sy, sw, shh, 8, solid(kInkDark), 0.0));
            double lum = 0.2126 * col.r + 0.7152 * col.g + 0.0722 * col.b;
            sh.layers.push_back(
                textLayer(name, sx + 10, sy + shh - 24, 2, lum > 0.5 ? kInkLight : kInkDark, 0.85));
        }
    }
    Img sheet = raster(sh, 1600, 1800);
    writePng(outDir + "/arduinoemu-logo-sheet.png", sheet);
    std::cout << "logo: wrote " << outDir << "/\n";
    return 0;
}
