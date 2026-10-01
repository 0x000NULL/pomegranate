#include "ui/screens/bench.h"

#include <algorithm>
#include <cstdio>

#include "ui/widgets.h"

namespace ps2::ui {

namespace {

constexpr float kPicW = 512, kPicH = 384;
constexpr float kColGap = 38;

std::string pct(float v) {
    char b[16];
    std::snprintf(b, sizeof b, "%.1f %%", double(v));
    return b;
}

/// "name ▬▬▬▬▬▬▭▭▭ 41.2 %" rows; returns the y after the last row.
float phase_rows(Painter& p, float x, float w, float y, const std::vector<std::pair<std::string, float>>& rows) {
    const tok::Theme& t = p.theme();
    const TextStyle dt = data(tok::font::kDataSmall);
    for (const auto& [name, v] : rows) {
        p.text(dt, x, y, t.fg, name);
        const float bx = x + w * 0.27f, bw = w * 0.54f;
        p.fill_rect({bx, y - 7, bw, 5}, t.line);
        p.fill_rect({bx, y - 7, std::max(2.0f, bw * std::clamp(v / 100.0f, 0.0f, 1.0f)), 5}, t.fg);
        p.text_right(dt, x + w, y, t.fg, pct(v));
        y += 25;
    }
    return y;
}

void section(Painter& p, float x, float w, float y, const char* name) {
    p.text(label_text(), x, y, p.theme().fg2, name);
    p.hrule(x, x + w, y + 9, 1, p.theme().line);
}

}  // namespace

BenchCmd bench_handle(const InputEv& ev) {
    switch (ev.act) {
    case Act::F10:
    case Act::Back: return BenchCmd::Close;
    case Act::Pause: return BenchCmd::Pause;
    case Act::Step: return BenchCmd::Step;
    case Act::Hash: return BenchCmd::Hash;
    case Act::F8: return BenchCmd::Dump;
    case Act::F12: return BenchCmd::Shot;
    default: return BenchCmd::None;
    }
}

/// Below a 1200 x 640 body the developer view shrinks as one drawing.
static float bench_scale(const ScreenFrame& f) { return std::min({1.0f, f.body.w / 1200, f.body.h / 640}); }

Rect bench_picture(const ScreenFrame& f) {
    const float k = bench_scale(f);
    return {f.body.x, f.body.y + 24 * k, kPicW * k, kPicH * k};
}

void draw_bench(Painter& po, const ScreenFrame& f, const BenchModel& m) {
    const tok::Theme& t = po.theme();
    po.canvas().clear(t.bg);
    head(po, f, "D", "BENCH", m.title.empty() ? "DEVELOPER VIEW" : m.title + " \xC2\xB7 DEVELOPER VIEW", m.head_right,
         true);
    const float k = bench_scale(f);
    Painter p(po.canvas(), po.scale() * k, t);
    const Rect B{f.body.x / k, f.body.y / k, f.body.w / k, f.body.h / k};
    const Rect pic{B.x, B.y + 24, kPicW, kPicH};
    if (m.frame) p.image(*m.frame, pic);
    else p.canvas().clear_rect(p.px(pic), {0, 0, 0, 0});  // the window puts the live picture here
    if (m.paused) p.text(display(18), pic.x + 12, pic.y + 28, t.spot, "PAUSED");

    // Frame times.
    const TextStyle lt = label_text(), dt = data(tok::font::kDataSmall);
    const float fy = pic.b() + 37;
    p.text(lt, pic.x, fy, t.fg2, "FRAME TIME \xC2\xB7 LAST 96 FRAMES");
    p.text_right(dt, pic.r(), fy, t.fg2, m.frames_summary);
    const float ch_top = fy + 20, ch_h = 118, ch_b = ch_top + ch_h;
    float max_ms = 33.4f;
    for (const BenchFrame& b : m.frames) max_ms = std::max(max_ms, b.emu_ms + b.wait_ms + b.present_ms);
    const float px_per_ms = ch_h / max_ms;
    const float bw = kPicW / 96.0f;
    for (size_t i = 0; i < m.frames.size() && i < 96; ++i) {
        const BenchFrame& b = m.frames[m.frames.size() - std::min<size_t>(m.frames.size(), 96) + i];
        const float x = pic.x + float(i) * bw;
        float y = ch_b;
        auto seg = [&](float ms, Color c) {
            const float h = ms * px_per_ms;
            p.fill_rect({x, y - h, bw - 1.5f, h}, c);
            y -= h;
        };
        seg(b.emu_ms, tok::obj::kBenchEmu);
        seg(b.wait_ms, tok::obj::kBenchGsWait);
        seg(b.present_ms, tok::obj::kBenchPresent);
    }
    // The 60 fps line, dashed.
    const float ly = ch_b - 16.7f * px_per_ms;
    for (float x = pic.x; x < pic.r(); x += 6) p.fill_rect({x, ly, 3, 1}, t.spot);
    const float lg = ch_b + 20;
    float lx = pic.x;
    for (const auto& [c, name] : {std::pair{tok::obj::kBenchEmu, "Emulation"},
                                   std::pair{tok::obj::kBenchGsWait, "Waiting for drawing"},
                                   std::pair{tok::obj::kBenchPresent, "Present and pacing"}}) {
        p.fill_rect({lx, lg - 9, 10, 10}, c);
        lx += 16 + p.text(ui_text(12), lx + 16, lg, t.fg2, name) + 18;
    }
    p.text_right(dt, pic.r(), lg, t.spot, "- - - 16.7 ms");

    // Right side: two columns.
    const float rx = pic.r() + 44, rw = B.r() - rx;
    const float cw = (rw - kColGap) / 2, c2 = rx + cw + kColGap;
    float y = B.y + 33;
    section(p, rx, cw, y, "EMULATION THREAD");
    const float after_emu = phase_rows(p, rx, cw, y + 28, m.emu);
    section(p, c2, cw, y, "GS FRONT THREAD");
    float gy = phase_rows(p, c2, cw, y + 28, m.front);
    if (!m.workers.empty()) {
        section(p, c2, cw, gy + 4, "GS WORKERS \xC2\xB7 BUSY");
        const size_t n = std::min<size_t>(m.workers.size(), 12);
        const float gap = 6, w = (cw - gap * float(n - 1)) / float(n), top = gy + 24, h = 45;
        for (size_t i = 0; i < n; ++i) {
            const float x = c2 + float(i) * (w + gap);
            p.fill_rect({x, top, w, h}, t.line);
            const float fh = h * std::clamp(m.workers[i] / 100.0f, 0.0f, 1.0f);
            p.fill_rect({x, top + h - fh, w, fh}, t.fg);
            char b[8];
            std::snprintf(b, sizeof b, "%.0f%%", double(m.workers[i]));
            p.text_center(data(9), x + w / 2, top + h + 15, t.fg2, b);
        }
        gy = top + h + 30;
    }
    y = std::max(after_emu, gy) + 10;
    section(p, rx, cw, y, "HOT SPOTS \xC2\xB7 EE");
    float hy = y + 28;
    if (m.hot.empty()) {
        std::vector<std::string> note;
        wrap(p.px(reading()), m.hot_note.empty() ? "Not sampled." : m.hot_note, p.px(cw), 4, note);
        for (const std::string& l : note) {
            p.text(reading(), rx, hy, t.fg2, l);
            hy += 19.5f;
        }
    } else {
        for (const auto& [pc, what] : m.hot) {
            p.text(dt, rx, hy, t.fg, pc);
            p.text_right(dt, rx + cw, hy, t.fg, what);
            hy += 25;
        }
    }
    section(p, c2, cw, y, "COUNTERS");
    float cy = y + 28;
    for (const auto& [name, v] : m.counters) {
        p.text(dt, c2, cy, t.fg, name);
        char b[24];
        std::snprintf(b, sizeof b, "%llu", static_cast<unsigned long long>(v));
        p.text_right(dt, c2 + cw, cy, t.fg, b);
        cy += 25;
    }
    y = std::max(hy, cy) + 14;
    p.hrule(rx, B.r(), y, 1, t.line);
    const float sy = y + 32;
    p.text(lt, rx, sy, t.fg2, "STATE HASH");
    p.text(data(), rx + 100, sy, t.fg, m.state_hash.empty() ? "\xE2\x80\x94 not computed \xE2\x80\x94" : m.state_hash);
    const float bwd = 170, bwc = 136;
    button(p, {B.r() - bwd - 14 - bwc, sy - 27, bwc, tok::comp::kButtonH}, ButtonKind::Secondary, "Compute", "H");
    button(p, {B.r() - bwd, sy - 27, bwd, tok::comp::kButtonH}, ButtonKind::Secondary, "Dump summary", "F8");
    std::vector<std::string> lines;
    wrap(p.px(reading()),
         m.notice.empty() ? "Sampling costs a few percent. Numbers here are for comparing runs on this computer, not "
                            "the bench gate."
                          : m.notice,
         p.px(rw), 3, lines);
    float ny = sy + 40;
    for (const std::string& l : lines) {
        p.text(reading(), rx, ny, t.fg2, l);
        ny += 19.5f;
    }
    foot(po, f,
         {{{Btn::key("Space")}, m.paused ? "Run" : "Pause"},
          {{Btn::key("N")}, "Step one frame"},
          {{Btn::key("H")}, "State hash"},
          {{Btn::key("F12")}, "Screenshot"}},
         {{Btn::key("F10")}, "Close bench"});
}

}  // namespace ps2::ui
