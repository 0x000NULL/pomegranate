// D Bench (docs/gui/mockups/D-bench.png, Night, developer view): the live
// picture, frame times of the last 96 frames, where the emulation thread
// and the GS threads spend their time (common/phase.h, sampled by the
// frontend only while Bench is open), counters and an on-demand state hash.
// It uses the code's own names (ee, gs_wait_ring, serial_draw) so it reads
// next to `bench --phases`. The live picture is not drawn here: the
// frontend puts the game texture into bench_picture() every frame.
#pragma once
#include <string>
#include <utility>
#include <vector>

#include "ui/input.h"
#include "ui/layout.h"
#include "ui/painter.h"

namespace ps2::ui {

struct BenchFrame {
    float emu_ms = 0, wait_ms = 0, present_ms = 0;  // emulation, waiting for drawing, present and pacing
};

struct BenchModel {
    const Image* frame = nullptr;  // for ui-render only; the window draws the texture itself
    std::string title;             // "Kingdom Hearts II"
    std::string head_right;        // "FR 008 800 · 25.1 fps · 42 % · recompiler on · 6 GS threads"
    std::vector<std::pair<std::string, float>> emu;    // phase, percent
    std::vector<std::pair<std::string, float>> front;  // GS front thread state, percent
    std::vector<float> workers;                         // busy percent per raster worker
    std::vector<BenchFrame> frames;                     // oldest first, at most 96
    std::string frames_summary;                         // "avg 39.8 ms · 1% low 10.6 fps"
    std::vector<std::pair<std::string, std::string>> hot;  // "0012 8E40", "jit 11.2 %"
    std::string hot_note;  // why there are no hot spots
    std::vector<std::pair<std::string, u64>> counters;
    std::string state_hash;  // "" = not computed
    std::string notice;
    bool paused = false;
};

enum class BenchCmd : u8 { None, Close, Pause, Step, Hash, Dump, Shot };

BenchCmd bench_handle(const InputEv& ev);
/// Where the live picture goes (design px), 4:3.
Rect bench_picture(const ScreenFrame& f);
void draw_bench(Painter& p, const ScreenFrame& f, const BenchModel& m);

}  // namespace ps2::ui
