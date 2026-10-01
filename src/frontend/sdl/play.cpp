// `ps2emu play <image>`: the SDL2 window (M6, DECISIONS #57d). Built only
// with PS2EMU_SDL=ON (the `win` preset); the headless CLI stays the gate.
//
//   ps2emu play <image> [--input F | live keyboard/controller] [--record-input F]
//                       [--frames N] [--scale N] [--mute] [--wav F]
//                       [--boot-elf FILE] [--quiet] [--no-jit] [--gs-threads N]
//                       [--mc1 F] [--mc2 F]
//
// M8: --mc1/--mc2 F insert memory card files (cli::attach_card; a missing
// file is created formatted), written through as the game saves.
//
// M7: the window runs with the EE JIT on and the threaded GS (half the
// logical CPUs, at most 6) by default - both bit-identical to the plain
// paths (DECISIONS #66/#67); --no-jit / --gs-threads 0 give the plain paths.
//
// Boot is `ps2emu run`'s (cli::boot_from_image + attach_disc + load_elf).
// The loop runs Machine::run({frames: 1}), then shows Machine::last_frame()
// in a streaming texture, letterboxed to 4:3 in the window (scaling is
// presentation only). Pads: every frame the host state (pad_map.h) - or,
// with --input, the script's state for that frame - goes through an
// input::LiveInput stamped with the frame index the Machine samples next, so
// --record-input writes a script that `ps2emu run --input` replays to the
// same state hash.
//
// Pacing only ever delays between frames; nothing the host clock does
// reaches the emulation. With audio (48 kHz s16 stereo SDL queue), the loop
// waits while more than kAudioHighWaterMs is queued. When no samples arrive
// (--mute, no audio device, or a silent SPU2 path), it waits for the
// region's field period instead. A slower-than-real-time emulator just runs
// flat out (the timer deadline is re-based instead of bursting to catch up).
//
// Hotkeys: F5 save state to <exe dir>/<image stem>.state, F7 load it,
// F12 screenshot to <exe dir>/<image stem>_<frame>.png, Esc / window close
// quit. The title bar shows the frame index and the emulation speed.
#include <SDL.h>

#include <algorithm>
#include <cinttypes>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "card_file.h"
#include "cli_util.h"
#include "commands.h"
#include "common/audio.h"
#include "common/input.h"
#include "common/log.h"
#include "disc/block_device.h"
#include "gs/gs_crtc.h"
#include "machine/machine.h"
#include "pad_map.h"

using namespace ps2;

namespace {

enum ExitCode : int {
    kOk = 0,
    kUsage = 2,
    kFatal = 3,
    kHostError = 7,
};

constexpr u32 kAudioHighWaterMs = 100;
constexpr u32 kBytesPerAudioFrame = 4;  // s16 L + s16 R

struct Options {
    std::string image;
    std::string input;
    std::string record_input;
    s64 frames = -1;
    s64 scale = 2;
    bool mute = false;
    std::string wav;
    std::string boot_elf;
    bool quiet = false;
    bool jit = true;       ///< M7: the EE JIT is on in the window (--no-jit)
    bool vu_jit = true;    ///< M9: and the VU1 JIT (--no-vu-jit)
    s64 gs_threads = -1;   ///< M7: -1 = half the logical CPUs, at most 6 (--gs-threads N)
    std::string mc[2];     ///< M8: --mc1 / --mc2 memory card files
};

int usage() {
    std::fputs(
        "usage: ps2emu play <image> [--input F] [--record-input F] [--frames N] [--scale N]\n"
        "                   [--mute] [--wav F] [--boot-elf FILE] [--quiet] [--mc1 F] [--mc2 F]\n"
        "keys: arrows d-pad, X cross, C circle, Z square, S triangle, Enter start,\n"
        "      Backspace select, Q/W L1/R1, A/D L2/R2, V/B L3/R3, IJKL left stick,\n"
        "      numpad 8462 right stick; F5 save state, F7 load state, F12 screenshot,\n"
        "      Esc quit. A game controller (SDL standard mapping) works too.\n",
        stderr);
    return kUsage;
}

bool parse_s64(const char* s, s64& out) {
    char* end = nullptr;
    long long v = std::strtoll(s, &end, 0);
    if (!end || *end != '\0' || end == s || v < 0) return false;
    out = static_cast<s64>(v);
    return true;
}

int host_error(const char* what, const std::string& detail) {
    std::fprintf(stderr, "ps2emu play: %s%s%s\n", what, detail.empty() ? "" : ": ", detail.c_str());
    return kHostError;
}

/// Tees SPU2 output to the SDL queue (unless muted) and an optional WAV.
/// Never feeds anything back into the emulation.
class SdlAudio final : public AudioSink {
public:
    SDL_AudioDeviceID dev = 0;
    AudioSink* tee = nullptr;
    u64 pushed = 0;  ///< frames seen since the last take_pushed()

    void push(const s16* lr, u32 frames) override {
        if (tee) tee->push(lr, frames);
        if (dev) SDL_QueueAudio(dev, lr, frames * kBytesPerAudioFrame);
        pushed += frames;
    }
    u64 take_pushed() {
        const u64 n = pushed;
        pushed = 0;
        return n;
    }
};

/// Largest 4:3 rectangle centred in a w x h output.
SDL_Rect aspect_rect(int w, int h) {
    SDL_Rect r{0, 0, w, h};
    if (static_cast<s64>(w) * 3 > static_cast<s64>(h) * 4) {
        r.w = h * 4 / 3;
        r.x = (w - r.w) / 2;
    } else {
        r.h = w * 3 / 4;
        r.y = (h - r.h) / 2;
    }
    return r;
}

/// SDL_GetBasePath() (the exe's directory, with a trailing separator), or "".
std::string exe_dir() {
    char* p = SDL_GetBasePath();
    if (!p) return {};
    std::string s = p;
    SDL_free(p);
    return s;
}

struct Window {
    SDL_Window* win = nullptr;
    SDL_Renderer* ren = nullptr;
    SDL_Texture* tex = nullptr;
    u32 tex_w = 0, tex_h = 0;

    ~Window() {
        if (tex) SDL_DestroyTexture(tex);
        if (ren) SDL_DestroyRenderer(ren);
        if (win) SDL_DestroyWindow(win);
    }

    void present(const gs::Frame& f) {
        SDL_SetRenderDrawColor(ren, 0, 0, 0, 255);
        SDL_RenderClear(ren);
        if (f.width && f.height && f.rgba.size() >= static_cast<size_t>(f.width) * f.height) {
            if (!tex || tex_w != f.width || tex_h != f.height) {
                if (tex) SDL_DestroyTexture(tex);
                // gs::Frame pixels are u32 with R in bits 0-7 ... A in 24-31
                // (gs_crtc.h / encode_png): SDL's packed ABGR8888.
                tex = SDL_CreateTexture(ren, SDL_PIXELFORMAT_ABGR8888, SDL_TEXTUREACCESS_STREAMING,
                                        static_cast<int>(f.width), static_cast<int>(f.height));
                tex_w = f.width;
                tex_h = f.height;
                if (tex) SDL_SetTextureBlendMode(tex, SDL_BLENDMODE_NONE);
            }
            if (tex) {
                SDL_UpdateTexture(tex, nullptr, f.rgba.data(), static_cast<int>(f.width * 4u));
                int ow = 0, oh = 0;
                SDL_GetRendererOutputSize(ren, &ow, &oh);
                const SDL_Rect dst = aspect_rect(ow, oh);
                SDL_RenderCopy(ren, tex, nullptr, &dst);
            }
        }
        SDL_RenderPresent(ren);
    }
};

bool read_script(const std::string& path, input::InputScript& script, std::string* err) {
    std::vector<u8> text;
    if (!cli::read_whole_file(path, text)) {
        *err = "cannot read input script";
        return false;
    }
    return script.parse(std::string_view(reinterpret_cast<const char*>(text.data()), text.size()), err);
}

}  // namespace

int cmd_play(int argc, char** argv) {
    Options opt;
    for (int i = 0; i < argc; ++i) {
        std::string a = argv[i];
        if (a == "--frames" && i + 1 < argc) {
            if (!parse_s64(argv[++i], opt.frames)) return usage();
        } else if (a == "--scale" && i + 1 < argc) {
            if (!parse_s64(argv[++i], opt.scale) || opt.scale < 1 || opt.scale > 8) return usage();
        } else if (a == "--input" && i + 1 < argc) {
            opt.input = argv[++i];
        } else if (a == "--record-input" && i + 1 < argc) {
            opt.record_input = argv[++i];
        } else if (a == "--mute") {
            opt.mute = true;
        } else if (a == "--wav" && i + 1 < argc) {
            opt.wav = argv[++i];
        } else if (a == "--boot-elf" && i + 1 < argc) {
            opt.boot_elf = argv[++i];
        } else if (a == "--no-jit") {
            opt.jit = false;
        } else if (a == "--no-vu-jit") {
            opt.vu_jit = false;
        } else if (a == "--gs-threads" && i + 1 < argc) {
            if (!parse_s64(argv[++i], opt.gs_threads) || opt.gs_threads > 64) return usage();
        } else if ((a == "--mc1" || a == "--mc2") && i + 1 < argc) {
            opt.mc[a[4] - '1'] = argv[++i];
        } else if (a == "--quiet") {
            opt.quiet = true;
        } else if (!a.empty() && a[0] == '-') {
            return usage();
        } else if (opt.image.empty()) {
            opt.image = a;
        } else {
            return usage();
        }
    }
    if (opt.image.empty() && opt.boot_elf.empty()) return usage();
    if (!opt.quiet) g_log.enable(LogCh::ee_stdout);

    std::string err;
    input::InputScript script;
    const bool scripted = !opt.input.empty();
    if (scripted && !read_script(opt.input, script, &err)) return host_error(opt.input.c_str(), err);

    // --- boot (as `ps2emu run`) ---------------------------------------------------
    cli::Boot boot;
    if (!opt.image.empty() && !cli::boot_from_image(opt.image, opt.boot_elf.empty(), boot, &err))
        return host_error(opt.image.c_str(), err);
    if (!opt.boot_elf.empty()) {
        if (!cli::read_whole_file(opt.boot_elf, boot.elf)) return host_error("cannot read", opt.boot_elf);
        if (boot.boot2.empty()) boot.boot2 = opt.boot_elf;
    }
    MachineConfig cfg;
    cfg.region = cli::is_pal(boot.vmode) ? ee::Region::Pal : ee::Region::Ntsc;
    cfg.libc_fio_hook = false;
    // M7: full speed needs the JIT and the threaded GS; both are
    // bit-identical to the plain interpreter / single-threaded GS.
    cfg.jit = opt.jit;
    cfg.vu_jit = opt.vu_jit;
    if (opt.gs_threads < 0) {
        const unsigned hw = std::thread::hardware_concurrency();
        cfg.gs_threads = std::clamp(hw / 2u, 1u, 6u);
    } else {
        cfg.gs_threads = static_cast<unsigned>(opt.gs_threads);
    }
    Machine m(cfg);
    if (!opt.image.empty()) {
        std::unique_ptr<disc::BlockDevice> dev = disc::open_image(opt.image, &err);
        if (!dev || !m.attach_disc(std::move(dev), &err)) return host_error(opt.image.c_str(), err);
    }
    std::unique_ptr<cli::CardFile> cards[2];
    for (unsigned slot = 0; slot < 2; ++slot)
        if (!opt.mc[slot].empty() && !cli::attach_card(m, slot, opt.mc[slot], cards[slot], opt.quiet, &err))
            return host_error("memory card", err);
    if (!m.load_elf(boot.elf, boot.boot2, &err)) return host_error(boot.boot2.c_str(), err);
    const bool pal = cfg.region == ee::Region::Pal;
    if (!opt.quiet)
        std::fprintf(stderr, "ps2emu play: boot %s (%s, %s, entry %08x)\n", boot.boot2.c_str(),
                     boot.boot_id.empty() ? "?" : boot.boot_id.c_str(), pal ? "PAL" : "NTSC", m.elf_entry());

    input::LiveInput live;
    m.set_input(&live);
    WavWriter wav;
    SdlAudio audio;
    if (!opt.wav.empty()) {
        if (!wav.open(opt.wav)) return host_error("cannot write", opt.wav);
        audio.tee = &wav;
    }
    m.set_audio_sink(&audio);

    const std::string stem =
        opt.image.empty() ? std::filesystem::path(opt.boot_elf).stem().string()
                          : std::filesystem::path(opt.image).stem().string();

    // --- SDL ----------------------------------------------------------------------
    SDL_SetMainReady();
    if (SDL_Init(SDL_INIT_VIDEO | SDL_INIT_AUDIO | SDL_INIT_GAMECONTROLLER | SDL_INIT_EVENTS) != 0)
        return host_error("SDL_Init", SDL_GetError());
    SDL_SetHint(SDL_HINT_RENDER_SCALE_QUALITY, "linear");
    const std::string base = exe_dir();
    const std::string state_path = base + stem + ".state";
    int rc = kOk;
    bool loaded_state = false;
    {
        Window w;
        const int ww = static_cast<int>(640 * opt.scale), wh = static_cast<int>(480 * opt.scale);
        w.win = SDL_CreateWindow("ps2emu", SDL_WINDOWPOS_CENTERED, SDL_WINDOWPOS_CENTERED, ww, wh,
                                 SDL_WINDOW_RESIZABLE);
        if (w.win) w.ren = SDL_CreateRenderer(w.win, -1, SDL_RENDERER_ACCELERATED);
        if (w.win && !w.ren) w.ren = SDL_CreateRenderer(w.win, -1, SDL_RENDERER_SOFTWARE);
        if (!w.win || !w.ren) {
            SDL_Quit();
            return host_error("cannot create the window", SDL_GetError());
        }

        if (!opt.mute) {
            SDL_AudioSpec want{}, have{};
            want.freq = static_cast<int>(kAudioRate);
            want.format = AUDIO_S16SYS;
            want.channels = 2;
            want.samples = 1024;
            audio.dev = SDL_OpenAudioDevice(nullptr, 0, &want, &have, 0);
            if (!audio.dev)
                std::fprintf(stderr, "ps2emu play: no audio device (%s); pacing by the timer\n", SDL_GetError());
            else
                SDL_PauseAudioDevice(audio.dev, 0);
        }
        const u32 high_water = kAudioRate * kBytesPerAudioFrame * kAudioHighWaterMs / 1000u;

        SDL_GameController* pad = nullptr;
        const u64 freq = SDL_GetPerformanceFrequency();
        // Field period in performance-counter ticks: NTSC 1001/60000 s, PAL 1/50 s.
        const u64 period = pal ? freq / 50u : freq * 1001u / 60000u;
        u64 deadline = SDL_GetPerformanceCounter();
        u64 speed_t0 = deadline;
        u64 speed_frames = 0;
        unsigned speed_pct = 0;
        s64 ran = 0;
        bool running = true, halted = false;
        RunResult r;
        while (running) {
            SDL_Event e;
            while (SDL_PollEvent(&e)) {
                if (e.type == SDL_QUIT) {
                    running = false;
                } else if (e.type == SDL_CONTROLLERDEVICEADDED && !pad) {
                    pad = SDL_GameControllerOpen(e.cdevice.which);
                    if (pad && !opt.quiet)
                        std::fprintf(stderr, "ps2emu play: controller %s\n", SDL_GameControllerName(pad));
                } else if (e.type == SDL_CONTROLLERDEVICEREMOVED && pad &&
                           e.cdevice.which == SDL_JoystickInstanceID(SDL_GameControllerGetJoystick(pad))) {
                    SDL_GameControllerClose(pad);
                    pad = nullptr;
                } else if (e.type == SDL_KEYDOWN && !e.key.repeat) {
                    const SDL_Scancode k = e.key.keysym.scancode;
                    if (k == SDL_SCANCODE_ESCAPE) {
                        running = false;
                    } else if (k == SDL_SCANCODE_F5) {
                        std::vector<u8> st;
                        if (m.save_state(st, &err) && cli::write_whole_file(state_path, st.data(), st.size()))
                            std::fprintf(stderr, "ps2emu play: saved %s (frame %" PRIu64 ")\n", state_path.c_str(),
                                         m.frames());
                        else
                            std::fprintf(stderr, "ps2emu play: cannot save %s %s\n", state_path.c_str(), err.c_str());
                    } else if (k == SDL_SCANCODE_F7) {
                        std::vector<u8> st;
                        if (cli::read_whole_file(state_path, st) && m.load_state(st, &err)) {
                            std::fprintf(stderr, "ps2emu play: loaded %s (frame %" PRIu64 ")\n", state_path.c_str(),
                                         m.frames());
                            halted = false;
                            loaded_state = true;
                        } else {
                            std::fprintf(stderr, "ps2emu play: cannot load %s %s\n", state_path.c_str(), err.c_str());
                        }
                    } else if (k == SDL_SCANCODE_F12) {
                        std::vector<u8> png;
                        char name[32];
                        std::snprintf(name, sizeof name, "_%05" PRIu64 ".png", m.last_frame_index());
                        const std::string path = base + stem + name;
                        if (gs::encode_png(m.last_frame(), png) && cli::write_whole_file(path, png.data(), png.size()))
                            std::fprintf(stderr, "ps2emu play: screenshot %s\n", path.c_str());
                        else
                            std::fprintf(stderr, "ps2emu play: cannot write %s\n", path.c_str());
                    }
                }
            }
            if (!running) break;

            if (halted) {
                w.present(m.last_frame());
                SDL_Delay(16);
                continue;
            }

            // The Machine samples the pads at the next VblankStart, for frame
            // frames() + 1 (machine.cpp vblank_start_hook).
            const u64 next = m.frames() + 1;
            for (unsigned p = 0; p < input::kPorts; ++p) {
                if (scripted)
                    live.set(p, script.at(next, p), next);
                else if (p == 0)
                    live.set(p, sdl::poll_pad(SDL_GetKeyboardState(nullptr), pad), next);
            }
            RunBudget budget;
            budget.frames = 1;
            budget.sync_gs = false;  // the GS thread draws on into the next frame (M9); present lags <= kCaptureLag
            r = m.run(budget);
            ++ran;
            ++speed_frames;
            std::fflush(g_log.sink());
            if (r.reason != StopReason::BudgetFrames) {
                halted = true;
                std::fprintf(stderr, "ps2emu play: stopped (%s, exit code %d) at frame %" PRIu64 "\n",
                             stop_reason_name(r.reason), r.exit_code, r.frames);
                if (r.reason == StopReason::Fatal || r.reason == StopReason::Trampoline) rc = kFatal;
                SDL_SetWindowTitle(w.win, ("ps2emu - " + boot.boot_id + " - stopped: " +
                                           stop_reason_name(r.reason)).c_str());
                if (opt.frames >= 0) running = false;
            }
            if (opt.frames >= 0 && ran >= opt.frames) running = false;
            w.present(m.last_frame());

            // --- pacing (delays only) ------------------------------------------------
            const bool audio_paced = audio.dev && audio.take_pushed() > 0;
            if (audio_paced) {
                while (SDL_GetQueuedAudioSize(audio.dev) > high_water) SDL_Delay(1);
                deadline = SDL_GetPerformanceCounter();
            } else {
                deadline += period;
                const u64 now = SDL_GetPerformanceCounter();
                if (now + period < deadline || now > deadline + 4 * period) {
                    deadline = now;  // far behind (or clock oddity): no catch-up burst
                } else if (now < deadline) {
                    const u64 ms = (deadline - now) * 1000u / freq;
                    if (ms) SDL_Delay(static_cast<Uint32>(ms));
                }
            }

            const u64 now = SDL_GetPerformanceCounter();
            if (now - speed_t0 >= freq / 2u || !running || halted) {
                const u64 dt = now - speed_t0;
                if (dt) speed_pct = static_cast<unsigned>(speed_frames * period * 100u / dt);
                speed_t0 = now;
                speed_frames = 0;
                if (!halted) {
                    char title[160];
                    std::snprintf(title, sizeof title, "ps2emu - %s - frame %" PRIu64 " - %u%%",
                                  boot.boot_id.empty() ? stem.c_str() : boot.boot_id.c_str(), m.frames(), speed_pct);
                    SDL_SetWindowTitle(w.win, title);
                }
            }
        }
        if (audio.dev) SDL_CloseAudioDevice(audio.dev);
        audio.dev = 0;
        if (pad) SDL_GameControllerClose(pad);
    }
    SDL_Quit();
    m.set_audio_sink(nullptr);
    wav.close();

    if (!opt.record_input.empty()) {
        std::string text = "# ps2emu play --record-input: " + (opt.image.empty() ? opt.boot_elf : opt.image) + "\n";
        if (loaded_state)
            text += "# WARNING: a state was loaded (F7) during recording; frames are not monotonic and this\n"
                    "# script does not replay from boot.\n";
        text += live.recording();
        if (!cli::write_whole_file(opt.record_input, text.data(), text.size()))
            return host_error("cannot write", opt.record_input);
    }
    if (!opt.quiet)
        std::fprintf(stderr, "ps2emu play: %" PRIu64 " frames, state_hash %016" PRIx64 ", last_frame %" PRIu64
                     " %ux%u crc %08x\n",
                     m.frames(), m.state_hash(), m.last_frame_index(), m.last_frame().width, m.last_frame().height,
                     m.last_frame().crc());
    return rc;
}
