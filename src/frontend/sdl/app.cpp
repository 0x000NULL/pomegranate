#include "app.h"

#include <SDL3/SDL.h>
#include <SDL3/SDL_main.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cctype>
#include <cinttypes>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <ctime>
#include <deque>
#include <filesystem>
#include <memory>
#include <optional>
#include <string>
#include <thread>
#include <vector>

#include "cli_util.h"
#include "common/counters.h"
#include "gpu/vk.h"
#include "common/phase.h"
#include "common/savestate.h"
#include "iop/memcard_write.h"
#include "gs/gs_crtc.h"
#include "iop/iop_regs.h"
#include "pad_map.h"
#include "ui/assets.h"
#include "ui/cards.h"
#include "ui/config.h"
#include "ui/image_io.h"
#include "ui/library.h"
#include "ui/icon_sys.h"
#include "ui/screens/bench.h"
#include "ui/screens/library.h"
#include "ui/screens/memory_cards.h"
#include "ui/screens/paused.h"
#include "ui/screens/save_states.h"
#include "ui/screens/settings.h"
#include "ui/settings.h"
#include "ui/slots.h"
#include "ui/svg.h"
#include "ui/widgets.h"

namespace ps2::sdl {

namespace fs = std::filesystem;

namespace {

enum ExitCode : int { kOk = 0, kFatal = 3, kScriptFailed = 4, kHostError = 7 };

constexpr u32 kBytesPerAudioFrame = 4;
constexpr u16 kDeviceSamples = 512;  // the device's own buffer: 10.7 ms at 48 kHz

/// The Settings delay (40 / 80 / 120 ms) is the whole way from the SPU2 to
/// the speaker: the device buffer, one emulated frame of samples arriving at
/// once, and what may wait in the SDL audio stream. The stream gets what is left, at
/// least 16 ms so a slow frame does not empty it (M11's target: <= 80 ms).
u32 queue_ms(int delay_ms, bool pal) {
    const int device = int(kDeviceSamples * 1000 / kAudioRate);
    const int frame = pal ? 20 : 17;
    return u32(std::max(16, delay_ms - device - frame));
}
constexpr u64 kCoverAfterFrames = 1800;  // SCREENS.md: a quit capture becomes the cover after this much play
constexpr Uint64 kToastMs = 2000;

std::string exe_dir() {
    const char* p = SDL_GetBasePath();  // owned by SDL
    return p ? std::string(p) : std::string();
}

bool read_text(const std::string& path, std::string& out) {
    std::vector<u8> b;
    if (!cli::read_whole_file(path, b)) return false;
    out.assign(b.begin(), b.end());
    return true;
}

bool write_atomic(const std::string& path, const std::string& data) {
    return cli::write_atomic(path, data.data(), data.size());
}

ui::Color mean_colour(const ui::Image& img) {
    if (img.empty()) return {};
    u64 r = 0, g = 0, b = 0;
    for (u32 p : img.px) r += p & 0xFF, g += (p >> 8) & 0xFF, b += (p >> 16) & 0xFF;
    const u64 n = img.px.size();
    return {u8(r / n), u8(g / n), u8(b / n), 255};
}

std::string safe_name(std::string s) {
    for (char& c : s)
        if (c == '/' || c == '\\' || c == ':' || c == '*' || c == '?' || c == '"' || c == '<' || c == '>' || c == '|')
            c = '_';
    return s;
}

// ---- window -------------------------------------------------------------------

struct Video {
    SDL_Window* win = nullptr;
    SDL_Renderer* ren = nullptr;
    SDL_Texture* game = nullptr;
    u32 gw = 0, gh = 0;
    SDL_Texture* ui = nullptr;
    int uw = 0, uh = 0;
    float dpi = 1;

    ~Video() { destroy(); }
    void destroy() {
        if (game) SDL_DestroyTexture(game);
        if (ui) SDL_DestroyTexture(ui);
        if (ren) SDL_DestroyRenderer(ren);
        if (win) SDL_DestroyWindow(win);
        game = ui = nullptr;
        ren = nullptr;
        win = nullptr;
    }
    void output(int& w, int& h) const { SDL_GetRenderOutputSize(ren, &w, &h); }
    /// Pixels per design px: the backing-store ratio (macOS, Wayland) times
    /// the display's DPI scale where the window is DPI-aware (Windows).
    float scale() const {
        int ww = 0, wh = 0, ow = 0, oh = 0;
        SDL_GetWindowSize(win, &ww, &wh);
        output(ow, oh);
        const float ratio = ww > 0 ? float(ow) / float(ww) : 1.0f;
        return std::max(1.0f, ratio * dpi);
    }
    void upload_game(const gs::Frame& f) {
        if (!f.width || !f.height || f.rgba.size() < size_t(f.width) * f.height) return;
        if (!game || gw != f.width || gh != f.height) {
            if (game) SDL_DestroyTexture(game);
            // gs::Frame pixels are R | G << 8 | B << 16 | A << 24: SDL's packed ABGR8888.
            game = SDL_CreateTexture(ren, SDL_PIXELFORMAT_ABGR8888, SDL_TEXTUREACCESS_STREAMING, int(f.width),
                                     int(f.height));
            gw = f.width, gh = f.height;
            if (game) SDL_SetTextureBlendMode(game, SDL_BLENDMODE_NONE);
        }
        if (game) SDL_UpdateTexture(game, nullptr, f.rgba.data(), int(f.width * 4u));
    }
    void upload_ui(const ui::Canvas& c) {
        if (!ui || uw != c.width() || uh != c.height()) {
            if (ui) SDL_DestroyTexture(ui);
            ui = SDL_CreateTexture(ren, SDL_PIXELFORMAT_ABGR8888, SDL_TEXTUREACCESS_STREAMING, c.width(), c.height());
            uw = c.width(), uh = c.height();
            if (ui) {
                SDL_SetTextureBlendMode(ui, SDL_BLENDMODE_BLEND);
                SDL_SetTextureScaleMode(ui, SDL_SCALEMODE_LINEAR);
            }
        }
        if (ui) SDL_UpdateTexture(ui, nullptr, c.pixels().data(), c.width() * 4);
    }
};

// ---- input --------------------------------------------------------------------

std::optional<ui::InputEv> key_event(const SDL_KeyboardEvent& k) {
    using ui::Act;
    Act a = Act::None;
    switch (k.scancode) {
    case SDL_SCANCODE_UP: a = Act::Up; break;
    case SDL_SCANCODE_DOWN: a = Act::Down; break;
    case SDL_SCANCODE_LEFT: a = Act::Left; break;
    case SDL_SCANCODE_RIGHT: a = Act::Right; break;
    case SDL_SCANCODE_RETURN:
    case SDL_SCANCODE_KP_ENTER: a = Act::Confirm; break;
    case SDL_SCANCODE_ESCAPE: a = Act::Back; break;
    case SDL_SCANCODE_TAB: a = Act::Tab; break;
    case SDL_SCANCODE_F2: a = Act::F2; break;
    case SDL_SCANCODE_F5: a = Act::F5; break;
    case SDL_SCANCODE_F7: a = Act::F7; break;
    case SDL_SCANCODE_F8: a = Act::F8; break;
    case SDL_SCANCODE_F9: a = Act::F9; break;
    case SDL_SCANCODE_F10: a = Act::F10; break;
    case SDL_SCANCODE_F12: a = Act::F12; break;
    case SDL_SCANCODE_DELETE: a = Act::Delete; break;
    case SDL_SCANCODE_BACKSPACE: a = Act::Backspace; break;
    case SDL_SCANCODE_C: a = Act::Copy; break;
    case SDL_SCANCODE_H: a = Act::Hash; break;
    case SDL_SCANCODE_N: a = Act::Step; break;
    case SDL_SCANCODE_SPACE: a = Act::Pause; break;
    default: return std::nullopt;
    }
    return ui::InputEv{a, ui::Device::Key, {}};
}

std::optional<ui::InputEv> pad_event(const SDL_GamepadButtonEvent& b) {
    using ui::Act;
    Act a = Act::None;
    switch (SDL_GamepadButton(b.button)) {
    case SDL_GAMEPAD_BUTTON_DPAD_UP: a = Act::Up; break;
    case SDL_GAMEPAD_BUTTON_DPAD_DOWN: a = Act::Down; break;
    case SDL_GAMEPAD_BUTTON_DPAD_LEFT: a = Act::Left; break;
    case SDL_GAMEPAD_BUTTON_DPAD_RIGHT: a = Act::Right; break;
    case SDL_GAMEPAD_BUTTON_SOUTH: a = Act::Confirm; break;  // cross
    case SDL_GAMEPAD_BUTTON_EAST: a = Act::Back; break;     // circle
    case SDL_GAMEPAD_BUTTON_WEST: a = Act::Square; break;
    case SDL_GAMEPAD_BUTTON_NORTH: a = Act::Tab; break;  // triangle
    case SDL_GAMEPAD_BUTTON_START: a = Act::Start; break;
    case SDL_GAMEPAD_BUTTON_LEFT_SHOULDER: a = Act::L1; break;
    case SDL_GAMEPAD_BUTTON_RIGHT_SHOULDER: a = Act::R1; break;
    case SDL_GAMEPAD_BUTTON_GUIDE: a = Act::Back; break;
    case SDL_GAMEPAD_BUTTON_BACK: a = Act::Delete; break;  // SELECT
    default: return std::nullopt;
    }
    return ui::InputEv{a, ui::Device::Pad, {}};
}

// ---- --ui-script ----------------------------------------------------------------

/// Scripted events for gui_smoke: one command per line, run one per loop
/// iteration (`wait N` holds for N iterations):
///   wait N | key NAME (SDL scancode name) | text STRING
///   expect library|game|paused|states|settings|cards | shot FILE.png | quit
///   window fullscreen|windowed (the window's state, for --fullscreen)
struct UiScript {
    struct Step {
        std::string cmd, arg;
    };
    std::vector<Step> steps;
    size_t pc = 0;
    int waiting = 0;
    bool failed = false;
    std::string pushed_text;  // the pushed text event's characters

    bool load(const std::string& path, std::string* err) {
        std::string text;
        if (!read_text(path, text)) {
            *err = "cannot read " + path;
            return false;
        }
        size_t i = 0;
        while (i < text.size()) {
            size_t j = text.find('\n', i);
            if (j == std::string::npos) j = text.size();
            std::string line = text.substr(i, j - i);
            i = j + 1;
            while (!line.empty() && (line.back() == '\r' || line.back() == ' ')) line.pop_back();
            if (line.empty() || line[0] == '#') continue;
            const size_t sp = line.find(' ');
            steps.push_back({line.substr(0, sp), sp == std::string::npos ? "" : line.substr(sp + 1)});
        }
        return true;
    }
    bool done() const { return pc >= steps.size(); }
};

// ---- the app ----------------------------------------------------------------------

enum class Screen { Library, Game, Paused, States, Settings, Cards, Bench };

ui::Image to_image(const gs::Frame& f) {
    return {int(f.width), int(f.height), f.rgba};
}

ui::LocalTime local_now(s64* utc = nullptr) {
    const std::time_t t = std::time(nullptr);
    if (utc) *utc = s64(t);
    std::tm tm{};
#if defined(_WIN32)
    localtime_s(&tm, &t);
#else
    localtime_r(&t, &tm);
#endif
    return {tm.tm_year + 1900, tm.tm_mon + 1, tm.tm_mday, tm.tm_hour, tm.tm_min};
}

/// File modification time as seconds since 1970 (0 if absent).
s64 file_time(const std::string& path) {
    std::error_code ec;
    const auto t = fs::last_write_time(path, ec);
    if (ec) return 0;
    const auto sys = std::chrono::time_point_cast<std::chrono::seconds>(
        t - fs::file_time_type::clock::now() + std::chrono::system_clock::now());
    return s64(sys.time_since_epoch().count());
}

class App {
public:
    explicit App(const AppOptions& o) : opt_(o) {}
    int run();

private:
    AppOptions opt_;
    Video v_;
    SDL_AudioStream* audio_ = nullptr;  // bound to the default playback device
    SDL_Gamepad* pad_ = nullptr;
    Screen screen_ = Screen::Library;
    bool running_ = true, dirty_ = true;
    int rc_ = kOk;
    // base_: the exe's folder (the default games folder); data_: where every
    // file the window writes goes (--data, else base_; DECISIONS #101).
    std::string base_, data_, games_dir_, cache_dir_, cards_dir_;

    // Library
    ui::LibraryIndex index_;
    std::vector<ui::GameEntry> games_;
    std::vector<std::unique_ptr<ui::Image>> covers_;
    ui::LibraryModel lib_;
    ui::LibraryState lib_state_;
    ui::Canvas canvas_;

    // Game
    std::unique_ptr<Session> s_;
    bool first_session_ = true, this_is_first_ = false;
    s64 ran_ = 0;
    u64 deadline_ = 0, speed_t0_ = 0, speed_frames_ = 0;
    unsigned speed_pct_ = 0;
    struct Toast {
        std::string text;
        Uint64 until = 0;
    };
    std::deque<Toast> toasts_;

    // Slots, Paused, Save states (G3)
    std::string states_dir_;
    std::array<ui::SlotInfo, ui::kSlots> slots_;
    std::array<ui::Image, ui::kSlots> slot_full_, slot_thumb_;
    int cur_slot_ = -1;  // the slot F5 / F7 use in game: the last one saved or loaded
    ui::Image paused_frame_;
    ui::PausedModel paused_;
    ui::PausedState paused_state_;
    ui::StatesModel states_;
    ui::StatesState states_state_;
    Uint64 hold_since_ = 0;  // SELECT+START held since (0 = not held)

    // Settings (G4): ps2emu.toml in the data folder
    ui::Config config_;
    ui::Settings settings_;
    ResolvedKeys keys_;
    bool toml_fullscreen_ = false;  // what ps2emu.toml says; --fullscreen never changes it
    ui::SettingsModel settings_model_;
    ui::SettingsState settings_state_;
    // M12 G6: the graphics card, looked for once (probe_gpu).
    bool gpu_probed_ = false;
    std::string gpu_name_;  // "" = no Vulkan device
    bool gpu_auto_ = false;  // Renderer Automatic uses it: not a CPU device, draws on the GPU
    void probe_gpu();
    MachineConfig::GsKind renderer_kind();
    Screen settings_from_ = Screen::Library;

    // Memory cards (G5)
    ui::CardsModel cards_;
    ui::CardsState cards_state_;
    Screen cards_from_ = Screen::Library;

    // Bench (G6): the phase sampler runs only while Bench is open.
    struct Sampler {
        std::atomic<bool> on{false};
        std::atomic<u64> phase[phase::Count]{}, front[phase::FrontCount]{}, worker[phase::kWorkerTags]{}, total{0};
        std::thread th;
    };
    Sampler sampler_;
    ui::BenchModel bench_;
    bool bench_paused_ = false, bench_step_ = false;
    Uint64 bench_drawn_ = 0;
    std::deque<ui::BenchFrame> bench_frames_;
    u64 bench_jit0_ = 0, bench_jit_frame_ = 0;

    UiScript script_;
    bool scripted_ = false;

    bool init();
    void scan();
    void build_library_model();
    std::string cover_path(const ui::GameEntry& g) const;
    bool start_game(SessionConfig cfg, bool from_library);
    void end_game();
    void handle(const SDL_Event& e);
    void library_input(const ui::InputEv& ev);
    void game_key(SDL_Scancode k);
    void frame_library();
    void frame_game();
    void present_game(bool draw_overlay);
    void toast(std::string text);
    void script_tick();
    bool shot(const std::string& path);

    void refresh_slots();
    bool save_slot(int slot);
    bool load_slot(int slot);
    enum class LoadFail { None, Read, Backup, State };
    /// Loads a used slot into the running game; on Backup `err` is the card
    /// number, on State the load error.
    LoadFail try_load_slot(int slot, std::string* err);
    void load_start_slot();
    void open_paused();
    void resume_game();
    void reset_game();
    void build_menus();
    void frame_menu();
    void paused_input(const ui::InputEv& ev);
    void states_input(const ui::InputEv& ev);
    std::string card_text() const;

    void open_settings();
    void settings_input(const ui::InputEv& ev);
    void apply_settings(const ui::Settings& before);
    std::string card_file(int slot) const;

    void open_cards();
    void build_cards();
    void cards_input(const ui::InputEv& ev);

    void open_bench();
    void close_bench();
    void bench_input(const ui::InputEv& ev);
    void build_bench();
    void frame_bench();
    void pace();
};

bool App::init() {
    // SDL3 is per-monitor DPI aware on Windows and filters textures linearly
    // by default (SDL2 needed hints for both, DECISIONS #107).
    SDL_SetMainReady();
    SDL_SetHint(SDL_HINT_AUDIO_DEVICE_SAMPLE_FRAMES, std::to_string(kDeviceSamples).c_str());
    if (!SDL_Init(SDL_INIT_VIDEO | SDL_INIT_AUDIO | SDL_INIT_GAMEPAD | SDL_INIT_EVENTS)) {
        std::fprintf(stderr, "ps2emu: SDL_Init: %s\n", SDL_GetError());
        return false;
    }
#if defined(_WIN32)
    // DPI-aware on Windows: window sizes are pixels, so the interface scales
    // by the display's DPI itself (96 = 100 %; SDL3 gives it as the content
    // scale), in quarter steps.
    const float content = SDL_GetDisplayContentScale(SDL_GetPrimaryDisplay());
    if (content > 0) v_.dpi = std::clamp(std::round(content * 4) / 4, 1.0f, 3.0f);
#endif
    base_ = exe_dir();
    data_ = base_;
    if (!opt_.data_dir.empty()) {
        // --data: created if missing; nothing is copied from beside the exe.
        std::error_code ec;
        fs::path d = fs::absolute(opt_.data_dir, ec);
        if (!ec) fs::create_directories(d, ec);
        if (ec || !fs::is_directory(d, ec)) {
            std::fprintf(stderr, "ps2emu: cannot create data folder %s: %s\n", opt_.data_dir.c_str(),
                         ec ? ec.message().c_str() : "not a folder");
            return false;
        }
        data_ = (d / "").string();
    }
    std::string cfg_text;
    if (read_text(data_ + "ps2emu.toml", cfg_text)) config_.load(cfg_text);
    settings_.load(config_);
    toml_fullscreen_ = settings_.fullscreen;
    if (opt_.fullscreen) settings_.fullscreen = true;  // this run only (DECISIONS #102)
    keys_ = ResolvedKeys::from(settings_.keys);
    // SDL_GameControllerDB (Phase 2 dependency) on top of SDL's own mappings.
    const ui::Blob db = ui::asset("gamecontrollerdb.txt");
    if (db.data) SDL_AddGamepadMappingsFromIO(SDL_IOFromConstMem(db.data, db.size), true);
    const bool in_game = !opt_.game.image.empty() || !opt_.game.boot_elf.empty();
    const int ww = in_game ? int(640 * opt_.scale) : int(1280 * v_.dpi);
    const int wh = in_game ? int(480 * opt_.scale) : int(800 * v_.dpi);
    // Centred by default; full screen with no mode set is the desktop's.
    v_.win = SDL_CreateWindow("ps2emu", ww, wh,
                              SDL_WINDOW_RESIZABLE | SDL_WINDOW_HIGH_PIXEL_DENSITY |
                                  (settings_.fullscreen ? SDL_WINDOW_FULLSCREEN : 0));
    if (v_.win) {
        SDL_SetWindowMinimumSize(v_.win, int(960 * v_.dpi), int(640 * v_.dpi) / (in_game ? 2 : 1));
        v_.ren = SDL_CreateRenderer(v_.win, nullptr);
        if (!v_.ren) v_.ren = SDL_CreateRenderer(v_.win, SDL_SOFTWARE_RENDERER);
        if (v_.ren) SDL_SetRenderVSync(v_.ren, settings_.vsync ? 1 : 0);
    }
    if (!v_.win || !v_.ren) {
        std::fprintf(stderr, "ps2emu: cannot create the window: %s\n", SDL_GetError());
        return false;
    }
    if (!opt_.mute) {
        // A stream on the default device: SDL converts to the device's own
        // format; what waits in the stream is SDL2's queue (the device buffer
        // is kDeviceSamples, by the hint above).
        const SDL_AudioSpec want{SDL_AUDIO_S16, 2, int(kAudioRate)};
        audio_ = SDL_OpenAudioDeviceStream(SDL_AUDIO_DEVICE_DEFAULT_PLAYBACK, &want, nullptr, nullptr);
        if (!audio_)
            std::fprintf(stderr, "ps2emu: no audio device (%s); pacing by the timer\n", SDL_GetError());
        else
            SDL_ResumeAudioStreamDevice(audio_);
    }
    std::error_code ec;
    games_dir_ = opt_.games_dir.empty() ? settings_.games_dir : opt_.games_dir;
    if (games_dir_.empty()) {
        games_dir_ = base_ + "roms";
        if (!fs::is_directory(games_dir_, ec) && fs::is_directory("roms", ec)) games_dir_ = "roms";
    }
    cache_dir_ = data_ + "cache";
    cards_dir_ = data_ + "cards";
    states_dir_ = data_ + "states";
    fs::create_directories(fs::path(cache_dir_) / "covers", ec);
    std::string idx;
    if (read_text(cache_dir_ + "/library.tsv", idx)) index_.load(idx);
    if (!opt_.ui_script.empty()) {
        std::string err;
        if (!script_.load(opt_.ui_script, &err)) {
            std::fprintf(stderr, "ps2emu: %s\n", err.c_str());
            return false;
        }
        scripted_ = true;
    }
    return true;
}

std::string App::cover_path(const ui::GameEntry& g) const {
    const std::string key = g.serial.empty() ? fs::path(g.file).stem().string() : g.serial;
    return cache_dir_ + "/covers/" + safe_name(key) + ".png";
}

void App::scan() {
    std::string err;
    games_ = ui::scan_games(games_dir_, index_, &err);
    write_atomic(cache_dir_ + "/library.tsv", index_.save());
    build_library_model();
}

void App::build_library_model() {
    lib_.items.clear();
    covers_.clear();
    std::string shown = games_dir_;
    std::replace(shown.begin(), shown.end(), '\\', '/');
    if (!shown.empty() && shown.back() != '/') shown += '/';
    const std::string b = [&] {
        std::string s = base_;
        std::replace(s.begin(), s.end(), '\\', '/');
        return s;
    }();
    if (!b.empty() && shown.rfind(b, 0) == 0) shown = shown.substr(b.size());
    lib_.folder = shown;
    std::vector<ui::CardSave> card[2];
    for (int i = 0; i < 2; ++i) {
        std::vector<u8> img;
        const std::string path = card_file(i);
        if (cli::read_whole_file(path, img)) card[i] = ui::card_saves(img);
    }
    for (const ui::GameEntry& g : games_) {
        ui::LibraryItem it;
        it.title = g.title;
        it.serial = g.serial;
        it.region = ui::region_of(g.serial, g.vmode);
        it.disc = ui::disc_line(g);
        it.tested = ui::tier_sentence(g.tier);
        it.readable = g.readable;
        it.error = g.error;
        it.card = ui::card_line(g.serial, card[0], card[1]);
        // The newest slot: the "Last state" row, and its picture is the cover.
        const std::string stem = fs::path(g.file).stem().string();
        const auto slots = ui::list_slots(states_dir_, stem);
        const int newest = ui::newest_slot(slots);
        std::string cover_file = cover_path(g);
        if (newest >= 0) {
            const ui::SlotMeta& sm = slots[size_t(newest)].meta;
            it.last_state = "Slot " + std::to_string(newest) + " \xC2\xB7 FR " + ui::frame_number(sm.frame) +
                            " \xC2\xB7 " + ui::play_time(sm.play_seconds);
            if (sm.saved_at) it.last_state += " \xC2\xB7 " + ui::when_text(sm.saved_local, local_now());
            const std::string png_path = ui::slot_paths(states_dir_, stem, newest).png;
            std::error_code ec;
            if (fs::exists(png_path, ec)) cover_file = png_path;
        }
        std::vector<u8> png;
        auto img = std::make_unique<ui::Image>();
        if (cli::read_whole_file(cover_file, png) && ui::decode_png(png, *img)) {
            it.cover = img.get();
            it.spine.color = ui::spine_color_from(mean_colour(*img));
            covers_.push_back(std::move(img));
        } else {
            it.spine.color = ui::spine_fallback(g.serial.empty() ? g.file : g.serial);
        }
        it.spine.title = g.title;
        it.spine.serial = g.serial;
        it.spine.format = g.format;
        it.spine.unreadable = !g.readable;
        if (!g.readable) it.spine.title = g.file;
        lib_.items.push_back(std::move(it));
    }
    dirty_ = true;
}

void App::probe_gpu() {
    if (gpu_probed_) return;
    gpu_probed_ = true;
    std::string err;
    if (std::unique_ptr<gpu::Context> vk = gpu::Context::create(&err)) {
        gpu_name_ = vk->device_name();
        gpu_auto_ = !vk->is_cpu() && vk->int64();
    } else if (!opt_.game.quiet) {
        std::fprintf(stderr, "ps2emu: no graphics card for drawing: %s\n", err.c_str());
    }
}

MachineConfig::GsKind App::renderer_kind() {
    using K = MachineConfig::GsKind;
    if (opt_.gs == "gpu") return K::Gpu;
    if (opt_.gs == "soft") return K::Soft;
    switch (settings_.renderer) {
    case ui::Renderer::Gpu: return K::Gpu;
    case ui::Renderer::Software: return K::Soft;
    case ui::Renderer::Auto: break;
    }
    probe_gpu();
    return gpu_auto_ ? K::Gpu : K::Soft;
}

bool App::start_game(SessionConfig cfg, bool from_library) {
    // M12 G6: the renderer (Settings, or --gs for this run) for every start.
    cfg.gs = renderer_kind();
    if (from_library) {
        std::error_code ec;
        fs::create_directories(cards_dir_, ec);
        for (int i = 0; i < 2; ++i)
            if (cfg.mc[i].empty()) cfg.mc[i] = card_file(i);
        // Speed settings (bit-identical either way) take effect here.
        cfg.jit = cfg.vu_jit = settings_.recompiler;
        cfg.gs_threads = settings_.drawing;
    }
    auto s = std::make_unique<Session>();
    std::string err;
    const bool started = s->start(cfg, audio_, &err);
    if (started) s->set_volume(settings_.volume);
    if (!started) {
        std::fprintf(stderr, "ps2emu: %s\n", err.c_str());
        lib_.notice = "Can't start " + fs::path(cfg.image.empty() ? cfg.boot_elf : cfg.image).filename().string() +
                      ": " + err;
        dirty_ = true;
        return false;
    }
    s_ = std::move(s);
    if (!s_->gs_note().empty()) toast("GRAPHICS CARD UNAVAILABLE; DRAWING IN SOFTWARE");
    if (!s_->card_note().empty()) toast("CARDS 1 AND 2 ARE THE SAME FILE; CARD 2 LEFT EMPTY");
    ui::migrate_legacy_state(data_, states_dir_, s_->stem());
    cur_slot_ = -1;
    hold_since_ = 0;
    this_is_first_ = first_session_;
    first_session_ = false;
    lib_.notice.clear();
    screen_ = Screen::Game;
    SDL_StopTextInput(v_.win);
    if (audio_) SDL_ClearAudioStream(audio_);
    ran_ = 0;
    deadline_ = speed_t0_ = SDL_GetPerformanceCounter();
    speed_frames_ = 0;
    dirty_ = true;
    return true;
}

void App::end_game() {
    if (!s_) return;
    close_bench();
    Machine& m = s_->machine();
    // The cover: the first quit capture after enough play (never box art).
    if (m.frames() >= kCoverAfterFrames && !s_->image().empty()) {
        ui::GameEntry g;
        g.serial = s_->boot_id();
        g.file = fs::path(s_->image()).filename().string();
        const std::string path = cover_path(g);
        std::error_code ec;
        std::vector<u8> png;
        if (!fs::exists(path, ec) && gs::encode_png(m.last_frame(), png))
            cli::write_whole_file(path, png.data(), png.size());
    }
    if (this_is_first_ && !opt_.record_input.empty()) {
        std::string text = "# ps2emu play --record-input: " + (s_->image().empty() ? opt_.game.boot_elf : s_->image()) +
                           "\n";
        if (s_->loaded_state())
            text += "# WARNING: a state was loaded (F7) during recording; frames are not monotonic and this\n"
                    "# script does not replay from boot.\n";
        text += s_->recording();
        if (!cli::write_whole_file(opt_.record_input, text.data(), text.size()))
            std::fprintf(stderr, "ps2emu: cannot write %s\n", opt_.record_input.c_str());
    }
    if (!opt_.game.quiet)
        std::fprintf(stderr,
                     "ps2emu: %" PRIu64 " frames, state_hash %016" PRIx64 ", last_frame %" PRIu64 " %ux%u crc %08x\n",
                     m.frames(), m.state_hash(), m.last_frame_index(), m.last_frame().width, m.last_frame().height,
                     m.last_frame().crc());
    if (s_->halted() && (s_->last().reason == StopReason::Fatal || s_->last().reason == StopReason::Trampoline))
        rc_ = kFatal;
    s_.reset();
    if (audio_) SDL_ClearAudioStream(audio_);
    toasts_.clear();
    screen_ = Screen::Library;
    SDL_SetWindowTitle(v_.win, "ps2emu");
    SDL_StartTextInput(v_.win);
    scan();
}

void App::toast(std::string text) {
    if (scripted_) std::fprintf(stderr, "ps2emu: toast: %s\n", text.c_str());
    toasts_.push_back({std::move(text), SDL_GetTicks() + kToastMs});
    if (toasts_.size() > 3) toasts_.pop_front();
}

// ---- slots, Paused, Save states (M11 G3) ---------------------------------------

std::string App::card_text() const {
    const bool c1 = s_ && !s_->card_path(0).empty(), c2 = s_ && !s_->card_path(1).empty();
    if (c1 && c2) return "cards 1 and 2 inside";
    if (c1) return "card 1 inside";
    if (c2) return "card 2 inside";
    return "no card";
}

void App::refresh_slots() {
    slots_ = ui::list_slots(states_dir_, s_->stem());
    for (int i = 0; i < ui::kSlots; ++i) {
        slot_full_[size_t(i)] = {};
        slot_thumb_[size_t(i)] = {};
        if (!slots_[size_t(i)].used) continue;
        std::vector<u8> png;
        ui::Image img;
        if (cli::read_whole_file(ui::slot_paths(states_dir_, s_->stem(), i).png, png) && ui::decode_png(png, img)) {
            slot_thumb_[size_t(i)] = ui::thumbnail(img);
            slot_full_[size_t(i)] = std::move(img);
        }
    }
}

bool App::save_slot(int slot) {
    Machine& m = s_->machine();
    std::vector<u8> st;
    std::string err;
    if (!m.save_state(st, &err)) {
        toast("CAN'T SAVE: " + err);
        return false;
    }
    ui::SlotMeta meta;
    meta.frame = m.frames();
    meta.play_seconds = s_->pal() ? m.frames() / 50 : m.frames() * 1001 / 60000;
    meta.saved_local = local_now(&meta.saved_at);
    meta.app = "ps2emu M11";
    meta.format = StateHeader::kFormatVersion;
    meta.cards = card_text();
    if (!ui::write_slot(states_dir_, s_->stem(), slot, st, to_image(m.last_frame()), meta, &err)) {
        toast("CAN'T SAVE: " + err);
        return false;
    }
    cur_slot_ = slot;
    refresh_slots();
    toast("SAVED TO SLOT " + std::to_string(slot));
    return true;
}

App::LoadFail App::try_load_slot(int slot, std::string* err) {
    std::vector<u8> st;
    if (!cli::read_whole_file(slots_[size_t(slot)].state_path, st)) return LoadFail::Read;
    // The state carries each inserted card's image and writes it back to
    // the card file: keep one backup generation first (DECISIONS #94).
    for (unsigned c = 0; c < 2; ++c)
        if (!s_->card_path(c).empty() && !ui::backup_card(s_->card_path(c))) {
            *err = std::to_string(c + 1);
            return LoadFail::Backup;
        }
    if (!s_->machine().load_state(st, err)) return LoadFail::State;
    s_->resume();
    s_->note_state_loaded();
    cur_slot_ = slot;
    return LoadFail::None;
}

bool App::load_slot(int slot) {
    if (slot < 0 || slot >= ui::kSlots || !slots_[size_t(slot)].used) return false;
    std::string err;
    switch (try_load_slot(slot, &err)) {
    case LoadFail::Read: toast("CAN'T READ SLOT " + std::to_string(slot)); return false;
    case LoadFail::Backup: toast("CAN'T BACK UP MEMORY CARD " + err + "; NOT LOADED"); return false;
    case LoadFail::State: toast("CAN'T LOAD SLOT " + std::to_string(slot) + ": " + err); return false;
    case LoadFail::None: break;
    }
    toast("SLOT " + std::to_string(slot) + " LOADED");
    return true;
}

void App::load_start_slot() {
    // `play --slot N` (DECISIONS #101): before the first frame. An empty or
    // unloadable slot is one line on stderr and the game plays from boot.
    const int slot = opt_.slot;
    refresh_slots();
    const std::string path = ui::slot_paths(states_dir_, s_->stem(), slot).state;
    if (!slots_[size_t(slot)].used) {
        std::fprintf(stderr, "ps2emu: slot %d: no state at %s; starting from boot\n", slot, path.c_str());
        return;
    }
    std::string err;
    const LoadFail f = try_load_slot(slot, &err);
    if (f == LoadFail::None) {
        toast("SLOT " + std::to_string(slot) + " LOADED");
        return;
    }
    const std::string why = f == LoadFail::Read     ? "cannot read the file"
                            : f == LoadFail::Backup ? "cannot back up memory card " + err
                                                    : err;
    std::fprintf(stderr, "ps2emu: slot %d: can't load %s: %s; starting from boot\n", slot, path.c_str(),
                 why.c_str());
    // A load that failed partway may have overwritten part of the machine:
    // boot it again, still as the first session (--record-input, --frames).
    if (f != LoadFail::State) return;
    s_.reset();
    first_session_ = true;
    if (!start_game(opt_.game, false)) {
        running_ = false;
        rc_ = kHostError;
    }
}

void App::build_menus() {
    const Machine& m = s_->machine();
    const ui::LocalTime now = local_now();
    const s64 cards_time = std::max(file_time(s_->card_path(0)), file_time(s_->card_path(1)));
    // The Library's title for this disc (same file, however the path is
    // spelled), else the COMPAT row's, else the file stem.
    std::string title;
    for (const ui::GameEntry& g : games_) {
        std::error_code ec;
        if (!s_->image().empty() && fs::equivalent(g.path, s_->image(), ec)) title = g.title;
    }
    if (title.empty()) {
        if (const ui::CompatRow* row = ui::compat_row(s_->boot_id())) title = ui::title_from_stem(row->title);
        else title = s_->image().empty() ? s_->stem() : ui::title_from_stem(s_->stem());
    }
    char head_right[96];
    const u64 secs = s_->pal() ? m.frames() / 50 : m.frames() * 1001 / 60000;
    std::snprintf(head_right, sizeof head_right, "FR %s \xC2\xB7 %s \xC2\xB7 %s fps \xC2\xB7 %u %%",
                  ui::frame_number(m.frames()).c_str(), ui::play_time(secs).c_str(), s_->pal() ? "50" : "59.94",
                  speed_pct_);
    paused_.frame = paused_frame_.empty() ? nullptr : &paused_frame_;
    paused_.title = title;
    paused_.head_right = head_right;
    paused_.stopped = s_->halted() ? std::string("Stopped: ") + stop_reason_name(s_->last().reason) : "";
    paused_.shape = settings_.shape;
    states_.title = title;
    states_.folder = "states/";
    states_.can_save = !s_->halted();
    states_.pencil = &ui::embedded_svg("pencil-ring.svg");
    for (int i = 0; i < ui::kSlots; ++i) {
        const ui::SlotInfo& si = slots_[size_t(i)];
        ui::PausedSlot& ps = paused_.slots[size_t(i)];
        ui::StateSlot& ss = states_.slots[size_t(i)];
        ps = {};
        ss = {};
        if (!si.used) continue;
        const std::string when = si.meta.saved_at ? ui::when_text(si.meta.saved_local, now) : "";
        const bool newer = cards_time > file_time(si.state_path);
        ps.used = ss.used = true;
        ps.time = ss.time = ui::play_time(si.meta.play_seconds);
        ps.saved = ss.saved = when;
        ps.cards = si.meta.cards == "no card" ? "" : "memory " + si.meta.cards.substr(0, si.meta.cards.find(" inside"));
        ss.cards = si.meta.cards.empty() ? "unknown" : si.meta.cards;
        ps.card_newer = ss.card_newer = newer && cards_time > 0;
        ps.thumb = ss.thumb = slot_thumb_[size_t(i)].empty() ? nullptr : &slot_thumb_[size_t(i)];
        ss.full = slot_full_[size_t(i)].empty() ? nullptr : &slot_full_[size_t(i)];
        ss.frame = si.meta.frame;
        ss.file = fs::path(si.state_path).filename().string();
    }
}

void App::open_paused() {
    paused_frame_ = to_image(s_->machine().last_frame());  // a copy; the core's frame is never touched
    s_->mute(true);
    if (audio_) SDL_ClearAudioStream(audio_);
    refresh_slots();
    paused_state_ = {};
    paused_state_.slot = cur_slot_ >= 0 ? cur_slot_ : std::max(0, ui::newest_slot(slots_));
    if (s_->halted()) paused_state_.item = ui::PausedItem::Load;
    screen_ = Screen::Paused;
    dirty_ = true;
    toasts_.clear();
}

void App::resume_game() {
    s_->mute(false);
    if (audio_) SDL_ClearAudioStream(audio_);
    deadline_ = speed_t0_ = SDL_GetPerformanceCounter();
    speed_frames_ = 0;
    screen_ = Screen::Game;
    hold_since_ = 0;
}

void App::reset_game() {
    const SessionConfig cfg = s_->config();
    s_.reset();  // the old Machine and its GS threads go first
    auto s = std::make_unique<Session>();
    std::string err;
    if (!s->start(cfg, audio_, &err)) {
        std::fprintf(stderr, "ps2emu: reset: %s\n", err.c_str());
        lib_.notice = "Reset failed: " + err;
        screen_ = Screen::Library;
        SDL_StartTextInput(v_.win);
        scan();
        return;
    }
    s_ = std::move(s);
    s_->note_state_loaded();  // a --record-input script no longer replays from boot
    resume_game();
    toast("RESET");
}

void App::paused_input(const ui::InputEv& ev) {
    dirty_ = true;
    using K = ui::PausedCmd::Kind;
    const ui::PausedCmd c = ui::paused_handle(paused_state_, paused_, ev);
    switch (c.kind) {
    case K::Resume: resume_game(); break;
    case K::Save:
        if (save_slot(c.slot)) build_menus();
        break;
    case K::Load:
        if (load_slot(c.slot)) resume_game();
        break;
    case K::Reset: reset_game(); break;
    case K::Quit:
        end_game();
        if (opt_.exit_on_quit) running_ = false;  // --exit-on-quit: back to the launcher
        break;
    case K::States:
        states_state_ = {};
        states_state_.slot = paused_state_.slot;
        states_state_.device = ev.dev;
        screen_ = Screen::States;
        break;
    case K::Settings: open_settings(); break;
    case K::Cards: open_cards(); break;
    case K::Bench:
        open_bench();
        break;
    case K::None: break;
    }
}

// ---- Settings (M11 G4) ----------------------------------------------------------

std::string App::card_file(int slot) const {
    const std::string& s = settings_.card[slot & 1];
    return s.empty() ? cards_dir_ + "/Memory card " + std::to_string((slot & 1) + 1) + ".ps2" : s;
}

void App::open_settings() {
    probe_gpu();  // the Renderer row names the card
    settings_from_ = screen_;
    settings_state_ = {};
    screen_ = Screen::Settings;
    SDL_StartTextInput(v_.win);
    dirty_ = true;
}

void App::apply_settings(const ui::Settings& before) {
    const ui::Settings& s = settings_;
    if (s.fullscreen != before.fullscreen)
        SDL_SetWindowFullscreen(v_.win, s.fullscreen);
    if (s.vsync != before.vsync) SDL_SetRenderVSync(v_.ren, s.vsync ? 1 : 0);
    if (!(s.keys.keys == before.keys.keys)) keys_ = ResolvedKeys::from(s.keys);
    if (s_) s_->set_volume(s.volume);
    if (s.games_dir != before.games_dir && opt_.games_dir.empty()) {
        games_dir_ = s.games_dir.empty() ? base_ + "roms" : s.games_dir;
        scan();
    }
    if (s.card[0] != before.card[0] || s.card[1] != before.card[1]) build_library_model();
    // Every change is saved at once, through a temp file and a rename.
    // Full screen is saved only when the user toggled it, never because
    // --fullscreen turned it on for this run.
    if (s.fullscreen != before.fullscreen) toml_fullscreen_ = s.fullscreen;
    ui::Settings saved = settings_;
    saved.fullscreen = toml_fullscreen_;
    saved.save(config_);
    if (!write_atomic(data_ + "ps2emu.toml", config_.save())) toast("CAN'T WRITE PS2EMU.TOML");
}

void App::settings_input(const ui::InputEv& ev) {
    dirty_ = true;
    const ui::Settings before = settings_;
    settings_model_.s = settings_;
    switch (ui::settings_handle(settings_state_, settings_model_, ev)) {
    case ui::SettingsCmd::Changed:
        settings_ = settings_model_.s;
        apply_settings(before);
        break;
    case ui::SettingsCmd::Back:
        screen_ = settings_from_;
        if (screen_ != Screen::Library) SDL_StopTextInput(v_.win);
        break;
    case ui::SettingsCmd::None: break;
    }
}

// ---- Memory cards (M11 G5) ------------------------------------------------------

void App::open_cards() {
    cards_from_ = screen_;
    cards_state_ = {};
    cards_.notice.clear();
    build_cards();
    screen_ = Screen::Cards;
    SDL_StartTextInput(v_.win);
    dirty_ = true;
}

void App::build_cards() {
    namespace mc = iop::mc;
    const ui::LocalTime now = local_now();
    cards_.read_only = s_ != nullptr;  // the running Machine owns the inserted images
    cards_.drawing = &ui::embedded_svg("memory-card.svg");
    for (int i = 0; i < 2; ++i) {
        ui::CardInfo& c = cards_.cards[i];
        c = {};
        const std::string path = card_file(i);
        c.file = fs::path(path).filename().string();
        std::vector<u8> img;
        if (!cli::read_whole_file(path, img) || img.size() != mc::kImageBytes) continue;
        const mc::CardFs fs(img);
        if (!fs.ok()) continue;
        c.present = true;
        c.free_kb = mc::free_clusters(fs);
        for (const ui::CardSave& sv : ui::card_saves(img)) {
            ui::CardRow r;
            r.folder = sv.folder;
            r.title1 = sv.folder;
            mc::DirEntry e;
            ui::SaveTitle st;
            if (fs.find("/" + sv.folder + "/icon.sys", e) && ui::parse_icon_sys(fs.read_file(e), st)) {
                r.title1 = st.line1;
                r.title2 = st.line2;
            }
            r.size = ui::kb_text(sv.bytes);
            r.changed = ui::when_text({sv.modified.year, sv.modified.month, sv.modified.day, sv.modified.hour,
                                       sv.modified.min},
                                      now);
            r.chip = ui::tok::kPaper.line;
            for (const ui::LibraryItem& it : lib_.items)
                if (!it.serial.empty() && sv.folder.find(it.serial) != std::string::npos) r.chip = it.spine.color;
            c.rows.push_back(std::move(r));
        }
    }
}

void App::cards_input(const ui::InputEv& ev) {
    namespace mc = iop::mc;
    dirty_ = true;
    using K = ui::CardsCmd::Kind;
    const ui::CardsCmd c = ui::cards_handle(cards_state_, cards_, ev);
    auto write_card = [&](int i, const std::vector<u8>& img) {
        return cli::write_atomic(card_file(i), img.data(), img.size());
    };
    switch (c.kind) {
    case K::Back:
        screen_ = cards_from_;
        if (screen_ != Screen::Library) SDL_StopTextInput(v_.win);
        if (screen_ == Screen::Library) build_library_model();
        return;
    case K::Check: {
        std::vector<u8> img;
        if (!cli::read_whole_file(card_file(c.card), img)) {
            cards_.notice = "Card " + std::to_string(c.card + 1) + ": no file.";
            break;
        }
        const mc::CheckResult r = mc::check_image(img);
        char buf[160];
        std::snprintf(buf, sizeof buf, "Card %d: %s, %u programmed pages, %u corrected and %u bad ECC chunks.",
                      c.card + 1, r.superblock ? "formatted" : "NOT FORMATTED", r.programmed, r.corrected,
                      r.uncorrectable);
        cards_.notice = buf;
        break;
    }
    case K::New: {
        std::error_code ec;
        fs::create_directories(cards_dir_, ec);
        const std::string path = cards_dir_ + "/" + safe_name(c.name);
        if (fs::exists(path, ec)) {
            cards_.notice = c.name + " already exists; it was left alone.";
            break;
        }
        const std::vector<u8> img = mc::format_image();
        if (!cli::write_atomic(path, img.data(), img.size())) {
            cards_.notice = "Can't write " + path + ".";
            break;
        }
        const ui::Settings before = settings_;
        settings_.card[c.card] = path;
        apply_settings(before);
        cards_.notice = "Card " + std::to_string(c.card + 1) + " is now " + c.name + " (new, empty).";
        break;
    }
    case K::Copy:
    case K::Delete: {
        const std::string folder = cards_.cards[c.card].rows[size_t(c.row)].folder;
        std::vector<u8> src, dst;
        const int to = c.kind == K::Copy ? c.card ^ 1 : c.card;
        if (c.kind == K::Copy && cli::same_card_file(card_file(c.card), card_file(to))) {
            cards_.notice = "Cards 1 and 2 are the same file.";
            break;
        }
        if (!cli::read_whole_file(card_file(c.card), src) || !cli::read_whole_file(card_file(to), dst)) {
            cards_.notice = "Can't read the card files.";
            break;
        }
        std::string err;
        mc::CardWriter w(c.kind == K::Copy ? dst : src);
        const bool ok = c.kind == K::Copy ? w.copy_save(src, folder, &err) : w.delete_save(folder, &err);
        if (!ok || !write_card(to, c.kind == K::Copy ? dst : src)) {
            cards_.notice = "Not done: " + (err.empty() ? std::string("can't write the card file") : err) + ".";
            break;
        }
        cards_.notice = (c.kind == K::Copy ? "Copied " : "Deleted ") + folder +
                        (c.kind == K::Copy ? " to card " + std::to_string(to + 1) + "." : ".");
        if (c.kind == K::Delete) cards_state_.row = std::max(0, cards_state_.row - 1);
        break;
    }
    case K::None: return;
    }
    build_cards();
}

void App::states_input(const ui::InputEv& ev) {
    dirty_ = true;
    using K = ui::StatesCmd::Kind;
    const ui::StatesCmd c = ui::states_handle(states_state_, states_, ev);
    switch (c.kind) {
    case K::Load:
        if (load_slot(c.slot)) resume_game();
        break;
    case K::Save:
        if (save_slot(c.slot)) build_menus();
        break;
    case K::Delete:
        ui::delete_slot(states_dir_, s_->stem(), c.slot);
        if (cur_slot_ == c.slot) cur_slot_ = -1;
        refresh_slots();
        build_menus();
        break;
    case K::Back:
        paused_state_.slot = states_state_.slot;
        screen_ = Screen::Paused;
        break;
    case K::None: break;
    }
}

void App::frame_menu() {
    if (!dirty_) return;
    dirty_ = false;
    if (s_) build_menus();
    int ow = 0, oh = 0;
    v_.output(ow, oh);
    const ui::ScreenFrame f = ui::screen_frame(ow, oh, v_.scale());
    canvas_.resize(ow, oh);
    if (screen_ == Screen::Cards) {
        ui::Painter p(canvas_, f.scale, ui::tok::kPaper);
        ui::draw_cards(p, f, cards_, cards_state_);
    } else if (screen_ == Screen::Settings) {
        settings_model_.s = settings_;
        settings_model_.hw_threads = std::thread::hardware_concurrency();
        settings_model_.game_running = s_ != nullptr;
        settings_model_.gpu_name = gpu_name_;
        settings_model_.gpu_auto = gpu_auto_;
        for (int i = 0; i < 2; ++i) settings_model_.card_shown[i] = fs::path(card_file(i)).filename().string();
        settings_model_.games_shown = lib_.folder;
        settings_model_.controller = &ui::embedded_svg("dualshock-controls.svg");
        ui::Painter p(canvas_, f.scale, ui::tok::kPaper);
        ui::draw_settings(p, f, settings_model_, settings_state_);
    } else if (screen_ == Screen::Paused) {
        ui::Painter p(canvas_, f.scale, ui::tok::kNight);
        ui::draw_paused(p, f, paused_, paused_state_);
    } else {
        ui::Painter p(canvas_, f.scale, ui::tok::kPaper);
        ui::draw_states(p, f, states_, states_state_);
    }
    v_.upload_ui(canvas_);
    SDL_RenderClear(v_.ren);
    SDL_RenderTexture(v_.ren, v_.ui, nullptr, nullptr);
    SDL_RenderPresent(v_.ren);
}

void App::library_input(const ui::InputEv& ev) {
    dirty_ = true;
    switch (ui::library_handle(lib_state_, lib_, ev)) {
    case ui::LibraryCmd::Play: {
        const int i = ui::library_selected(lib_, lib_state_);
        if (i < 0) break;
        const ui::GameEntry& g = games_[size_t(i)];
        if (!g.readable) {
            lib_.notice = "Can't read " + g.file + ": " + g.error;
            break;
        }
        SessionConfig cfg = opt_.game;
        cfg.image = g.path;
        cfg.boot_elf.clear();
        cfg.input.clear();
        cfg.wav.clear();
        start_game(cfg, true);
        break;
    }
    case ui::LibraryCmd::Quit:
        running_ = false;
        break;
    case ui::LibraryCmd::Resume: {
        const int i = ui::library_selected(lib_, lib_state_);
        if (i < 0 || !games_[size_t(i)].readable) break;
        SessionConfig cfg = opt_.game;
        cfg.image = games_[size_t(i)].path;
        cfg.boot_elf.clear();
        cfg.input.clear();
        cfg.wav.clear();
        if (start_game(cfg, true)) {
            refresh_slots();
            load_slot(ui::newest_slot(slots_));
        }
        break;
    }
    case ui::LibraryCmd::Settings:
        open_settings();
        break;
    case ui::LibraryCmd::Cards:
        open_cards();
        break;
    case ui::LibraryCmd::None:
        break;
    }
}

void App::game_key(SDL_Scancode k) {
    Machine& m = s_->machine();
    const std::string base = data_ + s_->stem();
    if (k == SDL_SCANCODE_ESCAPE) {
        open_paused();
    } else if (k == SDL_SCANCODE_F5) {
        // Quick save: the slot last saved or loaded, else the first empty
        // one, else the oldest.
        refresh_slots();
        int slot = cur_slot_ >= 0 ? cur_slot_ : ui::first_empty_slot(slots_);
        if (slot < 0) {
            slot = 0;
            for (int i = 1; i < ui::kSlots; ++i)
                if (slots_[size_t(i)].meta.saved_at < slots_[size_t(slot)].meta.saved_at) slot = i;
        }
        save_slot(slot);
    } else if (k == SDL_SCANCODE_F7) {
        refresh_slots();
        const int slot = cur_slot_ >= 0 && slots_[size_t(cur_slot_)].used ? cur_slot_ : ui::newest_slot(slots_);
        if (slot < 0)
            toast("NO STATE TO LOAD");
        else
            load_slot(slot);
    } else if (k == SDL_SCANCODE_F10) {
        open_bench();
    } else if (k == SDL_SCANCODE_F12) {
        std::vector<u8> png;
        char name[32];
        std::snprintf(name, sizeof name, "_%05" PRIu64, m.last_frame_index());
        // After a state load frame numbers repeat: never replace an older shot.
        std::string path = base + name + ".png";
        std::error_code ec;
        for (int n = 2; fs::exists(path, ec); ++n) path = base + name + "-" + std::to_string(n) + ".png";
        if (gs::encode_png(m.last_frame(), png) && cli::write_whole_file(path, png.data(), png.size()))
            toast("SCREENSHOT WRITTEN");
        else
            toast("CAN'T WRITE THE SCREENSHOT");
    }
}

void App::handle(const SDL_Event& e) {
    switch (e.type) {
    case SDL_EVENT_QUIT:
        running_ = false;
        return;
    case SDL_EVENT_GAMEPAD_ADDED:
        if (!pad_) {
            pad_ = SDL_OpenGamepad(e.gdevice.which);
            if (pad_ && screen_ == Screen::Game) toast("CONTROLLER CONNECTED");
        }
        return;
    case SDL_EVENT_GAMEPAD_REMOVED:
        if (pad_ && e.gdevice.which == SDL_GetGamepadID(pad_)) {
            SDL_CloseGamepad(pad_);
            pad_ = nullptr;
        }
        return;
    case SDL_EVENT_DROP_FILE: {
        const std::string path = e.drop.data ? e.drop.data : "";  // owned by SDL
        std::error_code ec;
        if (fs::is_directory(path, ec)) {
            if (screen_ == Screen::Game) end_game();
            games_dir_ = path;
            scan();
        } else if (!ui::image_format(path).empty()) {
            if (screen_ == Screen::Game) end_game();
            SessionConfig cfg = opt_.game;
            cfg.image = path;
            cfg.boot_elf.clear();
            cfg.input.clear();
            start_game(cfg, true);  // played where it is, not copied (DECISIONS #94)
        }
        return;
    }
    default:
        if (e.type >= SDL_EVENT_WINDOW_FIRST && e.type <= SDL_EVENT_WINDOW_LAST) {
            dirty_ = true;
            return;
        }
        break;
    }
    // Alt+Enter: full screen, on every screen (saved like any setting).
    if (e.type == SDL_EVENT_KEY_DOWN && !e.key.repeat && (e.key.mod & SDL_KMOD_ALT) &&
        (e.key.scancode == SDL_SCANCODE_RETURN || e.key.scancode == SDL_SCANCODE_KP_ENTER)) {
        const ui::Settings before = settings_;
        settings_.fullscreen = !settings_.fullscreen;
        apply_settings(before);
        dirty_ = true;
        return;
    }
    if (screen_ == Screen::Bench) {
        std::optional<ui::InputEv> ev;
        if (e.type == SDL_EVENT_KEY_DOWN && !e.key.repeat) ev = key_event(e.key);
        else if (e.type == SDL_EVENT_GAMEPAD_BUTTON_DOWN && e.gbutton.button == SDL_GAMEPAD_BUTTON_GUIDE)
            ev = ui::InputEv{ui::Act::Back, ui::Device::Pad, {}};
        if (ev) bench_input(*ev);
        return;
    }
    if (screen_ == Screen::Cards) {
        if (e.type == SDL_EVENT_KEY_DOWN) {
            if (auto ev = key_event(e.key)) cards_input(*ev);
        } else if (e.type == SDL_EVENT_TEXT_INPUT && cards_state_.naming) {
            cards_input({ui::Act::Text, ui::Device::Key, e.text.text});
        } else if (e.type == SDL_EVENT_GAMEPAD_BUTTON_DOWN) {
            if (auto ev = pad_event(e.gbutton)) cards_input(*ev);
        }
        return;
    }
    if (screen_ == Screen::Settings) {
        if (settings_state_.rebinding && e.type == SDL_EVENT_KEY_DOWN && !e.key.repeat) {
            // The next key is the new binding; Esc keeps the old one.
            if (e.key.scancode == SDL_SCANCODE_ESCAPE)
                settings_input({ui::Act::Back, ui::Device::Key, {}});
            else
                settings_input({ui::Act::Text, ui::Device::Key, SDL_GetScancodeName(e.key.scancode)});
        } else if (e.type == SDL_EVENT_KEY_DOWN) {
            if (auto ev = key_event(e.key)) settings_input(*ev);
        } else if (e.type == SDL_EVENT_TEXT_INPUT && settings_state_.editing) {
            settings_input({ui::Act::Text, ui::Device::Key, e.text.text});
        } else if (e.type == SDL_EVENT_GAMEPAD_BUTTON_DOWN) {
            if (auto ev = pad_event(e.gbutton)) settings_input(*ev);
        }
        return;
    }
    if (screen_ == Screen::Library) {
        if (e.type == SDL_EVENT_KEY_DOWN) {
            if (auto ev = key_event(e.key)) library_input(*ev);
        } else if (e.type == SDL_EVENT_TEXT_INPUT) {
            library_input({ui::Act::Text, ui::Device::Key, e.text.text});
        } else if (e.type == SDL_EVENT_GAMEPAD_BUTTON_DOWN) {
            if (auto ev = pad_event(e.gbutton)) library_input(*ev);
        }
    } else if (screen_ == Screen::Paused || screen_ == Screen::States) {
        std::optional<ui::InputEv> ev;
        if (e.type == SDL_EVENT_KEY_DOWN) ev = key_event(e.key);
        else if (e.type == SDL_EVENT_GAMEPAD_BUTTON_DOWN) ev = pad_event(e.gbutton);
        if (!ev) return;
        if (screen_ == Screen::Paused) paused_input(*ev);
        else states_input(*ev);
    } else {
        if (e.type == SDL_EVENT_KEY_DOWN && !e.key.repeat) game_key(e.key.scancode);
        if (e.type == SDL_EVENT_GAMEPAD_BUTTON_DOWN && e.gbutton.button == SDL_GAMEPAD_BUTTON_GUIDE) open_paused();
    }
}

void App::frame_library() {
    if (!dirty_) return;
    dirty_ = false;
    int ow = 0, oh = 0;
    v_.output(ow, oh);
    const ui::ScreenFrame f = ui::screen_frame(ow, oh, v_.scale());
    canvas_.resize(ow, oh);
    ui::Painter p(canvas_, f.scale, ui::tok::kPaper);
    ui::draw_library(p, f, lib_, lib_state_);
    v_.upload_ui(canvas_);
    SDL_SetRenderDrawColor(v_.ren, 0, 0, 0, 255);
    SDL_RenderClear(v_.ren);
    SDL_RenderTexture(v_.ren, v_.ui, nullptr, nullptr);
    SDL_RenderPresent(v_.ren);
}

void App::present_game(bool draw_overlay) {
    int ow = 0, oh = 0;
    v_.output(ow, oh);
    const ui::Color night = ui::tok::kNight.bg;
    SDL_SetRenderDrawColor(v_.ren, night.r, night.g, night.b, 255);
    SDL_RenderClear(v_.ren);
    const gs::Frame& fr = s_->machine().last_frame();
    v_.upload_game(fr);
    const ui::Rect pic = ui::picture_rect({0, 0, float(ow), float(oh)}, settings_.size, settings_.shape,
                                          int(fr.width), int(fr.height));
    if (v_.game) {
        // Whole pixels, as SDL2's integer rectangle had them.
        const SDL_FRect dst{std::trunc(pic.x), std::trunc(pic.y), std::trunc(pic.w), std::trunc(pic.h)};
        SDL_SetTextureScaleMode(v_.game, settings_.sharp ? SDL_SCALEMODE_NEAREST : SDL_SCALEMODE_LINEAR);
        SDL_RenderTexture(v_.ren, v_.game, nullptr, &dst);
    }
    if (draw_overlay) {
        // Toasts: one-line panels at picture units (24, 436), newest lowest.
        canvas_.resize(ow, oh);
        canvas_.clear({0, 0, 0, 0});
        const ui::PictureUnits u = ui::picture_units(pic);
        const ui::TextStyle ts = ui::display(14);
        float y = 436;
        for (auto it = toasts_.rbegin(); it != toasts_.rend(); ++it) {
            ui::TextStyle px = ts;
            px.size *= u.unit;
            px.tracking *= u.unit;
            const float tw = ui::text_width(px, it->text) / u.unit;
            const float w = std::min(tw + 24, 640 * 0.4f);
            const ui::Rect r = u.map({24, y, w, 28});
            ui::panel(canvas_, r, u.unit);
            const std::string t = ui::elide(px, it->text, (w - 24) * u.unit);
            ui::draw_text(canvas_, px, r.x + 12 * u.unit, r.y + (28 * u.unit + ui::cap_height(px)) / 2,
                          ui::tok::panel::kInk, t);
            y -= 34;
        }
        v_.upload_ui(canvas_);
        SDL_RenderTexture(v_.ren, v_.ui, nullptr, nullptr);
    }
    SDL_RenderPresent(v_.ren);
}

void App::frame_game() {
    const Uint64 now_ms = SDL_GetTicks();
    while (!toasts_.empty() && now_ms >= toasts_.front().until) toasts_.pop_front();
    if (s_->halted()) {
        present_game(!toasts_.empty());
        SDL_Delay(16);
        return;
    }
    const input::PadState pad = poll_pad(SDL_GetKeyboardState(nullptr), pad_, keys_);
    // Pads without a Guide button: SELECT+START held for a second opens Paused.
    namespace btn = iop::sio2::pad::button;
    if (pad_ && pad.pressed(btn::SELECT) && pad.pressed(btn::START)) {
        if (!hold_since_) hold_since_ = SDL_GetTicks() | 1;
        if (SDL_GetTicks() >= hold_since_ + 1000) {
            open_paused();
            return;
        }
    } else {
        hold_since_ = 0;
    }
    const RunResult r = s_->step(pad);
    if (const gs::GpuGs* g = s_->machine().gpu_gs(); g && g->lost()) {
        // GS memory went with the device: the game cannot go on exactly.
        end_game();
        lib_.notice = "The graphics card was lost (a driver reset or update); the game ended. Load a save to go on.";
        dirty_ = true;
        if (opt_.exit_on_quit) running_ = false;
        return;
    }
    ++ran_;
    ++speed_frames_;
    if (r.reason != StopReason::BudgetFrames) {
        SDL_SetWindowTitle(v_.win, ("ps2emu - " + s_->boot_id() + " - stopped: " + stop_reason_name(r.reason)).c_str());
        if (this_is_first_ && opt_.frames >= 0) {
            running_ = false;
        } else {
            open_paused();  // with the reason in the bar; only Load, Reset and Quit
            return;
        }
    }
    if (this_is_first_ && opt_.frames >= 0 && ran_ >= opt_.frames) running_ = false;
    present_game(!toasts_.empty());
    pace();
}

void App::pace() {
    // Pacing only ever delays between frames; nothing the host clock does
    // reaches the emulation. With audio, wait while more than the delay is
    // queued; without samples, wait for the field period. A slower-than-real
    // time emulator runs flat out (the deadline is re-based, never bursts).
    const u64 freq = SDL_GetPerformanceFrequency();
    const u64 period = s_->pal() ? freq / 50u : freq * 1001u / 60000u;
    const u32 high_water = kAudioRate * kBytesPerAudioFrame * queue_ms(settings_.delay_ms, s_->pal()) / 1000u;
    const bool audio_paced = audio_ && s_->take_audio() > 0;
    if (audio_paced) {
        while (u32(std::max(0, SDL_GetAudioStreamQueued(audio_))) > high_water) SDL_Delay(1);
        deadline_ = SDL_GetPerformanceCounter();
    } else if (scripted_) {
        // --ui-script (gui_smoke runs muted): no timer pacing.
    } else {
        deadline_ += period;
        const u64 now = SDL_GetPerformanceCounter();
        if (now + period < deadline_ || now > deadline_ + 4 * period) {
            deadline_ = now;
        } else if (now < deadline_) {
            const u64 ms = (deadline_ - now) * 1000u / freq;
            if (ms) SDL_Delay(Uint32(ms));
        }
    }
    const u64 now = SDL_GetPerformanceCounter();
    if (now - speed_t0_ >= freq / 2u && !s_->halted()) {
        const u64 dt = now - speed_t0_;
        if (dt) speed_pct_ = unsigned(speed_frames_ * period * 100u / dt);
        speed_t0_ = now;
        speed_frames_ = 0;
        char title[160];
        std::snprintf(title, sizeof title, "ps2emu - %s - frame %" PRIu64 " - %u%%",
                      s_->boot_id().empty() ? s_->stem().c_str() : s_->boot_id().c_str(), s_->machine().frames(),
                      speed_pct_);
        SDL_SetWindowTitle(v_.win, title);
    }
}

// ---- Bench (M11 G6) -------------------------------------------------------------

void App::open_bench() {
    if (!s_) return;
    if (screen_ == Screen::Paused || screen_ == Screen::States) resume_game();  // the game keeps running
    screen_ = Screen::Bench;
    bench_ = {};
    bench_frames_.clear();
    bench_paused_ = bench_step_ = false;
    bench_drawn_ = 0;
    bench_jit0_ = s_->machine().core().jit.blocks_compiled;
    refresh_slots();
    build_menus();  // the title, as Paused shows it
    // The emulation thread's phase and the GS threads' states (common/phase.h),
    // every millisecond, only while Bench is open.
    for (auto& a : sampler_.phase) a = 0;
    for (auto& a : sampler_.front) a = 0;
    for (auto& a : sampler_.worker) a = 0;
    sampler_.total = 0;
    sampler_.on = true;
    sampler_.th = std::thread([this] {
        while (sampler_.on.load(std::memory_order_relaxed)) {
            const u8 ph = phase::g_current.load(std::memory_order_relaxed);
            if (ph < phase::Count) sampler_.phase[ph].fetch_add(1, std::memory_order_relaxed);
            const u8 fr = phase::g_front.load(std::memory_order_relaxed);
            if (fr < phase::FrontCount) sampler_.front[fr].fetch_add(1, std::memory_order_relaxed);
            for (unsigned w = 0; w < phase::kWorkerTags; ++w)
                sampler_.worker[w].fetch_add(phase::g_worker[w].load(std::memory_order_relaxed),
                                             std::memory_order_relaxed);
            sampler_.total.fetch_add(1, std::memory_order_relaxed);
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
    });
    dirty_ = true;
}

void App::close_bench() {
    sampler_.on = false;
    if (sampler_.th.joinable()) sampler_.th.join();
    if (screen_ == Screen::Bench) screen_ = Screen::Game;
}

void App::build_bench() {
    const Machine& m = s_->machine();
    const SessionConfig& cfg = s_->config();
    const u64 total = sampler_.total.load();
    auto share = [&](const std::atomic<u64>& a) { return total ? 100.0f * float(a.load()) / float(total) : 0.0f; };
    bench_.title = paused_.title;
    if (bench_.title.empty()) bench_.title = s_->boot_id().empty() ? s_->stem() : s_->boot_id();
    for (char& c : bench_.title) c = char(std::toupper(u8(c)));
    const int gs_threads = cfg.gs_threads < 0 ? ui::auto_drawing_threads(std::thread::hardware_concurrency())
                                              : int(cfg.gs_threads);
    // Measured frame rate over the frames in the chart.
    double ms = 0;
    for (const ui::BenchFrame& b : bench_frames_) ms += b.emu_ms + b.wait_ms + b.present_ms;
    const double fps = ms > 0 ? 1000.0 * double(bench_frames_.size()) / ms : 0;
    char head[200];
    char drawing[80];
    if (const gs::GpuGs* g = m.gpu_gs())
        std::snprintf(drawing, sizeof drawing, "graphics card %s", g->device_name().c_str());
    else
        std::snprintf(drawing, sizeof drawing, "%d GS threads", gs_threads);
    std::snprintf(head, sizeof head, "FR %s \xC2\xB7 %.1f fps \xC2\xB7 %u %% \xC2\xB7 recompiler %s \xC2\xB7 %s",
                  ui::frame_number(m.frames()).c_str(), fps, speed_pct_, cfg.jit ? "on" : "off", drawing);
    bench_.head_right = head;
    // Phases, largest first; the five GS waits shown as one "gs_wait".
    bench_.emu.clear();
    float gs_wait = 0;
    for (unsigned i = 0; i < phase::Count; ++i) {
        if (i >= phase::GsWait) gs_wait += share(sampler_.phase[i]);
        else bench_.emu.push_back({phase::kNames[i], share(sampler_.phase[i])});
    }
    bench_.emu.push_back({"gs_wait", gs_wait});
    std::sort(bench_.emu.begin(), bench_.emu.end(), [](const auto& a, const auto& b) { return a.second > b.second; });
    bench_.front.clear();
    bench_.workers.clear();
    if (gs_threads > 0) {
        for (unsigned i = 0; i < phase::FrontCount; ++i) bench_.front.push_back({phase::kFrontNames[i], share(sampler_.front[i])});
        std::sort(bench_.front.begin(), bench_.front.end(), [](const auto& a, const auto& b) { return a.second > b.second; });
        for (int w = 0; w < gs_threads && w < int(phase::kWorkerTags); ++w) bench_.workers.push_back(share(sampler_.worker[w]));
    }
    bench_.frames.assign(bench_frames_.begin(), bench_frames_.end());
    if (!bench_frames_.empty()) {
        std::vector<float> t;
        for (const ui::BenchFrame& b : bench_frames_) t.push_back(b.emu_ms + b.wait_ms + b.present_ms);
        std::sort(t.begin(), t.end(), std::greater<float>());
        const size_t slow = std::max<size_t>(1, t.size() / 100);
        float slow_ms = 0;
        for (size_t i = 0; i < slow; ++i) slow_ms += t[i];
        char sum[64];
        std::snprintf(sum, sizeof sum, "avg %.1f ms \xC2\xB7 1%% low %.1f fps", ms / double(bench_frames_.size()),
                      slow_ms > 0 ? 1000.0 * double(slow) / double(slow_ms) : 0.0);
        bench_.frames_summary = sum;
    }
    bench_.hot.clear();
    bench_.hot_note = "Hot spots are not sampled in the window; ps2emu bench --pc-sample does it on Linux.";
    u64 unimpl = 0;
    for (unsigned c = 0; c < unsigned(Cat::Count); ++c)
        if (cat_is_unimpl(Cat(c)) && Cat(c) != Cat::iop_import) unimpl += g_counters.total(Cat(c));
    bench_.counters = {{"unimplemented ops", unimpl},
                       {"STUB lines", g_counters.ranked(Cat::stub).size()},
                       {"IMPORT-MISSING", g_counters.ranked(Cat::iop_import).size()},
                       {"JIT blocks this frame", bench_jit_frame_},
                       {"audio queued (ms)", audio_ ? u64(std::max(0, SDL_GetAudioStreamQueued(audio_))) * 1000u / (kAudioRate * kBytesPerAudioFrame) : 0}};
    bench_.paused = bench_paused_;
}

void App::bench_input(const ui::InputEv& ev) {
    dirty_ = true;
    switch (ui::bench_handle(ev)) {
    case ui::BenchCmd::Close: close_bench(); break;
    case ui::BenchCmd::Pause:
        bench_paused_ = !bench_paused_;
        s_->mute(bench_paused_);
        if (audio_) SDL_ClearAudioStream(audio_);
        break;
    case ui::BenchCmd::Step:
        if (bench_paused_) bench_step_ = true;
        break;
    case ui::BenchCmd::Hash: {
        char h[24];
        std::snprintf(h, sizeof h, "%016" PRIx64, s_->machine().state_hash());
        bench_.state_hash = h;
        bench_.notice = "State hash at frame " + ui::frame_number(s_->machine().frames()) + ".";
        break;
    }
    case ui::BenchCmd::Dump: {
        // The --summary essentials: what ran, the hash, the counters, the phases.
        std::error_code ec;
        fs::create_directories(states_dir_, ec);
        char name[64];
        std::snprintf(name, sizeof name, "_summary_%06" PRIu64 ".txt", s_->machine().frames());
        const std::string path = states_dir_ + "/" + s_->stem() + name;
        if (FILE* fp = std::fopen(path.c_str(), "w")) {
            std::fprintf(fp, "ps2emu bench summary: %s (%s)\nframes: %" PRIu64 "\nstate_hash: %016" PRIx64 "\n",
                         s_->stem().c_str(), s_->boot_id().c_str(), s_->machine().frames(), s_->machine().state_hash());
            build_bench();
            std::fprintf(fp, "phases:");
            for (const auto& [n, v] : bench_.emu) std::fprintf(fp, " %s %.1f%%", n.c_str(), double(v));
            std::fprintf(fp, "\ngs_front:");
            for (const auto& [n, v] : bench_.front) std::fprintf(fp, " %s %.1f%%", n.c_str(), double(v));
            std::fprintf(fp, "\n%s\n\n", bench_.frames_summary.c_str());
            g_counters.print_ranked(fp);
            std::fclose(fp);
            bench_.notice = "Summary written to " + path + ".";
        } else {
            bench_.notice = "Can't write " + path + ".";
        }
        break;
    }
    case ui::BenchCmd::Shot: game_key(SDL_SCANCODE_F12); break;
    case ui::BenchCmd::None: break;
    }
}

void App::frame_bench() {
    const Uint64 now_ms = SDL_GetTicks();
    if (!s_->halted() && (!bench_paused_ || bench_step_)) {
        bench_step_ = false;
        const u64 t0 = SDL_GetPerformanceCounter();
        const u64 w0 = sampler_.phase[phase::GsWait].load() + sampler_.phase[phase::GsWaitBytes].load() +
                       sampler_.phase[phase::GsWaitSync].load() + sampler_.phase[phase::GsWaitCapture].load() +
                       sampler_.phase[phase::GsWaitDownload].load();
        const u64 n0 = sampler_.total.load();
        const u64 j0 = s_->machine().core().jit.blocks_compiled;
        s_->step(poll_pad(SDL_GetKeyboardState(nullptr), pad_, keys_));
        ++speed_frames_;
        const u64 t1 = SDL_GetPerformanceCounter();
        bench_jit_frame_ = s_->machine().core().jit.blocks_compiled - j0;
        const u64 w1 = sampler_.phase[phase::GsWait].load() + sampler_.phase[phase::GsWaitBytes].load() +
                       sampler_.phase[phase::GsWaitSync].load() + sampler_.phase[phase::GsWaitCapture].load() +
                       sampler_.phase[phase::GsWaitDownload].load();
        const u64 n1 = sampler_.total.load();
        const double freq = double(SDL_GetPerformanceFrequency());
        const float step_ms = float(double(t1 - t0) * 1000.0 / freq);
        const float wait_frac = n1 > n0 ? float(w1 - w0) / float(n1 - n0) : 0.0f;
        // Present and pacing for this frame are measured below and added.
        bench_frames_.push_back({step_ms * (1 - wait_frac), step_ms * wait_frac, 0});
        if (bench_frames_.size() > 96) bench_frames_.pop_front();
        if (s_->halted()) {
            close_bench();
            open_paused();
            return;
        }
    }
    int ow = 0, oh = 0;
    v_.output(ow, oh);
    const ui::ScreenFrame f = ui::screen_frame(ow, oh, v_.scale());
    const u64 p0 = SDL_GetPerformanceCounter();
    // The screen itself twice a second (or after a key); the picture every frame.
    if (dirty_ || now_ms >= bench_drawn_ + 500) {
        dirty_ = false;
        bench_drawn_ = now_ms;
        build_bench();
        canvas_.resize(ow, oh);
        ui::Painter p(canvas_, f.scale, ui::tok::kNight);
        ui::draw_bench(p, f, bench_);
        v_.upload_ui(canvas_);
    }
    const ui::Color night = ui::tok::kNight.bg;
    SDL_SetRenderDrawColor(v_.ren, night.r, night.g, night.b, 255);
    SDL_RenderClear(v_.ren);
    const gs::Frame& fr = s_->machine().last_frame();
    v_.upload_game(fr);
    const ui::Rect pd = ui::bench_picture(f);
    if (v_.game) {
        const ui::Rect pic = ui::picture_rect({pd.x * f.scale, pd.y * f.scale, pd.w * f.scale, pd.h * f.scale},
                                              ui::PicSize::Fill, ui::PicShape::R4x3, int(fr.width), int(fr.height));
        // Whole pixels, as SDL2's integer rectangle had them.
        const SDL_FRect dst{std::trunc(pic.x), std::trunc(pic.y), std::trunc(pic.w), std::trunc(pic.h)};
        SDL_SetTextureScaleMode(v_.game, settings_.sharp ? SDL_SCALEMODE_NEAREST : SDL_SCALEMODE_LINEAR);
        SDL_RenderTexture(v_.ren, v_.game, nullptr, &dst);
    }
    if (v_.ui) SDL_RenderTexture(v_.ren, v_.ui, nullptr, nullptr);
    SDL_RenderPresent(v_.ren);
    if (bench_paused_) {
        SDL_Delay(16);
    } else {
        pace();
    }
    if (!bench_frames_.empty())
        bench_frames_.back().present_ms = float(double(SDL_GetPerformanceCounter() - p0) * 1000.0 /
                                                double(SDL_GetPerformanceFrequency()));
}

bool App::shot(const std::string& path) {
    int ow = 0, oh = 0;
    v_.output(ow, oh);
    SDL_Surface* got = SDL_RenderReadPixels(v_.ren, nullptr);
    SDL_Surface* abgr = got ? SDL_ConvertSurface(got, SDL_PIXELFORMAT_ABGR8888) : nullptr;
    SDL_DestroySurface(got);
    if (!abgr) return false;
    gs::Frame f;
    f.width = u32(abgr->w), f.height = u32(abgr->h);
    f.rgba.resize(size_t(abgr->w) * size_t(abgr->h));
    for (int y = 0; y < abgr->h; ++y)
        std::memcpy(&f.rgba[size_t(y) * size_t(abgr->w)], static_cast<const u8*>(abgr->pixels) + size_t(y) * size_t(abgr->pitch),
                    size_t(abgr->w) * 4);
    SDL_DestroySurface(abgr);
    std::vector<u8> png;
    return gs::encode_png(f, png) && cli::write_whole_file(path, png.data(), png.size());
}

void App::script_tick() {
    if (!scripted_ || script_.failed) return;
    if (script_.waiting > 0) {
        --script_.waiting;
        return;
    }
    if (script_.done()) {
        running_ = false;
        return;
    }
    const UiScript::Step st = script_.steps[script_.pc++];
    auto fail = [&](const std::string& why) {
        std::fprintf(stderr, "ps2emu --ui-script: line %zu (%s %s): %s\n", script_.pc, st.cmd.c_str(),
                     st.arg.c_str(), why.c_str());
        script_.failed = true;
        running_ = false;
    };
    if (st.cmd == "wait") {
        script_.waiting = std::max(0, std::atoi(st.arg.c_str()) - 1);
    } else if (st.cmd == "key") {
        const SDL_Scancode sc = SDL_GetScancodeFromName(st.arg.c_str());
        if (sc == SDL_SCANCODE_UNKNOWN) return fail("unknown key");
        SDL_Event e{};
        e.type = SDL_EVENT_KEY_DOWN;
        e.key.scancode = sc;
        e.key.key = SDL_GetKeyFromScancode(sc, SDL_KMOD_NONE, true);
        e.key.down = true;
        SDL_PushEvent(&e);
        e.type = SDL_EVENT_KEY_UP;
        e.key.down = false;
        SDL_PushEvent(&e);
    } else if (st.cmd == "text") {
        // SDL3 events point at their text: it lives in the script until
        // the next command, and the event is handled before that.
        script_.pushed_text = st.arg;
        SDL_Event e{};
        e.type = SDL_EVENT_TEXT_INPUT;
        e.text.text = script_.pushed_text.c_str();
        SDL_PushEvent(&e);
    } else if (st.cmd == "expect") {
        const char* now = screen_ == Screen::Library  ? "library"
                          : screen_ == Screen::Game   ? "game"
                          : screen_ == Screen::Paused ? "paused"
                          : screen_ == Screen::States ? "states"
                          : screen_ == Screen::Settings ? "settings"
                          : screen_ == Screen::Cards ? "cards"
                                                      : "bench";
        if (st.arg != now) return fail(std::string("screen is ") + now);
    } else if (st.cmd == "window") {
        SDL_SyncWindow(v_.win);  // SDL3 applies full screen asynchronously
        const bool full = (SDL_GetWindowFlags(v_.win) & SDL_WINDOW_FULLSCREEN) != 0;
        const char* now = full ? "fullscreen" : "windowed";
        if (st.arg != now) return fail(std::string("window is ") + now);
    } else if (st.cmd == "shot") {
        if (!shot(st.arg)) return fail("cannot write the picture");
    } else if (st.cmd == "quit") {
        running_ = false;
    } else {
        fail("unknown command");
    }
}

int App::run() {
    if (!init()) {
        SDL_Quit();
        return kHostError;
    }
    scan();
    if (!opt_.game.image.empty() || !opt_.game.boot_elf.empty()) {
        if (!start_game(opt_.game, false)) {
            SDL_Quit();
            return kHostError;
        }
        if (opt_.slot >= 0) load_start_slot();
    } else {
        SDL_StartTextInput(v_.win);
    }
    while (running_) {
        script_tick();
        SDL_Event e;
        if (screen_ != Screen::Game && screen_ != Screen::Bench && !scripted_ && !dirty_) {
            if (SDL_WaitEventTimeout(&e, 100)) handle(e);
        }
        while (running_ && SDL_PollEvent(&e)) handle(e);
        if (!running_) break;
        if (screen_ == Screen::Library)
            frame_library();
        else if (screen_ == Screen::Bench)
            frame_bench();
        else if (screen_ == Screen::Game)
            frame_game();
        else
            frame_menu();
    }
    if (s_) end_game();
    if (audio_) SDL_DestroyAudioStream(audio_);  // closes its device too
    if (pad_) SDL_CloseGamepad(pad_);
    const bool failed = script_.failed;
    v_.destroy();
    SDL_Quit();
    return failed ? kScriptFailed : rc_;
}

}  // namespace

int run_app(const AppOptions& opt) {
    App app(opt);
    return app.run();
}

}  // namespace ps2::sdl
