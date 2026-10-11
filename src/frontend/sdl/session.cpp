#include "session.h"

#include <algorithm>
#include <cinttypes>
#include <cstdio>
#include <filesystem>
#include <thread>

#include "cli_util.h"
#include "common/log.h"
#include "disc/block_device.h"
#include "ui/settings.h"

namespace ps2::sdl {

namespace {
constexpr u32 kBytesPerAudioFrame = 4;  // s16 L + s16 R
}

void SdlAudio::push(const s16* lr, u32 frames) {
    if (tee) tee->push(lr, frames);
    if (stream && !silent) {
        if (volume >= 100) {
            SDL_PutAudioStreamData(stream, lr, int(frames * kBytesPerAudioFrame));
        } else {
            // The Settings volume: a gain on the host's copy only, saturating.
            scaled_.resize(size_t(frames) * 2);
            for (size_t i = 0; i < scaled_.size(); ++i)
                scaled_[i] = s16(std::clamp(int(lr[i]) * volume / 100, -32768, 32767));
            SDL_PutAudioStreamData(stream, scaled_.data(), int(frames * kBytesPerAudioFrame));
        }
    }
    pushed += frames;
}

Session::~Session() {
    // The Machine first: it holds pointers to the cards, pads and audio sink.
    if (m_) m_->set_audio_sink(nullptr);
    m_.reset();
    wav_.close();
}

bool Session::start(const SessionConfig& cfg, SDL_AudioStream* audio, std::string* err) {
    cfg_ = cfg;
    if (!cfg.input.empty()) {
        std::vector<u8> text;
        if (!cli::read_whole_file(cfg.input, text)) {
            *err = "cannot read input script " + cfg.input;
            return false;
        }
        if (!script_.parse(std::string_view(reinterpret_cast<const char*>(text.data()), text.size()), err))
            return false;
        scripted_ = true;
    }
    cli::Boot boot;
    if (!cfg.image.empty() && !cli::boot_from_image(cfg.image, cfg.boot_elf.empty(), boot, err)) return false;
    if (!cfg.boot_elf.empty()) {
        if (!cli::read_whole_file(cfg.boot_elf, boot.elf)) {
            *err = "cannot read " + cfg.boot_elf;
            return false;
        }
        if (boot.boot2.empty()) boot.boot2 = cfg.boot_elf;
    }
    MachineConfig mc;
    mc.region = cli::is_pal(boot.vmode) ? ee::Region::Pal : ee::Region::Ntsc;
    mc.libc_fio_hook = false;
    // M7: full speed needs the JIT and the threaded GS; both are
    // bit-identical to the plain interpreter / single-threaded GS.
    mc.jit = cfg.jit;
    mc.vu_jit = cfg.vu_jit;
    if (cfg.gs_threads < 0)
        mc.gs_threads = static_cast<unsigned>(ui::auto_drawing_threads(std::thread::hardware_concurrency()));
    else
        mc.gs_threads = static_cast<unsigned>(cfg.gs_threads);
    mc.gs = cfg.gs;
    m_ = std::make_unique<Machine>(mc);
    if (!m_->gs_error().empty()) {
        // M12 G6: no usable graphics card - the threaded software GS, not
        // the Machine's synchronous fallback (same bits, much faster).
        gs_note_ = m_->gs_error();
        if (!cfg.quiet) std::fprintf(stderr, "ps2emu: graphics card: %s; drawing in software\n", gs_note_.c_str());
        m_.reset();
        mc.gs = MachineConfig::GsKind::Soft;
        m_ = std::make_unique<Machine>(mc);
    }
    if (!cfg.image.empty()) {
        std::unique_ptr<disc::BlockDevice> dev = disc::open_image(cfg.image, err);
        if (!dev || !m_->attach_disc(std::move(dev), err)) return false;
    }
    if (cli::same_card_file(cfg_.mc[0], cfg_.mc[1])) {
        card_note_ = "cards 1 and 2 are the same file; card 2 left empty";
        if (!cfg.quiet) std::fprintf(stderr, "ps2emu: %s (%s)\n", card_note_.c_str(), cfg_.mc[1].c_str());
        cfg_.mc[1].clear();
    }
    if (!cli::attach_cards(*m_, cfg_.mc, cards_, cfg.quiet, err)) return false;
    if (!m_->load_elf(boot.elf, boot.boot2, err)) return false;
    pal_ = mc.region == ee::Region::Pal;
    boot_id_ = boot.boot_id;
    stem_ = cfg.image.empty() ? std::filesystem::path(cfg.boot_elf).stem().string()
                              : std::filesystem::path(cfg.image).stem().string();
    if (!cfg.quiet)
        std::fprintf(stderr, "ps2emu: boot %s (%s, %s, entry %08x)\n", boot.boot2.c_str(),
                     boot.boot_id.empty() ? "?" : boot.boot_id.c_str(), pal_ ? "PAL" : "NTSC", m_->elf_entry());
    if (!cfg.quiet && m_->gpu_gs())
        std::fprintf(stderr, "ps2emu: drawing on the graphics card (%s)\n", m_->gpu_gs()->device_name().c_str());
    m_->set_input(&live_);
    if (!cfg.wav.empty()) {
        if (!wav_.open(cfg.wav)) {
            *err = "cannot write " + cfg.wav;
            return false;
        }
        audio_.tee = &wav_;
    }
    audio_.stream = audio;
    m_->set_audio_sink(&audio_);
    return true;
}

RunResult Session::step(const input::PadState& host_pad) {
    // The Machine samples the pads at the next VblankStart, for frame
    // frames() + 1 (machine.cpp vblank_start_hook).
    const u64 next = m_->frames() + 1;
    for (unsigned p = 0; p < input::kPorts; ++p) {
        if (scripted_)
            live_.set(p, script_.at(next, p), next);
        else if (p == 0)
            live_.set(p, host_pad, next);
    }
    RunBudget budget;
    budget.frames = 1;
    budget.sync_gs = false;  // the GS thread draws on into the next frame (M9); present lags <= kCaptureLag
    last_ = m_->run(budget);
    std::fflush(g_log.sink());
    if (last_.reason != StopReason::BudgetFrames) {
        halted_ = true;
        std::fprintf(stderr, "ps2emu: stopped (%s, exit code %d) at frame %" PRIu64 "\n",
                     stop_reason_name(last_.reason), last_.exit_code, last_.frames);
    }
    return last_;
}

}  // namespace ps2::sdl
