// One running game in the window: the Machine, its disc and cards, the
// pads, the audio tee, and the frame step. Boot is `ps2emu run`'s
// (cli::boot_from_image + attach_disc + load_elf); a Session never reads the
// host clock (pacing is the App's).
#pragma once
#include <SDL3/SDL.h>

#include <memory>
#include <string>
#include <vector>

#include "card_file.h"
#include "common/audio.h"
#include "common/input.h"
#include "machine/machine.h"

namespace ps2::sdl {

struct SessionConfig {
    std::string image;     // disc image, or empty with boot_elf
    std::string boot_elf;  // --boot-elf
    std::string input;     // --input script (replaces the live pads)
    std::string wav;       // --wav tee
    std::string mc[2];     // card files ("" = slot empty)
    bool quiet = false;
    bool jit = true, vu_jit = true;
    s64 gs_threads = -1;  // -1: half the logical CPUs, at most 6
    /// M12 G6: Gpu draws on the graphics card (gs/gpu/gpu_gs.h); if no
    /// device opens, the session runs the software GS with gs_threads and
    /// gs_note() says why.
    MachineConfig::GsKind gs = MachineConfig::GsKind::Soft;
};

/// Tees SPU2 output to the SDL audio stream and an optional WAV. Never feeds
/// anything back into the emulation.
class SdlAudio final : public AudioSink {
public:
    SDL_AudioStream* stream = nullptr;
    AudioSink* tee = nullptr;
    u64 pushed = 0;  ///< frames seen since the last take_pushed()
    bool silent = false;  ///< drop samples (a menu is open)
    int volume = 100;     ///< percent, applied after the WAV tee (a --wav capture stays unscaled)
    void push(const s16* lr, u32 frames) override;
    u64 take_pushed() {
        const u64 n = pushed;
        pushed = 0;
        return n;
    }

private:
    std::vector<s16> scaled_;
};

class Session {
public:
    Session() = default;
    Session(const Session&) = delete;
    Session& operator=(const Session&) = delete;
    ~Session();

    /// Boots; on failure `err` says why and the session is unusable.
    bool start(const SessionConfig& cfg, SDL_AudioStream* audio, std::string* err);
    Machine& machine() { return *m_; }
    const Machine& machine() const { return *m_; }

    /// Runs one frame with these pads (port 0 from the host unless scripted).
    RunResult step(const input::PadState& host_pad);

    bool halted() const { return halted_; }
    const RunResult& last() const { return last_; }
    bool pal() const { return pal_; }
    const std::string& boot_id() const { return boot_id_; }
    const std::string& stem() const { return stem_; }
    const std::string& image() const { return cfg_.image; }
    const SessionConfig& config() const { return cfg_; }
    /// The card file in `slot`, "" when the slot is empty.
    const std::string& card_path(unsigned slot) const { return cfg_.mc[slot & 1u]; }
    /// Frames pushed to the audio queue since the last call (pacing).
    u64 take_audio() { return audio_.take_pushed(); }
    void mute(bool on) { audio_.silent = on; }
    void set_volume(int percent) { audio_.volume = percent; }
    bool loaded_state() const { return loaded_state_; }
    void note_state_loaded() { loaded_state_ = true; }
    void resume() { halted_ = false; }
    std::string recording() const { return live_.recording(); }
    /// M12 G6: why the graphics card asked for is not drawing ("" when it is,
    /// or when software was asked for).
    const std::string& gs_note() const { return gs_note_; }
    /// Why card 2 was left out ("" when it was not).
    const std::string& card_note() const { return card_note_; }

private:
    SessionConfig cfg_;
    std::string gs_note_;
    std::string card_note_;
    std::unique_ptr<Machine> m_;
    std::unique_ptr<cli::CardFile> cards_[2];
    input::LiveInput live_;
    input::InputScript script_;
    bool scripted_ = false;
    WavWriter wav_;
    SdlAudio audio_;
    RunResult last_;
    bool halted_ = false, pal_ = false, loaded_state_ = false;
    std::string boot_id_, stem_;
};

}  // namespace ps2::sdl
