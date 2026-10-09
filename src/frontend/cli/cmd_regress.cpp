// `ps2emu regress <dir> [--roms-dir D] [--only ID] [--jit] [--gs-threads N]
//                       [--wav F] [--dump-frames DIR [--dump-every N]] [--card-out F]`:
// replay every game in <dir>/<id>/checkpoints.json and compare frame CRCs at
// the checkpoints.
//
// checkpoints.json (hand-written, a tiny subset of JSON parsed here):
//   { "image": "<file name under the roms dir>",
//     "checkpoints": [ { "frame": 480, "crc": "5b1c2d3e", "note": "..." }, ... ] }
// "crc" is the CRC-32 of the CRTC frame captured at that vblank
// (Machine::last_frame, gs::Frame::crc); "?" prints the actual value (used to
// record a new checkpoint). <dir>/<id>/input.txt, when present, is a pad
// script (common/input.h) replayed from frame 1. A game whose image is
// missing is reported and skipped.
//
// M8: optional "mc1" / "mc2" keys put a memory card in slot 1 / 2 for the
// replay: "fresh" = a freshly formatted card (iop/memcard.h
// mc::format_image, fixed timestamps), anything else = a card image path
// relative to <dir>/<id>/. Either way the card lives in memory only - every
// replay starts from the same pristine card and nothing is written back.
//
// M8 (lane D3): an optional "reboot": [frame, ...] key (before
// "checkpoints") power-cycles the console at those vblanks: when the replay
// reaches frame R, the Machine is destroyed and a new one boots the disc
// again from SYSTEM.CNF, with each slot's card carried over as the old
// machine left it (its whole image, including everything the game saved).
// Nothing else survives, exactly like a second `ps2emu run --mc1 F` process
// on the card file the first one wrote - this is the save/load round trip
// proof, and it needs no committed card image. Frame numbers stay global:
// input.txt events, checkpoints and the frame dump count from the first
// boot (the new machine's frame k is replay frame R + k), so the input
// script simply continues. Deterministic: the carried card is a pure
// function of the replay so far.
//
// Options. --jit / --gs-threads N choose the EE JIT and GS raster threads
// (PS2EMU_PROMPT_PHASE2.md §1: regress runs use them; the ledger and a plain
// replay prove the CRCs are identical). --wav F (with --only) writes the
// SPU2 output of the whole replay, across reboots. --dump-frames DIR writes
// DIR/<id>/frame_NNNNN.png (global frame numbers) for every checkpoint frame
// and, with --dump-every N, every N-th frame. --card-out F (with --only)
// writes slot 1's final card image (for `ps2emu mc ls|check`).
//
// Exit codes: 0 every checkpoint matched, 1 a mismatch or a run failure,
// 2 usage, 7 host error (unreadable directory / malformed json).
#include <algorithm>
#include <cinttypes>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <memory>
#include <string>
#include <vector>

#include "cli_util.h"
#include "commands.h"
#include "common/audio.h"
#include "common/counters.h"
#include "common/input.h"
#include "common/log.h"
#include "disc/block_device.h"
#include "disc/iso9660.h"
#include "disc/system_cnf.h"
#include "gs/gs_crtc.h"
#include "iop/memcard.h"
#include "gs_opt.h"
#include "machine/machine.h"

using namespace ps2;

namespace {

struct Checkpoint {
    u64 frame = 0;
    std::string crc;  // 8 hex digits or "?"
    bool seen = false;
    u32 actual = 0;
};

struct Game {
    std::string id;
    std::string image;
    std::vector<Checkpoint> cps;
    std::string mc[2];         ///< "" = empty slot, "fresh", or an image path
    std::vector<u64> reboots;  ///< ascending global frames (see the header)
};

/// The string value following `"key"` from `pos`, or "" (advances pos).
std::string json_string(const std::string& s, const char* key, size_t& pos) {
    const std::string k = std::string("\"") + key + "\"";
    size_t p = s.find(k, pos);
    if (p == std::string::npos) return {};
    p = s.find(':', p + k.size());
    if (p == std::string::npos) return {};
    p = s.find('"', p);
    if (p == std::string::npos) return {};
    const size_t e = s.find('"', p + 1);
    if (e == std::string::npos) return {};
    pos = e + 1;
    return s.substr(p + 1, e - p - 1);
}

/// `"reboot": [n, n, ...]` before the checkpoints; false if malformed.
bool parse_reboots(const std::string& text, size_t cps_at, std::vector<u64>& out) {
    const size_t k = text.find("\"reboot\"");
    if (k == std::string::npos || k > cps_at) return true;
    const size_t open = text.find('[', k);
    const size_t close = text.find(']', k);
    if (open == std::string::npos || close == std::string::npos || close < open) return false;
    const char* p = text.c_str() + open + 1;
    const char* end = text.c_str() + close;
    while (p < end) {
        if (*p >= '0' && *p <= '9') {
            char* q = nullptr;
            const u64 v = std::strtoull(p, &q, 10);
            if (v == 0 || (!out.empty() && v <= out.back())) return false;
            out.push_back(v);
            p = q;
        } else if (*p == ',' || *p == ' ' || *p == '\n' || *p == '\r' || *p == '\t') {
            ++p;
        } else {
            return false;
        }
    }
    return true;
}

bool parse_game(const std::string& text, Game& g) {
    size_t pos = 0;
    g.image = json_string(text, "image", pos);
    if (g.image.empty()) return false;
    const size_t cps_at = text.find("\"checkpoints\"");
    for (unsigned slot = 0; slot < 2; ++slot) {
        size_t q = 0;
        const char* key = slot ? "mc2" : "mc1";
        const size_t k = text.find(std::string("\"") + key + "\"");
        if (k != std::string::npos && k < cps_at) g.mc[slot] = json_string(text, key, q);
    }
    if (!parse_reboots(text, cps_at, g.reboots)) return false;
    size_t p = cps_at;
    if (p == std::string::npos) return false;
    for (;;) {
        const size_t f = text.find("\"frame\"", p);
        if (f == std::string::npos) break;
        const size_t colon = text.find(':', f);
        if (colon == std::string::npos) return false;
        Checkpoint c;
        c.frame = std::strtoull(text.c_str() + colon + 1, nullptr, 10);
        size_t q = colon;
        c.crc = json_string(text, "crc", q);
        if (c.crc.empty() || c.frame == 0) return false;
        g.cps.push_back(c);
        p = q;
    }
    return !g.cps.empty();
}

/// The frame sink: checkpoint CRCs and the optional PNG dump, indexed by
/// the global replay frame (machine frame + the frames before the last
/// reboot).
struct Sink {
    Game* g = nullptr;
    u64 offset = 0;
    std::string dump_dir;  ///< "" = no PNGs
    u64 dump_every = 0;    ///< 0 = checkpoint frames only
    bool dump_failed = false;

    static void on_frame(void* self, const gs::Frame& f, u64 index) {
        Sink* s = static_cast<Sink*>(self);
        const u64 at = index + s->offset;
        bool is_cp = false;
        for (Checkpoint& c : s->g->cps)
            if (c.frame == at) {
                c.seen = true;
                c.actual = f.crc();
                is_cp = true;
            }
        if (s->dump_dir.empty() || s->dump_failed) return;
        if (!is_cp && (s->dump_every == 0 || at % s->dump_every != 0)) return;
        std::vector<u8> png;
        if (!gs::encode_png(f, png)) return;
        char name[32];
        std::snprintf(name, sizeof name, "/frame_%05llu.png", static_cast<unsigned long long>(at));
        if (!cli::write_whole_file(s->dump_dir + name, png.data(), png.size())) {
            std::fprintf(stderr, "ps2emu regress: cannot write %s%s (frame dumping stopped)\n", s->dump_dir.c_str(),
                         name);
            s->dump_failed = true;
        }
    }
};

/// The input script seen from a rebooted machine: its frame k is replay
/// frame offset + k.
class OffsetInput final : public input::InputSource {
public:
    const input::InputSource* src = nullptr;
    u64 offset = 0;
    input::PadState at(u64 frame, unsigned port) const override { return src->at(frame + offset, port); }
};

/// The card image for a checkpoints.json "mcN" value (see the header).
bool card_image(const std::filesystem::path& game_dir, const std::string& spec, std::vector<u8>& img,
                std::string& err) {
    if (spec == "fresh") {
        img = iop::mc::format_image();
        return true;
    }
    if (!cli::read_whole_file((game_dir / spec).string(), img)) {
        err = "cannot read memory card image " + spec;
        return false;
    }
    return true;
}

bool boot(const std::string& path, const MachineConfig& base, Machine*& out, std::unique_ptr<Machine>& holder,
          std::string& err) {
    auto dev = disc::open_image(path, &err);
    if (!dev) return false;
    disc::Iso9660 iso;
    if (!iso.open(*dev, &err)) return false;
    const disc::DirEntry* cnf = iso.find("SYSTEM.CNF");
    std::vector<u8> bytes;
    if (!cnf || !iso.read_file(*cnf, bytes)) {
        err = "no readable SYSTEM.CNF";
        return false;
    }
    disc::SystemCnf sc;
    if (!disc::SystemCnf::parse(std::string_view(reinterpret_cast<const char*>(bytes.data()), bytes.size()), sc)) {
        err = "SYSTEM.CNF has no BOOT2 line";
        return false;
    }
    const disc::DirEntry* e = iso.find(sc.boot_path());
    if (!e) e = iso.find(sc.boot2);
    std::vector<u8> elf;
    if (!e || !iso.read_file(*e, elf)) {
        err = "boot ELF not found: " + sc.boot2;
        return false;
    }
    MachineConfig cfg = base;
    cfg.libc_fio_hook = false;
    const std::string& vm = sc.vmode;
    cfg.region = (vm == "PAL" || vm == "pal") ? ee::Region::Pal : ee::Region::Ntsc;
    holder.reset();  // a reboot: the old machine (and its GS threads) go first
    holder = std::make_unique<Machine>(cfg);
    out = holder.get();
    if (!out->gs_error().empty()) {
        err = "--gs gpu: " + out->gs_error();
        return false;
    }
    auto dev2 = disc::open_image(path, &err);
    if (!dev2 || !out->attach_disc(std::move(dev2), &err)) return false;
    return out->load_elf(elf, sc.boot2, &err);
}

}  // namespace

int cmd_regress(int argc, char** argv) {
    std::string dir, roms = "roms", only, wav_path, dump_dir, card_out;
    MachineConfig base;
    u64 dump_every = 0;
    bool usage = false;
    for (int i = 0; i < argc; ++i) {
        const std::string a = argv[i];
        if (a == "--roms-dir" && i + 1 < argc) {
            roms = argv[++i];
        } else if (a == "--only" && i + 1 < argc) {
            only = argv[++i];
        } else if (a == "--jit") {
            base.jit = true;
        } else if (a == "--no-vu-jit") {
            base.vu_jit = false;
        } else if (a == "--gs-threads" && i + 1 < argc) {
            const long n = std::strtol(argv[++i], nullptr, 10);
            if (n < 0 || n > 64) usage = true;
            base.gs_threads = static_cast<unsigned>(n < 0 ? 0 : n);
        } else if (const int g = cli::gs_flag(argc, argv, i, false, base.gs); g != 0) {
            if (g < 0) usage = true;
        } else if (const int v = cli::gs_verify_flag(a, base.gs_verify); v != 0) {
            if (v < 0) usage = true;
        } else if (a == "--wav" && i + 1 < argc) {
            wav_path = argv[++i];
        } else if (a == "--dump-frames" && i + 1 < argc) {
            dump_dir = argv[++i];
        } else if (a == "--dump-every" && i + 1 < argc) {
            dump_every = std::strtoull(argv[++i], nullptr, 10);
        } else if (a == "--card-out" && i + 1 < argc) {
            card_out = argv[++i];
        } else if (!a.empty() && a[0] == '-') {
            usage = true;
        } else if (dir.empty()) {
            dir = a;
        }
    }
    if ((!wav_path.empty() || !card_out.empty()) && only.empty()) usage = true;
    if (!cli::gs_verify_usage_ok(base)) usage = true;
    if (dir.empty() || usage) {
        std::fputs(
            "usage: ps2emu regress <dir> [--roms-dir D] [--only ID] [--jit] [--gs-threads N] [--gs soft|gpu]\n"
            "                      [--gs-verify[=N]] [--wav F] [--dump-frames DIR [--dump-every N]] [--card-out F]\n"
            "       (--wav and --card-out need --only)\n",
            stderr);
        return 2;
    }
    std::error_code ec;
    std::vector<std::filesystem::path> games;
    for (const auto& ent : std::filesystem::directory_iterator(dir, ec))
        if (ent.is_directory() && std::filesystem::exists(ent.path() / "checkpoints.json")) games.push_back(ent.path());
    if (ec) {
        std::fprintf(stderr, "ps2emu regress: cannot read %s\n", dir.c_str());
        return 7;
    }
    std::sort(games.begin(), games.end());

    int rc = 0;
    unsigned checked = 0, matched = 0;
    for (const auto& gp : games) {
        Game g;
        g.id = gp.filename().string();
        if (!only.empty() && g.id != only) continue;
        std::vector<u8> jb;
        if (!cli::read_whole_file((gp / "checkpoints.json").string(), jb)) return 7;
        if (!parse_game(std::string(jb.begin(), jb.end()), g)) {
            std::fprintf(stderr, "ps2emu regress: %s: malformed checkpoints.json\n", g.id.c_str());
            return 7;
        }
        const std::string img = (std::filesystem::path(roms) / g.image).string();
        if (!std::filesystem::exists(img)) {
            std::printf("%s: SKIP (image %s not present)\n", g.id.c_str(), img.c_str());
            continue;
        }
        input::InputScript script;
        const bool has_input = std::filesystem::exists(gp / "input.txt");
        if (has_input) {
            std::vector<u8> tb;
            std::string perr;
            if (!cli::read_whole_file((gp / "input.txt").string(), tb) ||
                !script.parse(std::string_view(reinterpret_cast<const char*>(tb.data()), tb.size()), &perr)) {
                std::fprintf(stderr, "ps2emu regress: %s: bad input.txt: %s\n", g.id.c_str(), perr.c_str());
                return 7;
            }
        }
        u64 last = 0;
        for (const Checkpoint& c : g.cps) last = std::max(last, c.frame);

        Sink sink;
        sink.g = &g;
        if (!dump_dir.empty()) {
            sink.dump_dir = (std::filesystem::path(dump_dir) / g.id).string();
            std::filesystem::create_directories(sink.dump_dir, ec);
            sink.dump_every = dump_every;
        }
        WavWriter wav;
        if (!wav_path.empty() && !wav.open(wav_path)) {
            std::fprintf(stderr, "ps2emu regress: cannot write %s\n", wav_path.c_str());
            return 7;
        }
        OffsetInput shifted;
        shifted.src = &script;

        g_counters.clear();
        std::unique_ptr<Machine> holder;
        Machine* m = nullptr;
        std::vector<u8> carried[2];  ///< cards handed from one boot to the next
        bool carry = false;
        std::string err;
        RunResult r;
        bool failed = false;
        cli::VerifyTally verify;  // M12 G4: over every boot of the game
        // One pass per boot: the first, then one after every reboot frame
        // below `last`.
        for (size_t leg = 0; leg <= g.reboots.size() && !failed; ++leg) {
            const u64 start = leg ? g.reboots[leg - 1] : 0;
            if (start >= last) break;
            const u64 stop = leg < g.reboots.size() ? std::min(g.reboots[leg], last) : last;
            if (m) m->set_audio_sink(nullptr);
            if (m) verify.add(*m);
            if (!boot(img, base, m, holder, err)) {
                std::printf("%s: FAIL boot%s: %s\n", g.id.c_str(), leg ? " (reboot)" : "", err.c_str());
                failed = true;
                break;
            }
            bool cards_ok = true;
            for (unsigned slot = 0; slot < 2 && cards_ok; ++slot) {
                std::vector<u8> card;
                if (carry) {
                    if (carried[slot].empty()) continue;
                    card = std::move(carried[slot]);
                } else {
                    if (g.mc[slot].empty()) continue;
                    cards_ok = card_image(gp, g.mc[slot], card, err);
                }
                cards_ok = cards_ok && m->insert_card(slot, std::move(card), nullptr, &err);
            }
            if (!cards_ok) {
                std::printf("%s: FAIL memory card: %s\n", g.id.c_str(), err.c_str());
                failed = true;
                break;
            }
            sink.offset = start;
            shifted.offset = start;
            m->set_frame_sink(&sink, &Sink::on_frame);
            if (has_input) m->set_input(&shifted);
            if (!wav_path.empty()) m->set_audio_sink(&wav);
            RunBudget b;
            b.frames = static_cast<s64>(stop - start);
            r = m->run(b);
            r.frames += start;
            if (r.reason != StopReason::BudgetFrames) break;  // reported below as "not reached"
            if (leg < g.reboots.size() && stop == g.reboots[leg]) {
                for (unsigned slot = 0; slot < 2; ++slot) {
                    const iop::MemCard& mc = m->sio2().card(slot);
                    carried[slot].clear();
                    if (mc.present()) carried[slot].assign(mc.image().begin(), mc.image().end());
                }
                carry = true;
                std::printf("%s: frame %" PRIu64 ": reboot (cards carried over)\n", g.id.c_str(), stop);
            }
        }
        if (m) m->set_audio_sink(nullptr);
        if (m) verify.add(*m);
        wav.close();
        if (base.gs_verify && !failed) {
            const std::string pre = g.id + ": " + (verify.mismatches ? "FAIL " : "");
            if (!verify.print(stdout, pre.c_str())) rc = 1;
        }
        if (failed) {
            rc = 1;
            continue;
        }
        if (!card_out.empty() && m) {
            const iop::MemCard& mc = m->sio2().card(0);
            if (!mc.present() || !cli::write_whole_file(card_out, mc.image().data(), mc.image().size())) {
                std::fprintf(stderr, "ps2emu regress: cannot write card %s\n", card_out.c_str());
                rc = 1;
            }
        }
        for (const Checkpoint& c : g.cps) {
            char got[16];
            std::snprintf(got, sizeof got, "%08x", c.actual);
            ++checked;
            if (!c.seen) {
                std::printf("%s: frame %" PRIu64 ": FAIL not reached (stop %s at frame %" PRIu64 ")\n", g.id.c_str(),
                            c.frame, stop_reason_name(r.reason), r.frames);
                rc = 1;
            } else if (c.crc == "?") {
                std::printf("%s: frame %" PRIu64 ": crc %s (record it)\n", g.id.c_str(), c.frame, got);
            } else if (c.crc == got) {
                std::printf("%s: frame %" PRIu64 ": ok %s\n", g.id.c_str(), c.frame, got);
                ++matched;
            } else {
                std::printf("%s: frame %" PRIu64 ": FAIL crc %s, expected %s\n", g.id.c_str(), c.frame, got,
                            c.crc.c_str());
                rc = 1;
            }
        }
        if (!wav_path.empty())
            std::printf("%s: wav %s: %" PRIu64 " frames, %" PRIu64 " non-silent, peak %u, hash %016" PRIx64 "\n",
                        g.id.c_str(), wav_path.c_str(), wav.frames(), wav.nonsilent_frames(), wav.peak(), wav.hash());
        std::fflush(stdout);
    }
    std::printf("regress: %u/%u checkpoints matched\n", matched, checked);
    return rc;
}
