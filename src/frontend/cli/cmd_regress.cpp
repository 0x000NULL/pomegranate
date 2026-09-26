// `ps2emu regress <dir> [--roms-dir D] [--only ID]`: replay every game in
// <dir>/<id>/checkpoints.json and compare frame CRCs at the checkpoints.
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
#include "common/counters.h"
#include "common/input.h"
#include "common/log.h"
#include "disc/block_device.h"
#include "disc/iso9660.h"
#include "disc/system_cnf.h"
#include "gs/gs_crtc.h"
#include "iop/memcard.h"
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
    std::string mc[2];  ///< "" = empty slot, "fresh", or an image path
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
    size_t p = text.find("\"checkpoints\"");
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

struct Sink {
    Game* g = nullptr;
    static void on_frame(void* self, const gs::Frame& f, u64 index) {
        Sink* s = static_cast<Sink*>(self);
        for (Checkpoint& c : s->g->cps)
            if (c.frame == index) {
                c.seen = true;
                c.actual = f.crc();
            }
    }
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

bool boot(const std::string& path, Machine*& out, std::unique_ptr<Machine>& holder, std::string& err) {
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
    MachineConfig cfg;
    cfg.libc_fio_hook = false;
    const std::string& vm = sc.vmode;
    cfg.region = (vm == "PAL" || vm == "pal") ? ee::Region::Pal : ee::Region::Ntsc;
    holder = std::make_unique<Machine>(cfg);
    out = holder.get();
    auto dev2 = disc::open_image(path, &err);
    if (!dev2 || !out->attach_disc(std::move(dev2), &err)) return false;
    return out->load_elf(elf, sc.boot2, &err);
}

}  // namespace

int cmd_regress(int argc, char** argv) {
    std::string dir, roms = "roms", only;
    for (int i = 0; i < argc; ++i) {
        const std::string a = argv[i];
        if (a == "--roms-dir" && i + 1 < argc)
            roms = argv[++i];
        else if (a == "--only" && i + 1 < argc)
            only = argv[++i];
        else if (!a.empty() && a[0] == '-')
            dir.clear(), i = argc;
        else if (dir.empty())
            dir = a;
    }
    if (dir.empty()) {
        std::fputs("usage: ps2emu regress <dir> [--roms-dir D] [--only ID]\n", stderr);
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
        g_counters.clear();
        std::unique_ptr<Machine> holder;
        Machine* m = nullptr;
        std::string err;
        if (!boot(img, m, holder, err)) {
            std::printf("%s: FAIL boot: %s\n", g.id.c_str(), err.c_str());
            rc = 1;
            continue;
        }
        bool cards_ok = true;
        for (unsigned slot = 0; slot < 2 && cards_ok; ++slot) {
            if (g.mc[slot].empty()) continue;
            std::vector<u8> card;
            cards_ok = card_image(gp, g.mc[slot], card, err) && m->insert_card(slot, std::move(card), nullptr, &err);
        }
        if (!cards_ok) {
            std::printf("%s: FAIL memory card: %s\n", g.id.c_str(), err.c_str());
            rc = 1;
            continue;
        }
        Sink sink{&g};
        m->set_frame_sink(&sink, &Sink::on_frame);
        if (has_input) m->set_input(&script);
        u64 last = 0;
        for (const Checkpoint& c : g.cps) last = std::max(last, c.frame);
        RunBudget b;
        b.frames = static_cast<s64>(last);
        const RunResult r = m->run(b);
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
    }
    std::printf("regress: %u/%u checkpoints matched\n", matched, checked);
    return rc;
}
