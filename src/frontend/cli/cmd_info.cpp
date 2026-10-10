// `ps2emu info <image>...`: the Milestone-0 recon report.
//
// Data flow: image (chd / iso / bin+cue) -> ISO9660 -> SYSTEM.CNF -> boot ELF
// -> static scanners (syscalls, rom0: strings, VU microcode, MPEG) plus the
// disc inventory (IRX, IOPRP, video files) -> ReconReport -> text / JSON /
// MANIFEST row / ranking. A bare .elf argument produces an ELF-only report.
#include <algorithm>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <string>
#include <vector>

#include "cli_util.h"
#include "commands.h"
#include "common/elf.h"
#include "common/recon_report.h"
#include "common/recon_scan.h"
#include "common/sha256.h"
#include "disc/block_device.h"
#include "disc/image_chd.h"
#include "disc/iso9660.h"
#include "disc/romdir.h"
#include "disc/system_cnf.h"

namespace fs = std::filesystem;
using namespace ps2;
using ps2::cli::ends_with_ci;
using ps2::cli::read_whole_file;

namespace {

struct Options {
    std::vector<std::string> inputs;
    bool rank = false;
    bool hash = true;
    std::string json_dir;
    std::string manifest;
    std::string extract_dir;  // --extract-boot-elf DIR: write <bootid>.elf for `ps2emu elf`
};

bool is_video_name(const std::string& p) {
    static const char* const kExt[] = {".PSS", ".MPG", ".M2V", ".IPU", ".SFD", ".BIK", ".STR"};
    for (const char* e : kExt)
        if (ends_with_ci(p, e)) return true;
    return false;
}

// Streaming SHA-256 of the container file, cached in <json_dir>/hashes.txt as
// "<hex> <size>/<mtime> <file name>" so a second `make info` costs nothing.
// The mtime is in the key: a re-dumped image is often the same size.
std::string hash_file(const std::string& path, const std::string& cache_path) {
    const std::string name = fs::path(path).filename().string();
    std::string key;
    {
        std::error_code ec;
        const u64 size = static_cast<u64>(fs::file_size(path, ec));
        const auto mtime = fs::last_write_time(path, ec).time_since_epoch().count();
        key = std::to_string(size) + "/" + std::to_string(static_cast<long long>(mtime));
    }
    if (!cache_path.empty()) {
        if (FILE* c = std::fopen(cache_path.c_str(), "r")) {
            char line[1024];
            while (std::fgets(line, sizeof line, c)) {
                std::string l(line);
                while (!l.empty() && (l.back() == '\n' || l.back() == '\r')) l.pop_back();
                size_t sp1 = l.find(' ');
                size_t sp2 = l.find(' ', sp1 == std::string::npos ? sp1 : sp1 + 1);
                if (sp1 == std::string::npos || sp2 == std::string::npos) continue;
                if (l.substr(sp2 + 1) == name && l.substr(sp1 + 1, sp2 - sp1 - 1) == key) {
                    std::fclose(c);
                    return l.substr(0, sp1);
                }
            }
            std::fclose(c);
        }
    }
    FILE* f = std::fopen(path.c_str(), "rb");
    if (!f) return "";
    Sha256 h;
    std::vector<u8> buf(1u << 20);
    size_t n;
    while ((n = std::fread(buf.data(), 1, buf.size(), f)) > 0) h.update(buf.data(), n);
    std::fclose(f);
    u8 digest[32];
    h.finish(digest);
    std::string hex = sha256_hex(digest);
    if (!cache_path.empty()) {
        if (FILE* c = std::fopen(cache_path.c_str(), "a")) {
            std::fprintf(c, "%s %s %s\n", hex.c_str(), key.c_str(), name.c_str());
            std::fclose(c);
        }
    }
    return hex;
}

void scan_elf_into(const ElfFile& elf, size_t file_size, ReconReport& r) {
    r.elf_size = static_cast<u32>(file_size);
    r.elf_entry = elf.entry();
    r.elf_segments = static_cast<u32>(elf.segments().size());
    for (const auto& s : elf.sections())
        if (!s.name.empty()) r.elf_section_names.push_back(s.name);
    r.syscalls = scan_syscalls(elf);
    r.vu = scan_vu_microcode(elf);
    // Strings: over every PT_LOAD segment's file bytes.
    StringScan merged;
    for (const auto& seg : elf.segments()) {
        if (seg.type != 1) continue;  // PT_LOAD
        StringScan part = scan_prefixed_strings(elf.segment_data(seg));
        for (auto& hit : part.strings) {
            auto it = std::find_if(merged.strings.begin(), merged.strings.end(),
                                   [&](const StringHit& x) { return x.text == hit.text; });
            if (it == merged.strings.end())
                merged.strings.push_back(hit);
            else
                it->count += hit.count;
        }
    }
    std::sort(merged.strings.begin(), merged.strings.end(), [](const StringHit& a, const StringHit& b) {
        if (a.count != b.count) return a.count > b.count;
        return a.text < b.text;
    });
    r.strings = std::move(merged);
}

bool recon_elf_file(const std::string& path, ReconReport& r) {
    std::vector<u8> data;
    if (!read_whole_file(path, data)) {
        r.notes.push_back("cannot read file");
        return false;
    }
    ElfFile elf;
    std::string err;
    if (!elf.parse(data, &err)) {
        r.notes.push_back("ELF parse failed: " + err);
        return false;
    }
    r.format = "elf";
    r.raw_size = data.size();
    scan_elf_into(elf, data.size(), r);
    return true;
}

bool recon_image(const std::string& path, const Options& opt, ReconReport& r) {
    std::string err;
    auto dev = disc::open_image(path, &err);
    if (!dev) {
        r.notes.push_back("open_image failed: " + err);
        return false;
    }
    r.format = dev->format_name();
    r.raw_size = dev->raw_size();
    r.media = dev->media() == disc::Media::DVD ? "DVD" : dev->media() == disc::Media::CD ? "CD" : "?";
#if PS2EMU_HAVE_CHD
    if (std::strcmp(dev->format_name(), "chd") == 0) {
        auto* chd = static_cast<disc::ChdImage*>(dev.get());
        const auto& ci = chd->info();
        r.chd_tracks = ci.track_lines;
        r.notes.push_back("chd v" + std::to_string(ci.version) + " hunkbytes=" + std::to_string(ci.hunkbytes) +
                          " unitbytes=" + std::to_string(ci.unitbytes));
    }
#endif
    if (opt.hash) r.sha256_hex = hash_file(path, opt.json_dir.empty() ? "" : opt.json_dir + "/hashes.txt");

    disc::Iso9660 iso;
    if (!iso.open(*dev, &err)) {
        r.notes.push_back("ISO9660 open failed: " + err);
        return false;
    }
    r.volume_id = iso.volume_id();

    // Disc inventory.
    for (const auto& e : iso.entries()) {
        if (e.is_dir) continue;
        if (ends_with_ci(e.path, ".IRX")) r.disc_irx.push_back(e.path);
        const std::string base = e.path.substr(e.path.find_last_of('\\') + 1);
        if (base.rfind("IOPRP", 0) == 0 && ends_with_ci(base, ".IMG")) r.disc_ioprp.push_back(e.path);
        if (is_video_name(e.path)) r.video_files.push_back(e.path);
    }
    for (const auto& p : r.disc_ioprp) {
        const disc::DirEntry* e = iso.find(p);
        std::vector<u8> img;
        if (!e || !iso.read_file(*e, img)) continue;
        std::vector<disc::RomDirEntry> mods;
        std::string rerr;
        if (!disc::parse_romdir(img, mods, &rerr)) {
            r.notes.push_back(p + ": ROMDIR parse failed: " + rerr);
            continue;
        }
        for (const auto& m : mods) r.ioprp_modules.push_back(p + " " + m.name + " " + std::to_string(m.size));
    }

    // Embedded IRX (DECISIONS #41(a)): packed archives such as Disgaea's
    // \SYSTEM\MODIRX.PAK don't show up as loose *.IRX disc entries. Heuristic:
    // scan every disc file <= 64 MB whose extension is .PAK/.IMG/.BIN/.DAT
    // (case-insensitive) for embedded ELF/IRX headers via scan_embedded_irx().
    // (IOPRP*.IMG files are covered here too, in addition to the ROMDIR parse
    // above -- the two checks validate each other.)
    {
        constexpr u64 kEmbeddedIrxMaxSize = 64ull * 1024 * 1024;
        for (const auto& e : iso.entries()) {
            if (e.is_dir || e.size == 0 || e.size > kEmbeddedIrxMaxSize) continue;
            const bool candidate = ends_with_ci(e.path, ".PAK") || ends_with_ci(e.path, ".IMG") ||
                                    ends_with_ci(e.path, ".BIN") || ends_with_ci(e.path, ".DAT");
            if (!candidate) continue;
            std::vector<u8> blob;
            if (!iso.read_file(e, blob)) continue;
            for (const auto& hit : scan_embedded_irx(blob).hits) {
                char buf[512];
                std::snprintf(buf, sizeof(buf), "%s+0x%x: %s %u.%02u", e.path.c_str(), hit.offset,
                              hit.name.empty() ? "?" : hit.name.c_str(), hit.version >> 8, hit.version & 0xFF);
                r.embedded_irx.push_back(buf);
            }
        }
    }

    if (!r.video_files.empty()) {
        // Sniff the largest video file's first 64 sectors.
        const disc::DirEntry* best = nullptr;
        for (const auto& p : r.video_files) {
            const disc::DirEntry* e = iso.find(p);
            if (e && (!best || e->size > best->size)) best = e;
        }
        std::vector<u8> head;
        if (best && iso.read_file_prefix(*best, 64 * 2048, head)) r.mpeg = scan_mpeg(head);
    }

    // SYSTEM.CNF and the boot ELF.
    const disc::DirEntry* cnf = iso.find("SYSTEM.CNF");
    if (!cnf) {
        r.notes.push_back("no SYSTEM.CNF");
        return false;
    }
    std::vector<u8> cnf_bytes;
    if (!iso.read_file(*cnf, cnf_bytes)) {
        r.notes.push_back("SYSTEM.CNF unreadable");
        return false;
    }
    disc::SystemCnf sc;
    if (!disc::SystemCnf::parse(std::string_view(reinterpret_cast<const char*>(cnf_bytes.data()), cnf_bytes.size()),
                                sc)) {
        r.notes.push_back("SYSTEM.CNF parse failed");
        return false;
    }
    r.boot2 = sc.boot2;
    r.ver = sc.ver;
    r.vmode = sc.vmode;
    r.boot_id = sc.boot_id();
    r.boot_path = sc.boot2;
    r.region = sc.region_guess();

    const disc::DirEntry* boot = iso.find(sc.boot_path());
    if (!boot) boot = iso.find(sc.boot2);
    if (!boot) {
        r.notes.push_back("boot ELF not found on disc: " + sc.boot2);
        return false;
    }
    std::vector<u8> elf_bytes;
    if (!iso.read_file(*boot, elf_bytes)) {
        r.notes.push_back("boot ELF unreadable");
        return false;
    }
    ElfFile elf;
    if (!elf.parse(elf_bytes, &err)) {
        r.notes.push_back("boot ELF parse failed: " + err);
        return false;
    }
    scan_elf_into(elf, elf_bytes.size(), r);
    if (!opt.extract_dir.empty()) {
        std::error_code ec;
        fs::create_directories(opt.extract_dir, ec);
        const std::string out = opt.extract_dir + "/" + (r.boot_id.empty() ? std::string("boot") : r.boot_id) + ".elf";
        if (FILE* f = std::fopen(out.c_str(), "wb")) {
            std::fwrite(elf_bytes.data(), 1, elf_bytes.size(), f);
            std::fclose(f);
            r.notes.push_back("boot ELF extracted to " + out);
        }
    }
    return true;
}

std::string safe_name(const std::string& s) {
    std::string out;
    for (char c : s) out += (std::isalnum(static_cast<unsigned char>(c)) || c == '-' || c == '_' || c == '.') ? c : '_';
    return out.empty() ? "unknown" : out;
}

int usage() {
    std::fputs("usage: ps2emu info <image|elf>... [--rank] [--json DIR] [--manifest FILE] [--no-hash]\n", stderr);
    return 2;
}

}  // namespace

int cmd_info(int argc, char** argv) {
    Options opt;
    for (int i = 0; i < argc; ++i) {
        std::string a = argv[i];
        if (a == "--rank") {
            opt.rank = true;
        } else if (a == "--no-hash") {
            opt.hash = false;
        } else if (a == "--json" && i + 1 < argc) {
            opt.json_dir = argv[++i];
        } else if (a == "--manifest" && i + 1 < argc) {
            opt.manifest = argv[++i];
        } else if (a == "--extract-boot-elf" && i + 1 < argc) {
            opt.extract_dir = argv[++i];
        } else if (!a.empty() && a[0] == '-') {
            return usage();
        } else {
            opt.inputs.push_back(a);
        }
    }
    if (opt.inputs.empty()) return usage();
    if (!opt.json_dir.empty()) {
        std::error_code ec;
        fs::create_directories(opt.json_dir, ec);
    }

    std::vector<ReconReport> reports;
    int failures = 0;
    for (const auto& in : opt.inputs) {
        ReconReport r;
        r.file_name = fs::path(in).filename().string();
        bool ok = ends_with_ci(in, ".elf") ? recon_elf_file(in, r) : recon_image(in, opt, r);
        if (!ok) ++failures;
        compute_score(r);
        write_text(r, stdout);
        std::fputs("\n", stdout);
        std::fflush(stdout);
        if (!opt.json_dir.empty()) {
            std::string jn = opt.json_dir + "/" + safe_name(r.boot_id.empty() ? r.file_name : r.boot_id) + ".json";
            if (FILE* jf = std::fopen(jn.c_str(), "w")) {
                write_json(r, jf);
                std::fclose(jf);
            }
        }
        reports.push_back(std::move(r));
    }

    if (opt.rank || !opt.manifest.empty()) {
        std::sort(reports.begin(), reports.end(), [](const ReconReport& a, const ReconReport& b) {
            if (a.score != b.score) return a.score > b.score;
            return a.file_name < b.file_name;
        });
    }
    if (opt.rank) {
        std::fputs("=== ranking (score, boot id, region, IRX, video, fmv, vu bytes, syscalls) ===\n", stdout);
        for (const auto& r : reports)
            std::fprintf(stdout, "%4d  %-10s %-6s irx=%-3zu vid=%-3zu fmv=%-8s vu=%-7llu sys=%-3llu  %s\n", r.score,
                         r.boot_id.c_str(), r.region.c_str(), r.disc_irx.size(), r.video_files.size(),
                         r.fmv_at_boot.c_str(), static_cast<unsigned long long>(r.vu.estimated_bytes),
                         static_cast<unsigned long long>(r.syscalls.distinct), r.file_name.c_str());
    }
    if (!opt.manifest.empty()) {
        // Rows of images not given this time (a machine with only some of
        // the ROMs) are kept as they were, after the ranked ones.
        std::vector<std::string> kept;
        {
            std::vector<u8> old;
            read_whole_file(opt.manifest, old);
            const std::string text(old.begin(), old.end());
            const std::string head = manifest_header();
            for (size_t at = 0, nl; at < text.size(); at = nl + 1) {
                nl = text.find('\n', at);
                if (nl == std::string::npos) nl = text.size();
                const std::string line = text.substr(at, nl - at);
                const size_t bar = line.find(" |", 2);
                if (line.rfind("| ", 0) != 0 || bar == std::string::npos || head.find(line) != std::string::npos)
                    continue;
                const std::string name = line.substr(2, bar - 2);
                if (std::none_of(reports.begin(), reports.end(), [&](const ReconReport& r) { return r.file_name == name; }))
                    kept.push_back(line + "\n");
            }
        }
        if (FILE* mf = std::fopen(opt.manifest.c_str(), "w")) {
            std::fputs("# ROM manifest\n\nGenerated by `make info`. Hashes and notes only; images never enter git.\n\n", mf);
            std::fputs(manifest_header().c_str(), mf);
            for (const auto& r : reports) std::fputs(manifest_row(r).c_str(), mf);
            for (const auto& l : kept) std::fputs(l.c_str(), mf);
            std::fclose(mf);
        } else {
            std::fprintf(stderr, "cannot write %s\n", opt.manifest.c_str());
            return 1;
        }
    }
    return failures ? 1 : 0;
}
