// `ps2emu mc <create|ls|check|get|rm|cp> ...`: memory card image tools (M8,
// M11), and the frontends' card-file helper (card_file.h).
//
//   ps2emu mc create <file> [--force]   write a freshly formatted 8 MB card
//   ps2emu mc ls <file>                 list every directory and file
//   ps2emu mc check <file>              superblock + ECC of every programmed page
//   ps2emu mc get <file> <path> <out>   copy one file off the card
//   ps2emu mc rm <file> <save>          delete a save folder (iop/memcard_write.h)
//   ps2emu mc cp <from> <to> <save>     copy a save folder to another card
//
// The image is the raw card: 16,384 pages x (512 + 16) bytes = 8,650,752
// bytes, page p at p * 528 (iop/memcard.h) - the layout mymc and other card
// tools read. `create` uses the fixed timestamp mc::kFormatTime, so two
// created cards are byte-identical.
#include <cinttypes>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <string>
#include <vector>

#include "card_file.h"
#include "cli_util.h"
#include "commands.h"
#include "iop/memcard.h"
#include "iop/memcard_write.h"
#include "machine/machine.h"

using namespace ps2;
namespace mc = ps2::iop::mc;

namespace ps2::cli {

CardFile::~CardFile() {
    if (f_) std::fclose(f_);
}

bool CardFile::open(const std::string& path, std::vector<u8>& image, bool& created, std::string* err) {
    path_ = path;
    created = false;
    std::error_code ec;
    if (!std::filesystem::exists(path, ec)) {
        const std::vector<u8> fresh = mc::format_image();
        if (!write_whole_file(path, fresh.data(), fresh.size())) {
            if (err) *err = "cannot create memory card file " + path;
            return false;
        }
        created = true;
    }
    if (!read_whole_file(path, image)) {
        if (err) *err = "cannot read memory card file " + path;
        return false;
    }
    if (image.size() != mc::kImageBytes) {
        if (err)
            *err = path + ": not a raw 8 MB + ECC memory card image (" + std::to_string(image.size()) +
                   " bytes, want 8650752; `ps2emu mc create` makes one)";
        return false;
    }
    f_ = std::fopen(path.c_str(), "r+b");
    if (!f_) {
        if (err) *err = "cannot open memory card file for writing: " + path;
        return false;
    }
    return true;
}

void CardFile::store(u32 offset, std::span<const u8> bytes) {
    if (!f_ || failed_) return;
    const bool ok = std::fseek(f_, static_cast<long>(offset), SEEK_SET) == 0 &&
                    std::fwrite(bytes.data(), 1, bytes.size(), f_) == bytes.size() && std::fflush(f_) == 0;
    if (!ok) {
        failed_ = true;
        std::fprintf(stderr, "ps2emu: writing memory card %s failed; later changes stay in memory only\n",
                     path_.c_str());
    }
}

bool attach_card(Machine& m, unsigned slot, const std::string& path, std::unique_ptr<CardFile>& holder, bool quiet,
                 std::string* err) {
    holder = std::make_unique<CardFile>();
    std::vector<u8> image;
    bool created = false;
    if (!holder->open(path, image, created, err)) return false;
    if (created && !quiet)
        std::fprintf(stderr, "ps2emu: created formatted memory card %s (slot %u)\n", path.c_str(), slot + 1);
    return m.insert_card(slot, std::move(image), holder.get(), err);
}

bool same_card_file(const std::string& a, const std::string& b) {
    if (a.empty() || b.empty()) return false;
    std::error_code ea, eb;
    if (std::filesystem::equivalent(a, b, ea)) return true;
    const std::filesystem::path ca = std::filesystem::weakly_canonical(a, ea);
    const std::filesystem::path cb = std::filesystem::weakly_canonical(b, eb);
    return !ea && !eb && ca == cb;
}

bool attach_cards(Machine& m, const std::string (&paths)[2], std::unique_ptr<CardFile> (&holders)[2], bool quiet,
                  std::string* err) {
    if (same_card_file(paths[0], paths[1])) {
        *err = "cards 1 and 2 are the same file (" + paths[1] + ")";
        return false;
    }
    for (unsigned slot = 0; slot < 2; ++slot)
        if (!paths[slot].empty() && !attach_card(m, slot, paths[slot], holders[slot], quiet, err)) return false;
    return true;
}

}  // namespace ps2::cli

namespace {

int usage() {
    std::fputs(
        "usage: ps2emu mc create <file> [--force]\n"
        "       ps2emu mc ls <file>\n"
        "       ps2emu mc check <file>\n"
        "       ps2emu mc get <file> <path> <out>\n"
        "       ps2emu mc rm <file> <save>\n"
        "       ps2emu mc cp <from> <to> <save>\n",
        stderr);
    return 2;
}

bool load(const std::string& path, std::vector<u8>& img) {
    if (!cli::read_whole_file(path, img)) {
        std::fprintf(stderr, "ps2emu mc: cannot read %s\n", path.c_str());
        return false;
    }
    if (img.size() != mc::kImageBytes) {
        std::fprintf(stderr, "ps2emu mc: %s is %zu bytes, not a raw 8 MB + ECC card (8650752)\n", path.c_str(),
                     img.size());
        return false;
    }
    return true;
}

void print_time(const mc::DateTime& t) {
    std::printf("%04u-%02u-%02u %02u:%02u:%02u", t.year, t.month, t.day, t.hour, t.min, t.sec);
}

void list_dir(const mc::CardFs& fs, u32 cluster, u32 count, const std::string& prefix, unsigned depth) {
    const std::vector<mc::DirEntry> ents = fs.list(cluster, count);
    for (size_t i = 0; i < ents.size(); ++i) {
        const mc::DirEntry& e = ents[i];
        if (!(e.mode & mc::mode::kExists) || e.name == "." || e.name == "..") continue;
        const bool dir = (e.mode & mc::mode::kDir) != 0;
        std::printf("%04x %8u ", e.mode, e.length);
        print_time(e.modified);
        std::printf(" %s%s%s\n", prefix.c_str(), e.name.c_str(), dir ? "/" : "");
        if (dir && depth < 8) list_dir(fs, e.cluster, e.length, prefix + e.name + "/", depth + 1);
    }
}

int cmd_create(int argc, char** argv) {
    std::string path;
    bool force = false;
    for (int i = 0; i < argc; ++i) {
        if (!std::strcmp(argv[i], "--force"))
            force = true;
        else if (path.empty())
            path = argv[i];
        else
            return usage();
    }
    if (path.empty()) return usage();
    std::error_code ec;
    if (!force && std::filesystem::exists(path, ec)) {
        std::fprintf(stderr, "ps2emu mc: %s exists (use --force to overwrite)\n", path.c_str());
        return 7;
    }
    const std::vector<u8> img = mc::format_image();
    if (!cli::write_atomic(path, img.data(), img.size())) {
        std::fprintf(stderr, "ps2emu mc: cannot write %s\n", path.c_str());
        return 7;
    }
    std::printf("%s: formatted 8 MB memory card (%u pages x %u bytes)\n", path.c_str(), mc::kPages, mc::kPageRaw);
    return 0;
}

int cmd_ls(int argc, char** argv) {
    if (argc != 1) return usage();
    std::vector<u8> img;
    if (!load(argv[0], img)) return 7;
    mc::CardFs fs(img);
    if (!fs.ok()) {
        std::printf("%s: unformatted (no PS2 superblock)\n", argv[0]);
        return 1;
    }
    std::printf("%s: %s %s, %u clusters, alloc_start %u, root:\n", argv[0], fs.super().magic.c_str(),
                fs.super().version.c_str(), fs.super().clusters_total, fs.super().alloc_start);
    list_dir(fs, fs.super().rootdir_cluster, 0, "/", 0);
    return 0;
}

int cmd_check(int argc, char** argv) {
    if (argc != 1) return usage();
    std::vector<u8> img;
    if (!load(argv[0], img)) return 7;
    const mc::CheckResult r = mc::check_image(img);
    for (u32 p : r.bad_pages) std::printf("page %u: uncorrectable ECC error\n", p);
    std::printf("%s: superblock %s, %u programmed pages, %u correctable and %u uncorrectable ECC errors, %u KB free\n",
                argv[0], r.superblock ? "ok" : "MISSING", r.programmed, r.corrected, r.uncorrectable,
                mc::free_clusters(mc::CardFs(img)));
    return r.superblock && r.uncorrectable == 0 ? 0 : 1;
}

int cmd_rm(int argc, char** argv) {
    if (argc != 2) return usage();
    std::vector<u8> img;
    if (!load(argv[0], img)) return 7;
    mc::CardWriter w(img);
    std::string err;
    if (!w.delete_save(argv[1], &err)) {
        std::fprintf(stderr, "ps2emu mc: %s\n", err.c_str());
        return 1;
    }
    if (!cli::write_atomic(argv[0], img.data(), img.size())) return 7;
    std::printf("%s: deleted %s\n", argv[0], argv[1]);
    return 0;
}

int cmd_cp(int argc, char** argv) {
    if (argc != 3) return usage();
    if (cli::same_card_file(argv[0], argv[1])) {
        std::fprintf(stderr, "ps2emu mc: %s and %s are the same file\n", argv[0], argv[1]);
        return 1;
    }
    std::vector<u8> from, to;
    if (!load(argv[0], from) || !load(argv[1], to)) return 7;
    mc::CardWriter w(to);
    std::string err;
    if (!w.copy_save(from, argv[2], &err)) {
        std::fprintf(stderr, "ps2emu mc: %s\n", err.c_str());
        return 1;
    }
    if (!cli::write_atomic(argv[1], to.data(), to.size())) return 7;
    std::printf("%s: copied %s from %s\n", argv[1], argv[2], argv[0]);
    return 0;
}

int cmd_get(int argc, char** argv) {
    if (argc != 3) return usage();
    std::vector<u8> img;
    if (!load(argv[0], img)) return 7;
    mc::CardFs fs(img);
    mc::DirEntry e;
    if (!fs.ok() || !fs.find(argv[1], e) || !(e.mode & mc::mode::kFile)) {
        std::fprintf(stderr, "ps2emu mc: %s: no such file on the card\n", argv[1]);
        return 1;
    }
    const std::vector<u8> data = fs.read_file(e);
    if (!cli::write_whole_file(argv[2], data.data(), data.size())) {
        std::fprintf(stderr, "ps2emu mc: cannot write %s\n", argv[2]);
        return 7;
    }
    std::printf("%s: %zu bytes\n", argv[1], data.size());
    return 0;
}

}  // namespace

int cmd_mc(int argc, char** argv) {
    if (argc < 1) return usage();
    const std::string sub = argv[0];
    if (sub == "create") return cmd_create(argc - 1, argv + 1);
    if (sub == "ls") return cmd_ls(argc - 1, argv + 1);
    if (sub == "check") return cmd_check(argc - 1, argv + 1);
    if (sub == "get") return cmd_get(argc - 1, argv + 1);
    if (sub == "rm") return cmd_rm(argc - 1, argv + 1);
    if (sub == "cp") return cmd_cp(argc - 1, argv + 1);
    return usage();
}
