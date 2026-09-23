#include "common/recon_report.h"

#include <algorithm>
#include <cctype>
#include <cstdio>

namespace ps2 {

namespace {

bool icontains(std::string_view hay, std::string_view needle) {
    if (needle.empty()) return true;
    if (needle.size() > hay.size()) return false;
    auto lower = [](char c) { return static_cast<char>(std::tolower(static_cast<unsigned char>(c))); };
    for (size_t i = 0; i + needle.size() <= hay.size(); ++i) {
        bool match = true;
        for (size_t j = 0; j < needle.size(); ++j) {
            if (lower(hay[i + j]) != lower(needle[j])) {
                match = false;
                break;
            }
        }
        if (match) return true;
    }
    return false;
}

std::string_view basename_of(std::string_view path) {
    const size_t pos = path.find_last_of("/\\");
    return pos == std::string_view::npos ? path : path.substr(pos + 1);
}

void json_string(FILE* out, std::string_view s) {
    std::fputc('"', out);
    for (char c : s) {
        const unsigned char uc = static_cast<unsigned char>(c);
        switch (c) {
            case '"':
                std::fputs("\\\"", out);
                break;
            case '\\':
                std::fputs("\\\\", out);
                break;
            case '\n':
                std::fputs("\\n", out);
                break;
            case '\r':
                std::fputs("\\r", out);
                break;
            case '\t':
                std::fputs("\\t", out);
                break;
            default:
                if (uc < 0x20) {
                    std::fprintf(out, "\\u%04x", uc);
                } else {
                    std::fputc(c, out);
                }
        }
    }
    std::fputc('"', out);
}

}  // namespace

int compute_score(ReconReport& r) {
    int score = 100;

    const bool pal = icontains(r.vmode, "pal") || icontains(r.region, "pal");
    if (pal) score -= 30;

    if (r.disc_irx.size() > 3) {
        const int over = static_cast<int>(r.disc_irx.size() - 3);
        score -= std::min(over * 3, 30);
    }

    if (r.video_files.empty()) {
        r.fmv_at_boot = "none";
    } else {
        bool referenced = false;
        for (const auto& vf : r.video_files) {
            const std::string_view base = basename_of(vf);
            for (const auto& hit : r.strings.strings) {
                if (icontains(hit.text, base)) {
                    referenced = true;
                    break;
                }
            }
            if (referenced) break;
        }
        r.fmv_at_boot = referenced ? "likely" : "possible";
    }
    if (r.fmv_at_boot == "likely")
        score -= 25;
    else if (r.fmv_at_boot == "possible")
        score -= 10;

    if (r.vu.estimated_bytes > 65536)
        score -= 20;
    else if (r.vu.estimated_bytes > 16384)
        score -= 10;

    if (r.elf_size > 4u * 1024u * 1024u) score -= 10;

    if (r.raw_size > 4400000000ull) score -= 10;

    if (r.syscalls.distinct > 30) score -= static_cast<int>(r.syscalls.distinct - 30);

    r.score = score;
    return score;
}

void write_text(const ReconReport& r, FILE* out) {
    std::fprintf(out, "=== %s ===\n", r.file_name.c_str());
    std::fprintf(out, "format: %s   media: %s   size: %llu bytes\n", r.format.c_str(), r.media.c_str(),
                 static_cast<unsigned long long>(r.raw_size));
    if (!r.sha256_hex.empty()) std::fprintf(out, "sha256: %s\n", r.sha256_hex.c_str());

    std::fprintf(out, "\n-- SYSTEM.CNF --\n");
    std::fprintf(out, "BOOT2=%s\n", r.boot2.c_str());
    std::fprintf(out, "VER=%s\n", r.ver.c_str());
    std::fprintf(out, "VMODE=%s\n", r.vmode.c_str());
    std::fprintf(out, "boot id: %s   boot path: %s   region: %s\n", r.boot_id.c_str(), r.boot_path.c_str(),
                 r.region.c_str());
    if (!r.volume_id.empty()) std::fprintf(out, "volume id: %s\n", r.volume_id.c_str());

    std::fprintf(out, "\n-- Disc contents --\n");
    std::fprintf(out, "IRX modules (%zu):\n", r.disc_irx.size());
    for (const auto& s : r.disc_irx) std::fprintf(out, "  %s\n", s.c_str());
    std::fprintf(out, "IOPRP images (%zu):\n", r.disc_ioprp.size());
    for (const auto& s : r.disc_ioprp) std::fprintf(out, "  %s\n", s.c_str());
    for (const auto& s : r.ioprp_modules) std::fprintf(out, "    module: %s\n", s.c_str());
    std::fprintf(out, "embedded IRX (%zu):\n", r.embedded_irx.size());
    for (const auto& s : r.embedded_irx) std::fprintf(out, "  %s\n", s.c_str());
    std::fprintf(out, "video files (%zu):\n", r.video_files.size());
    for (const auto& s : r.video_files) std::fprintf(out, "  %s\n", s.c_str());
    for (const auto& s : r.chd_tracks) std::fprintf(out, "  chd track: %s\n", s.c_str());

    std::fprintf(out, "\n-- rom0:/cdrom0:/... strings in boot ELF (%zu distinct) --\n", r.strings.strings.size());
    for (const auto& hit : r.strings.strings)
        std::fprintf(out, "  %5llu  %s\n", static_cast<unsigned long long>(hit.count), hit.text.c_str());

    std::fprintf(out, "\n-- syscall histogram (%llu distinct, %llu total, %llu unknown) --\n",
                 static_cast<unsigned long long>(r.syscalls.distinct),
                 static_cast<unsigned long long>(r.syscalls.total), static_cast<unsigned long long>(r.syscalls.unknown));
    for (const auto& e : r.syscalls.entries) {
        std::fprintf(out, "  %5llu  0x%02x%s  %s\n", static_cast<unsigned long long>(e.count), e.number,
                     e.ivariant ? " (i)" : "", e.name ? e.name : "???");
    }

    std::fprintf(out, "\n-- boot ELF --\n");
    std::fprintf(out, "size: %u   entry: 0x%08x   segments: %u\n", r.elf_size, r.elf_entry, r.elf_segments);
    std::fprintf(out, "sections:");
    for (const auto& s : r.elf_section_names) std::fprintf(out, " %s", s.c_str());
    std::fprintf(out, "\n");

    std::fprintf(out, "\n-- VU microcode signature --\n");
    std::fprintf(out,
                 "lower NOPs: %llu   upper NOPs: %llu   runs: %llu   estimated bytes: %llu   "
                 ".vutext/.vudata: %s\n",
                 static_cast<unsigned long long>(r.vu.lower_nop_count),
                 static_cast<unsigned long long>(r.vu.upper_nop_count), static_cast<unsigned long long>(r.vu.run_count),
                 static_cast<unsigned long long>(r.vu.estimated_bytes), r.vu.has_vu_sections ? "yes" : "no");

    std::fprintf(out, "\n-- MPEG/PSS signature --\n");
    std::fprintf(out,
                 "pack headers: %llu   sequence headers: %llu   private streams: %llu   starts with "
                 "pack header: %s\n",
                 static_cast<unsigned long long>(r.mpeg.pack_header_count),
                 static_cast<unsigned long long>(r.mpeg.sequence_header_count),
                 static_cast<unsigned long long>(r.mpeg.private_stream_count),
                 r.mpeg.starts_with_pack_header ? "yes" : "no");
    std::fprintf(out, "fmv at boot: %s\n", r.fmv_at_boot.c_str());

    if (!r.notes.empty()) {
        std::fprintf(out, "\n-- notes --\n");
        for (const auto& n : r.notes) std::fprintf(out, "  %s\n", n.c_str());
    }

    std::fprintf(out, "\nscore: %d\n", r.score);
}

void write_json(const ReconReport& r, FILE* out) {
    std::fputc('{', out);
    auto key = [&](const char* k) {
        json_string(out, k);
        std::fputc(':', out);
    };
    auto json_str_array = [&](const char* k, const std::vector<std::string>& v) {
        key(k);
        std::fputc('[', out);
        for (size_t i = 0; i < v.size(); ++i) {
            if (i) std::fputc(',', out);
            json_string(out, v[i]);
        }
        std::fputs("],", out);
    };

    key("file_name");
    json_string(out, r.file_name);
    std::fputc(',', out);
    key("format");
    json_string(out, r.format);
    std::fputc(',', out);
    key("sha256_hex");
    json_string(out, r.sha256_hex);
    std::fputc(',', out);
    key("raw_size");
    std::fprintf(out, "%llu,", static_cast<unsigned long long>(r.raw_size));
    key("media");
    json_string(out, r.media);
    std::fputc(',', out);
    key("boot2");
    json_string(out, r.boot2);
    std::fputc(',', out);
    key("ver");
    json_string(out, r.ver);
    std::fputc(',', out);
    key("vmode");
    json_string(out, r.vmode);
    std::fputc(',', out);
    key("boot_id");
    json_string(out, r.boot_id);
    std::fputc(',', out);
    key("boot_path");
    json_string(out, r.boot_path);
    std::fputc(',', out);
    key("region");
    json_string(out, r.region);
    std::fputc(',', out);
    key("volume_id");
    json_string(out, r.volume_id);
    std::fputc(',', out);
    key("elf_size");
    std::fprintf(out, "%u,", r.elf_size);
    key("elf_entry");
    std::fprintf(out, "%u,", r.elf_entry);
    key("elf_segments");
    std::fprintf(out, "%u,", r.elf_segments);

    key("elf_section_names");
    std::fputc('[', out);
    for (size_t i = 0; i < r.elf_section_names.size(); ++i) {
        if (i) std::fputc(',', out);
        json_string(out, r.elf_section_names[i]);
    }
    std::fputs("],", out);

    key("syscalls");
    std::fputc('{', out);
    key("distinct");
    std::fprintf(out, "%llu,", static_cast<unsigned long long>(r.syscalls.distinct));
    key("total");
    std::fprintf(out, "%llu,", static_cast<unsigned long long>(r.syscalls.total));
    key("unknown");
    std::fprintf(out, "%llu,", static_cast<unsigned long long>(r.syscalls.unknown));
    key("entries");
    std::fputc('[', out);
    for (size_t i = 0; i < r.syscalls.entries.size(); ++i) {
        if (i) std::fputc(',', out);
        const auto& e = r.syscalls.entries[i];
        std::fputc('{', out);
        key("number");
        std::fprintf(out, "%u,", e.number);
        key("ivariant");
        std::fputs(e.ivariant ? "true," : "false,", out);
        key("count");
        std::fprintf(out, "%llu,", static_cast<unsigned long long>(e.count));
        key("name");
        if (e.name)
            json_string(out, e.name);
        else
            std::fputs("null", out);
        std::fputc('}', out);
    }
    std::fputs("]},", out);

    key("strings");
    std::fputc('[', out);
    for (size_t i = 0; i < r.strings.strings.size(); ++i) {
        if (i) std::fputc(',', out);
        std::fputc('{', out);
        key("text");
        json_string(out, r.strings.strings[i].text);
        std::fputc(',', out);
        key("count");
        std::fprintf(out, "%llu", static_cast<unsigned long long>(r.strings.strings[i].count));
        std::fputc('}', out);
    }
    std::fputs("],", out);

    json_str_array("disc_irx", r.disc_irx);
    json_str_array("disc_ioprp", r.disc_ioprp);
    json_str_array("ioprp_modules", r.ioprp_modules);
    json_str_array("embedded_irx", r.embedded_irx);
    json_str_array("video_files", r.video_files);
    json_str_array("notes", r.notes);
    json_str_array("chd_tracks", r.chd_tracks);

    key("mpeg");
    std::fputc('{', out);
    key("pack_header_count");
    std::fprintf(out, "%llu,", static_cast<unsigned long long>(r.mpeg.pack_header_count));
    key("sequence_header_count");
    std::fprintf(out, "%llu,", static_cast<unsigned long long>(r.mpeg.sequence_header_count));
    key("private_stream_count");
    std::fprintf(out, "%llu,", static_cast<unsigned long long>(r.mpeg.private_stream_count));
    key("starts_with_pack_header");
    std::fputs(r.mpeg.starts_with_pack_header ? "true" : "false", out);
    std::fputc('}', out);
    std::fputc(',', out);

    key("vu");
    std::fputc('{', out);
    key("lower_nop_count");
    std::fprintf(out, "%llu,", static_cast<unsigned long long>(r.vu.lower_nop_count));
    key("upper_nop_count");
    std::fprintf(out, "%llu,", static_cast<unsigned long long>(r.vu.upper_nop_count));
    key("run_count");
    std::fprintf(out, "%llu,", static_cast<unsigned long long>(r.vu.run_count));
    key("estimated_bytes");
    std::fprintf(out, "%llu,", static_cast<unsigned long long>(r.vu.estimated_bytes));
    key("has_vu_sections");
    std::fputs(r.vu.has_vu_sections ? "true" : "false", out);
    std::fputc('}', out);
    std::fputc(',', out);

    key("score");
    std::fprintf(out, "%d,", r.score);
    key("fmv_at_boot");
    json_string(out, r.fmv_at_boot);

    std::fputc('}', out);
}

std::string manifest_header() {
    return "| name | boot id | format | media | size MB | IRX count | video count | score | sha256 |\n"
           "|---|---|---|---|---|---|---|---|---|\n";
}

std::string manifest_row(const ReconReport& r) {
    char size_buf[64];
    const double size_mb = static_cast<double>(r.raw_size) / (1024.0 * 1024.0);
    std::snprintf(size_buf, sizeof(size_buf), "%.1f", size_mb);

    std::string row = "| ";
    row += r.file_name;
    row += " | ";
    row += r.boot_id;
    row += " | ";
    row += r.format;
    row += " | ";
    row += r.media;
    row += " | ";
    row += size_buf;
    row += " | ";
    row += std::to_string(r.disc_irx.size());
    row += " | ";
    row += std::to_string(r.video_files.size());
    row += " | ";
    row += std::to_string(r.score);
    row += " | ";
    row += r.sha256_hex;
    row += " |\n";
    return row;
}

}  // namespace ps2
