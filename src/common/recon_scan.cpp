#include "common/recon_scan.h"

#include <algorithm>
#include <map>
#include <utility>

#include "common/mips_decode.h"
#include "ee/hle_kernel/syscall_table.h"

namespace ps2 {

namespace {

/// Little-endian 32-bit word read, offset already known in-bounds by the
/// caller (segment_data()/section_data() are themselves clamped to the ELF
/// buffer, and every loop below only ever reads whole words within them).
u32 word_at(std::span<const u8> data, size_t word_idx) {
    const size_t off = word_idx * 4;
    return static_cast<u32>(data[off]) | (static_cast<u32>(data[off + 1]) << 8) |
           (static_cast<u32>(data[off + 2]) << 16) | (static_cast<u32>(data[off + 3]) << 24);
}

constexpr size_t kSyscallLookback = 6;

}  // namespace

SyscallHistogram scan_syscalls(const ElfFile& elf) {
    SyscallHistogram hist;

    std::vector<const ElfSegment*> segs;
    for (const auto& seg : elf.segments()) {
        if (seg.type == kPtLoad && (seg.flags & kPfX)) segs.push_back(&seg);
    }
    if (segs.empty()) {
        for (const auto& seg : elf.segments()) {
            if (seg.type == kPtLoad) segs.push_back(&seg);
        }
    }

    // (magnitude, ivariant) -> hit count.
    std::map<std::pair<u32, bool>, u64> counts;

    for (const ElfSegment* segp : segs) {
        const auto data = elf.segment_data(*segp);
        const size_t n_words = data.size() / 4;
        for (size_t i = 0; i < n_words; ++i) {
            const u32 w = word_at(data, i);
            if (!mips::is_syscall(w)) continue;

            bool found = false;
            for (size_t k = 1; k <= kSyscallLookback && k <= i; ++k) {
                const u32 prev = word_at(data, i - k);
                if (mips::is_addiu(prev, mips::kV1, mips::kZero)) {
                    const s32 val = mips::simm(prev);
                    const u32 mag = static_cast<u32>(val < 0 ? -val : val);
                    counts[{mag, val < 0}]++;
                    found = true;
                    break;
                }
                if (mips::is_ori(prev, mips::kV1, mips::kZero)) {
                    counts[{static_cast<u32>(mips::imm(prev)), false}]++;
                    found = true;
                    break;
                }
            }
            if (!found) ++hist.unknown;
        }
    }

    hist.entries.reserve(counts.size());
    for (const auto& [key, cnt] : counts) {
        SyscallHistEntry e;
        e.number = key.first;
        e.ivariant = key.second;
        e.count = cnt;
        e.name = ee_syscall_name(e.number, e.ivariant);
        hist.entries.push_back(e);
    }
    std::sort(hist.entries.begin(), hist.entries.end(), [](const SyscallHistEntry& a, const SyscallHistEntry& b) {
        if (a.count != b.count) return a.count > b.count;
        if (a.number != b.number) return a.number < b.number;
        return a.ivariant < b.ivariant;
    });

    hist.distinct = hist.entries.size();
    u64 known_total = 0;
    for (const auto& e : hist.entries) known_total += e.count;
    hist.total = known_total + hist.unknown;
    return hist;
}

StringScan scan_prefixed_strings(std::span<const u8> data, std::span<const std::string_view> prefixes) {
    StringScan out;
    std::map<std::string, u64> counts;

    auto is_printable = [](u8 b) { return b >= 0x20 && b <= 0x7E; };

    const size_t n = data.size();
    size_t i = 0;
    while (i < n) {
        if (!is_printable(data[i])) {
            ++i;
            continue;
        }
        const size_t start = i;
        while (i < n && is_printable(data[i])) ++i;
        const size_t len = i - start;
        if (len < 5 || len > 96) continue;

        const std::string_view run(reinterpret_cast<const char*>(data.data() + start), len);
        bool matched = false;
        for (const auto& p : prefixes) {
            if (run.size() >= p.size() && run.substr(0, p.size()) == p) {
                matched = true;
                break;
            }
        }
        if (matched) ++counts[std::string(run)];
    }

    out.strings.reserve(counts.size());
    for (const auto& [text, cnt] : counts) out.strings.push_back(StringHit{text, cnt});
    std::sort(out.strings.begin(), out.strings.end(), [](const StringHit& a, const StringHit& b) {
        if (a.count != b.count) return a.count > b.count;
        return a.text < b.text;
    });
    return out;
}

VuSignature scan_vu_microcode(const ElfFile& elf) {
    VuSignature out;
    constexpr u32 kLowerNop = 0x8000033Cu;
    constexpr u32 kUpperNop = 0x000002FFu;
    constexpr size_t kMinRunPairs = 16;

    for (const auto& seg : elf.segments()) {
        if (seg.type != kPtLoad) continue;
        const auto data = elf.segment_data(seg);
        const size_t n_words = data.size() / 4;

        for (size_t i = 0; i < n_words; ++i) {
            const u32 w = word_at(data, i);
            if (w == kLowerNop) ++out.lower_nop_count;
            if (w == kUpperNop) ++out.upper_nop_count;
        }

        const size_t n_pairs = n_words / 2;  // 8-byte-aligned (lower, upper) pairs from the segment start
        size_t run_len = 0;
        bool run_has_e = false;
        auto flush_run = [&]() {
            if (run_len >= kMinRunPairs && run_has_e) {
                ++out.run_count;
                out.estimated_bytes += static_cast<u64>(run_len) * 8;
            }
            run_len = 0;
            run_has_e = false;
        };
        for (size_t p = 0; p < n_pairs; ++p) {
            const u32 upper = word_at(data, p * 2 + 1);
            if (((upper >> 25) & 0x3u) == 0u) {
                ++run_len;
                if ((upper >> 30) & 0x1u) run_has_e = true;
            } else {
                flush_run();
            }
        }
        flush_run();
    }

    out.has_vu_sections = elf.find_section(".vutext") != nullptr || elf.find_section(".vudata") != nullptr;
    return out;
}

EmbeddedIrxScan scan_embedded_irx(std::span<const u8> data) {
    EmbeddedIrxScan out;
    for (u32 off : iop::find_embedded_irx(data)) {
        iop::IrxModule mod;
        std::string err;
        if (!iop::irx_parse(data.subspan(off), mod, &err)) continue;
        EmbeddedIrxHit hit;
        hit.offset = off;
        hit.name = mod.name;
        hit.version = mod.version;
        out.hits.push_back(std::move(hit));
    }
    return out;
}

MpegSignature scan_mpeg(std::span<const u8> data) {
    MpegSignature out;
    const size_t n = data.size();
    if (n >= 4 && data[0] == 0 && data[1] == 0 && data[2] == 1 && data[3] == 0xBA) out.starts_with_pack_header = true;

    if (n < 4) return out;
    for (size_t i = 0; i + 4 <= n; ++i) {
        if (data[i] != 0 || data[i + 1] != 0 || data[i + 2] != 1) continue;
        const u8 b = data[i + 3];
        if (b == 0xBA)
            ++out.pack_header_count;
        else if (b == 0xB3)
            ++out.sequence_header_count;
        else if (b == 0xBD || b == 0xBF)
            ++out.private_stream_count;
    }
    return out;
}

}  // namespace ps2
