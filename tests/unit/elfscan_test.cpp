#define DOCTEST_CONFIG_NO_EXCEPTIONS_BUT_WITH_ALL_ASSERTS
#include <doctest.h>

#include <string>
#include <vector>

#include "common/elf.h"
#include "common/mips_decode.h"
#include "common/recon_scan.h"
#include "support/elf_builder.h"

using namespace ps2;
using ps2::test::build_elf32;
using ps2::test::build_iopmod;
using ps2::test::build_irx;
using ps2::test::ElfBuilderSegment;
using ps2::test::words_to_bytes;

namespace {

const SyscallHistEntry* find_entry(const SyscallHistogram& h, u32 number, bool ivariant) {
    for (const auto& e : h.entries) {
        if (e.number == number && e.ivariant == ivariant) return &e;
    }
    return nullptr;
}

const StringHit* find_hit(const StringScan& s, std::string_view text) {
    for (const auto& h : s.strings) {
        if (h.text == text) return &h;
    }
    return nullptr;
}

}  // namespace

TEST_CASE("scan_syscalls decodes addiu/ori $v1 idioms and flags interrupt-context negatives") {
    using namespace ps2::mips;

    std::vector<u32> words = {
        enc_addiu(kV1, kZero, 0x3C),  // -> syscall 0x3C (SetupThread)
        enc_syscall(),
        enc_addiu(kV1, kZero, -0x34),  // -> syscall -0x34: interrupt-context _iWakeupThread
        enc_nop(),
        enc_syscall(),
        enc_ori(kV1, kZero, 0x64),  // -> syscall 0x64 (FlushCache), via ori not addiu
        enc_syscall(),
        // Six NOPs immediately before this syscall: no addiu/ori $v1 in the
        // 6-instruction lookback window, so this one must land as "unknown".
        enc_nop(), enc_nop(), enc_nop(), enc_nop(), enc_nop(), enc_nop(),
        enc_syscall(),
    };

    ElfBuilderSegment seg;
    seg.vaddr = 0x00100000u;
    seg.flags = kPfR | kPfX;
    seg.bytes = words_to_bytes(words);
    seg.memsz = static_cast<u32>(seg.bytes.size());
    seg.section_name = ".text";

    const auto file = build_elf32(0x00100000u, {seg});
    ElfFile elf;
    std::string err;
    REQUIRE(elf.parse(file, &err));

    const SyscallHistogram hist = scan_syscalls(elf);

    CHECK(hist.distinct == 3);
    CHECK(hist.unknown == 1);
    CHECK(hist.total == 4);
    REQUIRE(hist.entries.size() == 3);

    // All three counts tie at 1, so entries must be number-ascending.
    CHECK(hist.entries[0].number == 0x34);
    CHECK(hist.entries[0].ivariant == true);
    CHECK(hist.entries[1].number == 0x3C);
    CHECK(hist.entries[1].ivariant == false);
    CHECK(hist.entries[2].number == 0x64);
    CHECK(hist.entries[2].ivariant == false);

    const SyscallHistEntry* wakeup = find_entry(hist, 0x34, true);
    REQUIRE(wakeup != nullptr);
    REQUIRE(wakeup->name != nullptr);
    // ps2sdk's own macro name (ee/kernel/include/syscallnr.h:
    // __NR__iWakeupThread, i.e. a leading underscore is part of the name) --
    // see syscall_table.cpp's discrepancy notes vs the original spec's plain
    // "iWakeupThread".
    CHECK(std::string_view(wakeup->name) == "_iWakeupThread");

    const SyscallHistEntry* setup = find_entry(hist, 0x3C, false);
    REQUIRE(setup != nullptr);
    REQUIRE(setup->name != nullptr);
    CHECK(std::string_view(setup->name) == "SetupThread");

    const SyscallHistEntry* flush = find_entry(hist, 0x64, false);
    REQUIRE(flush != nullptr);
    REQUIRE(flush->name != nullptr);
    CHECK(std::string_view(flush->name) == "FlushCache");
}

TEST_CASE("scan_syscalls falls back to all PT_LOAD segments when none is marked PF_X") {
    using namespace ps2::mips;
    std::vector<u32> words = {enc_addiu(kV1, kZero, 0x02), enc_syscall()};  // SetGsCrt

    ElfBuilderSegment seg;
    seg.vaddr = 0x00100000u;
    seg.flags = kPfR | kPfW;  // deliberately not PF_X
    seg.bytes = words_to_bytes(words);
    seg.memsz = static_cast<u32>(seg.bytes.size());
    seg.section_name = ".data";

    const auto file = build_elf32(0x00100000u, {seg});
    ElfFile elf;
    std::string err;
    REQUIRE(elf.parse(file, &err));

    const SyscallHistogram hist = scan_syscalls(elf);
    REQUIRE(hist.entries.size() == 1);
    CHECK(hist.entries[0].number == 0x02);
    CHECK(std::string_view(hist.entries[0].name) == "SetGsCrt");
}

TEST_CASE("scan_prefixed_strings finds device paths, rejects too-short and too-long runs") {
    std::vector<u8> buf;
    auto append = [&](std::string_view s) {
        for (char c : s) buf.push_back(static_cast<u8>(c));
    };

    buf.push_back(0);
    append("rom0:SIO2MAN");
    buf.push_back(0);
    append("cdrom0:\\SLUS_123.45;1");
    buf.push_back(0);
    append("XXXX");  // 4 printable chars: below the 5-char minimum
    buf.push_back(0);
    const std::string too_long = "rom0:" + std::string(100, 'A');  // 105 chars: above the 96-char maximum
    append(too_long);
    buf.push_back(0);
    append("not_a_prefix_at_all");  // long enough, but matches no prefix
    buf.push_back(0);

    const StringScan scan = scan_prefixed_strings(buf);

    const StringHit* rom0 = find_hit(scan, "rom0:SIO2MAN");
    REQUIRE(rom0 != nullptr);
    CHECK(rom0->count == 1);

    const StringHit* cdrom0 = find_hit(scan, "cdrom0:\\SLUS_123.45;1");
    REQUIRE(cdrom0 != nullptr);
    CHECK(cdrom0->count == 1);

    CHECK(find_hit(scan, "XXXX") == nullptr);
    CHECK(find_hit(scan, too_long) == nullptr);
    CHECK(find_hit(scan, "not_a_prefix_at_all") == nullptr);
}

TEST_CASE("scan_vu_microcode counts NOP words and a run terminated by an E-bit pair") {
    std::vector<u32> words;
    for (int i = 0; i < 20; ++i) {
        words.push_back(0x8000033Cu);  // VU lower NOP
        words.push_back(0x000002FFu);  // VU upper NOP
    }
    words.push_back(0x8000033Cu);          // 21st pair's lower word (still a NOP encoding)
    words.push_back(0x000002FFu | (1u << 30));  // ...upper word with the E (end-of-program) bit set

    ElfBuilderSegment seg;
    seg.vaddr = 0x00110000u;
    seg.flags = kPfR | kPfW;  // VU microcode is uploaded data, not necessarily PF_X
    seg.bytes = words_to_bytes(words);
    seg.memsz = static_cast<u32>(seg.bytes.size());
    seg.section_name = ".vutext";

    const auto file = build_elf32(0, {seg});
    ElfFile elf;
    std::string err;
    REQUIRE(elf.parse(file, &err));

    const VuSignature vu = scan_vu_microcode(elf);
    CHECK(vu.lower_nop_count == 21);
    CHECK(vu.upper_nop_count == 20);  // the 21st upper word differs (E bit set)
    CHECK(vu.run_count == 1);
    CHECK(vu.estimated_bytes == 21 * 8);
    CHECK(vu.has_vu_sections == true);
}

TEST_CASE("scan_vu_microcode reports no VU sections and no runs on plain data") {
    ElfBuilderSegment seg;
    seg.vaddr = 0x00100000u;
    seg.flags = kPfR | kPfW;
    seg.bytes = {0, 0, 0, 0};
    seg.memsz = 4;
    seg.section_name = ".data0";

    const auto file = build_elf32(0, {seg});
    ElfFile elf;
    std::string err;
    REQUIRE(elf.parse(file, &err));

    const VuSignature vu = scan_vu_microcode(elf);
    CHECK(vu.has_vu_sections == false);
    CHECK(vu.run_count == 0);
    CHECK(vu.estimated_bytes == 0);
}

TEST_CASE("scan_mpeg finds pack/sequence/private-stream start codes") {
    std::vector<u8> buf;
    auto start_code = [&](u8 id) {
        buf.push_back(0);
        buf.push_back(0);
        buf.push_back(1);
        buf.push_back(id);
    };

    start_code(0xBA);  // pack header, at the very start of the buffer
    buf.insert(buf.end(), 5, 0x55);
    start_code(0xB3);  // sequence header
    buf.insert(buf.end(), 5, 0x55);
    start_code(0xBD);  // private stream 1
    start_code(0xBF);  // private stream 2

    const MpegSignature mpeg = scan_mpeg(buf);
    CHECK(mpeg.starts_with_pack_header == true);
    CHECK(mpeg.pack_header_count == 1);
    CHECK(mpeg.sequence_header_count == 1);
    CHECK(mpeg.private_stream_count == 2);
}

TEST_CASE("scan_mpeg starts_with_pack_header is false when the stream opens with something else") {
    const std::vector<u8> buf = {0x55, 0x55, 0x00, 0x00, 0x01, 0xB3};
    const MpegSignature mpeg = scan_mpeg(buf);
    CHECK(mpeg.starts_with_pack_header == false);
    CHECK(mpeg.sequence_header_count == 1);
    CHECK(mpeg.pack_header_count == 0);
}

TEST_CASE("scan_embedded_irx finds every IRX packed into a synthetic blob (Disgaea MODIRX.PAK shape)") {
    auto make_irx = [](std::string_view name, u16 version) {
        auto iopmod = build_iopmod(0xFFFFFFFFu, 0, 0, 4, 0, 0, version, name);
        return build_irx(0, iopmod, {0, 0, 0, 0}, 4);
    };
    const auto irx_a = make_irx("sio2man", 0x0102);
    const auto irx_b = make_irx("mcman", 0x0203);
    auto align_up = [](size_t n, size_t a) { return (n + a - 1) / a * a; };

    // Emulate a PAK: entry 0 is non-ELF filler, then the two modules at
    // 0x40-aligned offsets (matching real PAK/IOPRP conventions, and -- more
    // importantly for find_embedded_irx()'s 4-byte-stride scan -- always a
    // multiple of 4).
    std::vector<u8> blob(0x40, 0xAB);  // entry 0: not an ELF at all
    const size_t off_a = blob.size();
    blob.insert(blob.end(), irx_a.begin(), irx_a.end());
    blob.resize(align_up(blob.size(), 0x40), 0);
    const size_t off_b = blob.size();
    blob.insert(blob.end(), irx_b.begin(), irx_b.end());
    blob.resize(align_up(blob.size(), 0x40), 0);  // trailing padding

    const EmbeddedIrxScan scan = scan_embedded_irx(blob);
    REQUIRE(scan.hits.size() == 2);
    CHECK(scan.hits[0].offset == static_cast<u32>(off_a));
    CHECK(scan.hits[0].name == "sio2man");
    CHECK(scan.hits[0].version == 0x0102u);
    CHECK(scan.hits[1].offset == static_cast<u32>(off_b));
    CHECK(scan.hits[1].name == "mcman");
    CHECK(scan.hits[1].version == 0x0203u);
}

TEST_CASE("scan_embedded_irx finds nothing in a blob with no embedded IRX") {
    const std::vector<u8> blob(256, 0x00);
    CHECK(scan_embedded_irx(blob).hits.empty());
}
