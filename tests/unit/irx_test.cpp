// IRX loader tests (M3 lane L): parsing, relocation and linking of IOP IRX
// modules (src/iop/irx.cpp), independent of the R3000A core / IOP HLE kernel
// (tests/unit/iop_irx_test.cpp exercises those, in process, as "IOP irx:").
// Every case here is named "IRX: ...".
#define DOCTEST_CONFIG_NO_EXCEPTIONS_BUT_WITH_ALL_ASSERTS
#include <doctest.h>

#include <map>
#include <string>
#include <vector>

#include "common/elf.h"
#include "disc/block_device.h"
#include "disc/iso9660.h"
#include "disc/romdir.h"
#include "iop/hle/iop_hle_exports.h"
#include "iop/irx.h"
#include "support/elf_builder.h"
#include "support/mips_bin.h"

using namespace ps2;
using ps2::iop::IrxModule;
using ps2::test::build_custom_elf32;
using ps2::test::build_export_table;
using ps2::test::build_import_table;
using ps2::test::build_iopmod;
using ps2::test::build_irx;
using ps2::test::ElfBuilderSection;
using ps2::test::put_rel;
using ps2::test::put_sym;
using ps2::test::words_to_bytes;

namespace {

u16 rd16(std::span<const u8> d, size_t off) {
    return static_cast<u16>(static_cast<u16>(d[off]) | (static_cast<u16>(d[off + 1]) << 8));
}

u32 rd32(std::span<const u8> d, size_t off) {
    return static_cast<u32>(d[off]) | (static_cast<u32>(d[off + 1]) << 8) | (static_cast<u32>(d[off + 2]) << 16) |
           (static_cast<u32>(d[off + 3]) << 24);
}

struct LinkCheck {
    unsigned unresolved = 0;
    unsigned total = 0;
};

/// Every import stub of `mod` resolved against the frozen HLE ordinal tables
/// only: the library must exist, its major version must match, and the
/// stub's ordinal must be within the table's export count.
LinkCheck check_imports_against_hle(const IrxModule& mod) {
    LinkCheck lc;
    for (const auto& imp : mod.imports) {
        lc.total += static_cast<unsigned>(imp.stubs.size());
        const auto* lib = iop::hle::find_library(imp.name);
        if (!lib) {
            lc.unresolved += static_cast<unsigned>(imp.stubs.size());
            continue;
        }
        for (const auto& stub : imp.stubs) {
            if ((lib->version >> 8) != (imp.version >> 8) || stub.ordinal >= lib->count) ++lc.unresolved;
        }
    }
    return lc;
}

}  // namespace

// ===========================================================================
// Corpus: every vendored ps2autotests IOP IRX + our own iop_hello.irx.
// ===========================================================================

TEST_CASE("IRX: ps2autotests + own IRX corpus parses, loads, and resolves every import against HLE tables") {
    static const char* const kFiles[] = {
        "third_party/ps2autotests/tests/cpu/iop/alu.irx",
        "third_party/ps2autotests/tests/cpu/iop/branch.irx",
        "third_party/ps2autotests/tests/cpu/iop/branchdelay.irx",
        "third_party/ps2autotests/tests/cpu/iop/hilodelay.irx",
        "third_party/ps2autotests/tests/cpu/iop/lsu.irx",
        "third_party/ps2autotests/tests/cpu/iop/lsudelay.irx",
        "third_party/ps2autotests/tests/cpu/iop/muldiv.irx",
        "third_party/ps2autotests/tests/kernel/iop/eventflag/delete.irx",
        "third_party/ps2autotests/tests/kernel/iop/eventflag/poll.irx",
        "third_party/ps2autotests/tests/kernel/iop/interrupt/register.irx",
        "third_party/ps2autotests/tests/kernel/iop/interrupt/release.irx",
        "third_party/ps2autotests/tests/kernel/iop/libc/sprintf.irx",
        "third_party/ps2autotests/tests/kernel/iop/libc/strtok.irx",
        "third_party/ps2autotests/tests/kernel/iop/messagebox/poll.irx",
        "third_party/ps2autotests/tests/kernel/iop/messagebox/receive.irx",
        "third_party/ps2autotests/tests/kernel/iop/messagebox/send.irx",
        "third_party/ps2autotests/tests/kernel/iop/thread/cancelwakeup.irx",
        "third_party/ps2autotests/tests/kernel/iop/thread/create.irx",
        "third_party/ps2autotests/tests/kernel/iop/thread/delete.irx",
        "third_party/ps2autotests/tests/kernel/iop/thread/releasewait.irx",
        "third_party/ps2autotests/tests/kernel/iop/thread/stat.irx",
        "third_party/ps2autotests/tests/kernel/iop/vpool/create.irx",
        "third_party/ps2autotests/tests/kernel/iop/vpool/pallocate.irx",
        "tests/mips/bin/iop_hello.irx",
    };
    constexpr u32 kBase = 0x00100000u;

    unsigned files_checked = 0;
    unsigned total_unresolved = 0;
    for (const char* rel : kFiles) {
        const auto path = ps2::test::find_repo_file(rel);
        if (path.empty()) {
            MESSAGE(rel << ": not found; skipping (submodule/build artifact not present)");
            continue;
        }
        INFO("file: " << rel);
        std::vector<u8> bytes;
        REQUIRE_MESSAGE(ps2::test::read_file_bytes(path, bytes), "cannot read " << path.string());
        REQUIRE_MESSAGE(iop::irx_is_irx(bytes), rel << " does not look like an IRX");

        std::vector<u8> ram(2u * 1024 * 1024, 0);
        IrxModule mod;
        std::string err;
        REQUIRE_MESSAGE(iop::irx_load(bytes, kBase, ram, mod, &err), rel << ": " << err);

        CHECK_MESSAGE((mod.entry >= kBase && mod.entry < kBase + mod.mem_size), rel << ": entry point outside the image");
        // $gp = .sdata + 0x7FF0 by convention, so it may point past the loaded image.
        CHECK_MESSAGE((mod.gp >= kBase && mod.gp <= kBase + mod.mem_size + 0x8000u), rel << ": $gp " << std::hex << mod.gp << " far outside the image of size " << mod.mem_size << std::dec);

        const LinkCheck lc = check_imports_against_hle(mod);
        CHECK_MESSAGE(lc.unresolved == 0, rel << ": " << lc.unresolved << "/" << lc.total << " imports unresolved");
        total_unresolved += lc.unresolved;
        ++files_checked;
        MESSAGE(rel << ": imports=" << lc.total << " exports=" << mod.exports.size()
                    << " symbols=" << mod.symbols.size());
    }

    REQUIRE_MESSAGE(files_checked > 0, "no corpus files found -- submodule not checked out / mips not built?");
    CHECK(total_unresolved == 0);
}

// ===========================================================================
// Relocation unit tests: hand-built tiny IRX images.
// ===========================================================================

TEST_CASE("IRX: R_MIPS_32 relocation adds the load base") {
    std::vector<u8> image = words_to_bytes({0x00000010u});  // pre-relocation "address" 0x10 (base 0)
    ElfBuilderSection rel;
    rel.name = ".rel.text";
    rel.type = kShtRel;
    rel.entsize = 8;
    put_rel(rel.bytes, /*offset=*/0, /*sym=*/0, /*type=*/2);  // R_MIPS_32

    auto iopmod = build_iopmod(0xFFFFFFFFu, 0, 0, 4, 0, 0, 0x0100, "");
    const auto file = build_irx(0, iopmod, image, 4, {rel});

    std::vector<u8> ram(2u * 1024 * 1024, 0);
    constexpr u32 base = 0x00100000u;
    IrxModule mod;
    std::string err;
    REQUIRE_MESSAGE(iop::irx_load(file, base, ram, mod, &err), err);
    CHECK(rd32(ram, base + 0) == base + 0x10u);
}

TEST_CASE("IRX: R_MIPS_26 relocation shifts a j/jal target by the load base") {
    // .word 0x08000000 | (0x40 >> 2)  -- "j 0x40" assuming base 0.
    std::vector<u8> image = words_to_bytes({0x08000010u});
    ElfBuilderSection rel;
    rel.name = ".rel.text";
    rel.type = kShtRel;
    rel.entsize = 8;
    put_rel(rel.bytes, 0, 0, 4);  // R_MIPS_26

    auto iopmod = build_iopmod(0xFFFFFFFFu, 0, 0, 4, 0, 0, 0x0100, "");
    const auto file = build_irx(0, iopmod, image, 4, {rel});

    std::vector<u8> ram(2u * 1024 * 1024, 0);
    constexpr u32 base = 0x00100000u;
    IrxModule mod;
    std::string err;
    REQUIRE_MESSAGE(iop::irx_load(file, base, ram, mod, &err), err);
    // new target = base + 0x40 = 0x00100040; encoded as 0x08000000 | (target >> 2).
    CHECK(rd32(ram, base + 0) == 0x08040010u);
}

TEST_CASE("IRX: R_MIPS_HI16/LO16 pair reconstructs a positive (non-carry) address") {
    // Pre-relocation address A = 0x00050004 (low16 0x0004, bit15 clear: no carry).
    std::vector<u8> image = words_to_bytes({0x00000005u, 0x00000004u});  // [0]=HI16 site, [4]=LO16 site
    ElfBuilderSection rel;
    rel.name = ".rel.text";
    rel.type = kShtRel;
    rel.entsize = 8;
    put_rel(rel.bytes, 0, 0, 5);  // R_MIPS_HI16 at offset 0
    put_rel(rel.bytes, 4, 0, 6);  // R_MIPS_LO16 at offset 4 (the following entry: HI16's carry)

    auto iopmod = build_iopmod(0xFFFFFFFFu, 0, 0, 8, 0, 0, 0x0100, "");
    const auto file = build_irx(0, iopmod, image, 8, {rel});

    std::vector<u8> ram(2u * 1024 * 1024, 0);
    constexpr u32 base = 0x00100000u;
    IrxModule mod;
    std::string err;
    REQUIRE_MESSAGE(iop::irx_load(file, base, ram, mod, &err), err);

    const u32 target = base + 0x00050004u;
    const u16 hi = static_cast<u16>(rd32(ram, base + 0) & 0xFFFFu);
    const u16 lo = static_cast<u16>(rd32(ram, base + 4) & 0xFFFFu);
    CHECK(hi == 0x0015u);
    CHECK(lo == 0x0004u);
    // Round-trip: (hi << 16) + sign_extend16(lo) must reconstruct the target exactly.
    CHECK(static_cast<u32>((static_cast<u32>(hi) << 16) + static_cast<u32>(static_cast<s16>(lo))) == target);
}

TEST_CASE("IRX: R_MIPS_HI16/LO16 pair carries when the LO16 half is negative") {
    // Pre-relocation address A = 0x00018000 (low16 0x8000, bit15 set: LO16 is
    // negative as a signed 16-bit immediate, so HI16 must carry +1).
    std::vector<u8> image = words_to_bytes({0x00000002u, 0x00008000u});
    ElfBuilderSection rel;
    rel.name = ".rel.text";
    rel.type = kShtRel;
    rel.entsize = 8;
    put_rel(rel.bytes, 0, 0, 5);  // R_MIPS_HI16
    put_rel(rel.bytes, 4, 0, 6);  // R_MIPS_LO16

    auto iopmod = build_iopmod(0xFFFFFFFFu, 0, 0, 8, 0, 0, 0x0100, "");
    const auto file = build_irx(0, iopmod, image, 8, {rel});

    std::vector<u8> ram(2u * 1024 * 1024, 0);
    constexpr u32 base = 0x00100000u;
    IrxModule mod;
    std::string err;
    REQUIRE_MESSAGE(iop::irx_load(file, base, ram, mod, &err), err);

    const u32 target = base + 0x00018000u;  // == 0x00118000
    const u16 hi = static_cast<u16>(rd32(ram, base + 0) & 0xFFFFu);
    const u16 lo = static_cast<u16>(rd32(ram, base + 4) & 0xFFFFu);
    CHECK(hi == 0x0012u);  // 0x11 + 1 (carry)
    CHECK(lo == 0x8000u);
    CHECK(static_cast<u32>((static_cast<u32>(hi) << 16) + static_cast<u32>(static_cast<s16>(lo))) == target);
}

TEST_CASE("IRX: R_MIPSSCE_MHI16 patches a whole chain of lui sites with one merged HI16 value") {
    // Three "lui" sites at word offsets 0, 16 and 32 (byte offsets), chained
    // by a link field of 1 in each low16 (sign_extend16(1)*4 = 4 elements =
    // 16 bytes forward), the last one terminated by a link of 0.
    std::vector<u32> words(10, 0);
    words[0] = 1;  // site 0 (byte 0):  link -> +16 bytes
    words[4] = 1;  // site 1 (byte 16): link -> +16 bytes
    words[8] = 0;  // site 2 (byte 32): terminator
    std::vector<u8> image = words_to_bytes(words);

    ElfBuilderSection rel;
    rel.name = ".rel.text";
    rel.type = kShtRel;
    rel.entsize = 8;
    put_rel(rel.bytes, 0, 0, 250);           // R_MIPSSCE_MHI16, chain starts at byte 0
    put_rel(rel.bytes, 0x00002004u, 0, 251);  // paired "addend" entry: offset field IS the addend

    auto iopmod = build_iopmod(0xFFFFFFFFu, 0, 0, 40, 0, 0, 0x0100, "");
    const auto file = build_irx(0, iopmod, image, 40, {rel});

    std::vector<u8> ram(2u * 1024 * 1024, 0);
    constexpr u32 base = 0x00100000u;
    IrxModule mod;
    std::string err;
    REQUIRE_MESSAGE(iop::irx_load(file, base, ram, mod, &err), err);

    const u32 target = base + 0x00002004u;  // 0x00102004
    const u16 expect_hi = static_cast<u16>((target >> 16) + ((target >> 15) & 1u));
    CHECK(expect_hi == 0x0010u);
    CHECK((rd32(ram, base + 0) & 0xFFFFu) == expect_hi);
    CHECK((rd32(ram, base + 16) & 0xFFFFu) == expect_hi);
    CHECK((rd32(ram, base + 32) & 0xFFFFu) == expect_hi);
}

// ===========================================================================
// Malformed input: must fail cleanly (bounds-checked, never UB), not just on
// this one input but across every truncation length (ASan/UBSan clean).
// ===========================================================================

TEST_CASE("IRX: truncated files fail cleanly at every truncation length") {
    std::vector<u8> image = words_to_bytes({0x00000010u});
    ElfBuilderSection rel;
    rel.name = ".rel.text";
    rel.type = kShtRel;
    rel.entsize = 8;
    put_rel(rel.bytes, 0, 0, 2);
    auto iopmod = build_iopmod(0xFFFFFFFFu, 0, 0, 4, 0, 0, 0x0100, "hello");
    const auto full = build_irx(0, iopmod, image, 4, {rel});

    for (size_t cut = 0; cut <= full.size(); cut += 3) {
        std::span<const u8> truncated(full.data(), cut);
        IrxModule mod;
        std::string err;
        const bool parsed = iop::irx_parse(truncated, mod, &err);
        if (parsed) {
            CHECK(mod.mem_size <= 4u);
            for (const auto& imp : mod.imports)
                for (const auto& stub : imp.stubs) CHECK(stub.addr < mod.mem_size);
        }

        std::vector<u8> ram(2u * 1024 * 1024, 0);
        const bool loaded = iop::irx_load(truncated, 0x100, ram, mod, &err);
        if (loaded) CHECK(mod.mem_size <= 4u);
    }
    // Very short prefixes must not succeed.
    for (size_t cut : {size_t(0), size_t(1), size_t(16), size_t(51)}) {
        IrxModule mod;
        std::string err;
        CHECK_FALSE(iop::irx_parse(std::span<const u8>(full.data(), cut), mod, &err));
        CHECK_FALSE(err.empty());
    }
}

TEST_CASE("IRX: phdr[1] file range beyond the file fails cleanly") {
    auto iopmod = build_iopmod(0xFFFFFFFFu, 0, 0, 4, 0, 0, 0x0100, "");
    // A load image that claims 0x10000 bytes of file-backed content but the
    // file only actually contains a handful -- build_custom_elf32 always
    // writes exactly p.bytes.size() bytes, so lie via the memsz side: craft
    // the phdr directly instead of going through build_irx().
    ps2::test::ElfBuilderPhdr mod_phdr;
    mod_phdr.type = iop::kPtIopMod;
    mod_phdr.bytes = iopmod;
    mod_phdr.memsz = static_cast<u32>(iopmod.size());

    ps2::test::ElfBuilderPhdr load_phdr;
    load_phdr.type = kPtLoad;
    load_phdr.bytes = {1, 2, 3, 4};  // only 4 real bytes on file
    load_phdr.memsz = 4;

    auto file = build_custom_elf32(iop::kEtIrx, 0, {mod_phdr, load_phdr}, {});
    // Patch phdr[1]'s p_filesz (32 (ehdr) + 32 (phdr0) + 16, at +16 within
    // phdr[1]) to claim far more file-backed bytes than the file has.
    const size_t phdr1_off = 52 + 32;  // ehdr size + one phdr
    REQUIRE(rd32(file, phdr1_off + 16) == 4u);  // sanity: that is indeed p_filesz
    file[phdr1_off + 16 + 0] = 0xFF;
    file[phdr1_off + 16 + 1] = 0xFF;
    file[phdr1_off + 16 + 2] = 0x00;
    file[phdr1_off + 16 + 3] = 0x00;
    REQUIRE(rd32(file, phdr1_off + 16) == 0xFFFFu);

    IrxModule mod;
    std::string err;
    CHECK_FALSE(iop::irx_parse(file, mod, &err));
    CHECK_FALSE(err.empty());
}

TEST_CASE("IRX: a relocation offset out of range fails the load, not the parse") {
    std::vector<u8> image = words_to_bytes({0x00000010u});  // 4 bytes total
    ElfBuilderSection rel;
    rel.name = ".rel.text";
    rel.type = kShtRel;
    rel.entsize = 8;
    put_rel(rel.bytes, /*offset=*/0x1000u, 0, 2);  // far past the 4-byte image

    auto iopmod = build_iopmod(0xFFFFFFFFu, 0, 0, 4, 0, 0, 0x0100, "");
    const auto file = build_irx(0, iopmod, image, 4, {rel});

    IrxModule parsed;
    std::string perr;
    CHECK(iop::irx_parse(file, parsed, &perr));  // parse never relocates

    std::vector<u8> ram(2u * 1024 * 1024, 0);
    IrxModule loaded;
    std::string lerr;
    CHECK_FALSE(iop::irx_load(file, 0x100, ram, loaded, &lerr));
    CHECK_FALSE(lerr.empty());
}

TEST_CASE("IRX: an unsupported relocation type fails the load cleanly") {
    std::vector<u8> image = words_to_bytes({0x00000010u});
    ElfBuilderSection rel;
    rel.name = ".rel.text";
    rel.type = kShtRel;
    rel.entsize = 8;
    put_rel(rel.bytes, 0, 0, 1);  // R_MIPS_16: recognised by ps2sdk, but explicitly out of
                                  // irx.h's frozen scope (only 2/4/5/6/250 are supported)

    auto iopmod = build_iopmod(0xFFFFFFFFu, 0, 0, 4, 0, 0, 0x0100, "");
    const auto file = build_irx(0, iopmod, image, 4, {rel});

    std::vector<u8> ram(2u * 1024 * 1024, 0);
    IrxModule mod;
    std::string err;
    CHECK_FALSE(iop::irx_load(file, 0x100, ram, mod, &err));
    CHECK_FALSE(err.empty());
}

TEST_CASE("IRX: overlapping relocation sections apply cleanly without out-of-range access") {
    std::vector<u8> image = words_to_bytes({0x00000010u});
    ElfBuilderSection rel_a;
    rel_a.name = ".rel.a";
    rel_a.type = kShtRel;
    rel_a.entsize = 8;
    put_rel(rel_a.bytes, 0, 0, 2);  // R_MIPS_32 at offset 0

    ElfBuilderSection rel_b;  // identical content: two sections describing the same relocation
    rel_b.name = ".rel.b";
    rel_b.type = kShtRel;
    rel_b.entsize = 8;
    rel_b.bytes = rel_a.bytes;

    auto iopmod = build_iopmod(0xFFFFFFFFu, 0, 0, 4, 0, 0, 0x0100, "");
    const auto file = build_irx(0, iopmod, image, 4, {rel_a, rel_b});

    std::vector<u8> ram(2u * 1024 * 1024, 0);
    constexpr u32 base = 0x00100000u;
    IrxModule mod;
    std::string err;
    // Both sections are SHT_REL, so loadcore.c's own semantics apply R_MIPS_32
    // twice; that's a well-defined (if redundant) outcome, not a crash.
    REQUIRE_MESSAGE(iop::irx_load(file, base, ram, mod, &err), err);
    CHECK(rd32(ram, base + 0) == 0x10u + 2 * base);
}

// ===========================================================================
// Disgaea (only when the ISO is present under roms/).
// ===========================================================================

TEST_CASE("IRX: Disgaea MODIRX.PAK's 7 modules link in PAK order with 0 unresolved imports") {
    const auto iso_path = ps2::test::find_repo_file("roms/Disgaea - Hour of Darkness (USA).iso");
    if (iso_path.empty()) {
        MESSAGE("Disgaea ISO not found under roms/; skipping");
        return;
    }

    std::string err;
    auto dev = disc::open_image(iso_path.string(), &err);
    REQUIRE_MESSAGE(dev != nullptr, "open_image: " << err);
    disc::Iso9660 iso;
    REQUIRE_MESSAGE(iso.open(*dev, &err), "Iso9660::open: " << err);

    const disc::DirEntry* pak_entry = iso.find("\\SYSTEM\\MODIRX.PAK");
    REQUIRE_MESSAGE(pak_entry != nullptr, "\\SYSTEM\\MODIRX.PAK not found on disc");
    std::vector<u8> pak;
    REQUIRE(iso.read_file(*pak_entry, pak));
    REQUIRE(pak.size() >= 4);

    const u32 count = rd32(pak, 0);
    REQUIRE(count == 8);
    REQUIRE(static_cast<u64>(4) + static_cast<u64>(count) * 8 <= pak.size());

    struct PakSlot {
        u32 offset = 0, size = 0;
    };
    std::vector<PakSlot> slots(count);
    for (u32 i = 0; i < count; ++i) {
        slots[i].offset = rd32(pak, 4 + i * 8 + 0);
        slots[i].size = rd32(pak, 4 + i * 8 + 4);
    }

    static const char* const kNames[7] = {"sio2man", "mcman", "mcserv", "padman", "libsd", "usbd", "NIS"};
    struct ExportInfo {
        u16 version = 0;
        u16 count = 0;
    };
    std::map<std::string, ExportInfo> lle_exports;

    for (int mi = 0; mi < 7; ++mi) {
        const PakSlot& slot = slots[static_cast<size_t>(mi) + 1];  // entry 0 is not an ELF
        INFO("module: " << kNames[mi]);
        REQUIRE_MESSAGE(static_cast<u64>(slot.offset) + slot.size <= pak.size(), "PAK entry out of range");
        std::span<const u8> mod_bytes(pak.data() + slot.offset, slot.size);
        REQUIRE_MESSAGE(iop::irx_is_irx(mod_bytes), kNames[mi] << " is not IRX-shaped");

        // Export tables only have their final length after relocation: an
        // entry that is 0 before relocation (an ordinal at the image base)
        // would otherwise end the table early (sio2man has one).
        IrxModule mod;
        std::string perr;
        std::vector<u8> ram(2u * 1024 * 1024, 0);
        REQUIRE_MESSAGE(iop::irx_load(mod_bytes, 0x00100000u, ram, mod, &perr), kNames[mi] << ": " << perr);

        unsigned unresolved = 0, total = 0;
        for (const auto& imp : mod.imports) {
            total += static_cast<unsigned>(imp.stubs.size());
            if (const auto* lib = iop::hle::find_library(imp.name)) {
                for (const auto& stub : imp.stubs)
                    if ((lib->version >> 8) != (imp.version >> 8) || stub.ordinal >= lib->count) ++unresolved;
                continue;
            }
            const auto it = lle_exports.find(imp.name);
            if (it == lle_exports.end()) {
                unresolved += static_cast<unsigned>(imp.stubs.size());
                continue;
            }
            for (const auto& stub : imp.stubs)
                if (stub.ordinal >= it->second.count) ++unresolved;
        }
        MESSAGE(kNames[mi] << ": imports=" << total << " unresolved=" << unresolved << " exports=" << mod.exports.size());
        CHECK_MESSAGE(unresolved == 0, kNames[mi] << ": " << unresolved << "/" << total << " imports unresolved");

        for (const auto& exp : mod.exports) lle_exports[exp.name] = ExportInfo{exp.version, exp.count};
    }
}

TEST_CASE("IRX: Disgaea IOPRP270.IMG export tables cross-checked against iop_hle_exports.h") {
    const auto iso_path = ps2::test::find_repo_file("roms/Disgaea - Hour of Darkness (USA).iso");
    if (iso_path.empty()) {
        MESSAGE("Disgaea ISO not found under roms/; skipping");
        return;
    }

    std::string err;
    auto dev = disc::open_image(iso_path.string(), &err);
    REQUIRE_MESSAGE(dev != nullptr, "open_image: " << err);
    disc::Iso9660 iso;
    REQUIRE_MESSAGE(iso.open(*dev, &err), "Iso9660::open: " << err);

    const disc::DirEntry* img_entry = iso.find("\\SYSTEM\\IOPRP270.IMG");
    REQUIRE_MESSAGE(img_entry != nullptr, "\\SYSTEM\\IOPRP270.IMG not found on disc");
    std::vector<u8> img;
    REQUIRE(iso.read_file(*img_entry, img));

    std::vector<disc::RomDirEntry> entries;
    std::string rerr;
    REQUIRE_MESSAGE(disc::parse_romdir(img, entries, &rerr), rerr);

    unsigned exports_checked = 0;
    unsigned mismatches = 0;
    for (const auto& e : entries) {
        if (e.name == "RESET" || e.size == 0) continue;
        if (static_cast<u64>(e.offset) + e.size > img.size()) continue;
        std::span<const u8> bytes(img.data() + e.offset, e.size);
        if (!iop::irx_is_irx(bytes)) continue;
        // Count exports after relocation (see the MODIRX.PAK case).
        IrxModule mod;
        std::string perr;
        std::vector<u8> ram(2u * 1024 * 1024, 0);
        if (!iop::irx_load(bytes, 0x00100000u, ram, mod, &perr)) continue;

        for (const auto& exp : mod.exports) {
            ++exports_checked;
            INFO("romdir entry: " << e.name << "  export table: " << exp.name);
            const auto* lib = iop::hle::find_library(exp.name);
            if (!lib) {
                ++mismatches;
                MESSAGE("no HLE table for IOPRP export \"" << exp.name << "\" (romdir entry " << e.name << ")");
                continue;
            }
            if (lib->version != exp.version) {
                ++mismatches;
                MESSAGE(exp.name << ": version mismatch -- table 0x" << std::hex << lib->version << ", IOPRP 0x"
                                  << exp.version << std::dec);
            }
            if (lib->count != exp.count) {
                ++mismatches;
                MESSAGE(exp.name << ": count mismatch -- table " << lib->count << ", IOPRP " << exp.count);
            }
        }
    }
    MESSAGE("IOPRP270.IMG: " << exports_checked << " export table(s) checked against iop_hle_exports.h, "
                              << mismatches << " mismatch(es)");
    // Validates the frozen tables (iop_hle_exports.h) against the real
    // IOPRP270 modules: every export table must match in name, version and
    // count (a wrong count would shift ordinals the HLE dispatches on).
    CHECK(exports_checked > 0);
    CHECK(mismatches == 0);
}
