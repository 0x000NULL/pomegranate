// Memory cards (M6 lane P: the empty slot; M8 lane M: the card). The empty
// slot must keep failing every probe ps2sdk mcman sends (mcsio2.c): (RECV1 &
// 0xF000) != 0x1000 and FF reply bytes. A card must pass the checks the
// console's mcman makes (as in ps2sdk mcsio2.c and secrman
// CardAuth.c) and hold the standard image layout (psdevwiki capture).
#define DOCTEST_CONFIG_NO_EXCEPTIONS_BUT_WITH_ALL_ASSERTS
#include <doctest.h>

#include <cstring>
#include <vector>

#include "common/savestate.h"
#include "iop/iop_intc.h"
#include "iop/iop_regs.h"
#include "iop/memcard.h"
#include "iop/sio2.h"

using namespace ps2;
using namespace ps2::iop;

namespace {

void irq_nop(void*, bool) {}

struct McFix {
    IopIntc intc{CoreLine{nullptr, &irq_nop}};
    Sio2 sio2{intc};
    McFix() {
        intc.reset();
        sio2.reset();
    }
    /// Starts a queue the way sio2man does (CTRL | 0x0C, regs, FIFO, CTRL | 1).
    void start(const std::vector<u32>& descs, const std::vector<u8>& fifo) {
        sio2.write(sio2::CTRL, 4, sio2.read(sio2::CTRL, 4) | sio2::ctrl::RESET);
        for (unsigned i = 0; i < 16; ++i) sio2.write(sio2::SEND3 + 4u * i, 4, i < descs.size() ? descs[i] : 0u);
        for (u8 b : fifo) sio2.write(sio2::FIFO_IN, 1, b);
        sio2.write(sio2::CTRL, 4, sio2.read(sio2::CTRL, 4) | sio2::ctrl::START);
    }
    bool card_present() {
        return (sio2.read(sio2::RECV1, 4) & sio2::recv1::MEMCARD_PRESENT_MASK) ==
               sio2::recv1::MEMCARD_PRESENT_VALUE;
    }
};

/// mcman sio2packet_add regdata: ((port & 1) + 2) | 0x70 | size << 18 | size << 8.
constexpr u32 mc_regdata(unsigned port, u32 size) { return (((port & 1u) + 2u) & 3u) | 0x70u | (size << 18) | (size << 8); }

/// One mcman packet: commands (bytes, padded with zeros to `size`), sent as
/// 0x90-byte ch11 blocks, replies read back as 0x90-byte ch12 blocks. The
/// returned buffer is mcman's out_dma: command k's reply at k * 0x90.
struct Cmd {
    std::vector<u8> bytes;
    u32 size;
};
std::vector<u8> mc_transfer(McFix& f, unsigned port, const std::vector<Cmd>& cmds) {
    std::vector<u32> descs;
    std::vector<u8> in(cmds.size() * 0x90, 0);
    for (size_t k = 0; k < cmds.size(); ++k) {
        descs.push_back(mc_regdata(port, cmds[k].size));
        std::memcpy(in.data() + k * 0x90, cmds[k].bytes.data(), cmds[k].bytes.size());
    }
    f.start(descs, {});
    f.sio2.in_port().dma_to_device(in.data(), static_cast<u32>(in.size()));
    std::vector<u8> out(cmds.size() * 0x90, 0);
    f.sio2.out_port().dma_from_device(out.data(), static_cast<u32>(out.size()));
    return out;
}

Cmd addr_cmd(u8 cmd, u32 page) {
    Cmd c{{0x81, cmd, u8(page), u8(page >> 8), u8(page >> 16), u8(page >> 24), 0}, 9};
    c.bytes[6] = mc::edc(&c.bytes[2], 4);
    return c;
}

u32 le32(const u8* p) { return u32(p[0]) | u32(p[1]) << 8 | u32(p[2]) << 16 | u32(p[3]) << 24; }

class RecStore final : public CardStore {
public:
    void store(u32 offset, std::span<const u8> bytes) override {
        ++calls;
        last_offset = offset;
        last_size = static_cast<u32>(bytes.size());
    }
    unsigned calls = 0;
    u32 last_offset = 0, last_size = 0;
};

/// Set FAT entry `rel` of a card image laid out like mc::format_image.
void set_fat(std::vector<u8>& img, u32 rel, u32 v) {
    const u32 cluster = 9 + rel / mc::kFatPerCluster;
    const u32 off = (rel % mc::kFatPerCluster) * 4;
    u8* p = img.data() + size_t(cluster * 2 + off / 512) * mc::kPageRaw + off % 512;
    for (int i = 0; i < 4; ++i) p[i] = u8(v >> (8 * i));
}
u8* cluster_ptr(std::vector<u8>& img, u32 abs, u32 byte) {
    return img.data() + size_t(abs * 2 + byte / 512) * mc::kPageRaw + byte % 512;
}

}  // namespace

// --- the empty slot (unchanged M6 behaviour) --------------------------------------------

TEST_CASE("Memory card: an empty slot never answers and counts every command") {
    MemCard c;
    const u8 in[4] = {0x81, 0x11, 0x00, 0x00};
    u8 out[4] = {1, 2, 3, 4};
    CHECK_FALSE(c.present());
    CHECK_FALSE(c.exchange(in, out));
    for (u8 b : out) CHECK(b == 0xFF);
    CHECK(c.probes() == 1);
    c.reset();
    CHECK(c.probes() == 0);
}

TEST_CASE("Memory card: mcman's PS2 probe (DMA 81 11, 0x90-byte blocks) sees no card in both slots") {
    for (unsigned port = 0; port < 2; ++port) {
        McFix f;
        const std::vector<u8> out = mc_transfer(f, port, {{{0x81, 0x11}, 4}});
        CHECK((f.sio2.read(sio2::ISTAT, 4) & sio2::istat::TR_COMP) != 0);
        CHECK_FALSE(f.card_present());
        CHECK(out[3] == 0xFF);  // mcman_cardchanged also wants p[3] != 0x66
        CHECK(f.sio2.card(port).probes() == 1);
        CHECK(f.sio2.card(port ^ 1u).probes() == 0);
        CHECK(f.sio2.card_commands() == 1);
    }
}

TEST_CASE("Memory card: mcman's PS1 and PDA probes (FIFO 81 52 / 81 58) see no card") {
    McFix f;
    // mcman_probePS1Card: regdata ((port & 1) + 2) | 0x000c0340, 3 bytes.
    f.start({2u | 0x000c0340u}, {0x81, 0x52, 0x00});
    u8 r[3];
    for (u8& b : r) b = static_cast<u8>(f.sio2.read(sio2::FIFO_OUT, 1));
    CHECK_FALSE(f.card_present());
    CHECK(r[2] != 0x5A);
    // mcman_probePDACard: (port & 3) | 0x00140540, 5 bytes.
    f.start({3u | 0x00140540u}, {0x81, 0x58, 0x00, 0x00, 0x00});
    CHECK_FALSE(f.card_present());
    CHECK(f.sio2.card(0).probes() == 1);
    CHECK(f.sio2.card(1).probes() == 1);
}

TEST_CASE("Memory card: an empty slot serializes as the M6 \"MCRD\" v1 section") {
    MemCard a;
    const u8 in[2] = {0x81, 0x11};
    u8 out[2];
    a.exchange(in, out);
    a.exchange(in, out);
    MemoryStream save;
    a.serialize(save);
    REQUIRE(save.ok());
    // tag, version 1, length 8, probes: 20 bytes - the card-less ledger depends on it.
    REQUIRE(save.data().size() == 20);
    CHECK(std::memcmp(save.data().data(), "MCRD", 4) == 0);
    CHECK(le32(save.data().data() + 4) == 1);
    MemCard b;
    MemoryStream load(save.data());
    b.serialize(load);
    REQUIRE(load.ok());
    CHECK(b.probes() == 2);
}

// --- ECC / EDC -------------------------------------------------------------------------

TEST_CASE("Memory card ECC: column parity matches ps2sdk mcman_xortable") {
    // mcman_xortable[0..15], [0x10], [0x3B], [0x3C] (ps2sdk main.c): bit 7 = byte
    // parity, bits 0-2 / 4-6 the even / odd column groups.
    const u8 table[16] = {0x00, 0x87, 0x96, 0x11, 0xA5, 0x22, 0x33, 0xB4, 0xB4, 0x33, 0x22, 0xA5, 0x11, 0x96, 0x87, 0x00};
    struct Row {
        u8 b, t;
    };
    // A fixed array, not push_back: GCC 13 -O2 reports a false
    // stringop-overflow on push_back of this two-byte struct.
    Row rows[19] = {{0x10, 0xC3}, {0x3B, 0xB4}, {0x3C, 0x00}};
    for (u8 i = 0; i < 16; ++i) rows[3 + i] = {i, table[i]};
    for (const Row& r : rows) {
        u8 chunk[128] = {};
        chunk[0] = r.b;
        u8 ecc[3];
        mc::chunk_ecc(chunk, ecc);
        CAPTURE(r.b);
        CHECK(ecc[0] == static_cast<u8>(~r.t & 0x77));
        // A byte with odd parity at index 0 flips the even line parity by ~0.
        CHECK(ecc[1] == ((r.t & 0x80) ? 0x00 : 0x7F));
        CHECK(ecc[2] == 0x7F);
    }
}

TEST_CASE("Memory card ECC: erased and zero chunks, line parity of the byte index") {
    u8 ff[128], zero[128] = {}, ecc[3];
    std::memset(ff, 0xFF, sizeof ff);
    mc::chunk_ecc(ff, ecc);
    CHECK(ecc[0] == 0x77);
    CHECK(ecc[1] == 0x7F);
    CHECK(ecc[2] == 0x7F);
    mc::chunk_ecc(zero, ecc);
    CHECK(ecc[0] == 0x77);
    CHECK(ecc[1] == 0x7F);
    CHECK(ecc[2] == 0x7F);
    // Bit 3 of byte 0x55: the odd column groups spell 3 (cp1, cp3), the even
    // ones its complement (cp4); the line parities spell 0x55 / ~0x55. All
    // stored inverted: 0x34 -> 0x43, 0x2A -> 0x55, 0x55 -> 0x2A.
    zero[0x55] = 0x08;
    mc::chunk_ecc(zero, ecc);
    CHECK(ecc[0] == 0x43);
    CHECK(ecc[1] == 0x55);
    CHECK(ecc[2] == 0x2A);
    // A whole page: 4 chunks x 3 bytes, then 4 zero bytes.
    u8 page[512], spare[16];
    std::memset(page, 0xFF, sizeof page);
    mc::page_spare(page, spare);
    const u8 want[16] = {0x77, 0x7F, 0x7F, 0x77, 0x7F, 0x7F, 0x77, 0x7F, 0x7F, 0x77, 0x7F, 0x7F, 0, 0, 0, 0};
    CHECK(std::memcmp(spare, want, 16) == 0);
    CHECK(mc::edc(want, 16) == 0);  // each ECC byte appears 4 times
}

TEST_CASE("Memory card ECC: a single flipped data bit is located and repaired") {
    u8 data[128];
    for (u32 i = 0; i < 128; ++i) data[i] = static_cast<u8>(i * 37 + 11);
    u8 ecc[3];
    mc::chunk_ecc(data, ecc);
    CHECK(mc::chunk_correct(data, ecc) == 0);
    for (u32 byte : {0u, 1u, 64u, 127u}) {
        for (u32 bit = 0; bit < 8; ++bit) {
            u8 bad[128];
            std::memcpy(bad, data, 128);
            bad[byte] ^= static_cast<u8>(1u << bit);
            CAPTURE(byte);
            CAPTURE(bit);
            CHECK(mc::chunk_correct(bad, ecc) == -1);
            CHECK(std::memcmp(bad, data, 128) == 0);
        }
    }
    // One bad ECC bit: the data is right, the code says so.
    u8 ecc_bad[3] = {ecc[0], static_cast<u8>(ecc[1] ^ 0x04), ecc[2]};
    u8 copy[128];
    std::memcpy(copy, data, 128);
    CHECK(mc::chunk_correct(copy, ecc_bad) == -2);
    CHECK(std::memcmp(copy, data, 128) == 0);
    // Two flipped data bits in different bytes: uncorrectable.
    copy[3] ^= 0x01;
    copy[90] ^= 0x40;
    CHECK(mc::chunk_correct(copy, ecc) == -3);
}

// --- on-disk structures ------------------------------------------------------------------

TEST_CASE("Memory card format: superblock fields at the psdevwiki offsets") {
    const std::vector<u8> img = mc::format_image();
    REQUIRE(img.size() == 8650752u);
    const u8* p = img.data();
    CHECK(std::memcmp(p, "Sony PS2 Memory Card Format ", 28) == 0);
    CHECK(std::memcmp(p + 0x1C, "1.2.0.0\0\0\0\0\0", 12) == 0);
    CHECK((p[0x28] | p[0x29] << 8) == 512);    // page_len
    CHECK((p[0x2A] | p[0x2B] << 8) == 2);      // pages_per_cluster
    CHECK((p[0x2C] | p[0x2D] << 8) == 16);     // pages_per_block
    CHECK((p[0x2E] | p[0x2F] << 8) == 0xFF00); // not used
    CHECK(le32(p + 0x30) == 8192);             // clusters_total
    CHECK(le32(p + 0x34) == 41);               // alloc_start
    CHECK(le32(p + 0x38) == 8135);             // alloc_end
    CHECK(le32(p + 0x3C) == 0);                // cluster_rootdir
    CHECK(le32(p + 0x40) == 1023);             // bblock1
    CHECK(le32(p + 0x44) == 1022);             // bblock2
    CHECK(le32(p + 0x50) == 8);                // ind_fat_table[0]
    for (u32 i = 0; i < 32; ++i) CHECK(le32(p + 0xD0 + 4 * i) == 0xFFFFFFFFu);  // bad_block_table
    CHECK(p[0x150] == 2);                      // card_type
    CHECK(p[0x151] == 0x2B);                   // card_flags (ECC | bad block | 0x22)
    // Page 0 is programmed with a valid ECC; an untouched page is erased.
    u8 spare[16];
    mc::page_spare(p, spare);
    CHECK(std::memcmp(spare, p + 512, 16) == 0);
    for (u32 i = 0; i < 528; ++i) CHECK(img[size_t(100) * 528 + i] == 0xFF);
    // Deterministic: two cards are byte-identical.
    CHECK(mc::format_image() == img);
}

TEST_CASE("Memory card format: superblock and directory entry encode/decode round trip") {
    mc::Superblock sb;
    sb.alloc_end = 1234;
    sb.bad_block_list[3] = 77;
    sb.ifc_list[1] = 99;
    u8 buf[512];
    std::memset(buf, 0xAA, sizeof buf);
    sb.encode(buf);
    CHECK(buf[mc::Superblock::kBytes] == 0xAA);  // only 0x180 bytes written
    const mc::Superblock d = mc::Superblock::decode(buf);
    CHECK(d.magic == sb.magic);
    CHECK(d.version == "1.2.0.0");
    CHECK(d.alloc_end == 1234);
    CHECK(d.bad_block_list[3] == 77);
    CHECK(d.bad_block_list[4] == -1);
    CHECK(d.ifc_list[1] == 99);
    CHECK(d.max_allocatable_clusters == 8001);
    CHECK(d.unknown5 == -1);

    mc::DirEntry e;
    e.mode = 0x8497;
    e.length = 123456;
    e.created = {0, 1, 2, 3, 4, 5, 2004};
    e.modified = {0, 6, 7, 8, 9, 10, 2005};
    e.cluster = 17;
    e.dir_entry = 3;
    e.attr = 0x1234;
    e.name = "BASLUS-20666DISGAEA";
    e.encode(buf);
    CHECK((buf[0] | buf[1] << 8) == 0x8497);
    CHECK(le32(buf + 4) == 123456);
    CHECK(buf[8 + 1] == 1);                       // created.sec
    CHECK((buf[8 + 6] | buf[8 + 7] << 8) == 2004); // created.year
    CHECK(le32(buf + 16) == 17);
    CHECK(le32(buf + 20) == 3);
    CHECK(std::memcmp(buf + 64, "BASLUS-20666DISGAEA", 20) == 0);
    const mc::DirEntry f = mc::DirEntry::decode(buf);
    CHECK(f.mode == e.mode);
    CHECK(f.length == e.length);
    CHECK(f.created == e.created);
    CHECK(f.modified == e.modified);
    CHECK(f.cluster == 17);
    CHECK(f.dir_entry == 3);
    CHECK(f.attr == 0x1234);
    CHECK(f.name == e.name);
}

TEST_CASE("Memory card format: indirect FAT, FAT and root directory of a fresh card") {
    const std::vector<u8> img = mc::format_image();
    mc::CardFs fs(img);
    REQUIRE(fs.ok());
    // The IFC cluster lists the 32 FAT clusters 9..40; the rest is erased.
    u8 cl[1024];
    fs.read_cluster(8, cl);
    for (u32 j = 0; j < 32; ++j) CHECK(le32(cl + 4 * j) == 9 + j);
    CHECK(le32(cl + 4 * 32) == 0xFFFFFFFFu);
    CHECK(fs.fat(0) == mc::kFatEnd);   // the root: in use, last cluster
    CHECK(fs.fat(1) == mc::kFatFree);
    CHECK(fs.fat(8134) == mc::kFatFree);
    CHECK(fs.fat(8135) == 0xFFFFFFFFu);  // past alloc_end: never written
    const std::vector<mc::DirEntry> root = fs.list(0);
    REQUIRE(root.size() == 2);
    CHECK(root[0].name == ".");
    CHECK(root[0].mode == 0x8427);
    CHECK(root[0].length == 2);
    CHECK(root[0].created == mc::kFormatTime);
    CHECK(root[1].name == "..");
    CHECK(root[1].mode == 0xA426);
}

TEST_CASE("Memory card format: a directory and a two-cluster file read back through the FAT") {
    std::vector<u8> img = mc::format_image();
    // Root: ".", "..", "SAVE" - three entries, two per cluster, so the root
    // chains rel 0 -> 6. /SAVE (rel 1 -> 7): ".", "..", "DATA". DATA: 1500
    // bytes in rel 2 -> 5. Cluster numbers relative to alloc_start (41).
    auto dirent = [](u16 mode, u32 length, u32 cluster, const char* name) {
        mc::DirEntry e;
        e.mode = mode;
        e.length = length;
        e.cluster = cluster;
        e.name = name;
        return e;
    };
    dirent(0x8427, 3, 0, ".").encode(cluster_ptr(img, 41 + 0, 0));
    dirent(0x8427, 3, 1, "SAVE").encode(cluster_ptr(img, 41 + 6, 0));
    set_fat(img, 0, mc::kFatUsed | 6);
    set_fat(img, 6, mc::kFatEnd);
    std::memset(cluster_ptr(img, 41 + 1, 0), 0, 512);
    dirent(0x8427, 0, 0, ".").encode(cluster_ptr(img, 41 + 1, 0));  // subdir "." length 0 (mcman)
    dirent(0x8427, 0, 0, "..").encode(cluster_ptr(img, 41 + 1, 512));
    dirent(0x8497, 1500, 2, "DATA").encode(cluster_ptr(img, 41 + 7, 0));
    set_fat(img, 1, mc::kFatUsed | 7);
    set_fat(img, 7, mc::kFatEnd);
    set_fat(img, 2, mc::kFatUsed | 5);
    set_fat(img, 5, mc::kFatEnd);
    for (u32 i = 0; i < 1500; ++i) *cluster_ptr(img, 41 + (i < 1024 ? 2 : 5), i % 1024) = static_cast<u8>(i * 7);

    mc::CardFs fs(img);
    REQUIRE(fs.ok());
    CHECK(fs.chain(2) == std::vector<u32>{2, 5});
    mc::DirEntry got;
    REQUIRE(fs.find("/SAVE/DATA", got));
    CHECK(got.length == 1500);
    const std::vector<u8> data = fs.read_file(got);
    REQUIRE(data.size() == 1500);
    bool same = true;
    for (u32 i = 0; i < 1500; ++i) same = same && data[i] == static_cast<u8>(i * 7);
    CHECK(same);
    CHECK_FALSE(fs.find("/SAVE/NOPE", got));
}

// --- the card on the wire (mcman's sequences) -------------------------------------------

TEST_CASE("Memory card: mcman's probe, specs and terminator sequence") {
    McFix f;
    std::string err;
    REQUIRE(f.sio2.card(1).insert(mc::format_image(), nullptr, &err));
    // mcman_cardchanged: 81 11, RECV1 & 0xF000 == 0x1000, p[3] = terminator (0x55 at power-on).
    std::vector<u8> p = mc_transfer(f, 1, {{{0x81, 0x11}, 4}});
    CHECK(f.card_present());
    CHECK(p[2] == 0x2B);
    CHECK(p[3] == 0x55);
    CHECK(f.sio2.card(0).probes() == 0);
    // mcman_resetauth: 81 F3 (5 bytes); secrman card_auth_60 wants [3] = 2B, [4] != 66.
    p = mc_transfer(f, 1, {{{0x81, 0xF3}, 5}});
    CHECK(f.card_present());
    CHECK(p[3] == 0x2B);
    CHECK(p[4] != 0x66);
    // GET_TERMINATOR (older mcman: p[4] != 0x66, then p[3] == 0x55).
    p = mc_transfer(f, 1, {{{0x81, 0x28}, 5}});
    CHECK(p[3] == 0x55);
    CHECK(p[4] == 0x55);
    // SET_TERMINATOR 0x5A (later mcman), then GET reports it.
    p = mc_transfer(f, 1, {{{0x81, 0x27, 0x5A}, 5}});
    CHECK(p[4] == 0x5A);
    p = mc_transfer(f, 1, {{{0x81, 0x28}, 5}});
    CHECK(p[3] == 0x5A);
    CHECK(f.sio2.card(1).terminator() == 0x5A);
    // older mcman's 81 BF 55 after SET_TERMINATOR: p[4] = terminator.
    p = mc_transfer(f, 1, {{{0x81, 0xBF, 0x55}, 5}});
    CHECK(p[4] == 0x5A);
    // McGetCardSpec: p[12] = term, EDC p[11] over p[3..10], flags p[2].
    p = mc_transfer(f, 1, {{{0x81, 0x26}, 13}});
    CHECK(p[12] == 0x5A);
    CHECK(p[11] == mc::edc(&p[3], 8));
    CHECK((p[3] | p[4] << 8) == 512);
    CHECK((p[5] | p[6] << 8) == 16);
    CHECK(le32(&p[7]) == 16384);
    CHECK(p[2] == 0x2B);
    // PS1 / PocketStation probes are not answered by a PS2 card.
    p = mc_transfer(f, 1, {{{0x81, 0x52}, 3}});
    CHECK_FALSE(f.card_present());
}

TEST_CASE("Memory card: mcman's erase, write page, commit and read page") {
    McFix f;
    std::string err;
    RecStore store;
    REQUIRE(f.sio2.card(0).insert(mc::format_image(), &store, &err));
    const u32 page = 200 * 16 + 3;  // block 200, page 3
    // mcman_eraseblock: [81 21 page edc][81 82] then [81 12]; p[8] = term,
    // p[0x93] == p[8], then p[3] = term.
    std::vector<u8> p = mc_transfer(f, 0, {addr_cmd(0x21, page), {{0x81, 0x82}, 4}});
    CHECK(f.card_present());
    CHECK(p[7] == 0x2B);
    CHECK(p[8] == 0x55);
    CHECK(p[0x93] == p[8]);
    CHECK(store.calls == 1);
    CHECK(store.last_offset == 200u * 16 * 528);
    CHECK(store.last_size == 16u * 528);
    p = mc_transfer(f, 0, {{{0x81, 0x12}, 4}});
    CHECK(p[3] == 0x55);
    CHECK(f.sio2.card(0).blocks_erased() == 1);

    // McWritePage: [81 22 page][4 x 81 42 80 data edc][81 42 10 ecc edc], then [81 81].
    u8 data[512], spare[16];
    for (u32 i = 0; i < 512; ++i) data[i] = static_cast<u8>(i ^ 0x5C);
    mc::page_spare(data, spare);
    std::vector<Cmd> w{addr_cmd(0x22, page)};
    for (u32 k = 0; k < 4; ++k) {
        Cmd c{{0x81, 0x42, 0x80}, 0x86};
        c.bytes.insert(c.bytes.end(), data + 128 * k, data + 128 * (k + 1));
        c.bytes.push_back(mc::edc(data + 128 * k, 128));
        w.push_back(c);
    }
    Cmd e{{0x81, 0x42, 0x10}, 0x06 + 16};
    e.bytes.insert(e.bytes.end(), spare, spare + 16);
    e.bytes.push_back(mc::edc(spare, 16));
    w.push_back(e);
    p = mc_transfer(f, 0, w);
    CHECK(p[8] == 0x55);
    for (u32 k = 0; k < 4; ++k) CHECK(p[0x94 + 128 + 1 + k * 0x90] == 0x55);  // mcman's index
    CHECK(p[5 * 0x90 + 5 + 16] == 0x55);                                    // the ECC chunk's terminator
    CHECK(f.sio2.card(0).pages_written() == 0);                             // not yet programmed
    p = mc_transfer(f, 0, {{{0x81, 0x81}, 4}});
    CHECK(p[3] == 0x55);
    CHECK(f.sio2.card(0).pages_written() == 1);
    CHECK(store.last_offset == page * 528);
    CHECK(store.last_size == 528u);
    const std::span<const u8> img = f.sio2.card(0).image();
    CHECK(std::memcmp(img.data() + size_t(page) * 528, data, 512) == 0);
    CHECK(std::memcmp(img.data() + size_t(page) * 528 + 512, spare, 16) == 0);

    // mcman_readpage: [81 23 page][4 x 81 43 80][81 43 10][81 81] in one packet;
    // p[8] = term, p[0x94 + 0x2cf] = term, data at 0x94 + k*0x90, EDC after it,
    // ECC at 0x94 + 4*0x90.
    std::vector<Cmd> r{addr_cmd(0x23, page)};
    for (u32 k = 0; k < 4; ++k) r.push_back({{0x81, 0x43, 0x80}, 0x86});
    r.push_back({{0x81, 0x43, 0x10}, 0x06 + 16});
    r.push_back({{0x81, 0x81}, 4});
    p = mc_transfer(f, 0, r);
    CHECK(p[8] == 0x55);
    CHECK(p[0x94 + 0x2cf] == 0x55);
    for (u32 k = 0; k < 4; ++k) {
        CHECK(std::memcmp(&p[0x94 + k * 0x90], data + 128 * k, 128) == 0);
        CHECK(p[0x94 + 128 + k * 0x90] == mc::edc(data + 128 * k, 128));
    }
    CHECK(std::memcmp(&p[0x94 + 4 * 0x90], spare, 16) == 0);
    CHECK(f.sio2.card(0).pages_read() == 1);
    CHECK(store.calls == 2);  // reads never write
}

TEST_CASE("Memory card: MagicGate 81 F0 framing (secrman CardAuth.c checks)") {
    McFix f;
    std::string err;
    REQUIRE(f.sio2.card(0).insert(mc::format_image(), nullptr, &err));
    // card_auth_read: regdata (port & 3) | 0x00380E40 (14 bytes via FIFO):
    // [3] = 2B, [12] = XOR of [4..11], [13] != 66.
    f.start({2u | 0x00380E40u}, {0x81, 0xF0, 0x01, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0});
    u8 r[14];
    for (u8& b : r) b = static_cast<u8>(f.sio2.read(sio2::FIFO_OUT, 1));
    CHECK(f.card_present());
    CHECK(r[3] == 0x2B);
    CHECK(r[12] == mc::edc(&r[4], 8));
    CHECK(r[13] != 0x66);
    // card_auth_write (sub 06): [12] = 2B, [13] != 66.
    f.start({2u | 0x00380E40u}, {0x81, 0xF0, 0x06, 1, 2, 3, 4, 5, 6, 7, 8, 8, 0, 0});
    for (u8& b : r) b = static_cast<u8>(f.sio2.read(sio2::FIFO_OUT, 1));
    CHECK(r[12] == 0x2B);
    CHECK(r[13] != 0x66);
    // card_auth_key_change: 81 F7 key (5 bytes): [3] = 2B, [4] != 66.
    f.start({2u | 0x00140540u}, {0x81, 0xF7, 0x01, 0, 0});
    for (unsigned i = 0; i < 5; ++i) r[i] = static_cast<u8>(f.sio2.read(sio2::FIFO_OUT, 1));
    CHECK(r[3] == 0x2B);
    CHECK(r[4] != 0x66);
}

TEST_CASE("Memory card: save state carries the protocol state and the image") {
    MemCard a;
    std::string err;
    REQUIRE(a.insert(mc::format_image(), nullptr, &err));
    const u8 set[5] = {0x81, 0x27, 0x5A, 0, 0};
    u8 out[16];
    a.exchange(set, std::span<u8>(out, 5));
    Cmd ad = addr_cmd(0x21, 16 * 5);
    a.exchange(ad.bytes, std::span<u8>(out, 9));
    const u8 erase[4] = {0x81, 0x82, 0, 0};
    // Program something first so the image differs from a fresh card.
    std::vector<u8> img = mc::format_image();
    img[5 * 16 * 528] = 0x00;
    MemCard src;
    REQUIRE(src.insert(img, nullptr, &err));
    src.exchange(set, std::span<u8>(out, 5));
    MemoryStream save;
    src.serialize(save);
    REQUIRE(save.ok());
    RecStore store;
    MemCard dst;
    REQUIRE(dst.insert(mc::format_image(), &store, &err));
    MemoryStream load(save.data());
    dst.serialize(load);
    REQUIRE(load.ok());
    CHECK(dst.terminator() == 0x5A);
    CHECK(dst.image()[5 * 16 * 528] == 0x00);
    CHECK(store.calls == 0);  // loading leaves the host file alone (H1)...
    dst.flush();              // ...until the Machine has loaded the whole state
    CHECK(store.calls == 1);
    CHECK(store.last_size == mc::kImageBytes);
    // And the erase on `a` works on the latched block.
    a.exchange(erase, std::span<u8>(out, 4));
    CHECK(a.blocks_erased() == 1);
    // A wrong-size image is refused.
    MemCard bad;
    CHECK_FALSE(bad.insert(std::vector<u8>(8388608, 0xFF), nullptr, &err));
    CHECK_FALSE(bad.present());
}
