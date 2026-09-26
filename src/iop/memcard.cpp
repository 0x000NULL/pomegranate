#include "iop/memcard.h"

#include <algorithm>
#include <cstring>

#include "common/counters.h"
#include "common/log.h"
#include "common/savestate.h"

namespace ps2::iop {

namespace mc {

namespace {

void put16(u8* p, u16 v) {
    p[0] = static_cast<u8>(v);
    p[1] = static_cast<u8>(v >> 8);
}
void put32(u8* p, u32 v) {
    for (int i = 0; i < 4; ++i) p[i] = static_cast<u8>(v >> (8 * i));
}
u16 get16(const u8* p) { return static_cast<u16>(p[0] | (p[1] << 8)); }
u32 get32(const u8* p) { return u32(p[0]) | (u32(p[1]) << 8) | (u32(p[2]) << 16) | (u32(p[3]) << 24); }

void put_time(u8* p, const DateTime& t) {
    p[0] = t.resv;
    p[1] = t.sec;
    p[2] = t.min;
    p[3] = t.hour;
    p[4] = t.day;
    p[5] = t.month;
    put16(p + 6, t.year);
}
DateTime get_time(const u8* p) {
    DateTime t;
    t.resv = p[0];
    t.sec = p[1];
    t.min = p[2];
    t.hour = p[3];
    t.day = p[4];
    t.month = p[5];
    t.year = get16(p + 6);
    return t;
}

/// Fixed-width string field: `s` then NULs.
void put_str(u8* p, u32 n, const std::string& s) {
    std::memset(p, 0, n);
    std::memcpy(p, s.data(), std::min<size_t>(s.size(), n));
}
std::string get_str(const u8* p, u32 n) {
    u32 len = 0;
    while (len < n && p[len] != 0) ++len;
    return std::string(reinterpret_cast<const char*>(p), len);
}

/// Parity of the data bits selected by `mask`.
constexpr u8 parity8(u32 v) {
    v ^= v >> 4;
    v ^= v >> 2;
    v ^= v >> 1;
    return static_cast<u8>(v & 1u);
}

/// Column-parity contribution of one byte (psdevwiki: even groups in the low
/// nibble, odd groups in the high nibble), bit 7 = the byte's own parity
/// (whether it feeds the line parity). Groups: bit-wise (0,2,4,6 | 1,3,5,7),
/// pair-wise (0,1,4,5 | 2,3,6,7), nibble-wise (0-3 | 4-7). This reproduces
/// ps2sdk mcman's 256-entry mcman_xortable (e.g. 0x01 -> 0x87, 0x02 -> 0x96,
/// 0x04 -> 0xA5, 0x10 -> 0xC3), which the unit test checks.
constexpr u8 column_bits(u8 b) {
    return static_cast<u8>(parity8(b & 0x55u) << 0 | parity8(b & 0x33u) << 1 | parity8(b & 0x0Fu) << 2 |
                           parity8(b & 0xAAu) << 4 | parity8(b & 0xCCu) << 5 | parity8(b & 0xF0u) << 6 |
                           parity8(b) << 7);
}

}  // namespace

u8 edc(const u8* p, size_t n) {
    u8 x = 0;
    for (size_t i = 0; i < n; ++i) x ^= p[i];
    return x;
}

void chunk_ecc(const u8* data, u8 ecc[3]) {
    u8 cp = 0, lp_even = 0, lp_odd = 0;
    for (u32 i = 0; i < 128; ++i) {
        const u8 c = column_bits(data[i]);
        cp ^= c;
        if (c & 0x80) {
            lp_even ^= static_cast<u8>(~i);
            lp_odd ^= static_cast<u8>(i);
        }
    }
    // Stored inverted (ps2sdk McDataChecksum: ~a2 & 0x77, ~a3 & 0x7F, ~t0 & 0x7F).
    ecc[0] = static_cast<u8>(~cp & 0x77);
    ecc[1] = static_cast<u8>(~lp_even & 0x7F);
    ecc[2] = static_cast<u8>(~lp_odd & 0x7F);
}

void page_spare(const u8* data, u8* spare) {
    std::memset(spare, 0, kPageSpare);
    for (u32 k = 0; k < kPageData / 128; ++k) chunk_ecc(data + 128 * k, spare + 3 * k);
}

int chunk_correct(u8* data, const u8 ecc[3]) {
    u8 now[3];
    chunk_ecc(data, now);
    const u32 d0 = ecc[0] ^ now[0], d1 = ecc[1] ^ now[1], d2 = ecc[2] ^ now[2];
    if (!d0 && !d1 && !d2) return 0;
    const u32 line = d1 ^ d2;                // 0x7F when exactly one byte's parity flipped
    const u32 col = (d0 & 0xF) ^ (d0 >> 4);  // 0x7 when exactly one bit column flipped
    if (line == 0x7F && col == 0x7) {
        // The odd line-parity difference is the byte index, the odd column
        // nibble the bit number (a Hamming code over the 1024 bits).
        data[d2] ^= static_cast<u8>(1u << (d0 >> 4));
        return -1;
    }
    unsigned bits = 0;
    for (u32 v = line; v; v >>= 1) bits += v & 1u;
    for (u32 v = col; v; v >>= 1) bits += v & 1u;
    return bits == 1 ? -2 : -3;
}

Superblock::Superblock() {
    for (s32& b : bad_block_list) b = -1;
}

void Superblock::encode(u8* p) const {
    std::memset(p, 0, kBytes);
    put_str(p + 0x000, 28, magic);
    put_str(p + 0x01C, 12, version);
    put16(p + 0x028, page_len);
    put16(p + 0x02A, pages_per_cluster);
    put16(p + 0x02C, pages_per_block);
    put16(p + 0x02E, unused);
    put32(p + 0x030, clusters_total);
    put32(p + 0x034, alloc_start);
    put32(p + 0x038, alloc_end);
    put32(p + 0x03C, rootdir_cluster);
    put32(p + 0x040, backup_block1);
    put32(p + 0x044, backup_block2);
    for (u32 i = 0; i < 32; ++i) put32(p + 0x050 + 4 * i, ifc_list[i]);
    for (u32 i = 0; i < 32; ++i) put32(p + 0x0D0 + 4 * i, static_cast<u32>(bad_block_list[i]));
    p[0x150] = card_type;
    p[0x151] = card_flags;
    put32(p + 0x154, cluster_size);
    put32(p + 0x158, fat_per_cluster);
    put32(p + 0x15C, clusters_per_block);
    put32(p + 0x160, static_cast<u32>(cardform));
    put32(p + 0x164, rootdir_cluster2);
    put32(p + 0x168, unknown1);
    put32(p + 0x16C, unknown2);
    put32(p + 0x170, max_allocatable_clusters);
    put32(p + 0x174, unknown3);
    put32(p + 0x178, unknown4);
    put32(p + 0x17C, static_cast<u32>(unknown5));
}

Superblock Superblock::decode(const u8* p) {
    Superblock s;
    s.magic = get_str(p, 28);
    s.version = get_str(p + 0x01C, 12);
    s.page_len = get16(p + 0x028);
    s.pages_per_cluster = get16(p + 0x02A);
    s.pages_per_block = get16(p + 0x02C);
    s.unused = get16(p + 0x02E);
    s.clusters_total = get32(p + 0x030);
    s.alloc_start = get32(p + 0x034);
    s.alloc_end = get32(p + 0x038);
    s.rootdir_cluster = get32(p + 0x03C);
    s.backup_block1 = get32(p + 0x040);
    s.backup_block2 = get32(p + 0x044);
    for (u32 i = 0; i < 32; ++i) s.ifc_list[i] = get32(p + 0x050 + 4 * i);
    for (u32 i = 0; i < 32; ++i) s.bad_block_list[i] = static_cast<s32>(get32(p + 0x0D0 + 4 * i));
    s.card_type = p[0x150];
    s.card_flags = p[0x151];
    s.cluster_size = get32(p + 0x154);
    s.fat_per_cluster = get32(p + 0x158);
    s.clusters_per_block = get32(p + 0x15C);
    s.cardform = static_cast<s32>(get32(p + 0x160));
    s.rootdir_cluster2 = get32(p + 0x164);
    s.unknown1 = get32(p + 0x168);
    s.unknown2 = get32(p + 0x16C);
    s.max_allocatable_clusters = get32(p + 0x170);
    s.unknown3 = get32(p + 0x174);
    s.unknown4 = get32(p + 0x178);
    s.unknown5 = static_cast<s32>(get32(p + 0x17C));
    return s;
}

void DirEntry::encode(u8* p) const {
    std::memset(p, 0, kEntryBytes);
    put16(p + 0, mode);
    put32(p + 4, length);
    put_time(p + 8, created);
    put32(p + 16, cluster);
    put32(p + 20, dir_entry);
    put_time(p + 24, modified);
    put32(p + 32, attr);
    put_str(p + 64, 32, name);
}

DirEntry DirEntry::decode(const u8* p) {
    DirEntry e;
    e.mode = get16(p + 0);
    e.length = get32(p + 4);
    e.created = get_time(p + 8);
    e.cluster = get32(p + 16);
    e.dir_entry = get32(p + 20);
    e.modified = get_time(p + 24);
    e.attr = get32(p + 32);
    e.name = get_str(p + 64, 32);
    return e;
}

namespace {

/// Program absolute cluster `c` of `img` with `data` (1024 bytes), ECC in
/// each page's spare.
void write_cluster(std::vector<u8>& img, u32 c, const u8* data) {
    for (u32 k = 0; k < kPagesPerCluster; ++k) {
        u8* page = img.data() + size_t(c * kPagesPerCluster + k) * kPageRaw;
        std::memcpy(page, data + k * kPageData, kPageData);
        page_spare(page, page + kPageData);
    }
}

}  // namespace

std::vector<u8> format_image() {
    // What ps2sdk mcman_format2 leaves on a new 8 MB card with no bad block:
    // clusters 0..7 (block 0) cleared, the first free cluster after them
    // (8) becomes ifc_list[0], the next 32 hold the FAT (8192 entries x 4
    // bytes / 1024), alloc_start = 41; the backup blocks are the last two
    // blocks (1023, 1022) and alloc_end = 1022 * 8 - 41. Clusters mcman
    // reads before modifying (the superblock's, the IFC's, the FAT's) start
    // from the erased state, so their untouched bytes stay 0xFF; the root
    // directory cluster is cleared to zero first (McCreateDirentry).
    std::vector<u8> img(kImageBytes, 0xFF);
    Superblock sb;
    u8 cl[kClusterBytes];

    std::memset(cl, 0xFF, sizeof cl);
    sb.encode(cl);
    write_cluster(img, 0, cl);

    const u32 fat_clusters = (kClusters * 4 + kClusterBytes - 1) / kClusterBytes;  // 32
    const u32 ifc = sb.ifc_list[0];                                                 // 8
    std::memset(cl, 0xFF, sizeof cl);
    for (u32 j = 0; j < fat_clusters; ++j) put32(cl + 4 * j, ifc + 1 + j);
    write_cluster(img, ifc, cl);

    // FAT: relative cluster 0 (the root) is in use and ends its chain, every
    // other allocatable cluster up to alloc_end is free; entries past
    // alloc_end are never written and stay erased.
    for (u32 j = 0; j < fat_clusters; ++j) {
        std::memset(cl, 0xFF, sizeof cl);
        for (u32 k = 0; k < kFatPerCluster; ++k) {
            const u32 rel = j * kFatPerCluster + k;
            if (rel < sb.alloc_end) put32(cl + 4 * k, rel == 0 ? kFatEnd : kFatFree);
        }
        write_cluster(img, ifc + 1 + j, cl);
    }

    // Root directory: "." (length 2 entries) and ".." (hidden).
    std::memset(cl, 0, sizeof cl);
    DirEntry dot;
    dot.mode = mode::kRootDot;
    dot.length = 2;
    dot.created = dot.modified = kFormatTime;
    dot.name = ".";
    dot.encode(cl);
    DirEntry dotdot;
    dotdot.mode = mode::kRootDotDot;
    dotdot.created = dotdot.modified = kFormatTime;
    dotdot.name = "..";
    dotdot.encode(cl + kEntryBytes);
    write_cluster(img, sb.alloc_start + sb.rootdir_cluster, cl);
    return img;
}

CardFs::CardFs(std::span<const u8> image) : img_(image) {
    if (image.size() != kImageBytes) return;
    sb_ = Superblock::decode(page(0));
    ok_ = sb_.magic == "Sony PS2 Memory Card Format " && sb_.page_len == kPageData &&
          sb_.pages_per_cluster == kPagesPerCluster && sb_.pages_per_block == kPagesPerBlock &&
          sb_.clusters_total == kClusters && sb_.alloc_start < kClusters && sb_.ifc_list[0] < kClusters;
}

void CardFs::read_cluster(u32 c, u8* out) const {
    if (c >= kClusters) {
        std::memset(out, 0xFF, kClusterBytes);
        return;
    }
    for (u32 k = 0; k < kPagesPerCluster; ++k) std::memcpy(out + k * kPageData, page(c * kPagesPerCluster + k), kPageData);
}

u32 CardFs::fat(u32 rel) const {
    const u32 fat_cluster = rel / kFatPerCluster;
    const u32 ifc_index = fat_cluster / kFatPerCluster;
    if (ifc_index >= 32) return kFatFree;
    u8 cl[kClusterBytes];
    read_cluster(sb_.ifc_list[ifc_index], cl);
    read_cluster(get32(cl + 4 * (fat_cluster % kFatPerCluster)), cl);
    return get32(cl + 4 * (rel % kFatPerCluster));
}

std::vector<u32> CardFs::chain(u32 rel) const {
    std::vector<u32> out;
    while (out.size() < kClusters) {
        out.push_back(rel);
        const u32 e = fat(rel);
        if (!(e & kFatUsed) || (e & kFatNext) == kFatNext) break;
        rel = e & kFatNext;
    }
    return out;
}

std::vector<DirEntry> CardFs::list(u32 rel, u32 count) const {
    std::vector<DirEntry> out;
    const std::vector<u32> cl = chain(rel);
    u8 buf[kClusterBytes];
    const u32 per = kClusterBytes / kEntryBytes;
    u32 total = count ? std::min<u32>(count, kClusters * per) : 1;
    for (u32 i = 0; i < total && i / per < cl.size(); ++i) {
        read_cluster(sb_.alloc_start + cl[i / per], buf);
        DirEntry e = DirEntry::decode(buf + (i % per) * kEntryBytes);
        if (i == 0 && !count) total = std::min<u32>(e.length, kClusters * per);
        out.push_back(std::move(e));
    }
    return out;
}

bool CardFs::find(const std::string& path, DirEntry& out) const {
    u32 dir = sb_.rootdir_cluster;
    std::vector<DirEntry> ents = list(dir);
    if (ents.empty()) return false;
    out = ents[0];
    size_t pos = 0;
    while (pos < path.size()) {
        while (pos < path.size() && path[pos] == '/') ++pos;
        if (pos >= path.size()) break;
        size_t e = path.find('/', pos);
        if (e == std::string::npos) e = path.size();
        const std::string part = path.substr(pos, e - pos);
        pos = e;
        bool hit = false;
        for (const DirEntry& d : ents) {
            if ((d.mode & mode::kExists) && d.name == part) {
                out = d;
                hit = true;
                break;
            }
        }
        if (!hit) return false;
        if (out.mode & mode::kDir) {
            dir = out.cluster;
            ents = list(dir, out.length);
        } else if (pos < path.size()) {
            return false;
        }
    }
    return true;
}

std::vector<u8> CardFs::read_file(const DirEntry& e) const {
    std::vector<u8> out;
    if (!(e.mode & mode::kFile)) return out;
    u8 buf[kClusterBytes];
    for (u32 c : chain(e.cluster)) {
        if (out.size() >= e.length) break;
        read_cluster(sb_.alloc_start + c, buf);
        const size_t take = std::min<size_t>(kClusterBytes, e.length - out.size());
        out.insert(out.end(), buf, buf + take);
    }
    return out;
}

}  // namespace mc

// --- the card on the wire ----------------------------------------------------------------

bool MemCard::insert(std::vector<u8> image, CardStore* store, std::string* err) {
    if (image.size() != mc::kImageBytes) {
        if (err) *err = "memory card image must be 8,650,752 bytes (16384 pages x 528, raw with ECC)";
        return false;
    }
    image_ = std::move(image);
    store_ = store;
    reset();
    return true;
}

void MemCard::eject() {
    image_.clear();
    image_.shrink_to_fit();
    store_ = nullptr;
    reset();
}

void MemCard::reset() {
    probes_ = 0;
    pages_read_ = pages_written_ = blocks_erased_ = 0;
    term_ = mc::kTermDefault;
    mode_ = kNone;
    key_ = 0;
    page_ = 0;
    off_ = 0;
    std::memset(wbuf_, 0xFF, sizeof wbuf_);
}

void MemCard::emit(u32 offset, u32 bytes) {
    if (store_) store_->store(offset, std::span<const u8>(image_.data() + offset, bytes));
}

void MemCard::reply(std::span<u8> out, u32 id_at, const u8* data, u32 n) const {
    const size_t len = out.size();
    if (id_at < len) out[id_at] = mc::kReplyId;
    for (u32 i = 0; i < n && id_at + 1 + i < len; ++i) out[id_at + 1 + i] = data[i];
    if (len) out[len - 1] = term_;
}

void MemCard::program_page() {
    if (page_ >= mc::kPages) {
        STUB("iop.memcard", "COMMIT to a page past the card (ignored)");
        return;
    }
    u8* p = image_.data() + size_t(page_) * mc::kPageRaw;
    for (u32 i = 0; i < mc::kPageRaw; ++i) p[i] &= wbuf_[i];
    ++pages_written_;
    emit(page_ * mc::kPageRaw, mc::kPageRaw);
}

void MemCard::erase_block() {
    if (page_ >= mc::kPages) {
        STUB("iop.memcard", "ERASE_BLOCK past the card (ignored)");
        return;
    }
    const u32 first = page_ / mc::kPagesPerBlock * mc::kPagesPerBlock;
    std::memset(image_.data() + size_t(first) * mc::kPageRaw, 0xFF, mc::kPagesPerBlock * mc::kPageRaw);
    ++blocks_erased_;
    emit(first * mc::kPageRaw, mc::kPagesPerBlock * mc::kPageRaw);
}

// MagicGate (0xF0, secrman CardAuth.c framing). With the HLE secrman
// (iop_misc.cpp) nothing drives this: SecrAuthCard succeeds without talking
// to the card. A LLE secrman would send, per SecrAuthCard: F3, F7 key, then
// F0 sub-commands 00..14 - reads (01 02 04 0F 11 13: 81 F0 sub, reply 2B
// data[8] xor term), writes (06 07 0B: 81 F0 sub data[8] xor, reply 2B term)
// and 5-byte steps (reply 2B term). The framing is honoured; the data is
// not: the card's IV / nonce / responses need the card keys and the
// MECHACON's side, so a real secrman would reject them (capture request).
void MemCard::auth(std::span<const u8> in, std::span<u8> out) {
    const u8 sub = in.size() > 2 ? in[2] : 0;
    STUB("iop.memcard", "MagicGate 81 F0 exchange (framing only, no card keys)");
    if (out.size() >= 14 && (sub == 0x01 || sub == 0x02 || sub == 0x04 || sub == 0x0F || sub == 0x11 || sub == 0x13)) {
        const u8 zero[9] = {};  // 8 data bytes + their XOR (0)
        reply(out, 3, zero, 9);
    } else if (out.size() >= 14) {
        reply(out, 12, nullptr, 0);
    } else {
        reply(out, 3, nullptr, 0);
    }
}

bool MemCard::exchange(std::span<const u8> in, std::span<u8> out) {
    ++probes_;
    std::memset(out.data(), 0xFF, out.size());
    if (!present()) {
        // An empty slot: nothing drives the line, so every command - mcman's
        // PS2 probe (81 11 / 81 28), its auth reset (81 F3), the PS1 probe
        // (81 52) and the PDA probe (81 58) - goes unanswered. The SIO2 then
        // reports the queued command as missing in RECV1 ((RECV1 & 0xF000)
        // != 0x1000, ps2sdk mcman mcsio2.c) and the reply bytes read as FF.
        // mcman retries each probe 5 times and McDetectCard resolves to a
        // "no card" error (< -9; ps2sdk libmc-common.h sceMcResFailResetAuth
        // -11 / sceMcResFailDetect -12, depending on the mcman version),
        // which libmc returns from mcGetInfo with type sceMcTypeNoCard.
        LOG(sio2, "memcard slot empty: cmd %02x %02x (%zu bytes) unanswered", in.empty() ? 0 : in[0],
            in.size() > 1 ? in[1] : 0, in.size());
        return false;
    }
    // Only 0x81 addresses a memory card (0x01 is a pad). PS1 (52 53 57) and
    // PocketStation (58) commands get no answer from a PS2 card, so mcman's
    // PS1/PDA probes fail and it keeps the card typed PS2. TODO(verify).
    if (in.size() < 2 || in[0] != 0x81) return false;
    const u8 cmd = in[1];
    const size_t len = in.size();
    LOG(sio2, "memcard cmd %02x (%zu bytes) page %u off %u", cmd, len, page_, off_);
    switch (cmd) {
        case 0x11:  // PROBE (mcman_cardchanged: p[3] = term)
        case 0x12:  // ERASE_ACK (mcman_eraseblock's second transfer: p[3] = term)
        case 0x82:  // ERASE_BLOCK
        case 0x81:  // COMMIT (read/write end)
            if (cmd == 0x82 && mode_ == kErase) erase_block();
            if (cmd == 0x81) {
                if (mode_ == kWrite) program_page();
                mode_ = kNone;
                off_ = 0;
            }
            reply(out, 2, nullptr, 0);
            return true;
        case 0x21:  // SET_ERASE_ADDR
        case 0x22:  // SET_WRITE_ADDR
        case 0x23: {  // SET_READ_ADDR: 81 2x page[4] edc, reply at [7], term at [8]
            u32 p = 0;
            for (u32 i = 0; i < 4 && 2 + i < len; ++i) p |= u32(in[2 + i]) << (8 * i);
            if (len > 6 && mc::edc(in.data() + 2, 4) != in[6])
                LOG(sio2, "memcard address EDC mismatch (%02x != %02x)", in[6], mc::edc(in.data() + 2, 4));
            page_ = p;
            off_ = 0;
            mode_ = cmd == 0x21 ? kErase : cmd == 0x22 ? kWrite : kRead;
            if (mode_ == kWrite) std::memset(wbuf_, 0xFF, sizeof wbuf_);
            if (mode_ == kRead) ++pages_read_;
            reply(out, 7, nullptr, 0);
            return true;
        }
        case 0x26: {  // GET_SPECS: 2B(=flags) size[2] block[2] pages[4] edc term
            u8 d[9];
            d[0] = static_cast<u8>(mc::kPageData);
            d[1] = static_cast<u8>(mc::kPageData >> 8);
            d[2] = static_cast<u8>(mc::kPagesPerBlock);
            d[3] = 0;
            for (u32 i = 0; i < 4; ++i) d[4 + i] = static_cast<u8>(mc::kPages >> (8 * i));
            d[8] = mc::edc(d, 8);
            reply(out, 2, d, 9);
            out[2] = mc::kCardFlags;
            return true;
        }
        case 0x27:  // SET_TERMINATOR: 81 27 t, the reply ends with the new t
            if (len > 2) term_ = in[2];
            reply(out, 3, nullptr, 0);
            return true;
        case 0x28:  // GET_TERMINATOR: 2B term term
            reply(out, 2, &term_, 1);
            return true;
        case 0x42: {  // WRITE_DATA: 81 42 n data[n] edc, reply 2B at [n+4], term at [n+5]
            const u32 n = len > 2 ? in[2] : 0;
            for (u32 i = 0; i < n && 3 + i < len; ++i) {
                if (off_ < mc::kPageRaw) wbuf_[off_] = in[3 + i];
                ++off_;
            }
            if (3 + n < len && mc::edc(in.data() + 3, n) != in[3 + n])
                LOG(sio2, "memcard WRITE_DATA EDC mismatch at page %u", page_);
            if (mode_ != kWrite) STUB("iop.memcard", "WRITE_DATA without SET_WRITE_ADDR (buffered, never committed)");
            reply(out, n + 4, nullptr, 0);
            return true;
        }
        case 0x43: {  // READ_DATA: 81 43 n, reply 2B at [3], data [4..4+n), edc, term
            const u32 n = len > 2 ? in[2] : 0;
            u8 d[256 + 1];
            const u8* page = page_ < mc::kPages ? image_.data() + size_t(page_) * mc::kPageRaw : nullptr;
            for (u32 i = 0; i < n; ++i) d[i] = (page && off_ + i < mc::kPageRaw) ? page[off_ + i] : 0xFF;
            d[n] = mc::edc(d, n);
            off_ += n;
            reply(out, 3, d, n + 1);
            return true;
        }
        case 0xBF:  // MODE_BF: older mcman sends 81 BF 55 after SET_TERMINATOR and wants p[4] = term
        case 0xF3:  // AUTH_RESET (mcman_resetauth; secrman card_auth_60 wants [3] = 2B, [4] != 66)
            reply(out, 3, nullptr, 0);
            return true;
        case 0xF7:  // AUTH_KEY_SELECT (psdevwiki: only bits 1..0 of the key byte count)
            if (len > 2) key_ = in[2] & 3u;
            reply(out, 3, nullptr, 0);
            return true;
        case 0xF0: auth(in, out); return true;
        case 0x52:
        case 0x53:
        case 0x57:
        case 0x58: return false;
        default:
            STUB("iop.memcard", "unknown 81 xx card command (acknowledged)");
            reply(out, len >= 2 ? static_cast<u32>(len - 2) : 0, nullptr, 0);
            return true;
    }
}

void MemCard::serialize(Stream& s) {
    if (!present()) {
        if (s.section_begin("MCRD", 1)) {
            s.value(probes_);
            s.section_end();
        }
        return;
    }
    if (s.section_begin("MCRD", 2)) {
        s.value(probes_);
        s.value(pages_read_);
        s.value(pages_written_);
        s.value(blocks_erased_);
        s.value(term_);
        s.value(mode_);
        s.value(key_);
        s.value(page_);
        s.value(off_);
        s.blob(wbuf_, sizeof wbuf_);
        s.blob(image_.data(), image_.size());
        s.section_end();
        // The loaded image is now the card; keep the host file identical.
        if (s.loading() && s.ok()) emit(0, mc::kImageBytes);
    }
}

}  // namespace ps2::iop
