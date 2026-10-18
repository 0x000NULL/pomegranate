// PS2 memory card (M8, lane M): the card in SIO2 port 2/3 (slot 0/1) as a
// dumb 528-byte-page flash store behind the 0x81-prefixed command set, plus
// the on-disk structures of the standard card image.
//
// Image: the raw card, 16,384 pages x (512 data + 16 spare) = 8,650,752
// bytes, page p at offset p * 528 (psdevwiki "Memory Card" capture: 1024
// blocks x 16 pages x 528 bytes). This is the layout mymc and other card
// tools read; there is no private header. A formatted card holds, in the
// order ps2sdk mcman_format2 (ps2mc_fio.c) lays it out on an 8 MB card:
//   cluster 0 (page 0)   superblock (Superblock below)
//   cluster 8            the indirect FAT cluster (ifc_list[0])
//   clusters 9..40       the FAT (8192 u32 entries)
//   cluster 41           alloc_start: the root directory ("." and "..")
//   block 1022 / 1023    backup blocks bblock2 / bblock1 (erased)
// everything else erased (0xFF data and spare).
//
// ECC (psdevwiki; ps2sdk mcman McDataChecksum): each 128-byte chunk of a
// page gets 3 bytes - column parity (even groups low nibble, odd groups high
// nibble), then the even and odd line parity of the byte index - stored
// inverted; the 4 chunks' 12 bytes lead the page's 16-byte spare. The card
// never computes ECC: mcman computes it and writes it with the page.
//
// Protocol (determined from how the console's mcman drives the card, and ps2sdk
// iop/memorycard/mcman mcsio2.c + iop/security/secrman CardAuth.c; our own
// command names): every command is `81 cmd params...` padded to the length
// the driver queued. The card answers 0x2B once it has taken the command's
// parameters, then the command's reply data, then the terminator byte as
// the exchange's last byte. The terminator is the card's "ready" code: 0x55
// until SET_TERMINATOR changes it (older mcman sets 0x55, later mcman 0x5A,
// and both then compare every reply's last byte against it). 0x66 there is
// mcman's "failed" code and is never sent here (TODO(verify): which
// conditions make a real card answer 0x66).
//
//   cmd  len   params             reply (after the 0x2B)
//   11   4     -                  term                          PROBE
//   12   4     -                  term                          ERASE_ACK
//   21   9     page[4] edc        term                          SET_ERASE_ADDR
//   22   9     page[4] edc        term                          SET_WRITE_ADDR
//   23   9     page[4] edc        term                          SET_READ_ADDR
//   26   13    -                  specs[8] edc term             GET_SPECS
//   27   5     t                  term (the new one)            SET_TERMINATOR
//   28   5     -                  term_value term               GET_TERMINATOR
//   42   n+6   n data[n] edc      term                          WRITE_DATA
//   43   n+6   n                  data[n] edc term              READ_DATA
//   81   4     -                  term                          COMMIT (read/write end)
//   82   4     -                  term                          ERASE_BLOCK
//   bf   5     x                  term                          MODE_BF (unknown, acknowledged)
//   f3   5     -                  term                          AUTH_RESET
//   f7   5     key                term                          AUTH_KEY_SELECT
//   f0   5/14  sub [data[8] edc]  [data[8] edc] term            AUTH (MagicGate, see memcard.cpp)
// GET_SPECS: the 0x2B that leads the reply doubles as the card-flags byte
// mcman stores (p[2]); then page size 512 (u16), pages per block 16 (u16),
// page count 16384 (u32), EDC = XOR of those 8 bytes. PS1 (0x52/0x53/0x57)
// and PocketStation (0x58) commands are not answered: this is a PS2 card.
//
// Page access: SET_*_ADDR latches a page and rewinds the page buffer;
// READ_DATA streams the page (512 data bytes, then the 16 spare bytes);
// WRITE_DATA fills the buffer at the same offsets; COMMIT programs the
// buffered bytes into the page; ERASE_BLOCK sets the latched page's 16-page
// block to 0xFF. Programming ANDs (NAND flash only clears bits; mcman always
// erases a block before writing it) - TODO(verify).
//
// Host file: the core never touches the file system. A CardStore (the
// frontend's file, or nothing for an in-memory card) receives every changed
// byte range as it changes (write-through). Save states carry the whole
// image; loading one rewrites the store with it.
#pragma once
#include <span>
#include <string>
#include <vector>

#include "common/types.h"
#include "iop/sio2_peripheral.h"

namespace ps2::iop {

namespace mc {

inline constexpr u32 kPageData = 512;
inline constexpr u32 kPageSpare = 16;
inline constexpr u32 kPageRaw = kPageData + kPageSpare;  // 528
inline constexpr u32 kPagesPerBlock = 16;
inline constexpr u32 kPages = 16384;
inline constexpr u32 kBlocks = kPages / kPagesPerBlock;  // 1024
inline constexpr u32 kImageBytes = kPages * kPageRaw;    // 8,650,752
inline constexpr u32 kPagesPerCluster = 2;
inline constexpr u32 kClusterBytes = kPageData * kPagesPerCluster;  // 1024
inline constexpr u32 kClusters = kPages / kPagesPerCluster;         // 8192
inline constexpr u32 kClustersPerBlock = kPagesPerBlock / kPagesPerCluster;
inline constexpr u32 kFatPerCluster = kClusterBytes / 4;  // 256
inline constexpr u32 kEntryBytes = 512;                   // one directory entry
/// GET_SPECS flags / the reply's ID byte: CF_USE_ECC 0x01 | 0x02 | CF_BAD_BLOCK
/// 0x08 | 0x20 (ps2sdk mcman-internal.h names 0x01/0x08/0x10; xfromman
/// reports a flash card as 0x22 | CF_BAD_BLOCK | CF_USE_ECC). TODO(verify):
/// 0x02 / 0x20 are unnamed.
inline constexpr u8 kCardFlags = 0x2B;
inline constexpr u8 kReplyId = 0x2B;
inline constexpr u8 kTermDefault = 0x55;  ///< ps2tek "SIO2 PS2 Memcards", 11h: "The terminator defaults to 55h on reset"
inline constexpr u8 kTermFailed = 0x66;   ///< mcman / secrman "failed"

/// FAT entry values (ps2sdk mcman_format2): bit 31 = in use, the low 31 bits
/// the next cluster (relative to alloc_start), 0x7FFFFFFF = end of chain.
inline constexpr u32 kFatEnd = 0xFFFFFFFFu;   ///< in use, last cluster
inline constexpr u32 kFatFree = 0x7FFFFFFFu;  ///< free
inline constexpr u32 kFatBad = 0xFFFFFFFDu;   ///< bad cluster (mcman marks, never allocates)
inline constexpr u32 kFatUsed = 0x80000000u;
inline constexpr u32 kFatNext = 0x7FFFFFFFu;

/// Directory entry mode bits (ps2sdk libmc-common.h sceMcFileAttr*).
namespace mode {
inline constexpr u16 kRead = 0x0001, kWrite = 0x0002, kExec = 0x0004, kProtect = 0x0008;
inline constexpr u16 kFile = 0x0010, kDir = 0x0020, kPocketStation = 0x0800;
inline constexpr u16 k0400 = 0x0400, kHidden = 0x2000, kExists = 0x8000;
inline constexpr u16 kRootDot = 0x8427;     ///< "." of the root (McCreateDirentry)
inline constexpr u16 kRootDotDot = 0xA426;  ///< ".." of the root
}  // namespace mode

/// XOR of `n` bytes: the EDC byte of every data-carrying command (ps2sdk
/// mcman_calcEDC, secrman calculate_sio2_buffer_checksum).
u8 edc(const u8* p, size_t n);

/// ECC of one 128-byte chunk (3 bytes, see the header comment).
void chunk_ecc(const u8* data128, u8 ecc[3]);
/// The 16-byte spare of a programmed page: 4 x chunk_ecc, then 4 zero bytes
/// (mcman clears its 32-byte ECC buffer before filling it).
void page_spare(const u8* data512, u8* spare16);
/// Check `data128` against a stored ECC and repair a single flipped bit.
/// 0 = clean, -1 = one data bit corrected (data128 fixed), -2 = the ECC
/// itself has one bad bit (data fine), -3 = uncorrectable. These are ps2sdk
/// mcman_correctdata's result codes.
int chunk_correct(u8* data128, const u8 ecc[3]);

/// sceMcStDateTime (ps2sdk libmc-common.h): 8 bytes.
struct DateTime {
    u8 resv = 0, sec = 0, min = 0, hour = 0, day = 1, month = 1;
    u16 year = 2000;
    bool operator==(const DateTime&) const = default;
};
/// The timestamp `mc create` writes (the core never reads a clock).
inline constexpr DateTime kFormatTime{};

/// The superblock (page 0), field offsets per the psdevwiki capture (0x000
/// magic .. 0x151 card_flags) and ps2sdk MCDevInfo for the mcman-private
/// tail mcman_format2 copies to the card (0x154..0x17F).
struct Superblock {
    std::string magic = "Sony PS2 Memory Card Format ";  ///< 0x000, 28 bytes
    std::string version = "1.2.0.0";                     ///< 0x01C, 12 bytes
    u16 page_len = kPageData;                            ///< 0x028
    u16 pages_per_cluster = kPagesPerCluster;            ///< 0x02A
    u16 pages_per_block = kPagesPerBlock;                ///< 0x02C
    u16 unused = 0xFF00;                                 ///< 0x02E
    u32 clusters_total = kClusters;                      ///< 0x030
    u32 alloc_start = 41;                                ///< 0x034
    u32 alloc_end = 8135;                                ///< 0x038 (relative to alloc_start)
    u32 rootdir_cluster = 0;                             ///< 0x03C (relative)
    u32 backup_block1 = 1023;                            ///< 0x040
    u32 backup_block2 = 1022;                            ///< 0x044
    u32 ifc_list[32]{8};                                 ///< 0x050
    s32 bad_block_list[32];                              ///< 0x0D0 (-1 = none)
    u8 card_type = 2;                                    ///< 0x150 (2 = PS2)
    u8 card_flags = kCardFlags;                          ///< 0x151
    // mcman's tail (MCDevInfo 0x154..0x17F), as mcman_format2 writes it.
    u32 cluster_size = kClusterBytes;                    ///< 0x154
    u32 fat_per_cluster = kFatPerCluster;                ///< 0x158
    u32 clusters_per_block = kClustersPerBlock;          ///< 0x15C
    s32 cardform = -1;                                   ///< 0x160 (mcman's "formatting" mark at copy time)
    u32 rootdir_cluster2 = 0;                            ///< 0x164
    u32 unknown1 = 0, unknown2 = 0;                      ///< 0x168, 0x16C
    u32 max_allocatable_clusters = 8001;                 ///< 0x170
    u32 unknown3 = 0, unknown4 = 0;                      ///< 0x174, 0x178
    s32 unknown5 = -1;                                   ///< 0x17C

    Superblock();
    static constexpr u32 kBytes = 0x180;
    /// Write the kBytes-byte record at `p` (the rest of the page is untouched).
    void encode(u8* p) const;
    static Superblock decode(const u8* p);
};

/// One directory entry (ps2sdk libmc-common.h McFsEntry, 512 bytes).
struct DirEntry {
    u16 mode = 0;
    u32 length = 0;  ///< bytes (file) or entries (directory)
    DateTime created{};
    u32 cluster = 0;    ///< first cluster, relative to alloc_start
    u32 dir_entry = 0;  ///< "." of a subdirectory: its index in the parent
    DateTime modified{};
    u32 attr = 0;
    std::string name;  ///< up to 31 chars
    void encode(u8* p) const;
    static DirEntry decode(const u8* p);
};

/// A freshly formatted card image (kImageBytes), byte-for-byte the layout
/// above, timestamps kFormatTime.
std::vector<u8> format_image();

/// Read-only view of a card image's file system (tests, `ps2emu mc ls`).
/// Follows the superblock's ifc_list -> FAT -> clusters; ECC is not applied.
class CardFs {
public:
    explicit CardFs(std::span<const u8> image);
    /// Superblock magic and geometry match an 8 MB PS2 card.
    bool ok() const { return ok_; }
    const Superblock& super() const { return sb_; }
    /// Page p's data (512 bytes) / spare (16 bytes).
    const u8* page(u32 p) const { return img_.data() + size_t(p) * kPageRaw; }
    const u8* spare(u32 p) const { return page(p) + kPageData; }
    /// Copy absolute cluster `c` (1024 bytes).
    void read_cluster(u32 c, u8* out) const;
    /// FAT entry for relative cluster `rel` (through the indirect FAT).
    u32 fat(u32 rel) const;
    /// The cluster chain from `rel` (relative clusters, capped at the card).
    std::vector<u32> chain(u32 rel) const;
    /// Entries of the directory whose "." lives at relative cluster `rel`.
    /// `count` is the entry count from the parent's entry for it; 0 takes
    /// it from "." (only the root's "." carries it: mcman's McCreateDirentry
    /// leaves a subdirectory's "." length at 0).
    std::vector<DirEntry> list(u32 rel, u32 count = 0) const;
    /// Resolve "/a/b" from the root; false if absent.
    bool find(const std::string& path, DirEntry& out) const;
    /// A file's bytes.
    std::vector<u8> read_file(const DirEntry& e) const;

private:
    std::span<const u8> img_;
    Superblock sb_;
    bool ok_ = false;
};

}  // namespace mc

/// Where a card's changed bytes go (the frontend's file). `offset` is into
/// the raw image.
class CardStore {
public:
    virtual ~CardStore() = default;
    virtual void store(u32 offset, std::span<const u8> bytes) = 0;
};

class MemCard final : public Sio2Peripheral {
public:
    /// Insert a raw image (must be mc::kImageBytes). `store` may be null (an
    /// in-memory card) and must outlive the card. False if the size is wrong.
    bool insert(std::vector<u8> image, CardStore* store, std::string* err);
    void eject();
    bool present() const { return !image_.empty(); }
    std::span<const u8> image() const { return image_; }
    /// Writes the whole image to the store: after a save state's card
    /// replaced it, and only once the whole state has loaded.
    void flush() { if (present()) emit(0, mc::kImageBytes); }

    bool exchange(std::span<const u8> in, std::span<u8> out) override;
    /// Power-on protocol state (terminator, latched page); the inserted
    /// image stays.
    void reset() override;
    /// Empty slot: "MCRD" v1 (probes, exactly the M6 bytes); card: "MCRD" v2
    /// with the protocol state and the whole image.
    void serialize(Stream& s) override;

    /// Commands that reached this slot (answered or not).
    u64 probes() const { return probes_; }
    u64 pages_read() const { return pages_read_; }
    u64 pages_written() const { return pages_written_; }
    u64 blocks_erased() const { return blocks_erased_; }
    u8 terminator() const { return term_; }

private:
    enum : u8 { kNone = 0, kErase = 1, kWrite = 2, kRead = 3 };
    /// The reply ID byte, `n` data bytes from `data` (may be null), and the
    /// terminator, placed so that the terminator is the exchange's last byte.
    void reply(std::span<u8> out, u32 id_at, const u8* data, u32 n) const;
    void auth(std::span<const u8> in, std::span<u8> out);
    void program_page();
    void erase_block();
    void emit(u32 offset, u32 bytes);

    std::vector<u8> image_;
    CardStore* store_ = nullptr;
    u64 probes_ = 0;
    u64 pages_read_ = 0, pages_written_ = 0, blocks_erased_ = 0;
    u8 term_ = mc::kTermDefault;
    u8 mode_ = kNone;
    u8 key_ = 0;  ///< AUTH_KEY_SELECT argument (bits 1..0, psdevwiki)
    u32 page_ = 0;
    u32 off_ = 0;
    u8 wbuf_[mc::kPageRaw]{};
};

}  // namespace ps2::iop
