// Card file-system writes for the GUI's 05 Memory cards (M11): checking a
// whole image, counting free space, deleting a save and copying one between
// two images - on an image file that is NOT inserted in a running Machine
// (the frontend refuses while a game owns the card). The emulation never
// calls this; the guest's own mcman (LLE) writes cards through the SIO2
// protocol in memcard.h.
//
// What a save looks like (read back from cards written by the games' own
// mcman, runs/laneM and runs/laneK2): a root entry, mode 0x8427, `length`
// = the folder's entry count, `cluster` = its first directory cluster; in
// the folder, "." (mode 0x8427, cluster = the parent's directory cluster,
// dir_entry = the folder's index in the parent) and ".." (mode 0x8427,
// cluster 0, dir_entry 0), then one entry per file (mode 0x8497 for a
// plain file). Two entries per cluster; an unused slot stays erased
// (0xFF). The root's "." length counts every slot ever used; a deleted
// entry only loses its 0x8000 "exists" bit and its clusters go back to the
// FAT as free (0x7FFFFFFF).
#pragma once
#include <span>
#include <string>
#include <vector>

#include "iop/memcard.h"

namespace ps2::iop::mc {

struct CheckResult {
    bool superblock = false;  ///< an 8 MB PS2 superblock
    u32 programmed = 0;       ///< pages whose spare is not erased
    u32 corrected = 0;        ///< chunks with one bad bit (data or ECC)
    u32 uncorrectable = 0;    ///< chunks ECC cannot repair
    std::vector<u32> bad_pages;
};
/// ECC over every programmed page (`ps2emu mc check`); the image is not
/// changed.
CheckResult check_image(std::span<const u8> image);

/// Allocatable clusters not in use (1 KB each).
u32 free_clusters(const CardFs& fs);

class CardWriter {
public:
    /// `image` must be a formatted 8 MB card (CardFs::ok); it is changed in
    /// place and ECC is rewritten for every page touched.
    explicit CardWriter(std::vector<u8>& image);
    bool ok() const { return ok_; }

    /// Removes the root folder `name` and its files.
    bool delete_save(const std::string& name, std::string* err);
    /// Copies the root folder `name` of `src` (another card image) here.
    /// Fails, leaving this image unchanged, if a folder of that name exists
    /// or there is not enough free space.
    bool copy_save(std::span<const u8> src, const std::string& name, std::string* err);

    struct File {
        std::string name;
        std::vector<u8> data;
    };
    /// Creates the root folder `name` holding `files` (plain files, mode
    /// 0x8497), every entry stamped `when`. Same failure rules as copy_save.
    bool create_save(const std::string& name, const std::vector<File>& files, const DateTime& when, std::string* err);

private:
    std::vector<u8>& img_;
    Superblock sb_;
    bool ok_ = false;
    std::vector<u32> fat_;           // every FAT entry, relative cluster -> value
    std::vector<u32> fat_clusters_;  // absolute cluster of each FAT cluster

    void read(u32 abs, u8* out) const;
    void write(u32 abs, const u8* data);
    void flush_fat();
    std::vector<u32> chain(u32 rel) const;
    bool alloc(u32 n, std::vector<u32>& out);
    void link(const std::vector<u32>& rels);
    void free_chain(u32 rel);
    /// Directory entry `i` of the directory starting at `rel`, and where it is.
    bool entry_at(u32 rel, u32 i, u32& abs, u32& offset) const;
    bool find_root(const std::string& name, u32& index, DirEntry& e) const;
    /// Writes a folder (`dir` its root entry, `ents` its entries, `data` each
    /// file entry's bytes) into a free root slot.
    bool put_folder(DirEntry dir, std::vector<DirEntry> ents, const std::vector<std::vector<u8>>& data,
                    std::string* err);
};

}  // namespace ps2::iop::mc
