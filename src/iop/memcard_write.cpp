#include "iop/memcard_write.h"

#include <algorithm>
#include <cstring>

namespace ps2::iop::mc {

namespace {

u32 get32(const u8* p) { return u32(p[0]) | u32(p[1]) << 8 | u32(p[2]) << 16 | u32(p[3]) << 24; }
void put32(u8* p, u32 v) {
    p[0] = u8(v), p[1] = u8(v >> 8), p[2] = u8(v >> 16), p[3] = u8(v >> 24);
}

constexpr u32 kPerCluster = kClusterBytes / kEntryBytes;  // 2 entries

}  // namespace

CheckResult check_image(std::span<const u8> image) {
    CheckResult r;
    if (image.size() != kImageBytes) return r;
    r.superblock = CardFs(image).ok();
    std::vector<u8> page(kPageRaw);
    for (u32 p = 0; p < kPages; ++p) {
        const u8* src = image.data() + size_t(p) * kPageRaw;
        // mcman McReadPage: a spare ending in the erased value is an erased page.
        if (src[kPageRaw - 1] == 0xFF) continue;
        ++r.programmed;
        std::memcpy(page.data(), src, kPageRaw);
        bool bad = false;
        for (u32 k = 0; k < 4; ++k) {
            const int c = chunk_correct(page.data() + 128 * k, page.data() + kPageData + 3 * k);
            if (c == -1 || c == -2) ++r.corrected;
            if (c == -3) ++r.uncorrectable, bad = true;
        }
        if (bad) r.bad_pages.push_back(p);
    }
    return r;
}

u32 free_clusters(const CardFs& fs) {
    if (!fs.ok()) return 0;
    u32 n = 0;
    for (u32 rel = 0; rel < fs.super().alloc_end; ++rel)
        if (!(fs.fat(rel) & kFatUsed)) ++n;
    return n;
}

CardWriter::CardWriter(std::vector<u8>& image) : img_(image) {
    const CardFs fs(image);
    if (!fs.ok()) return;
    sb_ = fs.super();
    // Every cluster index below is alloc_start + rel with rel < alloc_end:
    // both, and the root's cluster, must lie on the card.
    if (sb_.alloc_end > kClusters - sb_.alloc_start || sb_.rootdir_cluster >= sb_.alloc_end) return;
    // The FAT through the first indirect cluster (an 8 MB card needs 32 FAT
    // clusters, all listed in ifc_list[0]).
    u8 ifc[kClusterBytes];
    read(sb_.ifc_list[0], ifc);
    const u32 n = (kClusters + kFatPerCluster - 1) / kFatPerCluster;
    fat_.assign(size_t(n) * kFatPerCluster, kFatFree);
    u8 cl[kClusterBytes];
    for (u32 j = 0; j < n; ++j) {
        const u32 abs = get32(ifc + 4 * j);
        if (abs >= kClusters) return;
        fat_clusters_.push_back(abs);
        read(abs, cl);
        for (u32 k = 0; k < kFatPerCluster; ++k) fat_[size_t(j) * kFatPerCluster + k] = get32(cl + 4 * k);
    }
    ok_ = true;
}

void CardWriter::read(u32 abs, u8* out) const {
    for (u32 k = 0; k < kPagesPerCluster; ++k)
        std::memcpy(out + k * kPageData, img_.data() + size_t(abs * kPagesPerCluster + k) * kPageRaw, kPageData);
}

void CardWriter::write(u32 abs, const u8* data) {
    for (u32 k = 0; k < kPagesPerCluster; ++k) {
        u8* page = img_.data() + size_t(abs * kPagesPerCluster + k) * kPageRaw;
        std::memcpy(page, data + k * kPageData, kPageData);
        page_spare(page, page + kPageData);
    }
}

void CardWriter::flush_fat() {
    u8 cl[kClusterBytes], now[kClusterBytes];
    for (size_t j = 0; j < fat_clusters_.size(); ++j) {
        for (u32 k = 0; k < kFatPerCluster; ++k) put32(cl + 4 * k, fat_[j * kFatPerCluster + k]);
        read(fat_clusters_[j], now);
        if (std::memcmp(cl, now, sizeof cl) != 0) write(fat_clusters_[j], cl);
    }
}

std::vector<u32> CardWriter::chain(u32 rel) const {
    std::vector<u32> out;
    while (rel < sb_.alloc_end && out.size() < kClusters) {
        out.push_back(rel);
        const u32 e = fat_[rel];
        if (!(e & kFatUsed) || (e & kFatNext) == kFatNext) break;
        rel = e & kFatNext;
    }
    return out;
}

bool CardWriter::alloc(u32 n, std::vector<u32>& out) {
    out.clear();
    for (u32 rel = 0; rel < sb_.alloc_end && out.size() < n; ++rel)
        if (!(fat_[rel] & kFatUsed)) out.push_back(rel);
    if (out.size() < n) return false;
    link(out);
    return true;
}

void CardWriter::link(const std::vector<u32>& rels) {
    for (size_t i = 0; i < rels.size(); ++i)
        fat_[rels[i]] = i + 1 < rels.size() ? (kFatUsed | rels[i + 1]) : kFatEnd;
}

void CardWriter::free_chain(u32 rel) {
    for (u32 c : chain(rel)) fat_[c] = kFatFree;
}

bool CardWriter::entry_at(u32 rel, u32 i, u32& abs, u32& offset) const {
    const std::vector<u32> cl = chain(rel);
    if (i / kPerCluster >= cl.size()) return false;
    abs = sb_.alloc_start + cl[i / kPerCluster];
    offset = (i % kPerCluster) * kEntryBytes;
    return true;
}

bool CardWriter::find_root(const std::string& name, u32& index, DirEntry& e) const {
    const CardFs fs(img_);
    const std::vector<DirEntry> root = fs.list(sb_.rootdir_cluster);
    for (u32 i = 2; i < root.size(); ++i)
        if ((root[i].mode & mode::kExists) && root[i].name == name) {
            index = i;
            e = root[i];
            return true;
        }
    return false;
}

bool CardWriter::delete_save(const std::string& name, std::string* err) {
    if (!ok_) {
        if (err) *err = "not a formatted card";
        return false;
    }
    u32 index = 0;
    DirEntry dir;
    if (!find_root(name, index, dir)) {
        if (err) *err = "no save named " + name;
        return false;
    }
    const CardFs fs(img_);
    for (const DirEntry& f : fs.list(dir.cluster, dir.length))
        if ((f.mode & mode::kExists) && (f.mode & mode::kFile) && f.length > 0) free_chain(f.cluster);
    free_chain(dir.cluster);
    u32 abs = 0, off = 0;
    if (!entry_at(sb_.rootdir_cluster, index, abs, off)) {
        if (err) *err = "root directory chain is short";
        return false;
    }
    u8 cl[kClusterBytes];
    read(abs, cl);
    dir.mode = u16(dir.mode & ~mode::kExists);
    dir.encode(cl + off);
    write(abs, cl);
    flush_fat();
    return true;
}

bool CardWriter::copy_save(std::span<const u8> src, const std::string& name, std::string* err) {
    auto fail = [&](const std::string& why) {
        if (err) *err = why;
        return false;
    };
    if (!ok_) return fail("not a formatted card");
    const CardFs from(src);
    if (!from.ok()) return fail("the source is not a formatted card");
    DirEntry dir;
    bool found = false;
    const std::vector<DirEntry> sroot = from.list(from.super().rootdir_cluster);
    for (u32 i = 2; i < sroot.size(); ++i)
        if ((sroot[i].mode & mode::kExists) && (sroot[i].mode & mode::kDir) && sroot[i].name == name) {
            dir = sroot[i];
            found = true;
        }
    if (!found) return fail("no save named " + name + " on the source card");
    std::vector<DirEntry> ents = from.list(dir.cluster, dir.length);
    std::vector<std::vector<u8>> data(ents.size());
    for (size_t i = 0; i < ents.size(); ++i)
        if ((ents[i].mode & mode::kExists) && (ents[i].mode & mode::kFile)) data[i] = from.read_file(ents[i]);
    return put_folder(dir, std::move(ents), data, err);
}

bool CardWriter::create_save(const std::string& name, const std::vector<File>& files, const DateTime& when,
                             std::string* err) {
    if (!ok_) {
        if (err) *err = "not a formatted card";
        return false;
    }
    // The conventions of a game-written save (memcard_write.h).
    DirEntry dir;
    dir.mode = mode::kRootDot;  // 0x8427: exists, directory, read/write/exec
    dir.length = u32(files.size() + 2);
    dir.created = dir.modified = when;
    dir.name = name;
    std::vector<DirEntry> ents(2);
    ents[0].mode = ents[1].mode = mode::kRootDot;
    ents[0].created = ents[0].modified = ents[1].created = ents[1].modified = when;
    ents[0].name = ".";
    ents[1].name = "..";
    std::vector<std::vector<u8>> data(2);
    for (const File& f : files) {
        DirEntry e;
        e.mode = 0x8497;  // exists, 0x0400, 0x0080, file, exec/write/read: what games write
        e.length = u32(f.data.size());
        e.created = e.modified = when;
        e.name = f.name;
        ents.push_back(e);
        data.push_back(f.data);
    }
    return put_folder(dir, std::move(ents), data, err);
}

bool CardWriter::put_folder(DirEntry dir, std::vector<DirEntry> ents, const std::vector<std::vector<u8>>& data,
                            std::string* err) {
    auto fail = [&](const std::string& why) {
        if (err) *err = why;
        return false;
    };
    u32 dummy = 0;
    DirEntry existing;
    if (find_root(dir.name, dummy, existing)) return fail(dir.name + " is already on this card");

    // Work on a copy so a failure leaves the image as it was.
    const std::vector<u8> undo = img_;
    const std::vector<u32> fat_undo = fat_;
    auto rollback = [&](const std::string& why) {
        img_ = undo;
        fat_ = fat_undo;
        return fail(why);
    };

    // The root slot: the first deleted one, else a new one at the end.
    const CardFs to(img_);
    std::vector<DirEntry> root = to.list(sb_.rootdir_cluster);
    if (root.empty()) return fail("no root directory");
    u32 index = u32(root.size());
    for (u32 i = 2; i < root.size(); ++i)
        if (!(root[i].mode & mode::kExists)) {
            index = i;
            break;
        }
    if (index == root.size()) {
        std::vector<u32> rc = chain(sb_.rootdir_cluster);
        if (index / kPerCluster >= rc.size()) {
            std::vector<u32> more;
            if (!alloc(1, more)) return rollback("the card is full");
            fat_[rc.back()] = kFatUsed | more[0];
            u8 blank[kClusterBytes];
            std::memset(blank, 0xFF, sizeof blank);
            write(sb_.alloc_start + more[0], blank);
        }
        // The root "." counts the new slot.
        root[0].length = index + 1;
        u8 cl[kClusterBytes];
        const u32 abs0 = sb_.alloc_start + sb_.rootdir_cluster;
        read(abs0, cl);
        root[0].encode(cl);
        write(abs0, cl);
    }

    // The folder's own clusters, then each file's.
    std::vector<u32> dir_cl;
    if (!alloc((u32(ents.size()) + kPerCluster - 1) / kPerCluster, dir_cl)) return rollback("not enough free space");
    for (size_t i = 0; i < ents.size(); ++i) {
        DirEntry& e = ents[i];
        if (!(e.mode & mode::kExists) || !(e.mode & mode::kFile)) continue;
        const std::vector<u8>& d = data[i];
        const u32 n = (u32(d.size()) + kClusterBytes - 1) / kClusterBytes;
        if (n == 0) {
            // TODO(verify): the cluster mcman records for an empty file.
            e.cluster = kFatFree;
            continue;
        }
        std::vector<u32> fc;
        if (!alloc(n, fc)) return rollback("not enough free space");
        e.cluster = fc[0];
        u8 cl[kClusterBytes];
        for (u32 k = 0; k < n; ++k) {
            std::memset(cl, 0xFF, sizeof cl);
            const size_t at = size_t(k) * kClusterBytes;
            std::memcpy(cl, d.data() + at, std::min<size_t>(kClusterBytes, d.size() - at));
            write(sb_.alloc_start + fc[k], cl);
        }
    }
    if (ents.size() >= 2) {
        ents[0].cluster = sb_.rootdir_cluster;  // "." -> the parent and the folder's index there
        ents[0].dir_entry = index;
        ents[1].cluster = 0;
        ents[1].dir_entry = 0;
    }
    for (size_t c = 0; c < dir_cl.size(); ++c) {
        u8 cl[kClusterBytes];
        std::memset(cl, 0xFF, sizeof cl);
        for (u32 k = 0; k < kPerCluster; ++k) {
            const size_t i = c * kPerCluster + k;
            if (i < ents.size()) ents[i].encode(cl + k * kEntryBytes);
        }
        write(sb_.alloc_start + dir_cl[c], cl);
    }

    // The root entry.
    dir.cluster = dir_cl[0];
    dir.length = u32(ents.size());
    u32 abs = 0, off = 0;
    if (!entry_at(sb_.rootdir_cluster, index, abs, off)) return rollback("root directory chain is short");
    u8 cl[kClusterBytes];
    read(abs, cl);
    dir.encode(cl + off);
    write(abs, cl);
    flush_fat();
    return true;
}

}  // namespace ps2::iop::mc
