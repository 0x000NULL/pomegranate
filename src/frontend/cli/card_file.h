// Memory card files for the frontends (M8): `--mc1/--mc2 FILE` on run,
// bench and play. The file is the raw 8 MB + ECC card (iop/memcard.h, the
// image mymc reads); the card writes every change straight through to it.
// Frontend-only: the core never touches the file system.
#pragma once
#include <cstdio>
#include <memory>
#include <span>
#include <string>
#include <vector>

#include "common/types.h"
#include "iop/memcard.h"

namespace ps2 {
class Machine;
}

namespace ps2::cli {

class CardFile final : public iop::CardStore {
public:
    CardFile() = default;
    CardFile(const CardFile&) = delete;
    CardFile& operator=(const CardFile&) = delete;
    ~CardFile() override;
    /// Open `path` read/write and read the whole image. A missing file is
    /// created as a freshly formatted card (`created` set).
    bool open(const std::string& path, std::vector<u8>& image, bool& created, std::string* err);
    void store(u32 offset, std::span<const u8> bytes) override;
    const std::string& path() const { return path_; }

private:
    FILE* f_ = nullptr;
    std::string path_;
    bool failed_ = false;
};

/// Insert the card file `path` into `slot` (0/1) of `m`; `holder` keeps the
/// file open for the machine's lifetime. `quiet` suppresses the "created"
/// note on stderr.
bool attach_card(Machine& m, unsigned slot, const std::string& path, std::unique_ptr<CardFile>& holder, bool quiet,
                 std::string* err);

/// True when both paths name the same card file (or would, once created):
/// two slots writing one file through two images corrupt it.
bool same_card_file(const std::string& a, const std::string& b);

/// attach_card for both slots (an empty path leaves the slot empty); false,
/// with nothing attached, when both name the same file.
bool attach_cards(Machine& m, const std::string (&paths)[2], std::unique_ptr<CardFile> (&holders)[2], bool quiet,
                  std::string* err);

}  // namespace ps2::cli
