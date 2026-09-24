// Executable memory for the EE block JIT (M7, lane J): one fixed arena,
// filled front to back, W^X at page granularity. Code is written by
// copying finished bytes in while the touched pages are read/write and then
// flipping them back to read/execute (mmap + mprotect on POSIX,
// VirtualAlloc + VirtualProtect on Windows). No page is ever writable and
// executable at the same time. The arena is only ever reset as a whole.
#pragma once
#include <cstddef>

#include "common/types.h"

namespace ps2::ee::jit {

class ExecArena {
public:
    ExecArena() = default;
    ~ExecArena();
    ExecArena(const ExecArena&) = delete;
    ExecArena& operator=(const ExecArena&) = delete;

    /// Reserves `bytes` (rounded up to pages) on first use. False if the
    /// host refuses executable memory (the JIT then stays off).
    bool init(size_t bytes);
    bool ready() const { return base_ != nullptr; }
    const u8* base() const { return base_; }

    /// Copies `n` bytes of code in and returns where they landed (16-byte
    /// aligned), or null when the arena is full (the caller resets it).
    const u8* put(const u8* src, size_t n);
    /// Where the next put() will place its code (null if the arena is not
    /// ready), so code can be linked against its final address first.
    const u8* next() const { return base_ ? base_ + ((used_ + 15u) & ~static_cast<size_t>(15u)) : nullptr; }
    /// Forget every block but keep the first `keep` bytes (shared stubs).
    void reset_to(size_t keep) { used_ = keep; }
    /// Forget every block (the caller drops every pointer it handed out).
    void reset() { used_ = 0; }
    size_t used() const { return used_; }
    size_t capacity() const { return size_; }

private:
    bool protect(size_t off, size_t n, bool writable);

    u8* base_ = nullptr;
    size_t size_ = 0;
    size_t used_ = 0;
    size_t page_ = 4096;
};

}  // namespace ps2::ee::jit
