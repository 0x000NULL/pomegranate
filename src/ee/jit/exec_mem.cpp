#include "ee/jit/exec_mem.h"

#include <cstring>

#if defined(_WIN32)
#include <windows.h>
#else
#include <sys/mman.h>
#include <unistd.h>
#endif

namespace ps2::ee::jit {

ExecArena::~ExecArena() {
    if (!base_) return;
#if defined(_WIN32)
    VirtualFree(base_, 0, MEM_RELEASE);
#else
    munmap(base_, size_);
#endif
}

bool ExecArena::init(size_t bytes) {
    if (base_) return true;
#if defined(_WIN32)
    SYSTEM_INFO si;
    GetSystemInfo(&si);
    page_ = si.dwPageSize;
    size_ = (bytes + page_ - 1) / page_ * page_;
    void* p = VirtualAlloc(nullptr, size_, MEM_RESERVE | MEM_COMMIT, PAGE_EXECUTE_READ);
    if (!p) return false;
#else
    const long ps = sysconf(_SC_PAGESIZE);
    page_ = ps > 0 ? static_cast<size_t>(ps) : 4096u;
    size_ = (bytes + page_ - 1) / page_ * page_;
    void* p = mmap(nullptr, size_, PROT_READ | PROT_EXEC, MAP_PRIVATE | MAP_ANONYMOUS, -1, 0);
    if (p == MAP_FAILED) return false;
#endif
    base_ = static_cast<u8*>(p);
    used_ = 0;
    return true;
}

bool ExecArena::protect(size_t off, size_t n, bool writable) {
    const size_t first = off / page_ * page_;
    const size_t last = (off + n + page_ - 1) / page_ * page_;
#if defined(_WIN32)
    DWORD old = 0;
    return VirtualProtect(base_ + first, last - first, writable ? PAGE_READWRITE : PAGE_EXECUTE_READ, &old) != 0;
#else
    return mprotect(base_ + first, last - first, writable ? (PROT_READ | PROT_WRITE) : (PROT_READ | PROT_EXEC)) == 0;
#endif
}

const u8* ExecArena::put(const u8* src, size_t n) {
    if (!base_ || n == 0) return nullptr;
    const size_t at = (used_ + 15u) & ~static_cast<size_t>(15u);
    if (at + n > size_) return nullptr;
    if (!protect(at, n, true)) return nullptr;
    std::memcpy(base_ + at, src, n);
    const bool ok = protect(at, n, false);
#if defined(_WIN32)
    FlushInstructionCache(GetCurrentProcess(), base_ + at, n);
#endif
    if (!ok) return nullptr;
    used_ = at + n;
    return base_ + at;
}

}  // namespace ps2::ee::jit
