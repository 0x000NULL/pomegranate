// 64-bit file offsets on every host (M11: DVD images are 4+ GB). std::fseek
// and std::ftell take a `long`, which is 32 bits on Windows (LLP64), so an
// ISO larger than 2 GB could not be read past that point there. These wrap
// _fseeki64 / _ftelli64 on Windows and fseeko / ftello elsewhere. Frontend
// and disc-image I/O only; the emulation never touches files.
#pragma once
#include <cstdio>

#include "common/types.h"

namespace ps2 {

inline int seek64(std::FILE* f, s64 offset, int whence) {
#if defined(_WIN32)
    return _fseeki64(f, offset, whence);
#else
    return fseeko(f, static_cast<off_t>(offset), whence);
#endif
}

inline s64 tell64(std::FILE* f) {
#if defined(_WIN32)
    return _ftelli64(f);
#else
    return static_cast<s64>(ftello(f));
#endif
}

}  // namespace ps2
