// Factory: picks an image backend by file extension, with a content-sniffed
// fallback for anything else (an extensionless path, or an extension we
// don't recognise).
#include "disc/block_device.h"
#include "disc/image_bincue.h"
#include "disc/image_iso.h"
#if PS2EMU_HAVE_CHD
#include "disc/image_chd.h"
#endif

#include <cctype>
#include <filesystem>

namespace ps2::disc {

namespace {

std::string lowercase_ext(const std::string& path) {
    std::string ext = std::filesystem::path(path).extension().string();
    for (auto& c : ext) c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
    return ext;
}

}  // namespace

std::unique_ptr<BlockDevice> open_image(const std::string& path, std::string* err) {
    const std::string ext = lowercase_ext(path);

    if (ext == ".iso") return open_iso(path, err);
    if (ext == ".cue" || ext == ".bin") return open_bincue(path, err);
    if (ext == ".chd") {
#if PS2EMU_HAVE_CHD
        return open_chd(path, err);
#else
        if (err) *err = "open_image: CHD support not built into this binary: '" + path + "'";
        return nullptr;
#endif
    }

    // Unrecognised extension: sniff by trying each backend in turn.
    std::string local_err;
    if (auto dev = open_iso(path, &local_err)) return dev;
    if (auto dev = open_bincue(path, &local_err)) return dev;
#if PS2EMU_HAVE_CHD
    if (auto dev = open_chd(path, &local_err)) return dev;
#endif
    if (err) *err = "open_image: unrecognized or unopenable image '" + path + "' (" + local_err + ")";
    return nullptr;
}

}  // namespace ps2::disc
