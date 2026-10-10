// Disc boot helper shared by `ps2emu run` and the SDL `ps2emu play`.
#include "cli_util.h"

#include <string_view>

#include "common/memory.h"
#include "disc/block_device.h"
#include "disc/iso9660.h"
#include "disc/system_cnf.h"

namespace ps2::cli {

bool boot_from_image(const std::string& path, bool want_elf, Boot& boot, std::string* err) {
    auto dev = disc::open_image(path, err);
    if (!dev) return false;
    disc::Iso9660 iso;
    if (!iso.open(*dev, err)) return false;
    const disc::DirEntry* cnf = iso.find("SYSTEM.CNF");
    if (!cnf) {
        *err = "no SYSTEM.CNF on the disc";
        return false;
    }
    std::vector<u8> cnf_bytes;
    if (!iso.read_file(*cnf, cnf_bytes)) {
        *err = "SYSTEM.CNF unreadable";
        return false;
    }
    disc::SystemCnf sc;
    if (!disc::SystemCnf::parse(std::string_view(reinterpret_cast<const char*>(cnf_bytes.data()), cnf_bytes.size()),
                                sc)) {
        *err = "SYSTEM.CNF has no BOOT2 line";
        return false;
    }
    boot.boot2 = sc.boot2;
    boot.boot_id = sc.boot_id();
    boot.vmode = sc.vmode;
    if (!want_elf) return true;
    const disc::DirEntry* e = iso.find(sc.boot_path());
    if (!e) e = iso.find(sc.boot2);
    if (!e) {
        *err = "boot ELF not found on the disc: " + sc.boot2;
        return false;
    }
    if (e->size > EeMemory::kRamSize) {
        *err = "boot ELF larger than EE RAM: " + sc.boot2;
        return false;
    }
    if (!iso.read_file(*e, boot.elf)) {
        *err = "boot ELF unreadable: " + sc.boot2;
        return false;
    }
    return true;
}

bool is_pal(const std::string& vmode) {
    if (vmode.size() != 3) return false;
    return (vmode[0] == 'P' || vmode[0] == 'p') && (vmode[1] == 'A' || vmode[1] == 'a') &&
           (vmode[2] == 'L' || vmode[2] == 'l');
}

}  // namespace ps2::cli
