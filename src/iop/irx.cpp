// STEP 0 STUB (M3): lane L implements parsing, relocation and linking.
#include "iop/irx.h"

#include <cstring>

namespace ps2::iop {

bool irx_is_irx(std::span<const u8> file) {
    if (file.size() < 52) return false;
    if (file[0] != 0x7F || file[1] != 'E' || file[2] != 'L' || file[3] != 'F') return false;
    const u16 type = static_cast<u16>(file[16] | (file[17] << 8));
    return type == 0xFF80u || type == 0xFF81u;
}

bool irx_parse(std::span<const u8>, IrxModule&, std::string* err) {
    if (err) *err = "IRX parsing not implemented yet (M3 lane L)";
    return false;
}

bool irx_load(std::span<const u8>, u32, std::span<u8>, IrxModule&, std::string* err) {
    if (err) *err = "IRX loading not implemented yet (M3 lane L)";
    return false;
}

void irx_link(const IrxModule&, std::span<u8>, const IrxResolver&) {}

std::vector<u32> find_embedded_irx(std::span<const u8>) { return {}; }

}  // namespace ps2::iop
