// loadcore (lane K, M3): the library registry and the import resolver.
//
// resolve_import (irx_link's callback): a library the HLE kernel implements
// (iop_hle_exports.h, same major version, ordinal inside the table) links to
// its import trap; a library an LLE module registered with
// RegisterLibraryEntries links with `j <export>`; anything else becomes an
// IMPORT-MISSING trap (one KState::missing entry per (lib, ordinal); the
// event log names it at link time, every call is counted).
//
// RegisterLibraryEntries(table) takes the address of an export table's magic
// word (ps2sdk irx.h: magic, next, u16 version, u16 mode, name[8], function
// pointers, 0). A name the HLE kernel implements, or one already registered
// with the same major version, is KE_LIBRARY_FOUND. TODO(verify): ps2sdk
// iop/system/loadcore/src/loadcore.c RegisterLibraryEntries returns it only
// when the new minor version is <= the registered one; a higher minor
// replaces the old table there, which the HLE does not do. QueryBootMode reports no boot modes (the
// HLE boot has none); RegisterBootMode is counted as a stub.
#include <cstring>

#include "common/counters.h"
#include "common/log.h"
#include "iop/hle/iop_hle.h"
#include "iop/hle/iop_hle_kpriv.h"
#include "iop/irx.h"

namespace ps2::iop::hle {

using namespace kint;

namespace {

constexpr u32 kMaxExports = 256;

std::string table_name(const IopHle& h, u32 table) {
    std::string n;
    for (u32 i = 0; i < 8; ++i) {
        const u8 c = h.rd8(table + 12 + i);
        if (c == 0) break;
        n.push_back(static_cast<char>(c));
    }
    return n;
}

u32 table_count(const IopHle& h, u32 table) {
    u32 n = 0;
    while (n < kMaxExports && h.rd32(table + 20 + 4 * n) != 0) ++n;
    return n;
}

s32 find_lle(const IopHle& h, const std::string& name, u16 version) {
    for (u32 i = 0; i < kcfg::kLleLibs; ++i) {
        const LleLib& l = h.k.libs[i];
        if (l.used && name == l.name && (l.version >> 8) == (version >> 8)) return static_cast<s32>(i);
    }
    return -1;
}

s32 register_library(IopHle& h, u32 table) {
    if (h.rd32(table) != kExportMagic) return ke::ILLEGAL_LIBRARY;
    const std::string name = table_name(h, table);
    const u16 version = h.rd16(table + 8);
    if (find_library(name) != nullptr || find_lle(h, name, version) >= 0) {
        LOG(iop_kernel, "RegisterLibraryEntries(%s %x): already registered", name.c_str(), version);
        return ke::LIBRARY_FOUND;
    }
    for (u32 i = 0; i < kcfg::kLleLibs; ++i) {
        LleLib& l = h.k.libs[i];
        if (l.used) continue;
        kzero(l);
        l.used = 1;
        std::memcpy(l.name, name.data(), name.size() < 8 ? name.size() : 8);
        l.version = version;
        l.table = table;
        l.count = table_count(h, table);
        h.note_event("library: %s %u.%02u registered (LLE, %u exports, table %08x)", name.c_str(), version >> 8,
                     version & 0xFF, l.count, table);
        return ke::OK;
    }
    return ke::NO_MEMORY;
}

}  // namespace

u32 IopHle::resolve_import(const std::string& lib, u16 version, u16 ordinal, u32 stub) {
    if (const LibraryDesc* d = find_library(lib)) {
        if ((version >> 8) == (d->version >> 8) && ordinal < d->count)
            return encode_break(import_trap_code(static_cast<u32>(d - kLibraries), ordinal));
    }
    const s32 li = find_lle(*this, lib, version);
    if (li >= 0 && ordinal < k.libs[li].count) {
        const u32 target = rd32(k.libs[li].table + 20 + 4u * ordinal);
        if (target != 0 && (target & 0xF0000000u) == (stub & 0xF0000000u)) return encode_j(target);
    }
    // IMPORT-MISSING: one entry per (library, ordinal).
    u32 idx = k.nmissing;
    for (u32 i = 0; i < k.nmissing; ++i) {
        if (lib == k.missing[i].lib && k.missing[i].ordinal == ordinal) {
            idx = i;
            break;
        }
    }
    if (idx == k.nmissing) {
        if (k.nmissing >= kcfg::kMissing) return encode_break(kMissingTrapBase | 0xFFFFu);
        MissingImport& m = k.missing[k.nmissing++];
        kzero(m);
        std::memcpy(m.lib, lib.data(), lib.size() < 8 ? lib.size() : 8);
        m.version = version;
        m.ordinal = ordinal;
        note_event("import missing: %s %u.%02u ordinal %u (stub %08x)", lib.c_str(), version >> 8, version & 0xFF,
                   ordinal, stub);
    }
    return encode_break(kMissingTrapBase | idx);
}

bool IopHle::call_loadcore(u16 ordn, Site) {
    namespace o = ord::loadcore;
    const u32 a0 = arg(0);
    switch (ordn) {
        case o::FlushIcache:
        case o::FlushDcache: ret(0); return true;  // no caches are modelled
        case o::RegisterLibraryEntries:
        case o::RegisterNonAutoLinkEntries: ret(register_library(*this, a0)); return true;
        case o::ReleaseLibraryEntries: {
            for (u32 i = 0; i < kcfg::kLleLibs; ++i) {
                if (k.libs[i].used && k.libs[i].table == a0) {
                    note_event("library: %.8s released", k.libs[i].name);
                    kzero(k.libs[i]);
                    return ret(ke::OK), true;
                }
            }
            ret(ke::LIBRARY_NOTFOUND);
            return true;
        }
        case o::QueryLibraryEntryTable: {
            // iop_library_t: the same header as an export table.
            const s32 li = find_lle(*this, table_name(*this, a0), rd16(a0 + 8));
            ret(li < 0 ? 0 : static_cast<s32>(k.libs[li].table + 20));
            return true;
        }
        case o::QueryBootMode: ret(0); return true;  // no boot modes on the HLE boot
        case o::RegisterBootMode:
            STUB("iop.loadcore", "RegisterBootMode");
            ret(0);
            return true;
        case o::SetRebootTimeLibraryHandlingMode:
            k.reboot_lib_mode = arg(1);
            ret(0);
            return true;
        default: return false;
    }
}

}  // namespace ps2::iop::hle
