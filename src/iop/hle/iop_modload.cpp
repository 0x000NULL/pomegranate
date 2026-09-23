// modload (lane K, M3): loading and starting IRX modules, the module list.
//
// module_load_start (the harness and lane R's loadfile server): parse,
// allocate (sysmem ALLOC_FIRST), relocate and link the image, then run
// `entry(argc, argv)` in a new HLE-owned thread (priority 8 - the hardware
// row kernel/iop/thread/stat reports the entry thread's priority as 8) with
// argv built in IOP RAM (argv[0] = the path, then the NUL-separated
// arguments). When the entry returns: result & 3 = 0 (RESIDENT_END) or 2
// (REMOVABLE_END) keeps the module, 1 (NO_RESIDENT_END) frees it and the
// libraries it registered; the argv block is freed; an RPC token is
// completed with rpc_module_done(token, id, result) right then (before the
// entry thread exits); a "module:" line goes to the event log.
//
// StartModule / LoadStartModule from IOP code run the entry in the CALLER's
// thread (a guest-call chain; the call returns the module id once the entry
// returned and *result is written). LoadStartModule/LoadModule only know
// "rom0:" names of HLE modules (no file access in lane K; disc modules come
// through lane R's loadfile).
#include <cstring>
#include <vector>

#include "common/log.h"
#include "iop/hle/iop_hle.h"
#include "iop/hle/iop_hle_kpriv.h"
#include "iop/irx.h"

namespace ps2::iop::hle {

using namespace kint;

namespace {

s32 alloc_module(IopHle& h) {
    for (u32 i = 0; i < kcfg::kModules; ++i) {
        if (h.k.modules[i].used) continue;
        kzero(h.k.modules[i]);
        h.k.modules[i].used = 1;
        h.k.modules[i].id = h.k.next_module_id++;
        return static_cast<s32>(i);
    }
    return -1;
}

s32 module_by_id(const IopHle& h, u32 id) {
    for (u32 i = 0; i < kcfg::kModules; ++i)
        if (h.k.modules[i].used && h.k.modules[i].id == id) return static_cast<s32>(i);
    return -1;
}

void set_name(Module& m, const std::string& n) {
    std::memset(m.name, 0, sizeof m.name);
    std::memcpy(m.name, n.data(), n.size() < sizeof m.name - 1 ? n.size() : sizeof m.name - 1);
}

std::string basename_of(const std::string& path) {
    size_t p = path.find_last_of(":\\/");
    std::string b = p == std::string::npos ? path : path.substr(p + 1);
    if (const size_t semi = b.find(';'); semi != std::string::npos) b.resize(semi);
    return b;
}

/// argc/argv in IOP RAM: pointers (argc + 1, NULL-terminated), then strings.
u32 build_argv(IopHle& h, const std::string& path, const std::string& args, u32& argc) {
    std::vector<std::string> v;
    v.push_back(path);
    size_t pos = 0;
    while (pos < args.size()) {
        size_t end = args.find('\0', pos);
        if (end == std::string::npos) end = args.size();
        if (end > pos) v.push_back(args.substr(pos, end - pos));
        pos = end + 1;
    }
    argc = static_cast<u32>(v.size());
    u32 total = (argc + 1) * 4;
    for (const auto& s : v) total += static_cast<u32>(s.size()) + 1;
    const u32 blk = h.mem_alloc(total, 0, 0);
    if (!blk) return 0;
    u32 str = blk + (argc + 1) * 4;
    for (u32 i = 0; i < argc; ++i) {
        h.wr32(blk + 4 * i, str);
        for (char c : v[i]) h.wr8(str++, static_cast<u8>(c));
        h.wr8(str++, 0);
    }
    h.wr32(blk + 4 * argc, 0);
    return blk;
}

/// Load + link (no start). Returns the module slot or a KE_* error.
s32 load_module(IopHle& h, std::span<const u8> image, const std::string& path, std::string* err) {
    IrxModule mod;
    if (!irx_parse(image, mod, err)) return ke::ILLEGAL_OBJECT;
    const s32 slot = alloc_module(h);
    if (slot < 0) {
        if (err) *err = "module table full";
        return ke::NO_MEMORY;
    }
    Module& m = h.k.modules[slot];
    const u32 base = h.mem_alloc(mod.mem_size, 0, 0);
    if (!base) {
        kzero(m);
        if (err) *err = "no IOP memory for the module";
        return ke::NO_MEMORY;
    }
    std::span<u8> ram(h.mem_->ram, IopHle::kRamSize);
    if (!irx_load(image, base, ram, mod, err)) {
        h.mem_free(base);
        kzero(m);
        return ke::ILLEGAL_OBJECT;
    }
    irx_link(mod, ram, [&h](const std::string& lib, u16 version, u16 ordinal, u32 stub) {
        return h.resolve_import(lib, version, ordinal, stub);
    });
    m.lle = 1;
    m.state = mstate::Loaded;
    set_name(m, mod.name.empty() ? basename_of(path) : mod.name);
    m.version = mod.version;
    m.base = base;
    m.mem_size = mem_block_size(h, base);
    m.entry = mod.entry;
    m.gp = mod.gp;
    m.text_size = mod.text_size;
    m.data_size = mod.data_size;
    m.bss_size = mod.bss_size;
    h.note_event("module: load %s %u.%02u from %s at %08x size %x (%zu imports)", m.name, m.version >> 8,
                 m.version & 0xFF, path.c_str(), base, mod.mem_size, mod.imports.size());
    return slot;
}

void write_status(IopHle& h, u32 addr, const Module& m) {
    // ModuleStatus (ps2sdk xmodload.h), 96 bytes.
    for (u32 i = 0; i < 96; i += 4) h.wr32(addr + i, 0);
    for (u32 i = 0; i < 55 && m.name[i]; ++i) h.wr8(addr + i, static_cast<u8>(m.name[i]));
    h.wr16(addr + 56, m.version);
    // flags: TODO(verify) Sony's encoding; 1 loaded, 2 starting, 3 running/resident.
    const u16 flags = m.state == mstate::Loaded ? 1 : m.state == mstate::Starting ? 2 : 3;
    h.wr16(addr + 58, flags);
    h.wr32(addr + 60, m.id);
    h.wr32(addr + 64, m.entry);
    h.wr32(addr + 68, m.gp);
    h.wr32(addr + 72, m.base);
    h.wr32(addr + 76, m.text_size);
    h.wr32(addr + 80, m.data_size);
    h.wr32(addr + 84, m.bss_size);
}

const char* state_name(u8 s) {
    switch (s) {
        case mstate::Loaded: return "loaded";
        case mstate::Starting: return "starting";
        case mstate::Resident: return "resident";
        case mstate::Unloaded: return "unloaded";
        case mstate::Hle: return "hle";
        default: return "?";
    }
}

}  // namespace

namespace kint {

void modules_boot(IopHle& h) {
    for (const LibraryDesc& d : kLibraries) {
        const s32 s = alloc_module(h);
        if (s < 0) break;
        Module& m = h.k.modules[s];
        set_name(m, d.name);
        m.version = d.version;
        m.state = mstate::Hle;
    }
}

void module_entry_returned(IopHle& h, u32 slot, s32 result, Site) {
    if (slot >= kcfg::kModules || !h.k.modules[slot].used) return;
    Module& m = h.k.modules[slot];
    m.result = result;
    const u32 kind = static_cast<u32>(result) & 3u;
    const bool resident = kind == 0 || kind == 2;
    if (m.argv_block) {
        h.mem_free(m.argv_block);
        m.argv_block = 0;
    }
    if (m.result_ptr) h.wr32(m.result_ptr, static_cast<u32>(result));
    m.result_ptr = 0;
    if (resident) {
        m.state = mstate::Resident;
    } else {
        // NO_RESIDENT_END: the module and the libraries it registered go away.
        for (auto& l : h.k.libs)
            if (l.used && l.table >= m.base && l.table < m.base + m.mem_size) kzero(l);
        h.mem_free(m.base);
        m.state = mstate::Unloaded;
    }
    h.note_event("module: start %s -> result %d (%s)", m.name, result, resident ? "resident" : "no resident");
    if (m.rpc_token) {
        const u32 token = m.rpc_token;
        m.rpc_token = 0;
        h.rpc_module_done(token, static_cast<s32>(m.id), result);
    }
}

}  // namespace kint

s32 IopHle::module_load_start(std::span<const u8> image, const std::string& path, const std::string& args,
                              u32 rpc_token, Site site, std::string* err) {
    const s32 slot = load_module(*this, image, path, err);
    if (slot < 0) return slot;
    Module& m = k.modules[slot];
    m.rpc_token = rpc_token;
    k.last_gp = m.gp;
    if (m.entry == 0) {
        // Nothing to run: a data-only module is resident at once.
        module_entry_returned(*this, static_cast<u32>(slot), 0, site);
        return static_cast<s32>(m.id);
    }
    u32 argc = 0;
    m.argv_block = build_argv(*this, path, args, argc);
    m.state = mstate::Starting;
    const s32 tid = spawn_guest_call(m.entry, argc, m.argv_block, m.gp, kModulePrio, cont::ModuleEntry,
                                     static_cast<u32>(slot), site);
    if (tid < 0) {
        if (err) *err = "cannot create the module's entry thread";
        if (m.argv_block) mem_free(m.argv_block);
        mem_free(m.base);
        m.state = mstate::Unloaded;
        return tid;
    }
    return static_cast<s32>(m.id);
}

std::string IopHle::module_summary() const {
    std::string out;
    char line[160];
    for (const Module& m : k.modules) {
        if (!m.used) continue;
        if (m.lle)
            std::snprintf(line, sizeof line, "%-24s %u.%02u %08x %6x lle %s result %d\n", m.name, m.version >> 8,
                          m.version & 0xFF, m.base, m.mem_size, state_name(m.state), m.result);
        else
            std::snprintf(line, sizeof line, "%-24s %u.%02u -------- ------ hle\n", m.name, m.version >> 8,
                          m.version & 0xFF);
        out += line;
    }
    return out;
}

bool IopHle::call_modload(u16 ordn, Site site) {
    namespace o = ord::modload;
    const u32 a0 = arg(0);
    switch (ordn) {
        case o::LoadStartModule:
        case o::LoadModule: {
            // Only "rom0:" HLE modules are known here (disc modules come
            // through lane R's loadfile server).
            const std::string path = rd_string(a0, 256);
            if (path.rfind("rom0:", 0) != 0) return false;
            std::string name = basename_of(path);
            for (auto& c : name) c = static_cast<char>(c >= 'A' && c <= 'Z' ? c - 'A' + 'a' : c);
            for (const Module& m : k.modules) {
                if (m.used && m.state == mstate::Hle && name == m.name) {
                    if (ordn == o::LoadStartModule && arg(3)) wr32(arg(3), 0);
                    return ret(static_cast<s32>(m.id)), true;
                }
            }
            return false;
        }
        case o::StartModule: {
            const s32 s = module_by_id(*this, a0);
            if (s < 0) return ret(ke::UNKNOWN_MODULE), true;
            Module& m = k.modules[s];
            if (m.state != mstate::Loaded) return ret(ke::ALREADY_STARTED), true;
            if (in_intr(*this) || k.current == 0) return ret(ke::ILLEGAL_CONTEXT), true;
            std::string args;
            const u32 arglen = arg(2), argp = arg(3);
            for (u32 i = 0; i < arglen && i < 4096; ++i) args.push_back(static_cast<char>(rd8(argp + i)));
            u32 argc = 0;
            m.argv_block = build_argv(*this, rd_string(arg(1), 256), args, argc);
            m.result_ptr = arg(4);
            m.state = mstate::Starting;
            k.last_gp = m.gp;
            ret(static_cast<s32>(m.id));
            const u32 a[4] = {argc, m.argv_block, 0, 0};
            thread_guest_call(current_thread(), m.entry, a, cont::ModuleEntry, static_cast<u32>(s), slot::kModuleEntry,
                              site);
            return true;
        }
        case o::LoadModuleBuffer: {
            const auto image = ram_span(a0, kRamSize - (a0 & (kRamSize - 1u)));
            if (image.empty()) return ret(ke::ILLEGAL_OBJECT), true;
            std::string err;
            char path[32];
            std::snprintf(path, sizeof path, "buffer@%08x", a0);
            const s32 s = load_module(*this, std::span<const u8>(image.data(), image.size()), path, &err);
            if (s < 0) {
                LOG(iop_kernel, "LoadModuleBuffer(%08x): %s", a0, err.c_str());
                return ret(s), true;
            }
            ret(static_cast<s32>(k.modules[s].id));
            return true;
        }
        case o::SetCheckKelfPathCallback:
            k.kelf_path_cb = a0;
            ret(0);
            return true;
        case o::GetModuleIdList:
        case o::GetModuleIdListByName: {
            const bool by_name = ordn == o::GetModuleIdListByName;
            const std::string name = by_name ? rd_string(a0, 56) : std::string();
            const u32 buf = by_name ? arg(1) : a0, size = by_name ? arg(2) : arg(1), countp = by_name ? arg(3) : arg(2);
            u32 written = 0, total = 0;
            for (const Module& m : k.modules) {
                if (!m.used || m.state == mstate::Unloaded) continue;
                if (by_name && name != m.name) continue;
                if (written < size) wr32(buf + 4 * written++, m.id);
                ++total;
            }
            if (countp) wr32(countp, total);
            ret(static_cast<s32>(written));
            return true;
        }
        case o::ReferModuleStatus: {
            const s32 s = module_by_id(*this, a0);
            if (s < 0 || k.modules[s].state == mstate::Unloaded) return ret(ke::UNKNOWN_MODULE), true;
            write_status(*this, arg(1), k.modules[s]);
            ret(ke::OK);
            return true;
        }
        case o::SearchModuleByName: {
            const std::string name = rd_string(a0, 56);
            for (const Module& m : k.modules)
                if (m.used && m.state != mstate::Unloaded && name == m.name) return ret(static_cast<s32>(m.id)), true;
            ret(ke::UNKNOWN_MODULE);
            return true;
        }
        case o::SearchModuleByAddress: {
            for (const Module& m : k.modules)
                if (m.used && m.lle && m.state != mstate::Unloaded && a0 >= m.base && a0 < m.base + m.mem_size)
                    return ret(static_cast<s32>(m.id)), true;
            ret(ke::UNKNOWN_MODULE);
            return true;
        }
        case o::AllocLoadMemory: ret(static_cast<s32>(mem_alloc(arg(1), a0, arg(2)))); return true;
        case o::FreeLoadMemory: ret(mem_free(a0)); return true;
        default: return false;
    }
}

}  // namespace ps2::iop::hle
