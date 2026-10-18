// modload (lane K, M3; M8 lane G): loading, starting, stopping and
// unloading IRX modules, the module list.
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
// StartModule / LoadStartModule / StopModule from IOP code run the entry in
// the CALLER's thread when the caller is not itself inside a kernel guest
// call (a guest-call chain; the call returns once the entry returned and
// *result is written). A caller that is (a module _start starting another
// module) gets the entry run in a new priority-8 thread while it waits, as
// ps2sdk modload runs entries in its own loader thread with the caller
// waiting on an event flag (iop/system/modload ModuleLoaderThread).
//
// M8 (lane G), from ps2sdk iop/system/modload (SDK 3.1-era modload 2.9):
// - Stop: only a started, REMOVABLE_END module stops (KE_NOT_STARTED,
//   KE_NOT_REMOVABLE, KE_ALREADY_STOPPING/STOPPED otherwise; StopModule of
//   the calling module itself is KE_CAN_NOT_STOP). The entry is called with
//   argc NEGATED and argv[0] = "other" (StopModule) or "self"
//   (SelfStopModule); its result & 3 = 1 means stopped (the call returns the
//   module id), 0 or 2 means it stays (KE_CAN_NOT_STOP).
// - Unload: a loaded-but-never-started module, or a stopped one; the
//   module's libraries are unlinked and its memory freed. SelfUnloadModule
//   then ends the calling thread.
// - LoadModule / LoadStartModule / LoadModuleAddress / LoadModuleWithOption
//   read "cdrom[N]:" paths from the disc (at once: TODO(verify) the read
//   time); "rom0:" names are the HLE modules.
// Every load, start and stop is logged (note_event) with its return value
// and the module's own start/stop result.
#include "iop/hle/iop_modload.h"

#include <algorithm>
#include <cstring>
#include <vector>

#include "common/counters.h"
#include "common/log.h"
#include "disc/block_device.h"
#include "disc/iso9660.h"
#include "iop/hle/iop_hle.h"
#include "iop/hle/iop_hle_kpriv.h"
#include "iop/irx.h"

namespace ps2::iop::hle {

using namespace kint;

namespace {

/// Module states beyond mstate:: (ps2sdk modload newflags 4/5 stopping,
/// 6/7 stopped; the stop request's self/other bit is not kept).
constexpr u8 kStopping = 6;
constexpr u8 kStopped = 7;

/// kerr.h codes lane K's ke:: does not list.
constexpr s32 kKeAlreadyStopped = -208, kKeCanNotStop = -209, kKeNotStopped = -210, kKeNotRemovable = -211,
              kKeAlreadyStopping = -216, kKeIllegalPosition = -218, kKeIllegalAccess = -219;

/// wait::Rpc id of a thread waiting for a module entry run in another
/// thread (| module slot); never an RPC queue address (< 2 MB).
constexpr u32 kEntryWaitTag = 0x4D440000u;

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

/// A module that is still registered (loadcore's list): not unloaded.
bool registered(const Module& m) { return m.used && m.state != mstate::Unloaded; }

/// REMOVABLE_END start result (ps2sdk newflags 0x10).
bool removable(const Module& m) { return m.lle && (static_cast<u32>(m.result) & 3u) == 2u; }

s32 slot_by_address(const IopHle& h, u32 addr) {
    for (u32 i = 0; i < kcfg::kModules; ++i) {
        const Module& m = h.k.modules[i];
        if (registered(m) && m.lle && addr >= m.base && addr < m.base + m.mem_size) return static_cast<s32>(i);
    }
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

std::string upper(std::string s) {
    for (char& c : s)
        if (c >= 'a' && c <= 'z') c = static_cast<char>(c - 'a' + 'A');
    return s;
}

/// argc/argv in IOP RAM: pointers (argc + 1, NULL-terminated), then the
/// strings as modload's start_module lays them out (ps2sdk modload.c): the
/// path and its NUL, then the caller's args block copied byte for byte, one
/// argv entry per NUL-terminated string in it (empty ones too). C2: Ratchet
/// & Clank: Up Your Arsenal's IOP_stas reads a word from argv[1] + 1, past
/// the string's NUL, out of that raw block.
u32 build_argv(IopHle& h, const std::string& path, const std::string& args, u32& argc) {
    const std::string blob = path + std::string(1, '\0') + args;
    std::vector<u32> offs;
    for (size_t pos = 0; pos < blob.size();) {
        offs.push_back(static_cast<u32>(pos));
        const size_t end = blob.find('\0', pos);
        pos = end == std::string::npos ? blob.size() : end + 1;
    }
    argc = static_cast<u32>(offs.size());
    const u32 total = (argc + 1) * 4 + static_cast<u32>(blob.size()) + 1;
    const u32 blk = h.mem_alloc(total, 0, 0);
    if (!blk) return 0;
    const u32 str = blk + (argc + 1) * 4;
    for (u32 i = 0; i < argc; ++i) h.wr32(blk + 4 * i, str + offs[i]);
    h.wr32(blk + 4 * argc, 0);
    for (size_t i = 0; i < blob.size(); ++i) h.wr8(str + static_cast<u32>(i), static_cast<u8>(blob[i]));
    h.wr8(str + static_cast<u32>(blob.size()), 0);  // an unterminated last string ends here
    return blk;
}

/// Guest args block (arglen bytes of NUL-separated strings).
std::string rd_args(const IopHle& h, u32 argp, u32 arglen) {
    std::string args;
    for (u32 i = 0; argp && i < arglen && i < 4096; ++i) args.push_back(static_cast<char>(h.rd8(argp + i)));
    return args;
}

/// Load + link (no start). `mode`/`addr`: sysmem placement (0 ALLOC_FIRST,
/// 1 ALLOC_LAST, 2 ALLOC_ADDRESS at addr). Returns the module slot or a KE_*
/// error.
s32 load_module(IopHle& h, std::span<const u8> image, const std::string& path, std::string* err, u32 mode = 0,
                u32 addr = 0) {
    IrxModule mod;
    if (!irx_parse(image, mod, err)) return ke::ILLEGAL_OBJECT;
    const s32 slot = alloc_module(h);
    if (slot < 0) {
        if (err) *err = "module table full";
        return ke::NO_MEMORY;
    }
    Module& m = h.k.modules[slot];
    // TODO(verify): ps2sdk modload.c (ModuleInfo_t at text_start - 0x30,
    // AllocSysMemory(MemSize + 0x30)) puts a 0x30-byte ModuleInfo at the
    // block start and the text after it for every relocatable load,
    // ALLOC_ADDRESS included; the HLE keeps text at the block start.
    const u32 base = h.mem_alloc(mod.mem_size, mode, addr);
    if (!base) {
        const bool in_use = mode == 2;
        kzero(m);
        if (err) *err = in_use ? "IOP memory at the requested address is in use" : "no IOP memory for the module";
        return in_use ? ke::MEMINUSE : ke::NO_MEMORY;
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
    h.note_event("module: load %s %u.%02u from %s at %08x size %x (%zu imports) -> id %u", m.name, m.version >> 8,
                 m.version & 0xFF, path.c_str(), base, mod.mem_size, mod.imports.size(), m.id);
    return slot;
}

/// The bytes of a module file on the disc ("cdrom:" / "cdromN:" device).
/// 0, or KE_NOFILE when there is no disc, another device, or no such file.
s32 read_disc_file(IopHle& h, const std::string& path, std::vector<u8>& out) {
    const size_t colon = path.find(':');
    const std::string dev = colon == std::string::npos ? std::string() : upper(path.substr(0, colon));
    bool cdrom = dev.rfind("CDROM", 0) == 0;
    for (size_t i = 5; cdrom && i < dev.size(); ++i) cdrom = dev[i] >= '0' && dev[i] <= '9';
    const disc::Iso9660* iso = h.disc();
    if (!cdrom || !iso || !iso->device()) return ke::NOFILE;
    const disc::DirEntry* e = iso->find(path);
    if (!e || e->is_dir) return ke::NOFILE;
    out.assign(e->size, 0);
    u8 sec[2048];
    for (u32 done = 0, lba = e->lba; done < e->size; done += 2048, ++lba) {
        if (!iso->device()->read_sector(lba, sec)) return ke::FILEERR;
        std::memcpy(out.data() + done, sec, std::min<u32>(2048u, e->size - done));
    }
    h.r.cd_sectors += (e->size + 2047u) / 2048u;
    return 0;
}

/// A "rom0:" name of an HLE module: its id, or -1 (not a rom0 path) /
/// KE_NOFILE (rom0 but not an HLE module: no BIOS image).
s32 rom0_module(const IopHle& h, const std::string& path) {
    if (upper(path.substr(0, 5)) != "ROM0:") return -1;
    std::string name = basename_of(path);
    for (auto& c : name) c = static_cast<char>(c >= 'A' && c <= 'Z' ? c - 'A' + 'a' : c);
    for (const Module& m : h.k.modules)
        if (m.used && m.state == mstate::Hle && name == m.name) return static_cast<s32>(m.id);
    return ke::NOFILE;
}

void write_status(IopHle& h, u32 addr, const Module& m) {
    // ModuleStatus (ps2sdk xmodload.h), 96 bytes.
    for (u32 i = 0; i < 96; i += 4) h.wr32(addr + i, 0);
    for (u32 i = 0; i < 55 && m.name[i]; ++i) h.wr8(addr + i, static_cast<u8>(m.name[i]));
    h.wr16(addr + 56, m.version);
    // flags (ps2sdk iop/system/modload/src/modload.c newflags & 0xF, set in
    // start_module / stop_module): 1 loaded, 2 starting, 3 running/resident,
    // 4 stopping, 6 stopped (StopModule). TODO(verify): modload sets 0x13
    // for a module whose start returned REMOVABLE_RESIDENT_END (2); the HLE
    // reports 3 for every resident module.
    const u16 flags = m.state == mstate::Loaded     ? 1
                      : m.state == mstate::Starting ? 2
                      : m.state == kStopping        ? 4
                      : m.state == kStopped         ? 6
                                                    : 3;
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
        case kStopping: return "stopping";
        case kStopped: return "stopped";
        default: return "?";
    }
}

/// Unlink the module's libraries and free its memory (UnLinkLibraryEntries
/// + ReleaseModule + free_module_block).
void release_module(IopHle& h, Module& m) {
    for (auto& l : h.k.libs)
        if (l.used && l.table >= m.base && l.table < m.base + m.mem_size) kzero(l);
    if (m.argv_block) {
        h.mem_free(m.argv_block);
        m.argv_block = 0;
    }
    h.mem_free(m.base);
    m.state = mstate::Unloaded;
}

/// Hand an entry's outcome to whoever waits for it: the loadfile RPC (token),
/// a caller waiting in another thread, or - the entry ran in the caller's
/// own thread - the caller's $v0 once the chain ends.
void deliver(IopHle& h, Module& m, s32 ret_val, s32 result, bool stop) {
    if (m.rpc_token) {
        const u32 token = m.rpc_token;
        m.rpc_token = 0;
        h.rpc_module_done(token, ret_val, result);
    } else if (m.waiter) {
        const u32 w = m.waiter;
        m.waiter = 0;
        h.thread_release(w, ret_val, false);
    } else if (stop && h.k.current != 0 && h.k.threads[h.k.current].in_call) {
        h.k.threads[h.k.current].outer.gpr[kV0] = static_cast<u32>(ret_val);
    }
}

/// Run slot's entry(a0, argv) for a modload export the current thread
/// called; `ret_now` is the export's return unless the outcome changes it.
/// False (nothing started, ret() done) when no thread could run it.
bool run_entry_for_caller(IopHle& h, u32 slot, u32 a0, u32 argv, s32 ret_now, Site site) {
    Module& m = h.k.modules[slot];
    h.k.last_gp = m.gp;
    h.ret(ret_now);
    if (!h.k.threads[h.k.current].in_call) {
        const u32 a[4] = {a0, argv, 0, 0};
        h.thread_guest_call(h.current_thread(), m.entry, a, cont::ModuleEntry, slot, slot::kModuleEntry, site);
        return true;
    }
    const s32 tid = h.spawn_guest_call(m.entry, a0, argv, m.gp, kModulePrio, cont::ModuleEntry, slot, site);
    if (tid < 0) {
        h.ret(tid);
        return false;
    }
    m.waiter = h.current_thread();
    h.thread_block(wait::Rpc, kEntryWaitTag | slot, site);
    return true;
}

/// StartModule / LoadStartModule on a loaded module in the current thread.
void start_for_caller(IopHle& h, u32 slot, const std::string& argv0, const std::string& args, u32 result_ptr,
                      const char* via, Site site) {
    Module& m = h.k.modules[slot];
    if (m.entry == 0) {
        h.ret(static_cast<s32>(m.id));
        module_entry_returned(h, slot, 0, site);
        return;
    }
    u32 argc = 0;
    m.argv_block = build_argv(h, argv0, args, argc);
    m.result_ptr = result_ptr;
    m.state = mstate::Starting;
    h.note_event("modload: %s %s (id %u) -> entry %08x running", via, m.name, m.id, m.entry);
    if (!run_entry_for_caller(h, slot, argc, m.argv_block, static_cast<s32>(m.id), site)) {
        if (m.argv_block) h.mem_free(m.argv_block);
        m.argv_block = 0;
        m.state = mstate::Loaded;
    }
}

/// The stop_module checks (ps2sdk modload): 0 or a KE_* error.
s32 stop_check(const Module& m) {
    if (m.state == mstate::Loaded || m.state == mstate::Starting) return ke::NOT_STARTED;
    if (m.state == kStopping) return kKeAlreadyStopping;
    if (m.state == kStopped) return kKeAlreadyStopped;
    if (!removable(m)) return kKeNotRemovable;
    return 0;
}

/// Prepare the stop call: argv {self|other, args...}; returns the argv block
/// and the negated argc.
u32 stop_prepare(IopHle& h, Module& m, bool self, const std::string& args, u32 result_ptr, u32& neg_argc) {
    u32 argc = 0;
    m.argv_block = build_argv(h, self ? "self" : "other", args, argc);
    m.result_ptr = result_ptr;
    m.state = kStopping;
    neg_argc = static_cast<u32>(-static_cast<s32>(argc));
    return m.argv_block;
}

s32 unload_slot(IopHle& h, u32 s) {
    Module& m = h.k.modules[s];
    if (!removable(m) && m.state != mstate::Loaded) return kKeNotRemovable;
    if (m.state != mstate::Loaded && m.state != kStopped) return kKeNotStopped;
    release_module(h, m);
    return static_cast<s32>(m.id);
}

/// LoadModule-family file loads (not started). Returns the slot or a KE_*
/// error; logs the call.
s32 load_file(IopHle& h, const char* via, const std::string& path, u32 mode, u32 addr) {
    std::vector<u8> bytes;
    s32 r = read_disc_file(h, path, bytes);
    std::string err;
    if (r == 0) r = load_module(h, bytes, path, &err, mode, addr);
    if (r < 0)
        h.note_event("modload: %s(\"%s\") -> %d%s%s", via, path.c_str(), r, err.empty() ? "" : ": ", err.c_str());
    else
        h.note_event("modload: %s(\"%s\") -> id %u", via, path.c_str(), h.k.modules[r].id);
    return r;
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
    const u32 kind = static_cast<u32>(result) & 3u;
    if (m.argv_block) {
        h.mem_free(m.argv_block);
        m.argv_block = 0;
    }
    if (m.result_ptr) h.wr32(m.result_ptr, static_cast<u32>(result));
    m.result_ptr = 0;
    if (m.state == kStopping) {
        // stop_module: 1 = stopped; 0 / 2 = the module refused, it runs on.
        const bool stopped = kind == 1;
        m.state = stopped ? kStopped : mstate::Resident;
        const s32 ret_val = stopped ? static_cast<s32>(m.id) : kKeCanNotStop;
        h.note_event("module: stop %s (id %u) -> result %d (%s); StopModule returns %d", m.name, m.id, result,
                     stopped ? "stopped" : "refused", ret_val);
        deliver(h, m, ret_val, result, true);
        return;
    }
    m.result = result;
    const bool resident = kind == 0 || kind == 2;
    if (resident) {
        m.state = mstate::Resident;
    } else {
        // NO_RESIDENT_END: the module and the libraries it registered go away.
        release_module(h, m);
    }
    h.note_event("module: start %s -> result %d (%s; id %u)", m.name, result,
                 resident ? (kind == 2 ? "resident, removable" : "resident") : "no resident", m.id);
    deliver(h, m, static_cast<s32>(m.id), result, false);
}

}  // namespace kint

s32 modl::stop_module_rpc(IopHle& h, s32 id, const std::string& args, u32 token, Site site) {
    const s32 s = id < 0 ? -1 : module_by_id(h, static_cast<u32>(id));
    s32 r = s < 0 || !registered(h.k.modules[s]) ? ke::UNKNOWN_MODULE : stop_check(h.k.modules[s]);
    if (r == 0 && h.k.modules[s].entry == 0) r = kKeCanNotStop;
    if (r < 0) {
        h.note_event("loadfile: StopModule(%d) -> %d", id, r);
        return r;
    }
    Module& m = h.k.modules[s];
    u32 neg_argc = 0;
    const u32 argv = stop_prepare(h, m, false, args, 0, neg_argc);
    m.rpc_token = token;
    h.note_event("loadfile: StopModule %s (id %u) -> entry %08x running", m.name, m.id, m.entry);
    const s32 tid = h.spawn_guest_call(m.entry, neg_argc, argv, m.gp, kModulePrio, cont::ModuleEntry,
                                       static_cast<u32>(s), site);
    if (tid < 0) {
        if (m.argv_block) h.mem_free(m.argv_block);
        m.argv_block = 0;
        m.rpc_token = 0;
        m.state = mstate::Resident;
        return tid;
    }
    return 0;
}

s32 modl::unload_module(IopHle& h, s32 id) {
    const s32 s = id < 0 ? -1 : module_by_id(h, static_cast<u32>(id));
    const s32 r = s < 0 || !registered(h.k.modules[s]) ? ke::UNKNOWN_MODULE : unload_slot(h, static_cast<u32>(s));
    h.note_event("modload: UnloadModule(%d) -> %d", id, r);
    return r;
}

s32 modl::search_by_name(const IopHle& h, const std::string& name) {
    s32 id = 0;
    for (const Module& m : h.k.modules)
        if (registered(m) && name == m.name && static_cast<s32>(m.id) > id) id = static_cast<s32>(m.id);
    return id ? id : ke::UNKNOWN_MODULE;
}

s32 modl::search_by_address(const IopHle& h, u32 addr) {
    const s32 s = slot_by_address(h, addr);
    return s < 0 ? ke::UNKNOWN_MODULE : static_cast<s32>(h.k.modules[s].id);
}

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
        case o::LoadModule:
        case o::LoadModuleAddress:
        case o::LoadModuleWithOption: {
            const bool start = ordn == o::LoadStartModule;
            const char* via = start                             ? "LoadStartModule"
                              : ordn == o::LoadModule           ? "LoadModule"
                              : ordn == o::LoadModuleAddress    ? "LoadModuleAddress"
                                                                : "LoadModuleWithOption";
            const std::string path = rd_string(a0, 256);
            const s32 hle_id = rom0_module(*this, path);
            if (hle_id != -1) {
                // rom0: the HLE modules are resident already.
                if (hle_id >= 0 && start && arg(3)) wr32(arg(3), 0);
                note_event("modload: %s(\"%s\") -> %d%s", via, path.c_str(), hle_id, hle_id >= 0 ? " (HLE)" : "");
                return ret(hle_id), true;
            }
            if (start && (in_intr(*this) || k.current == 0)) {
                note_event("modload: %s(\"%s\") -> %d", via, path.c_str(), ke::ILLEGAL_CONTEXT);
                return ret(ke::ILLEGAL_CONTEXT), true;
            }
            u32 mode = 0, addr = 0;
            if (ordn == o::LoadModuleAddress && arg(1)) {
                if (arg(2) != 0) STUB("iop.modload", "LoadModuleAddress into an AllocLoadMemory area (offset ignored)");
                mode = 2;
                addr = arg(1);
            } else if (ordn == o::LoadModuleWithOption) {
                // LMWOoption {char position, access, res[2]; distaddr;
                // distoffset; functable; funcopt; ...} (ps2sdk xmodload.h).
                const u32 opt = arg(1);
                const u8 position = rd8(opt), access = rd8(opt + 1);
                if (position >= 3) return ret(kKeIllegalPosition), true;
                if (access != 1 && access != 2 && access != 4) return ret(kKeIllegalAccess), true;
                if (rd32(opt + 12) != 0) STUB("iop.modload", "LoadModuleWithOption with guest file functions (read from the disc)");
                if (position == 2 && rd32(opt + 8) != 0)
                    STUB("iop.modload", "LoadModuleWithOption into an AllocLoadMemory area (offset ignored)");
                mode = position;
                addr = position == 2 ? rd32(opt + 4) : 0;
            }
            const s32 s = load_file(*this, via, path, mode, addr);
            if (s < 0) return ret(s), true;
            if (!start) return ret(static_cast<s32>(k.modules[s].id)), true;
            start_for_caller(*this, static_cast<u32>(s), path, rd_args(*this, arg(2), arg(1)), arg(3), via, site);
            return true;
        }
        case o::StartModule: {
            const s32 s = module_by_id(*this, a0);
            const s32 rc = s < 0 || !registered(k.modules[s])       ? ke::UNKNOWN_MODULE
                           : k.modules[s].state != mstate::Loaded  ? ke::ALREADY_STARTED
                           : in_intr(*this) || k.current == 0      ? ke::ILLEGAL_CONTEXT
                                                                   : 0;
            if (rc < 0) {
                note_event("modload: StartModule(%d) -> %d", static_cast<s32>(a0), rc);
                return ret(rc), true;
            }
            start_for_caller(*this, static_cast<u32>(s), rd_string(arg(1), 256), rd_args(*this, arg(3), arg(2)), arg(4),
                             "StartModule", site);
            return true;
        }
        case o::StopModule:
        case o::SelfStopModule: {
            const bool self = ordn == o::SelfStopModule;
            if (in_intr(*this) || k.current == 0) return ret(ke::ILLEGAL_CONTEXT), true;
            const s32 caller = slot_by_address(*this, core_->s.gpr[kRa]);
            if (caller < 0) return ret(self ? ke::ILLEGAL_CONTEXT : kKeCanNotStop), true;
            const s32 s = self ? caller : module_by_id(*this, a0);
            const u32 arglen = self ? a0 : arg(1), argp = self ? arg(1) : arg(2), resp = self ? arg(2) : arg(3);
            s32 rc = s < 0 || !registered(k.modules[s]) ? ke::UNKNOWN_MODULE : stop_check(k.modules[s]);
            if (rc == 0 && !self && s == caller) rc = kKeCanNotStop;
            if (rc == 0 && k.modules[s].entry == 0) rc = kKeCanNotStop;
            if (rc < 0) {
                note_event("modload: %s(%d) -> %d", self ? "SelfStopModule" : "StopModule",
                           self ? static_cast<s32>(k.modules[caller].id) : static_cast<s32>(a0), rc);
                return ret(rc), true;
            }
            Module& m = k.modules[s];
            u32 neg_argc = 0;
            const u32 argv = stop_prepare(*this, m, self, rd_args(*this, argp, arglen), resp, neg_argc);
            note_event("modload: %s %s (id %u) -> entry %08x running", self ? "SelfStopModule" : "StopModule", m.name,
                       m.id, m.entry);
            if (!run_entry_for_caller(*this, static_cast<u32>(s), neg_argc, argv, static_cast<s32>(m.id), site)) {
                if (m.argv_block) mem_free(m.argv_block);
                m.argv_block = 0;
                m.state = mstate::Resident;
            }
            return true;
        }
        case o::UnloadModule: ret(modl::unload_module(*this, static_cast<s32>(a0))); return true;
        case o::SelfUnloadModule: {
            if (in_intr(*this) || k.current == 0) return ret(ke::ILLEGAL_CONTEXT), true;
            const s32 s = slot_by_address(*this, core_->s.gpr[kRa]);
            const s32 rc = s < 0 ? ke::UNKNOWN_MODULE : unload_slot(*this, static_cast<u32>(s));
            note_event("modload: SelfUnloadModule(%s) -> %d", s < 0 ? "?" : k.modules[s].name, rc);
            // Success: the module is gone and its thread is terminated and
            // deleted. Failure: ps2sdk's caller sleeps forever (panic
            // message); the HLE leaves the thread DORMANT.
            exit_current(*this, site, rc >= 0);
            return true;
        }
        case o::LoadModuleBuffer:
        case o::LoadModuleBufferAddress: {
            const auto image = ram_span(a0, kRamSize - (a0 & (kRamSize - 1u)));
            if (image.empty()) return ret(ke::ILLEGAL_OBJECT), true;
            u32 mode = 0, addr = 0;
            if (ordn == o::LoadModuleBufferAddress && arg(1)) {
                if (arg(2) != 0)
                    STUB("iop.modload", "LoadModuleBufferAddress into an AllocLoadMemory area (offset ignored)");
                mode = 2;
                addr = arg(1);
            }
            std::string err;
            char path[32];
            std::snprintf(path, sizeof path, "buffer@%08x", a0);
            const s32 s = load_module(*this, std::span<const u8>(image.data(), image.size()), path, &err, mode, addr);
            if (s < 0) {
                LOG(iop_kernel, "LoadModuleBuffer(%08x): %s", a0, err.c_str());
                note_event("modload: LoadModuleBuffer(%08x) -> %d: %s", a0, s, err.c_str());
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
                if (!registered(m)) continue;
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
            if (s < 0 || !registered(k.modules[s])) return ret(ke::UNKNOWN_MODULE), true;
            write_status(*this, arg(1), k.modules[s]);
            ret(ke::OK);
            return true;
        }
        case o::SearchModuleByName: ret(modl::search_by_name(*this, rd_string(a0, 56))); return true;
        case o::SearchModuleByAddress: ret(modl::search_by_address(*this, a0)); return true;
        case o::AllocLoadMemory: ret(static_cast<s32>(mem_alloc(arg(1), a0, arg(2)))); return true;
        case o::FreeLoadMemory: ret(mem_free(a0)); return true;
        default: return false;
    }
}

}  // namespace ps2::iop::hle
