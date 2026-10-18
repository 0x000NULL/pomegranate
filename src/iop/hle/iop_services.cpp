// IOP HLE, lane R: the rom0/IOPRP RPC servers and the disc-facing exports.
//
// Servers (registered by sif_boot as entries of the HLE queue, iop_rpc.cpp):
//   0x80000001 FILEIO   Sony's SDK 2.x protocol as Disgaea's EE libkernel
//                       speaks it (derived from its client code, see below);
//                       ps2sdk's older fileio protocol (iop/fs/fileio) when the
//                       client never sent the 0xFF init call
//   0x80000003 iopheap  1 alloc, 2 free, 3 load, 4 alloc(size, mode, addr)
//   0x80000006 loadfile 0 MOD_LOAD, 1 ELF_LOAD, 2/3 SET/GET_ADDR, 4/5 MG_MOD/ELF_LOAD,
//                       6 MOD_BUF_LOAD, 7 MOD_STOP, 8 MOD_UNLOAD,
//                       9/10 search, 0xFF version (iop/system/loadfile)
//   0x80000007 iopinfo
//   0x80000592/59A/593/597/595/59C cdvdfsv (iop/cdvd/cdvdfsv, libcdvd-rpc.h)
// All run in interrupt context (sif_interrupt). Work that takes time on
// hardware is a job (RJob) stepped by schedule_timed(rkind::Job): a disc read
// is paced per sector (kCyclesPerSectorDvd/Cd, TODO(verify)) and moved to the
// EE through a 16 KB staging buffer in the HLE area, one SIF0 chunk at a
// time; loadfile's module loads wait for rpc_module_done. A server with a job
// in flight queues further calls (the real servers are single threads).
//
// Sony FILEIO protocol (TODO(verify) against hardware; every layout below is
// what Disgaea's EE fileio client writes/reads):
//   fno 0xFF init: in {ee_result_buf0, ee_result_buf1}, out {"2700", 2}.
//   other fnos: in {sema, res_dest, res_size, args...}; the RPC reply is a
//   4-byte ack (non-zero = accepted). The result follows as a block
//   {sema, fno, res_dest, res_size, result, ...} DMA'd to one of the two EE
//   result buffers, then SIF command 0x80000011 with opt = buffer index; the
//   EE handler copies res_size bytes from block+16 to res_dest and signals
//   sema. open: flags@12 mode@16 name@20[1024]; close: fd@12; read:
//   fd@12 buf@16 size@20 - block+20 = {size1, size2, dest1, dest2,
//   buf1[64], buf2[64]} (the unaligned head/tail, 64-byte lines; the aligned
//   middle is DMA'd straight to buf); lseek: fd@12 offset@16 whence@20.
#include <algorithm>
#include <cstring>
#include <initializer_list>
#include <string>
#include <vector>

#include "common/counters.h"
#include "common/le.h"
#include "common/log.h"
#include "common/memory.h"
#include "disc/block_device.h"
#include "disc/iso9660.h"
#include "iop/hle/iop_hle.h"
#include "iop/hle/iop_hle_kpriv.h"
#include "iop/hle/iop_modload.h"
#include "iop/iop_regs.h"
#include "sif/sif.h"

namespace ps2::iop::hle {

namespace psif = ::ps2::sif;

const rint::HleServer rint::kServerTable[rcfg::kServers] = {
    {0x80000001u, "fileio", rlay::kRecvFileio, 0x900},
    {0x80000003u, "iopheap", rlay::kRecvIopheap, 0x100},
    {0x80000006u, "loadfile", rlay::kRecvLoadfile, 0x448},
    {0x80000007u, "iopinfo", rlay::kRecvIopinfo, 0x40},
    {0x80000592u, "cdvdfsv init", rlay::kRecvCd592, 0x10},
    {0x8000059Au, "cdvdfsv diskready", rlay::kRecvCd59A, 0x10},
    {0x80000593u, "cdvdfsv S-cmd", rlay::kRecvCd593, 0x420},
    {0x80000597u, "cdvdfsv searchfile", rlay::kRecvCd597, 0x140},
    {0x80000595u, "cdvdfsv N-cmd", rlay::kRecvCd595, 0x400},
    {0x8000059Cu, "cdvdfsv diskready2", rlay::kRecvCd59C, 0x10},
};

namespace {

enum Srv : unsigned { kFileio, kIopheap, kLoadfile, kIopinfo, kCd592, kCd59A, kCd593, kCd597, kCd595, kCd59C };

// newlib errno values (ioman returns -errno).
constexpr s32 kENOENT = 2, kEBADF = 9, kENODEV = 19, kEISDIR = 21, kEINVAL = 22, kEMFILE = 24, kEROFS = 30,
              kENOSYS = 88;
// kerr.h
constexpr s32 kKeNoFile = -203, kKeIllegalObject = -201, kKeError = -1;

/// "rom0:ROMVER" ("VVVVRTYYYYMMDD\n"). TODO(verify): psdevwiki "ROM" lists
/// 0170AC20030325 for NTSC-U v1.70 (SCPH-50001); 20030227 is the PAL date.
constexpr char kRomVer[] = "0170AC20030227\n";

/// Disc read pacing in EE cycles per 2048-byte sector: 4x DVD / 24x CD
/// (iop_regs.h cdvd_speed; TODO(verify): no seek or spin-up time modelled).
constexpr u64 kEeHz = 294'912'000;
constexpr u64 kCyclesPerSectorDvd = kEeHz * 2048 / cdvd_speed::DVD_BYTES_PER_SEC;
constexpr u64 kCyclesPerSectorCd = kEeHz * 2048 / cdvd_speed::CD_BYTES_PER_SEC;
constexpr u64 kPollCycles = 1024;
constexpr u64 kMinJobDelay = 256;

constexpr u32 kFioResultCmd = 0x80000011u;
constexpr u32 kFioVersion = 0x30303732u;  ///< "2700" (IOPRP270's FILEIO; the EE compares it)
constexpr u32 kLoadfileVersion = 0x30303732u;
/// Boot-ROM cdvdfsv / cdvdman versions for the init reply before any IOPRP
/// reboot (after one, the image's own modules answer). TODO(verify): the real
/// BIOS values; 2.00 because Star Wars Battlefront's loader (sceCdInit before
/// its DNAS280 reboot) rejects a major version below 2 (M6).
constexpr u32 kCdvdfsvVer = 0x0200u, kCdvdmanVer = 0x0200u;

// cdvdman constants (libcdvd-common.h)
constexpr s32 kDiskPs2Cd = 0x12, kDiskPs2Dvd = 0x14, kNoDisc = 0x00;
/// SCECdFunc* (libcdvd-common.h): the argument cdvdman passes to the
/// sceCdCallback function when a command completes.
constexpr u32 kFuncRead = 1, kFuncSeek = 4, kFuncStandby = 5, kFuncStop = 6, kFuncPause = 7, kFuncBreak = 8;
constexpr s32 kStatPause = 0x0A, kStatShellOpen = 0x01;
constexpr s32 kCdComplete = 2, kCdNotReady = 6;

u64 cycles_per_sector(const IopHle& h) {
    const disc::Iso9660* iso = h.disc();
    if (iso && iso->device() && iso->device()->media() == disc::Media::CD) return kCyclesPerSectorCd;
    return kCyclesPerSectorDvd;
}

s32 disc_type(const IopHle& h) {
    const disc::Iso9660* iso = h.disc();
    if (!iso || !iso->device()) return kNoDisc;
    return iso->device()->media() == disc::Media::CD ? kDiskPs2Cd : kDiskPs2Dvd;
}

// --- IOP RAM helpers -------------------------------------------------------------------------

void zero_ram(IopHle& h, u32 addr, u32 n) {
    std::span<u8> sp = h.ram_span(addr, n);
    if (!sp.empty()) std::memset(sp.data(), 0, sp.size());
}

void put_bytes(IopHle& h, u32 addr, const u8* src, u32 n) {
    std::span<u8> sp = h.ram_span(addr, n);
    if (!sp.empty()) std::memcpy(sp.data(), src, n);
}

std::string buf_string(IopHle& h, u32 addr, u32 max) { return h.rd_string(addr, max); }

// --- disc bytes --------------------------------------------------------------------------------

/// Copy [offset, offset+n) of the extent at `lsn` into host memory.
bool disc_read(const IopHle& h, u32 lsn, u32 offset, u32 n, u8* out) {
    const disc::Iso9660* iso = h.disc();
    if (!iso || !iso->device()) return false;
    disc::BlockDevice* dev = iso->device();
    u8 sec[2048];
    u32 done = 0;
    while (done < n) {
        const u32 pos = offset + done;
        const u32 lba = lsn + pos / 2048;
        const u32 in = pos % 2048;
        if (!dev->read_sector(lba, sec)) return false;
        const u32 chunk = std::min<u32>(2048 - in, n - done);
        std::memcpy(out + done, sec + in, chunk);
        done += chunk;
    }
    return true;
}

/// sceCdReadDvdDualInfo's layer1_start for a flat image, 0 = single layer.
/// The drive reads it from the disc's physical format (ps2sdk cdvdman
/// DvdDual_infochk: the TOC). A flat image has no TOC, but layer 1 of a
/// dual-layer PS2 DVD carries its own ISO9660 volume whose descriptor sits
/// at layer1_start + 16: Gran Turismo 4 reads its GT4L1.VOL volume from
/// there (0x548e20), and its image has that descriptor right at the end of
/// the first volume (volume space 0x1418c0), i.e. layer1_start = 0x1418b0.
/// With it Midnight Club 3 finds its layer-1 movies (ROCKSTAR.PSS, DECISIONS
/// #71) and God of War II its title movie. TODO(verify): a layer 0 longer
/// than its first volume.
u32 dvd_layer1_start(const IopHle& h) {
    if (disc_type(h) != kDiskPs2Dvd) return 0;
    const disc::Iso9660* iso = h.disc();
    const u32 v0 = iso->volume_sectors();
    if (v0 <= 16 || v0 >= iso->device()->sector_count()) return 0;
    u8 pvd[6];
    if (!disc_read(h, v0, 0, sizeof pvd, pvd) || std::memcmp(pvd, "\1CD001", 6) != 0) return 0;
    return v0 - 16;
}

// --- descriptors ---------------------------------------------------------------------------------

std::string upper(std::string s) {
    for (char& c : s)
        if (c >= 'a' && c <= 'z') c = static_cast<char>(c - 'a' + 'A');
    return s;
}

/// Split "dev0:path" -> ("dev0", "path"); no colon -> ("", name). A disc
/// path keeps whatever follows the colon ("cdrom0:\X", "cdrom0:X",
/// "cdrom:X;1"): Iso9660::find normalises it (ECMA-119 separators, ";n",
/// trailing '.', duplicate separators).
void split_device(const std::string& name, std::string& dev, std::string& path) {
    const size_t c = name.find(':');
    if (c == std::string::npos) {
        dev.clear();
        path = name;
        return;
    }
    dev = name.substr(0, c);
    path = name.substr(c + 1);
}

/// "cdrom" / "cdromN" (cdvdman's ioman device, any unit number).
bool is_cdrom(const std::string& dev) {
    const std::string d = upper(dev);
    if (d.rfind("CDROM", 0) != 0) return false;
    for (size_t i = 5; i < d.size(); ++i)
        if (d[i] < '0' || d[i] > '9') return false;
    return true;
}

bool is_rom(const std::string& dev) {
    const std::string d = upper(dev);
    return d == "ROM0" || d == "ROM";
}

bool lle_driver(const IopHle& h, const std::string& dev) {
    std::string d = dev;
    while (!d.empty() && d.back() >= '0' && d.back() <= '9') d.pop_back();
    for (const RDriver& drv : h.r.drivers)
        if (drv.used && d == drv.name) return true;
    return false;
}

constexpr u32 kFirstFd = 3;  // 0..2: ioman's stdio (tty) descriptors

RFd* fd_get(IopHle& h, s32 fd) {
    if (fd < static_cast<s32>(kFirstFd) || fd >= static_cast<s32>(rcfg::kFds)) return nullptr;
    RFd& f = h.r.fds[fd];
    return f.dev == fdev::None ? nullptr : &f;
}

/// ioman open semantics over the HLE devices. `lle` is set when the device
/// is one an LLE module registered (AddDrv): the caller decides.
s32 fd_open(IopHle& h, const std::string& name, u32 flags, bool dir, bool* lle) {
    if (lle) *lle = false;
    std::string dev, path;
    split_device(name, dev, path);
    const bool writing = (flags & 3u) == 2u || (flags & 3u) == 3u || (flags & 0x0200u) != 0;
    u8 kind = fdev::None;
    u32 lsn = 0, size = 0;
    bool is_dir = false;
    if (is_cdrom(dev)) {
        const disc::Iso9660* iso = h.disc();
        if (!iso) return -kENODEV;
        if (writing) return -kEROFS;
        const disc::DirEntry* e = iso->find(path.empty() ? std::string("\\") : path);
        if (!e) return -kENOENT;
        if (e->is_dir && !dir) return -kEISDIR;
        kind = fdev::Cdrom;
        lsn = e->lba;
        size = e->size;
        is_dir = e->is_dir;
    } else if (is_rom(dev)) {
        if (writing) return -kEROFS;
        std::string p = upper(path);
        const size_t semi = p.find(';');
        if (semi != std::string::npos) p.erase(semi);
        if (p != "ROMVER") return -kENOENT;
        kind = fdev::Rom;
        size = sizeof kRomVer - 1;
    } else if (lle_driver(h, dev)) {
        if (lle) *lle = true;
        return -kENODEV;
    } else {
        return -kENODEV;
    }
    for (u32 i = kFirstFd; i < rcfg::kFds; ++i) {
        RFd& f = h.r.fds[i];
        if (f.dev != fdev::None) continue;
        std::memset(&f, 0, sizeof f);
        f.dev = kind;
        f.is_dir = is_dir ? 1 : 0;
        f.lsn = lsn;
        f.size = size;
        ++h.r.fio_opens;
        return static_cast<s32>(i);
    }
    return -kEMFILE;
}

s32 fd_close(IopHle& h, s32 fd) {
    RFd* f = fd_get(h, fd);
    if (!f) return -kEBADF;
    std::memset(f, 0, sizeof *f);
    return 0;
}

s32 fd_lseek(IopHle& h, s32 fd, s32 off, u32 whence) {
    RFd* f = fd_get(h, fd);
    if (!f) return -kEBADF;
    s64 base = 0;
    if (whence == 1)
        base = f->pos;
    else if (whence == 2)
        base = f->size;
    else if (whence != 0)
        return -kEINVAL;
    const s64 p = base + off;
    if (p < 0 || p > 0x7FFFFFFF) return -kEINVAL;
    f->pos = static_cast<u32>(p);
    return static_cast<s32>(f->pos);
}

/// Read up to n bytes at the descriptor's position into host memory.
s32 fd_read_host(IopHle& h, RFd& f, u8* out, u32 n) {
    const u32 avail = f.pos < f.size ? f.size - f.pos : 0;
    n = std::min(n, avail);
    if (n == 0) return 0;
    if (f.dev == fdev::Rom) {
        std::memcpy(out, kRomVer + f.pos, n);
    } else if (!disc_read(h, f.lsn, f.pos, n, out)) {
        return -5;  // EIO
    }
    f.pos += n;
    return static_cast<s32>(n);
}

/// Read into IOP RAM (bounded by the RAM end).
s32 fd_read_ram(IopHle& h, RFd& f, u32 addr, u32 n) {
    std::span<u8> sp = h.ram_span(addr, n);
    if (sp.empty() && n) return -kEINVAL;
    return fd_read_host(h, f, sp.data(), n);
}

u32 sectors_touched(const RFd& f, u32 n) {
    if (f.dev != fdev::Cdrom || n == 0) return 0;
    const u32 first = f.pos / 2048, last = (f.pos + n - 1) / 2048;
    return last - first + 1;
}

// --- replies ------------------------------------------------------------------------------------

/// Reply with `words` (the rest of the client's recv_size is zero). Every
/// reply payload gets its own ring slot: SIF0 copies it only when the EE's
/// ch5 consumes the transfer.
void reply_words(IopHle& h, const RCall& c, std::initializer_list<u32> words) {
    const u32 buf = rint::reply_slot(h);
    u32 i = 0;
    for (u32 v : words) h.wr32(buf + 4 * i++, v);
    rint::rpc_reply(h, c, buf, std::min(c.recv_size, rlay::kReplyCap));
}

/// Reply with a slot the server filled (from rint::reply_slot).
void reply_out(IopHle& h, const RCall& c, u32 slot) {
    rint::rpc_reply(h, c, slot, std::min(c.recv_size, rlay::kReplyCap));
}

// --- jobs ---------------------------------------------------------------------------------------

RJob* job_new(IopHle& h, u8 kind, unsigned server, const RCall& c, u32* idx_out) {
    for (u32 i = 0; i < rcfg::kJobs; ++i) {
        RJob& j = h.r.jobs[i];
        if (j.used) continue;
        std::memset(&j, 0, sizeof j);
        j.used = 1;
        j.kind = kind;
        j.server = static_cast<u8>(server);
        j.call = c;
        h.r.servers[server].busy = 1;
        *idx_out = i;
        return &j;
    }
    LOG_ONCE(sif, "HLE server job table full");
    STUB("iop.rpc", "HLE job table full (call answered with an error)");
    return nullptr;
}

void run_call(IopHle& h, unsigned server, const RCall& c, Site site);

/// The job's server is free again: run the next queued call.
void job_done(IopHle& h, u32 idx) {
    RJob& j = h.r.jobs[idx];
    const unsigned server = j.server;
    std::memset(&j, 0, sizeof j);
    RServer& s = h.r.servers[server];
    s.busy = 0;
    while (!s.busy && s.npending) {
        RCall c = s.pending[0];
        for (u32 i = 1; i < s.npending; ++i) s.pending[i - 1] = s.pending[i];
        --s.npending;
        std::memset(&s.pending[s.npending], 0, sizeof(RCall));
        run_call(h, server, c, Site::BetweenInstructions);
    }
}

void job_at(IopHle& h, u32 idx, u64 delay) {
    h.schedule_timed(rkind::Job, idx, static_cast<Cycles>(rint::now(h) + std::max<u64>(delay, 1)));
}

/// Is the job's last staged chunk out of the staging buffer?
bool stage_free(IopHle& h, const RJob& j) {
    if (j.phase == 0) return true;
    if (j.dma_id == 0) return false;  // still in the backlog
    return h.sif_->iop_dma_stat(static_cast<s32>(j.dma_id)) == -1;
}

// --- FILEIO ----------------------------------------------------------------------------------------

/// Sony protocol: the result block (+ command 0x80000011).
void fio_result(IopHle& h, u32 sema, u32 fno, u32 res_dest, u32 res_size, s32 result, u32 extra_bytes) {
    if (!h.r.fio_init) return;
    const u32 slot = h.r.fio_next;
    h.r.fio_next ^= 1u;
    const u32 blk = rlay::kFioBlock + slot * 0x440u;
    h.wr32(blk + 0, sema);
    h.wr32(blk + 4, fno);
    h.wr32(blk + 8, res_dest);
    h.wr32(blk + 12, std::min<u32>(res_size, 0x420));
    h.wr32(blk + 16, static_cast<u32>(result));
    const u32 bytes = std::min<u32>(0x440, std::max<u32>(16 + std::min<u32>(res_size, 0x420), 16 + extra_bytes));
    rint::dma_to_ee(h, blk, h.r.fio_slot[slot], bytes);
    const u32 pkt = rint::ring_slot(h);
    h.wr32(pkt + 12, slot);
    rint::send_cmd(h, kFioResultCmd, pkt, 16, 0, 0, 0, true);
}

/// getstat over the HLE devices: fills the 64-byte io_stat at IOP `out`
/// {mode, attr, size, ctime[8], atime[8], mtime[8], hisize, private[6]} the
/// way cdvdman's cdrom driver does (ps2sdk iop/cdvd/cdvdman cdrom_getstat:
/// mode IFREG or IFDIR|IX*, plus IR*). It returns 0, not that driver's 1:
/// Shadow of the Colossus (0x1013f8) treats any non-zero getstat result as
/// a failure. TODO(verify): the result Sony's FILEIO passes back, and the
/// times, left 0 (cdvdman copies the directory record's date; DirEntry has
/// none).
s32 fio_getstat(IopHle& h, const std::string& name, u32 out) {
    std::string dev, path;
    split_device(name, dev, path);
    if (!is_cdrom(dev)) return -kENODEV;
    const disc::Iso9660* iso = h.disc();
    if (!iso) return -kENODEV;
    const disc::DirEntry* e = iso->find(path.empty() ? std::string("\\") : path);
    if (!e) return -kENOENT;
    constexpr u32 kIfReg = 0x2000, kIfDir = 0x1000, kIxAll = 0x49, kIrAll = 0x124;
    h.wr32(out, (e->is_dir ? kIfDir | kIxAll : kIfReg) | kIrAll);
    h.wr32(out + 8, e->size);
    return 0;
}

void fio_read_start(IopHle& h, const RCall& c, bool sony, Site site);

void fileio_call(IopHle& h, const RCall& c, Site site) {
    const u32 in = rlay::kRecvFileio;
    if (c.fno == 0xFF) {
        // One word per EE result buffer. An EE library that sends a single
        // buffer (4 bytes) gets every result there; reading the second word
        // anyway alternated half the results to a stale address (Gran
        // Turismo 3's launcher: its stack, DECISIONS #100). TODO(verify):
        // the reply's buffer count (2) for a one-buffer client.
        h.r.fio_slot[0] = h.rd32(in);
        h.r.fio_slot[1] = c.send_size >= 8 ? h.rd32(in + 4) : h.r.fio_slot[0];
        h.r.fio_init = 1;
        h.r.fio_next = 0;
        reply_words(h, c, {h.r.fio_version ? h.r.fio_version : kFioVersion, 2});
        return;
    }
    if (!h.r.fio_init) {
        // ps2sdk's fileio protocol (iop/fs/fileio/src/fileio.c).
        switch (c.fno) {
            case 0: {  // open {mode, name[256]}
                const std::string name = buf_string(h, in + 4, 256);
                const s32 fd = fd_open(h, name, h.rd32(in), false, nullptr);
                h.note_event("fileio open \"%s\" -> %d", name.c_str(), fd);
                reply_words(h, c, {static_cast<u32>(fd)});
                return;
            }
            case 1: reply_words(h, c, {static_cast<u32>(fd_close(h, static_cast<s32>(h.rd32(in))))}); return;
            case 2: fio_read_start(h, c, false, site); return;
            case 4:
                reply_words(h, c,
                            {static_cast<u32>(fd_lseek(h, static_cast<s32>(h.rd32(in)), static_cast<s32>(h.rd32(in + 4)),
                                                       h.rd32(in + 8)))});
                return;
            default:
                STUB("iop.fileio", "ps2sdk-protocol function not implemented (-ENOSYS)");
                reply_words(h, c, {static_cast<u32>(-kENOSYS)});
                return;
        }
    }
    const u32 sema = h.rd32(in), res_dest = h.rd32(in + 4), res_size = h.rd32(in + 8);
    switch (c.fno) {
        case 0: {
            const std::string name = buf_string(h, in + 20, 1024);
            const s32 fd = fd_open(h, name, h.rd32(in + 12), false, nullptr);
            h.note_event("fileio open \"%s\" -> %d", name.c_str(), fd);
            reply_words(h, c, {1});
            fio_result(h, sema, 0, res_dest, res_size, fd, 0);
            return;
        }
        case 1:
            reply_words(h, c, {1});
            fio_result(h, sema, 1, res_dest, res_size, fd_close(h, static_cast<s32>(h.rd32(in + 12))), 0);
            return;
        case 2:
            reply_words(h, c, {1});
            fio_read_start(h, c, true, site);
            return;
        case 3: {
            const RFd* f = fd_get(h, static_cast<s32>(h.rd32(in + 12)));
            reply_words(h, c, {1});
            fio_result(h, sema, 3, res_dest, res_size, f ? -kEROFS : -kEBADF, 0);
            return;
        }
        case 4: {
            const s32 r = fd_lseek(h, static_cast<s32>(h.rd32(in + 12)), static_cast<s32>(h.rd32(in + 16)),
                                   h.rd32(in + 20));
            reply_words(h, c, {1});
            fio_result(h, sema, 4, res_dest, res_size, r, 0);
            return;
        }
        case 12: {  // getstat {stat_ptr@12, name@16}
            // Block +20 = stat_ptr, +24 = the 64-byte io_stat the EE handler
            // copies there (Shadow of the Colossus's client, 0x10a5d4).
            const u32 slot = h.r.fio_next;
            const u32 blk = rlay::kFioBlock + slot * 0x440u;
            zero_ram(h, blk, 0x440);
            h.wr32(blk + 20, h.rd32(in + 12));
            reply_words(h, c, {1});
            fio_result(h, sema, 12, res_dest, res_size, fio_getstat(h, buf_string(h, in + 16, 1024), blk + 24), 72);
            return;
        }
        default:
            LOG(sif, "FILEIO fno %u not implemented", c.fno);
            STUB("iop.fileio", "Sony-protocol function not implemented (-ENOSYS)");
            reply_words(h, c, {1});
            fio_result(h, sema, c.fno, res_dest, res_size, -kENOSYS, 0);
            return;
    }
}

/// FILEIO read: validate, split head/middle/tail, then pace.
void fio_read_start(IopHle& h, const RCall& c, bool sony, Site) {
    const u32 in = rlay::kRecvFileio;
    const s32 fd = static_cast<s32>(h.rd32(in + (sony ? 12u : 0u)));
    const u32 ptr = h.rd32(in + (sony ? 16u : 4u));
    const s32 size = static_cast<s32>(h.rd32(in + (sony ? 20u : 8u)));
    RFd* f = fd_get(h, fd);
    if (!f || size < 0) {
        const s32 err = f ? -kEINVAL : -kEBADF;
        if (sony)
            fio_result(h, h.rd32(in), 2, h.rd32(in + 4), h.rd32(in + 8), err, 0);
        else
            reply_words(h, c, {static_cast<u32>(err)});
        return;
    }
    u32 idx = 0;
    RJob* j = job_new(h, jkind::FioRead, kFileio, c, &idx);
    if (!j) {
        if (sony)
            fio_result(h, h.rd32(in), 2, h.rd32(in + 4), h.rd32(in + 8), -5, 0);
        else
            reply_words(h, c, {static_cast<u32>(-5)});
        return;
    }
    const u32 line = sony ? 64u : 16u;
    const u32 avail = f->pos < f->size ? f->size - f->pos : 0;
    const u32 total = std::min(static_cast<u32>(size), avail);
    j->fd = static_cast<u32>(fd);
    j->ee_ptr = ptr;
    j->total = total;
    j->lsn = sony ? 1u : 0u;  // protocol flag for the steps
    if (total >= line) {
        j->head = (ptr & (line - 1)) ? line - (ptr & (line - 1)) : 0;
        const u32 end = ptr + total;
        const u32 tail_start = end & ~(line - 1);
        j->mid = tail_start - (ptr + j->head);
        j->tail = end - tail_start;
    } else {
        j->head = total;
    }
    if (sony) {
        j->sema = h.rd32(in);
        j->res_dest = h.rd32(in + 4);
        j->res_size = h.rd32(in + 8);
    } else {
        j->res_dest = h.rd32(in + 12);  // struct _fio_read_data * on the EE
    }
    const u64 delay = static_cast<u64>(sectors_touched(*f, total)) * cycles_per_sector(h);
    h.r.cd_sectors += sectors_touched(*f, total);
    // The head bytes come first in the file: read them now and park them
    // until the result block is built at the finish.
    u8 tmp[64]{};
    if (j->head) fd_read_host(h, *f, tmp, std::min<u32>(j->head, sizeof tmp));
    put_bytes(h, rlay::kFioHead, tmp, sizeof tmp);
    job_at(h, idx, std::max<u64>(delay, kMinJobDelay));
}

void fio_read_step(IopHle& h, u32 idx) {
    RJob& j = h.r.jobs[idx];
    RFd* f = fd_get(h, static_cast<s32>(j.fd));
    const bool sony = j.lsn != 0;
    if (!stage_free(h, j)) {
        job_at(h, idx, kPollCycles);
        return;
    }
    if (f && j.done < j.mid) {
        const u32 chunk = std::min(j.mid - j.done, rlay::kStageSize);
        std::span<u8> st = h.ram_span(rlay::kFioStage, chunk);
        if (!st.empty()) fd_read_host(h, *f, st.data(), chunk);
        j.phase = 1;
        j.dma_id = 0;
        rint::dma_to_ee(h, rlay::kFioStage, j.ee_ptr + j.head + j.done, chunk, idx + 1);
        j.done += chunk;
        job_at(h, idx, static_cast<u64>(chunk) * psif::kEeCyclesPerByte + kMinJobDelay);
        return;
    }
    // Finish: the tail, then the head/tail block and the result.
    u8 tail[64]{};
    if (f && j.tail) fd_read_host(h, *f, tail, std::min<u32>(j.tail, sizeof tail));
    u8 head[64]{};
    std::span<u8> hs = h.ram_span(rlay::kFioHead, 64);
    if (!hs.empty()) std::memcpy(head, hs.data(), std::min<u32>(j.head, 64));
    const s32 result = static_cast<s32>(j.head + j.done + j.tail);
    const u32 dest2 = (j.ee_ptr + j.total) & ~((sony ? 64u : 16u) - 1u);
    if (sony) {
        const u32 slot = h.r.fio_next;
        const u32 blk = rlay::kFioBlock + slot * 0x440u;
        zero_ram(h, blk, 0x440);
        h.wr32(blk + 20, j.head);
        h.wr32(blk + 24, j.tail);
        h.wr32(blk + 28, j.ee_ptr);
        h.wr32(blk + 32, dest2);
        put_bytes(h, blk + 36, head, 64);
        put_bytes(h, blk + 100, tail, 64);
        fio_result(h, j.sema, 2, j.res_dest, j.res_size, result, 164);
    } else {
        // ps2sdk: read_data_out {size1, size2, dest1, dest2, buf1[16], buf2[16]} -> read_data
        const u32 rdo = rlay::kFioBlock;
        zero_ram(h, rdo, 48);
        h.wr32(rdo + 0, j.head);
        h.wr32(rdo + 4, j.tail);
        h.wr32(rdo + 8, j.ee_ptr);
        h.wr32(rdo + 12, j.tail ? dest2 : 0);
        put_bytes(h, rdo + 16, head, 16);
        put_bytes(h, rdo + 32, tail, 16);
        rint::dma_to_ee(h, rdo, j.res_dest, 48);
        reply_words(h, j.call, {static_cast<u32>(result)});
    }
    job_done(h, idx);
}

// --- iopheap / iopinfo -----------------------------------------------------------------------------

void iopheap_call(IopHle& h, const RCall& c) {
    const u32 in = rlay::kRecvIopheap;
    switch (c.fno) {
        case 1:
            reply_words(h, c, {h.mem_alloc(h.rd32(in), 0, 0)});
            return;
        case 2:
            reply_words(h, c, {static_cast<u32>(h.mem_free(h.rd32(in)))});
            return;
        case 3: {  // {addr, path[252]}: load a whole file into IOP RAM
            const u32 addr = h.rd32(in);
            const std::string path = buf_string(h, in + 4, 252);
            const s32 fd = fd_open(h, path, 1, false, nullptr);
            s32 res = -1;
            if (fd >= 0) {
                RFd* f = fd_get(h, fd);
                if (f && fd_read_ram(h, *f, addr, f->size) >= 0) res = 0;
                fd_close(h, fd);
            }
            h.note_event("iopheap load \"%s\" at %08x -> %d", path.c_str(), addr, res);
            reply_words(h, c, {static_cast<u32>(res)});
            return;
        }
        case 4:  // {size, mode, addr} (TODO(verify): order from Disgaea's client)
            reply_words(h, c, {h.mem_alloc(h.rd32(in), h.rd32(in + 4), h.rd32(in + 8))});
            return;
        case 6: {
            // M6: no arguments, one word back that Tales of the Abyss's EE
            // compares with the 0x7D010 bytes it needs before loading its
            // modules: a free-memory query. TODO(verify): Sony's iopheap
            // server is undocumented; answered as sysmem's
            // QueryMaxFreeMemSize (the largest free block).
            u32 m = 0;
            for (u32 i = 0; i < h.k.nblocks && i < kcfg::kMemBlocks; ++i)
                if (!h.k.blocks[i].used && h.k.blocks[i].size > m) m = h.k.blocks[i].size;
            reply_words(h, c, {m});
            return;
        }
        default:
            LOG(sif, "iopheap fno %u not implemented", c.fno);
            STUB("iop.iopheap", "function not implemented (0)");
            reply_words(h, c, {0});
            return;
    }
}

void iopinfo_call(IopHle& h, const RCall& c) {
    if (c.fno == 1) {
        // QueryBootMode(6) absent -> 0x800, else its first halfword & 0xFFFC
        // (ps2sdk iop/fs/fileio/src/fileio.c iopinfo_rpc_querybootmode).
        reply_words(h, c, {0x800});
        return;
    }
    STUB("iop.iopinfo", "function not implemented (0)");
    reply_words(h, c, {0});
}

// --- loadfile --------------------------------------------------------------------------------------

/// Bytes an IRX image in IOP RAM spans (ELF headers, program and section
/// data), or 0 if it is not an ELF.
u32 irx_extent(IopHle& h, u32 ptr) {
    if (h.rd32(ptr) != 0x464C457Fu) return 0;
    auto h16 = [&](u32 a) { return static_cast<u32>(h.rd16(a)); };
    const u32 phoff = h.rd32(ptr + 0x1C), shoff = h.rd32(ptr + 0x20);
    const u32 phent = h16(ptr + 0x2A), phnum = h16(ptr + 0x2C), shent = h16(ptr + 0x2E), shnum = h16(ptr + 0x30);
    const u64 kMax = IopMemory::kRamSize;
    u64 end = 0x34;
    if (phnum && phent >= 32) {
        end = std::max<u64>(end, static_cast<u64>(phoff) + static_cast<u64>(phnum) * phent);
        for (u32 i = 0; i < phnum && i < 64; ++i) {
            const u32 e = ptr + phoff + i * phent;
            if (static_cast<u64>(phoff) + i * phent >= kMax) break;
            end = std::max<u64>(end, static_cast<u64>(h.rd32(e + 4)) + h.rd32(e + 16));
        }
    }
    if (shnum && shent >= 40) {
        end = std::max<u64>(end, static_cast<u64>(shoff) + static_cast<u64>(shnum) * shent);
        for (u32 i = 0; i < shnum && i < 256; ++i) {
            if (static_cast<u64>(shoff) + i * shent >= kMax) break;
            const u32 e = ptr + shoff + i * shent;
            if (h.rd32(e + 4) == 8) continue;  // SHT_NOBITS
            end = std::max<u64>(end, static_cast<u64>(h.rd32(e + 16)) + h.rd32(e + 20));
        }
    }
    const u64 room = kMax - (ptr & (IopMemory::kRamSize - 1u));
    return static_cast<u32>(std::min<u64>(end, room));
}

std::string args_of(IopHle& h, u32 addr, u32 len) {
    len = std::min<u32>(len, 252);
    std::string a(len, '\0');
    for (u32 i = 0; i < len; ++i) a[i] = static_cast<char>(h.rd8(addr + i));
    return a;
}

void loadfile_start(IopHle& h, const RCall& c, std::span<const u8> image, const std::string& path,
                    const std::string& args, Site site) {
    u32 idx = 0;
    RJob* j = job_new(h, jkind::ModLoad, kLoadfile, c, &idx);
    if (!j) {
        reply_words(h, c, {static_cast<u32>(kKeError), 0});
        return;
    }
    j->token = 0x52000000u | (idx << 16) | (++h.r.job_seq & 0xFFFFu);
    std::string err;
    const s32 id = h.module_load_start(image, path, args, j->token, site, &err);
    if (id < 0) {
        h.note_event("loadfile %s: load failed (%d: %s)", path.c_str(), id, err.c_str());
        reply_words(h, c, {static_cast<u32>(id), 0});
        job_done(h, idx);
    }
}

// --- loadfile ELF_LOAD / MG_ELF_LOAD ---------------------------------------------------------------
//
// M8 (lane G), ps2sdk iop/system/loadfile eeelfloader.c: the IOP reads an EE
// ELF and SIF-DMAs it into EE memory. "all": every PT_LOAD program header
// with a non-zero p_filesz, p_filesz bytes each (no bss clearing: the EE's
// crt0 does that); any such header below 0x80000 is KE_ILLEGAL_OBJECT.
// Otherwise the one section named `secname` (sh_addr below 0x80000 is
// KE_ILLEGAL_OBJECT). Reply (t_ExecData) {epc = e_entry, gp = 0, 0, ...};
// on an error {0, 0, 0, KE_*} (the EE sees epc 0: -SCE_ELOADMISS). The file
// goes through a staging block (loadfile allocates 128 KB ALLOC_LAST and
// alternates two halves; the HLE uses one 64 KB half and waits for each
// chunk's SIF0 DMA), paced like a disc read. The job is a jkind::ModLoad
// job tagged by kElfTokenTag (rpc_module_done never matches it).

constexpr u32 kElfTokenTag = 0x45000000u;  ///< 'E' | job slot
constexpr u32 kElfStage = 0x10000u;

/// Header checks of eeelfloader.c check_elf_header / check_elf_architecture.
bool elf_header_ok(const u8* eh) {
    if (eh[0] != 0x7F || eh[1] != 'E' || eh[2] != 'L' || eh[3] != 'F') return false;
    if (eh[4] != 1 || eh[5] != 1 || le16(eh + 16) != 2 || le16(eh + 18) != 8) return false;
    if (le16(eh + 40) != 52 || le16(eh + 42) != 32) return false;
    return le16(eh + 48) == 0 || le16(eh + 46) == 40;
}

void elf_step(IopHle& h, u32 idx);

/// Validate and start an ELF load; replies itself on an error.
void elf_load_start(IopHle& h, const RCall& c, bool mg) {
    const u32 in = rlay::kRecvLoadfile;
    const std::string path = buf_string(h, in + 8, 252);
    const std::string sec = buf_string(h, in + 260, 252);
    auto fail = [&](s32 err, const char* why) {
        h.note_event("loadfile %s %s (%s): %d %s", mg ? "MG_ELF_LOAD" : "ELF_LOAD", path.c_str(), sec.c_str(), err, why);
        reply_words(h, c, {0, 0, 0, mg ? 0u : static_cast<u32>(err)});
    };
    if (mg && sec != "all") return fail(kint::ke::ILLEGAL_MODE, "MagicGate ELFs load \"all\" only");
    std::string dev, rest;
    split_device(path, dev, rest);
    const disc::DirEntry* e = is_cdrom(dev) && h.disc() ? h.disc()->find(rest) : nullptr;
    if (!e || e->is_dir) return fail(kint::ke::NOFILE, "not found");
    u8 eh[52];
    if (e->size < sizeof eh || !disc_read(h, e->lba, 0, sizeof eh, eh)) return fail(kint::ke::FILEERR, "short file");
    if (!elf_header_ok(eh)) {
        // TODO(verify): MG_ELF_LOAD is secrman's KELF path; the HLE has no
        // MagicGate decryption, so it accepts a plain ELF exactly like
        // ELF_LOAD and rejects anything else (an encrypted KELF) here.
        return fail(kint::ke::ILLEGAL_OBJECT, "not an EE ELF (or an encrypted KELF)");
    }
    const u32 entry = le32(eh + 24), phoff = le32(eh + 28), shoff = le32(eh + 32);
    const u32 phnum = le16(eh + 44), shnum = le16(eh + 48), shstrndx = le16(eh + 50);
    u32 seg_off = 0, seg_addr = 0, seg_size = 0;
    const bool all = sec == "all";
    if (all) {
        for (u32 i = 0; i < phnum; ++i) {
            u8 ph[32];
            if (!disc_read(h, e->lba, phoff + 32 * i, 32, ph)) return fail(kint::ke::FILEERR, "program headers");
            if (le32(ph) == 1 && le32(ph + 16) && le32(ph + 8) < 0x80000u)
                return fail(kint::ke::ILLEGAL_OBJECT, "segment below 0x80000");
        }
    } else {
        // elf_load_single_section: find the named section via .shstrtab.
        u8 sh[40];
        if (shstrndx >= shnum || !disc_read(h, e->lba, shoff + 40 * shstrndx, 40, sh))
            return fail(kint::ke::FILEERR, "section headers");
        if (le32(sh + 4) != 3 || le32(sh + 8) != 0 || le32(sh + 24) != 0 || le32(sh + 28) != 0)
            return fail(kint::ke::ILLEGAL_OBJECT, "bad .shstrtab");
        const u32 names = le32(sh + 20);
        if (names >= (1u << 20)) return fail(kint::ke::FILEERR, "section names");
        std::vector<u8> strtab(names + 1u, 0);
        if (!disc_read(h, e->lba, le32(sh + 16), names, strtab.data()))
            return fail(kint::ke::FILEERR, "section names");
        bool found = false;
        for (u32 i = 0; i < shnum && !found; ++i) {
            if (!disc_read(h, e->lba, shoff + 40 * i, 40, sh)) return fail(kint::ke::FILEERR, "section headers");
            const u32 nm = le32(sh);
            if (nm < strtab.size() && sec == reinterpret_cast<const char*>(&strtab[nm]) && le32(sh + 20)) {
                found = true;
                seg_addr = le32(sh + 12);
                seg_off = le32(sh + 16);
                seg_size = le32(sh + 20);
            }
        }
        if (!found || seg_addr < 0x80000u) return fail(kint::ke::ILLEGAL_OBJECT, "no such section");
    }
    const u32 stage = h.mem_alloc(kElfStage, 1, 0);  // ALLOC_LAST, as loadfile
    if (!stage) return fail(kint::ke::NO_MEMORY, "no staging memory");
    u32 idx = 0;
    RJob* j = job_new(h, jkind::ModLoad, kLoadfile, c, &idx);
    if (!j) {
        h.mem_free(stage);
        return fail(kKeError, "job table full");
    }
    j->token = kElfTokenTag | idx;
    j->lsn = e->lba;
    j->total = e->size;
    j->fd = stage;
    j->ee_ptr = entry;
    j->result = all ? 0 : 1;
    j->mid = phnum;
    j->tail = phoff;
    j->sema = seg_off;
    j->res_dest = seg_addr;
    j->res_size = seg_size;
    h.note_event("loadfile %s %s (%s): entry %08x", mg ? "MG_ELF_LOAD" : "ELF_LOAD", path.c_str(), sec.c_str(), entry);
    job_at(h, idx, cycles_per_sector(h));
}

void elf_step(IopHle& h, u32 idx) {
    RJob& j = h.r.jobs[idx];
    if (!stage_free(h, j)) {
        job_at(h, idx, kPollCycles);
        return;
    }
    bool more = true;
    if (j.result == 0) {
        // Next PT_LOAD with data, in header order. loadfile sorts them by
        // p_offset first (ps2sdk iop/system/loadfile/src/eeelfloader.c
        // sort_ph_contents); the order only changes the sequence of the SIF
        // DMAs, not what lands in EE memory.
        while (j.done >= j.res_size) {
            if (j.head >= j.mid) {
                more = false;
                break;
            }
            u8 ph[32]{};
            disc_read(h, j.lsn, j.tail + 32 * j.head, 32, ph);
            ++j.head;
            if (le32(ph) == 1 && le32(ph + 16)) {
                j.sema = le32(ph + 4);
                j.res_dest = le32(ph + 8);
                j.res_size = le32(ph + 16);
                j.done = 0;
            }
        }
    } else {
        more = j.done < j.res_size;
    }
    if (!more) {
        h.mem_free(j.fd);
        // {epc, gp = 0, 0, -}. TODO(verify): for one section loadfile replies
        // an epc it never set (elf_load_single_section leaves it unset and
        // SifLoadElfPart only tests it for != 0); the HLE answers e_entry.
        reply_words(h, j.call, {j.ee_ptr, 0, 0, 0});
        job_done(h, idx);
        return;
    }
    const u32 chunk = std::min(j.res_size - j.done, kElfStage);
    std::span<u8> st = h.ram_span(j.fd, chunk);
    if (st.empty() || !disc_read(h, j.lsn, j.sema + j.done, chunk, st.data())) {
        // The file is shorter than its headers claim: the IOP read comes up
        // short and the rest of the segment is not transferred.
        j.done = j.res_size;
        job_at(h, idx, kMinJobDelay);
        return;
    }
    const u32 first = (j.sema + j.done) / 2048, last = (j.sema + j.done + chunk - 1) / 2048;
    h.r.cd_sectors += last - first + 1;
    j.phase = 1;
    j.dma_id = 0;
    rint::dma_to_ee(h, j.fd, j.res_dest + j.done, chunk, idx + 1);
    j.done += chunk;
    job_at(h, idx, static_cast<u64>(last - first + 1) * cycles_per_sector(h) + static_cast<u64>(chunk) * psif::kEeCyclesPerByte);
}

bool rom0_module_hle(const std::string& name) {
    static const char* const kNames[] = {"SIFCMD", "SIFMAN", "SIFINIT", "LOADFILE", "FILEIO", "CDVDMAN", "CDVDFSV",
                                         "IOMAN", "IOMANX", "MODLOAD", "LOADCORE", "SYSMEM", "THREADMAN", "INTRMAN",
                                         "SYSCLIB", "STDIO", "TIMEMANI", "TIMRMAN", "VBLANK", "DMACMAN", "HEAPLIB",
                                         "SECRMAN", "EESYNC", "ROMDRV"};
    for (const char* k : kNames)
        if (name == k) return true;
    return false;
}

void loadfile_call(IopHle& h, const RCall& c, Site site) {
    const u32 in = rlay::kRecvLoadfile;
    switch (c.fno) {
        case 0:    // LF_F_MOD_LOAD {arg_len, modres, path[252], args[252]}
        case 4: {  // LF_F_MG_MOD_LOAD (same packet)
            const std::string path = buf_string(h, in + 8, 252);
            const std::string args = args_of(h, in + 260, h.rd32(in));
            std::string dev, rest;
            split_device(path, dev, rest);
            if (is_rom(dev)) {
                std::string name = upper(rest);
                const size_t semi = name.find(';');
                if (semi != std::string::npos) name.erase(semi);
                if (rom0_module_hle(name)) {
                    h.note_event("loadfile %s -> HLE (resident)", path.c_str());
                    reply_words(h, c, {0x100u, 0});  // TODO(verify): a fixed id for HLE modules
                } else {
                    h.note_event("loadfile %s: not available (no BIOS image)", path.c_str());
                    STUB("iop.loadfile", "rom0 module that is not HLE");
                    reply_words(h, c, {static_cast<u32>(kKeNoFile), 0});
                }
                return;
            }
            if (!is_cdrom(dev) || !h.disc()) {
                h.note_event("loadfile %s: no such device", path.c_str());
                reply_words(h, c, {static_cast<u32>(kKeNoFile), 0});
                return;
            }
            const disc::DirEntry* e = h.disc()->find(rest);
            if (!e || e->is_dir) {
                h.note_event("loadfile %s: not found", path.c_str());
                reply_words(h, c, {static_cast<u32>(kKeNoFile), 0});
                return;
            }
            std::vector<u8> bytes(e->size);
            if (!disc_read(h, e->lba, 0, e->size, bytes.data())) {
                reply_words(h, c, {static_cast<u32>(kKeNoFile), 0});
                return;
            }
            h.r.cd_sectors += (e->size + 2047) / 2048;
            loadfile_start(h, c, bytes, path, args, site);
            return;
        }
        case 6: {  // LF_F_MOD_BUF_LOAD {ptr, arg_len, unused[252], args[252]}
            const u32 ptr = h.rd32(in);
            const std::string args = args_of(h, in + 260, h.rd32(in + 4));
            const u32 n = irx_extent(h, ptr);
            std::span<u8> sp = n ? h.ram_span(ptr, n) : std::span<u8>();
            if (sp.empty()) {
                h.note_event("loadfile buffer %08x: not an IRX", ptr);
                reply_words(h, c, {static_cast<u32>(kKeIllegalObject), 0});
                return;
            }
            // module_load_start copies what it needs before the caller's
            // buffer is freed (the EE frees it after the reply).
            std::vector<u8> copy(sp.begin(), sp.end());
            loadfile_start(h, c, copy, "LBbyEE", args, site);
            return;
        }
        case 2: {  // LF_F_SET_ADDR {iop_addr, type, val}
            const u32 a = h.rd32(in), type = h.rd32(in + 4);
            if (type == 0)
                h.wr8(a, h.rd8(in + 8));
            else if (type == 1)
                h.wr16(a, h.rd16(in + 8));
            else if (type == 2)
                h.wr32(a, h.rd32(in + 8));
            reply_words(h, c, {0});
            return;
        }
        case 3: {  // LF_F_GET_ADDR
            const u32 a = h.rd32(in), type = h.rd32(in + 4);
            const u32 v = type == 0 ? h.rd8(a) : type == 1 ? h.rd16(a) : h.rd32(a);
            reply_words(h, c, {v});
            return;
        }
        case 1:    // LF_F_ELF_LOAD {epc, gp, path[252], secname[252]}
        case 5: {  // LF_F_MG_ELF_LOAD (same packet)
            elf_load_start(h, c, c.fno == 5);
            return;
        }
        case 7: {  // LF_F_MOD_STOP {id, arg_len, dummy[252], args[252]} -> {StopModule's return, modres}
            const s32 id = static_cast<s32>(h.rd32(in));
            const std::string args = args_of(h, in + 260, h.rd32(in + 4));
            u32 idx = 0;
            RJob* j = job_new(h, jkind::ModLoad, kLoadfile, c, &idx);
            if (!j) {
                reply_words(h, c, {static_cast<u32>(kKeError), 0});
                return;
            }
            j->token = 0x53000000u | (idx << 16) | (++h.r.job_seq & 0xFFFFu);
            const s32 r = modl::stop_module_rpc(h, id, args, j->token, site);
            if (r < 0) {
                reply_words(h, c, {static_cast<u32>(r), 0});
                job_done(h, idx);
            }
            return;
        }
        case 8: {  // LF_F_MOD_UNLOAD {id} -> {UnloadModule's return}
            reply_words(h, c, {static_cast<u32>(modl::unload_module(h, static_cast<s32>(h.rd32(in))))});
            return;
        }
        case 9: {  // LF_F_SEARCH_MOD_BY_NAME {id, dummy, name[252]}
            const std::string name = buf_string(h, in + 8, 252);
            const s32 id = modl::search_by_name(h, name);
            LOG(sif, "loadfile search module \"%s\" -> %d", name.c_str(), id);
            reply_words(h, c, {static_cast<u32>(id)});
            return;
        }
        case 10: {  // LF_F_SEARCH_MOD_BY_ADDRESS {ptr}
            reply_words(h, c, {static_cast<u32>(modl::search_by_address(h, h.rd32(in)))});
            return;
        }
        case 0xFF:
            reply_words(h, c, {h.r.lf_version ? h.r.lf_version : kLoadfileVersion});
            return;
        default:
            LOG(sif, "loadfile fno %u not implemented", c.fno);
            STUB("iop.loadfile", "function not implemented (KE_ERROR)");
            reply_words(h, c, {static_cast<u32>(kKeError), 0});
            return;
    }
}

// --- cdvdfsv ------------------------------------------------------------------------------------

/// sceCdCLOCK {stat, sec, min, hour, pad, day, month, year} (BCD):
/// 2004-01-01 00:00:00 (TODO(verify): a fixed, deterministic clock).
void write_clock(IopHle& h, u32 addr) {
    const u8 clk[8] = {0, 0x00, 0x00, 0x00, 0, 0x01, 0x01, 0x04};
    put_bytes(h, addr, clk, 8);
}

s32 cd_status(const IopHle& h) { return h.disc() ? kStatPause : kStatShellOpen; }

void cd_scmd(IopHle& h, const RCall& c) {
    const u32 out = rint::reply_slot(h);
    switch (c.fno) {
        case 1: h.wr32(out, 1); write_clock(h, out + 4); break;         // ReadClock
        case 3: h.wr32(out, static_cast<u32>(disc_type(h))); break;     // GetDiskType
        case 4: h.wr32(out, 0); break;                                  // GetError: SCECdErNO
        case 5: h.wr32(out, 1); h.wr32(out + 4, 0); break;              // TrayReq: no tray change
        case 12: h.wr32(out, static_cast<u32>(cd_status(h))); break;    // Status
        case 21: h.wr32(out, 1); break;                                 // CtrlADout
        case 22: h.wr32(out, 1); break;                                 // Break
        case 34: h.wr32(out, 1); break;                                 // Mmode
        case 35: h.wr32(out, 1); break;                                 // ChangeThreadPriority
        case 37: h.wr32(out, 1); break;                                 // SetTimeout
        case 39: {  // ReadDvdDualInfo {result, on_dual, layer1_start}
            const u32 l1 = dvd_layer1_start(h);
            h.wr32(out, 1);
            h.wr32(out + 4, l1 ? 1u : 0u);
            h.wr32(out + 8, l1);
            break;
        }
        default:
            LOG(sif, "cdvdfsv S-cmd %u not implemented", c.fno);
            STUB("iop.cdvdfsv", "S-command not implemented (retres 0)");
            break;
    }
    reply_out(h, c, out);
}

s32 cd_diskready(const IopHle& h) { return h.disc() ? kCdComplete : kCdNotReady; }

/// `sectors` 2048-byte sectors from `lbn` into IOP RAM at `buf`, at once.
/// False (nothing written) when out of range.
bool cd_read_iop(IopHle& h, u32 lbn, u32 sectors, u32 buf) {
    const disc::Iso9660* iso = h.disc();
    const u32 disc_sectors = iso && iso->device() ? iso->device()->sector_count() : 0;
    const u64 bytes = static_cast<u64>(sectors) * 2048u;
    std::span<u8> dst = bytes <= IopHle::kRamSize ? h.ram_span(buf, static_cast<u32>(bytes)) : std::span<u8>{};
    if (!iso || sectors == 0 || lbn >= disc_sectors || sectors > disc_sectors - lbn || dst.empty() ||
        !disc_read(h, lbn, 0, static_cast<u32>(bytes), dst.data()))
        return false;
    h.r.cd_sectors += sectors;
    return true;
}

/// sceCdlFILE {lsn, size, name[16], date[8]} of `path` at IOP address `out`;
/// false when not found (the struct is zeroed). `path` is taken as the
/// caller spelled it: a "cdrom:"/"cdromN:" prefix, '/' separators, ";n" and
/// the other ECMA-119 spellings are resolved by Iso9660::find.
bool cd_fill_file(IopHle& h, const std::string& path, u32 out) {
    const disc::Iso9660* iso = h.disc();
    const disc::DirEntry* e = iso ? iso->find(path) : nullptr;
    zero_ram(h, out, 32);
    if (!e || e->is_dir) return false;
    // date: TODO(verify), not kept by Iso9660
    h.wr32(out, e->lba);
    h.wr32(out + 4, e->size);
    std::string nm = e->path;
    const size_t slash = nm.find_last_of('\\');
    if (slash != std::string::npos) nm.erase(0, slash + 1);
    // The recorded identifier (ECMA-119 7.5.1): an extensionless name keeps
    // its '.' separator ("NAME.;1"). TODO(verify): the version is assumed 1.
    if (nm.find('.') == std::string::npos) nm += '.';
    nm += ";1";
    for (u32 i = 0; i < 15 && i < nm.size(); ++i) h.wr8(out + 8 + i, static_cast<u8>(nm[i]));
    return true;
}

void cd_search(IopHle& h, const RCall& c) {
    const u32 in = rlay::kRecvCd597;
    // cbrpc_rpc4_fscall: the packet layout follows its length.
    u32 path_off = 32, eedest_off = 32 + 256, dma = 32;
    if (c.send_size == 0x12C || c.send_size == 0x128) {
        path_off = 36;
        eedest_off = 36 + 256;
        dma = 36;
    }
    const std::string path = buf_string(h, in + path_off, 256);
    const u32 eedest = h.rd32(in + eedest_off);
    const s32 res = cd_fill_file(h, path, in) ? 1 : 0;
    if (eedest) rint::dma_to_ee(h, in, eedest, dma);
    reply_words(h, c, {static_cast<u32>(res)});
}

void cd_read_start(IopHle& h, const RCall& c) {
    const u32 in = rlay::kRecvCd595;
    const u32 lbn = h.rd32(in), sectors = h.rd32(in + 4), paddr = h.rd32(in + 8);
    const u8 datapattern = h.rd8(in + 14);
    const u32 eeremain = h.rd32(in + 16), eedest = h.rd32(in + 20);
    const disc::Iso9660* iso = h.disc();
    const u32 disc_sectors = iso && iso->device() ? iso->device()->sector_count() : 0;
    if (datapattern != 0) STUB("iop.cdvdfsv", "read with a 2328/2340-byte sector pattern (read as 2048)");
    if (!iso || sectors == 0 || lbn >= disc_sectors || sectors > disc_sectors - lbn || sectors > 0x8000) {
        LOG(sif, "cdvdfsv read lbn %u x %u: out of range", lbn, sectors);
        reply_words(h, c, {0});
        return;
    }
    u32 idx = 0;
    RJob* j = job_new(h, jkind::CdRead, kCd595, c, &idx);
    if (!j) {
        reply_words(h, c, {0});
        return;
    }
    const u32 total = sectors * 2048u;
    j->lsn = lbn;
    j->ee_ptr = paddr;
    j->total = total;
    // cdvdfsv_rpc5_01_readee: 64-byte head/tail through eereadx.
    const u32 saddr = (paddr + total) & ~0x3Fu;
    u32 psize = (paddr & 0x3Fu) ? 0x40u - (paddr & 0x3Fu) : 0;
    if (psize > total) psize = total;
    j->head = psize;
    j->mid = saddr > paddr + psize ? saddr - (paddr + psize) : 0;
    j->tail = total - psize - j->mid;
    j->res_dest = eeremain;
    j->res_size = eedest;
    h.r.cd_sectors += sectors;
    job_at(h, idx, std::max<u64>(static_cast<u64>(sectors) * cycles_per_sector(h), kMinJobDelay));
}

void cd_read_step(IopHle& h, u32 idx) {
    RJob& j = h.r.jobs[idx];
    if (!stage_free(h, j)) {
        job_at(h, idx, kPollCycles);
        return;
    }
    if (j.done < j.mid) {
        const u32 chunk = std::min(j.mid - j.done, rlay::kStageSize);
        std::span<u8> st = h.ram_span(rlay::kCdStage, chunk);
        if (!st.empty()) disc_read(h, j.lsn, j.head + j.done, chunk, st.data());
        j.phase = 1;
        j.dma_id = 0;
        rint::dma_to_ee(h, rlay::kCdStage, j.ee_ptr + j.head + j.done, chunk, idx + 1);
        j.done += chunk;
        job_at(h, idx, static_cast<u64>(chunk) * psif::kEeCyclesPerByte + kMinJobDelay);
        return;
    }
    if (j.kind == jkind::CdStRead) {
        const RCall c = j.call;
        reply_words(h, c, {j.total / 2048u});
        job_done(h, idx);
        return;
    }
    // eereadx {b1len, b2len, b1dst, b2dst, pbuf1[64], pbuf2[64]} -> eeremaindest,
    // readpos -> eedest, then the reply {retres = bytes}.
    const u32 x = rlay::kCdReadX;
    zero_ram(h, x, 0xA0);
    h.wr32(x + 0, j.head);
    h.wr32(x + 4, j.tail);
    h.wr32(x + 8, j.ee_ptr);
    h.wr32(x + 12, (j.ee_ptr + j.total) & ~0x3Fu);
    u8 tmp[64];
    if (j.head && disc_read(h, j.lsn, 0, std::min<u32>(j.head, 64), tmp)) put_bytes(h, x + 16, tmp, std::min<u32>(j.head, 64));
    if (j.tail && disc_read(h, j.lsn, j.head + j.mid, std::min<u32>(j.tail, 64), tmp))
        put_bytes(h, x + 80, tmp, std::min<u32>(j.tail, 64));
    h.wr32(x + 0x90, j.total);
    if (j.res_dest) rint::dma_to_ee(h, x, j.res_dest, 0x90);
    if (j.res_size) rint::dma_to_ee(h, x + 0x90, j.res_size, 4);
    const RCall c = j.call;
    const u32 total = j.total;
    reply_words(h, c, {total});
    job_done(h, idx);
}

/// cdvdfsv N-command 9: the EE stream API (ps2sdk cdvdstm.c
/// ee_stream_handler_normal via devctl 0x4396; packet = cdvd-ioctl.h
/// cdrom_stm_devctl_t {arg1, arg2, buffer, cmdid, rmode[4], error}). The HLE
/// drive streams from an always-full ring: StRead (cmdid 2) moves `arg2`
/// sectors from the stream position to the EE buffer through the paced
/// CdRead path and answers the sector count; StStat (6) reports the ring as
/// full. TODO(verify): the ring-refill timing real games may observe.
void cd_stream(IopHle& h, const RCall& c) {
    const u32 in = rlay::kRecvCd595;
    const u32 arg1 = h.rd32(in), arg2 = h.rd32(in + 4), buf = h.rd32(in + 8), cmd = h.rd32(in + 12);
    u32 res = 1;
    switch (cmd) {
        case 5:  // StInit {bufmax sectors, banks, IOP ring}
            h.r.stm_bufsec = arg1;
            break;
        case 1:  // StStart {lsn}
        case 4:  // StSeek {lsn}
        case 9:  // StSeekF {lsn}
            h.r.stm_lsn = arg1;
            h.r.stm_on = 1;
            break;
        case 3:  // StStop
            h.r.stm_on = 0;
            break;
        case 7:  // StPause
        case 8:  // StResume
            break;
        case 6:  // StStat: sectors ready in the ring
            res = h.r.stm_bufsec;
            break;
        case 2: {  // StRead {-, sectors, EE buffer}
            const disc::Iso9660* iso = h.disc();
            const u32 disc_sectors = iso && iso->device() ? iso->device()->sector_count() : 0;
            u32 n = arg2;
            if (h.r.stm_lsn >= disc_sectors) n = 0;
            if (n > disc_sectors - std::min(h.r.stm_lsn, disc_sectors)) n = disc_sectors - h.r.stm_lsn;
            if (n > 0x8000u) n = 0x8000u;
            if (!h.r.stm_on || n == 0 || (buf & 0xFu) != 0) {
                if ((buf & 0xFu) != 0) STUB("iop.cdvdstm", "StRead to a buffer that is not 16-byte aligned (0 sectors)");
                reply_words(h, c, {0});
                return;
            }
            u32 idx = 0;
            RJob* j = job_new(h, jkind::CdStRead, kCd595, c, &idx);
            if (!j) {
                reply_words(h, c, {0});
                return;
            }
            j->lsn = h.r.stm_lsn;
            j->ee_ptr = buf;
            j->total = n * 2048u;
            j->head = 0;
            j->mid = j->total;
            j->tail = 0;
            h.r.stm_lsn += n;
            h.r.cd_sectors += n;
            LOG(cdvd, "cdvdstm StRead lsn %u x %u -> EE %08x", j->lsn, n, buf);
            job_at(h, idx, std::max<u64>(static_cast<u64>(n) * cycles_per_sector(h), kMinJobDelay));
            return;
        }
        default:
            STUB("iop.cdvdstm", "stream command without an HLE answer (0)");
            res = 0;
            break;
    }
    LOG(cdvd, "cdvdstm cmd %u (%u, %u, %08x) -> %u", cmd, arg1, arg2, buf, res);
    reply_words(h, c, {res});
}

void cd_ncmd(IopHle& h, const RCall& c) {
    const u32 out = rint::reply_slot(h);
    switch (c.fno) {
        case 1:   // Read
        case 3:   // DvdRead (OSD variant): same data path
        case 19:  // Read with decryption (no decryption modelled)
            cd_read_start(h, c);
            return;
        case 5: case 6: case 7: case 8:  // Seek, Standby, Stop, Pause
            h.wr32(out, 1);
            break;
        case 9:
            cd_stream(h, c);
            return;
        case 14:
            h.wr32(out, static_cast<u32>(cd_diskready(h)));
            break;
        case 13: {
            // sceCdReadIOPMem (ps2sdk libcdvd-rpc.h cdvdfsv_rpc5_0D_inpacket_t
            // {lbn, sectors, buf, mode, pad, eedest}): sectors land in IOP RAM
            // at buf. M4: done at once, retres 1 (TODO(verify) the result
            // value and sector pacing; Disgaea's NIS streams through it).
            const u32 in = rlay::kRecvCd595;
            const u32 lbn = h.rd32(in), sectors = h.rd32(in + 4), buf = h.rd32(in + 8);
            if (!cd_read_iop(h, lbn, sectors, buf)) {
                LOG(sif, "cdvdfsv ReadIOPMem lbn %u x %u -> %08x: out of range", lbn, sectors, buf);
                h.wr32(out, 0);
                break;
            }
            LOG(cdvd, "cdvdfsv ReadIOPMem lbn %u x %u -> IOP %08x", lbn, sectors, buf);
            h.wr32(out, 1);
            break;
        }
        default:
            LOG(sif, "cdvdfsv N-cmd %u not implemented", c.fno);
            STUB("iop.cdvdfsv", "N-command not implemented (retres 0)");
            break;
    }
    reply_out(h, c, out);
}

void run_call(IopHle& h, unsigned server, const RCall& c, Site site) {
    LOG(sif, "HLE RPC %s fno 0x%x (send %u, recv %u, rmode %u)", rint::kServerTable[server].name, c.fno, c.send_size,
        c.recv_size, c.rmode);
    if (c.send_size > rint::kServerTable[server].buf_size) {
        LOG(sif, "RPC call to %s: send_size %u exceeds its buffer", rint::kServerTable[server].name, c.send_size);
        STUB("iop.rpc", "call larger than the HLE server's buffer");
    }
    switch (server) {
        case kFileio: fileio_call(h, c, site); return;
        case kIopheap: iopheap_call(h, c); return;
        case kLoadfile: loadfile_call(h, c, site); return;
        case kIopinfo: iopinfo_call(h, c); return;
        case kCd592: {
            // cbrpc_rpc1_cdinit {retres 1, cdvdfsv_ver, cdvdman_ver, debug_mode 0}
            reply_words(h, c, {1, h.r.cdvdfsv_ver ? h.r.cdvdfsv_ver : kCdvdfsvVer,
                               h.r.cdvdman_ver ? h.r.cdvdman_ver : kCdvdmanVer, 0});
            return;
        }
        case kCd59A:
        case kCd59C:
            reply_words(h, c, {static_cast<u32>(cd_diskready(h))});
            return;
        case kCd593: cd_scmd(h, c); return;
        case kCd597: cd_search(h, c); return;
        case kCd595: cd_ncmd(h, c); return;
        default: return;
    }
}

}  // namespace

// --- rint entry points ------------------------------------------------------------------------------

void rint::hle_call(IopHle& h, unsigned server, const RCall& c, Site site) {
    if (server >= rcfg::kServers) return;
    RServer& s = h.r.servers[server];
    if (s.busy) {
        if (s.npending >= rcfg::kPending) {
            LOG(sif, "HLE server %s busy and its queue is full: call dropped", kServerTable[server].name);
            STUB("iop.rpc", "HLE server queue overflow (dropped)");
            return;
        }
        s.pending[s.npending++] = c;
        return;
    }
    run_call(h, server, c, site);
}

void rint::job_step(IopHle& h, u32 idx) {
    if (idx >= rcfg::kJobs || !h.r.jobs[idx].used) return;
    switch (h.r.jobs[idx].kind) {
        case jkind::FioRead: fio_read_step(h, idx); return;
        case jkind::CdRead:
        case jkind::CdStRead: cd_read_step(h, idx); return;
        case jkind::ModLoad:
            if ((h.r.jobs[idx].token & 0xFF000000u) == kElfTokenTag) elf_step(h, idx);
            return;
        default: return;
    }
}

void IopHle::rpc_module_done(u32 token, s32 module_id, s32 result) {
    for (u32 i = 0; i < rcfg::kJobs; ++i) {
        RJob& j = r.jobs[i];
        if (!j.used || j.kind != jkind::ModLoad || j.token != token) continue;
        const RCall c = j.call;
        reply_words(*this, c, {static_cast<u32>(module_id), static_cast<u32>(result)});
        job_done(*this, i);
        return;
    }
    LOG(sif, "rpc_module_done: unknown token %08x", token);
}

namespace {

/// M6: an HLE cdvdman command completed (at once): cdvdman_intr_cb calls the
/// sceCdCallback function with the command's SCECdFunc* number from the
/// drive's completion interrupt, so it is queued as an interrupt-context
/// callback that runs after the issuing call returned. TODO(verify): the
/// function captured is the one set when the command was issued (cdvdman
/// reads it at completion time; the HLE completes before anyone can change
/// it).
void cd_completed(IopHle& h, u32 func) {
    if (h.r.cd_user_cb) rint::cb_queue(h, cbkind::CdUser, h.r.cd_user_cb, func, 0);
}

}  // namespace

// --- ioman / cdvdman / cdvdfsv exports -------------------------------------------------------------

bool rint::call_io_impl(IopHle& h, Lib lib, u16 ord, Site) {
    if (lib == Lib::ioman) {
        switch (ord) {
            case ord::ioman::ioman_open: {
                const std::string name = h.rd_string(h.arg(0), 256);
                bool lle = false;
                const s32 fd = fd_open(h, name, h.arg(1), false, &lle);
                if (lle) return false;  // a guest driver would have to run: IMPORT-UNIMPL
                h.ret(fd);
                return true;
            }
            case ord::ioman::iomanX_close:
                h.ret(fd_close(h, static_cast<s32>(h.arg(0))));
                return true;
            case ord::ioman::iomanX_read: {
                RFd* f = fd_get(h, static_cast<s32>(h.arg(0)));
                const s32 n = static_cast<s32>(h.arg(2));
                h.ret(!f ? -kEBADF : n < 0 ? -kEINVAL : fd_read_ram(h, *f, h.arg(1), static_cast<u32>(n)));
                return true;
            }
            case ord::ioman::iomanX_write: {
                RFd* f = fd_get(h, static_cast<s32>(h.arg(0)));
                if (!f) return false;  // stdio / LLE-driver descriptors are not HLE
                h.ret(-kEROFS);
                return true;
            }
            case ord::ioman::iomanX_lseek:
                h.ret(fd_lseek(h, static_cast<s32>(h.arg(0)), static_cast<s32>(h.arg(1)), h.arg(2)));
                return true;
            case ord::ioman::iomanX_AddDrv: {
                // iop_device_t {name, type, version, desc, ops}: recorded so
                // opens on it are recognised (they need the guest driver).
                const u32 dev = h.arg(0);
                const std::string name = h.rd_string(h.rd32(dev), 15);
                for (RDriver& d : h.r.drivers) {
                    if (d.used) continue;
                    std::memset(&d, 0, sizeof d);
                    d.used = 1;
                    std::memcpy(d.name, name.c_str(), std::min<size_t>(name.size(), sizeof d.name - 1));
                    d.dev = dev;
                    h.note_event("ioman AddDrv \"%s\"", name.c_str());
                    h.ret(0);
                    return true;
                }
                h.ret(-1);
                return true;
            }
            case ord::ioman::iomanX_DelDrv: {
                const std::string name = h.rd_string(h.arg(0), 15);
                for (RDriver& d : h.r.drivers) {
                    if (d.used && name == d.name) {
                        std::memset(&d, 0, sizeof d);
                        h.ret(0);
                        return true;
                    }
                }
                h.ret(-kENODEV);
                return true;
            }
            default:
                return false;
        }
    }
    if (lib == Lib::cdvdman) {
        switch (ord) {
            case ord::cdvdman::sceCdInit:
            case ord::cdvdman::sceCdMmode:
                h.ret(1);
                return true;
            case ord::cdvdman::sceCdReadClock:
                write_clock(h, h.arg(0));
                h.ret(1);
                return true;
            case ord::cdvdman::sceCdGetDiskType:
                h.ret(disc_type(h));
                return true;
            case ord::cdvdman::sceCdDiskReady:
                h.ret(cd_diskready(h));
                return true;
            case ord::cdvdman::sceCdStatus:
                h.ret(cd_status(h));
                return true;
            case ord::cdvdman::sceCdGetError:
                h.ret(0);
                return true;
            case ord::cdvdman::sceCdTrayReq:
                if (h.arg(1)) h.wr32(h.arg(1), 0);
                h.ret(1);
                return true;
            // M5: an LLE module (Fantavision's FAFILEIO) reading the disc
            // through cdvdman directly. Reads complete at once (TODO(verify)
            // pacing), so sceCdSync always reports "done".
            case ord::cdvdman::sceCdRead: {
                const u32 lbn = h.arg(0), sectors = h.arg(1), buf = h.arg(2);
                const bool ok = cd_read_iop(h, lbn, sectors, buf);
                LOG(cdvd, "cdvdman sceCdRead lbn %u x %u -> IOP %08x%s", lbn, sectors, buf, ok ? "" : ": out of range");
                h.ret(ok ? 1 : 0);
                if (ok) cd_completed(h, kFuncRead);
                return true;
            }
            case ord::cdvdman::sceCdCallback: {
                // M6: returns the previous function (ps2sdk: 0 while a
                // command is in flight - never, the HLE drive is idle).
                const u32 prev = h.r.cd_user_cb;
                h.r.cd_user_cb = h.arg(0);
                LOG(cdvd, "cdvdman sceCdCallback(%08x) -> %08x", h.r.cd_user_cb, prev);
                h.ret(static_cast<s32>(prev));
                return true;
            }
            case ord::cdvdman::sceCdReadDvdDualInfo: {
                // M6: (int *on_dual, u32 *layer1_start); ps2sdk returns 1 for
                // a CD without looking. Dual-layer from the image's second
                // volume (dvd_layer1_start).
                const u32 l1 = dvd_layer1_start(h);
                if (h.arg(0)) h.wr32(h.arg(0), l1 ? 1u : 0u);
                if (h.arg(1)) h.wr32(h.arg(1), l1);
                h.ret(h.disc() ? 1 : 0);
                return true;
            }
            case ord::cdvdman::sceCdSync: h.ret(0); return true;
            case ord::cdvdman::sceCdSearchFile:
            case ord::cdvdman::sceCdLayerSearchFile: {
                // ps2sdk: SearchFile is LayerSearchFile(fp, name, 0). The
                // images are single-layer (sceCdReadDvdDualInfo above), so a
                // layer-1 search finds nothing.
                const bool layer1 = ord == ord::cdvdman::sceCdLayerSearchFile && h.arg(2) != 0;
                const std::string path = buf_string(h, h.arg(1), 256);
                const bool ok = !layer1 && cd_fill_file(h, path, h.arg(0));
                if (layer1) zero_ram(h, h.arg(0), 32);
                LOG(cdvd, "cdvdman sceCdSearchFile \"%s\" layer %u -> %d", path.c_str(), layer1 ? 1u : 0u, ok ? 1 : 0);
                h.ret(ok ? 1 : 0);
                return true;
            }
            case ord::cdvdman::sceCdSC: {
                // M6: the status/control multiplexer (ps2sdk cdvdman.c
                // sceCdSC). Codes that only read or set cdvdman-internal
                // state answer from a fixed, idle drive; pointer-returning
                // codes (F0/F2/E6) and the event-flag ids (E7/F5) have no
                // HLE counterpart and are counted.
                const u32 code = h.arg(0), param = h.arg(1);
                s32 r = 0;
                switch (code) {
                    case 0xFFFFFFF7u:  // cdvdman's IRX version
                        r = static_cast<s32>(h.r.cdvdman_ver ? h.r.cdvdman_ver : kCdvdmanVer);
                        break;
                    case 0xFFFFFFF5u:
                    case 0xFFFFFFE7u: {
                        // The HLE drive is always idle, so the flags keep
                        // their post-init bits and every wait on them passes.
                        u32& id = code == 0xFFFFFFF5u ? h.r.cd_intr_evf : h.r.cd_scmd_evf;
                        if (id == 0)
                            id = static_cast<u32>(kint::evf_create_internal(h, 2 /*EA_MULTI*/, code == 0xFFFFFFF5u ? 0x29u : 1u));
                        r = static_cast<s32>(id);
                        break;
                    }
                    case 0xFFFFFFF3u: r = 1; break;        // re-derive the media mode from the boot mode
                    case 0xFFFFFFF4u: r = 1; break;        // the disc matches the media mode
                    case 0xFFFFFFF8u: r = 1; break;        // spindle control stored
                    case 0xFFFFFFEEu: r = 0; break;        // read timeout stored
                    case 0xFFFFFFEFu:
                    case 0xFFFFFFF1u: r = 0; break;        // stream / sync timeouts
                    case 0xFFFFFFFCu:
                    case 0xFFFFFFFDu: r = 0; break;        // cd36key / read2 flag
                    case 0xFFFFFFFEu: r = param ? static_cast<s32>(h.rd8(param)) : 0; break;  // set last error
                    case 0xFFFFFFFFu:
                    case 0u:
                    case 1u:
                    case 2u:
                        // Last error (0) out, stream flag set / returned.
                        if (param) h.wr32(param, 0);
                        r = code == 0xFFFFFFFFu ? 0 : static_cast<s32>(code);
                        break;
                    default:
                        STUB("iop.cdvdman", "sceCdSC code without an HLE answer (returns 0)");
                        r = 0;
                        break;
                }
                LOG(cdvd, "cdvdman sceCdSC(%08x, %08x) -> %d", code, param, r);
                h.ret(r);
                return true;
            }
            case ord::cdvdman::sceCdSeek:
            case ord::cdvdman::sceCdStandby:
            case ord::cdvdman::sceCdStop:
            case ord::cdvdman::sceCdPause:
            case ord::cdvdman::sceCdBreak: {
                h.ret(1);
                // TODO(verify): Break on an idle drive still raises the
                // completion interrupt (cdvdman sets SCECdFuncBreak and
                // writes the abort register either way).
                const u32 func = ord == ord::cdvdman::sceCdSeek      ? kFuncSeek
                                 : ord == ord::cdvdman::sceCdStandby ? kFuncStandby
                                 : ord == ord::cdvdman::sceCdStop    ? kFuncStop
                                 : ord == ord::cdvdman::sceCdPause   ? kFuncPause
                                                                     : kFuncBreak;
                cd_completed(h, func);
                return true;
            }
            default:
                return false;
        }
    }
    return false;
}

bool IopHle::call_io(Lib lib, u16 ord, Site site) { return rint::call_io_impl(*this, lib, ord, site); }

}  // namespace ps2::iop::hle
