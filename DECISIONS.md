# DECISIONS

Append-only log of design decisions. Newest at the bottom. Each entry: date,
decision, one-line rationale. When ps2tek/ps2sdk disagree with the prompt's
spec, the discrepancy goes here too.

## 2026-09-22 — M0

1. **Language/toolchain.** C++20, CMake ≥ 3.25 + Ninja, GCC 13 (release `-O2`) and
   Clang 18 (check: `-O1 -g -fsanitize=address,undefined -fno-sanitize-recover=all`,
   asserts on). Warnings are per-target (`cmake/strict.cmake`), never global, so
   vendored code compiles with `-w`. No exceptions/RTTI in the core.
2. **Docker-only builds.** Every emulator build and `make check` runs in the
   `ps2emu-build` container (Ubuntu 24.04). The Windows host only drives
   `docker compose`; `mingw32-make check` forwards into the container. Reason:
   MinGW has no ASan; one toolchain keeps builds reproducible host to host.
   Build outputs live in named volumes (`ps2emu-build`, `ps2emu-ccache`) so
   ninja never writes object files across the slow Windows bind mount.
3. **MIPS toolchain = `ps2dev/ps2dev` Docker image** (+ `make` via
   `docker/ps2dev.Dockerfile`). EE `mips64r5900el-ps2-elf-gcc` 15.2.0 (default
   ABI n32, emulation `elf32lr5900n32`), IOP `mipsel-none-elf-gcc` 15.2.0. Test
   ELFs are committed under `tests/mips/bin/` so `make check` never needs the
   cross toolchain. Fallbacks (unused): ps2toolchain from source; in-repo encoder.
4. **Vendored deps.** doctest (MIT), stb_image_write (PD/MIT), libchdr (BSD-3,
   upstream commit in `third_party/libchdr/UPSTREAM_COMMIT`) with its lzma /
   miniz / zstd / dr_flac deps, compiled from its `unity.c` because upstream's
   CMake needs `cmake_minimum_required < 3.5`. libchdr is always linked: 28 of 30
   images are CHD. ps2autotests (ISC) is a git submodule at
   `third_party/ps2autotests`; it is test programs, not emulator source.
5. **ROMs.** Folder renamed `Roms` → `roms` (spec name; the container's FS is
   case-sensitive). The two `.7z` archives were extracted once with host 7-Zip to
   plain `.iso`; no 7z decoder in-process (solid archives cannot be seeked).
   Everything under `roms/` is gitignored except `MANIFEST.md`.
6. **Line endings.** `.gitattributes` forces LF for all text so the container and
   Windows checkouts see identical bytes (frame hashes / state hashes depend on it).
7. **Page tables.** 4 KB pages. EE uses a full 2^20-entry table because the
   0x30000000 uncached-accelerated window collides with MMIO at 0x10000000 under
   `& 0x1FFFFFFF`, so every alias is filled explicitly; IOP masks to 29 bits.
   The table is the only truth: a later TLB just rewrites entries. MMIO is a
   slow path with up to 8 sub-page ranges per page (page 0x1000F000 hosts
   INTC/SIO/SIF/D_ENABLE).
8. **Trampolines and HLE traps are real BREAK instructions.** EE: the BIOS
   window page 0x1FC10000 holds 256 × `break 0x1000+n; nop; nop; nop`;
   call-guest-from-HLE sets `$ra = 0x9FC10000 + slot*16`; the BREAK handler
   dispatches to HLE iff code ≥ 0x1000 and PC is in the BIOS window. IOP HLE
   imports patch the stub to `break (module<<8|ordinal)+0x100000`. No special
   fetch path anywhere.
9. **Scheduler.** One queue in EE cycles. Events are `(kind enum, u64 param)`,
   no `std::function`, so they serialize. Ties broken by a monotonic sequence
   number → dispatch order is a pure function of state. `kMaxSlice = 2048` EE
   cycles bounds EE/IOP skew. Periods are rationals (NTSC field =
   295,206,912/60 cycles = 294912000 × 1.001 / 60) evaluated as `n*num/den`,
   never floats.
10. **DMA.** Sinks expose `push(span<u128>) → accepted`; short acceptance means
    stall. The DMAC moves ≤ 64 qwords per step at 1 qword per bus cycle and
    re-polls a stalled channel every 128 EE cycles. Sinks hold no back-reference.
11. **ps2float = pure integer arithmetic.** Guest floats are `u32` bit
    patterns; no host `float` is used anywhere in the core. Each op unpacks
    sign/exponent/24-bit mantissa, forms the exact result as a wide integer
    (add/sub with 64 guard bits + sticky, 48-bit product, 64-bit-scaled
    quotient, integer sqrt) and truncates toward zero by shifting. Results are
    the exact truncation of the exact value, identical on every host, immune
    to MXCSR. A first host-float design was dropped after GCC 13 hoisted the
    `ldmxcsr` restore above the guarded arithmetic (caught by
    `1.0 - 2^-60`). MADD is two truncations, never fused. Known deviation:
    the hardware divide/sqrt units are approximate; ours are exact.
12. **Logging/counters.** printf-style with format attributes, timestamps are
    master cycles. Counters are `(category, id, name)`; `print_ranked` is the
    "what is the game hitting" answer; `--stop-on-unimpl` keys off it.
13. **Save states.** Symmetric `serialize(Stream&)`, tagged versioned sections,
    little-endian wire, config hash in the header, no migration. `HashStream`
    gives `state_hash`, the determinism oracle.
14. **Loop logic lives in the CLI**, not the Makefile: `--summary`, `--expect`,
    `regress` are `ps2emu` features so the Makefile is identical under GNU make
    and mingw32-make.
15. **Static syscall scan convention.** ps2dev codegen for a syscall stub is
    `addiu $v1,$zero,N; syscall`; interrupt-context ("i") variants use −N
    (verified on `tests/mips/bin/ee_syscalls_probe.elf`: `li v1,-52` for
    iWakeupThread). The scanner records negative numbers as the i-variant of |N|.
16. **Target ranking score** (tool orders, human decides): 100; PAL −30; per disc
    IRX beyond 3 −3 (cap −30); FMV likely −25 / possible −10; VU microcode > 64 KB
    −20, > 16 KB −10; ELF > 4 MB −10; DVD-9 (> 4.4 GB) −10; distinct syscalls
    beyond 30 −1 each. The final ranking and reasoning were kept in the status file.
17. **Target #1 = Disgaea (SLUS-20666).** 2D, NTSC-U, zero disc IRX (rom0 +
    IOPRP270 only), no visible FMV, smallest VU footprint. The tool scored
    Ratchet & Clank higher only because its IRX/FMV are packed; the score is
    an ordering aid, the choice was recorded in the status file. Runner-up: Fantavision.
18. **Recon syscall histogram counts stubs, not calls.** Sony's libkernel
    links its whole stub table, so ~140 distinct numbers appear in nearly
    every ELF; the runtime counters (M2) are the real to-do list. `0x0000000C`
    data words in RWX segments show up as "unknown" sites; accepted noise.
19. **Binaries at the build root.** `CMAKE_RUNTIME_OUTPUT_DIRECTORY` is the
    preset's binary dir, so `build/<preset>/ps2emu` is stable for the Makefile.
20. **Parallel builds** use `BUILD_DIR=build/<name>` inside the shared
    build volume; CMake source lists are globbed with `CONFIGURE_DEPENDS` so
    disjoint work never fights over a file list.

## 2026-09-22 — M1 (EE core)

21. **M1 interface amendments (additive).** `ee_regs.h` gains `debug::EXIT_PORT`
    (0x1000FFF0, emulator-only; IOP twin 0x1F80FFF0 in `iop_regs.h`),
    `cop0::PRID_R5900` (0x2E20, TODO(verify) revision), `cop0::STATUS_BOOT`
    (0x70010C01: CU0-2, EIE, IM2|IM3, IE, kernel mode, EXL/ERL/BEV clear —
    the state Sony's kernel hands a game, not the reset state) and
    `cop0::CONFIG_BOOT`. `Rational::nth` is rewritten as
    `(n/den)*num + ((n%den)*num)/den` (same values; the naive product
    overflows s64 after ~23 emulated days of NTSC lines). No new
    `EventKind`: COP0 Count/Compare is a CPU-cycle counter checked inside
    the core each step, and the log clock points at `EeCore::s.cycles`.
22. **ps2autotests runs at M1.** The 25 prebuilt EE CPU ELFs print through
    ps2sdk libc `fioWrite` → SIF RPC. Every ELF's `fioWrite` has one
    identical 9-word prologue; the loader finds it and the kernel hook
    intercepts that PC (`EeState::hook_pc`), copying `a2` bytes from `a1`
    to `ee.stdout` and returning `v0 = a2`. The ~19 kernel calls the tests'
    startup makes (SetupThread/SetupHeap/FlushCache/semaphores with count
    > 0/INTC handler registration/Exit/GetMemorySize/...) are implemented
    honestly in `hle_kernel` as the first slice of M2, not as a test shim.
    22 of 25 pass without a thread scheduler; `ee/lsu`,
    `ee_cop0/performance` and `vu0_macro/transfer` wrap the test in a
    thread (M2) and the last also needs VU0 micro (M5): listed as xfail.
    Hardware-recorded expected output is what pins the "[hw]" semantics
    below; where the prompt's from-memory spec disagreed, hardware won.
23. **R5900 has no DMULT/DMULTU/DDIV/DDIVU, LL/SC/LLD/SCD, LDC1/SDC1,
    LWC2/SWC2** (ps2tek marks the rows ----): they raise Reserved
    Instruction. The prompt's "DDIV…" example is therefore moot.
24. **Interpreter model.** Decode-and-switch, one translation unit per
    instruction family with pure `(EeCore&, word)` entry points
    (`ee_interp.h`). Delay slots are explicit state (`branch_pending`,
    `in_delay_slot`, `delay_pc`, `next_pc`), never recursion, so BD/EPC
    are exact and a cached interpreter can reuse the handlers. A branch in
    a delay slot (not valid MIPS) *overrides*: the outer target's first
    instruction executes as the inner branch's delay slot, then the inner
    target is taken - that is what the hardware-recorded ps2autotests rows
    show for integer and likely branches ("beq: delay branch" = 2,
    "bc1tl: delay branch" = 2) and it falls out of the state machine with
    no special code. A non-likely COP1 branch in a slot reads 4 on
    hardware (some other pipeline quirk); `cpu/ee_fpu/branchdelay` is
    listed xfail rather than modelled. One EE cycle per instruction
    (`kCyclesPerInstr`), delay slots included; MULT/DIV extra cost is a
    constant set to 0 until M7.
25. **Exception policy at M1.** INTERRUPT and SYSCALL are the only
    exceptions that vector normally (and only when the KernelHook declines
    them). Every other ExcCode - BREAK included, per the prompt's list -
    fills EPC/Cause/BadVAddr truthfully, then
    stops with a full register + 64-entry PC-ring dump (`EeCore::fatal`):
    at this milestone they are bugs or missing features, per the prompt.
    An interrupt taken between a branch and its delay slot is charged to
    the branch (EPC = branch, BD = 1). A fetch from a page with no host
    pointer is fatal rather than the NOP slide the bus would otherwise
    produce.
26. **Register-write conventions [hw].** 64-bit and sign-extended 32-bit
    results write `gpr[n].d[0]` only, preserving the upper 64 bits; HI1/LO1
    are the upper halves of HI/LO; SA is a byte count 0..15; gpr[0] is
    cleared after every instruction so no handler special-cases rd = 0.
27. **EE register window dispatch.** One `EeIoHub` MMIO handler is
    registered per kuseg/kseg0/kseg1 alias over the whole 64 KB window (3
    ranges per page, well under the 8-range limit) and routes by masked
    offset to `IoDevice` objects (timers, INTC, SIO, debug exit at M1).
    Unrouted registers count under `Cat::unmapped` keyed by register
    address, so a game polling e.g. GS CSR shows up by name in the ranked
    table and trips `--stop-on-unimpl`.
28. **ps2float revisions from hardware rows** (ps2autotests `ee_fpu`,
    superseding parts of #11). (a) Exponent field 0xFF is an ordinary
    exponent: operands keep their mantissa (0x7F800001 + 1.0 = 0x7F800001,
    0 + 0x7F800000 = 0x7F800000) and only a result needing exponent 256
    overflows to MAX. (b) The adder has no sticky bit: an operand shifted
    entirely below the guard bits vanishes (MAX - 1.0 = MAX, -MAX + 1.0 =
    -MAX); 64 guard bits are kept, the real alignment width is
    TODO(verify). (c) Still exact where hardware is approximate: DIV
    1/(2-eps) reads 0.5 + ulp, SQRT MAX rounds up, MAX * 1.0 = 0x7FFFFFFE
    on hardware; `cpu/ee_fpu/{muldiv,sqrt}` are xfail `fpu-approx` and the
    other 7 FPU autotests pass bit-exactly.
29. **FPU/VU compare, max/min and MADD rules [hw]** (lane C, `vu_alu.h`):
    MAX/MIN order raw sign-magnitude bits with -0 below +0 and return the
    operand unsanitized; C.EQ/LT/LE (and VU CLIP) flush denormals but
    order exponent-0xFF patterns by raw mantissa; MADD/MSUB = mul then
    add/sub with two truncations, except that an overflowing product
    dominates (result = +-MAX with the product's sign, whatever ACC is),
    Z/S come from the sum and U from the product; SQRT/RSQRT operate on
    |x| (sqrt(-0) = +0, RSQRT's divide-by-zero sign is fs's alone);
    SQRT.S's operand is the ft field. `ps2f::max/min/eq/lt/le` remain for
    non-COP1 users but the EE FPU and VU use the `vu::f*_bits` versions.
30. **FCR31 / FCR0 / COP2 control registers [hw].** FCR0 = 0x00002E30;
    CFC1 fs < 16 reads FCR0, fs >= 16 reads FCR31; CTC1 keeps only C
    (bit 23), the cause bits 17..14 and sticky bits 6..3, with bits 24 and
    0 reading as 1 (reset 0x01000001). CFC2 of the R register returns its
    23 mantissa bits; control reg 19 reads 0x2E30, reg 24 reads 0xC0C
    (TODO verify), FBRST stores and reads 0, STATUS accepts only the
    sticky 0xFC0 bits, MAC/P/VPU_STAT are read-only, TPC/CMSAR0/1 are 16
    bits. VRNEXT uses the widely documented 23-bit LFSR (taps 4 and 22),
    unverified until M5.
31. **Integer core details [hw]** (lane A). LWR with a partial word
    (addr & 3 != 0) preserves the upper 32 bits of rt.d[0]; only a
    full-word LWR sign-extends (LWL always does). Address-error traps are
    raised by the interpreter (LH/LHU/SH &1, LW/LWU/SW/LWC1/SWC1 &3, LD/SD
    &7) with BadVAddr = effective address, before any bus access; LQ/SQ
    and the unaligned-access family never trap. MTSA = rs & 0xF, MTSAB =
    (rs ^ imm) & 0xF, MTSAH = ((rs ^ imm) & 7) * 2; MFSA writes d[0]
    only. MTC0 Status keeps `value & 0xF0C39C1F`; Cause writes only
    IP0/IP1; Compare clears IP7; PRId is read-only. TLBWR's "random"
    index is Wired + (instructions % (48 - Wired)) - deterministic; TLBP
    matches VPN2 under the entry's PageMask, ASID ignored.
32. **Mul/div and MMI details [hw]** (lane B). Divide never traps: DIV x/0
    -> LO = x >= 0 ? -1 : 1, HI = x; INT_MIN / -1 -> LO = INT_MIN, HI = 0;
    DIVU x/0 -> LO = -1, HI = x (shared `div_s32/divu_u32`, also used by
    PDIVW/PDIVUW/PDIVBW). PHMADH/PHMSBH odd HI/LO words are the odd
    product / its bitwise complement, not zero (ps2tek's "undefined" is
    deterministic on hardware; the plan's guess was wrong). PMULTH-family
    slot layout: lane i -> {lo.w0, lo.w1, hi.w0, hi.w1, lo.w2, lo.w3,
    hi.w2, hi.w3}[i], rd = even lanes. Unlisted MMI slots, PMTHL with
    sa != 0 and PMFHL variants > 4 raise Reserved Instruction.
33. **Timers and INTC** (lane D). Timers are lazy counters on origin-0
    tick grids (2/32/512 EE cycles; HBLANK = line.nth(n)): COUNT is never
    stepped, only computed, and each running timer has exactly two
    scheduler events re-derived from the stored tick index, so a late
    dispatch is still exact. Timer IRQs are the 0->1 edge of EQUF/OVFF;
    guest code must W1C the flag to re-arm (ps2sdk practice). COMP = 0
    with ZRET is a 0x10000-tick period; COUNT written equal to COMP waits
    a full wrap; a MODE write re-anchors without resetting COUNT
    (TODO(verify) x3). HBLANK gating and HOLD are protocol-honest STUBs
    until M3. I_MASK writes toggle, I_STAT writes clear (ps2tek "write 1
    to reverse"; the intc guest test passes with it). Unrouted EE
    register accesses count under the containing register address.
34. **Boot/HLE conventions** (lane E). `ps2emu elf` seeds $sp =
    0x01FFFFF0, $a0 = 1, $a1 = argv (block at 0x00010000), except when
    the libc fioWrite prologue is found: then $a0 = $a1 = 0, because
    ps2sdk's crt0 treats a non-zero a0 as a loader-return block. HLE
    SetupThread(stack = -1) returns 0x01FF0000 (TODO(verify)); SetupHeap
    (size = -1) ends at stack top - stack size; GetOsdConfigParam
    returns 0x00010010 (English, NTSC, non-Japanese) and SetOsdConfigParam
    round-trips; SignalSema clamps at max_count. `--stop-on-unimpl` wins
    over a guest exit in the same slice. Save-state order: MACH, SCHD,
    EEMM, IOMM, EECP, VU0R, HLEK, ETMR, INTC, VBLK, ESIO, DBGX; config
    hash = FNV-1a64("ps2emu-m1", region, ELF SHA-256). ps2autotests' EE CPU
    corpus is 24 ELFs (the plan said 25); 18 pass, 6 xfail (3 m2/m5, 2
    fpu-approx, 1 bd-quirk); an xfail row that starts passing fails the
    test so it gets promoted deliberately.
35. **M2 interface amendments** (additive to the M0/M1 freeze).
    (a) `KernelHook::on_trampoline(core, slot)`: a trampoline-page BREAK is
    offered to the hook before the core stops with `StopReason::Trampoline`;
    the HLE kernel owns the slot table (`hle_slots.h`: 0x00-0xEF "call
    syscall n" for GetEntryAddress, 0xF0-0xF4 return kinds). (b)
    `EeState::idle` + `StopReason::Idle`: the kernel parks the EE when
    nothing is runnable and `Machine::run` skips to the next scheduler
    event without fetching (the idle path from the original spec 4.4); an
    interrupt that becomes deliverable un-parks it. (c) Every guest call
    made by the kernel is a continuation (a POD `Frame` + a trampoline
    return), never a nested run loop, so `EeCore::step` stays non-recursive
    and every bit of kernel state serializes ("HLEK" v2, "EECP" v2 with
    idle + performance counters, "MACH" v2, config hash "ps2emu-m2").
    (d) The kernel is entered from two sites with different resume rules
    (`hle_context.h` `Site`): inside an instruction (syscall, trampoline)
    the successor is `next_pc`; between instructions (interrupt, alarm
    event) it is `pc`, or `pc - 4` with the branch dropped when a branch is
    pending - hardware's EPC/BD rule, the branch re-executes. (e) The kernel
    is split per family (`hle_kernel/threads/calls/misc.cpp`, each owning
    one `dispatch_<family>`), so parallel lanes never edit one switch.
    (f) `MachineConfig::stop_at_sif` / `StopReason::SifBoundary`: `ps2emu
    run` stops at the first SIF register access or Sif* syscall - the M2
    exit criterion is "reached the SIF with zero unimplemented syscalls",
    and the IOP side is M3. (g) `ee_syscalls_probe.elf` stays out of
    `tests/mips/bin/ENABLED` for good: it is a static-scanner probe
    (`mips_bin_test.cpp`) that calls CreateThread(NULL) and exits with the
    result; it was never meant to run to completion.
36. **Thread scheduler** (lane T, `hle_threads.cpp`). ps2tek's absolute-
    priority dispatcher over 128 intrusive ready queues; the running
    thread's registers live in the core and a switch saves/restores a
    `ThreadContext`; id 0 is the idle context. Pinned by the hardware rows
    of ps2autotests `kernel/ee/thread/*` (all 8 pass): status values, the
    self/DORMANT/invalid -> -1 rules, wakeup counts, immediate preemption
    by a higher-priority StartThread, priority reset on exit/terminate,
    the self-suspend "bug" (RUN again after the next reschedule). Blocking
    syscalls always switch and are fatal inside an interrupt frame;
    i-variants only mark a dispatch pending. Rules the corpus does not pin
    (TODO(verify), each unit-tested): a preempted thread goes to the HEAD
    of its queue, a yielding one to the tail; sema waiters are FIFO;
    SignalSema past max_count clamps and returns the id; a WaitSema/
    SleepThread released by DeleteSema/ReleaseWaitThread returns -1;
    wakeup_count clears on DORMANT; ChangeThreadPriority returns the old
    priority; SetupThread(stack = -1) returns 0x02000000 - stack_size
    (ps2tek; `memory/ee/default` needs it) and records that as the main
    thread's stack; when the last live thread exits the kernel stops
    through the exit port with main's ExitDeleteThread code (hardware just
    idles). The fioWrite intercept passes through the dispatcher like the
    real SIF RPC round trip would (suspend.expected needs it).
37. **Call-guest frames** (lane C, `hle_calls.cpp`). Every kernel-initiated
    guest call is a `Frame` popped by a trampoline slot (0xF0 handler, 0xF1
    alarm, 0xF2 syscall override, 0xF3 thread return, 0xF4 idle) or by
    ResumeIntrDispatch (5, 8/-8). Interrupt frames save the whole context
    with the entry `Site`, clear Status.EIE (ExitHandler's `ei` re-enables),
    run on the kernel stack 0x000FFFF0 (alarms: 0x00081FC0 with the
    SetAlarm caller's gp, per ps2sdk eenull.s), restore Status and the
    context exactly, then run a deferred dispatch. `on_interrupt` owns INTC
    once the kernel is active (SetupThread/CreateThread/AddIntcHandler),
    acks the lowest pending line and runs one frame per line. Chain order
    per `intc_order.expected` (-1 append, 0 prepend, id insert-before); a
    verdict with bit 31 set cancels the rest of the chain (the hardware
    row: 0x89ABCDEF stops, 0x76543210 continues - the plan's "-1 only" was
    wrong). HLE alarms run on the HBLANK tick grid without touching T3
    (documented deviation) and are deferred while Status forbids
    interrupts. TODO(verify): AddIntcHandler2 = a3 != 0 with addr 0;
    Enable/DisableIntcHandler by handler id; ReleaseAlarm returns the id;
    installing SetSyscall(0x12C) unmasks INTC 12.
38. **Guest-visible syscall table and the SIF boundary.** The first run1
    stopped at a false "SIF" access: Sony's libkernel installs a word
    search (0x83) and a copy (0x5A) with SetSyscall, then searches kernel
    RAM for those handler addresses to find the kernel's syscall table;
    with the table only in C++ the search ran off the end of RDRAM and
    into the register window. The table is now real guest memory at
    0x80002000 (0x140 u32 entries: syscalls 0x00-0xFF, kernel INTC
    handlers at 0x120 + cause), SetSyscall writes it, GetEntryAddress
    reads it, an entry differing from its default (the "call syscall n"
    trampoline slot) is an override, and the halfword immediates at
    0x800002F0/0x800002F8 that ps2sdk's kernel-mode stub reads encode its
    address. With it the Sony alarm patch installs through the table
    (0xFC-0xFF -> 0x80076000..) exactly as on hardware. Under
    `stop_at_sif` the first Sif* syscall is not executed: the core is
    rewound onto the SYSCALL (onto its branch in a delay slot) and stopped,
    so nothing past the boundary runs or is counted and a state saved
    there re-executes it at M3; without `stop_at_sif` the Sif* family
    counts as unimplemented. SIF registers (block 0xF2) route to a
    counting `SifBoundary` device that also stops under `stop_at_sif`
    (lane R; "MACH" v3, "SIFB" v1). TODO(verify): loads above RDRAM
    (0x02000000-0x0FFFFFFF) read 0 instead of faulting.
39. **COP0 performance counters and the remaining syscalls** (lane P).
    MFPS/MTPS/MFPC/MTPC (COP0 reg 25, encodings from the ps2dev objdump of
    ISC `performance.elf`) pass `cpu/ee_cop0/performance`: PCR0/PCR1 are
    lazy like Count and count processor cycles while CTE is set and any of
    the counter's mode bits is (TODO(verify): user-only counters count in
    kernel mode too); every other event counts nothing (STUB). The rest of
    the syscall table (GS CRT/IMR/H-V params, GetCop0/CpuConfig, cache,
    TLB family into the COP0 scratch, OSD config 1/2, _print into
    ee.stdout, Deci2Call -1, MachineType 0, recorded handler
    registrations, event flags -1, reboot family fatal) either implements
    its contract or falls to `unimplemented_syscall`; values ps2sdk does
    not pin are TODO(verify) at the case. Six own guest programs (threads,
    sema, sleep, alarm, setsyscall, handlers) exercise preemption, FIFO
    waiters, the idle EE waking on an interrupt, alarms, syscall overrides
    and handler chains end to end.
40. **M3 interface amendments** (additive; the step-0 freeze, tag
    `m3-interfaces`). (a) IOP core `src/iop/iop_core.h` / `iop_state.h`:
    32-bit GPRs, MIPS I load-delay slot as a pending `(load_reg, load_val)`,
    time kept in EE cycles (+8 per instruction, 36.864 MHz = EE/8), stop
    reasons mirroring the EE's; `IopKernelHook` (`iop_kernel_hook.h`).
    (b) **Amends #8**: `+0x100000` does not fit BREAK's 20-bit code, so HLE
    import stubs become `break 0x80000 | lib<<8 | ordinal`, unresolved ones
    `break 0x70000 | index` (IMPORT-MISSING table), and the IOP trampoline is
    its own BIOS page 0x1FC20000 (`break 0x2000+slot`, $ra =
    0x9FC20000 + slot*16), disjoint from the EE page in the shared ROM buffer.
    (c) `IopDevice` gets the access width (SPU2 is a 16-bit register file);
    `IopIoHub` routes INTC/DMAC/timers/USB/SIO2/SPU2/SIF/exit port/CDVD by
    address range. (d) `sif::Sif` owns MSCOM/SMCOM/MSFLG/SMFLG/CTRL/BD6
    (EE sets MSFLG and clears SMFLG by writing; the IOP the reverse - ps2tek
    "SIF Registers"), the SIF1 (EE->IOP) and SIF0 (IOP->EE) queues, and an
    EE and an IOP register view. The EE HLE kernel's SifSetDma queues SIF1
    directly: the guest never programs EE DMAC ch6, so the EE kernel's SIF1
    tag format (which ps2sdk does not document) never matters. (e) `EeDmac`
    (register file for all 10 channels, D_STAT CIS/CIM, INT1) with a ch5
    dest-chain engine fed by `Sif`; the other channels are M4. (f)
    `iop::hle::IopHle` is only the Machine-facing surface at step 0 (parks
    the IOP, refuses every hook call); its internals (threads, frames, the
    library registry, RPC table, per-library dispatch seams) freeze in step
    0b once wave 1 (core, loader, EE-side SIF) is integrated - a sequencing
    refinement of the plan, so wave 2 designs against a working core.
    (g) `iop_hle_exports.h`: the ordinal tables for the 25 HLE libraries,
    generated from ps2sdk `exports.tab` files (none mentions another
    emulator) and sized to the export counts of the real IOPRP270 modules on
    Disgaea's disc; mismatches (ioman 1.04 = iomanX's table, sysclib and
    cdvdman truncated to 43/123) are listed in its header. (h) `Machine`:
    each slice runs the EE, then the IOP to the time the EE reached, then
    the scheduler; a parked core skips its share without fetching;
    `load_irx` parks the EE and starts a module on the HLE IOP (the harness
    stop is GuestExit code 0 once the entry returned and nothing is left
    runnable or timed); "MACH" v4, config hash "ps2emu-m3". (i) VblankSource
    also raises IOP INTC lines 0 / 11. (j) `EventKind::IopKernel` for the
    IOP HLE's timed work. (k) Tests: `IOP irx:` cases run
    `tests/autotests/ENABLED_IOP` (the 23 vendored ps2autotests IOP rows)
    and `tests/mips/bin/ENABLED_IOP` (own IRX, built by `make mips` with
    the ps2dev image's ps2sdk IOP headers, linkfile and `iopfixup`), all
    `xfail m3` until wave 2.
41. **Corrections to the M0 recon.** (a) #17's "zero disc IRX" is wrong:
    Disgaea packs 7 IRX in `\SYSTEM\MODIRX.PAK` (u32 count, then {offset,
    size} pairs, 0x40-aligned; entry 0 is an image): sio2man, mcman,
    mcserv, padman, libsd, usbd and the game's own "NIS IRX", all loaded
    with SifLoadModuleBuffer and all LLE. The recon only matched loose
    `*.IRX` names; `ps2emu info` gains an embedded-IRX scan (lane L). The
    ranking itself stands (the score would drop by one bracket). (b)
    The M2 status notes said ps2autotests has no IOP CPU corpus; it has 23 IOP
    rows (7 cpu/iop, 16 kernel/iop) with hardware-recorded output. (c)
    IOPRP270.IMG holds LOADCORE, SIFCMD, SIFMAN, THREADMAN, IOMAN,
    MODLOAD, FILEIO, CDVDMAN, CDVDFSV, LOADFILE, TIMEMANI, ROMDRV, EESYNC,
    SYSCLIB, STDIO: all stay HLE (the original spec 4.7); sysmem, intrman,
    dmacman, heaplib, secrman and vblank come from neither image and are
    boot-ROM HLE.
42. **R3000A core rules** (lane I, pinned by ps2autotests cpu/iop, 7/7).
    Load-delay slot: a load parks (reg, value); it lands after the NEXT
    instruction retires, and if that instruction writes the same register
    its write wins and the load is dropped (lsudelay rows "0/1/2"). The
    in-flight load lives in IopState (load_delay_watch/val), not a local, so
    IopCore::commit_load() resolves it from inside an HLE trap: an import
    whose argument was loaded in the caller's `jal` delay slot must see it.
    HI/LO need no interlock (hilodelay rows). MULT/DIV edge cases equal the
    R5900's. Every exception except INTERRUPT is fatal (no BIOS vector).
    Devices: IOP DMAC moves a block in one IopDmaStep (words x 8 EE cycles,
    TODO(verify)); DICR/DICR2 flags latch only when the channel's mask bit
    is set; timers always count (no enable bit), GATE and HBLANK sources are
    counted STUBs; SIO2 answers 0xFF ("no device") synchronously; SPU2 TSA
    is a byte offset (TODO(verify)); USB OHCI self-clears HCR, 2 empty ports.
    `PageTable::find_handler` compares `vaddr & kAddrMask`: on the IOP a
    kseg1 access (0xBF80xxxx, what LLE drivers use) must reach a device
    registered at its physical address - before the fix Disgaea's LLE
    drivers produced 646 bogus unmapped hits.
43. **SIF transport and EE DMAC** (lane S). SIF1 and ch5/SIF0 are paced at
    sif::kEeCyclesPerByte = 1 (TODO(verify)); a batch shares one id and
    "every id <= done_id is done"; a transfer copies when it starts moving,
    the event only marks completion. ch5 drains the SIF0 queue until an
    IRQ-tagged transfer with CHCR.TIE stops it (serializing the EE's single
    command buffer). D_STAT CIS write-1-clears, CIM write-1-toggles, INT1 =
    CIS & CIM; starting a non-SIF channel completes at once, counted (M4).
    The EE kernel's DMAC dispatcher acks CIS before running the chain
    (TODO(verify) order). With live DMAC delivery the ps2autotests row
    kernel/ee/interrupt/dmac_order passes (EE rows now 31 pass / 4 xfail).
    The SIF boundary, SifBoundary device, stop_at_sif and StopReason::
    SifBoundary are gone; `run` exits 0 on its budget with clean counters.
44. **IOP HLE kernel** (lane K; ps2autotests kernel/iop 16/16, own IRX
    hello/threads/intr). Object handles are (type<<16)|(slot<<8)|gen so a
    stale id never names a new object. Hardware rows pin: CreateThread
    accepts only TH_ASM/TH_C/TH_UMODE (else -401), priorities 1..126, an
    unsigned stack-size check (-404/-400), current priority 0 until
    started; ReleaseWaitThread returns 0 and the woken thread gets -418;
    EA_SINGLE event flags are busy only while a thread waits; message boxes
    are circular with stable MSPRI order; VPL is a port of ps2sdk heaplib
    (4056 usable bytes of a 0x1000 pool); a NULL intr handler registers but
    leaves the line free; a handler returning 0 leaves its line masked;
    printf %p = %x without 0x. Chosen, not pinned (TODO(verify)): a module
    entry runs in its own priority-8 thread (real modload uses the caller's
    thread); Disable/EnableDispatchThread and Suspend/ResumeThread follow
    ps2sdk's KE_ERROR returns; the DMA interrupt flags are read at DICR bits
    24-30 (ps2sdk's decompiled intrman contradicts itself); QueryBootMode
    reports none; SecrAuthCard = no card; export slots named _retonly/
    _retzero/_retneg do what the name says, uncounted. Heap = [0x20000,
    2 MB); the reserved low 128 KB hold the vectors, stacks and HLE buffers.
45. **SIF commands, RPC and the disc services** (lane R). IOP->EE sends are
    [payload] + header(INT_O) as one SIF0 batch from HLE ring slots (SIF0
    copies only when the EE consumes it); a full queue parks HLE sends in an
    ordered backlog. SIF1 packets are copied out on arrival and processed in
    interrupt context (INTC line 3), which also runs the pending dispatch.
    INIT_CMD opt 0 clears MSFLG CMDINIT and sends SET_SREG {0, 1} once (the
    byte layout ps2sdk's IOP code writes looks buggy; we send the evident
    intent). RESET reboots after 10 M EE cycles (TODO(verify)) and lists the
    IOPRP image's modules, all HLE. **Disgaea's EE fileio client speaks
    Sony's SDK 2.x FILEIO protocol, not ps2sdk's**: a 0xFF call returns
    "2700" and two result buffers, other calls get a 4-byte ack and their
    result arrives as a block DMA'd to one of those buffers plus SIF command
    0x80000011, reads split into 64-byte head/tail lines; without the 0xFF
    call the ps2sdk protocol is used. Values chosen (TODO(verify)): rom0:
    ROMVER "0170AC20030227\n"; sceCdReadClock 2004-01-01 00:00:00; disc
    reads at 4x DVD / 24x CD with no seek time; a rom0 load of an HLE module
    answers id 0x100. The disc is attached to the Machine (survives reset;
    volume id + sector count join the config hash). Counted as IMPORT-UNIMPL
    (Disgaea hits none): guest SIF command handlers, the IOP-side RPC client,
    SetSif1CB, SendCmdIntr, sifman Dma0-2, ioman open on an LLE-registered
    device.
46. **M4 interface amendments** (step 0, tag `m4-interfaces`). Disgaea draws
    only through GIF PATH3 from EE-built packets (normal-mode `CHCR 0x101`
    from sceGsPutDrawEnv/ExecLoadImage, chain `CHCR 0x105` REF+END from its
    own DMA helper); no VU1/XGKICK, VIF DIRECT, MPG or IPU. So M4 needs no
    VU work. New units: `src/gs/` GsMemory (4 MB, swizzles, BITBLT packers,
    CLUT with CBP0/CBP1), GsRegs/GsPriv/Vertex/Prim (raw 64-bit register
    values + constexpr field decoders), Gs (general-register writes, vertex
    queue - strips/fans split into LINE/TRIANGLE prims before the
    rasterizer -, transfers, privileged registers as an MmioHandler on the
    three 0x12000000 aliases), Gif (PATH1/2/3 parser and arbitration, an
    IoDevice for 0x10003000 + the 0x10006000 FIFO), Rasterizer (virtual
    `draw` so front-end tests use a fake), Crtc (one RGBA frame per vblank,
    PNG encoding in memory), `src/vu/vif.{h,cpp}` VIF0/VIF1 (register-honest,
    VU-side commands counted for M5). The EE DMAC gets attachable DmaSinks
    per channel, a per-channel source engine (normal + source chain; with TTE
    the tag reaches the sink as {0, tag_hi}, the zero low words decoding as
    VIF NOPs), and the CPCOND0 output `((~D_PCR.CPC | D_STAT.CIS) & 0x3FF)
    == 0x3FF` pushed to EeCore.s.cpcond0 (it was hard-wired true; Disgaea's
    DMA wait loop at 0x1f2650 spins on BC0F). IoDevice gains write128/
    read128 (default: four words) and EeIoHub routes 16-byte accesses, so the
    FIFOs see whole quadwords. VblankSource gains start/end hooks: the
    Machine sets CSR.VSINT/FIELD, reads the CRTC back into `last_frame`,
    counts non-black frames and calls an optional frame sink (the CLI's
    `--dump-frames DIR [--dump-every N]`, frame_NNNNN.png by vblank index).
    The kernel's GsPutIMR writes the GS IMR and SetVSyncFlag stores the real
    CSR. CSR REV/ID read 0x551B (TODO(verify)): Disgaea's ResetGraph saves
    REV and its PutDispEnv switches register sets when REV == 1, so any
    non-1 value keeps the circuit-2 path. Save state: MACH v6 (+ frame
    counters, raster stats), DMAC v3, new GSMM/GS  /GSRG/GSPR/GSTX/GIF /
    VIF0/VIF1 sections; config hash "ps2emu-m4". Golden images: six own
    programs (tests/mips/ee/gs_*.c: sprites/scissor/offset, triangles/
    strips/fans/lines/points + PACKED + chain DMA, UV/STQ/REPEAT/CLAMP/
    bilinear/MODULATE textures, T8/T4 CLUTs, blending/alpha test/Z24
    GEQUAL/FBMSK, CT16 frame + REGLIST + local->local copy) whose captured
    frame CRC is compared with tests/golden/<stem>.crc. They are regression
    locks, not hardware truth (no captures exist); pixel-level truth comes
    from the rasterizer unit tests' hand-computed values.
47. **GS local memory layout, source and status** (lane M). ps2tek has no
    page/block/column tables (its GS section covers registers, transfers,
    textures and buffers only), psdevwiki refused automated access and
    ps2sdk carries no tables. The swizzles in src/gs/gs_mem.cpp are the
    documented organisation (512 pages x 32 blocks x 4 columns) written as
    bit-interleave formulas from general knowledge of the GS; no emulator
    source was read. The whole layer is TODO(verify) against hardware: the
    tests prove internal consistency (bijective pages, no collisions,
    8H/4HL/4HH aliasing only the top bits), not the true order. A wrong table
    is invisible while data is written and read back in one format (textures
    uploaded and sampled as the same PSM, frames drawn and displayed as the
    same PSM), which is everything Disgaea's first frames do; cross-format
    aliasing (render-to-texture, CT32 uploads read as T8) would expose it.
    Other choices: Z formats = colour block table XOR 24; T8/T4 pages per row
    = bw/2 (bw 1 -> 1); a non-page-aligned bp is added; CLD 6/7 act as 0;
    CPSM other than CT16/CT16S acts as CT32; CSM2 reads CT16; CT32 CLUT CSA
    masked to 15, CT16 to 31; copy_local across formats truncates to the
    destination width. CLUT buffer: a CT32 entry e is split across
    clut_[e] / clut_[256+e]; clut_entry applies CSA*16 (the rasterizer passes
    CSA only for T4 formats).
48. **DMAC engine, VIF, GIF and GS front-end rules** (lanes D, G).
    DMAC: STR 0->1 schedules the first step one quadword-time later; a step
    moves <= 64 quadwords and reads <= 64 tags, each costing
    kEeCyclesPerQw = 2 EE cycles (TODO(verify)), so N <= 64 qwords complete
    at t + 2 + 2N; the step after the last data clears STR and sets CIS;
    normal QWC 0 completes at once; chain start with QWC > 0 sends MADR data
    first with CHCR.TAG as the last tag; REFS = REF; STR 0 mid-transfer
    stops and keeps MADR/QWC/TADR; bad addresses / a third CALL end the
    transfer with CIS (counted). Interleave, MFIFO and VIF1 DIR=0 are
    counted STUBs that complete; stall control (STD) is counted and the
    transfer proceeds; D_CTRL.DMAE is not gated. CPCOND0 is live. VIF:
    decoder state packed in cmd_ (documented in vif.cpp); DIRECT data starts
    at the next quadword, MPG at the next doubleword; UNPACK consumes a
    NUM/CL/WL-derived word count (NUM 0 = 256) and is a STUB (M5); MPG NUM 0
    = 512 words, DIRECT IMM 0 = 65536 qwords; ERR.MII masks the I-bit
    interrupt and its stall; VIF1-only commands on VIF0 set ER1; MSCAL*
    update ITOP/TOP/DBF only (no VU at M4); a FIFO write to a stalled VIF is
    dropped (no FIFO model, FQC 0). GIF: PRE honoured for PACKED/REGLIST,
    not IMAGE; a waiting higher-priority path only preempts at a packet
    boundary inside one push (an idle GIF serves the first caller); TAG0-3/
    CNT/P3* always readable; GIF_STAT.APATH is 0 once an EOP packet is
    consumed (Disgaea's SyncPath). GS: TEX2 overwrites TEX0 PSM (25..20) and
    CLUT fields (63..37); a SIGNAL while CSR.SIGNAL is set takes the new ID
    at once; CSR RESET clears the general registers, queue and transfer
    only; FIELD and NFIELD both report the vblank field parity; IMR stored
    as written; TRXDIR 1 and EXTWRITE/BUSDIR local->host are counted STUBs;
    Cat::gs_reg ids 0x1000 PRIM 7, 0x1001 TRXDIR 0 start failed, 0x1002
    HWREG dropped, 0x2000 IMAGE dropped, 0x2001 FIFO write refused.
49. **Rasterizer and CRTC conventions** (lanes R, C; all TODO(verify),
    written at the top of gs_raster.cpp / gs_crtc.cpp). Pixel (px, py) is
    sampled at the integer 12.4 point (px*16, py*16); sprites cover
    x0 <= px*16 < x1 (right/bottom exclusive); a point is the 1x1 sprite at
    its coordinate; triangles use exact 64-bit edge functions with a
    top-left fill rule; lines are DDA, first vertex in, last out, minor axis
    rounded to nearest. All loops run on the bounding box clipped to
    SCISSOR (<= 2048x2048). Attributes interpolate barycentrically with
    truncation. No host floats and not the ps2float wrappers (their ftoi
    goes through a host double): S/T/Q bit patterns are decoded with
    integer code, aligned per prim to the largest exponent (24-bit
    relative precision), and u = (sum w S) * 2^(TW+8) / (sum w Q) in 128-bit
    integers (exact perspective division, one divide per pixel - slow on
    large STQ triangles, M7). Bilinear: centres at i+0.5, 8-bit weights,
    LOD 0 only, the LOD sign picks MMAG/MMIN from the last vertex's Q per
    prim. Fog uses one shift ((F*C + (255-F)*FOGCOL) >> 8). ZTE 0 = ALWAYS;
    Z saturates to the buffer width; blend selector 3 = 0 (A/B/D) or FIX
    (C); Ad of CT24 = 0x80, of 16-bit = bit15 ? 0x80 : 0; AA1 = ABE without
    coverage. CRTC: each circuit is (DW+1)/(MAGH+1) x (DH+1)/(MAGV+1)
    framebuffer pixels, the frame is the union on a grid of the smallest
    magnification with its origin at the smallest DX/DY (Disgaea: 640x224;
    own programs: 256x224), capped at 2048x2048, 1x1 BGCOLOR when nothing
    is enabled; interlaced FIELD mode line-doubles the current field;
    CT16 expands x << 3, CT24 alpha 0x80; circuit 1 blends over circuit 2
    (or BGCOLOR with SLBG) with ALP (0xFF = 1.0) or its pixel alpha (0x80 =
    1.0); output alpha forced to 0xFF. PNG via stb_image_write into memory,
    byte-identical for identical frames.
50. **Disgaea's first picture and the fixes it needed** (integration).
    (a) The M3 run1 never reached the main loop: after IOP init the game
    called padman's RPC 0x80000100, whose LLE handler starts a priority-20
    thread; the preemption switched thread 4 out mid-call and
    `on_switched_in` read `cont::RpcLoop` as "parked in sceSifRpcLoop" and
    re-entered the loop, abandoning the call (no reply, EE blocked in
    WaitSema forever). cont::RpcLoop now only resumes the loop when the
    thread is not inside a guest call (`!in_call`); own IRX rpc_server fno
    3 (DelayThread inside the handler) and fno 4 (starts a higher-priority
    thread) pin it. (b) cdvdfsv N-command 13 (sceCdReadIOPMem, ps2sdk
    libcdvd-rpc.h rpc5_0D {lbn, sectors, buf, mode, pad, eedest}) reads
    sectors into IOP RAM at once and replies 1 (TODO(verify) result value
    and pacing); Disgaea's NIS module streams through it. (c) Before its
    IOP reset completes Disgaea counts down a 100 M-iteration delay loop
    (0x127450, ~160 frames of busy EE); that is the game's own timing, not
    an emulator stall. With (a) and (b) the first non-black frame is vblank
    480 (Disgaea's "Memory card (PS2) not found" dialog), so `make run1`
    runs 600 frames and dumps every 60th frame; tests/regress/SLUS-20666
    checkpoints frames 480 and 600 (crc 4ee65637), replayed by the new
    `ps2emu regress` (input.txt is M6). Process note: lane C read ps2sdk's
    gs_privileged.h in the same command as its provenance grep, which
    matches the grep; nothing from it was used (the macros it printed are
    the bit layouts already recorded in ee_regs.h).
51. **M5 scope and game target** (decided, 2026-09-23). Disgaea's
    code has no VCALLMS and no VIF kick besides SyncPath polling, and its 3D
    scenes sit behind a pad press (M6). M5's "3D geometry renders" exit is
    therefore met on the runner-up target Fantavision (SCUS-97105, ISO; 994
    COP2 macro ops, VIF MPG/MSCAL codes in its ELF) via `make run2`
    (tests/regress/TARGET2); Disgaea stays a regress lock and its 3D scenes
    move to M6's exit. Baseline before any M5 work (600 frames): black
    screen, 6 sprites, EE idle 70% of the time, IOP import timrman:5
    ReferHardTimer unimplemented, SPU2 ADMA / IOP DMA-with-DPCR-off stubs -
    it stalls in IOP-side sound setup before touching the VIF.
52. **M5 interface amendments** (step 0, tag m5-interfaces).
    (a) `vu::Vu` (src/vu/vu.h): one core for VU0/VU1 on the EE-cycle
    timeline (1 pair per EE cycle, TODO(verify)); run_to(t) after every EE
    slice (Machine run loop, after the IOP) and at every EE-visible sync
    point; pipeline state = VF ready times (FMAC latency 4), a MAC/status/
    clip history ring (lower readers see values 4 cycles old), pending Q
    (DIV/SQRT 7, RSQRT 13) and P, branch/E-bit delay slots, XGKICK walker
    with PATH1 retry; VU0 lower LQ/SQ/ILW/ISW at quadword 0x400..0x43F is
    the VU1 register window (VF, VI, control in CFC2 order). Serialized as
    VU0S/VU1S v1; VU1's registers are the new VU1R section.
    (b) `vu_ops.h`: pure exec_upper/exec_lower/upper_regs/lower_regs.
    Lower runs first into a LowerOut and must not modify registers; upper
    then writes VuRegs through vu_alu (the one FMAC implementation shared
    with COP1/COP2 macro); the core commits the LowerOut (lower wins a
    same-register write).
    (c) EE COP2 <-> VU seam `ee::Cop2Host` (null = M1 behaviour for bare
    core tests), implemented by `vu::VuHost`: VCALLMS imm / VCALLMSR start
    VU0 at pair imm / CMSAR0; CTC2 CMSAR1 starts VU1 (waiting for a running
    VU1 first, TODO(verify)); CTC2 FBRST and CFC2 VPU_STAT go to the host;
    BC2 tests VU0 busy. Interlock: the .I forms of QMFC2/QMTC2/CFC2/CTC2,
    every V* macro op, VCALLMS*, LQC2/SQC2 wait for VU0's program to end;
    plain moves only sync the VUs to the EE clock (TODO(verify)).
    (d) `EeDmac::kick(ch)`: a sink that can accept data again retries a
    stalled channel at now + 1 (the 128-cycle poll stays as the fallback).
    (e) `Gif`: set_path_free_hook (Machine: PATH1 -> VU1 XGKICK retry,
    PATH2 -> VIF1, PATH3 -> DMAC kick ch2), path_busy, path3_image_active
    (DIRECTHL), per-path primitive counters (summary line
    `gs_prims_by_path`, the proof that geometry came from VU1).
    (f) `Vif`: set_vu / set_dmac, vu_ended (the VU end hook) and
    gif_path_free resume MSCAL/MPG/FLUSH*/DIRECT waits.
    (g) Machine: members vu1_regs_, vu0_, vu1_, vu_host_ between gif_ and
    vif0_; MACH v7 (sections ... vif0, vif1, VU1R, VU0S, VU1S); config hash
    "ps2emu-m5"; summary adds gs_prims_by_path, vu_pairs, xgkicks.
    (h) Tests: 20 more ps2autotests rows (dma/dmac, dma/spr, dma/vif, gs,
    vu/*); dma/vif/mskpath3, gs/label and gs/signal already pass at step 0,
    the rest start `xfail m5`. Own programs: ee_vu0_micro (SIO text, hand-
    computed .expected; own-program ENABLED rows now accept `xfail`),
    ee_vu1_cube and ee_vif_paths (GS goldens). Microcode is real VU
    assembly: the ps2dev image ships dvp-as ($PS2DEV/dvp/bin), so the .vsm
    files next to each program are assembled into .vutext and linked into
    .data (link.ld KEEPs .vutext/.vudata); the only reference read for its
    syntax was ps2sdk samples/draw/vu1 (Makefile + draw_3D.vsm, provenance
    grep clean).
53. **VU core timing and pair rules** (lane V, all TODO(verify) beyond
    what vu/lower/fdivdelay and vu/upper/clip pin; written at the top of
    src/vu/vu.cpp). One pair per EE cycle; a VF result is ready at issue + 4
    and a pair stalls whole until all its VF sources are ready (per register,
    not per field; ACC/I/Q/P/R never stall); flags go into a ring with
    ready = issue + 4 and lower readers see the newest ready entry; Q lands on
    the absolute clock at issue + 7 (DIV/SQRT) / 13 (RSQRT) whatever stalls
    happen in between, the WAITQ pair's upper already sees the new Q, a second
    FDIV waits for the first; EFU stalls end one cycle before P lands
    (ps2tek); the pipeline drains at program end; VI writes commit at the end
    of the pair; E bit: the delay slot runs, TPC = the pair that would run
    next (the branch target if one is pending); E/D/T inside the E slot are
    ignored; D/T stop and interrupt only with FBRST DE/TE; a branch in a
    delay slot runs the first target as its slot; XGKICK pushes as far as the
    GIF accepts, retries every pair / run_to / path-free, and a second
    XGKICK stalls the unit after its own pair; reset() fires the end hook of
    a running program; the VU0 window mirrors every 0x800 quadwords and
    follows CTC2's write masks. vu_ops (lane O): lower runs first into a
    LowerOut; unknown upper words are NOPs, unknown lower words are counted
    `invalid`; XGKICK/EFU on VU0 are invalid; XTOP/XITOP 10 bits; JALR reads
    its target before the link is written (branch.expected).
54. **EFU and the adder** (lane O, integration). EFU results are modelled on
    ps2float with per-op rounding offsets fitted to vu/lower/efu.expected
    (ERCPR +212/256 ulp before truncation, ERSADD +128, ESQRT +48, ELENG +96,
    the second 1/x of ERSQRT/ERLENG +64, EEXP's 1/x +128; ESIN a 5-term odd
    series summed in order, EATAN pi/4 + an odd series in (x-1)/(x+1)); 195 of
    208 rows are bit-exact and the row is `xfail efu-approx` (the 13 misses,
    e.g. EATAN(0) = 0x33e60000 on hardware, are listed in vu_ops_lower.cpp;
    EATAN's is not reachable with any ps2float add). vu/games/triace misses
    by one ulp (53.1 + -1.05e-7, exponent gap 29: hardware keeps 53.1, our
    64-guard-bit aligner truncates one ulp down): `xfail adder-width`. A
    narrower aligner was tried (1..5 guard bits) and broke the ps2float unit
    rules and cpu/ee_fpu/arithmetic, so the shared adder is unchanged until a
    second oracle pins the width.
55. **VIF, DMAC SPR, GIF paths** (lanes F, D; TODO(verify) lists in vif.cpp,
    ee_dmac.cpp, gif.cpp). VIF: V4-5 = R 4..0<<3, G 9..5<<3, B 14..10<<3, A
    15<<7; STMOD 3 = data with ROW := data; mask row = min(cycle, 3); WL 0
    acts as 256; the cycle counter restarts at every UNPACK; V3 w = 0; a
    waiting VIFcode is not consumed (CODE shows it, VPS 2) and the DMAC is
    kicked when the wait clears; a VIS/VSS/VFS/ER1 stall queues up to 8 / 16
    more quadwords (intstall requires the DMA to finish), FQC reads 0; MPG and
    MSCAL wait for the VU, MSCALF/FLUSH also for PATH1/2 and a pending
    XGKICK, FLUSHA for an idle GIF, DIRECTHL while a PATH3 IMAGE is active.
    SPR ch8/9: SADR masked to 0x3FF0, D8/D9 drop MADR bit 31, fromSPR dest
    chain reads its tags from SPR, interleave skips MADR only, D_SQWC fields 8
    bits (TQWC 0 = 256). GIF: path-free notifications are deferred to the end
    of the outermost push/register write and delivered PATH1 first; Machine
    wakes VU1 (PATH1), the DMAC (PATH3) and VIF1 (every path). IMAGE data past
    the end of a transfer is discarded and counted as a STUB (Fantavision
    sends NLOOP 2048 for a 16 KB T8 upload): assumed hardware behaviour.
56. **IOP/SPU2/CDVD/CRTC fixes Fantavision needed, and the IPU** (integration
    + lane I). (a) The HLE IOP boot now leaves dmacman's post-init state (ps2sdk
    iop/system/dmacman _start: DPCR = DPCR2 = 0x07777777, DMACEN = 1) and
    DMACINTEN bit 0 set (no ps2sdk module writes 0x1F80157C, yet intrman's DMA
    dispatch needs channel interrupts: TODO(verify) as the post-BIOS value).
    (b) timrman ReferHardTimer per ps2sdk timrman.c. (c) SSBUS configuration
    registers 0x1F801000-1F and 0x1F801400-1F are stored ("SSBS"). (d) SPU2:
    an IRQA hit raises INTC 9 only with CORE_ATTR bit 6 (ps2sdk libsd-common.h
    SD_ENABLE_IRQ) - before, every DMA over IRQA 0 called libspu's unset IRQ
    callback through address 0; STATX reads idle (bit 10 SD_IO_IN_PROCESS
    clear, bit 7 set: libspu's _spu_FiDMA waits for it, TODO(verify)). (e)
    cdvdman sceCdRead/sceCdSync/sceCdSearchFile/Seek/Standby/Stop/Pause/Break
    for LLE modules (reads complete at once). (f) CRTC interlaced FRAME mode
    (SMODE2 INT+FFMD) scans (DH+1)/2 consecutive rows per field,
    line-doubled (Fantavision's 640x224 double buffers with DH 447 showed the
    second buffer below the first). (g) IPU (lane I, src/ipu): registers,
    8-quadword FIFOs on ch4/ch3 (+ EeDmac::attach_source), exact MPEG-2 bit
    consumption for VDEC/BDEC/IDEC (VLC tables typed from the public standard,
    TODO(verify)), SETIQ/SETVQ/SETTH/CSC/PACK sizes, all output zero (black,
    counted; dequantisation/IDCT/colour are M6). (h) Machine clears the log
    clock in its destructor (ASan use-after-free in later tests). (i) The M5
    game exit was not reached: blocker B1 (the intro FMV never finishes).
57. **M6 scope and interfaces** (decided 2026-09-23; step 0, tag
    m6-interfaces). (a) Sources: ITU-T H.262 | ISO/IEC 13818-2 (the MPEG-2
    video standard, a published spec, not emulator code) is an allowed
    source from M6; it closes #56's TODO(verify) on the IPU VLC tables once
    lane I re-checks them against annex B, and it governs dequantisation
    and the IDCT (accuracy per IEEE 1180). (b) #47 (GS swizzle) stays
    TODO(verify) and is fixed only on visual evidence from games; a counter
    for cross-format texture reads shows when it is exercised. (c) The
    efu-approx and adder-width xfails carry over (#54). (d) Window: a
    Windows ps2emu.exe cross-built inside Docker (mingw-w64 + SDL2's mingw
    development release) with PS2EMU_SDL=ON; builds stay Docker-only and
    the headless Linux build/tests stay the gate. (e) ROM sweep: `make
    sweep` boots every ROM headless; cheap shared blockers are fixed, every
    remaining failure gets a blocker entry naming the missing feature; no
    deep per-game work. (f) Gameplay proof is scripted input (regress
    input.txt) with CRC checkpoints and looked-at PNGs; live play is a
    bonus. (g) Audio: full SPU2 voices, AutoDMA, core mixing and reverb,
    WAV headless and SDL audio in the window.
    Interfaces: common/input.h (PadState active-low, InputScript grammar
    `<frame> <port> <state>`, LiveInput recording; the Machine samples its
    InputSource at every VblankStart and hands the state to the SIO2 pads, so
    replay depends only on the frame index; not saved). common/audio.h
    (AudioSink, WavWriter with hash/peak/non-silent counts). SIO2 moved to
    iop/sio2.{h,cpp} (section SIO2 v2) with Sio2Peripheral (one exchange per
    queued command) implemented by Ds2Pad (ports 0/1, "DS2P") and
    MemCardPort (ports 2/3, always no card, "MCRD"). SPU2 moved to
    iop/spu2/spu2.{h,cpp} (SPU2 v2): Spu2(intc, iop clock), bind(sched),
    run_to(t) on the 48 kHz grid (kSpu2SamplePeriod = 6144 EE cycles),
    caught up at every register access and at every Machine slice,
    set_sink / set_dmac. ipu/ipu_decode.h: scan orders, quantiser_scale,
    dequantise, idct, csc_rgb32/rgb16 (pure, integer). CLI: `run --input F
    --wav F` (summary: input_events, pad_commands, card_commands,
    spu2_samples, spu2_keyons, audio_*), `elf --input F`, regress replays
    <id>/input.txt, ENABLED rows take `input=<file>`. tests/mips/mk/*.mk are
    per-lane Makefile fragments. MACH v9, config hash "ps2emu-m6".
58. **SIO2, DualShock 2 and the empty card slot** (lane P). Commands come in
    through FIFO_IN or ch11, are split per SEND3 descriptor (a zero word ends
    the queue) and go to the port's peripheral (0/1 pads, 2/3 card slots,
    ps2sdk sio2man); replies go out through FIFO_OUT or ch12, one DMA block
    per RX_DMA descriptor (layout from ps2sdk mcman's reply offsets). RECV1 =
    0x1100 when all answered, else + 0xC000 + 0x10000 << index per missing
    reply. CTRL START/RESET are one-shot. Our IOP DMAC is not paced by device
    requests, so a ch12 that runs before START runs the queue early (same
    bytes). Ds2Pad: digital/analog/pressure modes, 40h-4Fh per ps2sdk padman
    (0x44 = set main mode + lock). The card slot never answers, which is
    mcman's no-card condition (-11 from McDetectCard2, libmc type 0). The
    Machine samples its InputSource at every VblankStart. All other SIO2
    details (RECV bits, RECV2 = 0xF, 79h entry rule, pressure masking) are
    TODO(verify) in sio2.cpp / ds2pad.cpp. Disgaea's card dialog now appears
    at frame 483 instead of 480 (padman does real work): the regress
    checkpoint moved to 490 (same CRC 4ee65637).
59. **IPU pixels** (lane I). Sources: H.262 (2000) for scan orders, table 7-6,
    inverse quantisation (7.4, saturation, mismatch control), the IDCT
    (annex A, IEEE 1180: peak error 1, worst per-coefficient MSE 0.0005) and
    the annex B VLC tables (every table checked; only the MPEG-1 stuffing code
    and D-picture type stay TODO(verify)); ps2sdk libmpeg for the PS2 layouts
    (RAW16 = RAW8 widened, SETIQ in zigzag order, 16x16 RGBA32 per
    macroblock). Colour conversion is BT.601 studio range in 16-bit fixed
    point, SETTH alpha 0/0x40/0x80, RGB16 dither = the GS DIMX pattern of
    ps2sdk libgs, VQ nearest by squared distance: all TODO(verify). The M5
    VDEC escape/stuffing values were swapped (escape 0x23, stuffing 0x22,
    confirmed by libmpeg and Fantavision's own decoder), so the M5 figure of
    12,803 macroblocks was wrong: Fantavision decodes 5 pictures (6,055
    macroblocks) that look like real video, then its reader stalls (B1).
60. **SPU2** (lane S). SPU RAM addresses are halfword units (ps2sdk freesd /
    libspu2); the lower voice-mask register holds voices 0-15. 24 voices x 2
    cores: ADPCM (ps2sdk tools/adpenc filters), loop flags / ENDX / NAX,
    pitch with linear interpolation, ADSR, sweeps, noise, PMON, KON/KOFF;
    IRQA checked on every voice block fetch and PIO/DMA/AutoDMA access,
    latched until ATTR bit 6 clears. AutoDMA takes 1024-byte blocks into
    MEMIN, at most two ahead, consumed at 48 kHz; flow control is IopDmac
    partial acceptance + kick(), so completion interrupts arrive at the
    playback rate. Reverb is the PSX-style work-area algorithm at half rate,
    written from general knowledge (no allowed source spells it out):
    TODO(verify), as are the interpolation, ADSR rate law, ADPCM rounding
    and noise. IOP DMAC: 8/16-bit register writes merge into the 32-bit
    value (libspu2 writes BCR as halfwords). Disgaea's first 40 s produce
    non-silent audio (58 key-ons, peak 4501, RMS ~200-1100 from 15 s).
61. **Windows build** (lane W). mingw-w64 (posix threads) with static libgcc /
    libstdc++ and SDL2 2.32.10's mingw development release (sha256 pinned in
    docker/win.Dockerfile), `make win` -> runs/win/ps2emu.exe + SDL2.dll +
    libwinpthread-1.dll; builds stay Docker-only. `ps2emu play` presents the
    CRTC frame letterboxed 4:3, paces by an audio-queue high-water mark (100
    ms) or a field-period timer - delay only, emulation never depends on host
    time - and records live pads at frames()+1 so --record-input replays
    exactly through `run --input`. Cross-platform determinism verified:
    Disgaea 600 frames gives the same state_hash and frame CRC on Windows and
    Linux. log.h uses gnu_printf under mingw; memory.cpp uses
    _aligned_malloc on Windows. Known limit: .iso/.bin over 2 GB on Windows
    (32-bit long offsets in image_iso/image_bincue).
62. **EE TLB** (lane T2). An overlay on the fixed page map (M0 #7): addresses
    no valid TLB half covers keep the fixed translation, so there is no refill
    exception; TLBWI/TLBWR and the HLE TLB syscalls rewrite only the pages an
    entry's valid halves cover (4 KB-16 MB, even/odd), pointing them at the
    fixed map's kuseg entry for the physical target; the S bit maps the
    scratchpad; removing an entry restores the fixed map; kseg0/kseg1 are
    never translated; the lower index wins on overlap. The table changes only
    on TLB writes, reset and state load (rebuilt from the saved table). V=0,
    D=0, G/ASID and cache mode are counted STUBs. The HLE boot and _InitTLB
    seed ps2sdk tlbfunc.c's InitTLB32MB layout (entries 0-38, 39-47 invalid
    at 0xE0000000 + (i << 13), Wired = 31).
63. **IOP/EE HLE fixes found by the ROM sweep.** (a) loadfile / FILEIO answer
    fno 0xFF with the version string of the rebooted IOPRP image's own module
    (its only NUL-terminated four-digit run, e.g. "2500"); an image whose
    LOADFILE has none (DNAS280) uses its FILEIO's; versions never leak across
    reboots. Kingdom Hearts' libloadfile rejected the fixed "2700". (b)
    cdvdfsv's init reply and sceCdSC(0xFFFFFFF7) answer the IOPRP image's
    CDVDFSV/CDVDMAN iopmod versions; boot default 2.00 (TODO(verify): the
    BIOS value; Star Wars Battlefront's loader needs major >= 2). (c)
    timrman SetTimerHandler / SetOverflowHandler / SetupHardTimer /
    Start/StopHardTimer per ps2sdk timrman.c, the interrupt side as an
    intrman Timer frame (overflow handler, then timeup handler; a non-zero
    timeup return is the next compare). ps2sdk's StartHardTimer rejects a
    NON-zero ctrl_config, read here as "not set up" (TODO(verify)). (d)
    cdvdman sceCdSC: status/control codes per ps2sdk cdvdman.c against an
    always-idle drive; the interrupt / S-command event flags are created on
    first request with the post-init bits 0x29 / 1. (e) cdvdstm through
    cdvdfsv N-command 9 (ps2sdk cdvdstm.c devctl 0x4396, cdvd-ioctl.h
    packet): StInit/Start/Seek/Stop/Pause/Resume/Stat, StRead through the
    paced CdRead path from an always-full ring (TODO(verify) refill timing).
    (f) SetupThread(stack = -1) returns $sp = RAM end - 0x200 (TODO(verify)
    offset), the stack region base staying the heap end: ps2tek's "end of
    RDRAM - stack_size" read as the returned $sp made Tales of Legendia's
    crt wipe its own stack while clearing its heap. (g) Diagnostics: the run
    summary lists the hottest EE/IOP slice-end PCs and EE return addresses
    plus the words around the top EE PCs (not saved, never affects
    emulation); tools/sweep/{sweep.py, triage.py, eedis.sh}; `make sweep`.
64. **IOP library callbacks and the IOP-side SIF clients** (lane H).
    Functions the real libraries call from interrupt context - the
    sceCdCallback function (with the finished command's number),
    sceSifSetDmaIntr / SendCmdIntr completion once the SIF0 batch has moved,
    the RPC client's end function, guest SIF command handlers, the SIF1
    callback - are queued in RState and run oldest first in an
    fkind::Callback frame through trampoline slot kIopCallback (0x11): at the
    end of the SIF interrupt that queued them, or from an event 2048 cycles
    later retried every 2048 cycles until the IOP takes interrupts (the alarm
    rule). The IOP RPC client follows ps2sdk sifrpc.c with a 32-slot packet
    table at 0x10800; user SIF commands go to the guest's sceSifSetCmdBuffer
    table with a copy of the packet (ring at 0x10400), system commands stay
    HLE. iopheap fno 6 answers the largest free block; sceCdReadDvdDualInfo
    answers single-layer. All TODO(verify) as listed in the sources. IOPK v7.
65. **Later M6 game fixes.** (a) DS2 replies Sony's padman checks (ps2sdk
    padman only checks F3): 41h answers the capability mask FF FF 03 with a
    trailing 5Ah regardless of the 4Fh mask so far, 40h (set vref) echoes its
    value and ends in 5Ah; both TODO(verify). Beyond Good & Evil then passes
    its "No DUALSHOCK 2 analog controller" check. (b) SetupThread fills
    ps2sdk crt0's argument buffer {argc, argv[16], payload[256]} with argc 1
    and argv[0] = the boot path (the BIOS passes the disc path): God of War
    reboots the IOP and loads its modules only when argv[0] starts with
    "cdrom". (c) Fresh IOP thread stacks read as zero instead of ps2sdk
    threadman's 0xFF fill (no hardware row pins the fill; the BIOS threadman
    rejects TH_NO_FILLSTACK): Sony's sio2d thread entry reads an
    uninitialized local as a slot index and, with 0xFF, overwrote its own
    device table - Kingdom Hearts II, Shadow of the Colossus, God of War
    I/II, Tales of Legendia, Viewtiful Joe faulted at IOP 0x21220/0x26420.
    GetThreadStackFreeSize counts untouched zero words. TODO(verify) the
    hardware's fresh-stack contents. (d) Disgaea is scripted to its first 3D
    scene (tests/regress/SLUS-20666/input.txt: Up + Cross on the card
    dialog, Start past the intro, Up + Cross for Start on the title, Start
    past the narration, Cross every 40 frames through the castle dialogue;
    checkpoints 1680 title, 2400 narration, 5550 Laharl's castle in 3D). A
    state saved at 5500 and loaded reproduces state_hash and frame CRC at
    5550; the Windows exe matches Linux at frame 600.
66. **M7 scope, baseline and measurement** (decided 2026-09-24; step
    0, tag m7-interfaces). Full speed = >= 59.94 emulated fps of the native
    Windows runs\win\ps2emu.exe over Disgaea's scripted 3D scene (frames
    5400-6000, `ps2emu bench`, tools/bench/disgaea3d.sh); the Linux container
    stays the correctness gate. CPU work is staged (cached interpreter +
    fastmem first, an x86-64 JIT only if that misses the bar, behind a flag
    and bit-identical); the only thread allowed is a GS render thread. Every
    speed change must be bit-identical: tests/determinism/ledger.txt holds
    the M6 state hashes of 8 runs (`make ledger`), plus regress and check.
    `ps2emu bench` reads host time in the frontend only. Baseline (M6 code,
    -O2): Disgaea 3D scene 4.85 fps Linux container / 4.49 fps Windows exe
    (7.5 %), boot-to-intro 12.0 fps. gprof of the 3D scene: GS raster ~65 %
    (GsMemory::locate 21 %, Pipe::pixel 14 %, Rasterizer::draw 7.5 %,
    Pipe::texel 7 %, read_tex 4 %), EE interpreter ~30 % (step 15.6 %, the
    EE executes one instruction per cycle and spins in a vsync poll: 91 M
    INTC_STAT reads in 200 frames), VU1 0 pairs, IOP negligible - so wave 1
    is lane R (GS raster) and lane E (EE/IOP interpreter incl. an exact
    idle-loop fast-forward); the VU lane is deferred. Step 0 itself: the
    hot-PC histograms only run when `run --summary` asks
    (MachineConfig::pc_histograms), and the release / win presets move to
    -O3 + LTO (CMAKE_INTERPROCEDURAL_OPTIMIZATION): 3D scene 12.4-13.0 fps
    Linux, 9.61 fps Windows exe (2.1x), ledger 8/8 identical. The gprof
    `profile` preset (-O2 -g -pg) is the profiling tool; perf is not used
    (Docker Desktop's VM). The cross-format page tracking stays (it is saved
    state; lane R may make it cheaper).
67. **M7 speed work, all bit-identical** (lanes R, E, T, J, F, G; every
    change passed make check, regress 7/7 and the determinism ledger 8/8,
    with the relevant --jit / --gs-threads variants). (a) GS raster (lane
    R): GsMemory::Swz per-buffer addressing tables, span triangles with
    exact quotient/remainder stepping, a templated texture stage with SWAR
    bilinear, CLUT decoded per generation, frame/Z reads skipped when
    unused, flat-sprite fill, whole-pixel IMAGE transfers;
    gs_raster_diff_test keeps the M6 rasterizer frozen as the reference.
    (b) EE (lane E): an exact idle-loop / countdown fast-forward (ee_spin:
    side-effect-free polling loops, INTC I_STAT and later BC0F/BC0T,
    advanced whole iterations to the slice target or Count==Compare with the
    pc ring rebuilt) and a decoded-block cache verified on entry and
    re-verified after stores and slow-path loads (no write tracking). (c)
    Threaded GS (lane T, then lane G; decided: a GS front thread plus
    N raster workers): registers stay on the emulation thread; memory work
    (draws, transfers, copies, CLUT loads, captures) goes in order through
    lock-free SPSC rings to a front thread and N workers taking 8-row lanes
    dynamically; per-8 KB-page last-writer/reader dependencies with partial
    waits (full barriers only at sync points and for self-overlapping
    prims); stats and cross-format logs merge in drawing order; empty prims
    are culled on the emulation thread (RasterStats::prims counted at the
    kick); syncs at serialize, reset and run() return; captures are async,
    delivered in order. TSan clean. (d) x86-64 EE JIT (lane J, decided; clean-room): the block cache's blocks compiled to native code,
    words checked on entry, every step() effect exact, entered only when the
    block ends before the slice target and Count==Compare; inline ALU,
    branches and page-table loads/stores, helper calls for everything else;
    chained blocks; W^X code memory never saved; COP2 runs with one VU0 sync
    per run; verified per cycle against plain stepping (unit and ELF tests)
    and by a Disgaea dual-machine lockstep test. (e) ps2float (lane F):
    inline 64-bit add/sub/mul fast paths (128-bit core for exponent gaps >
    39), 64-bit div, FMAC flags gathered per lane; ps2float_diff_test keeps
    the M6 code frozen (3.6 G random and edge comparisons plus an
    exhaustive exponent grid, no mismatch). (f) `play` defaults to --jit
    and half the logical CPUs (at most 6) as GS threads; `run` / `bench`
    default to the plain paths. Results, Disgaea's 3D scene (frames
    5400-6000) on the Windows exe (Ryzen 5 7600X, 6 cores / 12 threads,
    20-26 % background load): M6 4.49 fps -> -O3+LTO 9.61 -> R+E 13.2 ->
    threaded GS 43 -> JIT 45-50 -> F+G 67.4-67.8 fps at --jit --gs-threads
    6 (112 % of real time), state_hash identical to the Linux build; boot
    to the intro 149 fps, Kingdom Hearts II 107 fps. God of War II runs 5.6
    fps: it is VU1-microcode heavy and the VU interpreter was deferred at
    M7 (Disgaea runs no VU1), so a VU1 decode cache / JIT is the next speed
    target.

## 2026-09-25 — M8 (Compatibility I), Phase 2 prompt v2

68. **Phase 2 adopted** (the Phase 2 spec v2, 2026-09-25; it
    supersedes the original spec §5, the §6.4 line budget and "Done means").
    (a) The nine M0-M7 departures from the original spec are rules. (b)
    The bit-identical rule is permanent: a guest-visible change that moves a
    ledger hash needs an entry here naming the hardware reason, and every
    regress PNG downstream is looked at again before the new hashes are
    recorded. (c) No per-game behaviour in `src/` (no game-id, boot-path or
    ELF-hash conditionals; region from the serial prefix is fine); a global
    default tuned for one game stays TODO(verify) with the game named. (d)
    Sources added: psdevwiki as hand-saved captures under
    docs/refs/psdevwiki/ (gitignored like roms/; the site refuses automated
    fetches); nocash psx-spx (DS2 config commands, PS1-lineage IOP/SPU);
    ECMA-119 and ECMA-167; ps2dev-hosted homebrew beyond ps2sdk (gsKit,
    ps2gl, samples) as evidence for GS memory layout and upload
    conventions, cloned into runs/refs/ and grepped for emulator names
    before any file is opened; hardware captures or `.expected` rows
    supplied by hand; and the IRX modules games ship, as the reference for
    the behaviour of Sony's own drivers. Still never any emulator code, docs, or a page
    that reproduces them: the psdevwiki Memory Card page's "PCSX2
    definition" column is not used, and our command names are our own. (e)
    Dependencies: SDL_GameControllerDB at M11, libchdr (already vendored);
    Vulkan only if M12 opens. (f) `ps2float` may be parameterised per unit
    (EE FPU, VU FMACs, EFU), each fitted to its own ps2autotests rows. (g)
    Tiers T1/T2/T3 and COMPAT.md (tools/sweep/compat.py, regenerated by
    `make sweep`, priority column hand-edited; a tier is claimed only by a
    regress checkpoint tagged `"tier"` whose PNG was looked at); blocker
    entries list their ROMs by serial so COMPAT can link them. (h) `make
    run ID=<serial>` (tools/sweep/run_id.py) replaces run1/run2 as the
    per-game loop and defaults to --jit --gs-threads 6; run1/run2 stay. (i)
    Hardware-only questions go to docs/CAPTURE-REQUESTS.md as one sentence
    each. (j) Commit messages: `<area>: <what> — <id>: T<n>@<frame> →
    T<n>@<frame>` plus `ledger: unchanged` or `ledger: DECISIONS #k`.
69. **GS memory layout settled as data; three more sources** (M8 lane S;
    decided 2026-09-25 on the sources). (a) Sources added for GS
    memory layout and upload conventions, under the same grep-first rule as
    gsKit (none is an emulator): librw (aap's RenderWare reimplementation,
    `ps2raster.cpp` block maps and swizzle for PS2 game textures), OpenKh
    (Kingdom Hearts tooling, `Ps2.Reform32/8/4.cs`, `Imgd.cs`,
    `Ps2.Repl.cs`: KH2 IMGD textures uploaded as CT32 and sampled as
    T8/T4), and frno7's PS2 Linux kernel (`drivers/ps2/gs.c`,
    `gs_tile.c`). (b) The page / block / pixel arrangement and the CSM1 CLUT
    order are constexpr tables in `gs/gs_swizzle_tables.h`, one citation per
    table; `locate()` reads them and the Swz lookup tables are still built
    from `locate()`. The evidence confirmed every #47 formula (0 mismatches
    over 805,056 checks against OpenKh and librw; runs/laneS/verify_layout.py),
    so no layout value changed. Still TODO(verify), each with a capture
    request in docs/CAPTURE-REQUESTS.md: the Z32/Z16/Z16S and CT16S pixel
    order (single source, no game data), the bit positions of
    CT24/T8H/T4HL/T4HH, odd TBW for T8/T4, a non-aligned bp that carries
    into a block bit, CSM2 with CPSM != CT16, and copy_local across formats.
    (c) `gs_mem_xformat_test` writes every format and reads every other one
    against an independent reference built only from the tables (no
    locate()/swz()), plus the source relations restated without the tables,
    mismatched copy_local and CSM1 loads from T8/CT32 uploads. (d) The
    cross-format tracker has one bit per ordered (from, to) class pair (64);
    it is saved folded to the v2 32-bit mask, so GSMM stays v2 and a loaded
    state never re-logs a pair the old mask marked. ledger: unchanged.
70. **Mechanical hang triage; the IOP RPC server wakeup** (M8 lane D,
    the Phase 2 spec §1). (a) `--summary` (run and elf) ends with a
    triage dump: EE and IOP thread tables with each wait object and its
    count or state; every EE/IOP INTC line with stat, mask, raise and ack
    counts and cycles, the handler flag and PENDING-MASKED; EE DMAC channels
    (STR/CIS/CIM, QWC/MADR/TADR); IOP DMAC DICR/DICR2 per channel; the #64
    callback queue; the last 8 RPC calls per direction; and a verdict line
    (`lost wakeup: nobody signals <objects>` when both CPUs were parked for
    more than 90 % of the last 60 frames, `ee polling, iop idle: ee spins in
    <range>` for a poll loop). The recorders (common/triage, Machine's
    TriageDiag) are diagnostic only: never serialized, hashed or read by
    emulation. tools/sweep/triage.py prints the verdict per ROM. (b) A SIF
    RPC CALL to a queue whose server thread is not parked in the HLE
    sceSifRpcLoop now does what ps2sdk sifcmd `sif_cmd_handler_call` does
    (sifrpc.c: `if (thread_id >= 0 && !active) iWakeupThread(thread_id)`):
    a thread in SleepThread is released, any other live thread gets its
    wakeup count raised. Found by the dump on Final Fantasy X, whose
    IopSound server runs its own GetNextRequest/SleepThread loop: FFX went
    from 159 sectors / 19 RPCs at frame 1200 to 1161 sectors / 791 RPCs, and
    now stops polling VIF1 CHCR.STR with a stalled chain (qwc 0x11). ledger:
    unchanged (8/8, plain and --jit --gs-threads 6).
71. **INTC recognition window instead of the "masked-line ack" rule; GS
    undefined registers; ECMA-119 names; full loadfile/modload; the IOP
    event log leaves the save state** (M8 lanes V and G; decided
    2026-09-25). (a) VBON (lane V, evidence in runs/laneV/evidence.md): GTA
    III, Vice City, San Andreas, Bully and Fantavision poll I_STAT.VBON with
    interrupts on while an ENABLED AddIntcHandler2(VBON) chain is installed
    (RenderWare's flip handler, which never touches I_STAT); the Phase 2
    premise that the line is masked does not hold, so the rule as written
    would change nothing. The HLE took INT0 at the raise instruction and
    acknowledged the line before any poll could read it. Now the kernel
    takes an INTC line HleKernel::kIntcLatencyCycles (32 EE cycles,
    TODO(verify), capture request) after it first sees it, except from the
    idle context; a line whose window has ended is committed (its chain runs
    once even if the guest cleared the bit meanwhile, and if interrupts are
    off it runs when they return, retried every 128 cycles). The deferral is
    cycle-exact on the interpreter, block cache and JIT; DMAC INT1 is
    unchanged; HLEK save state v6. Guest test tests/mips/ee/vbon_poll.c.
    Result at 1800 frames: GTA III, Vice City, San Andreas and Bully draw
    (first picture at frames 13 / 17 / 125 / 11; Bully reaches its title),
    and Fantavision's intro movie plays (regress SCUS-97105 @600
    re-recorded after looking at the PNG). (b) Lane G: A+D writes to GS
    addresses with no register (>= 0x64 and holes; 0x7F is the SDK's
    padding) are hardware no-ops, logged once per address and counted under
    the informational `gs.undef`, never as unimplemented; Max Payne 2 and
    Tales of the Abyss only write 0x7F, and their black frames are a GIF
    FIFO wait (GIF_STAT.FQC stays 0 while a masked PATH3 DMA should fill the
    FIFO). ISO9660 lookup follows ECMA-119 (cdrom:/cdromN: prefixes in every
    caller, separators, `.`/`..`, `;n`, the trailing `.` of extensionless
    names, level-2 names, multi-extent and associated files, the path table
    cross-checked against the directory walk); NFS Most Wanted's
    `cdrom:\NFS\IOPRP280.IMG` reboot now resolves, so its disc modules load
    and the SND server (0x00534E44) registers. Midnight Club 3's
    `ROCKSTAR.PSS` is really absent from its ISO9660 volume (not-found is
    correct). loadfile gains fno 1 ELF_LOAD, 5 MG_ELF_LOAD (as ELF_LOAD for a
    plain ELF, TODO(verify)), 7 MOD_STOP, 8 MOD_UNLOAD; modload gains
    StopModule, SelfStopModule, UnloadModule, SelfUnloadModule,
    LoadModuleWithOption, LoadModuleAddress and LoadModuleBufferAddress per
    ps2sdk (stop entry with negated argc, resident/no-resident results);
    every load/start/stop is logged with its return value and the module's
    own result. (c) The IOP event log is diagnostic text for --summary; it
    is no longer serialized or hashed (IOPK v8). ledger: all 8 rows
    re-recorded. By state format (HLEK v6, IOPK v8) only: Disgaea x4 and
    KH2 (last-frame CRCs unchanged, regress checkpoints unchanged). By
    behaviour: Fantavision @600/@1200 (the movie plays; PNGs looked at) and
    God of War II @1800 (the same title menu, animation phase shifted by the
    interrupt timing; PNG looked at). --jit --gs-threads 6 reproduces every
    new row.
72. **#71 follow-up: SetVSyncFlag writes happen when the INT0 window
    opens** (M8 lane V). The kernel's SetVSyncFlag bookkeeping (flag = 1,
    GS CSR into the csr slot) for a VBON that enters a recognition window is
    now done when the window opens (or when VBON is raised inside an open
    window), not at the deferred dispatch; the handler chains still run at
    the window's end. libgraph's newer sceGsSyncV (Ratchet & Clank
    0x118c60, Going Commando 0x11b190) points SetVSyncFlag at its own stack
    frame, polls I_STAT.VBON or the flag, and returns the stored CSR: with
    the writes deferred it returned before they happened, read a stale CSR
    and the late write hit reused stack, so both games went black under
    #71 (found by the post-wave-1 sweep). Both are back to their pre-#71
    frames (crc f1b5e6ba / 999e3a99 at 1800); GTA III/VC/SA, Bully,
    Fantavision and Deadlocked are unchanged. ledger: unchanged.
73. **Memory card** (M8 lane M, the Phase 2 spec §2.6). `iop/memcard`
    puts a file-backed card on SIO2 ports 2/3 (replaces memcard_port). (a)
    The image is the standard raw card: 16,384 pages x (512 + 16) bytes =
    8,650,752 bytes, page p at p x 528, no private header. `ps2emu mc create`
    writes the layout ps2sdk mcman_format2 leaves (superblock fields at the
    psdevwiki capture's offsets, indirect FAT at cluster 8, FAT 9-40,
    alloc_start 41, alloc_end 8135, backup blocks 1023/1022, root "."/"..")
    with a fixed timestamp (2000-01-01), so two created cards are
    byte-identical. ECC is the psdevwiki scheme (3 bytes per 128-byte chunk),
    computed from its bit-group rules and checked against mcman's lookup
    table; single-bit correction matches mcman. `mc ls|check|get` read cards.
    (b) The protocol was determined from how the console's mcman drives the
    card, plus ps2sdk mcman and
    secrman: `81 cmd params`, then 2Bh, the reply data, and the terminator
    as the last byte (default 55h, which older mcman sets and checks; later
    mcman sets 5Ah through SET_TERMINATOR). GET_SPECS: 512-byte pages,
    16-page blocks, 16,384 pages, flags 2Bh. Programming ANDs into the page
    (flash), erase sets a block to FFh; PS1/PocketStation commands are not
    answered; command names are our own (not the psdevwiki page's
    emulator column). (c) HLE SecrAuthCard returns 1 and SecrResetAuthCard
    is a no-op; mcman calls them only after `81 F3` was answered, i.e. with a
    card present. The F0h MagicGate exchange is framed but carries no key
    material. (d) Determinism: a card is an input like the disc. Its
    presence enters the config hash only when inserted; an empty slot
    keeps the 20-byte "MCRD" v1 section (card-less hashes unchanged); a card
    writes MCRD v2 with the protocol state and the whole image, and loading
    a state rewrites the attached file. Writes go straight through to the
    frontend's CardFile (the core does no file I/O). `--mc1/--mc2` on run,
    bench and play (a missing file is created formatted); regress takes
    `"mc1"/"mc2": "fresh"|<path>` in checkpoints.json, cards in memory only.
    (e) Verified: Disgaea no longer shows its no-card dialog, saves through
    its triangle menu (frame ~12600; mc check: 850 programmed pages, 0 ECC
    errors) and reloads that save through Continue in a second process;
    Kingdom Hearts II detects the card and reads its Load screen ("There is
    no data"). Battlefront II's MCMAN.IRX -65540 no longer reproduces; it now
    stops at "reboot not supported (LoadExecPS2)". 5 new TODO(verify) with
    capture requests. ledger: unchanged (no card).
74. **DMA/GIF/VIF transfer-progress model and MFIFO** (M8 lane T,
    the Phase 2 spec §4 M8). (a) EE DMAC: one quadword per bus cycle
    (2 EE cycles; ps2tek "one quadword at bus speed"), at most 64 qw / 64
    tags per step (a model choice, TODO(verify)), MADR/QWC/TADR advancing
    and STR held until done. Channels with no device (SIF2, a guest-started
    SIF1, VIF1 DIR=0 in normal mode) run at bus pace with their data
    discarded (counted STUB) instead of completing at once. (b) MFIFO per
    ps2tek: fromSPR writes wrap in the ring D_RBOR | (addr & D_RBSR); the
    drain channel (VIF1 or GIF, chain mode) reads tags and in-ring data from
    the ring and never passes fromSPR's MADR; an empty ring sets D_STAT.MEIS
    and stalls the drain with STR set until fromSPR writes more. MEIS does
    not drive INT1 (the HLE dispatcher handles channel lines only,
    TODO(verify)). (c) GIF: a 16-qw PATH3 FIFO in front of ch2 and the
    0x10006000 FIFO register; it fills while PATH3 cannot take data (masked
    by MSKPATH3, another path owns the GIF, PSE, held at a packet boundary),
    GIF_STAT.FQC reports its occupancy and P3Q its state, and it drains at
    the path-3 release before the DMAC is kicked (ch2 stalls with STR set
    only on overflow past 16). The GS side is modelled as never slower than
    the DMA (TODO(verify)). FLUSHA ignores a masked PATH3 between packets
    (ps2tek "no pending transfer request for PATH3"). (d) VIF0/VIF1: a wait
    (a VIFcode held for the VU or the GIF, DIRECT data the GIF refuses)
    fills the 8/16-qw FIFO and STAT.FQC counts it, except in an
    FBRST-cleared stall (ps2autotests intstall). (e) IOP DMAC: slice mode
    steps by block with MADR advancing and BCR.count decrementing (psx-spx)
    and per-slice DICR interrupts; chain mode (mode 3) walks TADR tags
    (IRQ, END); a START while disabled begins when DPCR/DPCR2/DMACEN enable
    it (it never completed before); no-port channels are paced; each step is
    timed from its own due time. Device ports still get one data call per
    transfer or tag. (f) Save state: DMAC v6, GIF v3, IDMA v3 (older states,
    including runs/bench/disgaea5400.state, must be re-recorded). (g)
    Result at 1800 frames: Persona 3 FES, Persona 4 and Tales of the Abyss go
    from black to their memory-card dialogs (their GIF_STAT.FQC / FLUSHA
    waits are gone), Max Payne 2 reaches its legal screen, Midnight Club 3
    passes its MFIFO wait and draws its logos. FFX is unchanged: its VIF1
    stall comes from a PATH3 packet parsed out of step after a GS
    local->host download (TRXDIR 1) that is still a stub. Disgaea's memory
    card save and reload still work. ledger: all 8 rows re-recorded; last
    frame CRCs unchanged except God of War II @1800 (the same title menu,
    animation phase; PNG looked at); regress 7/7; --jit --gs-threads 6
    reproduces every row. The interpreter is about 4 % slower on Disgaea's
    5550-frame row.
75. **Regress: --jit/--gs-threads, reboot-with-card; Disgaea T2/T3** (M8
    lane D3). `ps2emu regress` gains --jit, --gs-threads N, --wav F,
    --dump-frames DIR [--dump-every N] and --card-out F (the last two per
    --only game), and a checkpoints.json key `"reboot": [frame, ...]`: at
    that vblank the Machine is destroyed and a new one boots the disc from
    SYSTEM.CNF with the old machine's card images and nothing else, frame
    numbers staying global (the input script, checkpoints and dumps
    continue). That is the save/load persistence proof - equivalent to a
    second `run --mc1` process on the card file the first wrote - with no
    committed card image. `make regress` runs --jit --gs-threads 6 (Phase 2
    §1). tests/regress/SLUS-20666-T3 (fresh card): T2 at 10400/10480
    (Laharl walks up his coffin room on a scripted Up), 21 T3 checkpoints
    every 1800 frames from 12280 to 48280 (castle hub, shop, hospital,
    Brenda, Battle Basics 1 and 2 with real combat), a save through the
    triangle menu at 39280 ("Episode 1, 00:10:03, LV 2"), reboot at 48800,
    Continue lists and loads the save (50620-51000) and Laharl walks under
    control to 52100. 32/32 on the interpreter and with --jit --gs-threads 6,
    session audio bit-identical across runs; every PNG looked at (44680 is a
    fade between scenes). The anchor tests/regress/SLUS-20666 (no card) is
    unchanged. ledger: unchanged.
76. **VU conditional branches read the pre-write VI value after an integer
    op** (M8 lane K). An IBEQ/IBNE/IBLTZ/IBGTZ/IBLEZ/IBGEZ issued in the pair
    right after an IADD/ISUB/IADDI/IADDIU/ISUBIU/IAND/IOR that wrote one of
    its operands reads that register's value from before the write
    (Vu::branch_vi); JR/JALR keep the new value (ps2autotests
    branch.expected: IADDI vi1 then JALR vi1 jumps to the new value).
    Evidence: game VU1 code relies on it (unrolled loops that decrement a
    counter and branch on it in the next pair store exactly N results only
    with the old value); with the new value Kingdom Hearts II's room drawing left the last vertex
    of every batch untransformed (the huge triangles from ~2920) and the
    skinning program spun 65,536 times on a count-1 bone, overran its output
    buffer, kicked a garbage IMAGE tag on PATH1 and stalled VIF1 (the ~3580
    hang). TODO(verify): other VI writers (ILW/ILWR, LQI/SQI/LQD/SQD
    increments, MTIR, FS*/FM*/FC*, BAL/JALR links) and a stall between the
    two pairs (modelled: the branch then sees the new value); capture
    request in docs/CAPTURE-REQUESTS.md. VU0S/VU1S save-state sections v2.
    KH2 now renders Roxas's room and the waking cutscene (regress SLUS-21005
    checkpoints 3000-4240, PNGs looked at) and stops at ~4685 on the GS
    local->host download stub. Battlefront's T2 pair (SLUS-20898
    6940/7050) re-recorded: same scene and camera turn, distant foliage
    differs (runs/laneK/bfdiff.png looked at). ledger: all 8 rows
    re-recorded for the section change only; every last-frame CRC is
    unchanged; --jit --gs-threads 6 reproduces them.
77. **DMAC: a CHCR write while suspended changes STR only; We Love
    Katamari T1/T2** (M8 lane I). A CHCR write to a running channel while
    D_ENABLER.CPND is set changes only STR; MOD/ASP/TTE/TIE/DIR/TAG keep
    the live state (TODO(verify), also for the unsuspended case; capture
    request). Evidence: how We Love Katamari drives the DMAC (Sony's IPU
    library suspends toIPU and restarts it from the CHCR value it saved);
    its bitstream is a REF + NEXT ring, so replacing the whole word restarted
    it in normal mode, the transfer ended at the buffer's end and the intro
    movie starved at ~810. The IPU's bit
    accounting was right (no ECD in the whole movie). tests/regress/SLUS-21230:
    the movie past the old freeze, T1 title at 1770, the Prince walking on
    the map, T2 the katamari rolling forward on both sticks
    (8280/8400/8480); every PNG looked at. Fantavision also stops and
    restarts toIPU: its regress @600 is re-recorded (db2f49c3, the same movie
    pictures at a different phase, compared by eye). ledger: Fantavision
    @600 and @1200 re-recorded; other rows unchanged; --jit --gs-threads 6
    reproduces them.
78. **SetVSyncFlag is one-shot** (M8 lane R). The kernel's VBON
    bookkeeping writes *flag = 1 and *csr = GS CSR once per SetVSyncFlag
    call and then drops the pointers (TODO(verify): no ps2tek/ps2sdk text,
    inferred from the shipped callers; capture request). libgraph's newer
    sceGsSyncV (Ratchet & Clank 0x118c60, Going Commando 0x11b190)
    registers two slots of its own stack frame on every call and never
    unregisters, so a persistent registration wrote into reused stack on
    every later VBLANK: Going Commando's saved s6 (slot 0x1fffd80, frame of
    0x12eb30) became 1 and the stream reader died at 00351438; Deadlocked's
    store fault and Viewtiful Joe's fetch fault disappear with it. New
    regress dirs (no card, PNGs looked at): SCUS-97268 T1@2700 (couch/TV
    title, Press START), SCUS-97465 T1@1800 (Deadlocked title), SLUS-20951
    T1@3900 (NEW GAME / LOAD GAME / OPTIONS). Ratchet & Clank still stops
    (a toSPR restart right after a short transfer: STR clears too late) and
    GTA III needs toSPR TTE to store the whole tag qword (fromSPR reuses the
    patched tag as a destination-chain tag); both are DMAC changes handed
    to the lane owning ee_dmac. ledger: unchanged.
79. **IOP LWL/LWR merge through a pending load** (M8 lane C). An LWL or LWR
    in the load-delay slot of a load to the same register merges into that
    pending value, not the stale register (nocash psx-spx, "Unaligned
    Load/Store": no delay is required between lwl and lwr although both
    access the same register). TODO(verify): forwarding also after a plain
    LB/LH/LW (capture request). Sony's mc2 card drivers (mc2_s1 3.64, mc2_d
    3.32/3.48) copy the card's GET_SPECS bytes with that pair; with the stale
    base the EE libmc2 got page size 0x5e00, and mc2_s1 then queued 190 SIO2
    commands, overran its descriptor and 256-byte command buffers and
    overwrote Sound_De (Persona 4's IOP reserved instruction at frame 278,
    Persona 3 FES at 506 - the ~13,948 SIO2 FIFO_IN overflows); Viewtiful
    Joe showed "Memory card error" and God of War I/II silently read no
    pages. The SIO2 and card model were right (reply bytes verified in the
    ch12 buffer). Now Persona 4 and 3 FES boot with a card without the
    no-card dialog, Viewtiful Joe passes its card check, and God of War I/II
    read the card: regress SCUS-97399 600/5370/5490 and SCUS-97481 600
    re-recorded (same screens and T2 walk, background animation phase;
    PNGs compared). ledger: the four Disgaea rows re-recorded (IOP state
    only - its modules contain 55 back-to-back lwl/lwr sites; frame CRCs
    unchanged); --jit --gs-threads 6 identical.
80. **EE DMAC start and completion timing; GS local->host download; VIF
    CL=0; ZTE=0** (M8 lanes X and X2). (a) A channel's first step (up to 64
    qw / 64 tags) runs at the CHCR.STR write instead of at the end of the
    EE's scheduler slice (TODO(verify): start latency 0): Final Fantasy X
    builds a GIF packet on its stack, starts ch2, then reuses the stack; the
    old slice-late first read saw the overwritten packet (NLOOP 1234) and
    PATH3 lost sync for good. (b) A CHCR write to a channel whose data has
    all moved and whose completion step alone is pending first completes
    that transfer (STR clear, CIS), then is handled as for an idle channel -
    the deferred completion is model latency; on hardware a short transfer
    is over before the EE's next DMAC store (TODO(verify), capture request):
    Beyond Good & Evil kicks VIF0 twice 10 cycles apart (an UNPACK chain,
    then the VU0 microcode), and with (a) alone the MPG was dropped and VU0
    ran empty micro memory (the "hang"). (c) While D_ENABLER.CPND is set no
    channel steps (nothing moves or completes); clearing it kicks held
    channels (Sony's IPU library restarts toIPU under CPND; SIF0 not held,
    TODO(verify)). (d) toSPR TTE stores the whole tag quadword (Grand Theft
    Auto III 0x17b250/0x17b300 patches the copied tag in the scratchpad into
    a fromSPR destination-chain CNT tag; supersedes #46 for the scratchpad
    only). (e) GS local->host: TRXDIR 1 starts a download of the source
    rectangle, read through Gif::read_fifo while BUSDIR.DIR is set
    (GIF_STAT.DIR), VIF1 is the data source for DMA ch1 with DIR=0, VIF1
    STAT.FDR is writable, a partial last quadword is zero-padded; with GS
    threads the read syncs first; order per ps2sdk screenshot.c. (f) VIF
    UNPACK with CYCLE.CL = 0 is a plain write (every vector reads input, WL
    blocks, no skip; ps2autotests stcycl rows): Midnight Club 3's VIF0.
    (g) GS TEST.ZTE = 0 disables the depth unit including the Z write:
    Fantavision's movie scaler leaves ZBUF inside its frame buffer, which
    caused the 32-line bands (B1). Results: FFX plays its intro credits, FFX-2
    reaches its intro and an English title menu (the katakana was a
    misrender), Midnight Club 3 reaches PRESS START, Fantavision's movie is
    whole, Beyond Good & Evil and Katamari unchanged. Regress re-recorded
    after looking at every PNG: SCUS-97105 @600 (bands gone), SCUS-97399
    5370/5490 (same deck/rail walk), SCUS-97481 @600 (same menu, background
    phase), SLUS-20898 T2 pair (same camera turn), SLUS-20672 (START at 950,
    intro @900, title @1200), SLUS-20763 both, SLUS-21621 @1320 (same
    title), SLUS-20951 @3900 (same title, animation phase). ledger: all 8
    rows re-recorded; last frames unchanged except Fantavision @600/@1200
    (bands gone) and God of War II @1800 (title background phase);
    --jit --gs-threads 6 reproduces every row.
81. **VIF1 FIFO PIO read of a GS download** (M8 lane L1). With VIF1
    STAT.FDR set and nothing queued inbound, STAT.FQC reads the quadwords a
    TRXDIR 1 download has left (up to the 16-quadword VIF1 FIFO; 0 while
    BUSDIR.DIR is clear), and a 128-bit load from the VIF1 FIFO (0x10005000)
    returns the next one (zero when none is left). TODO(verify): FQC during a
    DMA-driven download (capture request). Sony's store-image routine
    (Kingdom Hearts II, EE 0x2f9924) moves the whole quadwords with channel 1
    DIR=0, then polls FQC and reads the rest by PIO; with FQC stuck at 0 it
    timed out, reset the GS, GIF and VIF1 with its MSKPATH3 still set, so
    PATH3 stayed masked and the next GIF ch2 kick never finished (the
    "SQUARE_E wait" at ~4760 was a symptom; the IOP was just idle). Whether
    VIF1 FBRST.RST or GIF CTRL.RST clears MSKPATH3 stays open. Result:
    tests/regress/SLUS-21005 plays the waking cutscene, the Twilight Town
    title card and the Usual Spot scene, then (Skip Scene, three tutorial
    messages closed, left stick up) Roxas runs to the Armor Shop: T2 at
    8700/8800, every PNG looked at. ledger: unchanged.
82. **COP2 interlock while VU0 runs; timed PATH1 transfer; handlers run
    with EXL and their own gp** (M8 lane L4). (a) The interlock is now per
    instruction (ee_cop2.cpp wait_kind): V* macro operations, VCALLMS/
    VCALLMSR, QMFC2.I and CFC2.I wait for VU0's program to end; QMTC2.I and
    CTC2.I wait until VU0 executes a pair with the M bit or the program ends
    (ps2tek "VU Instruction Format"; Vu::run_to_mbit); plain QMFC2/QMTC2/
    CFC2/CTC2, BC2 and LQC2/SQC2 do not wait. LQC2 used to wait: Ratchet &
    Clank starts a VU0 program that spins until vi1 == 0 while reading
    vf1..vf8, and the EE fills those with LQC2 before clearing vi1 with a
    plain CTC2, so it deadlocked. TODO(verify) for LQC2/SQC2 (no ps2tek or
    ps2sdk text) and for an M bit executed before the transfer issued. (b)
    XGKICK's PATH1 transfer is timed: the first quadword moves the cycle after
    the XGKICK pair, then one every kPath1CyclesPerQw = 2 EE cycles
    (TODO(verify): one 128-bit transfer per bus cycle), each read from VU1
    memory when it moves (PATH1 has no buffer). Ratchet & Clank's VU1 writes
    the list's EOP tag in the delay slot of XGKICK + E. A refused push resumes
    from the retry time; a transfer that outlives its program finishes in
    run_to and fires the end hook again so a VIF1 MSCALF/FLUSH waiting on
    PATH1 re-checks. (c) INTC/DMAC handler chains and kernel-handler
    overrides are entered with Status.EXL = 1 (alarm callbacks are not): only
    the kernel's closing ERET clears EXL, so a handler's early `ei` (ps2sdk
    ExitHandler) cannot let a second interrupt nest before the frame pops
    (ps2tek "Status", "Thread Scheduler"; ps2sdk dispatch.s). Grand Theft
    Auto III's VIF1 DMAC handler (0x141158) kicks VIF1 and then does
    `sync; ei`, and nested a frame per completion until the frame stack
    overflowed. (d) A handler is entered with the gp its registering call
    had (AddIntcHandler/AddDmacHandler record it; HLEK v7). Ratchet & Clank's
    VU0 streaming loop (0x1ee650) uses $gp as scratch with interrupts on,
    and its DMAC handler (0x233e00) addresses its flags gp-relative.
    TODO(verify), capture request. Results: SCUS-97199 T0 -> T1@2500 (title,
    then the attract demo @3600); SLUS-20062 T0 -> T2@4260 (the opening
    cutscene, then the player character walks forward on the Callahan Bridge on the left
    stick). Regress 23/27 unchanged; the four that moved are the VU1 games,
    re-recorded after looking at every PNG against the main binary's:
    SCUS-97105 2900/3200/3500 (same title, menus; firework particle phase,
    3200 is 84 pixels off by <= 2), SCUS-97399 600 (3740 pixels off by <= 2)
    and 5370/5490 (same deck, soldiers placed differently, the stick still
    runs Kratos to the rail), SCUS-97481 600 (212 pixels off by 1),
    SLUS-20898 6940/7050 (same Naboo battle, the droid starts facing the
    hills; the right stick still turns the camera and minimap). ledger: all 8
    rows re-recorded (HLEK v7 and VU0S/VU1S v3 change the state stream); last
    frames unchanged except God of War II @1800 (6b363cbf -> 12adf617, same
    title, background phase); --jit --gs-threads 6 reproduces every row.
83. **Ledger rows for every M8 T2 game** (M8 close; Phase 2 §4 exit "the
    ledger extended with every new T2 game"). Nine rows, each the second T2
    checkpoint of its regress dir with that dir's input script and, where
    the dir boots with "mc1": "fresh", the ledger's fifth column mc1=fresh:
    Kingdom Hearts II @8800, We Love Katamari @8480, Persona 4 @7700,
    Persona 3 FES @9960, Final Fantasy X @14900, God of War @5490,
    Star Wars Battlefront @7050, Disgaea T3 (SLUS-20666-T3) @10480 and
    Grand Theft Auto III @4260. Recorded on the interpreter from 1029851;
    --jit --gs-threads 6 reproduces all 17 rows, and each new row's last
    frame CRC equals its regress checkpoint CRC. The ledger now covers the
    VU1, IPU, memory-card and DMAC-timing paths the T2 games exercise, so
    the M9 speed work is held to them.
84. **The §2.7 speed gate moves to the Ryzen 9 9950X3D; `bench` measures
    it scene by scene** (M9 wave 0; decided 2026-09-29). Development
    moved from the Ryzen 5 7600X to a Ryzen 9 9950X3D, which became
    the gate machine; this supersedes the "7600X" of Phase 2 §1 and
    §2.7. Everything else about the gate stays: the Windows exe
    (`make win`), `--jit --gs-threads 6`, average >= 59.94 fps and 1%-low
    >= 55 over the scene; the `--gs-threads 2` number is printed and not
    gated. `bench` now runs the timed frames one at a time (as `play`
    does; state hashes are unchanged, the GoW II and KH2 scenes end on
    their ledger rows) and prints `low1`, the fps of the mean of the
    slowest 1% of frame times, plus the GS thread's jobs / serial prims /
    barriers. `make bench` runs tools/bench/scenes.sh: Disgaea 3D (frames
    5400-6000), God of War II (1200-1800, ending on the ledger's
    frame-1800 row) and Kingdom Hearts II (8200-8800, its input script and
    a fresh card, ending on the T2 checkpoint and its ledger row). Baseline
    on the 9950X3D (Windows exe, gs6 avg / 1%-low; gs2): Disgaea 68.0 /
    37.5 (37.9 / 26.9), GoW II 6.0 / 4.4 (4.2 / 3.4), KH2 14.9 / 5.7
    (14.7 / 5.5). gprof (serial GS, --jit; JIT code is invisible to it):
    GoW II GS 75%, VU 16%, EE JIT compiler 4.6%; KH2 GS 53%, VU 31%, EE
    JIT compiler 6.3%. GoW II stops scaling at 4 GS workers (2.8, 3.4, 4.9,
    5.1, 5.3 fps at 1/2/4/6/12): the emulation thread is its limit.
    Two fixes land with the bench (neither changes a state hash): (a) the
    GS thread's texture footprint of a textured sprite is its own UV box
    (Rasterizer::sprite_texels: the corners' u/v, the bilinear neighbour,
    through CLAMP), not the texture's whole wrap rectangle, so God of War
    II's ~96 full-height 32-pixel post-process strips a frame, which copy
    one region of a buffer into another, go to the workers (serial prims
    28,800 -> 16,200 over 300 frames); (b) the EE JIT's direct-mapped table
    grows from 2^16 to 2^18 entries and its arena from 64 to 256 MB: over
    100 frames God of War II compiled 239,363 blocks (85,212 table
    conflicts, 9 arena resets, 0 stale) and now compiles 39,597 (0 resets);
    Kingdom Hearts II 95,966 -> 23,690.
85. **VU pair decode cache, verified on every fetch** (M9 wave 1; Phase 2
    §4 M9 "VU pair decode cache (invalidate on MPG and EE writes to micro
    memory)"). Each micro-memory pair has one pre-decoded entry (vu.h
    "Pair decode cache": the VF read mask, the I bit, the upper op's decoded
    form, whether the lower word is a no-op). step() compares the entry's
    raw 64 bits with micro memory at every fetch and decodes again when
    they differ. That meets the invalidation requirement without hooks,
    which matters because EE stores reach micro memory through host-mapped
    pages (bus.cpp maps both micro windows as host pages with PF_WRITE; the
    EE JIT stores inline), as do HLE copies, the ELF loader, reset and
    state loads; it is the EE block cache's verify-on-entry rule
    (ee_block.h). The lower NOP (MOVE/MR32 to vf0 or with dest 0) skips
    exec_lower and commit_lower; its only effect, clearing the integer
    branch record, is kept. tests/unit/vu_cache_test.cpp runs random VU0 and
    VU1 programs (branches, FDIV/EFU, WAITQ/WAITP, loads/stores, XGKICK)
    on a cached and an uncached rig in random slices with micro-memory
    rewrites between them and compares state after every slice; the cache
    without the raw compare fails it. Speed: GoW II 7.2 -> 7.3 fps, KH2
    16.7 -> 18.3 fps (Windows exe, 9950X3D, gs6); the VU remains the limit.
86. **The VU FMAC computes four lanes at once, on the host float unit
    where it is proven exact** (M9 wave 2a; decided 2026-09-29,
    amending the "no host float on guest state" rule for this one path).
    vu_alu's ADD/SUB/MUL/MADD/MSUB (and OPMULA/OPMSUB through them) run
    either (a) common/ps2float_avx512.{h,cpp}: AVX-512 add / multiply with
    per-instruction round-toward-zero ({rz-sae}; no MXCSR rounding state
    is read or written, no exception raised), used when the CPU and OS
    support AVX-512F and MXCSR FTZ/DAZ are clear, or (b)
    common/ps2float_simd.h: SSE2 integer kernels, the x86-64 baseline.
    Both equal scalar ps2f::add/sub/mul and fmadd/fmsub lane for lane,
    value and Z/S/U/O flags. Why (a) is exact: IEEE round-toward-zero of
    two normal operands with a normal result is the exact result truncated
    to 24 bits, which is what the PS2 multiplier and adder (exact to a gap
    of 63) compute. The lanes where host and PS2 differ are handled apart:
    exponent-0 inputs become signed zeros first; any lane with an
    exponent-255 operand, an add with an operand at exponent >= 254, an add
    gap >= 64, or a product exponent that could leave [1, 254] sends the
    whole vector to the integer kernels; a denormal sum (a nonzero exact
    result of normals is >= 2^-149) becomes the signed zero with U. The
    integer kernels hold X = mx << 6 and the smaller operand shifted by the
    gap with a sticky bit: truncating X - Y - sticky equals the 64-guard-bit
    core because the kept bits start at guard bit 5 or above whenever bits
    were lost. Two host float conversions serve as integer tools there
    (building 2^k from its exponent field; reading a top bit from an
    int -> float exponent, corrected by an exact compare), never on guest
    values. Proof: tests/unit/ps2float_simd_test.cpp compares both kernel
    sets lane by lane against the scalar ops (400k + 1.5M random vectors
    over edge and boundary classes, every exponent pair, every gap), and
    the vu_alu ops against the frozen pre-M9 per-lane fmac_apply on both
    paths; removing the gap >= 64 fallback fails it. Speed (VU1 transform
    loop, tests/unit/vu_bench_test.cpp, Linux): a 4-lane MADD 20 ns scalar,
    18 ns SSE2, 4.9 ns AVX-512; the loop 35 -> 46.5 M pairs/s together with
    vectorised flag gathering. Also: bench prints `phases:`, the share of
    the emulation thread in EE / IOP / VU / SPU2 / events / GS waits, from
    a relaxed byte tag Machine::run stores (common/phase.h) and a host
    sampler thread in bench (no clock read in the core).
87. **Specialized VU pair handlers** (M9 wave 2b; the plan's "VU1 JIT"
    stage A, done as specialized C++ handlers instead of emitted machine
    code). Measured on the VU1 transform loop the per-pair cost split into
    ~8 ns of core and lower-op bookkeeping, ~8 ns of upper-op plumbing and
    the FMAC math; emitted code would call the same exact kernels, so the
    handlers remove the plumbing without a machine-code JIT's W^X, stub and
    lockstep cost. The decode cache (#85) now also picks, per pair, (a) a
    step_t<Lo, UpperNop> body: Lo::Generic is the pre-M9 step() body, and
    the fast classes (integer ALU; LQ/LQI/LQD; SQ/SQI/SQD; MOVE/MR32/MFIR;
    B/BAL/JR/JALR/IB*) compute their result directly (reading the
    registers before the upper op writes, committing after it, stores at
    once, the integer-branch record and vf_ready as before), since they
    have no Q/P, flag, WAIT or XGKICK effect; (b) an upper handler for
    ADD/SUB/MUL/MADD/MSUB with ft/bc/I/Q in plain and ACC form, operands in
    SSE registers and the #86 kernels inlined (an AVX-512 build and an SSE2
    build of each). set_fast_pairs(false) runs every pair through the
    Generic body and exec_upper; tests/unit/vu_cache_test.cpp checks the
    specialized unit against that one on random VU0/VU1 programs, with
    AVX-512 on and off. VU1 transform loop: 35 (m9 wave 1) -> 58 M pairs/s.
88. **More specialized VU pair handlers: the rest of the upper FMAC ops and
    the integer load/store, MTIR and flag lower ops** (M9 wave 2c). A pair
    mix count over the God of War II and Kingdom Hearts II scenes showed
    30-40% of VU1 pairs still on the generic path: uppers ITOF/FTOI (6-10%),
    CLIP (1-4%), MAX/MINI (1-7%), OPMULA/OPMSUB (up to 3%); lowers ILW/ISW
    (5-8%), MTIR (2-3%), the flag readers FM*/FC*/FS* (2-5%), DIV/WAITQ.
    Upper handlers now cover MAX/MINI (the sign-magnitude key, raw bits),
    ABS, CLIP (the compare key against +-|w|), OPMULA/OPMSUB (shuffles
    into the #86 kernels), FTOI and, on AVX-512 hosts, ITOF. FTOI and ITOF
    extend #86's host-float exception inside the VU FMAC unit: FTOI scales
    by 2^shift in the exponent field (exact, |x| * 2^shift < 2^31) and
    truncates with cvttps2dq, saturating by sign at exponent + shift >= 158
    (which includes exponent 255), exponent-0 inputs zero; ITOF converts
    with round-toward-zero ({rz-sae}) and lowers the exponent by the shift.
    New fast lower classes: ILW/ILWR/ISW/ISWR, MTIR, and a Flags class for
    FCEQ/FCSET/FCAND/FCOR/FSEQ/FSSET/FSAND/FSOR/FMEQ/FMAND/FMOR/FCGET
    (flags_visible() before the upper op, FSSET/FCSET committed after it
    and pushed to the flag ring as commit_lower does). DIV/SQRT/RSQRT,
    WAITQ/WAITP, the EFU, XGKICK, XTOP/XITOP and the R ops stay Generic.
    tests/unit/vu_cache_test.cpp adds single pairs on edge-class registers
    (zeros, exponent-0 and exponent-255 values, values around 2^31 >>
    shift, INT_MIN/MAX) against the generic path with AVX-512 on and off;
    moving FTOI's saturation threshold by one fails it. VU1 transform loop
    58 -> 62.6 M pairs/s; the MAX variant 62 -> 80.
89. **GS span path: triangle and sprite rows four pixels at a time in
    SSE4.1 vectors** (M9 wave 5a). Pipe::span4 (gs_raster.cpp) runs
    pixel_t() and tail() for up to 32 pixels of a row: the same integer
    formulas in 32-bit lanes (every intermediate is bounded: colours and
    alpha 0..255 before the blend, blend terms within +-2^16, texel indices
    within +-2^22, u / v within +-2^30), GCC vector extensions inside
    functions with __attribute__((target("sse4.1"))), chosen at run time
    (__builtin_cpu_supports; without SSE4.1 the per-pixel path runs, and
    Rasterizer::set_span_path(false) forces it). Each group of four reads
    its texels, old frame pixels and Z values, then writes in pixel order,
    so the path is only taken when the prim's texture pages meet neither
    its frame nor its Z pages and those two do not meet (conservative page
    intervals; a prim sampling its own frame, such as God of War II's
    alpha-remap and in-place blur passes, keeps the per-pixel path). DATE
    and the depth test run before the texture: a group they reject entirely
    skips it when no texel of the prim can be a cross-format read (every
    texture page unwritten or of the texture's class), or when every page
    has one other class and that (from, to) pair is already noted, in which
    case the reads are counted in bulk (GsMemory::count_cross adds what n
    note_tex calls would: the counter, and the worker log's sequence). STQ
    triangles divide u and v only for the groups that get that far.
    FloorStep's carry is branch-free and a triangle's per-pixel steps are
    divided once per prim. Measured on the scenes: 63% of God of War II's
    span pixels fail the depth test and nearly all of its texel reads are
    cross-format of one pair (T8 textures in pages written as 32-bit);
    Disgaea's 3D scene draws everything through the span path.
    tests/unit/gs_raster_diff_test.cpp adds seeds with textures away from
    the frame and Z buffers (their pages stamped with runs of one random
    layout class) and runs them with the span path on and off against the
    M6 reference; breaking the bulk count, the early-out condition or the
    overlap check each fails it. tests/unit/gs_raster_bench_test.cpp is a
    skipped microbenchmark (span against per-pixel, with a SIGPROF PC
    sampler for profiling). `bench --phases` also reports how busy each GS
    worker is and what the GS front thread waits on.
90. **VU1 block JIT** (M9 wave 2d, src/vu/jit/vu_jit.{h,cpp}; on with
    `--jit`, off alone with `--no-vu-jit`). x86-64 code per block of pairs
    from an entry pc, built from the pair cache's decoded form: a block
    ends before a pair of the Generic lower class (FDIV, EFU, WAITQ/WAITP,
    XGKICK, XTOP/XITOP, the R ops, invalid encodings) or with the D/T bit,
    after an E-bit pair, after a branch and its delay slot (or the branch
    alone when the slot is not translated), or after 64 pairs. Each pair's
    code has exactly Vu::step_body's effects for its class: the clock < t
    check of run_to's loop before the pair, a due XGKICK transfer moved
    first, the VF hazard stall, Q/P landing, the lower op inline (integer
    ALU, LQ/SQ/ILW/ISW and their increments, MOVE/MR32/MFIR/MTIR, branches
    with branch_vi's old-value rule) or through a helper (the flag
    readers), the upper op through the pair cache's handler or exec_upper
    (so no float is computed by generated code), VF ready times, the flag
    ring, the integer-branch bookkeeping, pc / branch / end state, pairs_
    and the clock. Every Vu field is in memory at each pair boundary
    except the clock (a register, stored before each helper call and at
    every exit), so a block can stop before any pair. Blocks verify their
    pairs against micro memory on entry; four compiled versions are kept
    per pc, most recently run first (God of War II reloads different
    microprograms at the same addresses every frame: one version per pc
    recompiled 400 blocks a frame). run_to only enters a block with no
    branch or end pending and not straight after resolving an XGKICK stall:
    that pair runs even at clock >= t (the interpreter's order), which the
    lockstep test found. tests/unit/vu_jit_test.cpp runs random VU1
    programs (the pair-cache test's generator, now tests/unit/vu_rig.h)
    against the uncached generic decoder in long and 1-to-40-cycle run_to
    slices with micro-memory rewrites and restarts, with AVX-512 on and
    off, and a counted transform loop. VU bench transform loop: 63 -> 108
    M pairs/s (lower + core overhead alone: 135 -> 720).
91. **VIF UNPACK straight from the input words; DMA runs copied at once;
    `bench --pc-sample`** (M9 wave 3). With nothing buffered, an active
    UNPACK decodes its vectors directly from the pushed quadwords (the
    same vector loop, Vif::unpack_vectors) instead of word by word through
    up_buf_. The 24-byte up_buf_ is saved whole, stale bytes past
    up_nbytes_ included, so the fast path rebuilds it exactly: word by
    word from empty the buffer holds 4j mod vb bytes after word j, a cycle
    of vb / gcd(4, vb) words whose appends cover every byte below its peak
    and never one above it, so replaying the buffer operations of the last
    two cycles from the live bytes reproduces what the word-by-word path
    leaves (all of it is replayed when consumption stopped before the last
    word); unpack_drain keeps its one shift per vector for the same reason.
    Vif::set_unpack_runs(false) forces the word-by-word path;
    tests/unit/vif_test.cpp compares the two on random streams of every
    format with STCYCL/STMOD/STMASK/STROW/STCOL and random push splits
    (the whole saved state and VU1 data memory); a replay window of one
    word fails it. The EE DMAC moves a memory -> device chunk with one copy
    when its first and last quadword map want - 1 quadwords apart (RAM
    and scratchpad map linearly; a mirror or scratchpad wrap, or an
    unmapped gap, breaks the distance). `bench --pc-sample FILE` (Linux)
    samples the emulation thread's PC and phase on its own CPU clock for
    addr2line.
92. **No VU1 host thread: `bench --vu-sync-stats` measured it out** (M9
    wave 6, stage 0). The planned design ran the VU1 domain (VU1, VIF1,
    the GIF and the GS register front end) on a thread that trails the
    EE's clock inside each scheduler slice, catching up wherever the EE
    side touches the domain and joining at every slice end before the
    events. The probe (common/sync_probe.h; machine/domain_gate.h puts
    counting gates in front of the VIF1/GIF/GS-privileged registers and
    VU1 memory, behaviour unchanged: both scenes reproduce their ledger
    rows with it) times every slice's parts on the host and counts the
    touches. GoW II (frames 1200-1800, Windows exe, --jit --gs-threads 6):
    23,436 slices a frame, 95.6% of them ended by a DMA step (VIF1/GIF
    transfers step every 64 quadwords = 128 cycles); in-slice ms/frame EE
    17.6, IOP 1.1, VU 51.8, SPU2 1.2, events 7.8; touches while VU1 was
    busy 0; overlappable time 12.4 ms/frame, against 7.0 ms of handoffs
    at an optimistic 0.3 us each: 1.05x projected (0.91x at 1 us). KH2
    (8200-8800): 13,867 slices a frame (88% DMA steps), EE 12.8, VU 22.9,
    events 5.4 ms; 1.08x projected (0.91x at 1 us). Below the plan's
    1.15x go/no-go, so the thread, the sync-semantics ledger change it
    needed and its split-invariance fixes were not built. Conflicts are
    not the limit (the EE almost never touches the domain while VU1
    runs); the slice rate is, because every DMA step into VIF1/GIF is a
    join. The probe stays as a diagnostic. It also shows 38 ms/frame (GoW
    II) and 14 ms (KH2) outside any slice: Machine::run returns after
    every frame in bench and play and syncs the GS thread on return, most
    likely the emulation thread waiting for the GS to drain each frame
    (not yet confirmed). The probe's six clock reads per slice slow the
    run itself (GoW II 8.5 fps with it), so the shares are approximate.
93. **`play` and `bench` no longer drain the GS thread after every frame**
    (M9). Machine::run synced the GS thread on every return, and both
    frontends call it once per frame, so the emulation thread waited for
    the GS to finish each frame before starting the next; the split
    `bench --phases` wait tags (gs_wait_ring / _bytes / _sync / _cap /
    _download) showed the wait was all in that sync (GoW II 36%, KH2 23%
    of the emulation thread). RunBudget::sync_gs = false skips it; any
    stop other than a budget one still syncs, and the accessors,
    serialize and state_hash sync as before. The GS thread's results never
    depended on when they were collected, so the state is unchanged
    (ledger rows reproduce; a golden-program test runs 1M-cycle calls with
    and without the sync against the serial GS and compares every
    captured frame through the frame sink, the state hash and the raster
    counters). What changes is `play`'s presentation: last_frame() is the
    newest finished capture, at most kCaptureLag (2) frames behind the
    emulated frame - display latency, not emulation. `bench --frame-sync`
    keeps the old wait for comparison. KH2 (8200-8800, Windows, loaded
    host, alternating runs): 19.3/20.2 -> 25.8/26.4 fps. GoW II does not
    move (9.96 -> 9.72): the wait just becomes a capture wait, the GS front
    then waits on its raster lanes 78% of the time and the workers are 84%
    busy, so that scene is bound by GS rasterization, not by the
    emulation thread.
94. **M11 opens with the GUI of docs/gui; M9 is parked** (2026-10-01). M9 stays open in STATUS with its close steps (medians on
    a quiet host, blocker entry, sweep, tag) and closes on its own
    go-ahead. The GUI follows docs/gui (DESIGN.md, SCREENS.md,
    tokens.json, mockups). Architecture: a new SDL-free library
    `src/ui/` (`ps2emu_ui`) draws every screen on its own anti-aliased
    CPU canvas into an RGBA buffer; the SDL frontend only uploads it as a
    texture over the game picture. The library never reads the clock
    ("now" is passed in) and never sees a running Machine (it draws
    plain models built by the frontend), so screens render headlessly
    and deterministically in `make check` and have golden CRCs, and
    nothing in it can change a state hash. New dependencies (beyond the
    Phase 2 list): stb_truetype.h v1.26 and stb_image.h v2.30 (public
    domain, nothings/stb 2c980bb, third_party/stb, PNG only), and the
    three OFL font families as static instances in assets/fonts
    (SOURCES.md; licences ship with the app), embedded in the exe at
    build time. Choices: loading a state that rewrites a card file
    first keeps one backup generation (`<card>.bak`); the Linux build
    image gains SDL2 so the window builds and smoke-tests on Linux and
    Windows from one code path. Defaults taken for SCREENS.md's other
    open points: a dropped image plays without being copied; Paused opens
    on Esc, the pad's Guide button, or SELECT+START held for one second;
    in `play`, Esc now opens Paused instead of quitting (Quit is in the
    menu).
95. **The M11 window's behaviour (G2-G6)**, all frontend-side (the ledger
    and regress are unchanged; nothing below reaches the core). `ps2emu`
    with no arguments opens the Library (01); `play <image>` starts in the
    game and lands in the Library when quit. Paths beside the exe:
    `ps2emu.toml` (Settings, the TOML subset of src/ui/config.h, unknown keys
    kept), `states/<stem>.s<N>.state|png|toml` (slots 0-9; the old
    `<stem>.state` is copied to slot 0 once), `cards/Memory card N.ps2`
    (inserted for games started from the Library; `play` keeps inserting
    only --mc1/--mc2, so recorded input scripts mean what they did),
    `cache/` (the library index and quit-capture covers). In game F5 saves
    to the slot last used (else the first empty one, else the oldest), F7
    loads the slot last used (else the newest). Loading a slot first copies
    each inserted card to `<card>.bak` (#94) and asks when the card file is
    newer than the state. The default key map is pad_map's minus its two
    alternates (keypad Enter = start, keypad 5 = right stick down): every
    control has exactly one key, so rebinding can swap. On a controller in
    the menus SELECT is Delete; Guide or SELECT+START held 1 s opens Paused.
    The 05 card writer (iop/memcard_write) follows the layout games' own
    mcman writes (read back from runs/laneM, runs/laneK2: a folder's "."
    points at the parent and the folder's index in it, unused directory
    slots stay erased, a delete clears the exists bit and frees the chain);
    it refuses while a game runs. Bench samples common/phase.h every 1 ms
    on a thread that exists only while Bench is open; hot spots stay with
    `bench --pc-sample`. SDL_GameControllerDB (Phase 2 dependency,
    third_party/SDL_GameControllerDB, zlib licence, 555ce56) is embedded and
    loaded at startup.
96. **M9 wave 7: counters, four levers measured, none kept** (2026-10-01: re-take the medians, more speed, then close M9). Wave 6
    medians on a quiet host (Windows exe 4a67899, `--jit --gs-threads 6`,
    median of 3): Disgaea 114.4 / 56.9, God of War II 16.2 / 12.1, KH2
    40.7 / 14.7 fps (the pre-wave-6 exe 2558011 alongside: 119.4 / 64.3,
    15.0 / 11.3, 28.2 / 11.3). New host-side counters, off unless asked
    (`bench --gs-stats`: why the GS front waited for its lanes, why prims
    were drawn serially, which triangles and sprites took the span path,
    and with --phases the time per wait reason; `bench --jit-stats`: EE JIT
    calls into C++ by instruction class, fallbacks by cause, the hottest
    blocks, VU1 upper calls by opcode and the pairs run outside the JIT by
    lower op). What they show over the bench scenes (Linux build, 300
    frames): God of War II's emulation thread waits for the GS half the
    time; its GS front waits on the lanes 77% (host->local images 37% of
    the run, texture dependencies 14%, other buffers 11%, serial prims 9%
    plus 10% drawing them) with the workers 77% busy; all 16,200 serial
    prims sample their own frame: per-pixel T8H alpha remaps (3,000), in
    place bilinear horizontal blurs, and a downsample whose target aliases
    its source's last rows. KH2's emulation thread is VU 46%, EE 34%,
    events 11%, flat in a PC profile (JIT code 35%, FMAC handlers ~15%,
    VU pairs run by the interpreter ~8%, JIT compilation ~3%); every EE
    JIT fallback (3.0 M; 6.1 M in God of War II) is a block longer than
    what is left of the slice; 17.5 M VU1 pairs ran outside the JIT
    (FDIV 6.9 M, WAITQ 6.9 M, XTOP 3.2 M). Measured and not kept (each
    bit-identical, each under the 5% bar): (1) a Generic-lower VU1 pair as
    one Vu::step call inside the block instead of a block exit - KH2 33.2-
    33.5 vs 34.0 fps (Linux); (2) the span path judging a sprite by its
    own texel box (Rasterizer::sprite_texels) instead of the texture's
    wrap rectangle - 115,200 more God of War II sprites on the span path,
    +2-4% on Linux, noise on Windows; (3) prims that sample exactly their
    own pixel (UV = XY plus [0, 1) texel, nearest, the frame's own layout,
    every page already of the frame's class) dealt to the lanes instead of
    drawn serially - 3,000 of the 16,200, ASan and TSan clean, God of War
    II 11.55 vs 11.70 fps alternating on a loaded host; (4) pre-decoded
    operands for the VU1 upper handlers - not built, the handlers are
    already a few instructions around the FMAC arithmetic. Kept besides
    the counters, two formal data races TSan found in the span path (a GS
    thread test under TSan; neither could change a result): a group's
    inactive lanes no longer read memory (they could read past the
    buffer's width into rows another lane was drawing; their values were
    never used), and Pipe::begin's scan of the texture's page classes
    over its conservative interval uses relaxed atomic loads
    (GsMemory::class_at; since #84 the GS thread protects only the pages a
    sprite reads, so others in the interval may be drawn meanwhile, and
    the scan only ever holds the pages read to a stricter standard). What
    would move the gate is in blocker B4.
97. **M9 (Speed II) closes short of its gate on God of War II and KH2**
    (2026-10-01: re-take the medians, try more speed, then close).
    Final medians (#96): Disgaea 114.4 / 56.9 (gate met), God of War II
    16.2 / 12.1 (about 3.7x short, GS-raster bound), KH2 40.7 / 14.7 (1.5x
    short on the average, 3.7x on the 1%-low, emulation-thread bound).
    What would move them is blocker B4: for God of War II, Phase 2 §2.3's
    condition for M12 (the `--gs=gpu` renderer) now holds; KH2 needs
    CPU-side work no Phase 2 milestone holds (FMAC emitted inline by the
    JITs). Neither starts without its own go-ahead. Closing checks at
    8ccdb63: `make check`, the ledger 17/17 identical plain and with
    `--jit --gs-threads 6/4` and `--gs-threads 2`, `make regress` 27/27,
    the GS thread tests under TSan, and `make sweep` (COMPAT unchanged:
    22/30 T1+, 9/30 T2+, 1/30 T3). Tag `m9-done`.
98. **T2 scripts for the twelve script-limited T1 games** (2026-10-02: a script for each game blocker B3 listed as needing only
    New Game scripted; a game that hits an emulation bug is scripted as far
    as it gets and the bug recorded, no `src/` change). Only
    `tests/regress/<id>/` changed; every existing checkpoint keeps its CRC
    (events appended after the last one). Six reach T2, each with a
    held-stick or held-button pair of checkpoints whose PNGs were looked at:
    Tales of the Abyss (Luke walks across his bedroom, 12900/13050), Final
    Fantasy X-2 (Rikku runs across the Luca plaza after two scripted
    battles, 23840/23925), Re:Chain of Memories (Sora runs to the Traverse
    Town wall, 34460/34600), Viewtiful Joe (Joe walks right in Act 1,
    34400/34540), Midnight Club 3 (the Eclipse drives to the garage in
    Arcade free roam, 7320/7560), Beyond Good & Evil (the first fight's
    camera swings under the stick, 10990/11200). Six stop on emulation
    bugs, now B3 rows with evidence and save states: Kingdom Hearts (black
    after Proceed?, a GS path-idle wait), Tales of Legendia (a VIF1 chain
    stuck with 3 qwords left), Ratchet & Clank (Veldin draws no level),
    Going Commando and Deadlocked (the same flag wait nothing clears), God
    of War II (black from 9135 while the game keeps drawing). Viewtiful Joe
    and the three Ratchet games stay cardless: adding `"mc1": "fresh"`
    would change their existing no-card checkpoints. Two visual defects
    join B3's M10 list (FFX-2's doubled FMV picture, Beyond Good & Evil's
    spiky shapes). Ledger: six rows added, one per new T2 game at its
    second T2 checkpoint (the #83 rule); no existing row changed. Every
    regress dir replays identically on the interpreter and with `--jit
    --gs-threads 6`.
99. **Versioned releases: v0.1.0 for Windows and Linux** (2026-10-02: a release as a new tag; macOS dropped for now - nothing
    builds for it yet, the JITs emit x86-64 only and there is no Mac or
    CI to build on). CMake's `project(VERSION)` is the version, and
    `ps2emu --version` prints it; tags are `v<version>`, signed and
    annotated. `tools/release/package.sh <v> <linux exe> <win dir>` (build
    container) makes `ps2emu-<v>-windows-x64.zip` (`make win`: the exe,
    SDL2.dll, libwinpthread-1.dll) and `ps2emu-<v>-linux-x64.tar.gz`
    (`make gui`, stripped, the system libSDL2; built on Ubuntu 24.04, glibc
    2.39), each with a README and the third-party license texts the
    components require (THIRD-PARTY-NOTICES.txt, licenses/), plus
    SHA256SUMS; they go on a GitHub release of the private repo. Checks for
    0.1.0: `make check`; the Windows exe on this host reproduces the
    Disgaea 600 ledger row on the interpreter and with `--jit --gs-threads
    6`, and the Midnight Club 3 7560 row (#98); the Linux archive in a
    stock ubuntu:24.04 with only libsdl2-2.0-0 installed reproduces the
    Disgaea row and runs `play` on SDL's dummy drivers. Emulation is
    unchanged: ledger: unchanged.
100. **ExecPS2 and LoadExecPS2; two IOP limits found on the way** (2026-10-02: implement ExecPS2, then see whether Gran Turismo 3 and 4
    launch). (a) `_ExecPS2(entry, gp, argc, argv)` and
    `_LoadExecPS2(filename, argc, argv)` (ps2sdk kernel.h, exit.c) start a
    new program over the running one (`HleKernel::exec_program`): the
    kernel cancels its scheduler events and forgets every thread,
    semaphore, handler, alarm, frame and syscall override, rewrites the
    boot-args block (`write_boot_args`, now also what `Machine::load_elf`
    boots with) and starts thread 1 at the entry with gp, the boot stack,
    a0 = argc, a1 = argv. Kept: the IOP, the SIF software registers (a new
    program's SifInitCmd takes ps2sdk's "IOP SIFCMD already initialised"
    path through SIF_SYSREG_SUBADDR), OSD config, GS CRT/IMR/H-V
    parameters and every device - TODO(verify) which of these the ROM
    kernel keeps (CAPTURE-REQUESTS 35). LoadExecPS2's file comes from the
    disc through a Machine callback (`exec_load`, `cdrom0:` paths only);
    its argv is the filename then the args (EELOAD's argv[0] convention),
    ExecPS2's argv is the args as given (TODO(verify)). SetupThread now
    copies every boot argument into crt0's buffer, not only argv[0]
    (identical bytes for argc 1). ExecOSD and ExecPSX stay fatal. Tests:
    tests/mips/ee/execps2.c (argv, fresh ids, no stale handler) and
    ee_exec_test.cpp (LoadExecPS2 from an in-memory disc, missing file).
    (b) FILEIO init (fno 0xFF) takes one EE result buffer per word sent: a
    4-byte init (Gran Turismo 3's launcher) used to read a stale second
    buffer, so every other result went to a stale address, the last one
    over the launcher's stack (ra = 0, jump to 0). (c) `rcfg::kExec` 16 ->
    32 (IOPK v9): Gran Turismo 4 and 3 run 17 IOP threads inside
    sceSifRpcLoop, so the 17th server never served its calls. Results:
    Star Wars Battlefront II (re-execs SWBFRNT2.ELF through LoadExecPS2)
    T0 -> T1 (title @1800); Gran Turismo 3 A-spec (new ROM) reaches its
    no-card prompt, the intro movie and, with Start, the main menu: T1
    @2400; Gran Turismo 4 (new ROM) runs its real program after ExecPS2
    but draws nothing (B3). ledger: all 23 rows re-recorded for the state
    format only (IOPK v9 is longer); every regress checkpoint is
    unchanged, and plain, --jit --gs-threads 6/4 and --gs-threads 2
    reproduce every row.
101. **`--data DIR` and `play --slot N` for launchers; v0.3.0** (2026-10-03, at the request of the Fruit Basket launcher, which installs
    each build in its own folder and so stranded the files kept beside the
    exe on every update or rollback). (a) `--data DIR` (`play` and `gui`):
    everything the window writes - `ps2emu.toml`, `cards/`, `states/`,
    `cache/` (library index, quit-capture covers) and F12 screenshots - goes
    under DIR, created if missing; nothing is copied from beside the exe
    (the launcher migrates once). The default games folder (`<exe dir>/roms`)
    stays with the exe: it is input, not something the window writes.
    Without the flag nothing changes. (b) `play <image> --slot N` loads
    `states/<stem>.s<N>.state` after boot and before the first frame. N is
    0-9, the slot numbers the files and screens already use (G3), not the
    1-8 of the launcher's other emulator; the format and naming are
    unchanged. `--slot` without a game (`gui`, or `play` with neither image
    nor --boot-elf) or outside 0-9 is a usage error. An empty slot, an
    unreadable file, or a state that does not load (bad magic, another
    state format or section version, another ELF/region) prints one
    `ps2emu: slot N: ...; starting from boot` line to stderr and the game
    plays on, never exits; a failed `load_state` may have overwritten part
    of the Machine, so that case boots the session again rather than
    playing on from a half-loaded state. Tests (check, SDL dummy drivers):
    gui_data_* (a quick save and the Library's index land under --data)
    and gui_slot_* (load, empty, junk file, usage errors). (c) v0.3.0 is
    released as #99 describes. Emulation is unchanged: ledger: unchanged.
102. **`--fullscreen` and `--exit-on-quit` for couch launchers; v0.4.0**
    (2026-10-03, at the request of the Fruit Basket launcher's couch
    mode, which starts games from a controller on a TV and appends both
    flags). Both apply to `play`, `gui` and the bare `ps2emu --data DIR`.
    (a) `--fullscreen` opens the window full screen for this run only. The
    window keeps `[picture] fullscreen` from ps2emu.toml as the saved value
    and writes that back on every settings save, so the flag never reaches
    the file, even when another setting changes during the run; toggling
    full screen yourself (Settings' Window row, Alt+Enter) is a choice and is
    saved as before. (b) `--exit-on-quit`: Paused's Quit (confirmed) ends the
    game as before and then the process instead of showing the Library, for
    a running or a stopped game, and for games started from the Library.
    The exit code is the window's usual one: 0, or 3 when the game had
    stopped on a fatal error. Without the flags nothing changes. Tests
    (check, SDL dummy drivers, a new `window fullscreen|windowed` script
    check): gui_fullscreen + gui_windowed (the flag's window, then a run
    without it on the same folder is windowed) and gui_exit_on_quit (the
    script fails if Quit leads to the Library). (c) v0.4.0 is released as
    #99 describes. Emulation is unchanged: ledger: unchanged.
103. **M11 (Frontend) closes** (2026-10-03). Exit (Phase 2 §4): two
    30-minute play sessions in P-targets through the window, with no
    crash, audio dropout or pad fault beyond the known issues (blocker B3);
    Linux and Windows agree on the ledger: 23/23 identical for the Linux
    release build, the Windows exe (`make win` at d6a5432) plain, and the
    Windows exe with `--jit --gs-threads 6`. Tag `m11-done`. What follows
    is the order chosen on 2026-10-03: CPU-side speed first (#104), then
    M12's GPU renderer, because a GPU renderer alone speeds up only the
    GS-raster-bound God of War II (blocker B4), not KH2. ledger: unchanged.
104. **Speed III opens: the CPU side of blocker B4, before M12** (2026-10-03: "CPU side, then GPU"). No Phase 2 milestone holds this work
    (#97), so this entry scopes it: B4 hypotheses 2 and 3, the VU float
    math emitted by the JITs instead of called. Gate: KH2's bench scene at
    avg >= 59.94 and 1%-low >= 55 (#84's machine and flags); God of War
    II's emulation-thread share (`bench --phases`) is reported at the
    close because it caps that game before M12. Rules: every wave is
    bit-identical (ledger unchanged), each lever is kept only above 5%
    (median of 3, exes alternating, #96), every emitted path has a
    lockstep test. Waves: W1 encoder, W2 VU1 FMAC inline, W3 VF registers
    in host xmm across a block, W4 flag liveness, W5 the EE JIT's COP2
    macro FMAC, W6 the pairs that leave the JIT (measured first).
    (a) W1: `X64` (ee/jit/x64_emitter.h) gains VEX.128 forms (moves,
    broadcasts, integer logic/add/compare, shifts, pshufd, pblendvb,
    movmsk, ptest, movd, vzeroupper) and EVEX.512 vaddps/vmulps with
    {rz-sae}; x64_emitter_test checks 35 encodings byte for byte against
    GNU as. (b) W2: on AVX-512 hosts the VU1 JIT emits ADD/SUB/MUL/MADD/
    MSUB with ft, bc and I operands (all dest masks, the A forms) inline
    (vu/jit/fmac_emit): the AVX-512 kernel of #86 instruction for
    instruction - the same unsafe-lane tests, sanitize, one {rz-sae} op,
    the same flag rules, fmac_store4's MAC/status - with the existing
    handler as the cold path for any unsafe lane, so results are the
    handler's by construction. Q forms stay calls (q_visible needs the
    clock); hosts without AVX-512 keep the handlers. `fmac_form()`
    (vu_ops.h) exposes the decoded shape. Tests: vu_jit_test's random
    programs on edge-class data (exponents 0-2, 63-66, 126-129, 189-193,
    252-255, +-MAX mantissas) and a per-form test over 4,000 edge operand
    sets; four one-constant mutations of the emitted checks (gap 63, the
    product window's 380, 253, the denormal U flag, exponent 255) each
    fail them. Bench (Windows exe, `--jit --gs-threads 6`, median of 3
    alternating with m11-done on a loaded host): KH2 32.1 / 12.4 -> 33.8
    / 12.7 fps (+5.2%; every W2 run above every m11 run), God of War II
    12.7 / 9.9 -> 12.8 / 10.0, Disgaea noise. The bench start states were
    regenerated (the 2026-09-29 ones no longer load after a section
    version bump); their gow2 and kh2 hashes equal the ledger rows.
    ledger: unchanged.
105. **The cover cache and slot pictures are a launcher interface** (2026-10-03, at the request of the Fruit Basket launcher: v1.1.0 is
    live, signed feed generated 2026-10-04T02:49:00Z, site commit
    55e08e4). The launcher's feed gives Pomegranate `art`
    `{data}/cache/covers/{code}.png` then `{data}/cache/covers/{stem}.png`,
    and it shows the slot pictures `states/<stem>.s<N>.png` beside the
    saves. These are the paths the window already writes
    (`App::cover_path`: the serial, else the image's file stem, through
    `safe_name`; `ui::slot_paths`), so nothing in `src/` changes. Renaming
    them, or moving them under `--data`, now breaks that launcher, so it
    needs a DECISIONS entry and a feed change first. ledger: unchanged.
106. **Launcher v1.1.2: no `slots` or `fresh` for Pomegranate** (2026-10-03, at the request of the Fruit Basket launcher: v1.1.2 is
    live, feed generated 2026-10-04T03:37:00Z, site commit fa16e5a).
    v1.1.1 added the optional feed key `slots` (the lowest and highest
    save slot shown) and v1.1.2 the optional `fresh` (the template Start
    fresh uses in place of `launch`). Pomegranate's entry uses neither:
    the window writes no save outside slots 0-9, and `play <image>`
    loads a state only when given `--slot` (`App::load_start_slot`, run
    only when `opt_.slot >= 0`), so `launch` already starts fresh. Adding
    any auto-resume on start, or saves outside 0-9, now needs a feed
    change first. The launcher fills `{code}` as uppercase with a hyphen
    (`SLUS-20666`), which matches `cache/covers/<serial>.png`, but only
    when the serial is in the ROM's file name; otherwise only the
    `{stem}` cover can match. Nothing in `src/` changes. ledger:
    unchanged.
107. **SDL3 replaces SDL2; library bumps; base images pinned by digest;
    v0.5.0** (2026-10-03: approved the Fruit Basket wave 1 pass,
    SDL3 port included). (a) SDL 3.4.18, the latest release. Windows: the
    official mingw development release in docker/win.Dockerfile, pinned by
    version and sha256 (as #61 pinned SDL2 2.32.10); `make win` ships
    SDL3.dll in place of SDL2.dll. Linux: Ubuntu 24.04 has no SDL3
    package, so docker/build.Dockerfile builds SDL's release tarball
    (version and sha256 pinned) static only, with the X11, Wayland,
    PipeWire/PulseAudio/ALSA and udev headers; SDL loads those libraries
    at run time, so the Linux release needs nothing from the system and
    its README no longer asks for libsdl2 (#99's "stock ubuntu:24.04 with
    only libsdl2-2.0-0" check becomes "with nothing added").
    `find_package(SDL3 3.4 CONFIG)`, `SDL3::SDL3` (shared where SDL has
    one, else static); still `SDL_MAIN_HANDLED`, so main.cpp stays the
    entry point. (b) The port keeps behaviour: the device buffer is still
    512 frames (the SDL_HINT_AUDIO_DEVICE_SAMPLE_FRAMES hint), and an
    audio stream bound to the default device stands in for SDL2's queue
    (`SDL_GetAudioStreamQueued` against the same high-water mark, the
    same clears on pause, resume and game end), so #95's delay setting
    means what it did. The controller DB is loaded the same way
    (`SDL_AddGamepadMappingsFromIO`). The display scale comes from
    `SDL_GetDisplayContentScale` (DPI / 96, the same quarter steps); SDL3
    is per-monitor DPI aware and filters textures linearly by default,
    so the two SDL2 hints are gone and the UI texture sets linear itself.
    Picture rectangles are truncated to whole pixels, as SDL2's integer
    rectangles were. One visible difference: SDL3 names face buttons by
    position (south/east/west/north), so cross is always the bottom face
    button. That is the same on Xbox and PlayStation pads, but on a
    Nintendo-layout pad SDL2's label mapping put cross on the button
    labelled A (the right one); it is now the bottom one, where the DS2
    has it. (c) doctest 2.5.0 -> 2.5.3; libchdr 8e7b8bd -> 607694c
    (upstream's three ANSI C fixes in libchdr_cdrom.c and libchdr_chd.c;
    the vendored LZMA 26.02, miniz 3.1.2 and zstd 1.5.7 are unchanged
    upstream); SDL_GameControllerDB 555ce56 -> c1d5289. UPSTREAM_COMMIT
    files and THIRD-PARTY-NOTICES.txt updated. (d) Base images by digest:
    ubuntu:24.04 (both build images) at the 2026-10-03 index
    sha256:534baea6...; ps2dev/ps2dev at sha256:79c24d37..., the image
    present here since 2026-09-22, and `make mips` with it rebuilds
    tests/mips/bin byte for byte. Moving either digest is a DECISIONS
    entry. Gates: `make check` 19/19 (gui_smoke and the gui_* tests on SDL3\n    with the dummy drivers, under ASan/UBSan), `make regress` 29/29, the\n    ledger 23/23 plain and with `--jit --gs-threads 6`; the Windows exe\n    reproduces the Disgaea 600 row plain and with `--jit --gs-threads 6`\n    and the Midnight Club 3 7560 row, and runs tests/ui/smoke.txt on\n    SDL3.dll; the Linux archive in a stock ubuntu:24.04 (pinned digest,\n    nothing installed) reproduces the Disgaea row and runs the smoke\n    script. The version is 0.5.0 (Speed III W2 #104, this
    entry). ledger: unchanged.
108. **The launcher feed lists `.chd .iso .cue` for Pomegranate** (2026-10-03, at the request of the Fruit Basket launcher, wave 1). The
    feed's `ext` was `.chd .iso`, but the window plays .bin/.cue images.
    The feed lists `.cue`, not `.bin`: the Library already does exactly
    this (`ui::scan_games` takes .iso, .chd and .cue and reaches the
    tracks through the .cue, library.h), so the launcher shows the same
    games the Library does, and a game appears once rather than once per
    file. A bare .bin with no .cue stays unlisted, as in the Library.
    Nothing in `src/` changes; the feed change is the launcher's. ledger:
    unchanged.
109. **Erratum to #107's gates** (2026-10-04). #107 was appended with
    literal `\n` escapes inside its gates sentence; the entries stay as
    written, and the sentence reads: Gates: `make check` 19/19 (gui_smoke
    and the gui_* tests on SDL3 with the dummy drivers, under ASan/UBSan),
    `make regress` 29/29, the ledger 23/23 plain and with `--jit
    --gs-threads 6`; the Windows exe reproduces the Disgaea 600 row plain
    and with `--jit --gs-threads 6` and the Midnight Club 3 7560 row, and
    runs tests/ui/smoke.txt on SDL3.dll; the Linux archive in a stock
    ubuntu:24.04 (pinned digest, nothing installed) reproduces the Disgaea
    row and runs the smoke script. ledger: unchanged.
110. **Fruit Basket wave 1 end state** (2026-10-04). Pomegranate v0.5.0
    (#107) is live in the launcher's feed (site commit 2020f90) with
    `ext` `.chd .iso .cue` (#108) and the nightly at 3a947fd. This repo's
    docs match: the release README's launcher section names the listed
    extensions, and CONTRIBUTING.md points to the shared Fruit Basket docs
    (https://github.com/0x000NULL/fruit-basket/tree/main/docs; approved
    2026-10-04). Nothing in `src/` changes. ledger: unchanged.

## 2026-10-04 — M12 (GPU renderer), Speed III interleaved

111. **M12 opens: `--gs=gpu`, a bit-exact Vulkan compute GS; Speed III
    interleaves; G0 measured; a quick per-commit gate tier** (2026-10-04:
    M12 for God of War II; scope native, bit-exact; Speed III interleaved;
    fewer games per commit).
    (a) Scope. Phase 2 §2.3's condition holds (#97). This M12 is the
    native-resolution GPU renderer only; upscaling, PAL titles and the LLE
    BIOS path stay later M12 stages. The software rasterizer is integer
    only (gs_raster.cpp: S/T/Q decoded as integers, no host float), so a
    port to integer compute shaders gives the same bits on every Vulkan
    device: `--gs=gpu` keeps GS memory as one storage buffer, setup runs on
    the CPU through the reference code (precheck, decode_state, prim
    setup), the shader does the per-pixel pipeline, prims are binned per
    screen tile in kick order, batches break on gs_thread's page hazards,
    self-sampling prims sample a snapshot when that is exact and fall back
    to the CPU otherwise, and RasterStats, cross-format reads and page
    classes are kept exact. The gate is bit-identical: the ledger, regress
    and save states unchanged with `--gs=gpu`, on lavapipe in Docker and on
    the RTX 5060 Ti. Phase 2's per-checkpoint tolerance is not used.
    Stages G0-G6 (G0 here; G1 Vulkan plumbing; G2 memory ops; G3 the
    rasterizer port; G4 whole-machine equivalence with `--gs-verify`; G5
    speed; G6 the window's Renderer setting and the close). Dependencies,
    each added at G1 with its own pin: Vulkan-Headers (vendored,
    header-only, Apache-2.0), glslang-tools in both build images, Mesa's
    lavapipe (mesa-vulkan-drivers) in the build image for the tests. Vulkan
    is loaded at run time (dlopen / LoadLibrary), so no binary links it.
    (b) Order. #103/#104 put Speed III before M12; now they
    interleave: S1 after G0, S2 after G2, S3 after G4, each picked
    from God of War II's own emulation-thread profile, kept only above 5%
    (median of 3, exes alternating) and measured on both God of War II and
    KH2. #104's rules and gate otherwise stand.
    (c) G0, a refactor with no guest-visible change: `GsBackend`
    (gs/gs_backend.h) is the interface Gs hands GS memory work to; GsThread
    implements it and Machine owns a backend. `bench --gs null`
    (gs/gs_null.h) drops every GS memory command, so it measures the
    emulation thread alone; it is a diagnostic (refused with --save-state,
    not offered by run, regress or the ledger). `bench --gs-stats` adds
    `gs_traffic`: transfers, bytes, downloads, copies, TEX0 writes and CLUT
    loads per frame (Gs::Traffic, host-side, not saved).
    (d) G0 numbers (Windows exe at this commit, 9950X3D, `--jit`, median
    of 3, soft and null alternating): God of War II `--gs-threads 6` 13.08
    / 10.21, `--gs null` 26.69 / 16.67; KH2 34.56 / 13.06 and 45.51 /
    15.49. With no GS at all God of War II runs 26.7 fps, so the GPU
    renderer can take it 2.0x at most and the emulation thread must then
    get 2.25x faster for the gate: under null its thread is VU 60.5%, EE
    27.2%, events 10.0%. The EE JIT compiles 97,381 blocks with 62,712
    evictions and 12.1 M fallbacks in the 600 frames (the same under both
    backends: null did not change the game's path). KH2 gains 1.32x from no
    GS (its 1%-low hardly moves: 15.5), so M12 helps it too, less than
    God of War II. Traffic (God of War II, per frame): 24 host->local
    transfers of 1,242 KB, no downloads (no GPU readback stalls), no
    copies, 103 TEX0 writes and 83 CLUT loads; 54 serial prims, all
    sampling their own frame (tex_frame). The front's lane waits are image
    50.7% of the run, texture 10.4%, other_buf 7.7%, serial 4.7%, read_by
    4.5%. The exact snapshot-or-CPU split of the 54 serial prims needs a
    second texture source in the rasterizer, so it is measured at G3 with
    `--gs-verify`, not here. S1 therefore targets the VU (W3 VF registers
    in host xmm, W4 flag liveness) and the EE JIT's evictions and
    slice-end fallbacks (B4 hypothesis 3).
    (e) Gates. Phase 2 §1 runs the ledger on every commit; with 23 rows up
    to 34,600 frames on the plain interpreter and regress up to 52,100
    frames that took close to two hours a commit. Now: every commit passes
    `make quick` (`make check`, then the ledger rows of at most 10,000
    frames under `--jit --gs-threads 2` and the regress games whose last
    checkpoint is at most frame 10,000, QUICK_FRAMES); the full ledger
    (plain interpreter, which also re-proves the JIT and the GS threads
    against it) and the full regress run at every stage close, before
    every tag, and for any change under ee/, iop/, sif/, vu/, ipu/ or the
    DMAC and timing code (the Phase 2 §1 sweep list), where the long
    scripts are the cover. `make ledger` runs 12 jobs (was 4; Docker has
    24 CPUs). This commit passed the full gate: `make check` 19/19, the
    ledger 23/23 identical, `make regress` 29/29. ledger: unchanged.
112. **M12 S1: three host-side cuts from God of War II's emulation-thread
    profile, kept as one lever** (2026-10-04: the S1 profile).
    S-waves under M12 are timed with `bench --gs null` (#111(c)): the
    emulation thread is what the GPU renderer leaves, and the GS threads'
    run-to-run spread no longer hides it. Profile (Linux release, `--gs
    null --pc-sample`, frames 1200-1500, 1,242 samples): VU1 JIT code 34%,
    EE JIT code 16%, the x86 emitter recompiling 5%, VIF unpack, DMA and
    the scheduler 10%, VU work outside the JIT (run_to, interpreted pairs,
    CLIP, MULq, XGKICK) about 15%, SpinSkip::fast_forward 4%, the upload
    cursor walk 2%. The cuts: (1) the EE JIT table 2^18 -> 2^20 slots
    (direct-mapped by pc, now 4 MB of code before two pcs share one; 24 MB
    of table): God of War II's 62,712 evictions and KH2's 15,735-20,778 go
    to 0, compiles 97,381 -> 35,547 and 45,998-51,166 -> 30,478-30,635 a
    600-frame scene; alone +2.6% under null (26.09 -> 26.78, median of 3),
    below the bar. (2) SpinSkip::fast_forward fills the pc ring with one
    division and a wrapping index instead of a u64 modulo per entry. (3)
    GsMemory::trx_write(store = false), which only advances the cursor
    for a GS thread, does a run of whole pixels in closed form (x, y,
    active and the carry bytes exactly as the per-pixel walk leaves them;
    new test: every format, random sizes and chunkings, against the
    storing walk after every chunk). Together, Windows exe, median of 3
    alternating with c587a04, `--jit --gs null`: God of War II 26.16 /
    15.97 -> 27.80 / 16.55 (+6.3%), KH2 44.30 / 15.30 -> 46.97 / 15.85
    (+6.0%); every S1 run above every base run, state hashes identical.
    Cost of the three is nil in complexity, so they ship as one lever.
    The slice-end fallbacks (12.1 M a scene) cost about 1% in the profile
    (EeCore::run_to), so B4 hypothesis 3's block prefix waits; the VU JIT
    code (W3, W4) is the next S-wave. Full gate (ee/ touched, #111(e)):
    `make check` 19/19, the ledger 23/23 identical, `make regress` 29/29
    (1 h 54 min for the three). ledger: unchanged.
113. **M12 G1: Vulkan plumbing** (#111(a)'s dependencies, added here).
    (a) Vulkan-Headers at KhronosGroup/Vulkan-Headers 6802bb4 (tag
    vulkan-sdk-1.4.363.0, source tarball sha256 9044fbb3...), vendored as
    third_party/Vulkan-Headers: the C headers and vk_video/ only (no C++
    bindings), Apache-2.0 OR MIT, UPSTREAM_COMMIT, in the release notices
    and licenses/. They are declarations: nothing links Vulkan. src/gpu/vk
    (VK_NO_PROTOTYPES) opens libvulkan.so.1 / vulkan-1.dll at run time and
    takes every entry point through vkGetInstanceProcAddr and
    vkGetDeviceProcAddr, so the release binaries run unchanged on hosts
    without Vulkan (the Windows exe still imports SDL3, KERNEL32, msvcrt
    and libwinpthread only; the stock-ubuntu gate of #107 holds).
    (b) Build images (apt, under the pinned ubuntu digest): the build image
    gains glslang-tools 15.1.0-2~ubuntu0.24.04.2 (shaders, GLSL -> SPIR-V
    at build time, each kernel a header `<build>/shaders/<name>.spv.h`),
    libvulkan1 1.3.275.0-1build1 (the loader) and mesa-vulkan-drivers
    25.2.8-0ubuntu0.24.04.4 (lavapipe, a CPU Vulkan 1.4 device: the tests'
    device, there is no GPU in the container); the win image gains
    glslang-tools at the same version.
    (c) gpu::Context: one Vulkan 1.2+ compute device (PS2EMU_VK_DEVICE by
    index or name, else discrete > integrated > virtual > CPU), one queue,
    buffers (device-local, or host-visible coherent and kept mapped),
    kernels (a compute pipeline over N storage buffers plus push
    constants), one command buffer submitted and waited on a fence. No
    exceptions, no RTTI (strict.cmake). gpu::smoke runs an integer kernel
    over 4 MB through device-local buffers and compares every word with
    the host. `ps2emu gpu` prints the device and runs it; the new `vulkan`
    ctest (LeakSanitizer off for it: driver allocations outlive the test)
    runs it and a host-visible variant; `unit` no longer includes `GPU *`
    cases. Results: lavapipe (llvmpipe, LLVM 20.1.2, Vulkan 1.4.318) and
    the RTX 5060 Ti (NVIDIA, Vulkan 1.4.351) both bit-identical to the
    host. ctest now has 20 tests. (d) `make regress` and `make ledger` run
    8 jobs (were 12 and 12 since #111): with 12 the quick regress ran
    this 64 GB host out of memory and was stopped; 8 leaves room for the
    desktop. ledger: unchanged.
114. **M12 G2: `--gs gpu` end to end, GS memory on the GPU** (#111(a)).
    (a) GpuGs (gs/gpu/gpu_gs.h) is a GsBackend. GS memory is a 4 MB
    device-local storage buffer, the page classes a 512-word one, the
    eight layouts' in-page swizzle tables one read-only buffer
    (gpu/shaders/gs_mem.glsl ports GsMemory::Swz::at/get/put integer for
    integer). Host->local transfers (upload.comp) and local->local copies
    (copy.comp) run as kernels; draws, CLUT loads and CRTC captures still
    run on the CPU through the reference code (Rasterizer::draw_checked -
    new: draw() without the precheck Gs already ran - GsMemory, Crtc) over
    the machine's GsMemory, the mirror every other reader uses.
    (b) Exactness. A kernel runs only where its result cannot depend on
    order: a transfer whose pixels map one to one onto memory bits (no 2048
    wrap, x inside the buffer width, page rows not wrapping the 4 MB), a
    copy that also reads no destination page. Sub-word formats write with
    atomicAnd/atomicOr on disjoint bits. Everything else runs on the CPU in
    GsMemory's own order. A split pixel (CT24's 3 bytes across chunks) is
    completed on the CPU from the transfer's carry and passed in.
    (c) Page ownership: a page is current on the CPU, the GPU or both. A
    GPU op uploads the pages it touches that only the CPU holds (words and
    class); its writes leave them newer on the GPU. A CPU op downloads every
    page newer on the GPU first. After a CPU draw, and after sync() (the
    emulator may load a state or reset), every page counts as the CPU's.
    Consecutive chunks of one transfer are staged together and uploaded by
    one dispatch (GsThread coalesces the same way): God of War II sends
    about 69,000 chunks a frame, and one dispatch each made its ledger row
    take 17:52 on the RTX 5060 Ti; coalesced, 5:56.
    (d) GsThread's page helpers (PageSet, add_rect, add_rect_wrap,
    span_disjoint, rows_disjoint, prim_box, clut_src_pages, capture_pages)
    moved unchanged to gs/gs_pages.h for both backends. `run`, `regress`
    and `bench` take `--gs soft|gpu` (`null` stays bench's); if no Vulkan
    device opens they say why and exit 1. `run --summary` prints where the
    GPU GS ran the work (gpu_gs_ops).
    (e) Results. tests/unit/gs_thread_test.cpp's random register streams,
    transfer-heavy streams and in-frame copy sprites, fed to the
    synchronous GS and to GpuGs on lavapipe: memory, page classes, raster
    statistics, cross-format counts and the saved GsMemory byte-identical
    (the `vulkan` ctest). Ledger rows with `--jit --gs gpu`: Disgaea @600
    f21156f87935b653 on lavapipe and on the RTX 5060 Ti (19,356 transfer
    chunks, all on the GPU); God of War II @1800 506d425cfea40e58 on the
    RTX 5060 Ti (39,274 dispatches, 3,200 chunks on the CPU); every
    quick-tier ledger row (16 of 23, <= 10,000 frames) identical with
    `--jit --gs gpu` on the RTX 5060 Ti (Windows exe, 26 min). Full gate
    (stage close, #111(e)): `make check` 20/20, the ledger 23/23
    identical, `make regress` 29/29 (2 h 4 min).
    ledger: unchanged.
115. **M12 S2: the CPU levers measured, none kept; God of War II's ceiling
    after M12 is ~28 fps** (2026-10-05: "Investigate DMA slicing + VU1
    thread"; blocker B4's M12 update). All Windows exe, `--jit`, `bench
    --gs null` (#111(c)), against 390bc27.
    (a) VU1 upper ops by kind (`bench --jit-stats` now splits the counter:
    0 exec_upper, 1 the pair cache's handler, 2 emitted inline, 3 an inline
    op's cold path; vu_jit.h upper_calls, kept): God of War II, 600 frames,
    659 M inline (7.7 M of them took the cold path), 263 M calls, 0
    generic. The calls are ITOF/FTOI 147 M, CLIP 60 M, MULq 42 M (Q forms
    stay calls, #104), MINIi 6.9 M, MAX 5.4 M; their handlers are ~4% of
    the PC samples (#112), so inlining them is worth ~2%.
    (b) W4 (flag liveness), probed by a deliberately wrong build that
    computes no MAC/status flags at all (never committed): KH2 48.3 ->
    48.7 fps (+1%), God of War II 28.5 -> 26.9 (its path changes with wrong
    flags; state hashes differ). The flag work is not where VU1's time
    goes: W4 is worth <= 1% and is dropped. W3 (VF registers in host xmm)
    saves a few loads and stores per inline op of ~70 host cycles a pair:
    not built.
    (c) DMA slicing (B4 hypothesis 3) and a VU1 thread (#92), probed with
    kDmaChunkQw (common/dma.h) 64 -> 256 and 1024 (never committed; the
    state hashes move, as any timing change does): God of War II slices a
    frame 23,435 / 22,241 / 22,007, fps 29.1 / 29.3 / 27.4; KH2 13,815 /
    12,723 / 12,536 slices, 48.3 / 49.0 / 46.9 fps. The step size is not
    what ends the slices: VIF1's 16-quadword FIFO limits each step (the
    sink accepts what fits). `--vu-sync-stats` at every size: God of War
    II per frame VU 21.6 ms, EE 8.9, IOP 0.8, SPU2 0.8, events 4.0; the
    time a VU1 thread could overlap is 6.6-6.9 ms of ~37, so ~1.2x with
    free hand-offs and 0.99-1.01x at 0.3 us each (KH2 1.03-1.05x). VU1's
    own work plus the serial events exceed a 60 fps frame by themselves.
    (d) Consequence: after M12's GPU rasterizer, God of War II is capped
    by its emulation thread at ~28-29 fps (13.1 today), KH2 at ~48. 60 fps
    needs VU1 micro programs ~1.5x faster in absolute terms, which needs a
    new idea (blocker B4 hypothesis 2: pipeline stalls and Q/P/flag
    latencies resolved at block compile time, bit-identical) and no
    milestone holds it. M12 continues with G3. Kept: the counter split of
    (a) (diagnostic, host-side, emitted only with `--jit-stats`).
    ledger: unchanged.

116. **M12 S3: the emulation thread's diagnosis measured; S3, S4, then G3**
    (2026-10-05: a deep-research report on emulation-thread speed,
    kept in `runs/m12/research/` and not in git, whose sources are
    clean-room - DBT/PDES literature, QEMU's docs, the AMD and Intel
    manuals; then "S3, S4, then G3"; AMD uProf 5.3 installed on the host). Windows exe, `--jit --gs null`, God of War
    II, against baf782a.
    (a) Top-down (`AMDuProfPcm -m pipeline_util`, the bench pinned to one
    logical CPU on the V-cache CCD): front-end bound 45% (latency 23,
    bandwidth 22), retiring 39%, back-end 12%, bad speculation 3%; IPC
    3.3; 29 L1I misses per 1,000 instructions, 1.8 of them missing L2 as
    well; op-cache fetch miss ratio 0.32. The thread is front-end bound as
    the report says, but at a high IPC: it runs too many instructions
    more than it waits on few. (uProf's sampling mode returned no
    per-module data on this Hyper-V host.)
    (b) VU1 JIT (`--jit-stats`, kept): 621 code bytes per pair (the report
    estimated 700-850); 8,250 pairs compiled in 1,221 blocks; 264 M blocks
    run in 600 frames, ~440k a frame, ~3.5 pairs a block. The per-block
    entry cost (VuJit::run's lookup and call, 8 pushes, verify on entry,
    the epilogue, Vu::run_to's loop) is paid that often.
    (c) The free probe, kept: the FMAC constant table's base in rbp for
    the whole block instead of a `mov rax, imm64` per op (fmac_emit takes
    the base register; rbp because a low register keeps the two-byte VEX
    form; the "flags changed" bit moved to r13 and the run_to target to
    the stack frame), and rel8 jumps for a pair's local branches
    (X64::jcc8 / jmp8; finish() fails on one out of range). 621 -> 601
    bytes per pair, the same blocks compiled, state hashes unchanged.
    Pinned A/B (`tools/bench/ab_pinned.ps1`, 3 rounds, alternating): God
    of War II median 28.9 -> 27.2 fps, KH2 46.2 -> 48.7, inside the
    +-5% spread: a 3% byte cut does not move fps measurably. Unpinned, the
    same exe ranged 21-30 fps (Windows moves the thread between CCDs), so
    speed A/Bs are pinned from here on.
    (d) DMA steps by outcome (`--vu-sync-stats`, kept): God of War II
    22,439 steps a frame, 19,048 of them stalled having taken nothing;
    19,046 are kDmaStallPoll (128-cycle) retries, and none of them in 600
    frames took data or read a tag (KH2: 9,956 retries a frame, none took
    data). This corrects #115(c): VIF1's FIFO does not end the slices; a
    VIF1 held on MSCAL/FLUSH does, its channel re-offered every 128
    cycles until vu_ended() / gif_path_free() kick it. (A full 64-quadword
    step is also due 128 cycles later, so the counter tests the stall,
    not the delay.)
    (e) But the retries are not timing-neutral, which the report missed:
    VU1 and the IOP run lazily after each EE slice (Machine::run,
    vu_host_.sync), and an effect they produce there - vu_ended() /
    gif_path_free() kicking a DMA channel at sched.now() + 1, a VU1
    interrupt - is stamped with the slice's start. The 128-cycle retries
    end slices often enough to keep that error under ~128 cycles; without
    them it grows to the next real event, and every state hash moves
    (also why #115(c)'s chunk sizes moved them). So S4 is a timing-model
    change: VU1 / IOP effects stamped at their own clocks (the EE slice
    ending where VU1 produces one), then the retries removed (God of War
    II's slices ~23.4k -> ~4.4k a frame); the ledger is regenerated once
    under its own DECISIONS entry and regress checkpoints re-recorded
    after their frames are looked at. Order (2026-10-05): G3 first,
    so the GPU path is verified against today's ledger, then S4. The
    short blocks of (b) put VU1 block chaining (part of the report's idea
    4) ahead of the code-size rewrite (idea 2) when S5 is planned.
    ledger: unchanged.

117. **M12 G3 (part 1): every prim type drawn by a GPU kernel, bit-exact,
    one dispatch per prim** (the M12 plan of #111, after #116's order).
    `gpu/shaders/draw.comp` is gs_raster.cpp's Drawer and Pipe integer for
    integer: points, lines (one invocation per major-axis step), triangles
    and sprites (one per pixel of the clipped box), then the whole
    per-pixel pipeline (nearest / bilinear sampling of every texel format
    with TEXA and the CLUT, TFX, fog, alpha test with AFAIL, DATE, Z test,
    blend with PABE, dither, COLCLAMP, FBA, FBMSK, the 16/24/32-bit frame
    and Z writes). How it stays exact:
    (a) Where the CPU steps a value along a row (FloorStep), the kernel
    divides at the pixel: the same quotient by construction. A triangle's
    pixel is inside when every edge function is >= its top-left bias,
    which is exactly the CPU's per-row span bounds; its interpolants are
    floor(sum w_i a_i / area), computed rebased on vertex 0 (the weights
    sum to the area), so they fit 64 bits; GpuGs sends a triangle whose Z
    or UV range could still overflow to the CPU (`cpu_draw_why[3]`, 0 in
    every test so far). STQ divides go through div_sat_shl with a 128-bit
    long division in the shader (the CPU's s128 path); every signed
    division is spelled out on magnitudes so it truncates as C++ does.
    (b) The rasterizer's own setup is reused, not re-derived:
    Rasterizer::sprite_setup / triangle_setup / line_setup / point_setup
    (gs_raster.h) are Drawer's code up to its pixel loops, and corner_uv
    is shared with Drawer.
    (c) A prim goes to the GPU only when its pixels may run in any order -
    GsThread's serial conditions (frame and Z rows one to one in memory,
    frame, Z and texture pages apart); otherwise it is drawn on the CPU
    mirror (`cpu_draw_why[1]`), and now only its written pages count as
    newer there (G2 marked every page). Prims run in program order, one
    dispatch each with a barrier after it.
    (d) Guest-visible side effects: the pixel and texel counts and the
    cross-format reads (count, (from, to) pair bits) are summed by the
    kernel into a stats block and folded into Rasterizer::stats and
    GsMemory at each submit (merge_cross); the layout class stamps travel
    with the pages. Only the log line of a cross-format pair's first
    occurrence may name a different page than the CPU's.
    (e) The device needs shaderInt64 (enabled when present: lavapipe and
    the RTX 5060 Ti have it); without it every draw runs on the CPU.
    Tests (the `vulkan` ctest, lavapipe): sprite, triangle (strips and
    fans) and point/line register streams against the synchronous GS -
    memory, pixel/texel/prim counts, cross reads and the serialized
    GsMemory - 6 seeds each, ~1,000-2,800 GPU draws per type; every GS
    golden program identical with `--gs gpu` (output, frame CRC, state
    hash, counts). The Windows exe on the RTX 5060 Ti reproduces the quick
    ledger rows with `--gs gpu`: 16/16 identical, God of War II, KH2,
    Persona 3 and 4 and Katamari among them. Still to come in G3: batching
    prims into one dispatch (tile binning) and the self-sampling prims
    (snapshot copies), which God of War II needs before `--gs gpu` is fast.
    ledger: unchanged.

118. **M12 G3 (part 2): prims batched into tiled dispatches, the GPU's
    side-effect counters made cheap, and self-sampling prims on the GPU
    from a snapshot, still bit-exact** (after #117).
    (a) Batching. GpuGs keeps an open batch of GPU prims and records it as
    one dispatch: one workgroup per 8x8 screen tile the batch touches,
    whose invocations walk that tile's prims in kick order (the host
    counting-sorts tile entries, kick order kept, into a bins buffer).
    A batch closes before a prim that reads a page the batch writes,
    writes a page it reads, or writes a page another buffer (psm, base,
    width) of the batch wrote; so pixels of different tiles never meet,
    and every pixel sees the prims in the CPU's order. A CPU op flushes
    the batch only when it touches the batch's pages; `to_cpu` now
    downloads only the pages the op needs (a draw's footprint, a CLUT
    load's source, the pages a capture shows).
    (b) Side effects. Bisecting the kernel on God of War II (probe builds
    that skip parts of it) put the cost in texture sampling, and there in
    the cross-format notes: every texel read of a page last written in
    another layout class did three global atomics on the same few stats
    words, which serialize. The counts now sum per invocation and per
    workgroup (shared memory) and reach the stats block once per
    workgroup; the first page per (from, to) pair is a shared-memory min,
    skipping the pair and page an invocation just noted (OR and min
    ignore repeats). The same results, 5.1 -> ~10 fps. `swz_put` stores a
    page's class only when it differs (every parallel writer of a page
    stores the same one): no measurable change, kept. The 64-bit divides
    became an exact float estimate refined against the integer remainder
    and corrected by whole divisors (the quotient, not an approximation),
    and div_sat_shl takes the CPU's 64-bit path when the shifted
    numerator fits: no measurable change either, kept for the GPUs where
    a 64-bit divide is a long routine.
    (c) Self-sampling prims (God of War II: ~54 a frame: palette lookups
    of the frame's own alpha byte (T8H on its CT32 frame), in-place
    bilinear blurs, 2:1 downsamples whose destination wraps the 4 MB onto
    their source). A sprite or a UV triangle that samples pages it writes
    runs on the GPU when (1) no pixel reads a word that an earlier pixel
    of it (rows top down, each left to right: Drawer's order) may write:
    `self_order_ok` stamps every frame and Z word of the box with its first
    writer's order, using draw.comp's own coverage and u, v (equal to the
    CPU's), then checks every texel word read (four with bilinear) - an
    assumed write that never happens only adds conflicts, so a false pass
    is impossible; and (2) its cross-format notes come out as the CPU's,
    where a read sees its page's class as the prim's earlier pixels left
    it: when no test can stop a pixel's writes (alpha test ALWAYS or off,
    DATE off or 24-bit, Z test ALWAYS or off), the host sends a table of
    each page's first writer and its class (DR_SNAP_TAB) and the kernel
    picks the snapshot's class before that writer and the writer's from
    it on; otherwise the writers' class must be the texture's and the
    pages' possible classes (`classes_of`, exact unless an unsynced GPU
    draw may have written a page) must give no other note. Such a prim
    reads texels and classes from `snap_`, a copy of its texture pages and
    of every page class taken before its batch's dispatch. Tests: a new
    `vulkan` case drives sprites and two-triangle quads over a CT32
    frame sampling it ahead of, behind and exactly on the pixel, 2:1,
    through CT32, T8H + CLUT, CT16 and a Z32 buffer the prim writes, with
    CT16 fills changing page classes and alpha tests now and then
    (~110-160 snapshot prims and ~150-185 CPU fallbacks a seed, all equal
    to the synchronous GS); three mutations (order proof off, class rule
    off, table off in the kernel) each make it fail.
    (d) Diagnostics: `bench --phases` splits the GPU path into gpu_wait,
    gpu_record, gpu_cpu (CPU-mirror draws), gpu_clut and gpu_capture;
    `--gs-stats` prints a `gs_gpu` line (draws by where they ran and why,
    the serial ones by rows / frame meets Z / self-sampling, batches,
    submits, pages up and down).
    God of War II (300 frames from the 1200-frame state, `--jit --gs gpu`,
    RTX 5060 Ti; state hash 77edf67d4cfa2d81, the software GS's): 2.67 fps
    at #117 -> 3.6 (partial downloads) -> 5.1 (batching) -> ~10 (side
    effects) -> ~11 (self-sampling), CPU-mirror draws 54 -> 11 a frame
    (the left: a blur whose bilinear taps read the left and upper
    neighbours it already wrote, a true recursion), pages down 584 ->
    271 a frame; the software GS with 6 threads: 12.9. The emulation
    thread now waits for the GPU ~33% of the time across ~17 synchronous
    submits a frame: the next lever is G5's asynchronous submits, then
    the kernel's own cost.
    ledger: unchanged.

119. **M12 G5 (part 1): asynchronous submits, triangle tile culling and GPU
    timers - the draw kernel's own cost is now the limit** (after #118).
    (a) gpu::Context keeps a ring of 3 command buffers with fences;
    `submit()` queues one without waiting and moves to the next slot,
    waiting only until that slot's previous submission is done; every
    command buffer opens with a full barrier, so it follows earlier
    submissions in queue order. GpuGs gives each slot its own staging,
    record and tile-list regions, submits the open batch every 256 GPU
    prims (`kSubmitPrims`; 64 and 512 measured worse), and waits for the
    GPU only where the CPU needs memory (`to_cpu`: CPU draws, CLUT loads
    from GPU-written pages, captures, sync). The draw counters are folded
    back at those waits, when the GPU is idle; their sums are the same.
    (b) Binning skips the tiles of a triangle's box that no pixel of it
    can cover (an edge function below its bias at all four corners of the
    tile's pixels - it is linear, so nowhere in the tile): God of War II's
    tile walk 724k -> 210k prims a frame, the same pixels.
    (c) The cross-format check gathers the current (pair, lowest page) in
    registers and folds it into the workgroup's minimum when the pair
    changes; a prim whose texture pages can only hold no class or the
    texture's own (GpuGs::classes_of) skips the check (DR_NOCROSS, about
    half of God of War II's textured prims). Forcing the skip everywhere
    fails 6 of the 11 `vulkan` cases.
    (d) Diagnostics: `--gs-stats` reports GPU time per frame by kind
    (timestamp queries per command buffer: draw batches, snapshots,
    uploads, transfers, copies, downloads), submits by cause, tiles and
    the prims they walk, the longest walk per batch, textured prims and
    cross reads; PS2EMU_VK_STATS=1 prints the driver's statistics of every
    kernel (VK_KHR_pipeline_executable_properties).
    Findings (God of War II, RTX 5060 Ti): ~12 fps (11.6 at #118); the
    GPU spends ~29 ms a frame in draw batches (snapshots 2, the rest
    < 0.6), which the culling, the cross changes and a shorter tile walk
    did not move. Probe builds put ~22 ms in texture sampling (35.6M
    texels a frame, 7.4M of them cross-format reads), each texel a chain
    of dependent loads (swizzle table, page class, word, CLUT). The kernel
    is 159 KB of code with 64 registers and no real spills; native 64-bit
    divides halve the code (80 registers) at the same time, so neither
    size nor occupancy alone explains it - kept as is, a GPU profiler is
    next (Nsight Graphics, which needs a download behind NVIDIA's login).
    The structural fix in view is a decoded-texture cache (each texture
    decoded once per batch, then one load a texel), and moving CLUT loads
    to the GPU removes ~9 of the ~17 waits a frame.
    ledger: unchanged.

120. **M12 G5 (part 2): the draw kernel's per-pixel buffers in device-local
    memory - 6.5x less GPU time, `--gs gpu` now faster than the software
    GS on God of War II** (after #119).
    A GPU Trace in Nsight Graphics 2026.3.1 (its CLI
    cannot start from a non-interactive shell - Qt's platform plugin fails, so
    it was run from the GUI) showed the GPU nearly idle while drawing:
    SM throughput 1.5%, 2.4 warps per SM, 97.6% of samples waiting on a
    global load, and PCIe the busiest unit. `create_buffer(host = true)`
    took the first host-visible type, which on the RTX 5060 Ti is system
    memory: the draw records (every R() of every pixel), the tile lists
    and first-writer tables, the stats block and the swizzle tables (every
    texel and frame/Z address) were each a PCIe round trip away.
    `create_buffer` takes `local`: device-local and host-visible when the
    device has such a type (the BAR window), falling back to system memory
    when it is absent or full; lut_, recs_, bins_ and stats_ use it
    (~90 MB, inside even a 256 MB BAR). Staging stays in system memory (a
    copy source). God of War II (300 frames from the 1200 state, `--jit
    --gs gpu`): draw GPU time 29.4 -> 4.5 ms a frame, a full-screen prim
    1394 -> 50 us; 11.9 -> ~15.3 fps (the software GS with 6 threads:
    12.9); state hash 77edf67d4cfa2d81 throughout. Probes that did not
    matter once this was found, and were dropped or kept as measured:
    read-only aliases of GS memory for texture reads (no change, dropped),
    native 64-bit divides (half the code, same time; the float-refined
    divide stays). The emulation thread now limits: gpu_record ~17% (tile
    binning, self_order_ok, records), gpu_wait ~11% at ~17 waits a frame
    (9 CLUT loads, 7 CPU draws, a capture), CPU-mirror draws ~7%,
    captures ~5%, snapshots 2.1 ms of GPU.
    ledger: unchanged.

121. **M12 G3 (part 3): CLUT loads on the GPU where their source is - no
    wait for a CLUT load; the heavy-build VM for the Docker gates**
    (after #120).
    (a) `GsMemory::clut_maybe_load` is split into `clut_decide` (the CLD
    rules and CBP0/CBP1, always on the CPU: they need no GS memory) and
    `clut_fill` (the CSM1/CSM2 reads). GpuGs runs the fill where its
    source is current: on the CPU mirror when the CLUT is not newer on
    the GPU and no source page is in `gpu_newer_`, otherwise as a
    one-workgroup kernel (`clut.comp`) into the GPU's CLUT buffer: 512
    halfwords, one a word, then 256 combined CT32 entries (halfword s |
    halfword 256 + s << 16). CSM1 T8 swaps bits 3 and 4 of the entry
    (swz::kClutCsm1T8), T4 is in order; entries outside the load keep
    their value, as on the CPU. The CLUT is current on the CPU, the GPU
    or both (`clut_at_`); a CPU draw that reads it, or `sync`, downloads
    it (the halfwords travel with the page download, `set_clut`), and a
    GPU draw after a CPU load uploads it (3 KB).
    (b) GPU draws read a per-slot version: the current CLUT is copied once
    per (slot, CLUT) to a region of the buffer (`kMaxCluts` = 2 x
    kSubmitPrims a slot, an early submit when they run out), and the
    record carries its offset, CSA x 16 and the mask (511 for CT16 /
    CT16S, 255 for CT32): the texel is `cluts[AT + ((IDX + raw) & MASK)]`
    then the TEXA expansion for 16 bits. Later loads never change what a
    recorded prim reads.
    (c) The `GPU GS:` unit case for CLUTs: 4 seeds x 400 steps of
    transfers, context-2 fills into the CLUT area, TEXCLUT changes, TEX0
    writes with random CPSM/CSM/CSA/CLD, CLUT sprites, 15% of them forced
    to the CPU (FBW 0); every load path is taken (GPU loads, CPU loads,
    downloads, versions all > their floors) and the result is identical
    to the synchronous software GS. Breaking the T8 bit swap in the kernel
    fails 21 assertions.
    Findings (God of War II, 300 frames from the 1200 state, `--jit --gs
    gpu`, RTX 5060 Ti): 82.7 CLUT loads a frame on the GPU, 0.5 on the
    CPU, 0.2 downloads; submits 30.0 -> 23.2 a frame (the 8.9 CLUT waits
    gone; 7 CPU draws, 1 capture and 15 early submits remain), pages
    downloaded 271 -> 256, the CLUT kernel 0.54 ms of GPU a frame; state
    hash 77edf67d4cfa2d81. `tools/bench/ab_pinned.ps1 -Gs "--gs gpu"`
    against #120's exe (median of 3, 600 frames): God of War II 16.41 ->
    16.54 fps, KH2 24.83 -> 26.14. The waits were short; the emulation
    thread's recording (binning, self_order_ok) is the larger cost.
    (d) `tools/remote/remote.sh <target> [MAKE ARGS]` runs a make target
    on a remote build VM (40 vCPU with AVX-512, up to
    120 GB): it sends git's view of the working tree (uncommitted changes
    included, build/, runs/ and roms/ never) over ssh + tar, only what
    changed since the last sync, runs `docker compose run --rm build make`
    under a lock shared with the VM's other heavy builds, streams the log
    and copies back what the run wrote under runs/. `--roms` sends the
    ROMs once, over the LAN only. `make quick` at 16 jobs on the development PC's 63 GB
    was killed for memory; on the VM it passed in ~45 minutes from a cold
    ccache, and its quick ledger matched (16/16): the first cross-host
    check, Xeon (Intel AVX-512) against the 9950X3D. The RTX `--gs gpu`
    ledger, Windows timing and signing stay on this box.
    ledger: unchanged.

122. **M12: the emulation thread's recording for `--gs gpu` - where it
    goes, self_order_ok memoized, binning by tile-row runs, host-built
    bins and records** (after #121).
    (a) Measurement. `bench --phases` splits the old `gpu_record` into
    `gpu_bin` (flush_draws), `gpu_selforder` (self_order_ok) and the
    rest, and `gpu_wait_ring` (a submit waiting for its ring slot) from
    `gpu_wait` (a full wait, flush). `--gs-stats` prints a recording line:
    box tiles, self-sampling prims, memo hits and pixels walked.
    `ps2emu gpu` also times an empty submit+wait: 45 us median on the
    RTX 5060 Ti. Finding: `--phases` must not run pinned to one logical
    CPU. The sampler thread then runs only when the emulation thread
    blocks, so blocking waits are over-counted: pinned to CPU 4, God of
    War II showed `gpu_wait` 32%; spinning on the fence instead moved
    that to 8% with fps unchanged, and on two cores (mask 0x50) it is
    7%. Profiles use two cores; timed runs stay pinned and without
    `--phases`. On two cores (God of War II / KH2, #121's code): vu
    37.7 / 31.0%, gpu_bin 9.4 / 1.6, gpu_selforder 6.4 / 5.5,
    gpu_record 5.1 / 9.2, gpu_cpu 7.4 / 11.6, gpu_wait 6.7 / 2.3,
    gpu_capture 5.6 / 4.5.
    (b) self_order_ok's result depends only on the prim's registers and
    vertices: coverage, the frame/Z/texture addressing (each Swz is its
    table pointer and scalars), the CLAMP wraps, bilinear, SCANMSK and
    whether frame and Z are written, never on GS memory. It is memoized
    on exactly those values, direct mapped (512 slots) by a hash with the
    key compared in full, the first-writer table kept with a pass; a
    derived cache, never saved. The check build re-walks every memo
    answer and asserts it equals the stored one; the self-sampling `GPU
    GS:` case now repeats 30% of its prims (new colours and Z) and
    requires memo hits. God of War II's post effects repeat every frame:
    pixels walked 607k -> 72k a frame, all 43 self-sampling prims hit;
    KH2 289k -> 1k. 64 slots hit only 20 of God of War II's (its double
    buffers alternate the frame base, so two frames' prims are live).
    (c) Binning. For one tile row a triangle's TriCull test is monotone in
    tx per edge (the clipped best corner is min(x1, 8 tx + 7) for a > 0,
    max(x0, 8 tx) for a < 0), so the tiles passing all three edges are
    one run, found by a binary search per edge: exactly the tiles the
    per-tile test passes (the check build compares them tile by tile).
    One pass records (tile, record) hits in kick order and the counting
    sort scatters those, so no tile is tested twice. The tile headers and
    index are built in host memory and copied to `bins_` in one memcpy,
    the draw record likewise (it was a memset and ~60 scattered stores
    into write-combined device memory, #120), and the snapshot and
    download page copies are one vkCmdCopyBuffer each, runs of pages as
    one region.
    Findings (`tools/bench/ab_pinned.ps1 -Gs "--gs gpu"` against #121's
    exe, median of 3, 600 frames, state hashes identical): God of War II
    16.07 -> 18.21 fps, KH2 26.01 -> 27.83. On two cores God of War II's
    gpu_bin 9.4 -> 3.1%, gpu_selforder 6.4 -> 0.4%. Still on the
    emulation thread: CPU-mirror draws (gpu_cpu 9 / 12%), captures (~5%),
    record building (~6%) and full waits (~6% / 2%). RTX 5060 Ti quick
    ledger with `--jit --gs gpu`: 16/16 identical.
    ledger: unchanged.

123. **M12 G3 (part 4): CRTC captures on the GPU, read back up to
    kCaptureLag frames later** (after #122).
    (a) `Crtc::layout` is what `readback` computes from the privileged
    registers alone: the frame size, the merge (BGCOLOR, SLBG, MMOD, ALP),
    each circuit's source (PSM, DBX/DBY, Swz) and, per output column and
    line, each circuit's source column and row (kOff where it does not
    cover; FIELD and interlaced FRAME rows applied). `readback` is now
    that plus its per-pixel loop, with the same results (every regress
    checkpoint and golden). `capture.comp` is the same loop over the same
    tables, integer for integer: one invocation a pixel, the CT32 / CT24 /
    CT16 / CT16S fetch through gs_mem.glsl, the blend, alpha forced to
    0xFF.
    (b) GpuGs::capture records the open transfer and batch, uploads the
    mirror's newer shown pages, writes the tables into its slot's region
    of a host-visible, host-cached buffer (1M words a slot: a 1024 x 1000
    frame), dispatches the kernel and submits without waiting. The frame
    is read back when take_capture finds the slot done (vkGetFenceStatus),
    when wait_capture waits for it, or at the latest in reset_slot before
    the slot is recorded again. Machine already collects captures up to
    kCaptureLag frames late in issue order (#93's GS thread does the
    same), so nothing else changes. A frame too large for a region is
    captured on the CPU as before. gpu::Context gained `slot_done`, a
    public `wait_slot` and a `cached` preference for host buffers the CPU
    reads back; `readback_` (page downloads) now uses it too.
    (c) The `GPU GS:` capture case: 3 seeds x 120 captures of random
    display registers (one or both circuits, every merge, FIELD / FRAME
    interlace and both fields, magnification, valid and invalid display
    formats, 5% too large for a region) between random prims and
    transfers, collected as Machine does, every frame equal to
    `Crtc::readback` of the synchronous GS's memory.
    Findings: `make regress` with `--jit --gs gpu` on the RTX 5060 Ti, all
    31 dirs, every checkpoint matched. The capture kernel takes 0.16 ms of
    GPU a frame; gpu_capture on the emulation thread ~5% -> 0.0%.
    `tools/bench/ab_pinned.ps1 -Gs "--gs gpu"` against #122's exe (median
    of 3, 600 frames, state hashes identical): God of War II 19.57 ->
    21.87 fps, KH2 28.00 -> 33.44 (#122's exe ran ~1.4 fps faster than in
    its own A/B: host drift; the alternating pairs are what compare).
    RTX 5060 Ti quick ledger with `--jit --gs gpu`: 16/16 identical.
    ledger: unchanged.

124. **M12 G3 (part 5): self-sampling prims whose pixels read their own
    writes, drawn on the GPU in levels (draw_wave.comp); a ring of 6**
    (after #123).
    (a) What they were (a temporary dump, God of War II from the 1200
    state and KH2 from 8200): God of War II's 7 CPU draws a frame were 32 x
    256 bilinear sprites over their own CT24 frame with u = 256 x, v =
    256 y (fu = fv = 128): a recursive box blur, each pixel the average of
    its left, upper-left, upper and own pixels; plus 4 sprites refused
    before the order check by the classes of their conservative footprint.
    KH2's were 256 x 208 in-place rescales, taps 1-6 rows up or 1-6
    pixels left.
    (b) `self_order_walk` (#118, #122) now also (1) skips bilinear taps
    whose weight is 0 (fu or fv 0: they add exactly 0, and their class
    note comes from the snapshot and the first-writer table, never from
    the word); (2) collects the pages the taps exactly read (zero-weight
    taps too: each notes its page's class), which replace the footprint in
    the snapshot's class rule; (3) decides which of three schedules - rows
    (level dy), columns (dx), anti-diagonals (dx + dy) - give every read
    the CPU's value: each frame / Z word's writers must have strictly
    rising levels in CPU order, and a texel word read at order k, level d
    with first and last writers f <= l needs level(f) > d when k < f,
    level(l) < d when k > l, is its own word when k = f or l, and fails
    when f < k < l. The memo (#122) keeps the schedules, the pages read and
    the first-writer table with each answer.
    (c) `draw.comp`'s per-pixel code moved unchanged into `draw_px.glsl`;
    `draw_wave.comp` (256 invocations, one workgroup a prim) walks the
    chosen schedule's levels with `memoryBarrierBuffer(); barrier()`
    between them, `vram` and `page_class` declared coherent there
    (`GS_MEM_QUAL`). Texels are read live. Their classes come either from
    a copy of the class block taken just before the prim plus the
    first-writer table (`DR_SNAP` 2) when no test stops a pixel's writes,
    or, otherwise, only when no page read can hold a class that notes
    anything (`DR_NOCROSS`, proven on the pages read). The prim runs alone
    after the open batch; the schedule with the fewest 256-pixel steps
    is chosen. A device under 256 invocations a workgroup keeps these
    prims on the CPU.
    (d) `sure` is per buffer: an alpha failure still writes the frame with
    AFAIL FB_ONLY / RGB_ONLY and Z with ZB_ONLY (Pipe::tail), so God of War
    II's blur (ATST NEVER, FB_ONLY) gets the first-writer table.
    (e) The waves are a serial burst on the GPU (God of War II: 8 a frame,
    2,296 level steps, 8.4 ms of GPU): with 3 ring slots the emulation
    thread waited for them (gpu_wait_ring 1% -> 19%, God of War II 21.5 ->
    19.6 fps). `gpu::Context::kSlots` 3 -> 6 lets it run ahead (ring
    waits 2.8%); ~130 MB of BAR and ~120 MB of host memory.
    (f) The `GPU GS:` wave case: 4 seeds x 160 prims over their own CT32 /
    CT24 / CT16 frame - blur taps, vertical and horizontal shrinks, and
    taps up-right plus right that no schedule takes - sprites and UV
    quads, with and without blending, alpha tests that do or do not stop
    writes; every schedule taken on every seed (rows 17-62, columns
    19-78, diagonals 11-42 a seed), CPU fallbacks 60-94, every step
    identical to the synchronous GS. The check build re-walks every memo
    answer, schedules and pages read included.
    Findings (`--gs-stats`, God of War II / KH2): CPU-mirror draws 11 ->
    0.1 / 3.5 -> 1.5 a frame (KH2's last one is the `rows` case),
    submits for CPU draws 7 -> 0 / 2 -> 1; waves 8 a frame (diagonals) /
    1.5 rows + 0.5 columns, 8.4 / 1.6 ms of GPU. On two cores God of War
    II's emulation thread is now ~82% emulation (vu 55%, ee 17%, events
    10%). `tools/bench/ab_pinned.ps1 -Gs "--gs gpu"` against #123's exe
    (median of 3, 600 frames, state hashes identical): God of War II 21.71
    -> 22.53 fps, KH2 33.04 -> 35.20 (an earlier build, before the
    DR_NOCROSS fix for table-less waves, measured 21.79 -> 23.13 and
    32.94 -> 35.66: within the host's spread). `make regress` with
    `--jit --gs gpu` on the RTX 5060 Ti: all 31 dirs, every checkpoint
    matched; RTX quick ledger with `--jit --gs gpu`: 16/16 identical.
    ledger: unchanged.

125. **M12 S4: VU1 / EE / IOP effects at their own clocks, then the DMA
    stall polls replaced by kicks; the ledger and 66 regress CRCs moved
    once** (2026-10-07: "Let's plan the next speed increase", the
    plan approved; #116(e)). Against #124.
    (a) The probe first (local, not committed): a stalled channel re-armed
    only by a kick (a 65,536-cycle retry), today's stamping. God of War II
    slices 23.4k -> 4.8k a frame, stall retries 19k -> 0; pinned A/B
    (median of 2) `--gs null` God of War II 29.7 -> 38.6 fps, KH2 49.5 ->
    65.7, `--gs gpu` 22.0 -> 26.6, 35.1 -> 42.2. Above #111's 5% bar, so
    the timing model below was built rather than the probe kept.
    (b) Events at their own time. `Scheduler::advance_to` dispatches each
    event with now = its own `at` (was the `t` of the advance_to) and
    leaves now() at `t`. While Machine runs a unit, now() is that unit's
    clock when it is ahead (`set_clock`: the EE core, the IOP core, VU0,
    VU1), so a DMA kick or first step, an IOP DMA or SIF step, an HLE
    alarm, a VU start is stamped when its producer made it, not at the
    slice start; `schedule_in` uses now() too. While the EE runs, an
    event it schedules before the slice target ends the slice after the
    current instruction (`set_horizon` -> `request_stop(SliceDone)`; the
    EE's cycle count is exact at every MMIO access: interpreter stretches
    are GPR-only, the JIT's slow paths store it).
    (c) VU1 runs ahead to the slice target before the EE
    (`Machine::vu1_ahead`), then the target is recomputed: the kick its
    program end or PATH1 release produces (vu_ended / gif_path_free ->
    Vif::resume -> kick) is an event at VU1's clock + 1, so the EE meets it
    on time instead of up to a slice late. VU1's INTC raises in that run
    (D/T bits, GS SIGNAL / FINISH from PATH1 data, the VIF1 I bit) become
    EventKind::IntcRaise events at its clock (`Intc::set_defer`, bound in
    Machine::reset). VU1 depends on the EE only through DMA (events, in
    order), COP2 (which syncs it) and register touches: `--vu-sync-stats`
    counts none while VU1 is busy in God of War II (gspriv 11, dmastart 2
    a frame, all with VU1 idle). VU0 still lags the EE. With a scheduler
    an idle VU keeps the clock its program ended at and start() moves it
    up to the starter's time (was: idle units followed run_to's target).
    No save-state field changed (the transient clock and horizon are
    never saved; an IntcRaise event pending at a save is an ordinary
    event).
    (d) The polls. A stalled VIF0, VIF1 (towards the VIF) or GIF channel,
    or an MFIFO drain on an empty ring, now waits for its kick;
    kDmaStallBackstop (65,536 cycles) retries only to catch a lost one,
    which logs `STUB ee.dmac lost wake` and counts in `--vu-sync-stats`.
    Other stalls (toIPU, SIF1, VIF1 DIR=0 pulls, D_ENABLER.CPND) keep
    kDmaStallPoll. Wakers added: a VIF FBRST.RST, and an ERR write that
    ends a stall, kick the channel; the GIF's state hook (bit 0 of
    notify_mask_, delivered after the path notifications) re-checks
    VIF1's wait at a packet end, a PATH3 IMAGE tag's end, the PATH3 FIFO
    emptying and CTRL / MODE / MSKPATH3 writes. The backstop found the
    one that was missing: VIF1 held on DIRECTHL waits for PATH3's IMAGE
    data to end, which no path notification reported unless a path had
    been refused (Gran Turismo 3, once a frame; the 128-cycle poll had
    hidden it). No regress dir logs a lost wake.
    (e) Every regress dir replayed with #124's exe and this one, every
    checkpoint PNG dumped and compared (runs/m12/s4/): 66 of ~280
    checkpoints moved. Each moved frame was looked at beside the old one
    and against its note. All but four show the same scene with
    animation, particles or a fade at a slightly different phase (Persona 3 FES's T1
    title loses a half-drawn white block the old frame had); Midnight
    Club 3's second T2 frame (7560) is the same drive to the garage with a
    pickup crossing in front (its note updated). Final Fantasy X-2's
    second battle now lasts until ~24060 (its stick-up at 23850 fell
    inside it): its script gets two events after frame 24000 (stick up
    24250-24340, the history before unchanged), its 22740 checkpoint moves
    to 22800 (the first field view now starts a little later) and its T2
    pair 23840 / 23925 to 24240 / 24325, the same scenes as their notes;
    the ledger row moves to 24325. Every tier holds. The CRCs are
    recorded from replays from boot with `--jit --gs-threads 2`; the plain
    interpreter gives the same CRC at FFX-2's new frame.
    (f) The ledger: all 23 rows re-recorded on the Windows exe (plain
    interpreter); `make quick` on the build VM (Linux, `--jit --gs-threads
    2`) 16/16 identical, regress 21/21; full `make ledger` (plain, Linux)
    23/23 there; full regress (`--jit --gs-threads 2`, Windows exe) 29/29. Unit tests: the scheduler
    (own-time dispatch, producer clocks, the horizon), the VU start clock,
    a deferred INTC raise, kick-driven VIF / GIF stalls with the lost-wake
    backstop (the 128-cycle test moved to toIPU), the GIF state hook.
    Findings (pinned A/B against #124's exe, median of 3, 600 frames; the
    host ran slower tonight than in #124's runs, both exes alike):
    `--gs gpu` God of War II 18.03 -> 22.37 fps (+24%), KH2 29.44 ->
    33.88 (+15%); `--gs null` God of War II 24.81 -> 34.50 (+39%), KH2
    45.60 -> 61.47 (+35%). `--vu-sync-stats` (God of War II): slices 23.4k
    -> 5.3k a frame, DMA steps 22.4k -> 3.3k, events 4.0 -> 2.9 ms and EE
    9.7 -> 6.6 ms a frame.
    ledger: DECISIONS #125 (all 23 rows; FFX-2's row 23925 -> 24325).

126. **M12 S5 (part 1): VU1 JIT blocks chained, and the Generic lower ops
    run inside them** (2026-10-07: "keep working towards the speed
    improvements"; #116(b)'s order: chaining before the code-size rewrite).
    (a) Measured after #125 (God of War II, `--gs null`, 600 frames):
    `--phases` on two cores, vu 71% of the emulation thread, ee 18%,
    events 9%. A temporary rdtsc probe in Vu::run_to (not kept): 69% of
    VU1's time in JIT blocks (~188 cycles a block of ~5.7 pairs, the
    lookup / prologue / verify / epilogue a fair part of it), 15% in
    interpreter steps (66k pairs a frame at ~257 cycles: FDIV, WAITQ, the
    EFU ops, XTOP / XITOP - each also ended its block), the rest run_to's
    loop.
    (b) Generic lower ops in blocks: every Generic lower but XGKICK (it can
    stall the unit on PATH1) and the branch opcodes runs through
    `Vu::jit_lower_pre` (exec_lower and the FDIV / EFU / WAIT stall, the
    clock reloaded after it) before the upper op and `Vu::jit_lower_post`
    (the integer-branch bookkeeping and commit_lower) after it: exactly
    step_body<Lo::Generic>'s order. God of War II's pairs run outside the
    JIT 45k -> 1.7k a frame (XGKICK only). Alone: KH2 56.4 -> 60.2 fps,
    God of War II 32.1 -> 32.4 (its FDIV cost is exec_lower's own generic
    path, not the step around it).
    (c) Chaining: a block that runs to its end jumps to the chain entry
    (after the shared prologue, at verify on entry) of the block compiled
    for the new pc (`VuJit::chain_`, by pc, the most recently run way)
    when run_to would run one there - running, clock < t, no branch or
    end pending (an XGKICK stall cannot start inside a block). The chained
    block still verifies itself; a stale one returns kRan (a pair
    boundary) for VuJit::run to dispatch. 98% of God of War II's block
    entries are now chains (115.9 M chained, 1.9 M from run_to in 300
    frames). RSI (the verify base) is reloaded before the jump: it is
    caller-saved on SysV, which the random lockstep test caught at once.
    (d) Bit-identical: the JIT lockstep tests (random programs rewritten
    between slices, short slices, the counted loop - which now also checks
    blocks were chained), the bench state hashes, `make quick` on
    the build VM.
    Findings (pinned A/B against #125's exe, median of 3, 600 frames,
    state hashes identical): `--gs null` God of War II 35.19 -> 38.13 fps
    (+8.4%), KH2 63.30 -> 67.32 (+6.4%); `--gs gpu` God of War II 24.84 ->
    25.95 (+4.5%), KH2 40.45 -> 39.74 (one round of three at 33.5 with a
    3.7 low1: host noise; the other two level). Next in S5: FDIV / SQRT /
    RSQRT computed directly instead of through exec_lower's generic path,
    then the per-pair bookkeeping (the research report's ideas 1-3).
    Measured and not kept (bit-identical, under the bar): exec_fdiv without
    its copy of the register file (God of War II 38.24 -> 39.09, KH2 67.82
    -> 66.37, noise); the JIT calling land_pending only when a Q / P is due
    (37.94 -> 38.80, KH2 lower). #125's full regress on the build VM: 26/29
    dirs matched, the three longest (FFX-2, Beyond Good & Evil, Viewtiful
    Joe) stopped at regress_par's 3,600 s timeout (the VM runs ~2.6x
    slower than the host); all 29 had matched on the Windows exe.
    ledger: unchanged.

127. **M12 S5 (part 2): FTOI / ITOF / ABS / CLIP and the Q-form FMAC ops
    inline in VU1 JIT blocks** (after #126).
    (a) After #126, `--jit-stats` (God of War II, `--gs null`): of the
    upper ops that still went through a handler call (~440k a frame) about
    95% were CLIP (100k a frame), ITOF0/4/12/15 (160k), FTOI0/4/12/15 (85k)
    and MULq (70k). Their handlers are already tight SIMD (vu_ops_upper.cpp,
    M9 wave 2c); the cost was the call protocol around them (the clock
    flush, the UpperOut stores and reads, the indirect call, the fields
    decoded from the word at run time).
    (b) fmac_emit.cpp emits those handlers instruction for instruction:
    `emit_ftoi` (exponent-0 lanes 0, e + shift > 157 saturating by sign,
    the rest scaled by an exponent add and truncated with vcvttps2dq),
    `emit_itof` (vcvtdq2ps {rz-sae}, the exponent lowered by shift, 0 kept
    +0; AVX-512 hosts only, as the handler), `emit_abs`, `emit_clip` (the
    sign-magnitude compare keys of fs.xyz against +-|ft.w|, six bits
    spread into the clip register, which marks the flags changed) and
    `emit_dest_store`; the constant table gains FTOI's thresholds and the
    exponent steps. They are exact for every input (no cold path) and use
    xmm0-xmm5 only (xmm6-15 are callee-saved on Win64). The JIT writes
    vf_ready for ft as mark_written does. The emitter gains vcvttps2dq and
    vcvtdq2ps_rz.
    (c) The Q-operand FMAC forms (MULq, ADDq, MADDq, SUBq, MSUBq and the A
    forms) join the inline FMAC path: the operand is Vu::q_visible()
    computed inline from the clock register. (At the upper op a due Q has
    always landed already - the pair lands it first, and a Generic stall
    lands again - so the visible Q is r.q there; the exact rule is kept.)
    (d) A new lockstep test runs every FTOI / ITOF shift, ABS, CLIP twice,
    vf0 targets, full and partial dests, and a DIV followed by Q forms
    while it is pending and after it lands, on FMAC edge floats, exponents
    140-160 and edge integers, 4,000 times against the generic decoder.
    Mutation checks: a wrong FTOI0 threshold fails it at iteration 3, the
    pending Q read where r.q is meant fails it at iteration 2.
    Findings (God of War II): handler upper calls 131 M -> 6.8 M in 300
    frames (MAX / MINI the rest); code 638 -> 646 bytes a pair. Pinned A/B
    against #126's exe, median of 5, 600 frames, `--gs null`, state
    hashes identical: God of War II 40.10 -> 42.48 fps (+5.9%), KH2 72.42
    -> 75.20 (+3.8%) (two rounds of five were host outliers, 34.2 and
    63.9 with low1s of 5.7 and 20.4). The FTOI / ITOF / ABS / CLIP part
    alone measured +3.4% / +4.3% (median of 3).
    ledger: unchanged.

128. **M12 S5 (part 3): the VU1 helper path and per-pair bookkeeping**
    (after #127).
    (a) A Windows `bench --pc-sample FILE` (pc_sample.cpp: a sampler thread
    suspends the emulation thread every ~100 us of wall time and records
    its RIP and phase; `tools/bench/pcsym.py` maps the RVAs to functions
    with `nm`). The Linux sampler's profile in Docker was not usable for
    VU work (it ran the handlers the Windows host inlines). God of War II,
    `--jit --gs null`, two cores (mask 0x50), 160k samples: VU 69% of the
    thread, of it the VU1 JIT code 45%, the FDIV / EFU helper path ~11%
    (`exec_special` alone 3.8%, `h_land` + `land_pending` 1.8%), GIF PATH1
    packet parsing ~8% (`Gif::push_packets`, `xgkick_continue`,
    `Gs::write_reg`), VIF unpack ~5% (in events). `bench` also prints
    `vu0_mpairs` now: God of War II runs no VU0 microprograms.
    (b) What changed, every piece bit-identical:
    - `exec_fdiv` computes Q and its I / D bits without a copy of the whole
      register file (`fdiv_*_value` in vu_alu); RNEXT / RGET / RINIT /
      RXOR likewise (`r*_value`). That copy was most of `exec_special`.
    - The JIT calls `h_land` only when a pending Q or P is due
      (q_active and clock >= q_ready, or the same for P), the condition
      `land_pending(false)` tests. Before, every pair called it while an
      FDIV / EFU result was in flight.
    - The EFU's `top_bit` uses countl_zero instead of a shift loop, and its
      `isqrt` is seeded by the host double square root and corrected by
      two integer loops to the exact floor. The host double never reaches
      guest state: the integer result is proven by the loops.
    - Only a block's last pair stores a static pc; an exit before pair i
      goes through pair i's stub, which stores pc i and pairs_ (pairs_ is
      added once per block). Helper calls (the XGKICK transfer, Generic
      lowers) store the pc first, so their hooks see the unit at the pair.
    - `emit_fmac_store` builds MAC and the current status bits from a
      12-bit index (lane c's Z / S / U at bits 3c..3c+2, lanes outside dest
      masked) into a 4,096-entry table (MAC | cur << 16) instead of three
      sign masks and setcc chains. The emitter gains vpsllvd.
    (c) Tests: a frozen copy of the bit-loop top_bit / isqrt / make_biased
    / rcp / sqrt_abs is the oracle for ESQRT / ERSQRT / ERCPR over every
    exponent and sign, 1,031 mantissas each. Mutation checks: top_bit off
    by one fails 11 rows; an isqrt error of 64 does not fail it, because
    the root carries ~45 bits and the result keeps 24 (any error that
    changes a result is caught). The JIT lockstep tests cover the exit
    stubs, the land condition and the table store (a table with Z and S
    swapped fails 6 cases, measured when the store was written).
    Findings (pinned A/B against #127's exe, median of 5, 600 frames,
    `--gs null`, state hashes identical, every round faster): God of War II
    42.36 -> 46.12 fps (+8.9%), KH2 74.92 -> 81.53 (+8.8%); `--gs gpu`
    (median of 3) God of War II 28.69 -> 29.74 (+3.7%), KH2 47.09 -> 48.28
    (+2.5%). On their own each piece measured under the bar, so none was
    kept alone: the copy-free FDIV and the due-only land call were already
    measured in #126 (noise there); with the EFU arithmetic they gave
    +3.8% / +3.1% (median of 5); the lazy pc stores +1.5% / +1.5% and the
    table store +1.8% / +1.2% (median of 5). Measured and not kept: a
    probe with all VU1 flag work removed (not exact) bounds the flag
    store and ring push at +10% / +18%; eliding dead flag writes was
    dropped, because every pair can exit the block (the run target) and
    the ring is saved state. After this: the JIT code is ~47% of the
    thread, GIF PATH1 parsing ~8%, VIF unpack ~5%, the EE's COP2 macro
    ops through interpreter helpers ~3.5%.
    ledger: unchanged.

129. **M12 S5 (part 4): VU1 JIT code density and the unmasked VIF
    UNPACK loop** (after #128).
    (a) AMDuProfPcm's top-down split of God of War II (`--jit --gs null`,
    pinned to CPU 4) after #128: IPC 3.3, frontend bound 39% of slots
    (latency 21%, bandwidth 18%), backend 17%, retiring 39%. A dump of the
    hottest VU1 blocks (one per sampled RIP, `--pc-sample`) showed ~850
    bytes a pair, about 200 of them cold paths inline. The emulation
    thread was starved for instructions, not for data.
    (b) VU1 JIT, every change bit-identical:
    - Cold paths out of line: the XGKICK transfer call, the Q / P land
      call and the inline FMAC's handler fallback are emitted after the
      block's exit stubs (`Compiler::cold_`); the hot stream keeps a
      compare and a jump. The handler call is `Compiler::upper_call`.
    - The flag-ring push is one subroutine per block, called by every
      pair that changed flags (the emitter gains call rel32 to a label).
    - Full-dest LQ / LQI / LQD / SQ / SQI / SQD / MOVE move 16 bytes at
      once (AVX hosts) instead of four 32-bit loads and stores.
    - ialu_valid's store of 0 is skipped when an earlier pair of the block
      stored it and nothing since could set it (only IAlu and the
      Generic-lower helper do).
    - The FMAC lane-safety checks use |e2 - e3| (vpabsd), min (vpminsd:
      either exponent 0) and max (vpmaxsd: either > 253 / == 255), equal
      on exponents 0..255, 4 instructions fewer for ADD and 2 for MUL (a
      MADD has both). Mutation check: letting exponent 254-255 lanes take
      the fast path fails 5 VU cases.
    After them the same split: IPC 3.6, frontend bound 33.5%. Alone this
    part measured +3.0% / +3.4% (median of 9).
    (c) Vif::unpack_vectors runs an unmasked MODE 0 UNPACK without
    filling (most of them) in `unpack_plain<VN, VL>`: one specialised
    loop per format that decodes a vector and writes it whole, with the
    counters in locals; masked, MODE 1-3, filling writes and the invalid
    -5 formats keep the generic per-lane loop. `Vif::set_unpack_plain`
    turns it off for a new test that runs 80 random streams (every
    format, mask, mode and cycle, random push splits) both ways and
    compares the VIF state and VU1 memory (V3 writing 1 to w fails it).
    Alone: God of War II +3.7%, KH2 level (KH2 unpacks little).
    Findings (pinned A/B against #128's exe, median of 9, 600 frames,
    `--gs null`, state hashes identical): God of War II 44.39 -> 48.41 fps
    (+9.1%), KH2 77.80 -> 83.10 (+6.8%); `--gs gpu` (median of 3) 28.61 ->
    30.07 (+5.1%), 47.08 -> 49.32 (+4.8%). Measured and not kept: status
    and flag_head held in edi / esi inside a block (+1.7% / -0.8%: the
    store-forwarded read-modify-writes are not the bound); MXCSR.DAZ for
    blocks in place of the FMAC sanitize (God of War II 45.8 -> 43.1, KH2
    81.2 -> 70.8: ldmxcsr around every helper call). Also measured: the
    XGKICK transfer calls the C++ side ~128k times a frame (1.3 quadwords
    each, PATH1 paced at 2 cycles a quadword); batching them is not exact,
    because the transfer reads VU data memory at each quadword's push
    time and a VU1 store can land in the part not yet sent.
    ledger: unchanged.

130. **M12 G3 (part 6): consecutive wave prims drawn as one group** (after
    #129).
    (a) `--phases` on two cores and `--gs-stats` with `--gs gpu` (God of
    War II, #129's exe): the GS side was ~32% of the emulation thread
    (gpu_wait_ring 13%, recording 10%, binning 6%); on the GPU, 14 ms a
    frame, of it the waves 8.2 ms in 2,296 level steps. A temporary log
    showed what they are: every frame, eight consecutive prims, 32 x 256
    strips side by side across one CT24 buffer (x = 0, 32, ..., 224), each
    reading its own buffer (the blur of #124), each drawn alone on
    anti-diagonals - 287 levels of at most 32 pixels in a 256-invocation
    workgroup. A probe that skipped the wave dispatches (wrong image,
    timing only) put the ceiling at about +15%.
    (b) GpuGs keeps an open group of wave prims instead of dispatching
    each: consecutive prims with one frame, Z and texture buffer (so all
    their writes to a page leave one class) and disjoint boxes, either all
    `sure` - one first-writer table for the group, each page's first
    writing member with its class and its order run on past the members
    before it (DR_KBASE, a new record word; draw_px.glsl adds it to its
    pixel order), the classes copied once before the group - or all
    without a table (DR_NOCROSS, as #124). `group_walk` is
    self_order_walk's schedule conditions over the members as one
    sequence in CPU order: orders run on from member to member, a pixel's
    level is y, x or x + y on the buffer (each member's own levels shifted
    by a constant, so a lone member gives its #124 answer). A prim joins
    when its buffers match, its box meets none of the members', the group
    stays within 16 members and 2^18 box pixels (a walk's cost bound), and
    a schedule still stands for all of it; memoized by the members'
    self_order_ok keys in order (the check build re-walks every hit). Any
    other prim, and flush_draws (so every image, copy, CLUT load,
    download, capture and submit), dispatches the group first: while a
    group is open the batch is empty and batch_w_ / batch_r_ hold its
    pages, so the existing conditional flushes see it.
    (c) draw_wave.comp takes up to 16 records: levels run over the
    members' union box, and each pixel is drawn by the member whose box
    holds it.
    (d) Test: runs of 2-11 strips side by side or stacked, random widths,
    the blur / shrink / up-right taps, CT32 / CT24 / CT16, alpha tests
    that always or may not write, overlapping prims and plain draws that
    close a group; every step identical to the synchronous GS on lavapipe
    (4 seeds: 284 prims joined, 117 wave dispatches). Mutation checks:
    group_walk accepting every read fails it (GS memory differs), the
    group table without the members' order offsets fails 16 checks.
    Findings: God of War II's waves 8 dispatches / 2,296 steps / 8.85 ms
    of GPU a frame -> 1 / 511 / 2.13 ms, the state hash and the frame CRC
    at 1800 identical; KH2 forms no group (its waves are single rows and
    columns). Pinned A/B with `--gs gpu` against #129's exe (median of 5,
    600 frames, state hashes identical): God of War II 30.52 -> 32.25 fps
    (+5.7%), KH2 50.75 -> 49.29 (inside its spread: no group, and the
    same work). The self_order_ok memo's pixels walked vary from run to
    run (974 / 7,608 / 30,826 a frame for one KH2 exe): its key holds the
    swizzle tables' addresses, which ASLR moves, so which keys share a
    direct-mapped slot changes; emulation and state hashes do not.
    Every regress dir replayed with `--jit --gs gpu` on the RTX 5060 Ti:
    29/29, 203/203 checkpoints matched.
    `make quick` on the build VM: tests 100%, ledger 16/16, regress 21/21.
    (e) S5's stage close (#111: CPU / JIT changes), on the build VM at
    #129: full `make ledger` 23/23 identical (Re:CoM, Viewtiful Joe, FFX-2
    and Beyond Good & Evil included); full `make regress` (16 jobs, the
    new REGRESS_TIMEOUT 10,800 s; the Makefile default stays 3,600)
    29/29 dirs matched. Its summary was lost when the run's monitor
    was stopped for low host memory, so the record is pieced together:
    the 8 dirs past 10,000 frames from their logs on the VM (90/90
    checkpoints), 5 more seen matched in the container's log (39/39), and
    the 16 short dirs, whose logs the next quick overwrote, by the two
    quick runs that replay them in full (21/21 each).
    ledger: unchanged.

131. **M12 G5 (part 4a): a GS->host download with `--gs gpu` brings
    down only the pages it reads** (after #130).
    (a) Measurement. `--phases` on two cores and `--gs-stats` with
    `--gs gpu` at #130 (`runs/m12/prof/`): God of War II 37.6 fps, the GPU
    busy ~8 ms of a 26.6 ms frame, the GS side ~25% of the emulation
    thread (gpu_record 12.4%, gpu_bin 6.8%, gpu_wait_ring 1.4%, down from
    13% before #130); KH2 51.7 fps, the GS side ~39% (gpu_record 16.4%,
    gpu_wait 7.5%, gpu_cpu 6.6%) and ~268 pages down and up a frame. A new
    `--gs-stats` line splits pages_down by cause: in KH2, 240 a frame came
    from sync() and 28 from its one CPU-mirror draw. The sync is
    Gs::image_read's: KH2 reads 0.4 KB back from GS memory every other
    frame, and sync() downloaded every page newer on the GPU, then marked
    every page stale there (cpu_only_.all(), for a state load or reset),
    so each came back up when next touched.
    (b) GsBackend::sync_read(pages, tag): a local->host transfer is about
    to read `pages` (its source rectangle through add_rect_wrap, as
    image() does); it returns when their words are final for every
    command so far. The default is sync(), so GsThread and GsNull are
    unchanged. GpuGs::sync_read is to_cpu(pages): the open batch or wave
    group is recorded first if it touches them, only the ones newer on
    the GPU come down, and nothing is marked stale (a read changes no
    memory). The CLUT, page classes and draw counters stay where they are
    until the next sync(), which every Machine-level reader (state_hash,
    save states, a run's end) still calls. KH2: pages down 267.9 -> 29.8 a
    frame, up 268.5 -> 29.3; state hash and the frame CRC at 8800 the
    same.
    (c) KH2's CPU draw is real order. The draw is a bilinear in-place
    rescale sprite, box x 1..256 or 2..257 on a 256-wide CT24 buffer
    (FBW 4), with TBW 4 too: its last columns spill into the next page row
    (rows_disjoint fails). The walk numbers memory words, so the prim was
    tried in levels (rows-aliasing self prims allowed in draw_wave.comp
    alone, never from a snapshot or in a group), along with a tighter rule
    for f < k < l: a word with only those two writers reads f's value when
    level(f) < d < level(l). Still no schedule stood. Pixel (1, 32) reads
    texel (0, 32), whose word pixel (256, 0) wrote through the alias. Only
    rows order that, and rows fails on each pixel's left tap. A level of
    dx + 8 dy would hold, at ~1,900 barrier levels, about what the CPU
    draw costs. Not kept; the draw stays on the CPU, and its download is
    already its exact 28 pages (blocker B4).
    (d) Test: `GPU GS: a local->host download brings down only the pages
    it reads`, 24 rounds of sprites (batches left open or submitted)
    and downloads over the drawn frame or pages no draw writes, each
    compared with the synchronous GS. Each round asserts pages_down grows
    by at most the region's pages, and that drawing again over GPU pages
    uploads nothing. Mutation checks: sync_read doing nothing fails 18
    assertions (stale bytes), sync_read as sync() fails 48 (pages
    re-uploaded).
    Pinned A/B with `--gs gpu` against #130's exe (median of 5, 600
    frames, state hashes identical): KH2 52.90 -> 54.52 fps (+3.1%), God
    of War II 36.40 -> 36.02 (no downloads: unchanged, its spread). The
    gpu_wait left in KH2 is the CPU draw's full wait.
    `make quick` on the build VM: tests 100%, ledger 16/16, regress 21/21.
    ledger: unchanged.

132. **M12 G5 (part 4b): the self_order_ok and group memos made stable and
    set associative** (after #131).
    (a) Finding: the same exe walked 20,334, then 45,721, then 202,445
    pixels a frame for self_order_ok on three runs of God of War II (300
    frames, `--gs gpu`; 34.9 / 33.7 / 33.1 fps), and gpu_selforder was
    1.2% of the emulation thread in one two-core profile and 5.6% in the
    next. #130 had seen the spread (its (d)): the keys held the swizzle
    tables' addresses, which ASLR moves. The hash was FNV-1a over whole
    words, so the set index saw little of the high bits. The tables were
    direct mapped, so the ~60 keys a frame repeats collided by birthday
    odds every frame.
    (b) The key drops the table pointer: GsMemory::swz takes it from psm,
    which the key holds. The hash multiplies and shifts each word in. Both
    memos are 4-way set associative with LRU (self_order_ok 128 x 4,
    groups 16 x 4), every key still compared in full. They remain derived
    state, never saved; the check build still re-walks every hit.
    Findings: 4,004 pixels walked a frame on every run (the warm-up
    included), 60.8 hits; gpu_selforder 0.1%. Pinned A/B with `--gs gpu`
    against #131's exe (median of 5): God of War II 35.92 -> 37.35 fps
    (+4.0%; its runs 34.7-36.4 -> 37.1-37.6), KH2 54.42 -> 54.43; state
    hashes identical.
    ledger: unchanged.

133. **M12 G5 (part 4b): recording and binning for `--gs gpu`, rebuilt
    where the profile points** (after #132).
    (a) Measurement. A Windows exe built with `-g` in its own tree
    (`cmake --preset win -B build/wing -DCMAKE_CXX_FLAGS_RELEASE='-O3
    -DNDEBUG -g'`), `bench --pc-sample` on two cores, and the samples
    mapped to lines by x86_64-w64-mingw32-addr2line in the win container
    (`runs/m12/prof/`). Up to 42% of gpu_record landed on one store or
    load after the per-prim copy of a 692-byte record into recs_, and
    moved to the next memory operation when the code around it changed.
    recs_ is write-combined device memory (#120): each copy filled the
    write-combining buffers and stalled the thread behind them.
    flush_draws spent 60% of its time in the per-row binary searches for
    triangle runs. A third of the rest of gpu_record was per-page loops:
    PageSet::each with classes_of, newer_on_gpu and the batch's
    page-to-buffer table.
    (b) Records are built in host memory (rec_host_, one slot's worth).
    submit() copies the slot's records to recs_ in one memcpy just before
    vkQueueSubmit: the GPU runs nothing earlier, and host-coherent writes
    before a submit are visible to it. Only the words the kernels read are
    written: the common ones, the prim type's, and the CLUT's when it has
    one (draw_px.glsl reads nothing else). DR_NOCROSS is now always
    written. The check build fills each record with 0xA5A5A5A5 first, so
    a read of an unwritten word shows in the GPU tests.
    (c) Binning solves each edge's end of the run directly: with a > 0
    the run starts at ceil((ceil((bias - ym) / a) - 7) / 8), and with
    a < 0 it ends at floor(floor((ym - bias) / -a) / 8), with x1 / x0
    checked as before. The check build's per-tile assertion (#122) holds
    it to the tiles tested before.
    (d) Page classes are a PageSet per class (a page in gpu_newer_ is in
    set c when it may hold class c). newer_on_gpu ORs words and touches the
    mirror's class only for pages new to the GPU; classes_within answers
    the nocross and quiet() proofs over a set at once. The open batch's
    page-to-buffer table is a short list of (buffer, pages): a page has
    one buffer, or the batch would have closed, so the clash test is a few
    meets. The check build keeps the per-page classes as before
    (gcls_ref_) and asserts both agree.
    (e) Not kept (pinned A/B, medians of 5-7): noting only the pages new
    to the batch in page_surf_ / newer_on_gpu (37.48 -> 37.12, 54.62 ->
    54.69; (d) replaced those loops); TriCull filled in place (the samples
    moved, gpu_record the same); a cache of decode_state on its exact
    inputs (99% hits once `bilinear`, its only input from the vertices,
    was recomputed per prim; 38.59 -> 38.39, 53.83 -> 54.25: decoding
    was ~1% of the thread).
    (f) Tests: every `GPU GS:` case on lavapipe. Mutation checks: (d)
    without resetting a fresh page's classes aborts on the shadow
    assertion; (b) without the unconditional DR_NOCROSS fails 6 cases
    (the poison); (c) with an off-by-one in the start aborts on the tile
    assertion.
    Findings (two cores, `--phases`, against #130): God of War II
    gpu_record 12.4 -> 7.1%, gpu_bin 6.8 -> 5.5%; KH2 gpu_record 16.4 ->
    9.1%, gpu_bin 2.7 -> 1.6%, gpu_selforder 3.0 -> 0.1%. Host-built
    records alone (A/B, median of 7): God of War II 33.79 -> 35.05 fps,
    KH2 51.94 -> 56.00. #132 and #133 together against #131's exe (median
    of 7, pinned, `--gs gpu`, state hashes identical): God of War II
    33.74 -> 38.19 fps (+13.2%), KH2 49.67 -> 52.95 (+6.6%); the host was
    noisy that hour (the same exes ran 3-4 fps apart between batches).
    `make quick` on the build VM: tests 100%, ledger 16/16, regress 21/21.
    ledger: unchanged.

134. **M12 S6 (part 1): the VU1 JIT's micro-memory epoch, one cold body a
    block, honest counters; GIF and sqrt per-call cuts** (after #133; the
    S6 go-ahead was the approval of the three-part plan of #131).
    (a) Counters. Without `--jit-stats` the bench printed `chained 0`
    (the count is code in every block, emitted only while the stats are
    on) and `blocks run` counted only run() entries. `chained` prints
    `n/a` without the stats; `blocks entered` names what it counts;
    `stale` counts only when a version existed at the pc. A fresh
    two-core `--pc-sample` with `--gs null` (`runs/m12/prof/pcs-*-c1n*`):
    God of War II VU 67.9% (JIT code 47.6%, PATH1 ~9%: push_packets 4.8,
    xgkick_continue 2.2, write_reg 2.1), EE 21.6% (JIT code 9.3%,
    ps2f::sqrt 1.1%, exec_cop1 1.0%, the VU0 macro FMAC ~3%); KH2 VU
    49.6%, EE 32.7%. 630 / 516 code bytes a pair.
    (b) Verify-on-entry replaced by an epoch. Every block began by
    comparing each of its pairs with micro memory (a 10-byte movabs, a
    cmp and a jcc a pair, 20-23 bytes, run on every entry, chained ones
    included). Now `Vu::micro_epoch_` (derived, never saved; a load and a
    reset bump it) is bumped by every writer of micro memory: VIF MPG;
    EE stores (VU1 micro memory's bus pages keep their host pointer for
    reads but lose PF_WRITE, so every store lands in write_slow, which
    writes it and calls the bus's vumem hook; the HLE Copy syscall uses
    the write-checked host_span_w and falls back to byte writes; an ELF
    load bumps after its segments; the sync probe's gate bumps); and the
    tests' loaders. A compiled version keeps a `VuJit::Slot` (its pairs'
    bytes and the epoch it was last checked at); the chain entry compares
    the unit's epoch with the slot's word (one movabs, a load, a cmp, a
    jcc a block) and run(), when they differ, compares the bytes in C++:
    the same bytes refresh the word, changed ones compile a new version,
    so an upload elsewhere in micro memory costs no recompile (a chained
    entry into a version with a stale word returns to run() once, which
    refreshes it: God of War II's block entries 1.93 M -> 2.10 M per 300
    frames, each a prologue). The check build keeps the per-pair compare
    after the epoch check and aborts on a writer that skipped
    `micro_written` (the shadow verify).
    (c) One XGKICK body and one Q / P landing body per block, called from
    a short stub per pair (a copy per pair before, ~135 bytes a pair); the
    stub keeps the "not due yet" test inline (a first version called the
    body for it and cost 7% on God of War II, where a transfer is active
    for most pairs). The flag table moved behind the FMAC constants, so
    the inline FMAC store addresses it from RBP without a movabs. VuRegs
    has acc, the scalars and vi before vf, and the register-file base is
    biased 128 bytes in, so those and vf0-vf9 take 8-bit displacements
    (VuRegs is saved field by field and stays 608 bytes without padding).
    (d) GIF: `push` calls flush_notify only when a notification is
    queued (it did nothing otherwise, but paid for finding out on every
    one-quadword PATH1 push); the IMAGE quadwords of a push go to the
    transfer in one call (the backends coalesce a transfer's chunks); the
    PACKED descriptors' registers are written through `write_reg_known`,
    without the address check. `ps2f::sqrt`'s isqrt is seeded by the host
    double and corrected to the exact floor, as the EFU's since #128 (the
    exact truncated root is checked over a sweep in ps2float_test; only
    the integer result reaches guest state).
    (e) Not kept (pinned medians of 5, hashes identical,
    runs/m12/s6/notkept.txt): the Vu run-state fields reordered from
    clock_ with RBX biased past them (the per-pair fields at 8-bit
    displacements): 7% slower on both games with the rest of (c); the
    VuRegs half alone was level, and with everything else on it was
    level on God of War II and ahead on KH2 (c6 / c7).
    Findings: God of War II code bytes a pair 630 -> 496. Pinned A/B
    against the exe before (#133's tree with (a)), median of 5, state
    hashes identical: `--gs null` God of War II 49.08 -> 53.18 fps
    (+8.4%), KH2 78.48 -> 84.79 (+8.0%); `--gs gpu` God of War II
    37.93 -> 41.02 fps (+8.1%), KH2 54.90 -> 59.41 (+8.2%). State hashes and frame CRCs identical on the
    software GS, `--gs-threads 6` and `--gs gpu` (300 frames, both
    games). Tests: the epoch (an upload elsewhere keeps the blocks, a
    rewrite recompiles), the bus's VU1 micro write path, sqrt's
    exactness. `make quick` on the build VM: tests 100%, ledger 16/16, regress 21/21.
    ledger: unchanged.

135. **M12 S6 (part 2): the EE JIT's COP2 FMAC macro ops, COP2 moves and
    COP1 moves emitted inline** (after #134).
    (a) Measurement (`bench --jit-stats`, 300 frames, `--gs null`): God of
    War II made 22.3 M COP2 body calls (the pre-decoded fmac_body of
    #104's helpers, through the C++ FMAC), 2.9 M cop2_sync calls and 19.6
    M light helper calls (MTC1 4.8 M, MFC1 1.5 M, MUL.S 1.5 M, C.LT / C.LE
    2.3 M, the rest MULT / MMI); KH2 22.5 M COP2 bodies, of them 2.4 M
    VNOP / VWAITQ (a call that does nothing), and 1.5 M slow LW helpers.
    The VU0 macro FMAC showed as ~3% of God of War II's thread and ~6% of
    KH2's (fmac_madd / mul / add and the avx512 kernels).
    (b) Compiler::inline_cop2, tried before the no-sync body: QMFC2 and
    QMTC2 as 16-byte moves (vf0 reads as (0, 0, 0, 1.0); QMTC2 to vf0 and
    QMFC2 into r0 emit nothing); VNOP and VWAITQ emit nothing (macro mode
    writes Q at once); the FMAC families (ADD / SUB / MUL / MADD / MSUB in
    the ft, bc, i and q forms, with or without ACC) through the VU1 JIT's
    emit_fmac_fast / emit_fmac_store on VU0's registers - the macro word
    carries the VU upper layout in its low 25 bits, so vu::fmac_form
    decodes it - with the constant table in rsi, and the body as a cold
    stub (kCop2Body: vzeroupper, the call, back) for an unsafe lane, as in
    the VU1 JIT. CFC2, CTC2, MAX / MINI and the rest keep their helpers.
    The sync logic of cop2_op is untouched: a run's first COP2 op still
    calls cop2_sync when VU0 may be busy.
    (c) MFC1 and MTC1 in inline_op (a sign-extended word into gpr d[0], a
    word into the FPR); the other COP1 ops stay light helpers.
    (d) `--jit-stats` counts the inline FMACs as `cop2_inline`. God of War
    II: cop2 22.3 M -> 1.8 M bodies (15.9 M inline; the moves and no-ops
    are not counted), light 19.6 M -> 13.4 M.
    Tests: the COP class test (ee_jit_test) gained the no-ops, the vf0
    moves, MFC1 into r0 and FMAC forms on edge operands (a denormal, the
    0xFF exponent, -0, MAX: the cold path); EE elf (ps2autotests) and the
    Disgaea lockstep (`--no-skip`) pass; state hashes and frame CRCs
    identical on the software GS, `--gs-threads 6` and `--gs gpu`.
    Findings: pinned A/B against #134's exe, median of 5, hashes
    identical: `--gs null` God of War II 53.13 -> 55.95 fps (+5.3%), KH2 90.64 -> 91.66 (+1.1%, within its spread);
    `--gs gpu` God of War II 40.34 -> 41.44 (+2.7%), KH2 58.75 -> 61.33 (+4.4%).
    `make quick` on the build VM: tests 100%, ledger 16/16, regress 21/21.
    ledger: unchanged.

136. **M12 S6 closed** (2026-10-09, after #135). The close gate on
    the build VM: full ledger 23/23, full regress 29/29 (the
    #135 tree; REGRESS_TIMEOUT=10800 as at the S5 close: Beyond Good & Evil
    and Viewtiful Joe take 4707 s and 4066 s at 16 jobs, past the 3600 s
    default, which timed them out on a first run; now in CONTRIBUTING.md). S6 against the S5 exe (two pinned A/Bs chained, #134 and
    #135, medians of 5, hashes identical): `--gs null` God of War II 49.1
    -> 56.0 fps, KH2 78.5 -> 91.7; `--gs gpu` 37.9 -> 41.4, 54.9 -> 61.3.
    The two-core profile of the close (`runs/m12/prof/{gow,kh2}-c.txt`,
    `--gs gpu --phases`): God of War II 40.7 fps, the thread vu 56.5%, ee
    16.5%, events 5.3%; KH2 62.3 fps, vu 34.1%, ee 20.2%, events 7.4%.
    The PC profile with no GS (`pcs-*-c8n-top.txt`): God of War II VU 71%
    (JIT code 49.7%, Gif::push_packets 5.7%, xgkick_continue 2.1%,
    write_reg_known 1.7%), EE 19.9% (JIT code 12.1%, exec_cop1 0.8%,
    SpinSkip 0.8%); KH2 VU 53% (JIT code 30.3%), EE 31.5% (JIT code 21.9%).
    What S6 leaves for a later wave (no go-ahead given): the COP1
    arithmetic and compare helpers (~5 M light calls per 300 God of War
    II frames: MUL.S, C.LT / C.LE, ADD.S), KH2's 1.5 M slow LW helpers
    and cop2_sync, PATH1's per-quadword push, and the VU1 items of the
    report (whole-program regions, a compile-time pipeline schedule, a
    lookahead-joined VU1 thread). With `--gs gpu` God of War II needs the
    thread ~1.45x for 60 fps; with no GS ~1.07x.
    ledger: unchanged.

137. **M12 G4 (part 1): `--gs-verify`, the software GS as a reference beside
    the GPU GS on whole-machine runs** (2026-10-09: "plan to implement
    1", G4-G6). #111(a) names `--gs-verify` as G4's check; until now it
    existed only in plans. (a) `gs/gs_verify.{h,cpp}`: `VerifyGs` is a
    GsBackend wrapping the backend under test (the GPU GS) and a reference
    GsThread over its own GsMemory and Rasterizer (gs_threads raster
    workers, at least 1). Every command Gs hands over goes to both in issue
    order; the machine sees only the backend under test (its memory, its
    captures), so a verified run behaves exactly as `--gs gpu` apart from
    the waits. Every N captures (`--gs-verify[=N]`, default 1) both sides
    sync and must agree on the whole GsMemory save-state section (4 MB,
    CLUT, CBP0/1, page classes, cross-format tracking) and on the raster
    statistics; every capture taken is compared pixel for pixel with the
    reference's capture of the same frame. A mismatch prints `GS-VERIFY
    MISMATCH frame F: GS memory page P (byte B) ...` (the first 8), keeps the
    first as the report and re-seeds the reference from the machine's state,
    so a later one is new. Reset and state load call `adopt()` (they change
    the mirror after a sync). Derived, never saved. (b) `MachineConfig::
    gs_verify`; `run`, `regress` and `bench` take `--gs-verify[=N]`, only
    with `--gs gpu` (else a usage error); `run` prints `gs_verify:` in the
    summary and exits 4 on a mismatch, `regress` prints one line a game
    (`FAIL` and rc 1 on a mismatch), `bench` one line. `regress_par.py
    --extra` and the Makefile's REGRESS_EXTRA / LEDGER_EXTRA pass flags to
    every game / row. (c) Tests (the `vulkan` ctest, lavapipe): the GS golden
    programs run verified with no mismatch and an unchanged state hash; a
    flipped reference byte is reported as its page and frame, once; a save
    state made under the GPU GS continues identically under the software GS
    and the reverse (state hash after load and after 150 M more cycles).
    (d) First real run (Windows exe, RTX 5060 Ti): God of War II 1800
    frames `--jit --gs gpu --gs-threads 6 --gs-verify`: 1800 state checks,
    1800 frames compared, 0 mismatches, state hash 635b331108ddb229 (the
    ledger row), 115 s. `make quick` on the build VM: tests 100%, ledger
    16/16, regress 21/21.
    ledger: unchanged.

138. **M12 G6: the window's Renderer setting** (2026-10-09: G4-G6;
    default chosen: "Graphics card if available").
    (a) Settings' SPEED group gains RENDERER between Processor and Drawing:
    Automatic (default) / Graphics card / Software, saved as `[speed]
    renderer = "auto"|"gpu"|"software"` (an unknown value reads as auto).
    Automatic draws on the graphics card when the window finds one that is
    not a CPU Vulkan device (lavapipe) and has shaderInt64 (else every draw
    would run on the CPU mirror), otherwise in software with the drawing
    threads; Graphics card uses any device that opens. The device is
    looked for once a process (gpu::Context::create, as `ps2emu gpu`), when
    Settings opens or a game starts; the speed note names it ("Graphics
    card: NVIDIA GeForce RTX 5060 Ti." or "No graphics card found.").
    `src/ui` still never sees a device: the name and the Automatic verdict
    reach SettingsModel as plain data (#94). Like Processor and Drawing it
    takes effect at the next game; every choice gives the same bits. (b)
    The renderer applies to every start, Library or `play <image>` (so the
    launcher's `play` gets it too); `play --gs gpu|soft` overrides it for
    one run and is never saved (the #102 rule). If the device does not open,
    Session rebuilds the machine on the threaded software GS (not Machine's
    synchronous fallback), prints the reason and toasts GRAPHICS CARD
    UNAVAILABLE; DRAWING IN SOFTWARE. The window logs "drawing on the
    graphics card (<name>)" at boot; Bench's header names the card instead
    of the GS thread count. (c) The form's minimum body becomes 1200 x 650
    (one more row; Sound moves down 52 px); goldens settings, settings_960,
    settings_rebind, settings_edit re-recorded (README notes); the screen
    test covers the row order and cycling, the settings test the key, its
    round trip and a bad value. The GUI ctests run with no Vulkan driver
    (VK_DRIVER_FILES / VK_ICD_FILENAMES to nothing): they are a computer
    without a graphics card, and lavapipe's driver-side leaks stay out of
    LSan. (d) Checked on the RTX 5060 Ti: `play` God of War II 300 frames
    with Automatic drew on the card, state hash fedea5487ec2a868 = `run
    --jit --gs-threads 6`; `--gs gpu` with no Vulkan driver fell back with
    the message. `make quick` on the build VM: tests 100%, ledger 16/16, regress 21/21.
    ledger: unchanged.

139. **M12 G4 (part 1b): `--gs-verify`'s first find - the GPU GS's 64-bit
    divide trusted a 32-bit integer divide NVIDIA's driver got wrong; the
    tools that found it.** (a) The finding. The G4 runs on the RTX 5060 Ti
    (#137's exe): the full ledger with `--jit --gs gpu` 23/23 identical (the
    7 long rows for the first time), the full regress with `--gs gpu` 29/29,
    and the full regress with `--gs gpu --gs-verify` 28/29: Re:Chain of
    Memories (SLUS-21799) mismatched once, at frame 27023 - GS memory page
    65, a word of the frame 50030207 on the GPU, 50030202 in software -
    while all its checkpoint CRCs matched (the word was overwritten before
    any checkpoint; the state hash at the end was right too). Reproduced
    from a software state at frame 27000; the per-draw check (b) found draw
    3517 of the frame, a Gouraud, perspective-textured, bilinear CLUT
    triangle (`draw.comp`), 102 pixels on row 283 wrong; replayed alone
    from its dump it was wrong on the RTX and right on lavapipe; GS memory,
    snapshot and CLUT-version buffers poisoned at creation changed nothing
    on lavapipe (not a missed upload); the pixel's intermediate values,
    written as its colour, differed in the interpolated colour only:
    `interp`'s floor_div(n, area) with n = -16 * area exactly (area
    18511185) gave -249, not -16. floor_div called udiv(314690144,
    18511185), whose 32-bit fast path was `uint64_t(uint(n) / uint(d))`;
    with it removed the result was right. A plain 32-bit divide over 2^20
    random operands on the same device (a temporary smoke kernel) was
    right, so the fault is the driver's handling of that narrowed form
    (NVIDIA, Vulkan 1.4.351), not the hardware divide. (b) Fix: udiv has no
    integer divide - its float estimate, refined once against the exact
    remainder for a 32-bit n (three times above), then the whole-d
    corrections it already had, exact by construction on any device. The
    other variable divides in the shaders (upload.comp's pos / w) are plain
    32-bit and stay. The dump replays right on the RTX; Re:CoM frames
    27000-27060 verify with 0 mismatches. (c) The tools, kept as
    diagnostics: PS2EMU_GS_VERIFY_FRAME=F makes VerifyGs compare after every
    draw of frame F and print the first diverging draw (vertices, context
    and global registers, the GPU GS's counters); PS2EMU_GS_VERIFY_DUMP=FILE
    writes that draw (the GS state before it, the prim, the registers;
    gs_verify.h DrawDump); `ps2emu gpu --replay FILE` and the test "GPU GS:
    replay a --gs-verify draw dump" (PS2EMU_GS_DRAW_DUMP) draw it on both
    GSes and list the frame pixels that differ; PS2EMU_GS_GPU_POISON fills
    the GPU's GS memory, snapshot and CLUT versions with a pattern at
    creation (real GPUs start with garbage, lavapipe with zeros). Lesson for
    the kernels: Vulkan does not make a driver's integer lowering
    trustworthy because lavapipe agrees - the RTX's own `--gs-verify` run is
    the gate. `make quick` on the build VM: tests 100%, ledger 16/16, regress
    21/21.
    ledger: unchanged.

140. **M12 G4 closed: whole-machine bit-identity of `--gs gpu`, checked frame
    by frame** (#111(a)'s gate, zero tolerance). On the RTX 5060 Ti with
    #139's kernels (Windows exe, 6 jobs): the full ledger with `--jit --gs
    gpu` 23/23 identical (45 min; the 7 long rows included); the full
    regress with `--gs gpu --gs-verify` 29/29 games, every checkpoint
    matched and 0 mismatches over 306,585 frames (every frame's whole GS
    state and every captured frame compared with the software GS; 62 min,
    FFX-2 the longest at 53 min); the full regress with `--gs gpu` (the
    shipped asynchronous path, no checks) 29/29 (52 min). Save states cross
    the backends both ways with identical hashes (#137(c)). The software
    side's pre-tag gate on the build VM (#137-#138's tree): full ledger 23/23,
    full regress 29/29. The one difference found (#139) was a driver
    miscompile, now avoided; nothing in the GS design differed. Logs:
    runs/m12/g4/ (first/ holds the pre-#139 round). G6's Renderer setting
    is #138; the release and the M12 close follow.
    ledger: unchanged.

141. **v0.6.0 released; M12 closed** (2026-10-09: G4-G6). (a) M12's
    exit, as #111 set it: `--gs gpu` is a bit-exact Vulkan compute GS -
    the ledger, regress and save states unchanged by it, checked frame by
    frame on the RTX 5060 Ti (#140) and on lavapipe in the `vulkan` ctest
    - and the window picks it by itself (#138). Phase 2's per-checkpoint
    tolerance was never used; upscaling, PAL titles and an LLE BIOS path
    (Phase 2 §4 M12's other options) were not asked for and stay open.
    Speed, pinned on the 9950X3D: God of War II ~41 fps with the card
    (~11 at G0; ~56 with no GS at all), KH2 ~61; #84's 60 fps gate on God
    of War II is still not met (B4: the emulation thread needs ~1.45x;
    further waves need a go-ahead). (b) The release, as #99 describes:
    version 0.6.0; the README's Graphics card section and speed line;
    `make win` and the `gui` preset (BUILD_DIR=build/rel060), packaged by
    tools/release/package.sh (asset names unchanged for the launcher).
    The `gui` preset (GCC -O3, no LTO) had stopped building since S4: it
    reports EeDmac::eng_[10] after inlining src_step into a caller it
    cannot bound - a false positive (every channel is < kChannels), so
    ee_dmac.cpp gets -Wno-array-bounds under GCC, a warning flag that
    changes no code. Gates: the pre-tag full ledger 23/23 and full regress
    29/29 on the build VM (#140), `make quick` on this tree (tests 100%,
    ledger 16/16, regress 21/21). The Windows exe from the zip: `--version`
    0.6.0; the Disgaea 600 row plain, `--jit --gs-threads 6` and `--jit
    --gs gpu` (59f96957ae792999); the Midnight Club 3 7560 row plain,
    `--jit --gs-threads 6` and `--jit --gs gpu` (00e7ad781b04f1a6);
    tests/ui/smoke.txt on SDL3.dll with the dummy drivers. The Linux
    archive in ubuntu:24.04 at the pinned digest, nothing installed:
    `--version` 0.6.0, the Disgaea 600 row (`--jit --gs-threads 6`), the
    smoke script, and `--gs gpu` failing cleanly ("no Vulkan loader").
    SHA256: windows-x64.zip a8327b5a...b3e0, linux-x64.tar.gz
    b3a7e3ad...ed72 (runs/release/dist/SHA256SUMS). Tags v0.6.0 and
    m12-done (signed). The Fruit Basket feed is the launcher's (#108).
    ledger: unchanged.

## 2026-10-10 — H1 (hardening)

142. **H1: the audit fixes, a post-M12 stage** (2026-10-10: fix all 30). Two read-only audits found 30 findings and 9
    smaller ones; the plan: one stage, one commit per group (A save
    data, B crafted input, C gates and tools, D determinism, E texture LOD,
    F a lost GPU device, G lean, H tests, I close), `make quick` per
    commit, the full ledger and regress at the close, then v0.6.1; SCHD v2
    refuses v1 states; LOD to floor with the frozen oracle changed alike;
    a lost device returns to the Library; all lean findings; one test per
    must-fix; the libchdr patches also sent upstream. (a) Group A, save
    data. Two card slots on one file corrupted it (two images writing one
    file): `cli::attach_cards` refuses it on the CLI, the window leaves
    card 2 empty with a toast, the Cards screen refuses a copy onto the
    same file, `mc cp` too. A save state used to rewrite the card files
    as soon as its card section parsed, so a load that failed later had
    already replaced them, and the window kept running the half-loaded
    machine: `Machine::load_state` now saves an undo state first, restores
    it when any section fails, and writes the cards (`MemCard::flush`) only
    after the whole state loaded; the CLI keeps a `.bak` of each card
    before `--load-state` as the window does (#94). Card and state files
    are written through a temporary file and a rename everywhere
    (`common/file_util.h` `write_atomic`, also the window's and the slots'
    copies of it); a new card's name goes through `safe_name`; an F12
    screenshot never replaces an older one. Tests: `Machine: a state that
    fails part-way ...`, ctest `cli_same_card`. ledger: unchanged.

143. **H1 group B: crafted input is refused, not followed** (2026-10-10, #142). Disc images, memory cards and save states come from
    anywhere. (a) Memory cards: `CardWriter` refuses a superblock whose
    `alloc_end` or root cluster lies off the card (a root at cluster 8191
    made `mc cp` read and write past the image), and a FAT chain stops at
    `alloc_end`. (b) CHD: `image_chd.cpp` refuses, before any hunk is read,
    a codec no disc image uses (only none/zlib/lzma/huff/flac/zstd and the
    four CD codecs; v3/v4 AV refused), hunks over 1 MB and more than 99
    tracks; a failed hunk read gives its cache slot back (the LRU list ran
    empty after eight failures). libchdr gets local patches, listed in
    `third_party/libchdr/LOCAL_PATCHES.md` and marked `ps2emu:` in the
    source - upstream master (still 607694c) has none of them, so they are
    also offered upstream: self-referencing hunks must name an earlier hunk
    (v5 and v3/v4; they recursed until the stack ran out), a v3/v4 parent
    hunk with no parent is an error, a MINI entry needs 8-byte hunks, an
    unknown v5 map type is an error, AVHuff sizes its output in 64 bits
    (2 * w * h wrapped and the decoder wrote past the hunk) and checks the
    metadata and raw-audio input sizes, FLAC refuses an empty hunk. (c) A
    disc ELF's section-name table is size-checked before its `+ 1`
    (0xFFFFFFFF wrapped to an empty buffer the read then overran); an IRX
    larger than IOP RAM and an EE ELF larger than EE RAM are refused before
    their size is allocated. (d) Save states: values that index, size or
    divide are checked on load and fail it - the IOP load-delay register,
    IOP DMA words still to move, the sum of SIO2's output-DMA lengths, an
    SPU2 voice's pitch counter, an active GS transfer (zero width or
    height, bad direction or format); `Stream::value(bool&)` reads one byte
    and normalises it (a raw 2 in a bool is undefined; same byte on the
    wire). The IOP `Alarm`'s tail padding and the 4 bytes before KState's
    8-aligned alarms become named fields (always zero, so no byte moves),
    and `KState` gets a `has_unique_object_representations` assert, as
    `RState` has: KState is saved and hashed as raw bytes. (e) `gpu --replay` checks a dump's
    vertex count. Tests: `memcard write: a superblock pointing off the
    card ...`, `state load: *`, the loadfile test's BAD.ELF, the crafted
    CHD cases in `disc_images_test.cpp` (`support/chd_builder.h`).
    ledger: unchanged.

144. **H1 group D: determinism after a load, the JIT's stop, the GPU's
    wrapped rows; the ledger re-baselined** (2026-10-10, #142). (a)
    SCHD v2. A load restarted every free scheduler slot at generation 0 and
    rebuilt the free list in slot order, where a straight run has it last
    freed first: the next event got another slot or generation, devices
    save their EventIds, so every state hash after a load-then-run differed
    from the straight run (frame CRCs did not: dispatch is by (at, seq)).
    v2 saves each slot's generation and the free stack as it is; a v1 state
    is refused (chosen over a migration: existing save states
    and the window's slots stop loading - the release says so). The loader
    also refuses a count over 256, a duplicate or out-of-range slot, an
    unknown event kind (it indexed the bindings and called through them),
    and a free stack that does not complement the live slots. `EventId.gen`
    is 32 bits (a 16-bit one came round after 65536 reuses of a slot and a
    stale id kept by a device then cancelled an unrelated event); the
    struct names its two spare bytes, and the IOP kernel's `Alarm` (now 32
    bytes) and the 4 bytes before KState's alarms are named fields, so
    `has_unique_object_representations<KState>` holds. The plan also had
    every handler clear its stored id when it fires; with 32-bit
    generations that guards nothing, so it was left out. (b) The EE JIT
    checks `s.stop` after the COP2 sync (the sync can end a VU program
    whose DMA kick asks the EE to stop at that instruction, as the
    interpreter does) and in the block-exit stub before chaining. (c) The
    VU micro-memory epoch is 64 bits (32 wrapped in hours of play and an
    old version whose recorded epoch came round again ran unchecked), and
    the doubled `micro_written` / `++micro_epoch_` lines are single. (d)
    GpuGs: prims of one buffer join a batch only while the batch's page
    rows together do not wrap the 4 MB (`span_disjoint` over their union,
    GsThread's rule): y 0 and y 1024 of a 16-page-wide buffer write the
    same words from different tiles, in no fixed order - the new test
    shows lavapipe getting the frame wrong without it. Tests: `Machine:
    after a load, events get the ids a straight run gives them`, `EE jit:
    a stop asked for by the COP2 sync ...` (and the COP2 test again with
    AVX-512 off), `GPU GS: prims whose rows wrap onto the same pages ...`.
    The ledger is re-recorded (SCHD's bytes and the ids' width are in
    every state hash); the regress CRCs are unchanged.

145. **H1 group E: the texture LOD's log2 rounds down** (2026-10-10, #142). With LCM = 0 the GS takes LOD = (log2(1/|Q|) << L)
    + K, and `Rasterizer` (which samples level 0 only) uses its sign to
    choose MMAG or MMIN. It took the integer part as 127 - exp, the floor
    only when |Q| is a power of two: 1/|Q| = 2^(127-exp) / 1.m, so for a
    non-zero mantissa log2(1/|Q|) lies between 126 - exp and 127 - exp and
    its floor is 126 - exp. The old value was one too large, so prims near
    LOD 0 took the minifying filter where the floor gives the magnifying
    one. It is now 127 - exp less one when the mantissa is not zero, and
    Q = 0 (an infinite LOD) minifies instead of taking LOD = K. The floor
    was chosen over keeping the old rounding; the same lines change in
    the frozen M6 reference in `gs_raster_diff_test.cpp`, so the diff
    tests still compare like with like. Full regress: one checkpoint moved,
    Fantavision (SCUS-97105) frame 4100, a36acca6 -> 917475b3: 1742 pixels
    in the skyline's buildings change filter; looked at side by side, the
    new frame loses a flat grey block on the centre building. The GS
    goldens do not move. The ledger is re-recorded: one row moves, We
    Love Katamari @8480 (GS memory off the displayed frame; its regress
    CRCs do not move).

146. **H1 group F: a lost graphics card ends the game, not the process**
    (2026-10-10, #142). `GpuGs` aborted on VK_ERROR_DEVICE_LOST (a
    driver reset, a driver update, a TDR) and on the other submit and wait
    failures, so the window closed with whatever the player had not saved.
    It now records the error once and turns itself off (`lost()`; every
    later call returns at once, `take_capture` gives no frame, the
    destructor skips its flush). GS memory went with the device, so the
    game cannot go on exactly and nothing tries to rebuild it: the window
    ends the game, goes back to the Library with "The graphics card was
    lost ...; the game ended. Load a save to go on." (under
    `--exit-on-quit` the process ends instead), and `run --gs gpu` exits
    with a host error. No test: lavapipe cannot lose its device.
    ledger: unchanged.

147. **v0.6.1 released; H1 closed** (2026-10-10, #142). (a) H1
    fixed the whole-repo audit in eight commits (groups A-H: save data,
    crafted input #143, gates and tools, determinism #144, the LOD floor
    #145, a lost device #146, dead code and shared helpers, the missing
    tests); the blockers are unchanged. Two parts of the plan were not done:
    handlers do not clear a stored EventId when it fires (32-bit
    generations make a stale id harmless for 2^32 reuses of a slot), and
    `safe_name` and `play`'s `--gs` parsing keep their own copies. The
    libchdr patches of #143 are offered upstream as rtissera/libchdr#198
    (from a personal fork, a GitHub noreply address, the same fixes in
    C89 and without the `ps2emu:` tags). (b) The release, as #99 and #141
    describe: version 0.6.1, `make win` and the `gui` preset
    (BUILD_DIR=build/rel061), tools/release/package.sh. Gates: full
    regress 29/29 and the full ledger 23/23 with `--jit --gs-threads 6`
    and with `--gs-threads 6` on the build VM (the plain ledger at group G);
    on the RTX 5060 Ti the ledger 23/23 with `--jit --gs gpu` and regress
    29/29 with `--gs gpu --gs-verify` (0 mismatches); `make quick` on this
    tree (tests 100% (23), ledger 16/16, regress 21/21). The Windows exe
    from the zip: `--version` 0.6.1; the Disgaea 600 row plain, `--jit
    --gs-threads 6` and `--jit --gs gpu` (43667b5e97e7dda8); the Midnight
    Club 3 7560 row the same three ways (777d3c95f95b9681);
    tests/ui/smoke.txt. The Linux archive in ubuntu:24.04 at the pinned
    digest, nothing installed: `--version` 0.6.1, the Disgaea 600 row
    (`--jit --gs-threads 6`), the smoke script, and `--gs gpu` failing
    cleanly ("no Vulkan loader"). SHA256: windows-x64.zip
    4469bad0...3289, linux-x64.tar.gz 07cfcd02...fd50
    (runs/release/dist/SHA256SUMS). The notes say old save states are
    refused (#144). Tag v0.6.1 (signed).
    ledger: unchanged.

148. **libchdr bumped to upstream 47d7941; no local patches left** (2026-10-13, #143, #147). rtissera/libchdr#198 merged on 2026-10-11 as
    47d7941 with every patch of #143. The vendored tree is that commit's
    files (the three patched sources differ only in the `ps2emu:` comment
    tags and one reordered size check in avhuff's raw-audio path), so
    `third_party/libchdr/LOCAL_PATCHES.md` is deleted and UPSTREAM_COMMIT
    names 47d7941. ps2emu's own refusals in `src/disc/image_chd.cpp`
    (codecs, hunk size, track count) stay. ledger: unchanged.

149. **C2 (Compatibility II) opens; the SPU2 writes its output capture
    rings; sceCdLayerSearchFile** (2026-10-13). (a) A
    compatibility wave on blocker B3 was picked over Phase 2's M10 (Accuracy, still
    open). C2 is not a milestone of the prompt: its goal is Phase 2 §6's
    >=25/32 at T1 and more games at T2, by fixing the hardware or HLE
    behaviour behind each B3 stop. It runs in four lanes on worktrees under
    runs/c2 (rules in runs/c2/LANE-PREAMBLE.md), integrated one lane at a
    time. (b) Grand Theft Auto: Vice City's SAMPMAN2.IRX calibrates its
    stream clock (`getsyncoffset`, symbols shipped): it plays a noise voice
    on core 1 and DMA-reads 64 bytes of SPU RAM at byte 3000h until the
    first 32-bit word changes, four times. That area was never written, so
    the init RPC never answered. Each core now writes its output L/R,
    before the master volume, into areas 4 and 5 (halfwords 800h/A00h +
    core x 1000h) as 200h-sample rings at (sample counter & 1FFh), the even
    sample held and written with the odd one (with one-halfword writes the
    word changes twice per wrap and the calibration fails). The PS1 lineage
    is psx-spx "SPU Memory layout"; the area mapping, ring size and pair
    write are TODO(verify), and the request is in CAPTURE-REQUESTS. SPU2
    section v4 (the held pair); v3 states are refused. (c) San Andreas's
    IOPAUDIO calls `sceCdLayerSearchFile` (cdvdman ordinal 84), which was
    unimplemented: it is `sceCdSearchFile` with a layer (ps2sdk), and a
    layer-1 search fails. (d) Bully needed nothing: it already passed its
    Jimmy loading screen at HEAD (the timing work since M8). Vice City
    T0 -> T2@8300, San Andreas T0 -> T2@7900, Bully T0 -> T2@7300 (new
    regress dirs, every checkpoint looked at, CRCs confirmed on the plain
    interpreter). Every ledger state hash moves (SPU RAM is hashed); every
    frame CRC is unchanged, and the new hashes agree between the plain
    interpreter and `--jit --gs-threads 2`. Full ledger re-recorded on
    the build VM. ledger: DECISIONS #149.

150. **VIF DIRECT data starts at the next word; CL 0 with WL != 0 is a
    filling write; IDEC starts at macroblock_type** (C2 lane L3, #149).
    (a) VIF1 DIRECT/DIRECTHL data starts at the word after the VIFcode,
    wherever it sits: ps2stuff's `CloseDirect` counts the quadwords from
    the VIFcode's address + 4. Kingdom Hearts sends FLUSH, DIRECT 5 at
    word 2 and the GIFtag at word 3 (its New Game load); Need for Speed:
    Most Wanted sends DIRECT 3 at word 0 (lane L4 found the same rule).
    When the data is not quadword aligned, each PATH2 quadword is assembled
    from the word stream in `up_buf_` (unused during a DIRECT, so no new
    serialized state) and handed over whole. This replaces M8's
    skip-to-the-next-quadword guess. (b) An UNPACK under CL < WL is a
    filling write including CL = 0, which reads no input at all: Tales of
    Legendia sends STCYCL(0, 6), STMASK and UNPACK S-32 NUM 13 with its next
    VIFcode right behind, and Gran Turismo 4 does the same under CYCLE
    0400h. CYCLE 0 (CL 0, WL 0) stays a plain write, which Midnight Club 3
    needs (TODO(verify): a console's BIOS may leave CYCLE non-zero).
    (c) IDEC begins at macroblock_type: the host has already consumed the
    first macroblock address increment. Kingdom Hearts' still images are a
    header, a CTRL word, then FDEC (which peeks without advancing; ps2sdk
    libmpeg `_ipu_get_bits`) and IDEC, and the stream's first bits are
    macroblock_type. The own IDEC test stream (`tools/ipu/mkstream.py`,
    `ee_ipu_idec.elf`) drops its first increment to match. (d) A
    diagnostic `ee_gfx:` line in the triage dump (VIF0/VIF1 STAT and CODE,
    GIF_STAT, VU state). Kingdom Hearts T1 -> T2@20300 (the opening movie,
    Dive to the Heart, Sora walks), Tales of Legendia T1 -> T2@12000 (the
    first battle, Senel attacks). One existing checkpoint moves: Legendia
    3100 is now its title over the animated underwater background (it was
    a pale swirl). Capture requests 37-38. God of War II stays in B3. No
    existing ledger row moves. ledger: unchanged.

151. **FILEIO getstat on cdrom; dual-layer discs report their layer-1 start**
    (C2 lane L4, #149). (a) Sony FILEIO getstat (fno 12) on `cdrom0:` was
    -ENOSYS, and Shadow of the Colossus slept forever after one on
    `STARTUP.XFF`. It now fills ps2sdk cdvdman's 64-byte io_stat
    (`cdrom_getstat`: mode bits, size, LSN) at the block offsets the game's
    own EE handler reads (stat pointer +20, stat +24). It returns 0, not
    cdvdman's 1, because the game treats any non-zero result as failure
    (TODO(verify), capture request 39). (b) `sceCdReadDvdDualInfo` (the
    cdvdman export and cdvdfsv's S-command 39) answered single-layer for
    every image. A flat dump of a DVD9 carries layer 1's ISO9660 volume
    descriptor right after layer 0's volume (Gran Turismo 4: at 1418C0h +
    16); when one sits there the disc now reports dual-layer with
    `layer1_start` = that LSN - 16. ps2sdk reads the value from the disc's
    TOC, which an image does not have (TODO(verify), capture request 40).
    GT4's `/gt4.vol` loader needs it, and Midnight Club 3 and God of War
    II now find their layer-1 movies. (c) The VIF half of the lane (DIRECT
    at the next word, CL 0 filling) is #150. Shadow of the Colossus T0 ->
    T2@6600 (Wander at the shrine altar), Need for Speed: Most Wanted T0 ->
    T2@5900 (a Quick Play race), Gran Turismo 4 T0 -> T2@16300 (the
    Nordschleife at 47 mph); new regress dirs, every checkpoint looked at.
    Moved: Midnight Club 3 now plays its Rockstar logos and intro movie, so
    its script is rewritten (Start at 1100 skips the movie, every older
    event +950; T2 at 8270/8510; its ledger row moves from 7560 to 8510);
    God of War's title (600) and the two ship-deck frames (5370/5490) and
    God of War II's title and difficulty menu (600/700) show their
    layer-1 movie backgrounds. Max Payne 2 stays in B3 (renderwa's
    transfer queue never starts). The God of War, God of War II and
    Midnight Club 3 ledger rows move. ledger: DECISIONS #151.

152. **VU1 reads VIF1's data as it arrives; MTIR's branch hazard; XGKICK one
    pair later; modload's argv and stack** (C2 lane L2, #149). (a) While
    VU1 runs, an UNPACK first runs VU1 up to the time each quadword
    reaches the VIF (now + qw bus cycles; `Vif::set_catch_up`,
    `Machine::vif1_catch_up`, `Scheduler::clock_source`), so a program an
    MSCAL just started reads its constants before the UNPACK behind the
    MSCAL overwrites them. Going Commando's and Deadlocked's sprite
    program load theirs at the start while the next batch unpacks over
    them. The pace is one quadword per DMA quadword time (TODO(verify),
    capture request 44). (b) MTIR joins the branch_vi rule: a branch in
    the next pair reads the integer register's old value (capture request
    42). (c) XGKICK's first quadword moves after the pair that follows the
    XGKICK pair, not the cycle after it (XGKICK runs down the FMAC
    pipeline, ps2tek "XGKICK Pipeline"). Going Commando's sprite program
    writes the kicked GIFtag in that slot (TODO(verify), capture request
    41). (d) Module argv is laid out the way modload's start_module lays
    it out: the pointers, the path and its NUL, then the caller's args
    block byte for byte, one argv entry per string in it. Up Your
    Arsenal's IOP_stas reads a word past argv[1]'s NUL. (e) An HLE module
    entry's stack is filled with 0xFF like threadman's CreateThread fill,
    not zeros. IOP_stas decodes its buffer address from an uninitialized
    local (TODO(verify), capture request 43). Ratchet & Clank T1 ->
    T2@10740 (Veldin renders, Ratchet runs onto the plateau), Going
    Commando T1 -> T2@9180, Deadlocked T1 -> T2@12100, Up Your Arsenal T0
    -> T2@9720 (new regress dir SCUS-97353); older Ratchet checkpoints
    re-recorded where scenes now draw. Moved by the VU1 timing, each
    frame looked at and the same scene: God of War 5370/5490 (the sea
    loses a saturated cyan), God of War II 600/700 (2 pixels), GTA III
    3500-4090, Vice City 6400-8300, San Andreas 7400-7900, Need for Speed
    Most Wanted 3000/5900. Every ledger row moves. ledger: DECISIONS #152.

153. **C2 closes; twelve ledger rows** (#149). The lanes of #149-#152 moved
    twelve ROMs to T2: GTA Vice City and San Andreas, Bully (L1), Kingdom
    Hearts, Tales of Legendia (L3), Shadow of the Colossus, Need for
    Speed: Most Wanted, Gran Turismo 4 (L4), Ratchet & Clank, Going
    Commando, Deadlocked and Up Your Arsenal (L2). Each gets a ledger row
    at its last T2 checkpoint (#83, #98), recorded on the plain
    interpreter on the build VM, each row's last-frame CRC equal to its
    checkpoint's; the 23 older rows did not move. The ledger has 35 rows.
    Close gate on the build VM: the full ledger 35/35, the full regress
    33/33, `make sweep` (31/32 at T1 or better, 27/32 at T2, 1/32 at T3)
    and `make check` 100%. B3 keeps Max Payne 2 (T0), God of War II and
    Fantavision (T1), and Battlefront II and Gran Turismo 3, which need
    only a T2 script. The status file's M12 stage table is folded into a
    pointer to keep that file under 150 lines. ledger: DECISIONS #153.

154. **C3 (Compatibility III) opens; the SPU2 writes voices 1 and 3 into
    their capture rings** (2026-10-17). (a) After C2 (#153) the
    choice was to finish blocker B3 before M10 or a speed wave. C3 runs three
    lanes on worktrees under runs/c3 (rules in runs/c3/LANE-PREAMBLE.md):
    L1 God of War II's fade, L2 Max Payne 2, L3 Fantavision's stick and the
    T2 scripts for Battlefront II and Gran Turismo 3, integrated one lane at
    a time. (b) Max Payne 2's RenderWare audio driver (RWA.IRX) registers an
    SPU2 interrupt handler (libsd sceSdSetSpu2IntrHandler) that wakes its
    transfer threads, and points core 0's IRQA at byte 800h, then A00h,
    alternately, with ATTR bit 6 set (its own string calls it a "clock
    access IRQ"). Nothing wrote there, so the IRQ never fired, the queue
    never ran, and the game stayed on its legal screen. On the PS1 the
    first four capture areas are CD L/R, voice 1 and voice 3, and a write
    there is an IRQA access (psx-spx "SPU Memory layout", "SPU
    Interrupt"). Each core now writes voice 1 and voice 3, after the
    envelope and before the volume (0 when the voice is off), one halfword
    a sample at (sample counter & 1FFh) into halfwords 400h/600h + core x
    1000h, each write checked against IRQA. The area mapping, the tap point
    and the single-halfword write are TODO(verify) (capture request 45).
    Areas 0 and 1 (sound data input) are still not written. No savestate
    change. (c) Max Payne 2 T0 -> T1@2700: a loading screen, the
    no-savegame prompt, the main menu (2700) and SELECT GAME MODE (3000),
    then the Part I loading screen; its regress dir gets an input script
    and five checkpoints, each frame looked at, confirmed on the plain
    interpreter. It then stops near frame 3710 with an EE address error
    at 0x28f1b0, a virtual call through a stale stack pointer (blocker
    B3). Every frame CRC is unchanged; the state hashes move wherever
    voices 1 or 3 play. Full ledger re-recorded on the build VM and identical
    under `--jit --gs-threads 2`. ledger: DECISIONS #154.

155. **God of War II, Fantavision, Battlefront II and Gran Turismo 3 reach
    T2 with no emulator change; four ledger rows** (C3 lanes L1 and L3).
    (a) God of War II's B3 stop (a black fade from ~9131 after the opening
    movie, C2 lane L3) was gone at 725cc17: a build of 5a9266f (#151)
    already fades the first level in at ~9165. With #151's dual-layer
    `sceCdReadDvdDualInfo` the post-movie streams resolve to layer 1 (lbn
    116003+, where C2's worktree read 86213+), the key-ons and SPU2 DMA
    resume, and the fade lifts. C2's close regress ended at the 9120
    checkpoint, so it was not seen then. Its script is appended after 9120
    (Square combo, left stick): T2 at 9800 (a three-hit combo in the combat
    tutorial) and 10100 (running). Garbage polygons appear now and then in
    that level (B3 visual defects). (b) Fantavision's stop was its script:
    the game reads the left stick in mode 73h (ELF 0x19d304 inverts the
    bytes, 0x193af0 subtracts 128), and its ring is a lock-on pointer. The
    stick aims a line from the ring, the flare nearest that line becomes
    the target (0x116ac8), and Cross moves the ring onto it and catches it
    (0x117bc4, 0x117d64). The script never held the stick and Cross
    together; now it aims and presses Cross: T2 at 4130 (a flare caught)
    and 4160 (the ring following it). (c) Battlefront II gets a T2 script
    on a fresh card (a new profile, Instant Action, Coruscant Conquest, a
    clone trooper): T2 at 6840 and 6900. Gran Turismo 3 gets one through
    Arcade Mode, a Single Race at Super Speedway in an Altezza: T2 at 6360
    and 6510. Every new checkpoint was looked at and confirmed on the plain
    interpreter. (d) Four ledger rows at each game's last T2 checkpoint
    (#83, #98), recorded on the plain interpreter on the build VM over #154,
    each row's last-frame CRC equal to its checkpoint's, identical under
    `--jit --gs-threads 2`; the other rows do not move. The ledger has 39
    rows. ledger: DECISIONS #155.

156. **C3 closes** (#154). Lane L2 moved Max Payne 2 T0 -> T1 (#154);
    lanes L1 and L3 moved God of War II, Fantavision, Battlefront II and
    Gran Turismo 3 to T2 with scripts alone (#155). God of War II's B3
    stop had been fixed by #151 and Fantavision's by nothing but its
    script, so the B3 evidence of a stop should be re-checked on the
    current tree before a lane spends an attempt on it. The C3 gates on
    the build VM: over #154 the full ledger re-recorded 35/35 and identical
    under `--jit --gs-threads 2`, the full regress 33/33 (already with the
    four new scripts) and `make check` 100%; #155's four rows 4/4 plain and
    `--jit`; `make sweep` 32/32 at T1 or better, 31/32 at T2, 1/32 at T3;
    `make check` 100% on the close tree. B3 keeps Max Payne 2 (an EE
    address error in its Part I level load) and the visual defects, which
    are M10 candidates. ledger: unchanged.

157. **M10 (Accuracy) opens; guest exception delivery and TLB exceptions;
    the M8 timing model written down; a first TODO(verify) burn-down**
    (2026-10-18). (a) After C3 (#156) Phase 2's M10 was chosen.
    It runs four lanes on worktrees under runs/m10 (rules in
    runs/m10/LANE-PREAMBLE.md): L1 GS mipmapping, AA1 and fog; L2 the
    ps2float fits and the autotest xfails; L3 three visual defects; L4 this
    entry. (b) EeCore::raise hands Address Error, Break, TLB, Overflow, Trap
    and RI to KernelHook::on_exception after setting Cause, EPC/BD (only
    with EXL clear), BadVAddr and EXL. The HLE kernel keeps one table by
    ExcCode 1..15, filled by SetVTLBRefillHandler and SetVCommonHandler
    (ps2sdk getkernel.c, ee_debug.c), and jumps to the entry with the guest
    registers intact; the handler ERETs itself (ps2sdk ee_exceptions.S).
    With no entry the core stops as before. (c) TLB: a V=0 half raises TLB
    Invalid, a D=0 half is read-only (PF_TLB_RO) and a store raises TLB
    Modified, and an address no entry covers where the fixed map has
    nothing raises TLB Refill (vector 0x000 when EXL was clear) (ps2tek "EE
    TLB", "EE COP0 Registers"). Pages the fixed map backs still translate
    without an entry; EntryHi and Context are not updated on a TLB
    exception (no allowed source). The kernel layout's clean pages
    0x10001000 and 0x1000C000 (ps2sdk tlbfunc.c) become read-only through
    kuseg. New guest test tests/mips/ee/exceptions.c (address errors on
    load, store, fetch and in a delay slot, break, TLB refill, invalid and
    modified). HLEK section v8 (the table); v7 states are refused. Max
    Payne 2 installs no handler, so its address error at 0x28f1b0 is a
    true unhandled exception; it still stops at 3709 (B3). (d) The M8
    timing numbers and their sources are a table in common/scheduler.h.
    (e) 32 TODO(verify) in iop, ee and ipu resolved by a citation in the
    comment (ps2sdk, ps2tek, psx-spx), 298 -> 266 in src/; the rest of that
    slice are console-only or model choices. Every ledger row moves by the
    HLEK format alone (final-frame CRCs unchanged); full ledger re-recorded
    on the build VM, identical under `--jit --gs-threads 2`; full regress
    unchanged. ledger: DECISIONS #157.

## 2026-12 — publication

158. **Published under the MIT License** (2026-12). The repository is public as `pomegranate`
    (it was `ps2emu`); its own code is MIT (LICENSE, NOTICE), and third_party/ and the fonts in
    assets/fonts keep their own licences. The project's tracking files (the original and Phase 2
    specs, the status file, the blockers list, the handoff notes) are not published; source
    comments that cite them name "the original spec" or "the Phase 2 spec", and blockers keep
    their ids (B3, B4). `tools/sweep/compat.py` reads a blockers file only when `--blockers FILE`
    is given, so COMPAT.md's blocker column is blank by default. CI: .github/workflows/ci.yml
    configures, builds and runs the unit tests on GitHub-hosted Linux runners, started by hand
    (workflow_dispatch) until it has been seen to pass; ROM-based gates (`make regress`,
    `make ledger`, `make sweep`) stay local, as roms/ never enters git. The commits cited in this
    file were rewritten to the published history's hashes where the commit was kept.
