# Capture requests

Hardware questions that only a real console can settle (PS2EMU_PROMPT_PHASE2.md
§5.5). Each is one sentence: what to run, what to read back, and which
`TODO(verify)` in `src/` it settles. If a console becomes available, run them
as a batch and record the results here (or as ps2autotests-style `.expected`
files), then cite them at the marker.

| # | request | settles |
|---|---|---|
| 1 | Upload a 64x32 PSMZ32 image with value x \| y<<8 at BP 0 TBW 1 and download the same 8 KB as PSMCT32 64x32 TBW 1. | Z32 block and pixel order (`gs_swizzle_tables.h` kBlockZ32, kPixel32 for Z) |
| 2 | Upload a 64x64 image with value x \| y<<8 at BP 0 TBW 1 once each as PSMCT16S, PSMZ16 and PSMZ16S, and download each as PSMCT16 64x64 TBW 1. | CT16S/Z16/Z16S block and pixel order |
| 3 | Upload a 64x32 PSMCT32 image with word x \| y<<8 \| (x^y)<<24 at BP 0 TBW 1 and download it as PSMT8H, PSMT4HL and PSMT4HH. | bit positions of T8H/T4HL/T4HH (and CT24's unused byte) |
| 4 | Upload a 64x256 PSMCT32 image with value = pixel index at BP 0 TBW 1, then download PSMT8 at TBW 1 (64x128) and TBW 3 (192x128), and PSMT4 at TBW 3 (192x256). | odd TBW for T8/T4 (pages per row) |
| 5 | Upload a 64x32 PSMCT32 image with value x \| y<<8 at BP 4 TBW 1 and download 64x64 PSMCT32 at BP 0 TBW 1. | whether a non-page-aligned block pointer carries or ORs into the block index |
| 6 | Put a 256x1 PSMCT32 strip at CBP 0 CBW 4, load a CLUT with CSM2 and CPSM = CT32, draw a 16x16 T8 quad with indices 0..255, and read back the frame. | CSM2 with a CPSM other than CT16 |
| 7 | Do a local-to-local BITBLT from a PSMCT32 64x32 source (value x \| y<<8 \| 0xAB<<24) to a PSMCT16 destination and download the destination as PSMCT32. | copy_local across formats |
| 8 | With an AddIntcHandler(VBON) handler installed and enabled, run a tight loop polling I_STAT.VBON (0x1000F000 bit 2) with interrupts on, and record how often the poll sees the bit before the handler runs, and whether the handler runs before the poll's own write-1 clear. | the INTC recognition latency (`HleKernel::kIntcLatencyCycles` = 32, DECISIONS #71) |
| 9 | Send `81 26` (get specs) and `81 28` (get terminator) to a freshly powered SCPH-10020 and record every reply byte. | card flags byte (2Bh) and the power-on terminator (55h assumed), `iop/memcard.cpp` |
| 10 | Find the conditions under which a real card ends a reply with 66h instead of the terminator (before authentication, after an address EDC mismatch, after writing an un-erased page). | the 66h reply, `iop/memcard.cpp` |
| 11 | Write a page twice without erasing (first all 0F0Fh, then all 3333h) and read it back. | programming ANDs vs overwrites, `iop/memcard.cpp` |
| 12 | Send the PS1 probe `81 52` and the PocketStation probe `81 58` to a PS2 card and record the replies. | PS1 commands unanswered, `iop/memcard.cpp` |
| 13 | Log the card's `81 F0` sub-command 01/02/04/0F/11/13 replies after a known `81 F7` key select. | MagicGate framing (only needed if secrman ever runs LLE) |
| 14 | Start a 20-qw GIF DMA with PATH3 masked by MSKPATH3 and read GIF_STAT.FQC and D2_QWC once STR stops changing (FQC 16, QWC 4?). | the PATH3 FIFO under masking (DECISIONS #74) |
| 15 | Time a 4096-qw PACKED GIF DMA with PATH3 unmasked and sample GIF_STAT.FQC mid-transfer. | the GS drain rate vs the DMA (FIFO fills without a block?) |
| 16 | With VU1 running a long program, DMA 20 qw beginning with MSCAL to VIF1 and read VIF1_STAT.FQC and D1_QWC. | VIF1 FIFO fill during a VU wait |
| 17 | With D_CTRL.MFD = GIF and an empty ring, start the drain and read D_STAT.MEIS and D2_TADR; check whether MEIS with MEIM set raises INT1. | MFIFO empty behaviour |
| 18 | Read D4_MADR and D4_BCR in the middle of a slice-mode SPU2 DMA, and D4_MADR after a burst-mode DMA completes. | IOP DMAC register progress |
| 19 | Stall VIF1 on an I bit with quadwords queued and read VIF1_STAT.FQC. | FQC in an FBRST/interrupt stall (ps2autotests intstall reads 0) |
| 20 | On VU1 run `IADDI vi1,vi0,1` / NOP / `IADDI vi1,vi1,-1` / `IBEQ vi1,vi0,+2`, and the same with ILW, MTIR and LQI (which increments its VI register) as the writer, and record whether each branch is taken. | VU branch reads of a VI written in the previous pair (DECISIONS #76) |
| 21 | Write CHCR = 1 to a running chain-mode toIPU (ch4) with D_ENABLEW bit 16 set, then again with it clear, and read back Dn_CHCR's MOD/TAG bits. | CHCR writes while suspended (DECISIONS #77) |
| 22 | Call SetVSyncFlag(&f, &c) once, clear f after the first VBLANK sets it, and report whether f is set again at the second VBLANK. | SetVSyncFlag one-shot (DECISIONS #78) |
| 23 | Run a toSPR source-chain DMA with CHCR.TTE = 1 and a REF tag with nonzero bits 0-63, and dump the scratchpad qword at the start SADR. | toSPR TTE stores the whole tag qword (GTA III) |
| 24 | On the IOP run `lw t0,0(a0)` directly followed by `lwl t0,5(a0)` (no nop) and report t0. | whether LWL merges into a plain load's pending value (DECISIONS #79) |
| 25 | Start a short DMA (under 8 qw) and immediately rewrite the same channel's QWC/TADR/CHCR without polling STR; report whether the second write starts a new transfer. | CHCR write after the data (DECISIONS #80b) |
| 26 | Start a channel while D_ENABLER.CPND is set and report whether any data moves before CPND is cleared. | CPND hold (DECISIONS #80c) |
| 27 | After FBRST.RST with CYCLE=0, send VIF0 UNPACK V4-32 NUM 4 plus 4 data qwords plus MARK (repeat with CL=0 WL=2) and report VU0 memory, NUM, MARK and STAT. | UNPACK CL=0 (DECISIONS #80f) |
| 28 | Draw a sprite with TEST.ZTE=0 and ZBUF.ZMSK=0 over a known Z buffer and report whether Z changed. | ZTE=0 disables Z write (DECISIONS #80g) |
| 29 | Download a region whose size is not a multiple of 16 bytes and dump the last quadword the DMA writes. | download padding (DECISIONS #80e) |
| 30 | Measure the cycles between a CHCR.STR write and the channel's first memory read. | DMA start latency (DECISIONS #80a) |
| 31 | During a GS local->host download (TRXDIR 1, BUSDIR=1, VIF1 STAT.FDR=1), read VIF1 STAT.FQC and a few `lq` from 0x10005000 before and after a partial ch1 DIR=0 DMA; also whether VIF1 FBRST.RST or GIF CTRL.RST clears MSKPATH3. | VIF1 FIFO PIO download (DECISIONS #81) |
| 32 | Start a VU0 micro program that loops on vf1, then from the EE issue LQC2 vf1 / SQC2 vf2 and a plain CTC2 vi1 while it runs, and report whether the LQC2 completes before the program ends. | LQC2/SQC2 do not interlock with a running VU0 (DECISIONS #82a) |
| 33 | Time a 64-quadword XGKICK from the kick to GIF_STAT.APATH leaving PATH1, and store over the list's last quadword in the XGKICK delay slot to see whether the GIF reads the new value. | PATH1 rate and read-on-move (DECISIONS #82b) |
| 34 | In an INTC handler registered with gp = X, read $gp on entry after interrupting code whose gp is Y. | handler gp (DECISIONS #82d) |
| 35 | From a program with two threads, a semaphore, an INTC handler, an alarm and a SetSyscall override, call ExecPS2 into a second program and report: the thread and semaphore ids it gets first, whether the handler or alarm ever fires, GetEntryAddress/the syscall table for the overridden entry, SifGetReg(0x80000000..2), and argc/argv (is argv[0] the args as passed or an added name?). | ExecPS2 kept/reset state (DECISIONS #100) |
| 36 | DMA-read SPU2 RAM bytes 0000h-3FFFh while core 1 plays a ramp or noise voice: which capture area holds which signal, the ring size, and whether ring writes land one sample or two at a time. | SPU2 output capture (DECISIONS #149) |
| 37 | Put a DIRECT VIFcode at word 1 or 2 of a quadword with its GIF data right behind it (not quadword aligned) and record what PATH2 receives. | VIF DIRECT data alignment (DECISIONS #150) |
| 38 | Run UNPACK under CYCLE 0 and under STCYCL(0, n) for n > 0 with more data than needed and count the words VIF1 consumes; also read VIF0/VIF1 CYCLE right after a game boots. | VIF CL 0 writes and the BIOS CYCLE (DECISIONS #150) |
| 39 | Call FILEIO getstat on a `cdrom0:` file and a directory from the EE, and record the returned value and every byte of the 64-byte io_stat. | FILEIO getstat on cdrom (DECISIONS #151) |
| 40 | On a dual-layer DVD (e.g. Gran Turismo 4), call sceCdReadDvdDualInfo and record on_dual and layer1_start, plus the LSN of layer 1's volume descriptor. | DVD9 layer1_start (DECISIONS #151) |
| 41 | In a VU1 program, store to the GIFtag an XGKICK points at from the pair right after the XGKICK pair and from the pair after that, and record which store's value reaches the GS. | XGKICK read cycle (DECISIONS #152) |
| 42 | Execute MTIR vi1 then IBLTZ/IBEQ on vi1 in the next pair, and record whether the branch sees the old or the new value. | MTIR branch hazard (DECISIONS #152) |
| 43 | Load an IRX that dumps its own stack below the entry frame and argv's bytes past each string, from a disc boot. | IOP module entry stack and argv (DECISIONS #152) |
| 44 | While VU1 runs a program that reads data memory in a loop, UNPACK over that memory and record the cycle each quadword lands. | VIF1 UNPACK pace (DECISIONS #152) |
| 45 | Set core 0 IRQA to byte 800h with ATTR bit 6 and no voices keyed on, and record whether and how often the SPU2 IRQ fires and which signal (voice 1? sound data input?) appears in bytes 0000h-0FFFh of SPU RAM. | SPU2 voice capture areas (DECISIONS #154) |
