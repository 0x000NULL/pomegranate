// Hang-triage dump (M8, PS2EMU_PROMPT_PHASE2.md §1 "Hang triage is
// mechanical"): what `--summary` prints at a stop so that a hang reads off
// mechanically. "Both CPUs idle" is always a lost wakeup: the object nobody
// signals names the device.
//
// Sections (one item per line, each line prefixed so tools/sweep/triage.py
// and grep can pick them out; addresses and values in hex, cycles in EE
// cycles, -1 = never):
//   ee_threads: / ee_thread:     id, state, prio, pc, entry, wait object and its state
//   iop_threads: / iop_thread:   handle, state, prio, pc, entry (module), wait object
//   ee_intc: / ee_intc_line:     I_STAT, I_MASK; per line stat, mask, raises, last
//                                raise, acks, last ack (= last delivery), handler
//   ee_dmac: / ee_dmac_ch:       D_CTRL/D_STAT/D_PCR, INT1 edges; per channel
//                                STR/CIS/CIM, CHCR, QWC, MADR, TADR
//   iop_intc: / iop_intc_line:   I_STAT/I_MASK/I_CTRL; per line as above +
//                                the intrman handler
//   iop_dmac: / iop_dmac_ch:     DPCR/DICR/DPCR2/DICR2; per channel busy, CHCR,
//                                MADR, BCR, words left
//   sif:                         the SIF mailbox registers, queued SIF0 data,
//                                the IOP HLE's SIF1 inbox and SIF0 backlog
//   iop_callbacks: / iop_callback:  the queued library callbacks (DECISIONS #64)
//   rpc_ee_to_iop: / rpc_iop_to_ee: the last 8 calls/binds per direction, plus
//                                any older one still pending
//   idle:                        EE / IOP parked share over the last frames
//   triage_hint:                 pending RPCs, pending-but-masked lines, ...
//   triage:                      the verdict line, over the last 60 frames:
//                                "lost wakeup: nobody signals <objects>" (both
//                                CPUs parked > 90%; unanswered EE->IOP calls
//                                and their server threads first), "ee blocked,
//                                iop running", "ee polling, iop idle" (EE pc
//                                in one 64-byte window at every frame end),
//                                "ee running, iop idle", or "running"
//
// Reads only: nothing here changes machine state (it is safe to print and
// keep running). The interrupt / RPC / idle histories it reads are the
// diagnostic recorders of common/triage.h and Machine::TriageDiag.
#pragma once
#include <cstdio>
#include <string>

namespace ps2 {

class Machine;

/// The whole dump as text (ends with the "triage:" verdict line).
std::string triage_report(Machine& m);
inline void print_triage(FILE* f, Machine& m) { std::fputs(triage_report(m).c_str(), f); }

}  // namespace ps2
