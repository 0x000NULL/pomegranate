/* VU / VIF test-program helpers (M5). Freestanding, on top of gs_test.h.
 *
 * VIFcode layout (ps2tek "VIF"): bits 31 I, 30..24 CMD, 23..16 NUM,
 * 15..0 IMM. UNPACK: CMD = 0x60 | m 0x10 | vn << 2 | vl (vn 0 S, 1 V2,
 * 2 V3, 3 V4; vl 0 32-bit, 1 16-bit, 2 8-bit, 3 5-bit), IMM bits 9..0
 * address (quadwords), bit 14 USN, bit 15 FLG (address += TOPS, VIF1).
 * DIRECT/DIRECTHL data starts at the next quadword, MPG code at the next
 * doubleword; vb_align_direct()/vb_align_mpg() pad with NOPs so the code
 * word lands in the right slot.
 *
 * Microcode (the .vsm files next to each program) is assembled by the
 * ps2dev image's dvp-as and linked into .vudata; `extern u32 X_start[],
 * X_end[]` bracket a program.
 */
#pragma once
#include "gs_test.h"

/* --- DMAC channels 0 (VIF0) and 1 (VIF1) --------------------------------- */
#define D0_CHCR ((volatile u32*)0x10008000)
#define D0_MADR ((volatile u32*)0x10008010)
#define D0_QWC ((volatile u32*)0x10008020)
#define D1_CHCR ((volatile u32*)0x10009000)
#define D1_MADR ((volatile u32*)0x10009010)
#define D1_QWC ((volatile u32*)0x10009020)
#define D1_TADR ((volatile u32*)0x10009030)

#define VIF1_STAT ((volatile u32*)0x10003C00)
#define GIF_STAT ((volatile u32*)0x10003020)

#define VU0_MICRO ((volatile u32*)0x11000000)
#define VU0_DATA ((volatile u32*)0x11004000)
#define VU1_MICRO ((volatile u32*)0x11008000)
#define VU1_DATA ((volatile u32*)0x1100C000)

/* --- VIFcodes -------------------------------------------------------------- */
#define VIF_NOP 0x00000000u
#define VIF_STCYCL(cl, wl) ((0x01u << 24) | ((u32)(wl) << 8) | (u32)(cl))
#define VIF_OFFSET(o) ((0x02u << 24) | (u32)(o))
#define VIF_BASE(b) ((0x03u << 24) | (u32)(b))
#define VIF_ITOP(a) ((0x04u << 24) | (u32)(a))
#define VIF_STMOD(m) ((0x05u << 24) | (u32)(m))
#define VIF_MSKPATH3(m) ((0x06u << 24) | ((u32)(m) << 15))
#define VIF_MARK(v) ((0x07u << 24) | (u32)(v))
#define VIF_FLUSHE (0x10u << 24)
#define VIF_FLUSH (0x11u << 24)
#define VIF_FLUSHA (0x13u << 24)
#define VIF_MSCAL(a) ((0x14u << 24) | (u32)(a))
#define VIF_MSCALF(a) ((0x15u << 24) | (u32)(a))
#define VIF_MSCNT (0x17u << 24)
#define VIF_STMASK (0x20u << 24)
#define VIF_STROW (0x30u << 24)
#define VIF_STCOL (0x31u << 24)
#define VIF_MPG(num, addr) ((0x4Au << 24) | ((u32)((num) & 0xFF) << 16) | (u32)(addr))
#define VIF_DIRECT(qwc) ((0x50u << 24) | ((u32)(qwc) & 0xFFFF))
#define VIF_DIRECTHL(qwc) ((0x51u << 24) | ((u32)(qwc) & 0xFFFF))
#define UNPACK_S 0u
#define UNPACK_V2 1u
#define UNPACK_V3 2u
#define UNPACK_V4 3u
#define UNPACK_32 0u
#define UNPACK_16 1u
#define UNPACK_8 2u
#define UNPACK_5 3u
#define UNPACK_MASK 0x10u
#define UNPACK_USN (1u << 14)
#define UNPACK_FLG (1u << 15)
#define VIF_UNPACK(vn, vl, masked, num, addr_flags)                                                       \
    (((0x60u | ((masked) ? UNPACK_MASK : 0u) | ((u32)(vn) << 2) | (u32)(vl)) << 24) | ((u32)((num) & 0xFF) << 16) | \
     (u32)(addr_flags))

/* --- VIF packet builder ---------------------------------------------------- */
#define VB_WORDS 16384
static u32 g_vb[VB_WORDS] __attribute__((aligned(16)));
static u32 g_vb_n;

static inline void vb_reset(void) { g_vb_n = 0; }
static inline void vb_w(u32 w) { g_vb[g_vb_n++] = w; }
/* Pad so the next word written is at word index 3 of a quadword. */
static inline void vb_align_direct(void) {
    while ((g_vb_n & 3) != 3) vb_w(VIF_NOP);
}
/* Pad so the next word written is at an odd word index. */
static inline void vb_align_mpg(void) {
    if ((g_vb_n & 1) == 0) vb_w(VIF_NOP);
}
static inline void vb_pad_qw(void) {
    while (g_vb_n & 3) vb_w(VIF_NOP);
}
/* DIRECT with the current gs_test.h packet (g_pkt, whole quadwords). */
static inline void vb_direct_pkt(int hl) {
    if (g_pkt_n & 1) pk_u64(0);
    const u32 qwc = pk_qwc();
    vb_align_direct();
    vb_w(hl ? VIF_DIRECTHL(qwc) : VIF_DIRECT(qwc));
    const u32* s = (const u32*)g_pkt;
    for (u32 i = 0; i < qwc * 4; ++i) vb_w(s[i]);
}
/* MPG of the microcode [start, end) to micro address `addr` (doublewords). */
static inline void vb_mpg(const u32* start, const u32* end, u32 addr) {
    u32 ndw = (u32)(end - start) / 2;
    const u32* p = start;
    while (ndw) {
        const u32 n = ndw > 256 ? 256 : ndw;
        vb_align_mpg();
        vb_w(VIF_MPG(n, addr));
        for (u32 i = 0; i < n * 2; ++i) vb_w(*p++);
        addr += n;
        ndw -= n;
    }
}
static inline void vb_row(u32 a, u32 b, u32 c, u32 d) {
    vb_w(VIF_STROW);
    vb_w(a);
    vb_w(b);
    vb_w(c);
    vb_w(d);
}
static inline void vb_col(u32 a, u32 b, u32 c, u32 d) {
    vb_w(VIF_STCOL);
    vb_w(a);
    vb_w(b);
    vb_w(c);
    vb_w(d);
}
static inline void vb_mask(u32 m) {
    vb_w(VIF_STMASK);
    vb_w(m);
}
/* Raw bytes appended as whole words (zero padded). */
static inline void vb_bytes(const void* data, u32 n) {
    const u8* b = (const u8*)data;
    for (u32 i = 0; i < n; i += 4) {
        u32 w = 0;
        for (u32 k = 0; k < 4 && i + k < n; ++k) w |= (u32)b[i + k] << (8 * k);
        vb_w(w);
    }
}

/* Normal-mode DMA of g_vb to VIF1 (or VIF0) and wait. */
static inline void vif_send(unsigned n) {
    vb_pad_qw();
    __asm__ volatile("sync" ::: "memory");
    volatile u32* chcr = n ? D1_CHCR : D0_CHCR;
    volatile u32* madr = n ? D1_MADR : D0_MADR;
    volatile u32* qwc = n ? D1_QWC : D0_QWC;
    *madr = (u32)g_vb;
    *qwc = g_vb_n / 4;
    *chcr = 0x101;
    while (*chcr & 0x100) {
    }
}
/* Start without waiting (VIF1). */
static inline void vif1_kick(void) {
    vb_pad_qw();
    __asm__ volatile("sync" ::: "memory");
    *D1_MADR = (u32)g_vb;
    *D1_QWC = g_vb_n / 4;
    *D1_CHCR = 0x101;
}
static inline void vif1_wait(void) {
    while (*D1_CHCR & 0x100) {
    }
}

/* --- COP2 helpers ---------------------------------------------------------- */
static inline u32 vpu_stat(void) {
    u32 v;
    __asm__ volatile("cfc2 %0, $vi29" : "=r"(v));
    return v;
}
static inline void vu_wait(unsigned n) {
    const u32 bit = n ? 0x100u : 0x1u;
    while (vpu_stat() & bit) {
    }
}
static inline u32 f2u(float f) {
    union {
        float f;
        u32 u;
    } x;
    x.f = f;
    return x.u;
}
