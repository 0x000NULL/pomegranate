/* SPU2 voice playback, register level (lane S, M6): upload three ADPCM
 * blocks by PIO (TSA/DATA, halfword addresses), key voice 0 of core 0 on at
 * pitch 0x1000 and watch NAX walk the blocks (0x2800 -> 0x2808 -> 0x2810),
 * ENVX reach 0x7FFF (attack rate 0), the END flag set ENDX and drop the voice
 * back to its loop start with the envelope at 0, and an IRQA placed in the
 * second block raise INTC line 9 exactly once (the handler acknowledges by
 * clearing ATTR bit 6, as libsd/libspu2 do). Register offsets: ps2sdk
 * spu2regs.h / spu2_mmio_hwport.h. The output is audible: the voice is
 * routed to core 0's dry output, core 1 passes core 0 through (AVOL, MMIX
 * bits 3/2), both master volumes 0x3FFF. */
#include "irx_imports.h"

IRX_ID("iop_spu_voice", 1, 1);

#define R16(off) (*(volatile unsigned short *)(0xBF900000u + (off)))
#define CORE(c, off) R16(((c) << 10) + (off))
#define VP(c, v, off) R16(((c) << 10) + ((v) << 4) + (off))
#define VA(c, v, off) R16(((c) << 10) + 0x1C0 + (v) * 12 + (off))
#define VOL(c, off) R16(0x760 + (c) * 40 + (off))

static volatile int g_irqs;

static int spu_irq(void *arg) {
    (void)arg;
    g_irqs++;
    CORE(0, 0x19A) = CORE(0, 0x19A) & ~0x40; /* ATTR: IRQ enable off = acknowledge */
    return 1;
}

static void upload(unsigned hw, const unsigned short *data, int n) {
    int i;
    CORE(0, 0x1A8) = hw >> 16;
    CORE(0, 0x1AA) = hw & 0xFFFF;
    for (i = 0; i < n; i++) CORE(0, 0x1AC) = data[i];
}

int _start(int argc, char *argv[]) {
    /* Three blocks (filter 0, shift 0): a +/-0x3000 square, 28 samples each.
     * Flags: START on the first, END (no REPEAT) on the last. */
    static unsigned short blocks[24];
    unsigned short nax, last = 0xFFFF;
    int i, st, guard;
    (void)argc;
    (void)argv;
    printf("-- TEST BEGIN\n");
    for (i = 0; i < 24; i++) blocks[i] = 0xD3D3; /* nibbles 3, D: +0x3000, -0x3000 */
    blocks[0] = 0x0400;                         /* header 0, flags START */
    blocks[8] = 0x0000;
    blocks[16] = 0x0100;                        /* flags END */

    printf("statx: %x\n", CORE(0, 0x344) & 0x7FF);
    upload(0x2800, blocks, 24);

    CORE(0, 0x19A) = 0x8000;             /* SPU2 on, no transfer mode */
    CORE(0, 0x198) = 0xC00;              /* MMIX: voices -> dry L/R */
    CORE(0, 0x188) = 1;                  /* VMIXL voice 0 */
    CORE(0, 0x190) = 1;                  /* VMIXR voice 0 */
    CORE(1, 0x198) = 0x00C;              /* MMIX: external input (core 0) -> dry */
    VOL(1, 0x08) = 0x7FFF;               /* AVOLL/R */
    VOL(1, 0x0A) = 0x7FFF;
    VOL(0, 0x00) = 0x3FFF;               /* MVOLL/R */
    VOL(0, 0x02) = 0x3FFF;
    VOL(1, 0x00) = 0x3FFF;
    VOL(1, 0x02) = 0x3FFF;
    VP(0, 0, 0x0) = 0x3FFF;              /* VOLL/R */
    VP(0, 0, 0x2) = 0x3FFF;
    VP(0, 0, 0x4) = 0x1000;              /* PITCH 1.0 */
    VP(0, 0, 0x6) = 0x000F;              /* ADSR1: attack 0 linear, SL 15 */
    VP(0, 0, 0x8) = 0x1FC0;              /* ADSR2: sustain rate 0x7F (hold) */
    VA(0, 0, 0x0) = 0;                   /* SSA */
    VA(0, 0, 0x2) = 0x2800;

    CpuSuspendIntr(&st);
    RegisterIntrHandler(9, 1, spu_irq, 0);
    EnableIntr(9);
    CpuResumeIntr(st);
    CORE(0, 0x19C) = 0;                  /* IRQA = 0x280B (second block) */
    CORE(0, 0x19E) = 0x280B;
    CORE(0, 0x19A) = 0x8040;             /* IRQ enable */

    CORE(0, 0x340) = 0;                  /* clear ENDX */
    CORE(0, 0x1A0) = 1;                  /* KON voice 0 */
    for (guard = 0; guard < 200000 && !(CORE(0, 0x340) & 1); guard++) {
        nax = VA(0, 0, 0xA);
        if (nax != last) {
            printf("nax: %x full %d\n", nax, VP(0, 0, 0xA) == 0x7FFF);
            last = nax;
        }
    }
    printf("endx: %x nax %x lsax %x envx %x\n", CORE(0, 0x340) & 1, VA(0, 0, 0xA), VA(0, 0, 0x6), VP(0, 0, 0xA));
    printf("irqs: %d attr %x\n", g_irqs, CORE(0, 0x19A));

    CpuSuspendIntr(&st);
    ReleaseIntrHandler(9);
    CpuResumeIntr(st);
    printf("-- TEST END\n");
    return TEST_MODULE_NO_RESIDENT_END;
}
