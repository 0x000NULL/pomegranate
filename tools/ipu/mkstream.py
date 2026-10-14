#!/usr/bin/env python3
"""Encode a small known picture as MPEG-2 intra macroblocks for the IPU test
program (tests/mips/ee/ipu_idec.c) and write tests/mips/ee/ipu_stream.h.

    python tools/ipu/mkstream.py            (from the repo root)

Everything here follows ITU-T H.262 (2000): BT.601 colour conversion (6.3.6,
table 6-9 entries 5/6: KR 0.299, KB 0.114, Y 16..235, Cb/Cr 16..240), 4:2:0
chroma, the forward DCT of annex A, intra quantisation inverted from 7.4
(default intra matrix of 6.3.11, sent in zigzag order per 7.3.1), the intra
DC differential of 7.2.1 and the VLC tables of annex B (B.1, B.2, B.12,
B.13, B.14 and the B.16 escape). The host-float maths is fine here: this is
an offline generator, not emulation.

Stream 1 (IDEC): 16 macroblocks of a 64x64 picture in raster order, each
    macroblock_address_increment "1" (none before the first: the IPU
    expects the host to have read it, C2), macroblock_type "1" (Intra, B.2), six
    blocks, no quantiser change (the IDEC option carries QSC), then zero
    padding to a byte and the sequence_end_code 000001B7 - the 23 zero bits
    end IDEC with SCD. One slice: the DC predictors run across all
    macroblocks (the IPU resets them only at the command start).
Stream 2 (BDEC): macroblock 0's six blocks alone (BDEC with DCR resets the
    predictors, so the bits are identical to macroblock 0 in stream 1).

Picture: top-left quadrant red, top-right green, bottom-left blue,
bottom-right yellow, a white disc of radius 18 at the centre and a black
diagonal bar through the bottom-right quadrant. Macroblock 0 (0..15, 0..15)
is flat red (200, 40, 40): DC only, so its decode is exact and hand-checkable.
"""
import math
import os
import sys

W = H = 64
QSC = 2           # quantiser_scale_code; linear q_scale_type -> quantiser_scale 4
QS = 2 * QSC

# H.262 6.3.11 default intra matrix, natural order.
DEFAULT_INTRA = [
    8, 16, 19, 22, 26, 27, 29, 34,
    16, 16, 22, 24, 27, 29, 34, 37,
    19, 22, 26, 27, 29, 34, 34, 38,
    22, 22, 26, 27, 29, 34, 37, 40,
    22, 26, 27, 29, 32, 35, 40, 48,
    26, 27, 29, 32, 35, 40, 48, 58,
    26, 27, 29, 34, 38, 46, 56, 69,
    27, 29, 35, 38, 46, 56, 69, 83,
]

# Figure 7-2 scan[0][v][u]: the scan position of raster (v, u).
FIG_7_2 = [
    [0, 1, 5, 6, 14, 15, 27, 28], [2, 4, 7, 13, 16, 26, 29, 42],
    [3, 8, 12, 17, 25, 30, 41, 43], [9, 11, 18, 24, 31, 40, 44, 53],
    [10, 19, 23, 32, 39, 45, 52, 54], [20, 22, 33, 38, 46, 51, 55, 60],
    [21, 34, 37, 47, 50, 56, 59, 61], [35, 36, 48, 49, 57, 58, 62, 63],
]
ZIGZAG = [0] * 64  # scan position -> raster index
for v in range(8):
    for u in range(8):
        ZIGZAG[FIG_7_2[v][u]] = v * 8 + u

# B.12 / B.13 dct_dc_size codes.
DC_LUM = ["100", "00", "01", "101", "110", "1110", "11110", "111110", "1111110",
          "11111110", "111111110", "111111111"]
DC_CHROM = ["00", "01", "10", "110", "1110", "11110", "111110", "1111110",
            "11111110", "111111110", "1111111110", "1111111111"]

# B.14 (subset: the shorter codes; anything else uses the escape of B.16).
# (run, level) -> code without the sign bit.
B14 = {
    (0, 1): "11", (1, 1): "011", (0, 2): "0100", (2, 1): "0101",
    (0, 3): "00101", (3, 1): "00111", (4, 1): "00110", (1, 2): "000110",
    (5, 1): "000111", (6, 1): "000101", (7, 1): "000100", (0, 4): "0000110",
    (2, 2): "0000100", (8, 1): "0000111", (9, 1): "0000101",
    (0, 5): "00100110", (0, 6): "00100001", (1, 3): "00100101", (3, 2): "00100100",
    (10, 1): "00100111", (11, 1): "00100011", (12, 1): "00100010", (13, 1): "00100000",
    (0, 7): "0000001010", (1, 4): "0000001100", (2, 3): "0000001011", (4, 2): "0000001111",
    (5, 2): "0000001001", (14, 1): "0000001110", (15, 1): "0000001101", (16, 1): "0000001000",
}
EOB = "10"
ESCAPE = "000001"


class Bits:
    def __init__(self):
        self.bits = []

    def put(self, s):
        self.bits.extend(c for c in s if c in "01")

    def put_uint(self, v, n):
        self.put(format(v & ((1 << n) - 1), "0%db" % n))

    def bytes(self):
        b = self.bits + ["0"] * (-len(self.bits) % 8)
        return bytes(int("".join(b[i:i + 8]), 2) for i in range(0, len(b), 8))


def picture():
    img = []
    for y in range(H):
        row = []
        for x in range(W):
            if x < 32 and y < 32:
                c = (200, 40, 40)
            elif y < 32:
                c = (40, 190, 60)
            elif x < 32:
                c = (40, 60, 200)
            else:
                c = (230, 210, 40)
            if (x - 31.5) ** 2 + (y - 31.5) ** 2 <= 18 * 18:
                c = (235, 235, 235)
            if x >= 36 and y >= 36 and abs((x - 36) - (y - 36)) <= 2:
                c = (16, 16, 16)
            row.append(c)
        img.append(row)
    return img


def rgb_to_ycbcr(r, g, b):
    y = 16 + (65.481 * r + 128.553 * g + 24.966 * b) / 255
    cb = 128 + (-37.797 * r - 74.203 * g + 112.0 * b) / 255
    cr = 128 + (112.0 * r - 93.786 * g - 18.214 * b) / 255
    return y, cb, cr


def clamp(v, lo, hi):
    return lo if v < lo else hi if v > hi else v


COS = [[(math.sqrt(0.125) if k == 0 else 0.5) * math.cos((2 * n + 1) * k * math.pi / 16)
        for n in range(8)] for k in range(8)]


def fdct(blk):
    out = [0.0] * 64
    for v in range(8):
        for u in range(8):
            s = 0.0
            for y in range(8):
                for x in range(8):
                    s += COS[u][x] * COS[v][y] * blk[y * 8 + x]
            out[v * 8 + u] = s
    return out


def idct(coef):
    out = [0.0] * 64
    for y in range(8):
        for x in range(8):
            s = 0.0
            for v in range(8):
                for u in range(8):
                    s += COS[u][x] * COS[v][y] * coef[v * 8 + u]
            out[y * 8 + x] = s
    return out


def rnd(v):
    return int(math.floor(v + 0.5)) if v >= 0 else -int(math.floor(-v + 0.5))


def quantise(blk):
    """Returns QF (natural order): DC = round(F/8) (intra_dc_precision 0), AC
    inverted from F'' = (2 * QF * W * qs) / 32."""
    f = fdct(blk)
    qf = [0] * 64
    qf[0] = clamp(rnd(f[0] / 8), 0, 255)
    for i in range(1, 64):
        qf[i] = clamp(rnd(f[i] * 16 / (DEFAULT_INTRA[i] * QS)), -2047, 2047)
    return qf


def dequant_ref(qf):
    """H.262 7.4 for an intra block (used only for the PSNR report)."""
    f = [0] * 64
    f[0] = qf[0] * 8
    s = f[0]
    for i in range(1, 64):
        v = int((2 * qf[i] * DEFAULT_INTRA[i] * QS) / 32)
        f[i] = clamp(v, -2048, 2047)
        s += f[i]
    if s % 2 == 0:
        f[63] ^= 1
    return f


def put_dc(bits, diff, table):
    size = 0 if diff == 0 else abs(diff).bit_length()
    bits.put(table[size])
    if size:
        bits.put_uint(diff if diff > 0 else diff + (1 << size) - 1, size)


def put_block(bits, qf, cc, pred):
    diff = qf[0] - pred[cc]
    pred[cc] = qf[0]
    put_dc(bits, diff, DC_LUM if cc == 0 else DC_CHROM)
    run = 0
    for n in range(1, 64):
        level = qf[ZIGZAG[n]]
        if level == 0:
            run += 1
            continue
        code = B14.get((run, abs(level)))
        if code:
            bits.put(code)
            bits.put("1" if level < 0 else "0")
        else:
            bits.put(ESCAPE)
            bits.put_uint(run, 6)
            bits.put_uint(level, 12)
        run = 0
    bits.put(EOB)


def macroblocks(img):
    """Per macroblock: six QF blocks (Y0..Y3, Cb, Cr)."""
    ycc = [[rgb_to_ycbcr(*img[y][x]) for x in range(W)] for y in range(H)]
    mbs = []
    for my in range(H // 16):
        for mx in range(W // 16):
            blocks = []
            for b in range(4):
                x0, y0 = mx * 16 + (b & 1) * 8, my * 16 + (b >> 1) * 8
                blocks.append(quantise([ycc[y0 + j][x0 + i][0] for j in range(8) for i in range(8)]))
            for comp in (1, 2):
                blk = []
                for j in range(8):
                    for i in range(8):
                        x, y = mx * 16 + 2 * i, my * 16 + 2 * j
                        blk.append((ycc[y][x][comp] + ycc[y][x + 1][comp] + ycc[y + 1][x][comp] +
                                    ycc[y + 1][x + 1][comp]) / 4)
                blocks.append(quantise(blk))
            mbs.append(blocks)
    return mbs


def c_array(name, data):
    lines = []
    for i in range(0, len(data), 16):
        lines.append("    " + ", ".join("0x%02x" % b for b in data[i:i + 16]) + ",")
    return "static const u8 %s[%d] __attribute__((aligned(16))) = {\n%s\n};\n" % (name, len(data), "\n".join(lines))


def main():
    root = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
    img = picture()
    mbs = macroblocks(img)

    idec = Bits()
    pred = [128, 128, 128]
    for blocks in mbs:
        if blocks is not mbs[0]:
            idec.put("1")  # macroblock_address_increment 1 (B.1); none before the first (C2)
        idec.put("1")  # macroblock_type Intra (B.2)
        for b, qf in enumerate(blocks):
            put_block(idec, qf, 0 if b < 4 else b - 3, pred)
    idec_bits = len(idec.bits)
    while len(idec.bits) % 8:
        idec.put("0")
    idec.put_uint(0x000001B7, 32)
    idec_bytes = idec.bytes()
    idec_bytes += bytes(-len(idec_bytes) % 16 + 16)  # whole quadwords + one zero quadword

    bdec = Bits()
    pred = [128, 128, 128]
    for b, qf in enumerate(mbs[0]):
        put_block(bdec, qf, 0 if b < 4 else b - 3, pred)
    bdec_bits = len(bdec.bits)
    while len(bdec.bits) % 8:
        bdec.put("0")
    bdec.put_uint(0x000001B7, 32)
    bdec_bytes = bdec.bytes()
    bdec_bytes += bytes(-len(bdec_bytes) % 16 + 16)

    iq = bytes(DEFAULT_INTRA[ZIGZAG[n]] for n in range(64))

    # Reference decode (float IDCT) for the PSNR report and macroblock 0's colour.
    err = 0.0
    for mi, blocks in enumerate(mbs):
        rec = [[clamp(rnd(v), 0, 255) for v in idct(dequant_ref(qf))] for qf in blocks]
        mx, my = mi % 4, mi // 4
        for j in range(16):
            for i in range(16):
                yv = rec[(j >> 3) * 2 + (i >> 3)][(j & 7) * 8 + (i & 7)]
                src = rgb_to_ycbcr(*img[my * 16 + j][mx * 16 + i])[0]
                err += (yv - src) ** 2
    psnr = 10 * math.log10(255 ** 2 / (err / (W * H)))
    y0, cb0, cr0 = mbs[0][0][0], mbs[0][4][0], mbs[0][5][0]

    out = []
    out.append("/* Generated by tools/ipu/mkstream.py - do not edit. H.262 intra\n")
    out.append(" * macroblocks of a 64x64 picture (see the script for the picture and\n")
    out.append(" * the encoding rules). Luma PSNR of a float reference decode: %.1f dB.\n" % psnr)
    out.append(" * Macroblock 0 is flat: Y %d, Cb %d, Cr %d (source RGB 200,40,40). */\n" % (y0, cb0, cr0))
    out.append("#pragma once\n#include \"ps2test.h\"\n\n")
    out.append("#define IPU_IMG_W %d\n#define IPU_IMG_H %d\n#define IPU_QSC %d\n" % (W, H, QSC))
    out.append("#define IPU_MB0_Y %d\n#define IPU_MB0_CB %d\n#define IPU_MB0_CR %d\n" % (y0, cb0, cr0))
    out.append("#define IPU_IDEC_BITS %d /* macroblock data, before the padding */\n" % idec_bits)
    out.append("#define IPU_IDEC_QWC %d\n" % (len(idec_bytes) // 16))
    out.append("#define IPU_BDEC_BITS %d\n" % bdec_bits)
    out.append("#define IPU_BDEC_QWC %d\n\n" % (len(bdec_bytes) // 16))
    out.append("/* H.262 6.3.11 default intra matrix in zigzag order (SETIQ input). */\n")
    out.append(c_array("ipu_iq_intra", iq))
    out.append("\n")
    out.append(c_array("ipu_idec_stream", idec_bytes))
    out.append("\n")
    out.append(c_array("ipu_bdec_stream", bdec_bytes))
    path = os.path.join(root, "tests", "mips", "ee", "ipu_stream.h")
    with open(path, "w", newline="\n") as f:
        f.write("".join(out))
    print("wrote %s: IDEC %d bits (%d qw), BDEC %d bits (%d qw), luma PSNR %.1f dB, MB0 Y %d Cb %d Cr %d"
          % (path, idec_bits, len(idec_bytes) // 16, bdec_bits, len(bdec_bytes) // 16, psnr, y0, cb0, cr0))
    return 0


if __name__ == "__main__":
    sys.exit(main())
