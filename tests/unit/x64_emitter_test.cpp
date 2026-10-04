// The x86-64 emitter's AVX / AVX-512 forms (ee/jit/x64_emitter.h, Speed III,
// DECISIONS #104) against GNU as: every expected byte string below is what
// `as` (binutils, the build container) assembled from the Intel-syntax line
// beside it. Operands cover xmm0-15 in every field, so both VEX forms
// (C5 and C4) and the inverted R/X/B/vvvv bits are exercised.
#define DOCTEST_CONFIG_NO_EXCEPTIONS_BUT_WITH_ALL_ASSERTS
#include <doctest.h>

#include <initializer_list>
#include <vector>

#include "ee/jit/x64_emitter.h"

using namespace ps2;
using namespace ps2::ee::jit;

namespace {

/// Emits one instruction and compares its bytes.
template <class F>
void expect(F&& emit, std::initializer_list<unsigned> want) {
    X64 a;
    emit(a);
    const std::vector<u8> w(want.begin(), want.end());
    CHECK(a.code == w);
}

}  // namespace

TEST_CASE("x64 emitter: VEX moves and loads") {
    expect([](X64& a) { a.vmovdqu_load(1, mem(R14, 0x40)); }, {0xc4, 0xc1, 0x7a, 0x6f, 0x4e, 0x40});
    expect([](X64& a) { a.vmovdqu_load(9, mem(RAX, RCX, 4, 0x200)); },
           {0xc5, 0x7a, 0x6f, 0x8c, 0x88, 0x00, 0x02, 0x00, 0x00});
    expect([](X64& a) { a.vmovdqu_store(mem(R14, 0x40), 12); }, {0xc4, 0x41, 0x7a, 0x7f, 0x66, 0x40});
    expect([](X64& a) { a.vmovdqu_store(mem(RSP, 16), 6); }, {0xc5, 0xfa, 0x7f, 0x74, 0x24, 0x10});
    expect([](X64& a) { a.vmovdqa(2, 10); }, {0xc5, 0x79, 0x7f, 0xd2});
    expect([](X64& a) { a.vmovdqa(11, 3); }, {0xc5, 0x79, 0x6f, 0xdb});
    expect([](X64& a) { a.vpbroadcastd(3, mem(R14, 0x30c)); }, {0xc4, 0xc2, 0x79, 0x58, 0x9e, 0x0c, 0x03, 0x00, 0x00});
    expect([](X64& a) { a.vpbroadcastd(13, 2); }, {0xc4, 0x62, 0x79, 0x58, 0xea});
    expect([](X64& a) { a.vmovd_to(RAX, 9); }, {0xc5, 0x79, 0x7e, 0xc8});
    expect([](X64& a) { a.vmovd_to(R11, 2); }, {0xc4, 0xc1, 0x79, 0x7e, 0xd3});
    expect([](X64& a) { a.vmovd_from(3, R9); }, {0xc4, 0xc1, 0x79, 0x6e, 0xd9});
    expect([](X64& a) { a.vzeroupper(); }, {0xc5, 0xf8, 0x77});
}

TEST_CASE("x64 emitter: VEX integer ops, shifts, shuffles, blends, masks") {
    expect([](X64& a) { a.vop(VPAND, 0, 1, 2); }, {0xc5, 0xf1, 0xdb, 0xc2});
    expect([](X64& a) { a.vop(VPANDN, 8, 9, 15); }, {0xc4, 0x41, 0x31, 0xdf, 0xc7});
    expect([](X64& a) { a.vop(VPOR, 3, 12, 4); }, {0xc5, 0x99, 0xeb, 0xdc});
    expect([](X64& a) { a.vop(VPXOR, 5, 5, mem(R14, 0x210)); }, {0xc4, 0xc1, 0x51, 0xef, 0xae, 0x10, 0x02, 0x00, 0x00});
    expect([](X64& a) { a.vop(VPADDD, 1, 2, 10); }, {0xc4, 0xc1, 0x69, 0xfe, 0xca});
    expect([](X64& a) { a.vop(VPSUBD, 10, 2, 1); }, {0xc5, 0x69, 0xfa, 0xd1});
    expect([](X64& a) { a.vop(VPCMPEQD, 7, 8, 9); }, {0xc4, 0xc1, 0x39, 0x76, 0xf9});
    expect([](X64& a) { a.vop(VPCMPGTD, 4, 4, mem(RBX, R13, 8, 8)); }, {0xc4, 0xa1, 0x59, 0x66, 0x64, 0xeb, 0x08});
    expect([](X64& a) { a.vshift(VPSRLD, 1, 2, 23); }, {0xc5, 0xf1, 0x72, 0xd2, 0x17});
    expect([](X64& a) { a.vshift(VPSRAD, 11, 12, 31); }, {0xc4, 0xc1, 0x21, 0x72, 0xe4, 0x1f});
    expect([](X64& a) { a.vshift(VPSLLD, 3, 9, 6); }, {0xc4, 0xc1, 0x61, 0x72, 0xf1, 0x06});
    expect([](X64& a) { a.vpshufd(2, 10, 0x55); }, {0xc4, 0xc1, 0x79, 0x70, 0xd2, 0x55});
    expect([](X64& a) { a.vpshufd(12, 3, 0x1b); }, {0xc5, 0x79, 0x70, 0xe3, 0x1b});
    expect([](X64& a) { a.vpblendvb(1, 2, 3, 4); }, {0xc4, 0xe3, 0x69, 0x4c, 0xcb, 0x40});
    expect([](X64& a) { a.vpblendvb(9, 10, 11, 12); }, {0xc4, 0x43, 0x29, 0x4c, 0xcb, 0xc0});
    expect([](X64& a) { a.vmovmskps(RAX, 9); }, {0xc4, 0xc1, 0x78, 0x50, 0xc1});
    expect([](X64& a) { a.vmovmskps(R10, 1); }, {0xc5, 0x78, 0x50, 0xd1});
    expect([](X64& a) { a.vpmovmskb(RCX, 14); }, {0xc4, 0xc1, 0x79, 0xd7, 0xce});
    expect([](X64& a) { a.vptest(1, 12); }, {0xc4, 0xc2, 0x79, 0x17, 0xcc});
}

TEST_CASE("x64 emitter: EVEX.512 add and multiply with {rz-sae}") {
    expect([](X64& a) { a.vaddps_rz(1, 2, 3); }, {0x62, 0xf1, 0x6c, 0x78, 0x58, 0xcb});
    expect([](X64& a) { a.vaddps_rz(9, 10, 11); }, {0x62, 0x51, 0x2c, 0x78, 0x58, 0xcb});
    expect([](X64& a) { a.vmulps_rz(0, 15, 8); }, {0x62, 0xd1, 0x04, 0x78, 0x59, 0xc0});
    expect([](X64& a) { a.vmulps_rz(12, 4, 5); }, {0x62, 0x71, 0x5c, 0x78, 0x59, 0xe5});
}
