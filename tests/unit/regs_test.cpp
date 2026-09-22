// Compile-time checks over the EE and IOP register maps. The point of this
// file is that both headers build under the strict flag set and that a few
// load-bearing addresses match the documentation they were transcribed from.
#define DOCTEST_CONFIG_NO_EXCEPTIONS_BUT_WITH_ALL_ASSERTS
#include <doctest.h>

#include "ee/ee_regs.h"
#include "iop/iop_regs.h"

namespace {

using ps2::u32;
using ps2::u64;

// --- EE ---------------------------------------------------------------------
static_assert(ps2::ee::EE_CLOCK_HZ == 294'912'000);
static_assert(ps2::ee::BUS_CLOCK_HZ == 147'456'000);
static_assert(ps2::ee::IOP_CLOCK_HZ == 36'864'000);

static_assert(ps2::ee::timer::T0_COUNT == 0x10000000);
static_assert(ps2::ee::timer::T1_MODE == 0x10000810);
static_assert(ps2::ee::timer::T2_COMP == 0x10001020);
static_assert(ps2::ee::timer::T3_MODE == 0x10001810);
static_assert(ps2::ee::timer::base(3) + ps2::ee::timer::COMP == ps2::ee::timer::T3_COMP);
static_assert(ps2::ee::timer::mode::CUE == 0x80);
static_assert(ps2::ee::timer::mode::OVFF == 0x800);

static_assert(ps2::ee::ipu::CMD == 0x10002000);
static_assert(ps2::ee::ipu::OUT_FIFO == 0x10007000);
static_assert(ps2::ee::ipu::IN_FIFO == 0x10007010);
static_assert(ps2::ee::gif::CTRL == 0x10003000);
static_assert(ps2::ee::gif::STAT == 0x10003020);
static_assert(ps2::ee::gif::FIFO == 0x10006000);
static_assert(ps2::ee::vif::VIF0_STAT == 0x10003800);
static_assert(ps2::ee::vif::VIF1_STAT == 0x10003C00);
static_assert(ps2::ee::vif::base(1) + ps2::ee::vif::TOP == ps2::ee::vif::VIF1_TOP);
static_assert(ps2::ee::vif::VIF1_TOP == 0x10003CE0);
static_assert(ps2::ee::vif::VIF0_FIFO == 0x10004000);
static_assert(ps2::ee::vif::VIF1_FIFO == 0x10005000);
static_assert(ps2::ee::vif::cmd::UNPACK == 0x60);
static_assert(ps2::ee::vif::cmd::DIRECT == 0x50);

static_assert(ps2::ee::dmac::VIF0_BASE == 0x10008000);
static_assert(ps2::ee::dmac::GIF_BASE == 0x1000A000);
static_assert(ps2::ee::dmac::SIF1_BASE == 0x1000C400);
static_assert(ps2::ee::dmac::TO_SPR_BASE == 0x1000D400);
static_assert(ps2::ee::dmac::channel_base(ps2::ee::dmac::CH_FROM_IPU) == 0x1000B000);
static_assert(ps2::ee::dmac::channel_base(ps2::ee::dmac::CH_TO_SPR) + ps2::ee::dmac::SADR == 0x1000D480);
static_assert(ps2::ee::dmac::D_CTRL == 0x1000E000);
static_assert(ps2::ee::dmac::D_STAT == 0x1000E010);
static_assert(ps2::ee::dmac::D_PCR == 0x1000E020);
static_assert(ps2::ee::dmac::D_SQWC == 0x1000E030);
static_assert(ps2::ee::dmac::D_RBSR == 0x1000E040);
static_assert(ps2::ee::dmac::D_RBOR == 0x1000E050);
static_assert(ps2::ee::dmac::D_STADR == 0x1000E060);
static_assert(ps2::ee::dmac::D_ENABLER == 0x1000F520);
static_assert(ps2::ee::dmac::D_ENABLEW == 0x1000F590);
static_assert(ps2::ee::dmac::chcr::STR == 0x100);
static_assert(ps2::ee::dmac::chcr::TIE == 0x80);
static_assert(ps2::ee::dmac::chcr_str(0x105));
static_assert(!ps2::ee::dmac::chcr_str(0x005));
static_assert(ps2::ee::dmac::chcr_mod(0x105) == 1);
static_assert(ps2::ee::dmac::stat::cim(ps2::ee::dmac::CH_GIF) == (1u << 18));
static_assert(ps2::ee::dmac::stat::BEIS == (1u << 15));

// DMAtag decode: REF tag, QWC=3, IRQ, ADDR=0x00100010 in RAM.
static_assert(ps2::ee::dmatag::tag_id(u64{0x00100010} << 32 | 0x8000'0000u | (3u << 28) | 3u) == ps2::ee::dmatag::id::REF);
static_assert(ps2::ee::dmatag::qwc((3u << 28) | 3u) == 3);
static_assert(ps2::ee::dmatag::irq(u64{1} << 31));
static_assert(ps2::ee::dmatag::addr(u64{0x00100010} << 32) == 0x00100010);
static_assert(!ps2::ee::dmatag::spr(u64{0x00100010} << 32));
static_assert(ps2::ee::dmatag::spr(u64{1} << 63));
static_assert(ps2::ee::dmatag::id::REFE == 0 && ps2::ee::dmatag::id::END == 7);

static_assert(ps2::ee::intc::I_STAT == 0x1000F000);
static_assert(ps2::ee::intc::I_MASK == 0x1000F010);
static_assert(ps2::ee::intc::TIMER3 == 12);
static_assert(ps2::ee::intc::VU0WD == 14);
static_assert(ps2::ee::sio::TXFIFO == 0x1000F180);
static_assert(ps2::ee::sif::MSCOM == 0x1000F200);
static_assert(ps2::ee::sif::BD6 == 0x1000F260);

static_assert(ps2::ee::cop0::STATUS == 12 && ps2::ee::cop0::CAUSE == 13);
static_assert(ps2::ee::cop0::status::EIE == (1u << 16));
static_assert(ps2::ee::cop0::status::EDI == (1u << 17));
static_assert(ps2::ee::cop0::status::IM2 == (1u << 10));
static_assert(ps2::ee::cop0::cause::BD == (1u << 31));
static_assert(ps2::ee::cop0::exc::SYSCALL == 8);

static_assert(ps2::ee::gs::PMODE == 0x12000000);
static_assert(ps2::ee::gs::BGCOLOR == 0x120000E0);
static_assert(ps2::ee::gs::CSR == 0x12001000);
static_assert(ps2::ee::gs::IMR == 0x12001010);
static_assert(ps2::ee::gs::BUSDIR == 0x12001040);
static_assert(ps2::ee::gs::SIGLBLID == 0x12001080);
static_assert(ps2::ee::gs::csr::VSINT == 8);
static_assert(ps2::ee::gs::imr::VSMSK == (u64{1} << 11));
static_assert(ps2::ee::gs::display::dw(u64{639} << 32) == 639);
static_assert(ps2::ee::gs::dispfb::fbw(u64{10} << 9) == 10);

static_assert(ps2::ee::giftag::reg_descriptor(0x0000'0000'0000'0E51ull, 0) == 1);
static_assert(ps2::ee::giftag::reg_descriptor(0x0000'0000'0000'0E51ull, 2) == 0xE);
static_assert(ps2::ee::bits(0xABCD'1234u, 8, 15) == 0x12);
static_assert(ps2::ee::bits(0xFFFF'FFFFu, 0, 31) == 0xFFFF'FFFFu);

// --- IOP --------------------------------------------------------------------
static_assert(ps2::iop::IOP_CLOCK_HZ == 36'864'000);
static_assert(ps2::iop::intc::I_STAT == 0x1F801070);
static_assert(ps2::iop::intc::I_MASK == 0x1F801074);
static_assert(ps2::iop::intc::I_CTRL == 0x1F801078);
static_assert(ps2::iop::intc::SIO2 == 17);
static_assert(ps2::iop::intc::USB == 22);
static_assert(ps2::iop::intc::timer_line(2) == 6 && ps2::iop::intc::timer_line(3) == 14);

static_assert(ps2::iop::dma::channel_base(ps2::iop::dma::CH_CDVD) == 0x1F8010B0);
static_assert(ps2::iop::dma::channel_base(ps2::iop::dma::CH_SIF0) == 0x1F801520);
static_assert(ps2::iop::dma::SIF0_BASE + ps2::iop::dma::TADR == 0x1F80152C);
static_assert(ps2::iop::dma::SIO2_OUT_BASE == 0x1F801550);
static_assert(ps2::iop::dma::DPCR == 0x1F8010F0);
static_assert(ps2::iop::dma::DICR == 0x1F8010F4);
static_assert(ps2::iop::dma::DPCR2 == 0x1F801570);
static_assert(ps2::iop::dma::DICR2 == 0x1F801574);
static_assert(ps2::iop::dma::dpcr_enable_bit(3) == 0x8000);
static_assert(ps2::iop::dma::dpcr_enable_bit(9) == 0x800);
static_assert(ps2::iop::dma::uses_dpcr2(9) && !ps2::iop::dma::uses_dpcr2(6));
static_assert(ps2::iop::dma::dicr::flag_bit(3) == (1u << 27));
static_assert(ps2::iop::dma::dicr2::flag_bit(10) == (1u << 27));
static_assert(ps2::iop::dma::chcr::START == (1u << 24));
static_assert(ps2::iop::dma::chcr_mode(0x01000201) == 1);
static_assert(ps2::iop::dma::bcr::size_words(0x00200000) == 0x10000);
static_assert(ps2::iop::dma::bcr::count(0x00200010) == 0x20);

static_assert(ps2::iop::timer::T0_COUNT == 0x1F801100);
static_assert(ps2::iop::timer::T2_TARGET == 0x1F801128);
static_assert(ps2::iop::timer::T3_COUNT == 0x1F801480);
static_assert(ps2::iop::timer::T5_TARGET == 0x1F8014A8);
static_assert(ps2::iop::timer::base(5) + ps2::iop::timer::TARGET == ps2::iop::timer::T5_TARGET);
static_assert(ps2::iop::timer::mode::PRESCALE_DIV[3] == 256);

static_assert(ps2::iop::cdvd::N_COMMAND == 0x1F402004);
static_assert(ps2::iop::cdvd::I_STAT == 0x1F402008);
static_assert(ps2::iop::cdvd::DISC_TYPE == 0x1F40200F);
static_assert(ps2::iop::cdvd::S_COMMAND == 0x1F402016);
static_assert(ps2::iop::cdvd::S_RESULT == 0x1F402018);
static_assert(ps2::iop::cdvd::disc_type::PS2_DVD == 0x14);
static_assert(ps2::iop::cdvd::ncmd::READ_CD == 0x06);
static_assert(ps2::iop::cdvd::scmd::READ_RTC == 0x08);

static_assert(ps2::iop::sio2::SEND3 == 0x1F808200);
static_assert(ps2::iop::sio2::send2(3) == 0x1F80825C);
static_assert(ps2::iop::sio2::FIFO_IN == 0x1F808260);
static_assert(ps2::iop::sio2::CTRL == 0x1F808268);
static_assert(ps2::iop::sio2::RECV3 == 0x1F808274);
static_assert(ps2::iop::sio2::ISTAT == 0x1F808280);
static_assert(ps2::iop::sio2::pad::CMD_READ_DATA == 0x42);
static_assert(ps2::iop::sio2::pad::button::CROSS == 0x4000);

static_assert(ps2::iop::spu2::core_base(1) == 0x1F900400);
static_assert(ps2::iop::spu2::voice::reg(0, 23, ps2::iop::spu2::voice::VOLXR) == 0x1F90017E);
static_assert(ps2::iop::spu2::voice::addr_reg(1, 0, ps2::iop::spu2::voice::SSA_HI) == 0x1F9005C0);
static_assert(ps2::iop::spu2::core::reg(1, ps2::iop::spu2::core::ATTR) == 0x1F90059A);
static_assert(ps2::iop::spu2::core::reg(0, ps2::iop::spu2::core::ADMAS) == 0x1F9001B0);
static_assert(ps2::iop::spu2::core::reg(1, ps2::iop::spu2::core::ENDX_HI) == 0x1F900740);
static_assert(ps2::iop::spu2::core::reg(1, ps2::iop::spu2::core::STATX) == 0x1F900744);
static_assert(ps2::iop::spu2::vol::base(0) + ps2::iop::spu2::vol::MVOLL == 0x1F900760);
static_assert(ps2::iop::spu2::vol::base(1) + ps2::iop::spu2::vol::MVOLL == 0x1F900788);
static_assert(ps2::iop::spu2::dma_base(1) == 0x1F801500);

static_assert(ps2::iop::sif::MSCOM == 0x1D000000);
static_assert(ps2::iop::sif::CTRL == 0x1D000040);
static_assert(ps2::iop::sif::MSCOM - ps2::iop::sif::BASE == ps2::ee::sif::MSCOM - ps2::ee::sif::BASE);
static_assert(ps2::iop::sif::SMFLG - ps2::iop::sif::BASE == ps2::ee::sif::SMFLG - ps2::ee::sif::BASE);

}  // namespace

TEST_CASE("register maps: cross-header invariants") {
    // EE and IOP agree on the shared clock ratio.
    CHECK(ps2::ee::IOP_CLOCK_HZ == ps2::iop::IOP_CLOCK_HZ);
    CHECK(ps2::ee::EE_CYCLES_PER_IOP_CYCLE == 8);
    // Every EE DMAC channel base is 16-byte aligned and inside the I/O window.
    for (unsigned ch = 0; ch < ps2::ee::dmac::NUM_CHANNELS; ++ch) {
        const u32 base = ps2::ee::dmac::channel_base(ch);
        CHECK((base & 0xF) == 0);
        CHECK(base >= ps2::ee::mem::IO_BASE);
        CHECK(base < ps2::ee::mem::IO_BASE + ps2::ee::mem::IO_SIZE);
    }
    // Every IOP DMA channel block is 16 bytes and inside the I/O window.
    for (unsigned ch = 0; ch < ps2::iop::dma::NUM_CHANNELS; ++ch) {
        const u32 base = ps2::iop::dma::channel_base(ch);
        CHECK((base & 0xF) == 0);
        CHECK(base >= ps2::iop::mem::IO_BASE);
        CHECK(base < ps2::iop::mem::IO_BASE + ps2::iop::mem::IO_SIZE);
    }
    // DICR flag/mask helpers land in the documented bit ranges.
    CHECK((ps2::iop::dma::dicr::mask_bit(6) & ps2::iop::dma::dicr::MASK_MASK) != 0);
    CHECK((ps2::iop::dma::dicr2::mask_bit(12) & ps2::iop::dma::dicr2::MASK_MASK) != 0);
    CHECK((ps2::iop::dma::dicr2::flag_bit(12) & ps2::iop::dma::dicr2::FLAG_MASK) != 0);
}
