// SPU2 through a whole Machine (lane S, M6): the own IOP program
// tests/mips/iop/spu_voice.c drives the SPU2 registers directly (PIO upload,
// voice setup, KON, NAX/ENDX polling, IRQA via an INTC 9 handler); its
// stdout must match the hand-derived .expected and the audio sink must see
// the voice (it is also meant for tests/mips/bin/ENABLED_IOP).
#define DOCTEST_CONFIG_NO_EXCEPTIONS_BUT_WITH_ALL_ASSERTS
#include <doctest.h>

#include <algorithm>
#include <string>
#include <vector>

#include "common/audio.h"
#include "common/counters.h"
#include "machine/machine.h"
#include "support/mips_bin.h"

using namespace ps2;

namespace {
struct CaptureSink final : AudioSink {
    std::vector<s16> lr;
    void push(const s16* p, u32 frames) override { lr.insert(lr.end(), p, p + frames * 2); }
};
}  // namespace

TEST_CASE("SPU2 machine: own IOP program iop_spu_voice.irx plays a voice (audible, NAX/ENDX/IRQA)") {
    const auto irx = test::find_repo_file("tests/mips/bin/iop_spu_voice.irx");
    const auto exp = test::find_repo_file("tests/mips/bin/iop_spu_voice.expected");
    if (irx.empty() || exp.empty()) {
        MESSAGE("iop_spu_voice not built; skipping");
        return;
    }
    std::vector<u8> bytes;
    std::string expected;
    REQUIRE(test::read_file_bytes(irx, bytes));
    REQUIRE(test::read_file_text(exp, expected));
    MachineConfig cfg;
    cfg.libc_fio_hook = false;
    Machine m(cfg);
    CaptureSink sink;
    m.set_audio_sink(&sink);
    g_counters.clear();
    std::string err;
    REQUIRE_MESSAGE(m.load_irx(bytes, "iop_spu_voice.irx", &err), err);
    RunBudget b;
    b.cycles = 1'000'000'000;
    const RunResult r = m.run(b);
    CHECK(r.reason == StopReason::GuestExit);
    CHECK(m.iop_hle().stdout_captured() == expected);
    CHECK_FALSE(g_counters.any_unimpl());
    // 84 samples of a +/-0x3000 square at envelope 0x7FFF went out, through
    // the voice volume, core 0 master, core 1 AVOL and master (all ~1.0).
    u32 peak = 0;
    for (s16 s : sink.lr) peak = std::max<u32>(peak, static_cast<u32>(s < 0 ? -s : s));
    CHECK(peak > 0x2000u);
    CHECK(m.spu2().keyons() == 1u);
}
