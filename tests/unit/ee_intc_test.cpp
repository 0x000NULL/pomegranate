#define DOCTEST_CONFIG_NO_EXCEPTIONS_BUT_WITH_ALL_ASSERTS
#include <doctest.h>

#include <vector>

#include "common/counters.h"
#include "common/log.h"
#include "common/savestate.h"
#include "ee/ee_intc.h"
#include "ee/ee_regs.h"

using namespace ps2;
using namespace ps2::ee;

namespace {

struct IrqRec {
    std::vector<bool> levels;
    bool level = false;
    int rises = 0;
};

void irq_fn(void* self, bool level) {
    IrqRec* r = static_cast<IrqRec*>(self);
    if (level && !r->level) ++r->rises;
    r->level = level;
    r->levels.push_back(level);
}

struct Fix {
    IrqRec rec;
    Intc intc;
    Fix() : intc(IrqLine{&rec, &irq_fn}) { intc.reset(); }
};

}  // namespace

TEST_CASE("EE intc: raise sets STAT and INT0 follows STAT & MASK") {
    Fix f;
    f.intc.raise(intc::TIMER0);
    CHECK(f.intc.stat() == intc::bit(intc::TIMER0));
    CHECK(f.intc.pending(intc::TIMER0));
    CHECK_FALSE(f.intc.int0_level());
    CHECK(f.rec.levels.empty());  // masked: no level change pushed

    f.intc.enable(intc::TIMER0);
    CHECK(f.intc.int0_level());
    REQUIRE(f.rec.levels.size() == 1);
    CHECK(f.rec.level);

    f.intc.ack(intc::TIMER0);
    CHECK(f.intc.stat() == 0);
    CHECK_FALSE(f.intc.int0_level());
    REQUIRE(f.rec.levels.size() == 2);
    CHECK_FALSE(f.rec.level);
}

TEST_CASE("EE intc: the IrqLine is called only when the level changes") {
    Fix f;
    f.intc.enable(intc::VBLANK_START);
    f.intc.enable(intc::VBLANK_END);
    f.intc.raise(intc::VBLANK_START);
    f.intc.raise(intc::VBLANK_START);  // already pending
    f.intc.raise(intc::VBLANK_END);    // another masked line while high
    CHECK(f.rec.levels.size() == 1);
    CHECK(f.rec.rises == 1);
    f.intc.ack(intc::VBLANK_START);
    CHECK(f.rec.levels.size() == 1);  // VBLANK_END still pending: still high
    f.intc.ack(intc::VBLANK_END);
    CHECK(f.rec.levels.size() == 2);
    CHECK_FALSE(f.rec.level);
}

TEST_CASE("EE intc: I_MASK write toggles bits") {
    Fix f;
    f.intc.write32(intc::I_MASK, intc::bit(intc::TIMER1));
    CHECK(f.intc.read32(intc::I_MASK) == intc::bit(intc::TIMER1));
    CHECK(f.intc.enabled(intc::TIMER1));
    f.intc.write32(intc::I_MASK, intc::bit(intc::TIMER1));
    CHECK(f.intc.read32(intc::I_MASK) == 0);
    CHECK_FALSE(f.intc.enabled(intc::TIMER1));
    // Toggling one bit leaves the others alone.
    f.intc.write32(intc::I_MASK, intc::bit(intc::GS) | intc::bit(intc::VIF1));
    f.intc.write32(intc::I_MASK, intc::bit(intc::VIF1));
    CHECK(f.intc.read32(intc::I_MASK) == intc::bit(intc::GS));
}

TEST_CASE("EE intc: I_STAT write-1-to-clear drops INT0") {
    Fix f;
    f.intc.enable(intc::TIMER2);
    f.intc.raise(intc::TIMER2);
    f.intc.raise(intc::GS);
    CHECK(f.intc.int0_level());
    CHECK(f.intc.read32(intc::I_STAT) == (intc::bit(intc::TIMER2) | intc::bit(intc::GS)));
    f.intc.write32(intc::I_STAT, intc::bit(intc::TIMER2));
    CHECK(f.intc.read32(intc::I_STAT) == intc::bit(intc::GS));
    CHECK_FALSE(f.intc.int0_level());
    CHECK_FALSE(f.rec.level);
    // Writing 0 clears nothing.
    f.intc.write32(intc::I_STAT, 0);
    CHECK(f.intc.read32(intc::I_STAT) == intc::bit(intc::GS));
}

TEST_CASE("EE intc: VALID_MASK bounds every write and raise") {
    Fix f;
    f.intc.write32(intc::I_MASK, 0xFFFFFFFFu);
    CHECK(f.intc.read32(intc::I_MASK) == intc::VALID_MASK);
    f.intc.raise(15);
    f.intc.raise(31);
    f.intc.raise(200);
    CHECK(f.intc.read32(intc::I_STAT) == 0);
    CHECK_FALSE(f.intc.int0_level());
    f.intc.raise(intc::VU0WD);
    CHECK(f.intc.read32(intc::I_STAT) == intc::bit(intc::VU0WD));
    CHECK(f.intc.int0_level());
    f.intc.write32(intc::I_STAT, 0xFFFFFFFFu);
    CHECK(f.intc.read32(intc::I_STAT) == 0);
}

TEST_CASE("EE intc: ack/enable/disable") {
    Fix f;
    f.intc.enable(intc::SBUS);
    f.intc.enable(intc::IPU);
    CHECK(f.intc.mask() == (intc::bit(intc::SBUS) | intc::bit(intc::IPU)));
    f.intc.disable(intc::SBUS);
    CHECK(f.intc.mask() == intc::bit(intc::IPU));
    CHECK_FALSE(f.intc.enabled(intc::SBUS));
    CHECK(f.intc.enabled(intc::IPU));

    f.intc.raise(intc::IPU);
    CHECK(f.rec.level);
    f.intc.disable(intc::IPU);  // masking a pending line drops INT0
    CHECK_FALSE(f.rec.level);
    CHECK(f.intc.pending(intc::IPU));
    f.intc.enable(intc::IPU);
    CHECK(f.rec.level);
    f.intc.ack(intc::IPU);
    CHECK_FALSE(f.intc.pending(intc::IPU));
    CHECK_FALSE(f.rec.level);
}

TEST_CASE("EE intc: reserved words in a register slot read 0 and ignore writes") {
    Fix f;
    g_counters.clear();
    f.intc.write32(intc::I_MASK, 0x7FFF);
    CHECK(f.intc.read32(intc::I_MASK + 4) == 0);
    CHECK(f.intc.read32(intc::I_STAT + 8) == 0);
    f.intc.write32(intc::I_MASK + 4, 0xFFFF);
    CHECK(f.intc.read32(intc::I_MASK) == 0x7FFF);
    CHECK(g_counters.total(Cat::unmapped) == 0);
}

TEST_CASE("EE intc: unknown offsets inside block 0xF0 are counted as unimplemented") {
    Fix f;
    g_counters.clear();
    FILE* old = g_log.sink();
    g_log.set_sink(nullptr);
    CHECK(f.intc.read32(0x1000F020u) == 0);
    f.intc.write32(0x1000F030u, 1);
    g_log.set_sink(old);
    CHECK(g_counters.get(Cat::unmapped, 0x1000F020u) == 1);
    CHECK(g_counters.get(Cat::unmapped, 0x1000F030u) == 1);
    g_counters.clear();
}

TEST_CASE("EE intc: serialize round trip and sync push the level") {
    Fix a;
    a.intc.enable(intc::TIMER3);
    a.intc.raise(intc::TIMER3);
    a.intc.raise(intc::GS);
    REQUIRE(a.rec.level);

    MemoryStream save;
    a.intc.serialize(save);
    REQUIRE(save.ok());

    Fix b;
    MemoryStream load(save.data());
    b.intc.serialize(load);
    REQUIRE(load.ok());
    CHECK(b.intc.stat() == a.intc.stat());
    CHECK(b.intc.mask() == a.intc.mask());
    CHECK(b.intc.int0_level());
    CHECK(b.rec.levels.empty());  // nothing pushed by the load itself

    b.intc.sync();
    REQUIRE(b.rec.levels.size() == 1);
    CHECK(b.rec.level);

    // After sync the change-only rule resumes.
    b.intc.ack(intc::TIMER3);
    CHECK(b.rec.levels.size() == 2);
    CHECK_FALSE(b.rec.level);
}

TEST_CASE("EE intc: reset clears state and lowers the line") {
    Fix f;
    f.intc.enable(intc::GS);
    f.intc.raise(intc::GS);
    REQUIRE(f.rec.level);
    f.intc.reset();
    CHECK(f.intc.stat() == 0);
    CHECK(f.intc.mask() == 0);
    CHECK_FALSE(f.rec.level);
}
