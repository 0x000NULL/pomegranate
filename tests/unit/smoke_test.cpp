#define DOCTEST_CONFIG_NO_EXCEPTIONS_BUT_WITH_ALL_ASSERTS
#include <doctest.h>

#include "common/types.h"

TEST_CASE("u128 layout") {
    ps2::u128 q{};
    q.w[3] = 0xDEADBEEF;
    CHECK(q.d[1] == 0xDEADBEEF00000000ull);
    CHECK(sizeof(q) == 16);
    CHECK(alignof(ps2::u128) == 16);
}
