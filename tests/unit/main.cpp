#define DOCTEST_CONFIG_IMPLEMENT
#define DOCTEST_CONFIG_NO_EXCEPTIONS_BUT_WITH_ALL_ASSERTS
#include <doctest.h>

int main(int argc, char** argv) {
    doctest::Context ctx(argc, argv);
    return ctx.run();
}
