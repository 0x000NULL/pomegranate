// stdio (lane K, M3): printf and friends onto the IOP stdout (IopHle::print,
// echoed on iop.stdout). Semantics from ps2sdk iop/system/stdio (based on
// Sony's SDK 1.3.4 module): puts does NOT append a newline and prints
// "<NULL>" for NULL; putchar/puts expand '\t' to the next 8-column tab
// stop; printf/fdprintf go through prnt unchanged. The console's "\r\n"
// line endings are written as "\n" (the ps2autotests .expected convention).
// Only the tty descriptors 1 and 2 are console output; other descriptors
// (ioman files) and every input function are counted IMPORT-UNIMPL.
#include "iop/hle/iop_hle.h"
#include "iop/hle/iop_hle_kpriv.h"

namespace ps2::iop::hle {

using namespace kint;

namespace {

bool is_console(u32 fd) { return fd == 1 || fd == 2; }

/// ps2sdk fdputc: tab stops, newline resets the column.
void put_char(IopHle& h, u8 c) {
    u32& col = h.k.tab_col;
    if (c == '\t') {
        h.print(std::string(8 - (col & 7), ' '));
        col = (col & ~7u) + 8;
    } else if (c == '\n') {
        h.print("\n");
        col = 0;
    } else {
        if (c >= 0x20 && c <= 0x7E) ++col;
        h.print(std::string(1, static_cast<char>(c)));
    }
}

void put_string(IopHle& h, u32 s) {
    if (s == 0) {
        for (const char* p = "<NULL>"; *p; ++p) put_char(h, static_cast<u8>(*p));
        return;
    }
    for (u32 i = 0; i < (1u << 20); ++i) {
        const u8 c = h.rd8(s + i);
        if (c == 0) break;
        put_char(h, c);
    }
}

}  // namespace

bool IopHle::call_stdio(u16 ordn, Site) {
    namespace o = ord::stdio;
    switch (ordn) {
        case o::printf: {
            VaSource va{this, 1, 0};
            const std::string text = guest_format(*this, arg(0), va);
            print(text);
            ret(static_cast<s32>(text.size()));
            return true;
        }
        case o::fdprintf:
        case o::vfdprintf: {
            if (!is_console(arg(0))) return false;
            VaSource va{this, 2, ordn == o::vfdprintf ? arg(2) : 0u};
            const std::string text = guest_format(*this, arg(1), va);
            print(text);
            ret(static_cast<s32>(text.size()));
            return true;
        }
        case o::putchar:
            put_char(*this, static_cast<u8>(arg(0)));
            ret(static_cast<s32>(arg(0)));
            return true;
        case o::fdputc:
            if (!is_console(arg(1))) return false;
            put_char(*this, static_cast<u8>(arg(0)));
            ret(static_cast<s32>(arg(0)));
            return true;
        case o::puts:
            put_string(*this, arg(0));
            ret(0);
            return true;
        case o::fdputs:
            if (!is_console(arg(1))) return false;
            put_string(*this, arg(0));
            ret(0);
            return true;
        default: return false;  // getchar/gets/fdgetc/fdgets: no console input
    }
}

}  // namespace ps2::iop::hle
