// sysclib (lane K, M3): the IOP C library implemented natively over guest
// memory, plus the deterministic guest printf formatter shared with stdio
// and Kprintf.
//
// Ground truth: ps2sdk sysclib.h / ctype.h / setjmp.h (signatures, the ctype
// flag bits, jmp_buf = 12 words) and the hardware rows kernel/iop/libc/
// {sprintf,strtok}: standard C conversions (flags - + space # 0, width,
// precision, * operands, h/hh/l/ll), %p prints like %x without a prefix
// ("1234567"), strtok with a NULL delimiter set returns the rest of the
// string and then NULL. Varargs follow o32: $a0..$a3, then the caller's
// stack at sp+16; a va_list is a pointer to consecutive words (64-bit values
// 8-byte aligned).
//
// TODO(verify): the jmp_buf layout {ra, sp, fp, s0..s7, gp} (only
// setjmp/longjmp read it here); atob = strtol(s, &end, 0) returning end;
// strtol/strtoul clamp on overflow like ISO C; "%s" of NULL prints "(null)";
// floating-point conversions are not supported (printed verbatim, one
// 64-bit argument consumed).
#include <cstring>
#include <string>

#include "common/log.h"
#include "iop/hle/iop_hle.h"
#include "iop/hle/iop_hle_kpriv.h"

namespace ps2::iop::hle {

using namespace kint;

// --- the formatter --------------------------------------------------------------------------------------------------

namespace kint {

u32 VaSource::word() {
    if (va) {
        const u32 v = h->rd32(va);
        va += 4;
        return v;
    }
    return h->arg(next++);
}

u64 VaSource::dword() {
    if (va)
        va = (va + 7u) & ~7u;
    else
        next = (next + 1u) & ~1u;
    const u32 lo = word();
    const u32 hi = word();
    return (static_cast<u64>(hi) << 32) | lo;
}

std::string guest_format(const IopHle& h, u32 fmt_addr, VaSource& args) {
    std::string out;
    constexpr u32 kMaxFmt = 4096;
    constexpr u32 kMaxStr = 1u << 16;
    u32 p = fmt_addr;
    auto fc = [&](u32 off = 0) -> char { return static_cast<char>(h.rd8(p + off)); };
    for (u32 n = 0; n < kMaxFmt; ++n) {
        const char c = fc();
        if (c == 0) break;
        ++p;
        if (c != '%') {
            out.push_back(c);
            continue;
        }
        bool left = false, plus = false, space = false, alt = false, zero = false;
        for (;;) {
            const char f = fc();
            if (f == '-')
                left = true;
            else if (f == '+')
                plus = true;
            else if (f == ' ')
                space = true;
            else if (f == '#')
                alt = true;
            else if (f == '0')
                zero = true;
            else
                break;
            ++p;
        }
        s32 width = 0;
        if (fc() == '*') {
            ++p;
            width = static_cast<s32>(args.word());
            if (width < 0) {
                left = true;
                width = width == INT32_MIN ? 0 : -width;
            }
        } else {
            while (fc() >= '0' && fc() <= '9') {
                if (width < 100000) width = width * 10 + (fc() - '0');
                ++p;
            }
        }
        s32 prec = -1;
        if (fc() == '.') {
            ++p;
            prec = 0;
            if (fc() == '*') {
                ++p;
                prec = static_cast<s32>(args.word());
                if (prec < 0) prec = -1;
            } else {
                while (fc() >= '0' && fc() <= '9') {
                    if (prec < 100000) prec = prec * 10 + (fc() - '0');
                    ++p;
                }
            }
        }
        int len = 0;  // -2 hh, -1 h, 0 int, 1 l, 2 ll
        for (;;) {
            const char l = fc();
            if (l == 'h') {
                len = len == -1 ? -2 : -1;
            } else if (l == 'l') {
                len = len == 1 ? 2 : 1;
            } else if (l == 'q' || l == 'L') {
                len = 2;
            } else if (l == 'z' || l == 'j' || l == 't') {
                len = 0;
            } else {
                break;
            }
            ++p;
        }
        const char conv = fc();
        if (conv == 0) break;
        ++p;
        width = width > 4096 ? 4096 : width;
        prec = prec > 4096 ? 4096 : prec;
        auto pad_emit = [&](const std::string& body, const std::string& prefix, bool zero_ok) {
            const s32 total = static_cast<s32>(body.size() + prefix.size());
            const s32 padn = width > total ? width - total : 0;
            if (left) {
                out += prefix;
                out += body;
                out.append(static_cast<size_t>(padn), ' ');
            } else if (zero && zero_ok) {
                out += prefix;
                out.append(static_cast<size_t>(padn), '0');
                out += body;
            } else {
                out.append(static_cast<size_t>(padn), ' ');
                out += prefix;
                out += body;
            }
        };
        switch (conv) {
            case 'd':
            case 'i':
            case 'u':
            case 'x':
            case 'X':
            case 'o':
            case 'p': {
                u64 uv;
                bool neg = false;
                const bool is_signed = conv == 'd' || conv == 'i';
                if (len == 2) {
                    uv = args.dword();
                    if (is_signed && static_cast<s64>(uv) < 0) {
                        neg = true;
                        uv = 0 - uv;
                    }
                } else {
                    u32 w = args.word();
                    if (len == -1) w = is_signed ? static_cast<u32>(static_cast<s32>(static_cast<s16>(w))) : (w & 0xFFFFu);
                    if (len == -2) w = is_signed ? static_cast<u32>(static_cast<s32>(static_cast<s8>(w))) : (w & 0xFFu);
                    if (is_signed && static_cast<s32>(w) < 0) {
                        neg = true;
                        uv = static_cast<u64>(0) - static_cast<u64>(static_cast<s64>(static_cast<s32>(w)));
                    } else {
                        uv = w;
                    }
                }
                const unsigned base = (conv == 'x' || conv == 'X' || conv == 'p') ? 16u : conv == 'o' ? 8u : 10u;
                const char* digs = conv == 'X' ? "0123456789ABCDEF" : "0123456789abcdef";
                std::string body;
                for (u64 v = uv; v != 0; v /= base) body.insert(body.begin(), digs[v % base]);
                if (prec >= 0) {
                    if (static_cast<s32>(body.size()) < prec) body.insert(0, static_cast<size_t>(prec) - body.size(), '0');
                } else if (body.empty()) {
                    body = "0";
                }
                if (alt && conv == 'o' && (body.empty() || body[0] != '0')) body.insert(body.begin(), '0');
                std::string prefix;
                if (neg)
                    prefix = "-";
                else if (is_signed && plus)
                    prefix = "+";
                else if (is_signed && space)
                    prefix = " ";
                if (alt && uv != 0 && (conv == 'x' || conv == 'X')) prefix += conv == 'X' ? "0X" : "0x";
                pad_emit(body, prefix, prec < 0);
                break;
            }
            case 'c': {
                const std::string body(1, static_cast<char>(args.word() & 0xFFu));
                pad_emit(body, std::string(), false);
                break;
            }
            case 's': {
                const u32 sp = args.word();
                std::string body;
                if (sp == 0) {
                    body = "(null)";
                } else {
                    const u32 maxlen = prec >= 0 ? static_cast<u32>(prec) : kMaxStr;
                    for (u32 i = 0; i < maxlen; ++i) {
                        const u8 ch = h.rd8(sp + i);
                        if (ch == 0) break;
                        body.push_back(static_cast<char>(ch));
                    }
                }
                if (prec >= 0 && static_cast<s32>(body.size()) > prec) body.resize(static_cast<size_t>(prec));
                pad_emit(body, std::string(), false);
                break;
            }
            case '%': out.push_back('%'); break;
            case 'n': (void)args.word(); break;  // TODO(verify): the count is not stored
            case 'f':
            case 'e':
            case 'g':
            case 'E':
            case 'G':
                (void)args.dword();
                out.push_back('%');
                out.push_back(conv);
                break;
            default:
                out.push_back('%');
                out.push_back(conv);
                break;
        }
    }
    return out;
}

}  // namespace kint

namespace {

constexpr u32 kMaxLen = 1u << 20;  // bound on every guest string walk

/// Guest strlen, bounded.
u32 gstrlen(IopHle& h, u32 s) {
    u32 n = 0;
    while (n < kMaxLen && h.rd8(s + n) != 0) ++n;
    return n;
}

void gcopy(IopHle& h, u32 dst, u32 src, u32 n, bool backwards) {
    auto d = h.ram_span(dst, n), s = h.ram_span(src, n);
    if (!d.empty() && !s.empty()) {
        std::memmove(d.data(), s.data(), n);  // byte-exact for both directions
        return;
    }
    if (backwards) {
        for (u32 i = n; i-- > 0;) h.wr8(dst + i, h.rd8(src + i));
    } else {
        for (u32 i = 0; i < n; ++i) h.wr8(dst + i, h.rd8(src + i));
    }
}

bool in_set(IopHle& h, u32 set, u8 c) {
    if (set == 0) return false;
    for (u32 i = 0; i < 256; ++i) {
        const u8 d = h.rd8(set + i);
        if (d == 0) return false;
        if (d == c) return true;
    }
    return false;
}

s32 digit_of(u8 c) {
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'a' && c <= 'z') return c - 'a' + 10;
    if (c >= 'A' && c <= 'Z') return c - 'A' + 10;
    return 99;
}

/// ISO C strtol/strtoul over guest memory; returns the end address.
u32 gstrto(IopHle& h, u32 s, s32 base, bool is_signed, u32& value) {
    u32 p = s;
    while (h.rd8(p) == ' ' || (h.rd8(p) >= 9 && h.rd8(p) <= 13)) ++p;
    bool neg = false;
    if (h.rd8(p) == '-' || h.rd8(p) == '+') {
        neg = h.rd8(p) == '-';
        ++p;
    }
    if ((base == 0 || base == 16) && h.rd8(p) == '0' && (h.rd8(p + 1) == 'x' || h.rd8(p + 1) == 'X') &&
        digit_of(h.rd8(p + 2)) < 16) {
        p += 2;
        base = 16;
    } else if (base == 0) {
        base = h.rd8(p) == '0' ? 8 : 10;
    }
    if (base < 2 || base > 36) {
        value = 0;
        return s;
    }
    u64 acc = 0;
    bool any = false, over = false;
    for (u32 g = 0; g < kMaxLen; ++g, ++p) {
        const s32 d = digit_of(h.rd8(p));
        if (d >= base) break;
        any = true;
        acc = acc * static_cast<u64>(base) + static_cast<u64>(d);
        if (acc > 0xFFFFFFFFull) over = true, acc = 0xFFFFFFFFull + 1;
    }
    if (!any) {
        value = 0;
        return s;
    }
    if (is_signed) {
        const u64 lim = neg ? 0x80000000ull : 0x7FFFFFFFull;
        if (over || acc > lim) acc = lim, over = true;
        value = neg ? static_cast<u32>(0 - acc) : static_cast<u32>(acc);
    } else {
        if (over) acc = 0xFFFFFFFFull;
        value = neg ? static_cast<u32>(0 - static_cast<u32>(acc)) : static_cast<u32>(acc);
    }
    return p;
}

constexpr unsigned kS0 = 16, kS8 = 30;

}  // namespace

bool IopHle::call_sysclib(u16 ordn, Site site) {
    namespace o = ord::sysclib;
    const u32 a0 = arg(0), a1 = arg(1), a2 = arg(2);
    switch (ordn) {
        case o::setjmp: {
            const IopState& s = core_->s;
            wr32(a0 + 0, s.gpr[kRa]);
            wr32(a0 + 4, s.gpr[kSp]);
            wr32(a0 + 8, s.gpr[kS8]);
            for (unsigned i = 0; i < 8; ++i) wr32(a0 + 12 + 4 * i, s.gpr[kS0 + i]);
            wr32(a0 + 44, s.gpr[kGp]);
            ret(0);
            return true;
        }
        case o::longjmp: {
            IopState& s = core_->s;
            s.gpr[kRa] = rd32(a0 + 0);
            s.gpr[kSp] = rd32(a0 + 4);
            s.gpr[kS8] = rd32(a0 + 8);
            for (unsigned i = 0; i < 8; ++i) s.gpr[kS0 + i] = rd32(a0 + 12 + 4 * i);
            s.gpr[kGp] = rd32(a0 + 44);
            ret(a1 == 0 ? 1 : static_cast<s32>(a1));
            (void)site;
            return true;
        }
        case o::toupper_: {
            const u8 c = static_cast<u8>(a0);
            ret(c >= 'a' && c <= 'z' ? c - 'a' + 'A' : c);
            return true;
        }
        case o::tolower_: {
            const u8 c = static_cast<u8>(a0);
            ret(c >= 'A' && c <= 'Z' ? c - 'A' + 'a' : c);
            return true;
        }
        case o::look_ctype_table: ret(rd8(kCtypeTable + (a0 & 0xFFu))); return true;
        case o::get_ctype_table: ret(static_cast<s32>(kCtypeTable)); return true;
        case o::memchr: {
            for (u32 i = 0; i < a2 && i < kMaxLen * 16; ++i)
                if (rd8(a0 + i) == static_cast<u8>(a1)) return ret(static_cast<s32>(a0 + i)), true;
            ret(0);
            return true;
        }
        case o::memcmp:
        case o::bcmp: {
            for (u32 i = 0; i < a2 && i < kMaxLen * 16; ++i) {
                const u8 x = rd8(a0 + i), y = rd8(a1 + i);
                if (x != y) return ret(static_cast<s32>(x) - static_cast<s32>(y)), true;
            }
            ret(0);
            return true;
        }
        case o::memcpy:
            gcopy(*this, a0, a1, a2, false);
            ret(static_cast<s32>(a0));
            return true;
        case o::memmove:
            gcopy(*this, a0, a1, a2, a0 > a1);
            ret(static_cast<s32>(a0));
            return true;
        case o::memset: {
            if (auto d = ram_span(a0, a2); !d.empty())
                std::memset(d.data(), static_cast<int>(a1 & 0xFFu), a2);
            else
                for (u32 i = 0; i < a2 && i < kMaxLen * 16; ++i) wr8(a0 + i, static_cast<u8>(a1));
            ret(static_cast<s32>(a0));
            return true;
        }
        case o::bcopy:
            gcopy(*this, a1, a0, a2, a1 > a0);
            ret(0);
            return true;
        case o::bzero:
            if (auto d = ram_span(a0, a1); !d.empty())
                std::memset(d.data(), 0, a1);
            else
                for (u32 i = 0; i < a1 && i < kMaxLen * 16; ++i) wr8(a0 + i, 0);
            ret(0);
            return true;
        case o::sprintf:
        case o::vsprintf: {
            VaSource va{this, 2, ordn == o::vsprintf ? a2 : 0u};
            const std::string text = guest_format(*this, a1, va);
            for (size_t i = 0; i < text.size(); ++i) wr8(a0 + static_cast<u32>(i), static_cast<u8>(text[i]));
            wr8(a0 + static_cast<u32>(text.size()), 0);
            ret(static_cast<s32>(text.size()));
            return true;
        }
        case o::strcat: {
            const u32 dl = gstrlen(*this, a0), sl = gstrlen(*this, a1);
            gcopy(*this, a0 + dl, a1, sl + 1, false);
            ret(static_cast<s32>(a0));
            return true;
        }
        case o::strncat: {
            const u32 dl = gstrlen(*this, a0);
            u32 i = 0;
            for (; i < a2; ++i) {
                const u8 c = rd8(a1 + i);
                if (c == 0) break;
                wr8(a0 + dl + i, c);
            }
            wr8(a0 + dl + i, 0);
            ret(static_cast<s32>(a0));
            return true;
        }
        case o::strchr:
        case o::index: {
            const u8 c = static_cast<u8>(a1);
            for (u32 i = 0; i < kMaxLen; ++i) {
                const u8 x = rd8(a0 + i);
                if (x == c) return ret(static_cast<s32>(a0 + i)), true;
                if (x == 0) break;
            }
            ret(0);
            return true;
        }
        case o::strrchr:
        case o::rindex: {
            const u8 c = static_cast<u8>(a1);
            u32 found = 0;
            for (u32 i = 0; i < kMaxLen; ++i) {
                const u8 x = rd8(a0 + i);
                if (x == c) found = a0 + i;
                if (x == 0) break;
            }
            ret(static_cast<s32>(found));
            return true;
        }
        case o::strcmp:
        case o::strncmp: {
            const u32 lim = ordn == o::strncmp ? a2 : kMaxLen;
            for (u32 i = 0; i < lim && i < kMaxLen; ++i) {
                const u8 x = rd8(a0 + i), y = rd8(a1 + i);
                if (x != y) return ret(static_cast<s32>(x) - static_cast<s32>(y)), true;
                if (x == 0) break;
            }
            ret(0);
            return true;
        }
        case o::strcpy:
            gcopy(*this, a0, a1, gstrlen(*this, a1) + 1, false);
            ret(static_cast<s32>(a0));
            return true;
        case o::strncpy: {
            u32 i = 0;
            for (; i < a2; ++i) {
                const u8 c = rd8(a1 + i);
                wr8(a0 + i, c);
                if (c == 0) break;
            }
            for (; i < a2 && i < kMaxLen * 16; ++i) wr8(a0 + i, 0);
            ret(static_cast<s32>(a0));
            return true;
        }
        case o::strlen: ret(static_cast<s32>(gstrlen(*this, a0))); return true;
        case o::strspn:
        case o::strcspn: {
            u32 i = 0;
            for (; i < kMaxLen; ++i) {
                const u8 c = rd8(a0 + i);
                if (c == 0) break;
                if (in_set(*this, a1, c) != (ordn == o::strspn)) break;
            }
            ret(static_cast<s32>(i));
            return true;
        }
        case o::strpbrk: {
            for (u32 i = 0; i < kMaxLen; ++i) {
                const u8 c = rd8(a0 + i);
                if (c == 0) break;
                if (in_set(*this, a1, c)) return ret(static_cast<s32>(a0 + i)), true;
            }
            ret(0);
            return true;
        }
        case o::strstr: {
            const u32 nl = gstrlen(*this, a1), hl = gstrlen(*this, a0);
            if (nl == 0) return ret(static_cast<s32>(a0)), true;
            for (u32 i = 0; i + nl <= hl; ++i) {
                u32 j = 0;
                while (j < nl && rd8(a0 + i + j) == rd8(a1 + j)) ++j;
                if (j == nl) return ret(static_cast<s32>(a0 + i)), true;
            }
            ret(0);
            return true;
        }
        case o::strtok: {
            u32 p = a0 != 0 ? a0 : k.strtok_ptr;
            if (p == 0) return ret(0), true;
            while (rd8(p) != 0 && in_set(*this, a1, rd8(p))) ++p;
            if (rd8(p) == 0) {
                k.strtok_ptr = p;
                return ret(0), true;
            }
            const u32 tok = p;
            for (u32 g = 0; g < kMaxLen && rd8(p) != 0 && !in_set(*this, a1, rd8(p)); ++g) ++p;
            if (rd8(p) != 0) {
                wr8(p, 0);
                ++p;
            }
            k.strtok_ptr = p;
            ret(static_cast<s32>(tok));
            return true;
        }
        case o::strtol:
        case o::strtoul: {
            u32 v = 0;
            const u32 end = gstrto(*this, a0, static_cast<s32>(a2), ordn == o::strtol, v);
            if (a1) wr32(a1, end);
            ret(static_cast<s32>(v));
            return true;
        }
        case o::atob: {
            u32 v = 0;
            const u32 end = gstrto(*this, a0, 0, true, v);
            if (a1) wr32(a1, v);
            ret(static_cast<s32>(end));
            return true;
        }
        case o::wmemcopy_:
            gcopy(*this, a0, a1, a2 * 4u, false);
            ret(static_cast<s32>(a0));
            return true;
        case o::wmemset_:
            for (u32 i = 0; i < a2 && i < kMaxLen; ++i) wr32(a0 + 4 * i, a1);
            ret(static_cast<s32>(a0));
            return true;
        default: return false;  // prnt (needs a guest callback per character)
    }
}

}  // namespace ps2::iop::hle
