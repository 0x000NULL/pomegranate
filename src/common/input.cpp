#include "common/input.h"

#include <algorithm>
#include <cstdlib>
#include <cstring>

#include "iop/iop_regs.h"

namespace ps2::input {

namespace {

namespace b = iop::sio2::pad::button;

struct Name {
    const char* name;
    u16 bit;
};
constexpr Name kButtons[] = {
    {"select", b::SELECT}, {"l3", b::L3},       {"r3", b::R3},     {"start", b::START},
    {"up", b::UP},         {"right", b::RIGHT}, {"down", b::DOWN}, {"left", b::LEFT},
    {"l2", b::L2},         {"r2", b::R2},       {"l1", b::L1},     {"r1", b::R1},
    {"triangle", b::TRIANGLE}, {"circle", b::CIRCLE}, {"cross", b::CROSS}, {"square", b::SQUARE},
};

/// DS2 pressure order -> button bit.
constexpr u16 kPressureOrder[12] = {b::RIGHT, b::LEFT, b::UP,  b::DOWN, b::TRIANGLE, b::CIRCLE,
                                    b::CROSS, b::SQUARE, b::L1, b::R1,  b::L2,      b::R2};

bool parse_u64(std::string_view s, u64& out) {
    if (s.empty()) return false;
    u64 v = 0;
    for (char c : s) {
        if (c < '0' || c > '9') return false;
        v = v * 10 + static_cast<u64>(c - '0');
    }
    out = v;
    return true;
}

std::string lower(std::string_view s) {
    std::string r(s);
    for (char& c : r)
        if (c >= 'A' && c <= 'Z') c = static_cast<char>(c - 'A' + 'a');
    return r;
}

std::vector<std::string_view> split_ws(std::string_view s) {
    std::vector<std::string_view> out;
    size_t i = 0;
    while (i < s.size()) {
        while (i < s.size() && (s[i] == ' ' || s[i] == '\t' || s[i] == '\r')) ++i;
        size_t j = i;
        while (j < s.size() && s[j] != ' ' && s[j] != '\t' && s[j] != '\r') ++j;
        if (j > i) out.push_back(s.substr(i, j - i));
        i = j;
    }
    return out;
}

/// Parses `<state>`; `st` starts from a released, centred, connected pad.
bool parse_state(std::string_view text, PadState& st, std::string& why) {
    st = PadState{};
    const std::string t = lower(text);
    if (t == "none") return true;
    size_t pos = 0;
    while (pos <= t.size()) {
        size_t plus = t.find('+', pos);
        if (plus == std::string::npos) plus = t.size();
        const std::string tok = t.substr(pos, plus - pos);
        pos = plus + 1;
        if (tok.empty()) {
            why = "empty token in '" + std::string(text) + "'";
            return false;
        }
        if (tok == "unplug") {
            st.connected = false;
        } else if (tok == "plug") {
            st.connected = true;
        } else if (tok.size() > 3 && tok[2] == '=') {
            u64 v = 0;
            if (!parse_u64(std::string_view(tok).substr(3), v) || v > 255) {
                why = "bad axis value in '" + tok + "'";
                return false;
            }
            const std::string ax = tok.substr(0, 2);
            u8* dst = ax == "lx" ? &st.lx : ax == "ly" ? &st.ly : ax == "rx" ? &st.rx : ax == "ry" ? &st.ry : nullptr;
            if (!dst) {
                why = "unknown axis '" + ax + "'";
                return false;
            }
            *dst = static_cast<u8>(v);
        } else {
            const u16 bit = InputScript::button_bit(tok);
            if (!bit) {
                why = "unknown button '" + tok + "'";
                return false;
            }
            st.buttons = static_cast<u16>(st.buttons & ~bit);
        }
        if (plus == t.size()) break;
    }
    st.derive_pressure();
    return true;
}

}  // namespace

void PadState::derive_pressure() {
    for (unsigned i = 0; i < 12; ++i) pressure[i] = pressed(kPressureOrder[i]) ? 0xFF : 0x00;
}

bool PadState::operator==(const PadState& o) const {
    return buttons == o.buttons && rx == o.rx && ry == o.ry && lx == o.lx && ly == o.ly && connected == o.connected &&
           std::memcmp(pressure, o.pressure, sizeof pressure) == 0;
}

u16 InputScript::button_bit(std::string_view name) {
    const std::string n = lower(name);
    for (const Name& e : kButtons)
        if (n == e.name) return e.bit;
    return 0;
}

std::string InputScript::format(u64 frame, unsigned port, const PadState& st) {
    std::string s = std::to_string(frame) + " " + std::to_string(port) + " ";
    std::string state;
    auto add = [&](const std::string& tok) {
        if (!state.empty()) state += '+';
        state += tok;
    };
    if (!st.connected) add("unplug");
    for (const Name& e : kButtons)
        if (st.pressed(e.bit)) add(e.name);
    auto axis = [&](const char* n, u8 v) {
        if (v != 0x80) add(std::string(n) + "=" + std::to_string(v));
    };
    axis("lx", st.lx);
    axis("ly", st.ly);
    axis("rx", st.rx);
    axis("ry", st.ry);
    return s + (state.empty() ? "none" : state);
}

bool InputScript::parse(std::string_view text, std::string* err) {
    events_.clear();
    std::vector<Event> ev;
    u64 last_frame[kPorts] = {0, 0};
    bool any[kPorts] = {false, false};
    unsigned line_no = 0;
    size_t pos = 0;
    while (pos < text.size()) {
        size_t nl = text.find('\n', pos);
        if (nl == std::string_view::npos) nl = text.size();
        std::string_view line = text.substr(pos, nl - pos);
        pos = nl + 1;
        ++line_no;
        const size_t hash = line.find('#');
        if (hash != std::string_view::npos) line = line.substr(0, hash);
        const auto tok = split_ws(line);
        if (tok.empty()) continue;
        auto fail = [&](const std::string& why) {
            if (err) *err = "line " + std::to_string(line_no) + ": " + why;
            events_.clear();
            return false;
        };
        if (tok.size() != 3) return fail("expected '<frame> <port> <state>'");
        Event e;
        u64 port = 0;
        if (!parse_u64(tok[0], e.frame)) return fail("bad frame '" + std::string(tok[0]) + "'");
        if (!parse_u64(tok[1], port) || port >= kPorts) return fail("bad port '" + std::string(tok[1]) + "'");
        e.port = static_cast<unsigned>(port);
        std::string why;
        if (!parse_state(tok[2], e.state, why)) return fail(why);
        if (any[e.port] && e.frame < last_frame[e.port]) return fail("frames must ascend per port");
        any[e.port] = true;
        last_frame[e.port] = e.frame;
        ev.push_back(e);
    }
    std::stable_sort(ev.begin(), ev.end(), [](const Event& a, const Event& b) {
        return a.port != b.port ? a.port < b.port : a.frame < b.frame;
    });
    events_ = std::move(ev);
    return true;
}

PadState InputScript::at(u64 frame, unsigned port) const {
    PadState st;
    st.derive_pressure();
    for (const Event& e : events_) {
        if (e.port != port) continue;
        if (e.frame > frame) break;
        st = e.state;
    }
    return st;
}

void LiveInput::set(unsigned port, const PadState& st, u64 frame) {
    if (port >= kPorts || cur_[port] == st) return;
    cur_[port] = st;
    rec_ += InputScript::format(frame, port, st);
    rec_ += '\n';
}

PadState LiveInput::at(u64, unsigned port) const { return port < kPorts ? cur_[port] : PadState{}; }

}  // namespace ps2::input
