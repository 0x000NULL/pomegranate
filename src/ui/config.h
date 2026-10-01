// `ps2emu.toml` (M11; docs/gui/SCREENS.md "04 Settings"): the TOML subset the
// GUI's settings need - `[section]` headers, `key = value` lines with a
// "string" (\" \\ \n escapes), an integer, true / false, or a one-line
// ["array", "of", "strings"], and # comments. Reading keeps every line it
// does not understand and every key it was not asked about, in order, so a
// newer or hand-edited file survives a save by an older app.
#pragma once
#include <string>
#include <string_view>
#include <vector>

#include "common/types.h"

namespace ps2::ui {

class Config {
public:
    /// Parses `text`; lines that are not a header or a key = value are kept
    /// as they are. Never fails.
    void load(std::string_view text);
    std::string save() const;

    std::string get(std::string_view section, std::string_view key, std::string_view def = {}) const;
    s64 get_int(std::string_view section, std::string_view key, s64 def) const;
    bool get_bool(std::string_view section, std::string_view key, bool def) const;
    std::vector<std::string> get_list(std::string_view section, std::string_view key) const;
    bool has(std::string_view section, std::string_view key) const;

    void set(std::string_view section, std::string_view key, std::string_view value);
    void set_int(std::string_view section, std::string_view key, s64 v);
    void set_bool(std::string_view section, std::string_view key, bool v);
    void set_list(std::string_view section, std::string_view key, const std::vector<std::string>& v);
    void erase(std::string_view section, std::string_view key);

private:
    struct Line {
        std::string section;  // the section this line belongs to
        std::string key;      // empty: a raw line (comment, blank, header, unknown)
        std::string value;    // the value as written (quotes and all)
        std::string raw;      // raw lines only
    };
    std::vector<Line> lines_;
    Line* find(std::string_view section, std::string_view key);
    const Line* find(std::string_view section, std::string_view key) const;
    void put(std::string_view section, std::string_view key, std::string value);
};

/// TOML string literal for `s` (quoted, escaped).
std::string toml_quote(std::string_view s);
/// The string a TOML value holds (unquoted, unescaped); a bare value as is.
std::string toml_unquote(std::string_view v);

}  // namespace ps2::ui
