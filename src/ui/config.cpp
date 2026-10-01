#include "ui/config.h"

#include <algorithm>
#include <cstdlib>

namespace ps2::ui {

namespace {

std::string_view trim(std::string_view s) {
    while (!s.empty() && (s.front() == ' ' || s.front() == '\t')) s.remove_prefix(1);
    while (!s.empty() && (s.back() == ' ' || s.back() == '\t' || s.back() == '\r')) s.remove_suffix(1);
    return s;
}

bool bare_key(std::string_view k) {
    if (k.empty()) return false;
    for (char c : k)
        if (!((c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9') || c == '_' || c == '-'))
            return false;
    return true;
}

/// The value part of `key = value  # comment`, without the comment.
std::string_view strip_comment(std::string_view v) {
    bool in_str = false;
    for (size_t i = 0; i < v.size(); ++i) {
        if (v[i] == '\\' && in_str) {
            ++i;
            continue;
        }
        if (v[i] == '"') in_str = !in_str;
        if (v[i] == '#' && !in_str) return trim(v.substr(0, i));
    }
    return trim(v);
}

}  // namespace

std::string toml_quote(std::string_view s) {
    std::string out = "\"";
    for (char c : s) {
        if (c == '"' || c == '\\') out += '\\', out += c;
        else if (c == '\n') out += "\\n";
        else if (c == '\t') out += "\\t";
        else out += c;
    }
    return out + "\"";
}

std::string toml_unquote(std::string_view v) {
    v = trim(v);
    if (v.size() < 2 || v.front() != '"' || v.back() != '"') return std::string(v);
    std::string out;
    for (size_t i = 1; i + 1 < v.size(); ++i) {
        if (v[i] == '\\' && i + 2 < v.size()) {
            const char e = v[++i];
            out += e == 'n' ? '\n' : e == 't' ? '\t' : e;
        } else {
            out += v[i];
        }
    }
    return out;
}

void Config::load(std::string_view text) {
    lines_.clear();
    std::string section;
    size_t i = 0;
    while (i < text.size()) {
        size_t j = text.find('\n', i);
        if (j == std::string_view::npos) j = text.size();
        std::string_view line = text.substr(i, j - i);
        i = j + 1;
        if (!line.empty() && line.back() == '\r') line.remove_suffix(1);
        const std::string_view t = trim(line);
        Line l;
        l.section = section;
        if (t.size() >= 2 && t.front() == '[' && t.back() == ']' && t[1] != '[') {
            section = std::string(trim(t.substr(1, t.size() - 2)));
            l.section = section;
            l.raw = std::string(line);
        } else if (const size_t eq = t.find('='); !t.empty() && t[0] != '#' && eq != std::string_view::npos &&
                                                  bare_key(trim(t.substr(0, eq)))) {
            l.key = std::string(trim(t.substr(0, eq)));
            l.value = std::string(strip_comment(t.substr(eq + 1)));
        } else {
            l.raw = std::string(line);
        }
        lines_.push_back(std::move(l));
    }
    // A file that ended with a newline leaves no empty last line.
    if (!lines_.empty() && lines_.back().key.empty() && lines_.back().raw.empty() && !text.empty() &&
        text.back() == '\n')
        lines_.pop_back();
}

std::string Config::save() const {
    std::string out;
    for (const Line& l : lines_) out += (l.key.empty() ? l.raw : l.key + " = " + l.value) + "\n";
    return out;
}

const Config::Line* Config::find(std::string_view section, std::string_view key) const {
    for (const Line& l : lines_)
        if (!l.key.empty() && l.section == section && l.key == key) return &l;
    return nullptr;
}

Config::Line* Config::find(std::string_view section, std::string_view key) {
    return const_cast<Line*>(static_cast<const Config*>(this)->find(section, key));
}

bool Config::has(std::string_view section, std::string_view key) const { return find(section, key) != nullptr; }

std::string Config::get(std::string_view section, std::string_view key, std::string_view def) const {
    const Line* l = find(section, key);
    return l ? toml_unquote(l->value) : std::string(def);
}

s64 Config::get_int(std::string_view section, std::string_view key, s64 def) const {
    const Line* l = find(section, key);
    if (!l) return def;
    char* end = nullptr;
    const long long v = std::strtoll(l->value.c_str(), &end, 10);
    return end && end != l->value.c_str() && *end == '\0' ? s64(v) : def;
}

bool Config::get_bool(std::string_view section, std::string_view key, bool def) const {
    const Line* l = find(section, key);
    if (!l) return def;
    if (l->value == "true") return true;
    if (l->value == "false") return false;
    return def;
}

std::vector<std::string> Config::get_list(std::string_view section, std::string_view key) const {
    std::vector<std::string> out;
    const Line* l = find(section, key);
    if (!l) return out;
    std::string_view v = trim(l->value);
    if (v.size() < 2 || v.front() != '[' || v.back() != ']') return out;
    v = v.substr(1, v.size() - 2);
    size_t i = 0;
    while (i < v.size()) {
        while (i < v.size() && (v[i] == ' ' || v[i] == ',')) ++i;
        if (i >= v.size()) break;
        size_t j = i;
        if (v[i] == '"') {
            ++j;
            while (j < v.size() && v[j] != '"') j += v[j] == '\\' ? 2 : 1;
            ++j;
        } else {
            while (j < v.size() && v[j] != ',') ++j;
        }
        out.push_back(toml_unquote(v.substr(i, std::min(j, v.size()) - i)));
        i = j;
    }
    return out;
}

void Config::put(std::string_view section, std::string_view key, std::string value) {
    if (Line* l = find(section, key)) {
        l->value = std::move(value);
        return;
    }
    // After the section's last line, or a new section at the end.
    size_t at = lines_.size();
    bool seen = false;
    for (size_t i = 0; i < lines_.size(); ++i)
        if (lines_[i].section == section) at = i + 1, seen = true;
    Line l{std::string(section), std::string(key), std::move(value), {}};
    if (!seen) {
        if (!lines_.empty()) lines_.push_back({lines_.back().section, {}, {}, ""});
        if (!section.empty()) lines_.push_back({std::string(section), {}, {}, "[" + std::string(section) + "]"});
        lines_.push_back(std::move(l));
        return;
    }
    // Keep a trailing blank line of the section after the new key.
    while (at > 0 && lines_[at - 1].key.empty() && lines_[at - 1].raw.empty() && lines_[at - 1].section == section)
        --at;
    lines_.insert(lines_.begin() + std::ptrdiff_t(at), std::move(l));
}

void Config::set(std::string_view section, std::string_view key, std::string_view value) {
    put(section, key, toml_quote(value));
}
void Config::set_int(std::string_view section, std::string_view key, s64 v) { put(section, key, std::to_string(v)); }
void Config::set_bool(std::string_view section, std::string_view key, bool v) {
    put(section, key, v ? "true" : "false");
}
void Config::set_list(std::string_view section, std::string_view key, const std::vector<std::string>& v) {
    std::string s = "[";
    for (size_t i = 0; i < v.size(); ++i) s += (i ? ", " : "") + toml_quote(v[i]);
    put(section, key, s + "]");
}
void Config::erase(std::string_view section, std::string_view key) {
    for (size_t i = 0; i < lines_.size(); ++i)
        if (!lines_[i].key.empty() && lines_[i].section == section && lines_[i].key == key) {
            lines_.erase(lines_.begin() + std::ptrdiff_t(i));
            return;
        }
}

}  // namespace ps2::ui
