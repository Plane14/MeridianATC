#pragma once

#include "XPLMUtilities.h"
#include <chrono>
#include <filesystem>
#include <string>

namespace Meridian {

inline double Now() {
    return std::chrono::duration<double>(
        std::chrono::steady_clock::now().time_since_epoch()).count();
}

inline void Log(const std::string& text) {
    XPLMDebugString(("MeridianATC-XP: " + text + "\n").c_str());
}

inline std::string Trim(std::string s) {
    auto first = s.find_first_not_of(" \t\r\n");
    return first == std::string::npos
        ? std::string{}
        : s.substr(first, s.find_last_not_of(" \t\r\n") - first + 1);
}

// Replace invalid UTF-8 bytes or ASCII control chars so nlohmann::json::dump()
// can never throw type_error.316 and abort the flight loop.
inline std::string SanitizeUtf8(const std::string& raw, bool allowNewlines = false) {
    std::string out;
    out.reserve(raw.size());
    size_t i = 0;
    const size_t n = raw.size();
    while (i < n) {
        const unsigned char c = static_cast<unsigned char>(raw[i]);
        if (c < 0x80) {
            if (c >= 0x20 && c != 0x7F) out.push_back(static_cast<char>(c));
            else if (allowNewlines && (c == '\n' || c == '\r' || c == '\t')) out.push_back(static_cast<char>(c));
            ++i;
            continue;
        }
        size_t need = 0;
        if ((c & 0xE0) == 0xC0 && c >= 0xC2) need = 2;
        else if ((c & 0xF0) == 0xE0) need = 3;
        else if ((c & 0xF8) == 0xF0 && c <= 0xF4) need = 4;
        bool valid = need > 0 && i + need <= n;
        for (size_t k = 1; valid && k < need; ++k) {
            if ((static_cast<unsigned char>(raw[i + k]) & 0xC0) != 0x80) valid = false;
        }
        if (valid) {
            out.append(raw, i, need);
            i += need;
        } else {
            out.push_back('?');
            ++i;
        }
    }
    return out;
}

inline std::filesystem::path PluginRootFromXpl(const char* pluginPath) {
    return std::filesystem::path(pluginPath).parent_path().parent_path();
}

} // namespace Meridian
