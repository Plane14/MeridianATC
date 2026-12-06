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

inline std::filesystem::path PluginRootFromXpl(const char* pluginPath) {
    return std::filesystem::path(pluginPath).parent_path().parent_path();
}

} // namespace Meridian
