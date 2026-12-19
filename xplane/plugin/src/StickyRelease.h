#pragma once
#include <string>
#include <vector>

namespace Meridian {

// The input channels an override flag hands to whoever latched it. A write
// of zero to the flag is the backend handing them back, and the plugin's
// per-frame reapplication of the last value written to each must end with
// it -- otherwise the pilot's pedals (or the next phase's autopilot) fight a
// frozen surface the backend no longer believes it is holding.
inline std::vector<std::string> ChannelsGovernedBy(const std::string& path) {
    static const std::string ovr = "sim/operation/override/";
    if (path.rfind(ovr, 0) != 0) return {};
    const std::string flag = path.substr(ovr.size());
    const std::vector<std::string> heading = {
        "sim/joystick/yoke_heading_ratio", "sim/flightmodel2/controls/heading_ratio"};
    const std::vector<std::string> pitch = {"sim/joystick/yoke_pitch_ratio"};
    const std::vector<std::string> roll = {"sim/joystick/yoke_roll_ratio"};
    if (flag == "override_joystick_heading") return heading;
    if (flag == "override_joystick_pitch") return pitch;
    if (flag == "override_joystick_roll") return roll;
    if (flag == "override_joystick") {
        std::vector<std::string> all = heading;
        all.insert(all.end(), pitch.begin(), pitch.end());
        all.insert(all.end(), roll.begin(), roll.end());
        return all;
    }
    return {};
}

inline std::string StickyBase(const std::string& path) {
    return path.substr(0, path.find('['));
}

// True when a sticky entry at ``stickyPath`` must stop being re-applied
// because ``write`` (path, value) released the override that governs it.
inline bool ReleasedBy(const std::string& stickyPath, const std::string& writePath,
                       double writeValue) {
    if (writeValue != 0.0) return false;
    if (stickyPath == writePath) return true;
    const std::string base = StickyBase(stickyPath);
    for (const auto& channel : ChannelsGovernedBy(StickyBase(writePath))) {
        if (channel == base) return true;
    }
    return false;
}

}  // namespace Meridian
