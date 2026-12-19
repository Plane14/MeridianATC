#include "TcasObserver.h"
#include "Common.h"
#include "Traffic.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <vector>

namespace Meridian {

void TcasObserver::Resolve() {
    if (resolved) return;
    resolved = true;
    modeSRef = XPLMFindDataRef("sim/cockpit2/tcas/targets/modeS_id");
    latRef = XPLMFindDataRef("sim/cockpit2/tcas/targets/position/lat");
    lonRef = XPLMFindDataRef("sim/cockpit2/tcas/targets/position/lon");
    eleRef = XPLMFindDataRef("sim/cockpit2/tcas/targets/position/ele");
    hdgRef = XPLMFindDataRef("sim/cockpit2/tcas/targets/position/psi");
    gsRef = XPLMFindDataRef("sim/cockpit2/tcas/targets/position/V_msc");
    vsRef = XPLMFindDataRef("sim/cockpit2/tcas/targets/position/vertical_speed_fpm");
    onGroundRef = XPLMFindDataRef("sim/cockpit2/tcas/targets/position/weight_on_wheels");
    flightIdRef = XPLMFindDataRef("sim/cockpit2/tcas/targets/flight_id");
    icaoTypeRef = XPLMFindDataRef("sim/cockpit2/tcas/targets/icao_type");
    ssrModeRef = XPLMFindDataRef("sim/cockpit2/tcas/targets/ssr_mode");
    wakeSpanRef = XPLMFindDataRef("sim/cockpit2/tcas/targets/wake/wing_span_m");
}

void TcasObserver::Tick(double now, bool connected, bool xpmpOwned,
                        const std::set<int>& ownModeSIds,
                        Udp& udp, const sockaddr_in& peer) {
    if (!connected || now - lastSentAt < 0.5) return;
    Resolve();
    lastSentAt = now;
    if (!modeSRef || !latRef || !lonRef || !eleRef) return;

    // If XPMP2 owns TCAS exclusively, only report non-Meridian targets if any.
    (void)xpmpOwned;
    constexpr int MaxSlots = 64;
    std::vector<int> modeS(MaxSlots, 0);
    const int n = std::min(MaxSlots, XPLMGetDatavi(modeSRef, modeS.data(), 0, MaxSlots));
    if (n <= 1) return; // slot 0 is always ownship

    std::vector<float> lats(n, 0), lons(n, 0), eles(n, 0), hdgs(n, 0), gss(n, 0), vss(n, 0);
    // Verified int[64] in X-Plane 12 DataRefs.txt: sim/cockpit2/tcas/targets/position/weight_on_wheels
    std::vector<int> wow(n, 0);
    XPLMGetDatavf(latRef, lats.data(), 0, n);
    XPLMGetDatavf(lonRef, lons.data(), 0, n);
    XPLMGetDatavf(eleRef, eles.data(), 0, n);
    if (hdgRef) XPLMGetDatavf(hdgRef, hdgs.data(), 0, n);
    if (gsRef) XPLMGetDatavf(gsRef, gss.data(), 0, n);
    if (vsRef) XPLMGetDatavf(vsRef, vss.data(), 0, n);
    if (onGroundRef) XPLMGetDatavi(onGroundRef, wow.data(), 0, n);

    std::vector<char> flightIds(static_cast<size_t>(n) * 8, '\0');
    std::vector<char> icaoTypes(static_cast<size_t>(n) * 8, '\0');
    if (flightIdRef) XPLMGetDatab(flightIdRef, flightIds.data(), 0, n * 8);
    if (icaoTypeRef) XPLMGetDatab(icaoTypeRef, icaoTypes.data(), 0, n * 8);

    auto readSlotStr = [](const std::vector<char>& buf, int slot) -> std::string {
        const size_t offset = static_cast<size_t>(slot) * 8;
        if (offset + 8 > buf.size()) return {};
        std::string raw;
        for (size_t i = 0; i < 8 && buf[offset + i] != '\0'; ++i) {
            raw.push_back(buf[offset + i]);
        }
        return Trim(SanitizeUtf8(raw));
    };

    Json list = Json::array();
    for (int i = 1; i < n; ++i) {
        if (modeS[i] <= 0) continue;
        if (ownModeSIds.count(modeS[i])) continue;
        const double lat = lats[i], lon = lons[i], eleM = eles[i];
        if (!std::isfinite(lat) || !std::isfinite(lon) || (lat == 0.0 && lon == 0.0)) continue;
        std::string cs = readSlotStr(flightIds, i);
        if (cs.empty()) {
            char hex[16];
            std::snprintf(hex, sizeof(hex), "%06X", modeS[i] & 0xFFFFFF);
            cs = hex;
        }
        std::string acType = readSlotStr(icaoTypes, i);
        list.push_back({
            {"slot", i},
            {"mode_s", modeS[i]},
            {"id", cs},
            {"type", acType},
            {"lat", lat},
            {"lon", lon},
            {"alt_ft", eleM / 0.3048},
            {"hdg", Wrap(hdgs[i])},
            {"gs_kt", std::max(0.0f, gss[i]) * 1.943844},
            {"vs_fpm", vss[i]},
            {"gnd", wow[i] != 0}
        });
    }
    static bool lastHadTargets = false;
    if (!list.empty() || lastHadTargets) {
        lastHadTargets = !list.empty();
        Json msg = {{"v", 2}, {"t", "tcas"}, {"ac", list}};
        udp.SendChunked(msg.dump(), peer);
    }
}

void TcasObserver::Reset() {
    resolved = false;
    lastSentAt = -1e9;
}

} // namespace Meridian
