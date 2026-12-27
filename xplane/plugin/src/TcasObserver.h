#pragma once

#include "Udp.h"
#include "XPLMDataAccess.h"
#include <cstdint>
#include <set>

namespace Meridian {

class TcasObserver {
    bool resolved = false;
    bool lastHadTargets = false;
    double lastSentAt = -1e9;

    XPLMDataRef modeSRef = nullptr;
    XPLMDataRef latRef = nullptr, lonRef = nullptr, eleRef = nullptr;
    XPLMDataRef hdgRef = nullptr, gsRef = nullptr, vsRef = nullptr;
    XPLMDataRef onGroundRef = nullptr, flightIdRef = nullptr, icaoTypeRef = nullptr;
    XPLMDataRef ssrModeRef = nullptr, wakeSpanRef = nullptr;

    void Resolve();
public:
    void Tick(double now, bool connected, bool xpmpOwned,
              const std::set<int>& ownModeSIds, Udp& udp, const sockaddr_in& peer);
    void Reset();
};

} // namespace Meridian
