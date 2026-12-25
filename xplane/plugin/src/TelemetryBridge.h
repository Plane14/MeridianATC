#pragma once

#include "Traffic.h"
#include "Udp.h"
#include "XPLMDataAccess.h"
#include "XPLMUtilities.h"
#include <string>

namespace Meridian {

class TelemetryBridge {
    bool resolved = false;
    bool enabled = true;
    double intervalS = 0.10;
    double lastSentAt = -1e9;

    XPLMDataRef latRef = nullptr, lonRef = nullptr, eleRef = nullptr, aglRef = nullptr;
    XPLMDataRef hdgRef = nullptr, magHdgRef = nullptr, pitchRef = nullptr, rollRef = nullptr;
    XPLMDataRef iasRef = nullptr, gsRef = nullptr, vsRef = nullptr, gndRef = nullptr;
    XPLMDataRef com1ActRef = nullptr, com1StbyRef = nullptr;
    XPLMDataRef com2ActRef = nullptr, com2StbyRef = nullptr;
    XPLMDataRef xpdrRef = nullptr, xpdrModeRef = nullptr;
    XPLMDataRef baroSetRef = nullptr, baroCurRef = nullptr;
    bool baroCurIsPascal = true;
    XPLMDataRef acfIcaoRef = nullptr, acfTailRef = nullptr;

    void Resolve();
public:
    void Configure(const TelemetryCfg& cfg);
    void Tick(double now, bool connected, Udp& udp, const sockaddr_in& peer);
    bool SetDataRef(const DrefWrite& write);
    bool ExecuteCommand(const CommandOp& op);
    void Reset();
};

} // namespace Meridian
