#include "Pushback.h"
#include "Common.h"
#include "XPLMDataAccess.h"
#include "XPLMGraphics.h"
#include "XPLMScenery.h"
#define _USE_MATH_DEFINES
#include <algorithm>
#include <cmath>
#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

namespace Meridian {
namespace {

constexpr double NativeGraceS = 20.0;
constexpr double PushMps = 1.5;
constexpr double StraightBeforeTurnM = 6.0;
constexpr double YawRateDegS = 5.0;
constexpr double MaxTurnDeg = 70.0;
constexpr double MaxPushM = 120.0;
constexpr double MaxPushS = 300.0;

enum class Mode { Idle, NativeWait, PluginPush };

struct State {
    Mode mode = Mode::Idle;
    double since = 0.0;
    bool noseLeft = false, noseRight = false;
    double lat0 = 0.0, lon0 = 0.0, elev0 = 0.0;
    double lat = 0.0, lon = 0.0;
    double gearHeight = 0.0;
    float psi = 0.0f;
    double pushedM = 0.0, turnedDeg = 0.0;
    double targetHeading = -1.0;
    bool capture = false;
    bool overrideEngaged = false;
    bool prepared = false;
};

State push;

XPLMDataRef towRef = nullptr;
XPLMDataRef bpStateRef = nullptr;
XPLMDataRef latRef = nullptr, lonRef = nullptr, elevRef = nullptr;
XPLMDataRef lxRef = nullptr, lyRef = nullptr, lzRef = nullptr;
XPLMDataRef psiRef = nullptr, overrideRef = nullptr;
XPLMDataRef pausedRef = nullptr;
XPLMDataRef vxRef = nullptr, vyRef = nullptr, vzRef = nullptr;
XPLMProbeRef pushProbe = nullptr;
bool pushPaused = false;
double pushPausedAt = 0.0;

void ResolveRefs() {
    if (!towRef) towRef = XPLMFindDataRef("sim/flightmodel2/misc/tow_in_progress");
    if (!bpStateRef) bpStateRef = XPLMFindDataRef("bp/started");
    if (!latRef) latRef = XPLMFindDataRef("sim/flightmodel/position/latitude");
    if (!lonRef) lonRef = XPLMFindDataRef("sim/flightmodel/position/longitude");
    if (!elevRef) elevRef = XPLMFindDataRef("sim/flightmodel/position/elevation");
    if (!lxRef) lxRef = XPLMFindDataRef("sim/flightmodel/position/local_x");
    if (!lyRef) lyRef = XPLMFindDataRef("sim/flightmodel/position/local_y");
    if (!lzRef) lzRef = XPLMFindDataRef("sim/flightmodel/position/local_z");
    if (!psiRef) psiRef = XPLMFindDataRef("sim/flightmodel/position/psi");
    if (!overrideRef) overrideRef = XPLMFindDataRef("sim/operation/override/override_planepath");
    if (!pausedRef) pausedRef = XPLMFindDataRef("sim/time/paused");
    if (!vxRef) vxRef = XPLMFindDataRef("sim/flightmodel/position/local_vx");
    if (!vyRef) vyRef = XPLMFindDataRef("sim/flightmodel/position/local_vy");
    if (!vzRef) vzRef = XPLMFindDataRef("sim/flightmodel/position/local_vz");
    if (!pushProbe) pushProbe = XPLMCreateProbe(xplm_ProbeY);
}

bool TugActive() {
    if (towRef && XPLMGetDatai(towRef) != 0) return true;
    if (bpStateRef && XPLMGetDatai(bpStateRef) != 0) return true;
    return false;
}

void EngageOverride() {
    if (!overrideRef || push.overrideEngaged) return;
    int one = 1;
    XPLMSetDatavi(overrideRef, &one, 0, 1);
    push.overrideEngaged = true;
    Log("pushback: plane path override engaged, plugin push begins");
}

void ReleaseOverride() {
    if (!overrideRef || !push.overrideEngaged) return;
    if (vxRef) XPLMSetDataf(vxRef, 0.0f);
    if (vyRef) XPLMSetDataf(vyRef, 0.0f);
    if (vzRef) XPLMSetDataf(vzRef, 0.0f);
    int zero = 0;
    XPLMSetDatavi(overrideRef, &zero, 0, 1);
    push.overrideEngaged = false;
    Log("pushback: plane path override released");
}

float WrapHeading(double deg) {
    double h = std::fmod(deg, 360.0);
    if (h < 0.0) h += 360.0;
    return static_cast<float>(h);
}

} // namespace

namespace {

void PreparePluginPush(double now) {
    push.lat0 = push.lat = XPLMGetDatad(latRef);
    push.lon0 = push.lon = XPLMGetDatad(lonRef);
    push.elev0 = XPLMGetDatad(elevRef);
    push.psi = WrapHeading(XPLMGetDataf(psiRef));
    push.gearHeight = 0.0;
    if (pushProbe) {
        const double lx = XPLMGetDatad(lxRef);
        const double ly = XPLMGetDatad(lyRef);
        const double lz = XPLMGetDatad(lzRef);
        XPLMProbeInfo_t info{};
        info.structSize = sizeof(info);
        if (XPLMProbeTerrainXYZ(pushProbe, static_cast<float>(lx),
                                static_cast<float>(ly + 50.0),
                                static_cast<float>(lz), &info) == xplm_ProbeHitTerrain) {
            push.gearHeight = ly - static_cast<double>(info.locationY);
        }
    }
    push.pushedM = 0.0;
    push.turnedDeg = 0.0;
    push.since = now;
    push.prepared = true;
    EngageOverride();
    push.mode = Mode::PluginPush;
}

} // namespace

void PushbackStart(bool noseLeft, bool noseRight, double targetHeading,
                   bool nativeGrace) {
    ResolveRefs();
    // Always release any prior override before resetting state.
    ReleaseOverride();
    push = State{};
    push.mode = nativeGrace ? Mode::NativeWait : Mode::PluginPush;
    push.noseLeft = noseLeft;
    push.noseRight = noseRight;
    push.targetHeading = targetHeading >= 0.0 && targetHeading <= 360.0
        ? std::fmod(targetHeading, 360.0) : -1.0;
    Log(nativeGrace
        ? "pushback: start requested, native tug given its grace"
        : "pushback: plugin push requested directly");
}

void PushbackStop() {
    const bool hadOverride = push.overrideEngaged;
    if (push.mode == Mode::Idle && !hadOverride) return;
    ReleaseOverride();
    push = State{};
    Log("pushback: stopped");
}

bool PushbackActive() {
    return push.mode != Mode::Idle;
}

void PushbackTick(double now, double dt) {
    if (push.mode == Mode::Idle) return;
    ResolveRefs();
    if (!latRef || !lonRef || !elevRef || !lxRef || !lyRef || !lzRef || !psiRef) return;
    if (pausedRef && XPLMGetDatai(pausedRef) != 0) {
        if (!pushPaused) {
            pushPaused = true;
            pushPausedAt = now;
        }
        return;
    }
    if (pushPaused) {
        if (push.since != 0.0) push.since += now - pushPausedAt;
        pushPaused = false;
    }
    if (push.mode == Mode::NativeWait) {
        if (push.since == 0.0) push.since = now;
        const double waitAge = now - push.since;
        if (TugActive()) {
            push = State{};
            Log("pushback: tug attached, plugin standing down");
            return;
        }
        if (waitAge < NativeGraceS) return;
        PreparePluginPush(now);
        return;
    }

    if (!push.prepared) {
        PreparePluginPush(now);
        return;
    }
    const double age = now - push.since;

    if (push.pushedM >= MaxPushM || age >= MaxPushS) {
        PushbackStop();
        return;
    }
    if (dt <= 0.0 || dt > 0.5) dt = 0.02;

    if (push.pushedM >= StraightBeforeTurnM && (push.noseLeft || push.noseRight)) {
        if (push.targetHeading >= 0.0) {
            // The briefed heading is the aircraft heading to finish on. While
            // the commanded arc is still large its nose-left/right sign owns
            // the turn; inside the capture cone the shortest error owns it so
            // a small overshoot corrects back rather than winding around.
            const double psi = static_cast<double>(push.psi);
            double remaining = 0.0;
            const double shortest = std::fmod(push.targetHeading - psi + 540.0, 360.0) - 180.0;
            if (!push.capture) {
                if (push.noseRight) {
                    remaining = std::fmod(push.targetHeading - psi + 360.0, 360.0);
                } else {
                    remaining = -std::fmod(psi - push.targetHeading + 360.0, 360.0);
                }
                if (std::fabs(remaining) <= 45.0) push.capture = true;
            }
            if (push.capture) remaining = shortest;
            if (std::fabs(remaining) > 0.5) {
                const double yaw = std::copysign(
                    std::min(YawRateDegS * dt, std::fabs(remaining)), remaining);
                push.turnedDeg += std::fabs(yaw);
                push.psi = WrapHeading(psi + yaw);
            }
        } else {
            // Compatibility for an older backend that only sent left/right:
            // preserve the bounded historical turn rather than winding forever.
            const double room = MaxTurnDeg - push.turnedDeg;
            if (room > 0.0) {
                double yaw = std::min(YawRateDegS * dt, room);
                if (push.noseLeft) yaw = -yaw;
                push.turnedDeg += std::fabs(yaw);
                push.psi = WrapHeading(static_cast<double>(push.psi) + yaw);
            }
        }
    }

    const double stepM = PushMps * dt;
    const double tailRad = (static_cast<double>(push.psi) + 180.0) * M_PI / 180.0;
    const double dNorth = stepM * std::cos(tailRad);
    const double dEast = stepM * std::sin(tailRad);
    push.lat += dNorth / 111320.0;
    const double cosLat = std::cos(push.lat * M_PI / 180.0);
    if (cosLat > 1e-6) push.lon += dEast / (111320.0 * cosLat);
    push.pushedM += stepM;

    // Convert WGS84 target to X-Plane local coordinates (lat/lon/elev are read-only!).
    double lx = 0.0, ly = 0.0, lz = 0.0;
    XPLMWorldToLocal(push.lat, push.lon, push.elev0, &lx, &ly, &lz);
    if (pushProbe) {
        XPLMProbeInfo_t info{};
        info.structSize = sizeof(info);
        if (XPLMProbeTerrainXYZ(pushProbe, static_cast<float>(lx),
                                static_cast<float>(ly + 50.0),
                                static_cast<float>(lz), &info) == xplm_ProbeHitTerrain) {
            const double candY = static_cast<double>(info.locationY) + push.gearHeight;
            if (std::fabs(candY - ly) <= 5.0) {
                ly = candY;
            }
        }
    }
    XPLMSetDatad(lxRef, lx);
    XPLMSetDatad(lyRef, ly);
    XPLMSetDatad(lzRef, lz);
    XPLMSetDataf(psiRef, push.psi);
}

void PushbackShutdown() {
    PushbackStop();
    if (pushProbe) {
        XPLMDestroyProbe(pushProbe);
        pushProbe = nullptr;
    }
}

} // namespace Meridian
