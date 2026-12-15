#include "Pushback.h"
#include "Common.h"
#include "XPLMDataAccess.h"
#define _USE_MATH_DEFINES
#include <cmath>
#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

namespace Meridian {
namespace {

// The native tug gets this long to attach before the plugin takes the
// push over itself: X-Plane 12.4's service accepts the command and then
// never moves a muscle, and BetterPushback v0.48 never starts in this
// beta either -- but a beta that fixes the tug is used the moment it
// attaches, so the fallback ordering costs nothing.
constexpr double NativeGraceS = 8.0;
constexpr double PushMps = 1.5;
// Straight first, the way a tug does it: the turn only starts once the
// tail is clear of the stand, then at a walking yaw rate.
constexpr double StraightBeforeTurnM = 6.0;
constexpr double YawRateDegS = 5.0;
constexpr double MaxTurnDeg = 70.0;
// A backend that dies mid-push never sends the stop: the safety release
// is generous against a real brief and short against a runaway.
constexpr double MaxPushM = 120.0;
constexpr double MaxPushS = 300.0;

enum class Mode { Idle, NativeWait, PluginPush };

struct State {
    Mode mode = Mode::Idle;
    double since = 0.0;
    bool noseLeft = false, noseRight = false;
    double lat0 = 0.0, lon0 = 0.0, elev0 = 0.0;
    float psi0 = 0.0f;
    double lat = 0.0, lon = 0.0;
    float psi = 0.0f;
    double pushedM = 0.0, turnedDeg = 0.0;
    bool overrideEngaged = false;
};

State push;

XPLMDataRef towRef = nullptr;
XPLMDataRef latRef = nullptr, lonRef = nullptr, elevRef = nullptr;
XPLMDataRef psiRef = nullptr, overrideRef = nullptr;

void ResolveRefs() {
    if (!towRef) towRef = XPLMFindDataRef("sim/flightmodel2/misc/tow_in_progress");
    if (!latRef) latRef = XPLMFindDataRef("sim/flightmodel/position/latitude");
    if (!lonRef) lonRef = XPLMFindDataRef("sim/flightmodel/position/longitude");
    if (!elevRef) elevRef = XPLMFindDataRef("sim/flightmodel/position/elevation");
    if (!psiRef) psiRef = XPLMFindDataRef("sim/flightmodel/position/psi");
    if (!overrideRef) overrideRef = XPLMFindDataRef("sim/operation/override/override_planepath");
}

bool TowInProgress() {
    return towRef && XPLMGetDatai(towRef) != 0;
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
    int zero = 0;
    XPLMSetDatavi(overrideRef, &zero, 0, 1);
    push.overrideEngaged = false;
    Log("pushback: plane path override released");
}

} // namespace

void PushbackStart(bool noseLeft, bool noseRight) {
    ResolveRefs();
    push = State{};
    push.mode = Mode::NativeWait;
    push.noseLeft = noseLeft;
    push.noseRight = noseRight;
    Log("pushback: start requested, native tug given its grace");
}

void PushbackStop() {
    if (push.mode == Mode::Idle) return;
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
    if (!latRef || !lonRef || !elevRef || !psiRef) return;
    if (push.since == 0.0) push.since = now;
    const double age = now - push.since;

    if (push.mode == Mode::NativeWait) {
        if (TowInProgress()) {
            // The native service attached: the tug owns the push from
            // here and the plugin never interferes. The state resets
            // rather than idles so a second push starts clean.
            push = State{};
            Log("pushback: native tug attached, plugin standing down");
            return;
        }
        if (age < NativeGraceS) return;
        // The dead-beta case: no tug ever came. Capture the geometry
        // the push starts from and take the plane's path over.
        push.lat0 = push.lat = XPLMGetDatad(latRef);
        push.lon0 = push.lon = XPLMGetDatad(lonRef);
        push.elev0 = XPLMGetDatad(elevRef);
        push.psi0 = push.psi = XPLMGetDataf(psiRef);
        push.pushedM = 0.0;
        push.turnedDeg = 0.0;
        EngageOverride();
        push.mode = Mode::PluginPush;
        return;
    }

    // PluginPush: terminate on the safety envelope alone -- the backend's
    // own stop is the ordinary end.
    if (push.pushedM >= MaxPushM || age >= MaxPushS) {
        PushbackStop();
        return;
    }
    if (dt <= 0.0 || dt > 0.5) dt = 0.02;

    // The turn's direction: nose_left swings the nose toward decreasing
    // heading while the tail leads. Only once the straight segment has
    // the tail clear.
    double yaw = 0.0;
    if (push.pushedM >= StraightBeforeTurnM && (push.noseLeft || push.noseRight)) {
        const double room = MaxTurnDeg - push.turnedDeg;
        if (room > 0.0) {
            yaw = std::min(YawRateDegS * dt, room);
            if (push.noseLeft) yaw = -yaw;
            push.turnedDeg += std::fabs(yaw);
            push.psi = static_cast<float>(push.psi + yaw);
        }
    }

    // Travel backwards along where the nose points: the tail leads the
    // way the tug pushes.
    const double stepM = PushMps * dt;
    const double tailRad = (static_cast<double>(push.psi) + 180.0) * M_PI / 180.0;
    const double dNorth = stepM * std::cos(tailRad);
    const double dEast = stepM * std::sin(tailRad);
    push.lat += dNorth / 111320.0;
    const double cosLat = std::cos(push.lat * M_PI / 180.0);
    if (cosLat > 1e-6) push.lon += dEast / (111320.0 * cosLat);
    push.pushedM += stepM;

    XPLMSetDatad(latRef, push.lat);
    XPLMSetDatad(lonRef, push.lon);
    // The apron is flat for the length of any brief: holding the start
    // elevation keeps the gear exactly on the pavement it left.
    XPLMSetDatad(elevRef, push.elev0);
    XPLMSetDataf(psiRef, push.psi);
}

} // namespace Meridian
