#include "Pushback.h"
#include "XPLMDataAccess.h"
#include "XPLMGraphics.h"
#include "XPLMScenery.h"
#include "XPLMUtilities.h"

#include <cmath>
#include <iostream>
#include <map>
#include <memory>
#include <stdexcept>
#include <string>

namespace {

struct FakeRef {
    double d = 0.0;
    float f = 0.0f;
    int i = 0;
    int vi[32] = {};
};

std::map<std::string, std::unique_ptr<FakeRef>> refs;
FakeRef probeRef;

FakeRef* Ref(XPLMDataRef ref) {
    return static_cast<FakeRef*>(ref);
}

void Check(bool condition, const char* what) {
    if (!condition) throw std::runtime_error(what);
}

} // namespace

extern "C" {

XPLMDataRef XPLMFindDataRef(const char* inDataRef) {
    auto& slot = refs[inDataRef];
    if (!slot) slot = std::make_unique<FakeRef>();
    return slot.get();
}

int XPLMGetDatai(XPLMDataRef ref) { return ref ? Ref(ref)->i : 0; }
void XPLMSetDatai(XPLMDataRef ref, int value) { if (ref) Ref(ref)->i = value; }
float XPLMGetDataf(XPLMDataRef ref) { return ref ? Ref(ref)->f : 0.0f; }
void XPLMSetDataf(XPLMDataRef ref, float value) { if (ref) Ref(ref)->f = value; }
double XPLMGetDatad(XPLMDataRef ref) { return ref ? Ref(ref)->d : 0.0; }
void XPLMSetDatad(XPLMDataRef ref, double value) { if (ref) Ref(ref)->d = value; }
void XPLMSetDatavi(XPLMDataRef ref, int* values, int offset, int count) {
    if (!ref || !values) return;
    for (int n = 0; n < count && offset + n < 32; ++n) Ref(ref)->vi[offset + n] = values[n];
}
int XPLMGetDatavi(XPLMDataRef ref, int* values, int offset, int count) {
    if (!ref) return 0;
    if (!values) return 32;
    int copied = 0;
    for (int n = 0; n < count && offset + n < 32; ++n, ++copied) values[n] = Ref(ref)->vi[offset + n];
    return copied;
}

void XPLMWorldToLocal(double latitude, double longitude, double altitude,
                      double* outX, double* outY, double* outZ) {
    *outX = longitude * 85000.0;
    *outY = altitude;
    *outZ = -latitude * 111320.0;
}

XPLMProbeRef XPLMCreateProbe(XPLMProbeType) { return &probeRef; }
void XPLMDestroyProbe(XPLMProbeRef) {}
XPLMProbeResult XPLMProbeTerrainXYZ(XPLMProbeRef, float, float, float, XPLMProbeInfo_t* info) {
    if (info) info->locationY = 600.0f;
    return xplm_ProbeHitTerrain;
}

void XPLMDebugString(const char*) {}

} // extern "C"

int main() {
    Ref(XPLMFindDataRef("sim/flightmodel/position/latitude"))->d = 40.369157;
    Ref(XPLMFindDataRef("sim/flightmodel/position/longitude"))->d = -3.779248;
    Ref(XPLMFindDataRef("sim/flightmodel/position/elevation"))->d = 630.0;
    Ref(XPLMFindDataRef("sim/flightmodel/position/local_y"))->d = 642.0;
    Ref(XPLMFindDataRef("sim/flightmodel/position/psi"))->f = 181.5f;

    Meridian::PushbackStart(false, true, 352.0, false);
    // A direct plugin push starts near a large steady-clock value. The first
    // tick prepares it at that time; it must not be interpreted as 300+ s old.
    Meridian::PushbackTick(250000.0, 0.02);
    Check(Meridian::PushbackActive(), "direct plugin push expired on its first tick");
    const double x0 = Ref(XPLMFindDataRef("sim/flightmodel/position/local_x"))->d;
    const double z0 = Ref(XPLMFindDataRef("sim/flightmodel/position/local_z"))->d;
    for (int step = 1; step <= 100; ++step) {
        Meridian::PushbackTick(250000.0 + step * 0.02, 0.02);
    }
    Check(Meridian::PushbackActive(), "direct plugin push stopped before its limits");
    const double dx = Ref(XPLMFindDataRef("sim/flightmodel/position/local_x"))->d - x0;
    const double dz = Ref(XPLMFindDataRef("sim/flightmodel/position/local_z"))->d - z0;
    Check(std::hypot(dx, dz) > 2.0, "direct plugin push did not move the aircraft");
    Check(Ref(XPLMFindDataRef("sim/operation/override/override_planepath"))->vi[0] == 1,
          "direct plugin push did not keep plane-path override engaged");
    Meridian::PushbackStop();
    Check(!Meridian::PushbackActive(), "pushback stop did not become idle");
    std::cout << "pushback direct-start regression passed\n";
    return 0;
}
