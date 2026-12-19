#pragma once

#include "Traffic.h"
#include "Udp.h"
#include "XPMPAircraft.h"
#include "XPLMDataAccess.h"
#include "XPLMInstance.h"
#include "XPLMProcessing.h"
#include "XPLMScenery.h"
#include <cmath>
#include <filesystem>
#include <map>
#include <memory>
#include <set>
#include <string>
#include <vector>

namespace Meridian {

struct Config {
    int port = 49020;
    bool labels = true, tcas = true;
    std::vector<std::filesystem::path> csl;
};

class TrafficAircraft : public XPMP2::Aircraft {
    Motion motion;
    XPLMProbeRef probe = nullptr;
    bool probeValid = false;
    double lastProbeLat = 0.0, lastProbeLon = 0.0, lastProbeAltM = 0.0;
    double lastProbeAt = -1e9;
    bool wasOnGround = false;
    bool contrailsActive = false;
public:
    std::string modelKey;
    AircraftState applied;
    double agl_ft = -1.0;
    std::string classification;
    double animationAt = -1.0;
    float propAngle = 0.0f, engineAngle = 0.0f;

    TrafficAircraft(const AircraftState& s, double now, bool visible);
    ~TrafficAircraft() override;
    int ModeSId() const { return static_cast<int>(modeS_id); }
    void Apply(const AircraftState& s, double now, bool visible, bool update = true);
    void AnimateRotation(const AircraftState& s, double now);
    void UpdatePosition(float, int) override;
};

class TrafficRenderer {
    std::filesystem::path root;
    bool visible = true;
    bool xpmpOwned = false;
    bool nativeAcquired = false, nativeBlocked = false;
    XPLMDataRef ovrAuto = nullptr, ovrPath = nullptr;
    std::map<int, std::pair<std::string, std::string>> nativeSlots;
    // Dead-reckoning state per slot. X-Plane does not fly an acquired AI
    // plane at all -- it hangs exactly where it is put -- so the roster's
    // motion is integrated here every frame and the planes are positioned
    // explicitly, the way every multiplayer client steers them.
    struct NativeDrift {
        double lat = 0, lon = 0, ele = 0;
        double fixLat = 0, fixLon = 0, fixEle = 0;
        double corrLat = 0, corrLon = 0, corrEle = 0;
        double fixAt = 0;
        double probedAt = -100.0;
        double terrainY = 0;
        double gearHeight = 0;
        bool terrainKnown = false;
        bool gearKnown = false;
        bool valid = false;
        static double WrapLon(double lon) {
            while (lon > 180.0) lon -= 360.0;
            while (lon < -180.0) lon += 360.0;
            return lon;
        }
        void ApplyCorrection(double dt) {
            if (corrLat == 0 && corrLon == 0 && corrEle == 0) return;
            const double f = 1.0 - std::exp(-dt / 1.5);
            lat += corrLat * f; corrLat *= (1.0 - f);
            lon = WrapLon(lon + corrLon * f); corrLon *= (1.0 - f);
            ele += corrEle * f; corrEle *= (1.0 - f);
        }
    };
    XPLMProbeRef terrainProbe = nullptr;
    std::map<int, NativeDrift> nativeDrift;
    std::map<int, NativeAssign> nativeRoster;
    XPLMDataRef refX[20]{}, refY[20]{}, refZ[20]{}, refPsi[20]{}, refThe[20]{}, refPhi[20]{};
    XPLMDataRef posRefLat[20]{}, posRefLon[20]{}, posRefEl[20]{};
    XPLMDataRef posRefPsi[20]{}, posRefPhi[20]{}, posRefThe[20]{};
    XPLMDataRef posRefVx[20]{}, posRefVy[20]{}, posRefVz[20]{};
    XPLMDataRef tcasModeSRef = nullptr;
    bool nativeRefsResolved = false;
    bool acfScanned = false;
    std::vector<std::filesystem::path> acfList;
    std::map<std::string, std::vector<std::filesystem::path>> acfByIcao;

    std::map<std::string, std::unique_ptr<TrafficAircraft>> aircraft;
    std::vector<std::unique_ptr<TrafficAircraft>> retiredAircraft;
    std::set<std::string> unmatched;

    XPLMObjectRef followmeObject = nullptr;
    XPLMInstanceRef followmeInstance = nullptr;
    XPLMProbeRef followmeProbe = nullptr;
    double followmeProbeAt = -1e9;
    double followmeProbeLat = 0.0, followmeProbeLon = 0.0;
    float followmeTerrainY = 0.0f;
    bool followmeProbeValid = false;
    XPLMFlightLoopID retireLoop = nullptr;

    void ScanAcf();
    std::filesystem::path FindAcf(const std::string& needle);
    int AcfScore(const std::filesystem::path& p) const;
    std::filesystem::path BestIcao(const std::string& code, bool freighter = false) const;
    std::string ModelFor(const std::string& type, const std::string& op);
    void EnableNative(const Config& cfg);
    void SeedPosition(int slot, const NativeAssign& assign);
    void RetireAircraft(std::unique_ptr<TrafficAircraft>& ac);
    void RetireAircraft(const std::string& id);
public:
    void SetRoot(const std::filesystem::path& pluginRoot) { root = pluginRoot; }
    bool Init(const Config& cfg);
    void LoadCSL(const Config& cfg);
    void ApplyLabels(bool enabled);
    void ApplyTCAS(bool enabled);
    void LoadFollowMe();
    void FollowMeCar(const Session& session, double now);
    void Sync(const Session& session, double now);
    void MaintainNative();
    void ApplyRoster(const std::vector<NativeAssign>& roster, bool exclusive, const Config& cfg);
    void IntegrateNative(double dt, double now);
    void ClearNative(const Config& cfg, bool reenableTcas = true);
    void ReleaseNativeForReload();
    Json NativePositions();
    size_t NativeCount() const { return nativeSlots.size(); }
    bool NativeAcquired() const { return nativeAcquired; }
    Json StatusJson(const Session& session, const char* version, const Json& fms, double now);
    void AnswerMatch(const Packet& packet, Udp& udp, const sockaddr_in& to);
    void RetireAllAircraft();
    void FlushRetired();
    void ToggleVisible();
    bool Visible() const { return visible; }
    bool XpmpOwned() const { return xpmpOwned; }
    std::set<int> OwnModeSIds() const;
    void UnmatchedClear() { unmatched.clear(); }
    void Shutdown();
};

} // namespace Meridian
