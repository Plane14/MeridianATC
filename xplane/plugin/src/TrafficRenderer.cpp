#include "TrafficRenderer.h"
#include "Common.h"
#include "XPLMGraphics.h"
#include "XPLMPlanes.h"
#include "XPLMScenery.h"
#include "XPLMPlugin.h"
#include "XPLMUtilities.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <fstream>

namespace Meridian {

namespace fs = std::filesystem;

namespace {

int Preferences(const char*, const char* key, int fallback) {
    const std::string k(key);
    if (k == XPMP_CFG_ITM_SUPPORT_REMOTE) return -1;
    if (k == XPMP_CFG_ITM_ACTIVATE_SOUND) return 1;
    if (k == XPMP_CFG_ITM_MUTE_ON_PAUSE) return 1;
    return fallback;
}

float DestroyRetiredCallback(float, float, int, void* refcon) {
    if (auto* renderer = static_cast<TrafficRenderer*>(refcon))
        renderer->FlushRetired();
    return 0.0f;
}

double ApproxDistMeters(double lat1, double lon1, double lat2, double lon2) {
    const double dLat = (lat2 - lat1) * 111320.0;
    const double dLon = (lon2 - lon1) * 111320.0 * std::cos(lat1 * Pi / 180.0);
    return std::hypot(dLat, dLon);
}

} // namespace

TrafficAircraft::TrafficAircraft(const AircraftState& s, double now, bool visible) :
    Aircraft(s.type, s.op, s.livery, 0, "", s.id), motion(s, now),
    modelKey(s.type + "\n" + s.op + "\n" + s.livery) {
    classification = GetModelInfo().doc8643Classification;
    animationAt = now;
    wasOnGround = s.ground;
    Apply(s, now, visible, false);
}

TrafficAircraft::~TrafficAircraft() {
    ContrailRemove();
    if (probe) XPLMDestroyProbe(probe);
}

void TrafficAircraft::Apply(const AircraftState& s, double now, bool visible, bool update) {
    applied = s;
    if (update) motion.Update(s, now);
    label = s.id;
    std::snprintf(acInfoTexts.tailNum, sizeof(acInfoTexts.tailNum), "%s", s.reg.c_str());
    std::snprintf(acInfoTexts.icaoAcType, sizeof(acInfoTexts.icaoAcType), "%s", s.type.c_str());
    std::snprintf(acInfoTexts.icaoAirline, sizeof(acInfoTexts.icaoAirline), "%s", s.op.c_str());
    std::snprintf(acInfoTexts.airline, sizeof(acInfoTexts.airline), "%s", s.op.c_str());
    std::snprintf(acInfoTexts.flightNum, sizeof(acInfoTexts.flightNum), "%s", s.id.c_str());
    try { acRadar.code = std::stol(s.squawk); }
    catch (const std::exception&) { acRadar.code = 2000; }
    acRadar.mode = xpmpTransponderMode_ModeC;

    SetGearRatio(static_cast<float>(s.gear));
    SetFlapRatio(static_cast<float>(s.flaps));
    const double thr = std::clamp(s.gs / (s.ground ? 40.0 : 250.0), 0.0, 1.0);
    SetThrustRatio(static_cast<float>(thr));

    const bool landingRoll = s.ground && s.gs > 45.0 && s.vs <= 100.0 &&
        (s.phase.empty() || s.phase == "landed");
    const bool rollout = s.hasRollout ? s.rollout : landingRoll;
    const float spoilerRatio = s.spoilers >= 0.0
        ? static_cast<float>(s.spoilers)
        : (rollout ? 1.0f : 0.0f);
    SetSpoilerRatio(spoilerRatio);
    SetSpeedbrakeRatio(spoilerRatio);
    const bool reversers = s.hasReversers ? s.reversers : rollout;
    const float revRatio = reversers ? 1.0f : 0.0f;
    SetThrustReversRatio(revRatio);
    SetReversDeployRatio(revRatio);

    SetLightsTaxi(s.taxi);
    SetLightsLanding(s.land);
    SetLightsBeacon(s.beacon);
    SetLightsStrobe(s.strobe);
    SetLightsNav(s.nav);

    const bool touchedDownNow = !wasOnGround && s.ground;
    wasOnGround = s.ground;
    if (touchedDownNow) SetOnGrnd(true, 1.5f);
    else SetOnGrnd(s.ground);
    bClampToGround = s.ground;

    // Jets cruising above FL280 emit contrails cleanly via XPMP2.
    const bool isJet = classification.size() >= 3 && classification[2] == 'J';
    const bool wantContrail = visible && !s.ground && isJet && s.alt >= 28000.0;
    if (wantContrail && !contrailsActive) {
        ContrailTrigger();
        contrailsActive = true;
    } else if (!wantContrail && contrailsActive) {
        ContrailRemove();
        contrailsActive = false;
    }

    SetVisible(visible);
}

void TrafficAircraft::AnimateRotation(const AircraftState& s, double now) {
    if (animationAt < 0.0) animationAt = now;
    const double dt = std::clamp(now - animationAt, 0.0, 0.25);
    animationAt = now;
    const auto rates = RotationFor(s, classification);
    propAngle = static_cast<float>(Wrap(propAngle + rates.propRpm * 6.0 * dt));
    engineAngle = static_cast<float>(Wrap(engineAngle + rates.engineRpm * 6.0 * dt));
    SetPropRotAngle(propAngle);
    SetPropRotRpm(static_cast<float>(rates.propRpm));
    SetEngineRotAngle(engineAngle);
    SetEngineRotRpm(static_cast<float>(rates.engineRpm));
}

void TrafficAircraft::UpdatePosition(float, int) {
    const double now = Now();
    auto s = motion.Sample(now);
    if (s.ground) {
        if (!probe) probe = XPLMCreateProbe(xplm_ProbeY);
        const bool needReprobe = !probeValid
            || (now - lastProbeAt >= 2.0)
            || ApproxDistMeters(s.lat, s.lon, lastProbeLat, lastProbeLon) > 50.0;
        if (needReprobe && probe) {
            double x, y, z;
            XPLMWorldToLocal(s.lat, s.lon, s.alt * .3048, &x, &y, &z);
            XPLMProbeInfo_t info{}; info.structSize = sizeof(info);
            if (XPLMProbeTerrainXYZ(probe, static_cast<float>(x), static_cast<float>(y),
                                     static_cast<float>(z), &info) == xplm_ProbeHitTerrain) {
                double plat, plon, paltM;
                XPLMLocalToWorld(info.locationX, info.locationY, info.locationZ,
                                 &plat, &plon, &paltM);
                lastProbeLat = s.lat;
                lastProbeLon = s.lon;
                lastProbeAltM = paltM;
                lastProbeAt = now;
                probeValid = true;
            }
        }
        if (probeValid) {
            agl_ft = s.alt - lastProbeAltM / .3048;
            s.alt = lastProbeAltM / .3048;
        }
    } else {
        probeValid = false;
    }
    SetLocation(s.lat, s.lon, s.alt);
    AnimateRotation(s, now);
    SetHeading(static_cast<float>(s.hdg));
    SetPitch(static_cast<float>(s.pitch));
    SetRoll(static_cast<float>(s.roll));
}

bool TrafficRenderer::Init(const Config& cfg) {
    visible = true;
    const char* result = XPMPMultiplayerInit("MeridianATC-XP",
        (root / "Resources").string().c_str(), Preferences, "A320");
    if (*result) {
        Log(result);
        XPMPMultiplayerCleanup();
        return false;
    }
    ovrAuto = XPLMFindDataRef("sim/operation/override/override_plane_ai_autopilot");
    ovrPath = XPLMFindDataRef("sim/operation/override/override_planepath");

    XPLMCreateFlightLoop_t retiredParams{};
    retiredParams.structSize = sizeof(retiredParams);
    retiredParams.phase = xplm_FlightLoop_Phase_BeforeFlightModel;
    retiredParams.callbackFunc = DestroyRetiredCallback;
    retiredParams.refcon = this;
    retireLoop = XPLMCreateFlightLoop(&retiredParams);
    if (!retireLoop) {
        XPMPMultiplayerCleanup();
        return false;
    }

    LoadCSL(cfg);
    ApplyLabels(cfg.labels);
    ApplyTCAS(cfg.tcas);
    LoadFollowMe();
    return true;
}

void TrafficRenderer::RetireAircraft(std::unique_ptr<TrafficAircraft>& ac) {
    if (retireLoop) {
        retiredAircraft.push_back(std::move(ac));
        XPLMScheduleFlightLoop(retireLoop, -1.0f, 0);
    } else {
        ac.reset();
    }
}

void TrafficRenderer::RetireAircraft(const std::string& id) {
    auto it = aircraft.find(id);
    if (it == aircraft.end()) return;
    RetireAircraft(it->second);
    aircraft.erase(it);
}

void TrafficRenderer::RetireAllAircraft() {
    for (auto& [id, ac] : aircraft) RetireAircraft(ac);
    aircraft.clear();
}

void TrafficRenderer::FlushRetired() {
    retiredAircraft.clear();
}

void TrafficRenderer::ToggleVisible() {
    visible = !visible;
    for (auto& [id, ac] : aircraft) {
        if (!visible) ac->ContrailRemove();
        ac->SetVisible(visible);
    }
}

std::set<int> TrafficRenderer::OwnModeSIds() const {
    std::set<int> ids;
    for (const auto& [id, ac] : aircraft) {
        if (ac) ids.insert(ac->ModeSId());
    }
    // Exclude our own native AI planes (slots 1..N) from TCAS observation.
    if (!nativeSlots.empty()) {
        XPLMDataRef modeSRef = tcasModeSRef
            ? tcasModeSRef
            : XPLMFindDataRef("sim/cockpit2/tcas/targets/modeS_id");
        if (modeSRef) {
            int modeS[20]{};
            const int n = XPLMGetDatavi(modeSRef, modeS, 0, 20);
            for (const auto& [slot, pair] : nativeSlots) {
                if (slot >= 1 && slot < n && modeS[slot] > 0)
                    ids.insert(modeS[slot]);
            }
        }
    }
    return ids;
}

void TrafficRenderer::LoadCSL(const Config& cfg) {
    char system[1024]{}; XPLMGetSystemPath(system);
    const fs::path xp(system);
    std::vector<fs::path> paths = {
        root / "Resources" / "CSL",
        xp / "Resources" / "CSL",
        xp / "Custom Data" / "CSL",
        xp / "Resources" / "plugins" / "Bluebell",
        xp / "Resources" / "plugins" / "LiveTraffic" / "Resources" / "CSL",
        xp / "Resources" / "plugins" / "xPilot" / "Resources" / "CSL"
    };
    paths.insert(paths.end(), cfg.csl.begin(), cfg.csl.end());
    std::set<fs::path> loaded;
    for (const auto& path : paths) {
        std::error_code error;
        if (!fs::is_directory(path, error)) continue;
        auto canonical = fs::weakly_canonical(path, error);
        if (error || !loaded.insert(canonical).second) continue;
        const char* result = XPMPLoadCSLPackage(path.string().c_str());
        if (*result) Log("CSL " + path.string() + ": " + result);
    }
    Log("CSL models: " + std::to_string(XPMPGetNumberOfInstalledModels()));
}

void TrafficRenderer::ApplyLabels(bool enabled) { XPMPEnableAircraftLabels(enabled); }

void TrafficRenderer::ApplyTCAS(bool enabled) {
    if (enabled) {
        const char* result = XPMPMultiplayerEnable();
        xpmpOwned = *result == '\0';
        if (*result) Log(std::string("TCAS control unavailable: ") + result);
    } else {
        XPMPMultiplayerDisable();
        xpmpOwned = false;
    }
}

void TrafficRenderer::LoadFollowMe() {
    const auto path = (root / "Resources" / "FollowMe.obj").string();
    followmeObject = XPLMLoadObject(path.c_str());
    if (!followmeObject)
        Log("FollowMe.obj not loadable -- the follow-me car is off");
}

void TrafficRenderer::FollowMeCar(const Session& session, double now) {
    if (!session.FollowmeActive(now)) {
        if (followmeInstance) {
            XPLMDestroyInstance(followmeInstance);
            followmeInstance = nullptr;
        }
        return;
    }
    if (!followmeObject) return;
    if (!followmeInstance) {
        static const char* noRefs[] = {nullptr};
        followmeInstance = XPLMCreateInstance(followmeObject, noRefs);
        if (!followmeInstance) return;
    }
    if (!followmeProbe) followmeProbe = XPLMCreateProbe(xplm_ProbeY);
    const auto& f = session.followme;
    double x, y, z;
    XPLMWorldToLocal(f.lat, f.lon, 0, &x, &y, &z);
    if (followmeProbe) {
        const bool reprobe = !followmeProbeValid
            || (now - followmeProbeAt >= 0.5)
            || ApproxDistMeters(f.lat, f.lon, followmeProbeLat, followmeProbeLon) > 5.0;
        if (reprobe) {
            XPLMProbeInfo_t info{}; info.structSize = sizeof(info);
            if (XPLMProbeTerrainXYZ(followmeProbe, static_cast<float>(x),
                    static_cast<float>(y + 5000.0), static_cast<float>(z), &info)
                    == xplm_ProbeHitTerrain) {
                followmeTerrainY = info.locationY;
                followmeProbeLat = f.lat;
                followmeProbeLon = f.lon;
                followmeProbeAt = now;
                followmeProbeValid = true;
            }
        }
        if (followmeProbeValid) y = followmeTerrainY;
    }
    XPLMDrawInfo_t draw{}; draw.structSize = sizeof(draw);
    draw.x = static_cast<float>(x); draw.y = static_cast<float>(y);
    draw.z = static_cast<float>(z); draw.heading = static_cast<float>(f.hdg);
    XPLMInstanceSetPosition(followmeInstance, &draw, nullptr);
}

void TrafficRenderer::Sync(const Session& session, double now) {
    unmatched.clear();
    for (auto it = aircraft.begin(); it != aircraft.end();) {
        if (!session.snapshot.count(it->first)) {
            RetireAircraft(it->second);
            it = aircraft.erase(it);
        } else ++it;
    }
    for (const auto& [id, s] : session.snapshot) {
        try {
            auto it = aircraft.find(id);
            auto key = s.type + "\n" + s.op + "\n" + s.livery;
            if (it != aircraft.end() && it->second->modelKey != key) {
                RetireAircraft(it->second);
                aircraft.erase(it);
                it = aircraft.end();
            }
            if (it == aircraft.end())
                aircraft.emplace(id, std::make_unique<TrafficAircraft>(s, now, visible));
            else
                it->second->Apply(s, now, visible);
        } catch (const std::exception&) {
            RetireAircraft(id);
            unmatched.insert(id);
        }
    }
}

void TrafficRenderer::ScanAcf() {
    if (acfScanned) return;
    acfScanned = true;
    char system[1024]{}; XPLMGetSystemPath(system);
    std::error_code ec;
    const fs::path base = fs::path(system) / "Aircraft";
    for (auto it = fs::recursive_directory_iterator(
             base, fs::directory_options::skip_permission_denied, ec);
         it != fs::recursive_directory_iterator(); ) {
        if (ec) { ec.clear(); it.increment(ec); continue; }
        if (it->is_regular_file(ec) && it->path().extension() == ".acf") {
            const fs::path p = it->path();
            const std::string rel = p.lexically_relative(base).generic_string();
            if (rel.rfind("Experimental/", 0) != 0 && rel.find("/plugins/") == std::string::npos) {
                acfList.push_back(p);
                std::ifstream in(p);
                std::string line;
                while (std::getline(in, line)) {
                    while (!line.empty() && (line.back() == '\r' || line.back() == ' ')) line.pop_back();
                    if (line.rfind("P acf/_ICAO ", 0) == 0 && line.size() > 12) {
                        acfByIcao[line.substr(12)].push_back(p);
                        break;
                    }
                }
            }
        }
        ec.clear();
        it.increment(ec);
    }
    Log("installed airframes: " + std::to_string(acfList.size()) +
        " across " + std::to_string(acfByIcao.size()) + " types");
}

fs::path TrafficRenderer::FindAcf(const std::string& needle) {
    for (const auto& p : acfList)
        if (p.filename().string().find(needle) != std::string::npos) return p;
    return {};
}

int TrafficRenderer::AcfScore(const fs::path& p) const {
    const std::string s = p.generic_string(), f = p.filename().string();
    int score = s.find("/Dazzy_AI/") != std::string::npos ? 0
        : f.find("_AI.") != std::string::npos ? 0
        : s.find("/Laminar Research/") != std::string::npos ? 1 : 2;
    for (const char* bad : {"seaplane", "mariner", "Float", "floats",
                            "float", "Amphib", "JATO", "Formation",
                            "Bomber", "Ground_Attack", "Interceptor",
                            "NASA", "USAF"})
        if (f.find(bad) != std::string::npos || s.find(bad) != std::string::npos) score += 4;
    return score;
}

fs::path TrafficRenderer::BestIcao(const std::string& code, bool freighter) const {
    auto it = acfByIcao.find(code);
    if (it == acfByIcao.end() || it->second.empty()) return {};
    auto best = std::min_element(it->second.begin(), it->second.end(),
        [this](const fs::path& a, const fs::path& b) { return AcfScore(a) < AcfScore(b); });
    if (freighter)
        for (const auto& c : it->second) {
            const std::string f = c.filename().string();
            if (f.find("AIF") != std::string::npos || f.find("Cargo") != std::string::npos)
                return c;
        }
    return *best;
}

std::string TrafficRenderer::ModelFor(const std::string& type, const std::string& op) {
    const bool freighter = op == "FDX" || op == "UPS" || op == "GEC"
        || op == "BOX" || op == "CLX" || op == "ABW" || op == "DHL";
    static const std::map<std::string, std::vector<const char*>> family = {
        {"A318", {"A320", "A319"}}, {"A319", {"A320", "A318"}},
        {"A20N", {"A320", "A20N"}}, {"A21N", {"A321", "A320", "A20N"}},
        {"A321", {"A320", "A319", "A20N"}}, {"A319", {"A320", "A318"}},
        {"A332", {"A333", "A339"}}, {"A338", {"A339", "A333"}},
        {"A342", {"A343"}}, {"A359", {"A333", "A339", "A343"}},
        {"A35K", {"A359", "A333"}}, {"A306", {"B763", "A333"}},
        {"B732", {"B733", "B738"}}, {"B733", {"B738"}},
        {"B734", {"B738", "B733"}}, {"B735", {"B733", "B738"}},
        {"B736", {"B738", "B733"}}, {"B737", {"B738", "B733"}},
        {"B38M", {"B738"}}, {"B37M", {"B738"}}, {"B39M", {"B738"}},
        {"B739", {"B738"}}, {"B73G", {"B738"}},
        {"B742", {"B744"}}, {"B743", {"B744"}}, {"B741", {"B744"}},
        {"B748", {"B744"}}, {"B74S", {"B744"}}, {"B74D", {"B744"}},
        {"B753", {"B752"}}, {"B762", {"B763"}}, {"B764", {"B763"}},
        {"B772", {"B77W", "B77L"}}, {"B773", {"B77W", "B772"}},
        {"B77W", {"B772", "B77L"}}, {"B778", {"B772", "B77W"}},
        {"B779", {"B772", "B77W"}}, {"B788", {"B772", "B763"}},
        {"B789", {"B772", "B77W"}}, {"B78X", {"B772", "B77W"}},
        {"B712", {"B717"}}, {"B717", {"B712", "MD82"}},
        {"B721", {"B722"}}, {"B722", {"B721"}}, {"B720", {"B721"}},
        {"MD81", {"MD82"}}, {"MD83", {"MD82"}}, {"MD87", {"MD82"}},
        {"MD88", {"MD82"}}, {"MD90", {"MD82"}}, {"MD11", {"B763"}},
        {"DC10", {"B763"}}, {"E135", {"E170"}}, {"E145", {"E170"}},
        {"E170", {"E190"}}, {"E75L", {"E170", "E190"}},
        {"E195", {"E190"}}, {"E290", {"E190", "E170"}},
        {"E295", {"E190", "E170"}}, {"CRJ1", {"CRJ9", "E170"}},
        {"CRJ2", {"CRJ9", "E170"}}, {"CRJ7", {"CRJ9", "E170"}},
        {"CRJ9", {"CRJ7", "E170", "MD82"}}, {"CRJX", {"CRJ9", "E170"}},
        {"AT43", {"AT45", "AT76", "DH8D"}}, {"AT45", {"AT76", "DH8D"}},
        {"AT46", {"AT45", "AT76"}}, {"AT72", {"AT76", "AT45"}},
        {"AT73", {"AT76", "AT45"}}, {"AT75", {"AT76", "AT45"}},
        {"AT76", {"AT45", "DH8D"}}, {"DH8A", {"DH8D", "AT45"}},
        {"DH8B", {"DH8D", "AT45"}}, {"DH8C", {"DH8D", "AT45"}},
        {"SF34", {"AT45", "DH8D"}}, {"SW4", {"AT45", "B190"}},
        {"JS31", {"JS32", "B190"}}, {"JS32", {"JS31", "B190"}},
        {"JS41", {"JS32", "JS31"}}, {"E110", {"B190", "B18T"}},
        {"B190", {"BE9L", "JS32"}}, {"D328", {"AT45", "JS32"}},
        {"DH2T", {"DHC6", "DHC7"}}, {"DHC2", {"PA18", "C208"}},
        {"DHC3", {"C208", "DHC6"}}, {"C208", {"DHC6", "KODI"}},
        {"PC12", {"C208", "KODI"}}, {"TBM7", {"C208", "KODI"}},
        {"TBM8", {"C208", "KODI"}}, {"TBM9", {"C208", "KODI"}},
        {"KODI", {"C208", "PC12"}}, {"C25A", {"C750", "C56X"}},
        {"C25B", {"C56X", "C750"}}, {"C25C", {"C56X", "C750"}},
        {"C510", {"SF50", "C750"}}, {"C525", {"SF50", "C750"}},
        {"C550", {"C56X", "C750"}}, {"C560", {"C56X", "C750"}},
        {"C56X", {"C750", "C560"}}, {"C650", {"C750"}},
        {"C680", {"C750", "C56X"}}, {"C700", {"C750"}},
        {"C750", {"C56X"}}, {"LJ35", {"C750", "SF50"}},
        {"LJ45", {"C750", "SF50"}}, {"LJ60", {"C750"}},
        {"GLF4", {"C750", "F2TH"}}, {"GLF5", {"GLF4", "C750"}},
        {"GLF6", {"GLF4", "C750"}}, {"F2TH", {"C750", "GLF4"}},
        {"F900", {"F2TH", "C750"}}, {"FA7X", {"F2TH", "C750"}},
        {"C152", {"C172"}}, {"C162", {"C172", "C152"}},
        {"C170", {"C172"}}, {"C172", {"C152", "C170", "P28A"}},
        {"C177", {"C172", "C182"}}, {"C182", {"C172", "C170"}},
        {"C206", {"C172", "C208"}}, {"C210", {"C172", "BE36"}},
        {"PA18", {"PA18", "C172"}}, {"J3", {"PA18"}},
        {"P28A", {"C172", "PA28"}}, {"PA28", {"P28A", "C172"}},
        {"P28R", {"P28A", "BE36"}}, {"PA32", {"P28A", "BE36"}},
        {"PA38", {"C152", "PA18"}}, {"PA44", {"BE58", "PA31"}},
        {"PA46", {"BE36", "P28A"}}, {"DA40", {"SR22", "C172"}},
        {"DA42", {"BE58", "BE60"}}, {"DA62", {"BE58", "BE60"}},
        {"PA34", {"BE58", "BE60", "PA31"}}, {"PA31", {"BE58", "BE60"}},
        {"BE36", {"BE58", "P28A"}}, {"BE35", {"BE36"}},
        {"BE33", {"BE36"}}, {"BE55", {"BE58", "BE60"}},
        {"BE58", {"BE60", "BE95", "BE36"}}, {"BE60", {"BE58"}},
        {"BE9L", {"BE9K", "B190"}}, {"BE9K", {"BE9L", "B190"}},
        {"BE20", {"BE9L", "B190"}}, {"B350", {"BE9L", "B190"}},
        {"SR22", {"SR20", "DA40", "C172"}}, {"SR20", {"SR22"}},
        {"TB20", {"DR40", "P28A", "BE36"}}, {"TB21", {"TB20", "DR40"}},
        {"DR40", {"TB20", "P28A", "C172"}}, {"RV7", {"RV10", "PA18"}},
        {"RV10", {"RV7", "BE36"}},
        {"EVOT", {"TBM9", "PC12", "C208", "BE9L"}},
        {"DC3", {"DC3T", "BT67", "C46"}}, {"DC3T", {"DC3"}},
        {"BT67", {"DC3T", "DC3"}}, {"C46", {"DC3"}},
        {"DHC6", {"SC7", "DHC7"}}, {"SC7", {"DHC6", "TRIS"}},
        {"TRIS", {"DHC6", "SC7"}}, {"BN2P", {"DHC6", "SC7"}},
        {"P180", {"BE58", "JS32"}}, {"JS32", {"JS31", "B190"}},
        {"EUFI", {"F4", "F104"}}, {"F15", {"F4", "F18"}},
        {"F16", {"F18", "F4"}}, {"F18", {"F4"}}, {"F22", {"F18"}},
        {"A10", {"F4"}}, {"HAR", {"AV8B", "F4"}}, {"AV8B", {"HAR"}},
        {"AS21", {"ASK", "GLID"}}, {"GLID", {"AS21"}},
        {"B06", {"B407", "R44"}}, {"B407", {"B06"}},
        {"B429", {"B407", "B06"}}, {"B412", {"B407", "UH1"}},
        {"UH1", {"B06", "B412"}}, {"H500", {"R22", "B06"}},
        {"R44", {"R22"}}, {"R66", {"R44", "R22"}},
        {"AS50", {"B06", "EC30"}}, {"AS55", {"AS50", "EC35"}},
        {"EC30", {"EC35", "B06"}}, {"EC35", {"EC30", "AS50"}},
        {"EC45", {"EC35"}}, {"H125", {"AS50", "B06"}},
        {"H145", {"EC45", "B412"}}, {"H160", {"S76", "EC45"}},
        {"AS32", {"S76", "B412"}}, {"A109", {"S76", "B429"}},
        {"A139", {"S76", "A109"}}, {"MD52", {"MD60", "B407"}},
        {"MD60", {"MD52", "B06"}}, {"H47", {"S76", "CH53"}},
        {"H53", {"CH53", "S76"}}, {"H64", {"S76"}},
        {"V22", {"S76", "B06"}}, {"ALIA", {"EVOT", "S76"}},
    };
    static const std::set<std::string> heliTypes = {
        "R22", "R44", "R66", "S76", "B407", "B429", "B06", "B412",
        "AS50", "AS55", "AS32", "EC30", "EC35", "EC45", "A109",
        "A139", "MD52", "MD60", "UH1", "H500", "H160", "H145",
        "H47", "H53", "H64", "H125", "V22", "ALIA",
    };
    const bool heli = heliTypes.count(type) != 0;
    auto pick = [&](const char* code) -> fs::path {
        return code ? BestIcao(code, freighter) : fs::path{}; };
    if (auto p = pick(type.c_str()); !p.empty()) return p.string();
    if (auto fit = family.find(type); fit != family.end()) {
        fs::path best;
        for (const char* code : fit->second)
            if (auto p = pick(code); !p.empty() &&
                (best.empty() || AcfScore(p) < AcfScore(best)))
                best = p;
        if (!best.empty()) return best.string();
    }
    if (heli)
        for (const char* code : {"S76", "B06", "B407", "R22", "ALIA"})
            if (auto p = pick(code); !p.empty()) return p.string();
    static const std::pair<const char*, const char*> table[] = {
        {"A33", "A330"}, {"MD8", "MD-82"}, {"SR2", "SR22"}, {"SF5", "SF50"},
        {"CIT", "Citation"}, {"C75", "Citation"}, {"B58", "Baron 58"},
        {"BE5", "Baron"}, {"BE9", "King Air"}, {"C90", "King Air"},
        {"PA1", "Super Cub"}, {"RV1", "RV-10"}, {"EVO", "Evolution"},
        {"F14", "Tomcat"}, {"ASK", "ASK"}, {"GLI", "ASK"},
        {"C17", "172"}, {"C15", "172"}, {"C18", "172"},
        {"PA2", "172"}, {"P28", "172"},
    };
    if (!heli)
        for (const auto& [key, needle] : table)
            if (type.find(key) == 0)
                if (auto p = FindAcf(needle); !p.empty()) return p.string();
    if (heli)
        for (const char* needle : {"S-76", "R22", "ALIA"})
            if (auto p = FindAcf(needle); !p.empty()) return p.string();
    static const std::set<std::string> propTwin = {
        "AT72", "AT75", "AT76", "DH8A", "DH8B", "DH8C", "DH8D", "DHC6",
        "SW4", "SF34", "JS31", "JS32", "JS41", "E110", "B190"
    };
    const char* needle = type.size() && (type[0] == 'A' || type[0] == 'B'
            || type[0] == 'E' || type[0] == 'D' || type[0] == 'M')
        && !propTwin.count(type) ? "737-800"
        : propTwin.count(type) || type.find("TBM") == 0 ? "King Air" : "172";
    for (const char* try_ : {needle, "172", "737-800"})
        if (auto p = FindAcf(try_); !p.empty()) return p.string();
    return acfList.empty() ? std::string{} : acfList.front().string();
}

void TrafficRenderer::EnableNative(const Config& cfg) {
    if (nativeAcquired || nativeBlocked) return;
    if (xpmpOwned) { XPMPMultiplayerDisable(); xpmpOwned = false; }
    nativeAcquired = XPLMAcquirePlanes(nullptr, nullptr, nullptr) != 0;
    nativeBlocked = !nativeAcquired;
    if (nativeBlocked) {
        Log("AI planes unavailable -- another plugin owns them");
        if (cfg.tcas && !xpmpOwned) ApplyTCAS(true);
    }
}

void TrafficRenderer::SeedPosition(int slot, const NativeAssign& assign) {
    if (!assign.pos) return;
    double x = 0, y = 0, z = 0;
    XPLMWorldToLocal(assign.lat, assign.lon, assign.ele * 0.3048, &x, &y, &z);
    const double axes[] = {x, y, z};
    const char* names[] = {"x", "y", "z"};
    char path[64];
    for (int i = 0; i < 3; ++i) {
        std::snprintf(path, sizeof(path), "sim/multiplayer/position/plane%d_%s", slot, names[i]);
        if (XPLMDataRef ref = XPLMFindDataRef(path)) XPLMSetDatad(ref, axes[i]);
    }
    const double gs = assign.ground ? 0.0 : assign.gs * 0.514444;
    const double course = assign.hasTrack ? assign.track : assign.hdg;
    const double rad = course * Pi / 180.0;
    const float velocities[] = {
        static_cast<float>(std::sin(rad) * gs),
        static_cast<float>(assign.ground ? 0.0 : assign.vs / 60.0 * 0.3048),
        static_cast<float>(-std::cos(rad) * gs),
    };
    const char* vnames[] = {"v_x", "v_y", "v_z"};
    for (int i = 0; i < 3; ++i) {
        std::snprintf(path, sizeof(path), "sim/multiplayer/position/plane%d_%s", slot, vnames[i]);
        if (XPLMDataRef ref = XPLMFindDataRef(path)) XPLMSetDataf(ref, velocities[i]);
    }
    const float attitude[] = {static_cast<float>(assign.hdg), 0.0f, 0.0f};
    const char* anames[] = {"psi", "the", "phi"};
    for (int i = 0; i < 3; ++i) {
        std::snprintf(path, sizeof(path), "sim/multiplayer/position/plane%d_%s", slot, anames[i]);
        if (XPLMDataRef ref = XPLMFindDataRef(path)) XPLMSetDataf(ref, attitude[i]);
    }
}

void TrafficRenderer::IntegrateNative(double dt, double now) {
    if (nativeSlots.empty() || dt <= 0.0) return;
    if (!nativeRefsResolved) {
        nativeRefsResolved = true;
        char path[96];
        for (int slot = 1; slot < 20; ++slot) {
            std::snprintf(path, sizeof(path), "sim/multiplayer/position/plane%d_x", slot);
            refX[slot] = XPLMFindDataRef(path);
            std::snprintf(path, sizeof(path), "sim/multiplayer/position/plane%d_y", slot);
            refY[slot] = XPLMFindDataRef(path);
            std::snprintf(path, sizeof(path), "sim/multiplayer/position/plane%d_z", slot);
            refZ[slot] = XPLMFindDataRef(path);
            std::snprintf(path, sizeof(path), "sim/multiplayer/position/plane%d_psi", slot);
            refPsi[slot] = XPLMFindDataRef(path);
            std::snprintf(path, sizeof(path), "sim/multiplayer/position/plane%d_the", slot);
            refThe[slot] = XPLMFindDataRef(path);
            std::snprintf(path, sizeof(path), "sim/multiplayer/position/plane%d_phi", slot);
            refPhi[slot] = XPLMFindDataRef(path);
            std::snprintf(path, sizeof(path), "sim/multiplayer/position/plane%d_lat", slot);
            posRefLat[slot] = XPLMFindDataRef(path);
            std::snprintf(path, sizeof(path), "sim/multiplayer/position/plane%d_lon", slot);
            posRefLon[slot] = XPLMFindDataRef(path);
            std::snprintf(path, sizeof(path), "sim/multiplayer/position/plane%d_el", slot);
            posRefEl[slot] = XPLMFindDataRef(path);
            std::snprintf(path, sizeof(path), "sim/multiplayer/position/plane%d_psi", slot);
            posRefPsi[slot] = XPLMFindDataRef(path);
            std::snprintf(path, sizeof(path), "sim/multiplayer/position/plane%d_phi", slot);
            posRefPhi[slot] = XPLMFindDataRef(path);
            std::snprintf(path, sizeof(path), "sim/multiplayer/position/plane%d_the", slot);
            posRefThe[slot] = XPLMFindDataRef(path);
            std::snprintf(path, sizeof(path), "sim/multiplayer/position/plane%d_v_x", slot);
            posRefVx[slot] = XPLMFindDataRef(path);
            std::snprintf(path, sizeof(path), "sim/multiplayer/position/plane%d_v_y", slot);
            posRefVy[slot] = XPLMFindDataRef(path);
            std::snprintf(path, sizeof(path), "sim/multiplayer/position/plane%d_v_z", slot);
            posRefVz[slot] = XPLMFindDataRef(path);
        }
        tcasModeSRef = XPLMFindDataRef("sim/cockpit2/tcas/targets/modeS_id");
    }
    if (!terrainProbe) terrainProbe = XPLMCreateProbe(xplm_ProbeY);
    dt = std::min(dt, 0.5);
    for (const auto& [slot, pair] : nativeSlots) {
        // The roster parser accepts slots up to 63; the position tables
        // are sized for the nineteen planes X-Plane actually models.
        // Anything wider must be dropped here, not indexed with.
        if (slot < 1 || slot > 19) continue;
        const auto rit = nativeRoster.find(slot);
        if (rit == nativeRoster.end() || !rit->second.pos) continue;
        const NativeAssign& target = rit->second;
        NativeDrift& st = nativeDrift[slot];
        if (!st.valid) {
            st.lat = target.lat; st.lon = target.lon; st.ele = target.ele;
            st.fixLat = target.lat; st.fixLon = target.lon; st.fixEle = target.ele;
            st.fixAt = now;
            st.valid = true;
        } else if (target.lat != st.fixLat || target.lon != st.fixLon
                   || target.ele != st.fixEle) {
            // A new fix: the difference between where the feed says the
            // aircraft is and where the integration carried it is the
            // error to wash out -- over a second or two, not in one frame,
            // so a jumpy feed does not teleport the model. Longitude
            // deltas wrap: across the antimeridian the short way is the
            // only way.
            st.corrLat = target.lat - st.lat;
            st.corrLon = NativeDrift::WrapLon(target.lon - st.lon);
            st.corrEle = target.ele - st.ele;
            st.fixLat = target.lat; st.fixLon = target.lon; st.fixEle = target.ele;
            st.fixAt = now;
        }
        // Dead-reckon along the roster motion. Corrections toward the
        // feed's fix are applied only when the fix itself moves: pulling
        // toward a STATIC target exactly cancels the integration at the
        // balance point, which is how the first version of this loop
        // parked every aircraft at one-hundred-fiftieth speed. And the
        // reckoning itself stops when the fix has not moved for seconds:
        // a feed that has lost the aeroplane leaves it where it was last
        // heard rather than extrapolating it across the sky. The motion
        // follows the track over the ground where the backend knows it
        // (wind carries the aeroplane along its track, not its heading).
        if (now - st.fixAt < 8.0) {
            const double distM = target.gs * 0.514444 * dt;
            const double moveDeg = target.hasTrack ? target.track : target.hdg;
            const double rad = moveDeg * Pi / 180.0;
            const double latRad = st.lat * Pi / 180.0;
            st.lat += std::cos(rad) * distM / 111320.0;
            if (std::cos(latRad) > 1e-6)
                st.lon += std::sin(rad) * distM / (111320.0 * std::cos(latRad));
            st.lon = NativeDrift::WrapLon(st.lon);
            st.ele += target.vs / 60.0 * dt;
        }
        st.ApplyCorrection(dt);
        double x = 0, y = 0, z = 0;
        XPLMWorldToLocal(st.lat, st.lon, st.ele * 0.3048, &x, &y, &z);
        if (target.ground && terrainProbe) {
            // On the ground the roster's elevation is the airport's, not
            // the pavement under this wheel: probe the terrain and hold
            // the plane at the height above it its seeding implied, so a
            // sloped apron neither buries nor floats it.
            if (now - st.probedAt > 2.0) {
                st.probedAt = now;
                XPLMProbeInfo_t info{};
                info.structSize = sizeof(info);
                if (XPLMProbeTerrainXYZ(terrainProbe, static_cast<float>(x),
                        static_cast<float>(y + 500.0), static_cast<float>(z),
                        &info) == xplm_ProbeHitTerrain) {
                    const double gear = std::clamp(
                        y - static_cast<double>(info.locationY), 0.5, 12.0);
                    if (!st.gearKnown) {
                        st.gearHeight = gear;
                        st.gearKnown = true;
                    }
                    st.terrainY = info.locationY;
                    st.terrainKnown = true;
                }
            }
            if (st.terrainKnown) y = st.terrainY + st.gearHeight;
        } else {
            st.gearKnown = false;
            st.terrainKnown = false;
        }
        if (refX[slot]) XPLMSetDatad(refX[slot], x);
        if (refY[slot]) XPLMSetDatad(refY[slot], y);
        if (refZ[slot]) XPLMSetDatad(refZ[slot], z);
        const float hdg = static_cast<float>(target.hdg);
        if (refPsi[slot]) XPLMSetDataf(refPsi[slot], hdg);
    }
}

void TrafficRenderer::MaintainNative() {
    int one = 1;
    for (const auto& [slot, pair] : nativeSlots)
        if (ovrAuto) XPLMSetDatavi(ovrAuto, &one, slot, 1);
}

Json TrafficRenderer::NativePositions() {
    if (!nativeRefsResolved) {
        char path[96];
        for (int slot = 1; slot < 20; ++slot) {
            std::snprintf(path, sizeof(path), "sim/multiplayer/position/plane%d_lat", slot);
            posRefLat[slot] = XPLMFindDataRef(path);
            std::snprintf(path, sizeof(path), "sim/multiplayer/position/plane%d_lon", slot);
            posRefLon[slot] = XPLMFindDataRef(path);
            std::snprintf(path, sizeof(path), "sim/multiplayer/position/plane%d_el", slot);
            posRefEl[slot] = XPLMFindDataRef(path);
            std::snprintf(path, sizeof(path), "sim/multiplayer/position/plane%d_psi", slot);
            posRefPsi[slot] = XPLMFindDataRef(path);
            std::snprintf(path, sizeof(path), "sim/multiplayer/position/plane%d_phi", slot);
            posRefPhi[slot] = XPLMFindDataRef(path);
            std::snprintf(path, sizeof(path), "sim/multiplayer/position/plane%d_the", slot);
            posRefThe[slot] = XPLMFindDataRef(path);
            std::snprintf(path, sizeof(path), "sim/multiplayer/position/plane%d_v_x", slot);
            posRefVx[slot] = XPLMFindDataRef(path);
            std::snprintf(path, sizeof(path), "sim/multiplayer/position/plane%d_v_y", slot);
            posRefVy[slot] = XPLMFindDataRef(path);
            std::snprintf(path, sizeof(path), "sim/multiplayer/position/plane%d_v_z", slot);
            posRefVz[slot] = XPLMFindDataRef(path);
            std::snprintf(path, sizeof(path), "sim/multiplayer/position/plane%d_x", slot);
            refX[slot] = XPLMFindDataRef(path);
            std::snprintf(path, sizeof(path), "sim/multiplayer/position/plane%d_y", slot);
            refY[slot] = XPLMFindDataRef(path);
            std::snprintf(path, sizeof(path), "sim/multiplayer/position/plane%d_z", slot);
            refZ[slot] = XPLMFindDataRef(path);
            refPsi[slot] = posRefPsi[slot];
            refThe[slot] = posRefThe[slot];
            refPhi[slot] = posRefPhi[slot];
        }
        tcasModeSRef = XPLMFindDataRef("sim/cockpit2/tcas/targets/modeS_id");
        nativeRefsResolved = true;
    }
    Json outAc = Json::object();
    for (const auto& [slot, pair] : nativeSlots) {
        if (slot < 1 || slot >= 20) continue;
        if (!posRefLat[slot] || !posRefLon[slot] || !posRefEl[slot] ||
            !posRefPsi[slot] || !posRefPhi[slot] || !posRefThe[slot] ||
            !posRefVx[slot] || !posRefVy[slot] || !posRefVz[slot]) continue;
        outAc[pair.first] = {
            XPLMGetDatad(posRefLat[slot]), XPLMGetDatad(posRefLon[slot]), XPLMGetDatad(posRefEl[slot]),
            XPLMGetDataf(posRefPsi[slot]), XPLMGetDataf(posRefPhi[slot]), XPLMGetDataf(posRefThe[slot]),
            XPLMGetDataf(posRefVx[slot]), XPLMGetDataf(posRefVy[slot]), XPLMGetDataf(posRefVz[slot]),
        };
    }
    return {{"v", 1}, {"t", "nativepos"}, {"ac", outAc}};
}

void TrafficRenderer::ClearNative(const Config& cfg, bool reenableTcas) {
    if (nativeSlots.empty() && !nativeAcquired && !nativeBlocked) return;
    int zero = 0;
    for (const auto& [slot, pair] : nativeSlots) {
        if (ovrAuto) XPLMSetDatavi(ovrAuto, &zero, slot, 1);
        if (ovrPath) XPLMSetDatavi(ovrPath, &zero, slot, 1);
    }
    nativeSlots.clear();
    nativeDrift.clear();
    nativeRoster.clear();
    if (nativeAcquired) {
        XPLMSetActiveAircraftCount(1);
        XPLMReleasePlanes();
        nativeAcquired = false;
    }
    nativeBlocked = false;
    if (reenableTcas && cfg.tcas && !xpmpOwned) ApplyTCAS(true);
}

void TrafficRenderer::ReleaseNativeForReload() {
    // A user-aircraft reload invalidates the simulator-side AI objects.  If
    // ownership is retained, X-Plane carries those stale full-aircraft objects
    // into the reload and can crash while rebuilding the visual system.  The
    // unload notification is the last chance to hand them back; the next
    // roster packet after the load re-acquires the planes from scratch.
    int zero = 0;
    for (const auto& [slot, pair] : nativeSlots) {
        if (ovrAuto) XPLMSetDatavi(ovrAuto, &zero, slot, 1);
        if (ovrPath) XPLMSetDatavi(ovrPath, &zero, slot, 1);
    }
    nativeSlots.clear();
    nativeDrift.clear();
    nativeRoster.clear();
    nativeRefsResolved = false;
    if (nativeAcquired) {
        XPLMSetActiveAircraftCount(1);
        XPLMReleasePlanes();
        nativeAcquired = false;
        Log("native AI planes released for user-aircraft reload");
    }
    nativeBlocked = false;
}

void TrafficRenderer::ApplyRoster(const std::vector<NativeAssign>& roster,
                                  bool exclusive, const Config& cfg) {
    if (roster.empty()) { ClearNative(cfg); return; }
    ScanAcf();
    EnableNative(cfg);
    if (!nativeAcquired) return;
    int high = 0, one = 1, zero = 0;
    for (const auto& assign : roster)
        high = std::max(high, assign.slot);
    // The count goes up BEFORE the first model is assigned, not after:
    // the sim answers XPLMSetAircraftModel for a plane it does not yet
    // carry by doing nothing at all, and the first roster of every
    // session was that case exactly.
    XPLMSetActiveAircraftCount(1 + (exclusive ? high : std::max(high, 19)));
    std::map<int, std::pair<std::string, std::string>> next;
    for (const auto& assign : roster) {
        const std::string acf = ModelFor(assign.type, assign.op);
        auto it = nativeSlots.find(assign.slot);
        if (it == nativeSlots.end() || it->second.first != assign.id
                || it->second.second != acf) {
            if (acf.empty()) continue;
            if (assign.pos) nativeRoster[assign.slot] = assign;
            // Clear stale dead-reckoning drift and gear height on slot reuse.
            nativeDrift.erase(assign.slot);
            XPLMSetAircraftModel(assign.slot, acf.c_str());
            SeedPosition(assign.slot, assign);
            next[assign.slot] = {assign.id, acf};
            if (ovrAuto) XPLMSetDatavi(ovrAuto, &one, assign.slot, 1);
            if (ovrPath) XPLMSetDatavi(ovrPath, &zero, assign.slot, 1);
        } else {
            if (assign.pos) nativeRoster[assign.slot] = assign;
            next[assign.slot] = it->second;
        }
    }
    for (const auto& [slot, pair] : nativeSlots)
        if (!next.count(slot)) {
            if (ovrAuto) XPLMSetDatavi(ovrAuto, &zero, slot, 1);
            nativeDrift.erase(slot);
            nativeRoster.erase(slot);
        }
    nativeSlots = std::move(next);
}

Json TrafficRenderer::StatusJson(const Session& session, const char* version,
                                   const Json& fms, double now) {
    int xp, sdk; XPLMHostApplicationID host; XPLMGetVersions(&xp, &sdk, &host);
    char system[1024]{}; XPLMGetSystemPath(system);
    Json drawn = Json::array(); Json models = Json::object();
    for (const auto& [id, ac] : aircraft) {
        if (ac->IsVisible() && ac->IsRendered()) drawn.push_back(id);
        double lat, lon, alt_ft;
        ac->GetLocation(lat, lon, alt_ft);
        models[id] = {
            {"m", SanitizeUtf8(ac->GetModelName())}, {"q", ac->GetMatchQuality()},
            {"pos", {lat, lon, alt_ft}}, {"agl", ac->agl_ft},
            {"gear", ac->applied.gear}, {"flaps", ac->applied.flaps},
            {"gnd", ac->applied.ground},
            {"thr", std::clamp(ac->applied.gs / (ac->applied.ground ? 40.0 : 250.0), 0.0, 1.0)},
            {"lights", {ac->applied.taxi, ac->applied.land, ac->applied.beacon,
                        ac->applied.strobe, ac->applied.nav}}
        };
    }
    Json nativeIds = Json::array();
    for (const auto& [slot, pair] : nativeSlots) nativeIds.push_back(pair.first);
    Json status = {
        {"v", 1}, {"t", "status"}, {"plugin", "MeridianATC-XP"},
        {"version", version}, {"protocol", 2},
        {"capabilities", {"telemetry", "telemetry_cfg", "tcas", "set_dref", "cmd",
                          "fms_load", "weather_at", "ground_op", "overlay", "chunk",
                          "native", "followme", "route", "metar", "match", "fmod_sound"}},
        {"xpmp2", MERIDIAN_XPMP2_VERSION}, {"xplane", xp},
        {"csl_models", XPMPGetNumberOfInstalledModels()},
        {"aircraft", session.snapshot.size()}, {"drawn", drawn},
        {"unmatched", unmatched}, {"followme", session.FollowmeActive(now)},
        {"sysroot", SanitizeUtf8(system)}, {"native_cap", nativeBlocked ? 0 : 1},
        {"native", static_cast<int>(nativeSlots.size())},
        {"native_ac", nativeIds}, {"fms", fms}, {"models", models}
    };
    std::string serialized = status.dump();
    if (serialized.size() > 60000) {
        for (auto& [id, entry] : models.items())
            for (const char* key : {"pos", "agl", "gnd", "gear", "flaps", "thr", "lights"})
                entry.erase(key);
        status["models"] = models;
        serialized = status.dump();
    }
    if (serialized.size() > 60000) {
        Json drawnOnly = Json::object();
        for (const auto& id : drawn)
            if (models.contains(id)) drawnOnly[id] = models[id];
        status["models"] = drawnOnly;
    }
    return status;
}

void TrafficRenderer::AnswerMatch(const Packet& packet, Udp& udp, const sockaddr_in& to) {
    int quality = XPMPModelMatchQuality(packet.type.c_str(),
        packet.op.empty() ? nullptr : packet.op.c_str(),
        packet.livery.empty() ? nullptr : packet.livery.c_str(),
        packet.cs.empty() ? nullptr : packet.cs.c_str());
    Json reply = {{"v", 1}, {"t", "match"}, {"q", packet.q}, {"quality", quality}};
    udp.Send(reply.dump(), to);
}

void TrafficRenderer::Shutdown() {
    if (retireLoop) { XPLMDestroyFlightLoop(retireLoop); retireLoop = nullptr; }
    retiredAircraft.clear();
    if (followmeInstance) { XPLMDestroyInstance(followmeInstance); followmeInstance = nullptr; }
    if (followmeProbe) { XPLMDestroyProbe(followmeProbe); followmeProbe = nullptr; }
    followmeProbeValid = false;
    if (followmeObject) { XPLMUnloadObject(followmeObject); followmeObject = nullptr; }
    if (terrainProbe) { XPLMDestroyProbe(terrainProbe); terrainProbe = nullptr; }
    ovrAuto = ovrPath = tcasModeSRef = nullptr;
    for (int i = 0; i < 20; ++i) {
        refX[i] = refY[i] = refZ[i] = refPsi[i] = refThe[i] = refPhi[i] = nullptr;
        posRefLat[i] = posRefLon[i] = posRefEl[i] = nullptr;
        posRefPsi[i] = posRefPhi[i] = posRefThe[i] = nullptr;
        posRefVx[i] = posRefVy[i] = posRefVz[i] = nullptr;
    }
    nativeRefsResolved = false;
    acfScanned = false;
    acfList.clear();
    acfByIcao.clear();
    aircraft.clear();
    unmatched.clear();
}

} // namespace Meridian
