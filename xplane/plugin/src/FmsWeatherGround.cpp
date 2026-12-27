#include "FmsWeatherGround.h"
#include "Pushback.h"
#include "Common.h"
#include "XPLMDataAccess.h"
#include "XPLMNavigation.h"
#include "XPLMPlugin.h"
#include "XPLMUtilities.h"
#include "XPLMWeather.h"
#include <algorithm>
#include <cmath>
#include <functional>

namespace Meridian {

namespace {

struct FmsFlightPlanApi {
    using Count = int (*)(XPLMNavFlightPlan);
    using Index = int (*)(XPLMNavFlightPlan);
    using EntryInfo = void (*)(XPLMNavFlightPlan, int, XPLMNavType*, char*,
                               XPLMNavRef*, int*, float*, float*);
    using LoadPlan = void (*)(int, const char*, unsigned int);
    Count count = nullptr;
    Index displayed = nullptr, destination = nullptr;
    EntryInfo entryInfo = nullptr;
    LoadPlan loadPlan = nullptr;
    bool Ready() const { return count && displayed && destination && entryInfo; }
};

const FmsFlightPlanApi& FlightPlanApi() {
    static const FmsFlightPlanApi api = {
        reinterpret_cast<FmsFlightPlanApi::Count>(
            XPLMFindSymbol("XPLMCountFMSFlightPlanEntries")),
        reinterpret_cast<FmsFlightPlanApi::Index>(
            XPLMFindSymbol("XPLMGetDisplayedFMSFlightPlanEntry")),
        reinterpret_cast<FmsFlightPlanApi::Index>(
            XPLMFindSymbol("XPLMGetDestinationFMSFlightPlanEntry")),
        reinterpret_cast<FmsFlightPlanApi::EntryInfo>(
            XPLMFindSymbol("XPLMGetFMSFlightPlanEntryInfo")),
        reinterpret_cast<FmsFlightPlanApi::LoadPlan>(
            XPLMFindSymbol("XPLMLoadFMSFlightPlan")),
    };
    return api;
}

using GetWeatherAtFn = int (*)(double, double, double, XPLMWeatherInfo_t*);

GetWeatherAtFn WeatherAtApi() {
    static GetWeatherAtFn fn = reinterpret_cast<GetWeatherAtFn>(
        XPLMFindSymbol("XPLMGetWeatherAtLocation"));
    return fn;
}

Json FmsEntries(int count, int displayed, int destination,
                const std::function<void(int, XPLMNavType*, char*, int*,
                                         float*, float*)>& entryInfo) {
    Json entries = Json::array();
    for (int i = 0; i < count && i < 512; ++i) {
        XPLMNavType type = xplm_Nav_Unknown; char id[256]{};
        int altitude = 0; float lat = 0, lon = 0;
        entryInfo(i, &type, id, &altitude, &lat, &lon);
        id[sizeof(id) - 1] = '\0';
        entries.push_back({{"i", i}, {"t", static_cast<int>(type)},
            {"id", SanitizeUtf8(id)}, {"alt", altitude}, {"lat", lat}, {"lon", lon},
            {"active", i == destination}, {"shown", i == displayed}});
    }
    return entries;
}

bool TryCommand(const char* path) {
    if (!path) return false;
    XPLMCommandRef cmd = XPLMFindCommand(path);
    if (!cmd) return false;
    XPLMCommandOnce(cmd);
    return true;
}

} // namespace

Json FmsPlan() {
    const auto& modern = FlightPlanApi();
    if (modern.Ready()) {
        for (XPLMNavFlightPlan plan : {xplm_Fpl_Pilot_Primary,
                                       xplm_Fpl_CoPilot_Primary}) {
            const int count = modern.count(plan);
            if (count <= 0) continue;
            return FmsEntries(count, modern.displayed(plan),
                modern.destination(plan),
                [&modern, plan](int i, XPLMNavType* type, char* id,
                                int* altitude, float* lat, float* lon) {
                    modern.entryInfo(plan, i, type, id, nullptr,
                                     altitude, lat, lon);
                });
        }
    }
    return FmsEntries(XPLMCountFMSEntries(), XPLMGetDisplayedFMSEntry(),
        XPLMGetDestinationFMSEntry(),
        [](int i, XPLMNavType* type, char* id, int* altitude,
           float* lat, float* lon) {
            XPLMGetFMSEntryInfo(i, type, id, nullptr, altitude, lat, lon);
        });
}

void AnswerMetar(const std::string& icao, Udp& udp, const sockaddr_in& to) {
    using GetMetarFn = void (*)(const char*, XPLMFixedString150_t*);
    static GetMetarFn getMetar = reinterpret_cast<GetMetarFn>(
        XPLMFindSymbol("XPLMGetMETARForAirport"));
    std::string text;
    if (getMetar) {
        XPLMFixedString150_t metar{};
        getMetar(icao.c_str(), &metar);
        metar.buffer[sizeof(metar.buffer) - 1] = '\0';
        text = SanitizeUtf8(metar.buffer);
    }
    Json reply = {{"v", 1}, {"t", "metar"}, {"icao", icao}, {"metar", text}};
    udp.Send(reply.dump(), to);
}

void HandleFmsLoad(const FmsLoad& req, Udp& udp, const sockaddr_in& to) {
    const auto& api = FlightPlanApi();
    bool ok = false;
    if (api.loadPlan && !req.fms.empty()) {
        api.loadPlan(req.device, req.fms.c_str(),
                     static_cast<unsigned int>(req.fms.size()));
        ok = true;
    }
    Json reply = {
        {"v", 2},
        {"t", "fms_loaded"},
        {"device", req.device},
        {"ok", ok}
    };
    udp.Send(reply.dump(), to);
}

void HandleWeatherAt(const WeatherQuery& query, Udp& udp, const sockaddr_in& to) {
    GetWeatherAtFn fn = WeatherAtApi();
    if (!fn) {
        Json reply = {{"v", 2}, {"t", "weather_at"}, {"id", query.id}, {"ok", false}};
        udp.Send(reply.dump(), to);
        return;
    }
    XPLMWeatherInfo_t info{};
    info.structSize = sizeof(XPLMWeatherInfo_t);
    const int detailed = fn(query.lat, query.lon, query.alt_m, &info);
    Json clouds = Json::array();
    for (int i = 0; i < XPLM_NUM_CLOUD_LAYERS; ++i) {
        const auto& layer = info.cloud_layers[i];
        if (layer.coverage <= 0.0f && layer.cloud_type <= 0.0f) continue;
        clouds.push_back({
            {"type", layer.cloud_type},
            {"coverage", layer.coverage},
            {"base_m", layer.alt_base},
            {"top_m", layer.alt_top}
        });
    }
    Json reply = {
        {"v", 2},
        {"t", "weather_at"},
        {"id", query.id},
        {"ok", detailed != 0},
        {"detailed", detailed != 0},
        {"temp_c", info.temperature_alt},
        {"dewp_c", info.dewpoint_alt},
        {"pressure_pa", info.pressure_alt},
        {"pressure_sl_pa", info.pressure_sl},
        {"wind_dir", info.wind_dir_alt},
        {"wind_mps", info.wind_spd_alt},
        {"vis_m", info.visibility},
        {"precip", info.precip_rate_alt},
        {"turb", info.turbulence_alt},
        {"clouds", clouds}
    };
    udp.Send(reply.dump(), to);
}

void HandleGroundOp(const GroundOp& op, Udp& udp, const sockaddr_in& to) {
    bool ok = false;
    std::string via = "none";

    auto nativePushbackCmd = [&]() -> const char* {
        if (op.direction == "nose_left") return "sim/ground_ops/pushback_left";
        if (op.direction == "nose_right") return "sim/ground_ops/pushback_right";
        return "sim/ground_ops/pushback_straight";
    };

    if (op.op == "pushback_plan") {
        if (TryCommand("BetterPushback/start_planner")) {
            ok = true; via = "betterpushback";
        }
    } else if (op.op == "pushback_start") {
        XPLMDataRef bpStarted = XPLMFindDataRef("bp/started");
        const bool bpActive = bpStarted != nullptr && XPLMGetDatai(bpStarted) != 0;
        if (bpActive) {
            // A user-planned BetterPushback operation is already underway.
            // connect_first is not a substitute for that plan: with no route
            // it merely connects the tug and then completes without pushing.
            ok = true; via = "betterpushback";
        } else if (op.heading >= 0.0) {
            // The autonomous controller briefs an exact final nose heading.
            // Neither X-Plane's three coarse commands nor BetterPushback's
            // public commands can execute that route, so the deterministic
            // plugin controller owns the push in that case.
            PushbackStart(op.direction == "nose_left",
                          op.direction == "nose_right", op.heading, false);
            ok = true; via = "plugin";
        } else if (TryCommand(nativePushbackCmd())) {
            PushbackStart(op.direction == "nose_left",
                          op.direction == "nose_right", op.heading, true);
            ok = true; via = "xplane";
        } else {
            PushbackStart(op.direction == "nose_left",
                          op.direction == "nose_right", op.heading, false);
            ok = true; via = "plugin";
        }
    } else if (op.op == "pushback_stop") {
        XPLMDataRef bpStarted = XPLMFindDataRef("bp/started");
        const bool bpActive = bpStarted && XPLMGetDatai(bpStarted) != 0;
        if (bpActive && TryCommand("BetterPushback/stop")) {
            ok = true; via = "betterpushback";
        } else if (TryCommand("sim/ground_ops/pushback_stop")) {
            ok = true; via = "xplane";
        }
        const bool pluginWasActive = PushbackActive();
        PushbackStop();
        if (!ok && pluginWasActive) {
            ok = true;
            via = "plugin";
        }
    } else if (op.op == "jetway_toggle") {
        if (TryCommand("opensam/jetway_toggle")) {
            ok = true; via = "opensam";
        } else if (TryCommand("sim/ground_ops/jetway")) {
            ok = true; via = "xplane";
        }
    }

    Json reply = {
        {"v", 2},
        {"t", "ground_op"},
        {"op", op.op},
        {"ok", ok},
        {"via", via}
    };
    if (!op.direction.empty()) reply["direction"] = op.direction;
    if (op.id) reply["id"] = op.id;
    udp.Send(reply.dump(), to);
}

} // namespace Meridian
