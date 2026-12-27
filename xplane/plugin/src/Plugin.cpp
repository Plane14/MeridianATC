#include "CockpitWindow.h"
#include "Common.h"
#include "FmsWeatherGround.h"
#include "Pushback.h"
#include "TcasObserver.h"
#include "TelemetryBridge.h"
#include "Traffic.h"
#include "TrafficRenderer.h"
#include "StickyRelease.h"
#include "Udp.h"
#include "XPLMDataAccess.h"
#include "XPLMMenus.h"
#include "XPLMPlugin.h"
#include "XPLMProcessing.h"
#include "XPLMUtilities.h"
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <map>
#include <string>
#include <vector>
#include <cstdint>

namespace {
using namespace Meridian;
namespace fs = std::filesystem;

constexpr const char* Version = "0.4.0";

Config config;
fs::path root;
bool initialized = false;
double lastStatus = -1e9, lastNativePositions = -1e9;
Udp udp;
sockaddr_in peer{};
Session session;
ChunkReassembler chunkReassembler;
TrafficRenderer renderer;
bool userAircraftReady = true;
TelemetryBridge telemetry;
TcasObserver tcasObserver;
CockpitWindow cockpitWindow;

XPLMFlightLoopID loop = nullptr;
XPLMMenuID menu = nullptr;
int menuIndex = -1;
XPLMDataRef connectedRef = nullptr, aircraftRef = nullptr;
std::map<std::string, XPLMCommandRef> commands;

// X-Plane consumes the control-input datarefs every flight frame: a value
// written once is read by the flight model that frame and zeroed before the
// next. The backend cannot write at frame rate -- it ticks at a handful of
// hertz -- so writes to those channels are remembered here and re-applied
// every frame, which is the only way an input can act on the aircraft for
// longer than one frame. Keyed by the full path, index brackets included.
struct StickyWrite {
    XPLMDataRef ref = nullptr;
    int index = 0;
    double value = 0.0;
    double refreshedAt = 0.0;
};
std::map<std::string, StickyWrite> stickyWrites;

bool StickyControlPath(const std::string& path) {
    return path.rfind("sim/multiplayer/controls/", 0) == 0 ||
           path.rfind("sim/joystick/", 0) == 0 ||
           path.rfind("sim/flightmodel2/controls/", 0) == 0 ||
           path.rfind("sim/operation/override/", 0) == 0;
}

void RememberSticky(const DrefWrite& write, double now) {
    if (!write.hasScalar || !StickyControlPath(write.path)) return;
    auto [basePath, idx] = SplitDrefIndex(write.path, write.index);
    if (idx < 0) idx = 0;
    const std::string key = basePath + "[" + std::to_string(idx) + "]";
    for (auto it = stickyWrites.begin(); it != stickyWrites.end();) {
        if (ReleasedBy(it->first, write.path, write.value)) it = stickyWrites.erase(it);
        else ++it;
    }
    // Released overrides and zeroed multiplayer control channels are cleared
    // immediately rather than rebroadcasting 0.0 for 3 seconds.
    if (basePath.rfind("sim/operation/override/", 0) == 0 && write.value == 0.0) {
        stickyWrites.erase(key);
        return;
    }
    if (basePath.rfind("sim/multiplayer/controls/", 0) == 0 && write.value == 0.0) {
        stickyWrites.erase(key);
        return;
    }
    StickyWrite entry;
    entry.index = idx;
    entry.value = write.value;
    entry.ref = XPLMFindDataRef(basePath.c_str());
    entry.refreshedAt = now;
    if (entry.ref) stickyWrites[key] = entry;
}

void ReapplySticky(double now) {
    for (auto it = stickyWrites.begin(); it != stickyWrites.end();) {
        if (now - it->second.refreshedAt > 3.0) it = stickyWrites.erase(it);
        else ++it;
    }
    for (const auto& [path, entry] : stickyWrites) {
        const XPLMDataTypeID types = XPLMGetDataRefTypes(entry.ref);
        float fv = static_cast<float>(entry.value);
        int iv = static_cast<int>(std::llround(entry.value));
        if (types & xplmType_FloatArray) XPLMSetDatavf(entry.ref, &fv, entry.index, 1);
        else if (types & xplmType_IntArray) XPLMSetDatavi(entry.ref, &iv, entry.index, 1);
        else if (types & xplmType_Double) XPLMSetDatad(entry.ref, entry.value);
        else if (types & xplmType_Float) XPLMSetDataf(entry.ref, fv);
        else if (types & xplmType_Int) XPLMSetDatai(entry.ref, iv);
    }
}

void SendKeyCommand(const std::string& cmd, bool down = true) {
    if (!session.Connected(Now())) return;
    Json msg = {{"v", 1}, {"t", "command"}, {"cmd", cmd}, {"down", down}};
    udp.Send(msg.dump(), peer);
}

void Checks();

int OnCommand(XPLMCommandRef ref, XPLMCommandPhase phase, void*) {
    if (!initialized) return 1;
    try {
        for (const auto& [name, candidate] : commands) {
            if (candidate != ref) continue;
            if (name == "meridianatc/toggle_window") {
                if (phase == xplm_CommandBegin) { cockpitWindow.Toggle(); Checks(); }
                break;
            }
            const bool ptt = name.find("push_to_talk") != std::string::npos ||
                name.find("/talk") != std::string::npos;
            if (!ptt) {
                if (phase == xplm_CommandBegin)
                    SendKeyCommand(name.substr(name.find_last_of('/') + 1), true);
                break;
            }
            if (phase == xplm_CommandContinue) break;
            SendKeyCommand(name.substr(name.find_last_of('/') + 1),
                           phase == xplm_CommandBegin);
            break;
        }
    } catch (const std::exception& e) { Log(e.what()); }
    return 1;
}

void ReadConfig() {
    config = Config{};
    std::ifstream file(root / "meridianatc-xp.ini");
    std::string line;
    while (std::getline(file, line)) {
        line = Trim(line);
        if (line.empty() || line[0] == '#' || line[0] == ';' || line[0] == '[') continue;
        auto split = line.find('=');
        if (split == std::string::npos) continue;
        auto key = Trim(line.substr(0, split)), value = Trim(line.substr(split + 1));
        try {
            if (key == "port") {
                size_t end = 0; int port = std::stoi(value, &end);
                if (end != value.size() || port < 1 || port > 65535) throw std::invalid_argument("port");
                config.port = port;
            } else if (key == "labels" || key == "tcas") {
                if (value != "0" && value != "1") throw std::invalid_argument("boolean");
                (key == "labels" ? config.labels : config.tcas) = value == "1";
            } else if (key == "csl" && !value.empty()) {
                fs::path path(value);
                config.csl.push_back(path.is_absolute() ? path : root / path);
            }
        } catch (const std::exception&) { Log("Ignoring invalid INI setting: " + key); }
    }
}

void Checks() {
    if (!menu) return;
    XPLMCheckMenuItem(menu, 0, renderer.Visible() ? xplm_Menu_Checked : xplm_Menu_Unchecked);
    XPLMCheckMenuItem(menu, 1, config.labels ? xplm_Menu_Checked : xplm_Menu_Unchecked);
    XPLMCheckMenuItem(menu, 2, config.tcas ? xplm_Menu_Checked : xplm_Menu_Unchecked);
    XPLMCheckMenuItem(menu, 5, cockpitWindow.IsVisible() ? xplm_Menu_Checked : xplm_Menu_Unchecked);
}

void DispatchPacket(const Packet& packet, const sockaddr_in& from, double now) {
    const auto sender = (static_cast<uint64_t>(ntohl(from.sin_addr.s_addr)) << 16) |
        ntohs(from.sin_port);
    if (packet.kind == "hello") {
        if (!packet.probe && session.Claim(sender, now)) {
            peer = from;
        }
        udp.SendChunked(renderer.StatusJson(session, Version, FmsPlan(), now).dump(), from);
        return;
    }
    if (packet.kind == "metar") { AnswerMetar(packet.icao, udp, from); return; }
    if (packet.kind == "match") { renderer.AnswerMatch(packet, udp, from); return; }
    if (packet.kind == "weather_at") { HandleWeatherAt(packet.weatherAt, udp, from); return; }
    if (!session.IsOwnerOrUnclaimed(sender, now)) return;
    if (packet.kind == "fms_load") {
        if (userAircraftReady) HandleFmsLoad(packet.fmsLoad, udp, from);
        peer = from;
        return;
    }
    if (packet.kind == "ground_op") {
        if (userAircraftReady) HandleGroundOp(packet.groundOp, udp, from);
        peer = from;
        return;
    }
    if (packet.kind == "set_dref") {
        if (userAircraftReady && telemetry.SetDataRef(packet.dref))
            RememberSticky(packet.dref, now);
        peer = from;
        return;
    }
    if (packet.kind == "cmd") {
        if (userAircraftReady) telemetry.ExecuteCommand(packet.cmd);
        peer = from;
        return;
    }
    if (packet.kind == "overlay") { cockpitWindow.ApplyOverlay(packet.overlay); Checks(); peer = from; return; }
    if (packet.kind == "telemetry_cfg") { telemetry.Configure(packet.telemetryCfg); peer = from; return; }
    if (packet.kind == "native") {
        if (userAircraftReady)
            renderer.ApplyRoster(packet.native, packet.exclusive, config);
        if (!packet.native.empty()) session.TouchNative(sender, now);
        peer = from;
        return;
    }
    if (!session.Apply(packet, now, sender)) return;
    peer = from;
    renderer.Sync(session, now);
}

float Poll(float, float, int, void*) {
    try {
        const double now = Now();
        if (session.ExpireTraffic(now)) {
            renderer.RetireAllAircraft();
            renderer.UnmatchedClear();
        }
        if (session.ExpireNative(now)) {
            if (userAircraftReady) renderer.ClearNative(config);
            else renderer.ReleaseNativeForReload();
        }
        static double disconnectedSince = 0.0;
        if (!session.Connected(now)) {
            if (disconnectedSince == 0.0) disconnectedSince = now;
            if (now - disconnectedSince >= 3.0) PushbackStop();
        } else {
            disconnectedSince = 0.0;
        }
        if (userAircraftReady) renderer.MaintainNative();

        std::string wire; sockaddr_in from{};
        for (int n = 0; n < 64 && udp.Receive(wire, from); ++n) {
            try {
                auto packet = Parse(wire);
                if (packet.kind == "chunk") {
                    const auto sender = (static_cast<uint64_t>(ntohl(from.sin_addr.s_addr)) << 16) |
                        ntohs(from.sin_port);
                    std::string assembled;
                    if (chunkReassembler.Add(sender, packet.chunk, now, assembled)) {
                        DispatchPacket(Parse(assembled, true), from, now);
                    }
                    continue;
                }
                DispatchPacket(packet, from, now);
            } catch (const std::exception&) {
                /* Invalid datagrams leave current session state intact. */
            }
        }

        if (!session.Connected(now) && !stickyWrites.empty()) {
            // The backend that owned these writes is gone. Letting go is
            // the whole handback: the channels die within a frame once
            // nothing re-applies them, which is exactly how a pilot's
            // release of the stick reads to the flight model.
            stickyWrites.clear();
        }
        ReapplySticky(now);
        static double lastFrameAt = -1e9;
        const double frameDt = lastFrameAt < 0.0 ? 0.0 : now - lastFrameAt;
        lastFrameAt = now;
        if (userAircraftReady) renderer.IntegrateNative(frameDt, now);
        if (userAircraftReady) PushbackTick(now, frameDt);
        renderer.FollowMeCar(session, now);
        const bool connected = session.Connected(now);
        telemetry.Tick(now, connected, udp, peer);
        tcasObserver.Tick(now, connected, renderer.XpmpOwned(),
                          renderer.OwnModeSIds(), udp, peer);
        cockpitWindow.FlushActions(connected, udp, peer);

        if (connected && now - lastStatus >= 1.0) {
            udp.SendChunked(renderer.StatusJson(session, Version, FmsPlan(), now).dump(), peer);
            lastStatus = now;
        }
        if (connected && userAircraftReady && now - lastNativePositions >= 0.2) {
            const Json nativePos = renderer.NativePositions();
            if (!nativePos["ac"].empty()) {
                udp.SendChunked(nativePos.dump(), peer);
                lastNativePositions = now;
            }
        }
    } catch (const std::exception& e) { Log(e.what()); }
    return -1;
}

void Menu(void*, void* item) {
    if (!initialized) return;
    try {
        switch (reinterpret_cast<intptr_t>(item)) {
            case 0: renderer.ToggleVisible(); break;
            case 1: config.labels = !config.labels; renderer.ApplyLabels(config.labels); break;
            case 2:
                config.tcas = !config.tcas;
                if (!renderer.NativeAcquired()) renderer.ApplyTCAS(config.tcas);
                break;
            case 3: renderer.RetireAllAircraft(); renderer.LoadCSL(config); renderer.Sync(session, Now()); break;
            case 4: Log(renderer.StatusJson(session, Version, FmsPlan(), Now()).dump()); break;
            case 5: cockpitWindow.Toggle(); break;
        }
        Checks();
    } catch (const std::exception& e) { Log(e.what()); }
}

int Connected(void*) { return initialized && session.Connected(Now()) ? 1 : 0; }
int AircraftCount(void*) {
    return static_cast<int>(session.snapshot.size() + renderer.NativeCount());
}

void Shutdown() {
    PushbackStop();
    stickyWrites.clear();
    lastStatus = -1e9;
    lastNativePositions = -1e9;
    userAircraftReady = true;
    renderer.ClearNative(config, false);
    if (loop) { XPLMDestroyFlightLoop(loop); loop = nullptr; }
    cockpitWindow.Shutdown();
    renderer.Shutdown();
    telemetry.Reset();
    tcasObserver.Reset();
    chunkReassembler.Clear();
    session = Session{};
    udp.Close();
    if (initialized) { XPMPMultiplayerDisable(); XPMPMultiplayerCleanup(); initialized = false; }
}

} // namespace

PLUGIN_API int XPluginStart(char* name, char* signature, char* description) {
    std::snprintf(name, 256, "MeridianATC-XP");
    std::snprintf(signature, 256, "org.meridianatc.xplane");
    std::snprintf(description, 256, "MeridianATC v0.4.0 bridge, telemetry & XPMP2 traffic");
    XPLMEnableFeature("XPLM_USE_NATIVE_PATHS", 1);
    char path[1024]{}; XPLMGetPluginInfo(XPLMGetMyID(), nullptr, path, nullptr, nullptr);
    root = PluginRootFromXpl(path);
    renderer.SetRoot(root);

    menuIndex = XPLMAppendMenuItem(XPLMFindPluginsMenu(), "MeridianATC", nullptr, 0);
    menu = XPLMCreateMenu("MeridianATC", XPLMFindPluginsMenu(), menuIndex, Menu, nullptr);
    const char* items[] = {
        "Show traffic", "Labels", "TCAS control",
        "Reload CSL", "Log status", "Toggle Cockpit Window"
    };
    for (intptr_t i = 0; i < 6; ++i)
        XPLMAppendMenuItem(menu, items[i], reinterpret_cast<void*>(i), 0);

    static std::vector<std::string> descriptions;
    for (const char* cname : {
            "meridianatc/transmit_com1", "meridianatc/transmit_com2",
            "meridianatc/talk", "meridianatc/talk_copilot",
            "meridianatc/mic_push_to_talk", "meridianatc/copy_error",
            "meridianatc/toggle_window"}) {
        descriptions.push_back(std::string("MeridianATC: ") + (cname + 12));
        commands[cname] = XPLMCreateCommand(cname, descriptions.back().c_str());
        XPLMRegisterCommandHandler(commands[cname], OnCommand, 1, nullptr);
    }
    connectedRef = XPLMRegisterDataAccessor("meridianatc/xp/connected", xplmType_Int, 0, Connected, nullptr,
        nullptr, nullptr, nullptr, nullptr, nullptr, nullptr, nullptr, nullptr, nullptr, nullptr, nullptr, nullptr);
    aircraftRef = XPLMRegisterDataAccessor("meridianatc/xp/aircraft", xplmType_Int, 0, AircraftCount, nullptr,
        nullptr, nullptr, nullptr, nullptr, nullptr, nullptr, nullptr, nullptr, nullptr, nullptr, nullptr, nullptr);
    return 1;
}

PLUGIN_API int XPluginEnable() {
    if (initialized) return 1;
    try {
        ReadConfig();
        if (!renderer.Init(config)) return 0;
        initialized = true;
        cockpitWindow.Init();
        Checks();
        if (!udp.Open(config.port))
            throw std::runtime_error("Cannot bind localhost UDP port " + std::to_string(config.port));
        XPLMCreateFlightLoop_t params{};
        params.structSize = sizeof(params);
        params.phase = xplm_FlightLoop_Phase_AfterFlightModel;
        params.callbackFunc = Poll;
        loop = XPLMCreateFlightLoop(&params);
        if (!loop) throw std::runtime_error("Cannot create flight loop");
        XPLMScheduleFlightLoop(loop, -1, 1);
        Log("v0.4.0 listening on 127.0.0.1:" + std::to_string(config.port));
        return 1;
    } catch (const std::exception& e) { Log(e.what()); Shutdown(); return 0; }
}

PLUGIN_API void XPluginDisable() { Shutdown(); }

PLUGIN_API void XPluginStop() {
    for (auto& [name, ref] : commands)
        if (ref) XPLMUnregisterCommandHandler(ref, OnCommand, 1, nullptr);
    commands.clear();
    Shutdown();
    if (connectedRef) XPLMUnregisterDataAccessor(connectedRef);
    if (aircraftRef) XPLMUnregisterDataAccessor(aircraftRef);
    if (menu) XPLMDestroyMenu(menu);
    if (menuIndex >= 0) XPLMRemoveMenuItem(XPLMFindPluginsMenu(), menuIndex);
}

PLUGIN_API void XPluginReceiveMessage(XPLMPluginID, int message, void* param) {
    const int plane = static_cast<int>(reinterpret_cast<intptr_t>(param));
    if (plane != 0) return;
    if (message == XPLM_MSG_PLANE_UNLOADED) {
        userAircraftReady = false;
        PushbackStop();
        stickyWrites.clear();
        renderer.ReleaseNativeForReload();
        Log("user aircraft unloading; native traffic mutation paused");
    } else if (message == XPLM_MSG_PLANE_LOADED) {
        userAircraftReady = true;
        Log("user aircraft loaded; native traffic mutation resumed");
    }
}
