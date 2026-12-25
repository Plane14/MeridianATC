#include "TelemetryBridge.h"
#include "Common.h"
#include <algorithm>
#include <vector>

namespace Meridian {

void TelemetryBridge::Resolve() {
    if (resolved) return;
    resolved = true;
    latRef = XPLMFindDataRef("sim/flightmodel/position/latitude");
    lonRef = XPLMFindDataRef("sim/flightmodel/position/longitude");
    eleRef = XPLMFindDataRef("sim/flightmodel/position/elevation");
    aglRef = XPLMFindDataRef("sim/flightmodel/position/y_agl");
    hdgRef = XPLMFindDataRef("sim/flightmodel/position/psi");
    magHdgRef = XPLMFindDataRef("sim/flightmodel/position/mag_psi");
    pitchRef = XPLMFindDataRef("sim/flightmodel/position/theta");
    rollRef = XPLMFindDataRef("sim/flightmodel/position/phi");
    iasRef = XPLMFindDataRef("sim/flightmodel/position/indicated_airspeed");
    gsRef = XPLMFindDataRef("sim/flightmodel/position/groundspeed");
    vsRef = XPLMFindDataRef("sim/flightmodel/position/vh_ind_fpm");
    gndRef = XPLMFindDataRef("sim/flightmodel/failures/onground_any");
    com1ActRef = XPLMFindDataRef("sim/cockpit2/radios/actuators/com1_frequency_hz_833");
    com1StbyRef = XPLMFindDataRef("sim/cockpit2/radios/actuators/com1_standby_frequency_hz_833");
    com2ActRef = XPLMFindDataRef("sim/cockpit2/radios/actuators/com2_frequency_hz_833");
    com2StbyRef = XPLMFindDataRef("sim/cockpit2/radios/actuators/com2_standby_frequency_hz_833");
    xpdrRef = XPLMFindDataRef("sim/cockpit/radios/transponder_code");
    xpdrModeRef = XPLMFindDataRef("sim/cockpit/radios/transponder_mode");
    baroSetRef = XPLMFindDataRef("sim/cockpit/misc/barometer_setting");
    // 12.4.5 registers the aircraft barometer in pascals; the hPa/inHg
    // spellings are deprecated/missing. Fall back to the legacy inHg ref
    // for older sim builds so qnh_inhg keeps its unit on every version.
    baroCurRef = XPLMFindDataRef("sim/weather/aircraft/barometer_current_pas");
    baroCurIsPascal = baroCurRef != nullptr;
    if (!baroCurRef) baroCurRef = XPLMFindDataRef("sim/weather/barometer_current_inhg");
    acfIcaoRef = XPLMFindDataRef("sim/aircraft/view/acf_ICAO");
    acfTailRef = XPLMFindDataRef("sim/aircraft/view/acf_tailnum");
}

void TelemetryBridge::Configure(const TelemetryCfg& cfg) {
    enabled = cfg.enabled;
    intervalS = 1.0 / static_cast<double>(std::clamp(cfg.hz, 1, 20));
}

void TelemetryBridge::Tick(double now, bool connected, Udp& udp, const sockaddr_in& peer) {
    if (!enabled || !connected || now - lastSentAt < intervalS) return;
    Resolve();
    if (!latRef || !lonRef) return;
    lastSentAt = now;

    auto readBytes = [](XPLMDataRef ref, int maxLen) -> std::string {
        if (!ref) return {};
        std::vector<char> buf(static_cast<size_t>(maxLen) + 1, '\0');
        int got = XPLMGetDatab(ref, buf.data(), 0, maxLen);
        if (got <= 0) return {};
        buf[static_cast<size_t>(std::min(got, maxLen))] = '\0';
        return SanitizeUtf8(buf.data());
    };

    const double altFt = eleRef ? XPLMGetDatad(eleRef) / 0.3048 : 0.0;
    const double aglFt = aglRef ? XPLMGetDataf(aglRef) / 0.3048 : 0.0;
    const double gsKt = gsRef ? XPLMGetDataf(gsRef) * 1.943844 : 0.0;
    const double qnhInHg = baroCurRef
        ? XPLMGetDataf(baroCurRef) * (baroCurIsPascal ? 0.00029529983071445 : 1.0)
        : 29.92;

    Json payload = {
        {"v", 2},
        {"t", "telemetry"},
        {"lat", XPLMGetDatad(latRef)},
        {"lon", XPLMGetDatad(lonRef)},
        {"alt_ft", altFt},
        {"agl_ft", aglFt},
        {"hdg_true", hdgRef ? XPLMGetDataf(hdgRef) : 0.0f},
        {"hdg_mag", magHdgRef ? XPLMGetDataf(magHdgRef) : 0.0f},
        {"pitch", pitchRef ? XPLMGetDataf(pitchRef) : 0.0f},
        {"roll", rollRef ? XPLMGetDataf(rollRef) : 0.0f},
        {"ias_kt", iasRef ? XPLMGetDataf(iasRef) : 0.0f},
        {"gs_kt", gsKt},
        {"vs_fpm", vsRef ? XPLMGetDataf(vsRef) : 0.0f},
        {"gnd", gndRef ? XPLMGetDatai(gndRef) != 0 : false},
        {"com1_khz", com1ActRef ? XPLMGetDatai(com1ActRef) : 0},
        {"com1_stby_khz", com1StbyRef ? XPLMGetDatai(com1StbyRef) : 0},
        {"com2_khz", com2ActRef ? XPLMGetDatai(com2ActRef) : 0},
        {"com2_stby_khz", com2StbyRef ? XPLMGetDatai(com2StbyRef) : 0},
        {"xpdr", xpdrRef ? XPLMGetDatai(xpdrRef) : 2000},
        {"xpdr_mode", xpdrModeRef ? XPLMGetDatai(xpdrModeRef) : 0},
        {"baro_inhg", baroSetRef ? XPLMGetDataf(baroSetRef) : 29.92f},
        {"qnh_inhg", qnhInHg},
        {"icao", readBytes(acfIcaoRef, 40)},
        {"tail", readBytes(acfTailRef, 40)}
    };
    udp.Send(payload.dump(), peer);
}

bool TelemetryBridge::SetDataRef(const DrefWrite& write) {
    auto [basePath, idx] = SplitDrefIndex(write.path, write.index);
    XPLMDataRef ref = XPLMFindDataRef(basePath.c_str());
    if (!ref || !XPLMCanWriteDataRef(ref)) return false;
    const XPLMDataTypeID types = XPLMGetDataRefTypes(ref);
    if (!write.bytes.empty() || write.kind == "data" || write.kind == "bytes") {
        if ((types & xplmType_Data) == 0) return false;
        XPLMSetDatab(ref, const_cast<char*>(write.bytes.data()),
                     idx, static_cast<int>(write.bytes.size()));
        return true;
    }
    if (!write.values.empty()) {
        if (types & xplmType_FloatArray) {
            std::vector<float> vals;
            vals.reserve(write.values.size());
            for (double v : write.values) vals.push_back(static_cast<float>(v));
            XPLMSetDatavf(ref, vals.data(), idx, static_cast<int>(vals.size()));
            return true;
        }
        if (types & xplmType_IntArray) {
            std::vector<int> vals;
            vals.reserve(write.values.size());
            for (double v : write.values) vals.push_back(static_cast<int>(std::llround(v)));
            XPLMSetDatavi(ref, vals.data(), idx, static_cast<int>(vals.size()));
            return true;
        }
        return false;
    }
    if (!write.hasScalar) return false;
    if (write.kind == "int" && (types & xplmType_Int)) {
        XPLMSetDatai(ref, static_cast<int>(std::llround(write.value)));
        return true;
    }
    if (write.kind == "double" && (types & xplmType_Double)) {
        XPLMSetDatad(ref, write.value);
        return true;
    }
    if (write.kind == "float" && (types & xplmType_Float)) {
        XPLMSetDataf(ref, static_cast<float>(write.value));
        return true;
    }
    if (types & xplmType_Double) { XPLMSetDatad(ref, write.value); return true; }
    if (types & xplmType_Float) { XPLMSetDataf(ref, static_cast<float>(write.value)); return true; }
    if (types & xplmType_Int) { XPLMSetDatai(ref, static_cast<int>(std::llround(write.value))); return true; }
    if (types & xplmType_FloatArray) {
        float fv = static_cast<float>(write.value);
        XPLMSetDatavf(ref, &fv, idx, 1);
        return true;
    }
    if (types & xplmType_IntArray) {
        int iv = static_cast<int>(std::llround(write.value));
        XPLMSetDatavi(ref, &iv, idx, 1);
        return true;
    }
    return false;
}

bool TelemetryBridge::ExecuteCommand(const CommandOp& op) {
    XPLMCommandRef ref = XPLMFindCommand(op.path.c_str());
    if (!ref) return false;
    if (op.action == "begin") XPLMCommandBegin(ref);
    else if (op.action == "end") XPLMCommandEnd(ref);
    else XPLMCommandOnce(ref);
    return true;
}

void TelemetryBridge::Reset() {
    resolved = false;
    enabled = true;
    intervalS = 0.1;
    lastSentAt = -1e9;
    latRef = lonRef = eleRef = aglRef = hdgRef = magHdgRef = nullptr;
    pitchRef = rollRef = iasRef = gsRef = vsRef = gndRef = nullptr;
    com1ActRef = com1StbyRef = com2ActRef = com2StbyRef = nullptr;
    xpdrRef = xpdrModeRef = baroSetRef = baroCurRef = nullptr;
    baroCurIsPascal = true;
    acfIcaoRef = acfTailRef = nullptr;
}

} // namespace Meridian
