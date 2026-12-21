#include <MSFS/MSFS.h>
#include <MSFS/MSFS_WindowsTypes.h>
#include <MSFS/MSFS_PlannedRoute.h>
#include <SimConnect.h>

#include <cstdarg>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>

namespace {

constexpr DWORD AREA_COMMAND = 1;
constexpr DWORD AREA_RESPONSE = 2;
constexpr DWORD DEF_COMMAND = 1;
constexpr DWORD DEF_RESPONSE = 2;
constexpr DWORD REQ_COMMAND = 1;
constexpr size_t COMMAND_SIZE = 1024;
constexpr size_t ROUTE_SIZE = 8192;
constexpr size_t COMMAND_TEXT_SIZE = COMMAND_SIZE - sizeof(uint32_t);

#pragma pack(push, 1)
struct CommandBuffer {
    uint32_t seq;
    char data[COMMAND_TEXT_SIZE];
};

struct RouteBuffer {
    uint32_t seq;
    char data[ROUTE_SIZE - sizeof(uint32_t)];
};
#pragma pack(pop)
static_assert(sizeof(CommandBuffer) == COMMAND_SIZE, "CommandBuffer size");
static_assert(sizeof(RouteBuffer) == ROUTE_SIZE, "RouteBuffer size");

HANDLE gSimConnect = 0;

void CopyBounded(char* out, size_t outSize, const char* in, size_t inSize) {
    if (!out || !outSize) return;
    size_t count = 0;
    if (in) {
        while (count + 1 < outSize && count < inSize && in[count]) {
            const char c = in[count];
            out[count] = (c == '|' || c == '\r' || c == '\n') ? ' ' : c;
            count++;
        }
    }
    out[count] = '\0';
}

void IcaoType(const FsRouteIcao& icao, char* out, size_t outSize) {
    if (!out || !outSize) return;
    out[0] = (icao.type == '|' || icao.type == '\r' || icao.type == '\n')
        ? ' ' : icao.type;
    out[1] = '\0';
}

void IcaoField(const char* field, size_t width, char* out, size_t outSize) {
    CopyBounded(out, outSize, field, width);
}

const char* RunwayNumberText(FsRunwayIdentifierNumber number) {
    switch (number) {
        case FsRunwayIdentifierNumber_1: return "01";
        case FsRunwayIdentifierNumber_2: return "02";
        case FsRunwayIdentifierNumber_3: return "03";
        case FsRunwayIdentifierNumber_4: return "04";
        case FsRunwayIdentifierNumber_5: return "05";
        case FsRunwayIdentifierNumber_6: return "06";
        case FsRunwayIdentifierNumber_7: return "07";
        case FsRunwayIdentifierNumber_8: return "08";
        case FsRunwayIdentifierNumber_9: return "09";
        case FsRunwayIdentifierNumber_10: return "10";
        case FsRunwayIdentifierNumber_11: return "11";
        case FsRunwayIdentifierNumber_12: return "12";
        case FsRunwayIdentifierNumber_13: return "13";
        case FsRunwayIdentifierNumber_14: return "14";
        case FsRunwayIdentifierNumber_15: return "15";
        case FsRunwayIdentifierNumber_16: return "16";
        case FsRunwayIdentifierNumber_17: return "17";
        case FsRunwayIdentifierNumber_18: return "18";
        case FsRunwayIdentifierNumber_19: return "19";
        case FsRunwayIdentifierNumber_20: return "20";
        case FsRunwayIdentifierNumber_21: return "21";
        case FsRunwayIdentifierNumber_22: return "22";
        case FsRunwayIdentifierNumber_23: return "23";
        case FsRunwayIdentifierNumber_24: return "24";
        case FsRunwayIdentifierNumber_25: return "25";
        case FsRunwayIdentifierNumber_26: return "26";
        case FsRunwayIdentifierNumber_27: return "27";
        case FsRunwayIdentifierNumber_28: return "28";
        case FsRunwayIdentifierNumber_29: return "29";
        case FsRunwayIdentifierNumber_30: return "30";
        case FsRunwayIdentifierNumber_31: return "31";
        case FsRunwayIdentifierNumber_32: return "32";
        case FsRunwayIdentifierNumber_33: return "33";
        case FsRunwayIdentifierNumber_34: return "34";
        case FsRunwayIdentifierNumber_35: return "35";
        case FsRunwayIdentifierNumber_36: return "36";
        case FsRunwayIdentifierNumber_North: return "N";
        case FsRunwayIdentifierNumber_Northeast: return "NE";
        case FsRunwayIdentifierNumber_East: return "E";
        case FsRunwayIdentifierNumber_Southeast: return "SE";
        case FsRunwayIdentifierNumber_South: return "S";
        case FsRunwayIdentifierNumber_Southwest: return "SW";
        case FsRunwayIdentifierNumber_West: return "W";
        case FsRunwayIdentifierNumber_Northwest: return "NW";
        default: return "";
    }
}

const char* RunwayDesignatorText(FsRunwayIdentifierDesignator designator) {
    switch (designator) {
        case FsRunwayIdentifierDesignator_Left: return "L";
        case FsRunwayIdentifierDesignator_Right: return "R";
        case FsRunwayIdentifierDesignator_Center: return "C";
        case FsRunwayIdentifierDesignator_Water: return "W";
        case FsRunwayIdentifierDesignator_A: return "A";
        case FsRunwayIdentifierDesignator_B: return "B";
        default: return "";
    }
}

void RunwayText(const FsRunwayIdentifier& runway, char* out, size_t outSize) {
    if (!out || !outSize) return;
    std::snprintf(out, outSize, "%s%s",
                  RunwayNumberText(runway.number),
                  RunwayDesignatorText(runway.designator));
}

const char* ApproachTypeText(FsApproachProcedureType type) {
    switch (type) {
        case FsApproachProcedureType_Gps: return "GPS";
        case FsApproachProcedureType_Vor: return "VOR";
        case FsApproachProcedureType_Ndb: return "NDB";
        case FsApproachProcedureType_Ils: return "ILS";
        case FsApproachProcedureType_Localizer: return "LOC";
        case FsApproachProcedureType_Sdf: return "SDF";
        case FsApproachProcedureType_Lda: return "LDA";
        case FsApproachProcedureType_VorDme: return "VORDME";
        case FsApproachProcedureType_NdbDme: return "NDBDME";
        case FsApproachProcedureType_Rnav: return "RNAV";
        case FsApproachProcedureType_Localizer_Backcourse: return "LOCBC";
        default: return "";
    }
}

void ApproachText(const FsApproachIdentifier& approach, char* out, size_t outSize) {
    if (!out || !outSize) return;
    char runway[8];
    char suffix[3];
    RunwayText(approach.runway, runway, sizeof(runway));
    CopyBounded(suffix, sizeof(suffix), approach.suffix, sizeof(approach.suffix));
    const char* type = ApproachTypeText(approach.type);
    if (!type[0]) {
        out[0] = '\0';
    } else if (suffix[0] && runway[0]) {
        std::snprintf(out, outSize, "%s %s %s", type, suffix, runway);
    } else if (runway[0]) {
        std::snprintf(out, outSize, "%s %s", type, runway);
    } else if (suffix[0]) {
        std::snprintf(out, outSize, "%s %s", type, suffix);
    } else {
        std::snprintf(out, outSize, "%s", type);
    }
}

bool Append(char* out, size_t cap, size_t& used, const char* fmt, ...) {
    if (!out || used >= cap) return false;
    va_list args;
    va_start(args, fmt);
    const int written = std::vsnprintf(out + used, cap - used, fmt, args);
    va_end(args);
    if (written < 0) return false;
    if (static_cast<size_t>(written) >= cap - used) {
        used = cap;
        return false;
    }
    used += static_cast<size_t>(written);
    return true;
}

void FreeRoute(FsPlannedRoute* route) {
    if (!route) return;
    if (route->enrouteLegs) {
        for (int i = 0; i < route->numEnrouteLegs; i++) {
            std::free(route->enrouteLegs[i].name);
        }
        std::free(route->enrouteLegs);
    }
    std::free(route);
}

size_t SerializeRoute(const FsPlannedRoute* route, char* out, size_t cap) {
    if (!route) {
        std::snprintf(out, cap, "MROUTE1|NONE|0|0|0\n");
        return std::strlen(out);
    }

    static char legLines[ROUTE_SIZE];
    size_t legsUsed = 0;
    int writtenLegs = 0;
    bool truncated = false;
    const int totalLegs = route->numEnrouteLegs;

    if (route->enrouteLegs) {
        for (int i = 0; i < route->numEnrouteLegs; i++) {
            const FsEnrouteLeg& leg = route->enrouteLegs[i];
            char fixType[2], region[4], airport[10], ident[10], via[10];
            char refType[2], refRegion[4], refAirport[10], refIdent[10];
            IcaoType(leg.fixIcao, fixType, sizeof(fixType));
            IcaoField(leg.fixIcao.region, sizeof(leg.fixIcao.region), region, sizeof(region));
            IcaoField(leg.fixIcao.airport, sizeof(leg.fixIcao.airport), airport, sizeof(airport));
            IcaoField(leg.fixIcao.ident, sizeof(leg.fixIcao.ident), ident, sizeof(ident));
            CopyBounded(via, sizeof(via), leg.via, sizeof(leg.via));
            IcaoType(leg.pbdReferenceIcao, refType, sizeof(refType));
            IcaoField(leg.pbdReferenceIcao.region, sizeof(leg.pbdReferenceIcao.region),
                      refRegion, sizeof(refRegion));
            IcaoField(leg.pbdReferenceIcao.airport, sizeof(leg.pbdReferenceIcao.airport),
                      refAirport, sizeof(refAirport));
            IcaoField(leg.pbdReferenceIcao.ident, sizeof(leg.pbdReferenceIcao.ident),
                      refIdent, sizeof(refIdent));

            const size_t before = legsUsed;
            // Leave the fixed header generous room inside the same 8 KiB
            // packet: the leg buffer must never be allowed to fill bytes
            // the H line needed, or the final copy could end mid-leg while
            // the packet claims every written leg is whole.
            if (!Append(legLines, sizeof(legLines) - 512, legsUsed,
                        "L|%d|%c|%s|%s|%s|%s|%d|%d|%.8f|%.8f|%c|%s|%s|%s|%.3f|%.3f\n",
                        static_cast<int>(leg.type),
                        fixType[0] ? fixType[0] : ' ', region, airport, ident, via,
                        static_cast<int>(leg.altitude.type), leg.altitude.altitude,
                        leg.lat, leg.lon,
                        refType[0] ? refType[0] : ' ', refRegion, refAirport, refIdent,
                        leg.bearing, leg.distance)) {
                legsUsed = before;
                legLines[legsUsed] = '\0';
                truncated = true;
                break;
            }
            writtenLegs++;
        }
    }
    legLines[legsUsed] = '\0';

    char depType[2], depIdent[16], destType[2], destIdent[16];
    char depRunway[8], arrRunway[8], sid[10], sidTrans[10];
    char star[10], starTrans[10], approach[24], approachTrans[10];
    IcaoType(route->departureAirport, depType, sizeof(depType));
    IcaoField(route->departureAirport.ident, sizeof(route->departureAirport.ident),
              depIdent, sizeof(depIdent));
    IcaoType(route->destinationAirport, destType, sizeof(destType));
    IcaoField(route->destinationAirport.ident, sizeof(route->destinationAirport.ident),
              destIdent, sizeof(destIdent));
    RunwayText(route->departureRunway, depRunway, sizeof(depRunway));
    RunwayText(route->destinationRunway, arrRunway, sizeof(arrRunway));
    CopyBounded(sid, sizeof(sid), route->departure, sizeof(route->departure));
    CopyBounded(sidTrans, sizeof(sidTrans), route->departureTransition,
                sizeof(route->departureTransition));
    CopyBounded(star, sizeof(star), route->arrival, sizeof(route->arrival));
    CopyBounded(starTrans, sizeof(starTrans), route->arrivalTransition,
                sizeof(route->arrivalTransition));
    ApproachText(route->approach, approach, sizeof(approach));
    CopyBounded(approachTrans, sizeof(approachTrans), route->approachTransition,
                sizeof(route->approachTransition));

    size_t used = 0;
    Append(out, cap, used, "MROUTE1|OK|%d|%d|%d\n",
           totalLegs, writtenLegs, truncated ? 1 : 0);
    Append(out, cap, used,
           "H|%s|%s|%s|%s|%s|%s|%s|%s|%s|%s|%s|%s|%d|%d|%d\n",
           depType, depIdent, destType, destIdent, depRunway, sid, sidTrans,
           arrRunway, star, starTrans, approach, approachTrans,
           static_cast<int>(route->cruiseAltitude.type),
           route->cruiseAltitude.altitude, route->isVfr ? 1 : 0);
    Append(out, cap, used, "%s", legLines);
    if (used < cap) out[used] = '\0';
    return used;
}

void PublishRoute(uint32_t seq) {
    if (!gSimConnect) return;
    FsPlannedRoute* route = fsPlannedRouteGetEfbRoute();
    RouteBuffer out{};
    SerializeRoute(route, out.data, sizeof(out.data) - 1);
    FreeRoute(route);
    out.seq = seq;
    SimConnect_SetClientData(
        gSimConnect, AREA_RESPONSE, DEF_RESPONSE,
        SIMCONNECT_CLIENT_DATA_SET_FLAG_DEFAULT, 0, sizeof(out), &out);
}

void HandleCommand(uint32_t seq, const char* raw) {
    if (!raw || !raw[0]) return;
    if (std::strncmp(raw, "ROUTE", 5) == 0) {
        PublishRoute(seq);
    }
}

void CALLBACK Dispatch(SIMCONNECT_RECV* pData, DWORD, void*) {
    if (!pData) return;
    if (pData->dwID != SIMCONNECT_RECV_ID_CLIENT_DATA) return;
    constexpr DWORD kHeaderSize = static_cast<DWORD>(offsetof(SIMCONNECT_RECV_CLIENT_DATA, dwData));
    if (pData->dwSize < kHeaderSize + sizeof(uint32_t)) return;
    auto* msg = reinterpret_cast<SIMCONNECT_RECV_CLIENT_DATA*>(pData);
    if (msg->dwRequestID != REQ_COMMAND) return;
    const DWORD payloadBytes = msg->dwSize - kHeaderSize;
    const size_t dataBytes = payloadBytes > sizeof(uint32_t)
        ? static_cast<size_t>(payloadBytes) - sizeof(uint32_t) : 0;
    const size_t copyLen = dataBytes < COMMAND_TEXT_SIZE - 1
        ? dataBytes : COMMAND_TEXT_SIZE - 1;
    const auto* pkt = reinterpret_cast<const CommandBuffer*>(&msg->dwData);
    char copy[COMMAND_TEXT_SIZE]{};
    if (copyLen > 0) std::memcpy(copy, pkt->data, copyLen);
    copy[copyLen] = '\0';
    HandleCommand(pkt->seq, copy);
}

} // namespace

extern "C" MSFS_CALLBACK void module_init(void) {
    if (FAILED(SimConnect_Open(&gSimConnect, "MeridianATC-Route-WASM", nullptr, 0, 0, 0))) {
        gSimConnect = 0;
        return;
    }
    const bool ok =
        SUCCEEDED(SimConnect_MapClientDataNameToID(gSimConnect, "MeridianATC.RouteCommand", AREA_COMMAND)) &&
        SUCCEEDED(SimConnect_CreateClientData(gSimConnect, AREA_COMMAND, COMMAND_SIZE,
            SIMCONNECT_CREATE_CLIENT_DATA_FLAG_DEFAULT)) &&
        SUCCEEDED(SimConnect_AddToClientDataDefinition(gSimConnect, DEF_COMMAND, 0, COMMAND_SIZE)) &&
        SUCCEEDED(SimConnect_MapClientDataNameToID(gSimConnect, "MeridianATC.Route", AREA_RESPONSE)) &&
        SUCCEEDED(SimConnect_CreateClientData(gSimConnect, AREA_RESPONSE, ROUTE_SIZE,
            SIMCONNECT_CREATE_CLIENT_DATA_FLAG_DEFAULT)) &&
        SUCCEEDED(SimConnect_AddToClientDataDefinition(gSimConnect, DEF_RESPONSE, 0, ROUTE_SIZE)) &&
        SUCCEEDED(SimConnect_RequestClientData(
            gSimConnect, AREA_COMMAND, REQ_COMMAND, DEF_COMMAND,
            SIMCONNECT_CLIENT_DATA_PERIOD_ON_SET, 0, 0, 0, 0));
    if (!ok) {
        SimConnect_Close(gSimConnect);
        gSimConnect = 0;
        return;
    }
    SimConnect_CallDispatch(gSimConnect, Dispatch, nullptr);
    // Sequence zero is not an answer to a command: it is the module's
    // positive presence marker and an initial snapshot of the route area.
    PublishRoute(0);
}

extern "C" MSFS_CALLBACK void module_deinit(void) {
    if (gSimConnect) {
        SimConnect_Close(gSimConnect);
        gSimConnect = 0;
    }
}
