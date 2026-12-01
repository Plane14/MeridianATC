#include <MSFS/MSFS.h>
#include <MSFS/MSFS_WindowsTypes.h>
#include <MSFS/Legacy/gauges.h>
#include <SimConnect.h>

#include <cstdio>
#include <cstdlib>
#include <cstring>

namespace {

constexpr DWORD AREA_COMMAND = 1;
constexpr DWORD AREA_RESPONSE = 2;
constexpr DWORD DEF_COMMAND = 1;
constexpr DWORD DEF_RESPONSE = 2;
constexpr DWORD REQ_COMMAND = 1;
constexpr size_t MSG_SIZE = 1024;

struct WireBuffer {
    char data[MSG_SIZE];
};

HANDLE gSimConnect = 0;

void SendResponse(const char* text) {
    if (!gSimConnect || !text) return;
    WireBuffer out{};
    std::snprintf(out.data, sizeof(out.data), "%s", text);
    SimConnect_SetClientData(
        gSimConnect, AREA_RESPONSE, DEF_RESPONSE,
        SIMCONNECT_CLIENT_DATA_SET_FLAG_DEFAULT, 0, sizeof(out), &out);
}

void HandleCommand(const char* raw) {
    if (!raw || !raw[0]) return;
    if (std::strncmp(raw, "PING", 4) == 0) {
        SendResponse("PONG:0.3.0");
        return;
    }
    if (std::strncmp(raw, "RPN:", 4) == 0) {
        const char* code = raw + 4;
        FLOAT64 fval = 0.0;
        SINT32 ival = 0;
        PCSTRINGZ sval = nullptr;
        BOOL ok = execute_calculator_code(code, &fval, &ival, &sval);
        char reply[256];
        std::snprintf(reply, sizeof(reply), ok ? "OK:%.6f" : "ERR:rpn", fval);
        SendResponse(reply);
        return;
    }
    if (std::strncmp(raw, "COM1_STBY_HZ:", 13) == 0) {
        long hz = std::strtol(raw + 13, nullptr, 10);
        if (hz >= 118000000L && hz <= 136999999L) {
            char code[128];
            std::snprintf(code, sizeof(code), "%ld (>K:COM_STBY_RADIO_SET_HZ)", hz);
            FLOAT64 fval = 0.0;
            execute_calculator_code(code, &fval, nullptr, nullptr);
            SendResponse("OK:COM1_STBY");
        } else {
            SendResponse("ERR:range");
        }
        return;
    }
    if (std::strncmp(raw, "COM2_STBY_HZ:", 13) == 0) {
        long hz = std::strtol(raw + 13, nullptr, 10);
        if (hz >= 118000000L && hz <= 136999999L) {
            char code[128];
            std::snprintf(code, sizeof(code), "%ld (>K:COM2_STBY_RADIO_SET_HZ)", hz);
            FLOAT64 fval = 0.0;
            execute_calculator_code(code, &fval, nullptr, nullptr);
            SendResponse("OK:COM2_STBY");
        } else {
            SendResponse("ERR:range");
        }
        return;
    }
    SendResponse("ERR:unknown");
}

void CALLBACK Dispatch(SIMCONNECT_RECV* pData, DWORD, void*) {
    if (!pData) return;
    if (pData->dwID == SIMCONNECT_RECV_ID_CLIENT_DATA) {
        auto* msg = reinterpret_cast<SIMCONNECT_RECV_CLIENT_DATA*>(pData);
        if (msg->dwRequestID == REQ_COMMAND) {
            auto* buf = reinterpret_cast<const char*>(&msg->dwData);
            char copy[MSG_SIZE]{};
            std::memcpy(copy, buf, MSG_SIZE - 1);
            copy[MSG_SIZE - 1] = '\0';
            HandleCommand(copy);
        }
    }
}

} // namespace

extern "C" MSFS_CALLBACK void module_init(void) {
    if (SUCCEEDED(SimConnect_Open(&gSimConnect, "MeridianATC-WASM", nullptr, 0, 0, 0))) {
        SimConnect_MapClientDataNameToID(gSimConnect, "MeridianATC.Command", AREA_COMMAND);
        SimConnect_CreateClientData(gSimConnect, AREA_COMMAND, MSG_SIZE,
            SIMCONNECT_CREATE_CLIENT_DATA_FLAG_DEFAULT);
        SimConnect_AddToClientDataDefinition(gSimConnect, DEF_COMMAND, 0, MSG_SIZE);

        SimConnect_MapClientDataNameToID(gSimConnect, "MeridianATC.Response", AREA_RESPONSE);
        SimConnect_CreateClientData(gSimConnect, AREA_RESPONSE, MSG_SIZE,
            SIMCONNECT_CREATE_CLIENT_DATA_FLAG_DEFAULT);
        SimConnect_AddToClientDataDefinition(gSimConnect, DEF_RESPONSE, 0, MSG_SIZE);

        SimConnect_RequestClientData(
            gSimConnect, AREA_COMMAND, REQ_COMMAND, DEF_COMMAND,
            SIMCONNECT_CLIENT_DATA_PERIOD_ON_SET,
            SIMCONNECT_CLIENT_DATA_REQUEST_FLAG_CHANGED, 0, 0, 0);
        SimConnect_CallDispatch(gSimConnect, Dispatch, nullptr);
        SendResponse("READY:0.3.0");
    }
}

extern "C" MSFS_CALLBACK void module_deinit(void) {
    if (gSimConnect) {
        SimConnect_Close(gSimConnect);
        gSimConnect = 0;
    }
}
