#include <MSFS/MSFS.h>
#include <MSFS/MSFS_WindowsTypes.h>
#include <MSFS/Legacy/gauges.h>
#include <SimConnect.h>

#include <cmath>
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
constexpr size_t MSG_SIZE = 1024;
constexpr size_t TEXT_SIZE = MSG_SIZE - sizeof(uint32_t);
constexpr const char* WASM_VERSION = "0.5.1";

#pragma pack(push, 1)
struct WireBuffer {
    uint32_t seq;
    char data[TEXT_SIZE];
};
#pragma pack(pop)
static_assert(sizeof(WireBuffer) == MSG_SIZE, "WireBuffer must equal MSG_SIZE");

HANDLE gSimConnect = 0;

void SendResponse(uint32_t seq, const char* text) {
    if (!gSimConnect || !text) return;
    WireBuffer out{};
    out.seq = seq;
    std::snprintf(out.data, sizeof(out.data), "%s", text);
    SimConnect_SetClientData(
        gSimConnect, AREA_RESPONSE, DEF_RESPONSE,
        SIMCONNECT_CLIENT_DATA_SET_FLAG_DEFAULT, 0, sizeof(out), &out);
}

void HandleComStandby(uint32_t seq, const char* rawHz, int radio) {
    char* end = nullptr;
    long hz = std::strtol(rawHz, &end, 10);
    if (end == rawHz || hz < 118000000L || hz > 136999999L) {
        SendResponse(seq, "ERR:range");
        return;
    }
    const char* hzEvent = (radio == 1) ? "COM_STBY_RADIO_SET_HZ" : "COM2_STBY_RADIO_SET_HZ";
    const char* readExpr = (radio == 1)
        ? "(A:COM STANDBY FREQUENCY:1, Hz)"
        : "(A:COM STANDBY FREQUENCY:2, Hz)";
    char code[128];
    std::snprintf(code, sizeof(code), "%ld (>K:%s)", hz, hzEvent);
    FLOAT64 fval = 0.0;
    BOOL ok = execute_calculator_code(code, &fval, nullptr, nullptr);
    if (!ok) {
        SendResponse(seq, "ERR:rpn");
        return;
    }
    FLOAT64 readback = 0.0;
    BOOL readOk = execute_calculator_code(readExpr, &readback, nullptr, nullptr);
    if (!readOk || std::fabs(readback - static_cast<double>(hz)) > 2000.0) {
        // Optional 25 kHz BCD fallback for aircraft that ignore *_SET_HZ.
        if ((hz % 25000L) == 0) {
            // COM_STBY_RADIO_SET takes the frequency as a five-digit BCD
            // value in units of 10 kHz: 118.50 MHz -> 11850 -> 0x11850.
            long ten_khz = hz / 10000L;
            long d1 = (ten_khz / 10000L) % 10L;
            long d2 = (ten_khz / 1000L) % 10L;
            long d3 = (ten_khz / 100L) % 10L;
            long d4 = (ten_khz / 10L) % 10L;
            long d5 = ten_khz % 10L;
            long bcd = (d1 << 16) | (d2 << 12) | (d3 << 8) | (d4 << 4) | d5;
            const char* bcdEvent = (radio == 1) ? "COM_STBY_RADIO_SET" : "COM2_STBY_RADIO_SET";
            std::snprintf(code, sizeof(code), "%ld (>K:%s)", bcd, bcdEvent);
            execute_calculator_code(code, &fval, nullptr, nullptr);
            readOk = execute_calculator_code(readExpr, &readback, nullptr, nullptr);
        }
    }
    char reply[96];
    if (readOk && std::fabs(readback - static_cast<double>(hz)) <= 2000.0) {
        std::snprintf(reply, sizeof(reply), "OK:%.0f", readback);
    } else {
        std::snprintf(reply, sizeof(reply), "ERR:readback:%.0f", readback);
    }
    SendResponse(seq, reply);
}

void HandleCommand(uint32_t seq, const char* raw) {
    if (!raw || !raw[0]) return;
    if (std::strncmp(raw, "PING", 4) == 0) {
        char reply[64];
        std::snprintf(reply, sizeof(reply), "PONG:%s", WASM_VERSION);
        SendResponse(seq, reply);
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
        SendResponse(seq, reply);
        return;
    }
    if (std::strncmp(raw, "COM1_STBY_HZ:", 13) == 0) {
        HandleComStandby(seq, raw + 13, 1);
        return;
    }
    if (std::strncmp(raw, "COM2_STBY_HZ:", 13) == 0) {
        HandleComStandby(seq, raw + 13, 2);
        return;
    }
    SendResponse(seq, "ERR:unknown");
}

void CALLBACK Dispatch(SIMCONNECT_RECV* pData, DWORD, void*) {
    if (!pData) return;
    if (pData->dwID == SIMCONNECT_RECV_ID_CLIENT_DATA) {
        constexpr DWORD kHeaderSize = static_cast<DWORD>(offsetof(SIMCONNECT_RECV_CLIENT_DATA, dwData));
        if (pData->dwSize < kHeaderSize + sizeof(uint32_t)) return;
        auto* msg = reinterpret_cast<SIMCONNECT_RECV_CLIENT_DATA*>(pData);
        if (msg->dwRequestID == REQ_COMMAND) {
            const DWORD payloadBytes = msg->dwSize - kHeaderSize;
            const size_t dataBytes = (payloadBytes > sizeof(uint32_t))
                ? (static_cast<size_t>(payloadBytes) - sizeof(uint32_t))
                : 0;
            const size_t copyLen = (dataBytes < TEXT_SIZE - 1) ? dataBytes : (TEXT_SIZE - 1);
            const auto* pkt = reinterpret_cast<const WireBuffer*>(&msg->dwData);
            char copy[TEXT_SIZE]{};
            if (copyLen > 0) std::memcpy(copy, pkt->data, copyLen);
            copy[copyLen] = '\0';
            HandleCommand(pkt->seq, copy);
        }
    }
}

} // namespace

extern "C" MSFS_CALLBACK void module_init(void) {
    if (FAILED(SimConnect_Open(&gSimConnect, "MeridianATC-WASM", nullptr, 0, 0, 0))) {
        gSimConnect = 0;
        return;
    }
    const bool ok =
        SUCCEEDED(SimConnect_MapClientDataNameToID(gSimConnect, "MeridianATC.Command", AREA_COMMAND)) &&
        SUCCEEDED(SimConnect_CreateClientData(gSimConnect, AREA_COMMAND, MSG_SIZE,
            SIMCONNECT_CREATE_CLIENT_DATA_FLAG_DEFAULT)) &&
        SUCCEEDED(SimConnect_AddToClientDataDefinition(gSimConnect, DEF_COMMAND, 0, MSG_SIZE)) &&
        SUCCEEDED(SimConnect_MapClientDataNameToID(gSimConnect, "MeridianATC.Response", AREA_RESPONSE)) &&
        SUCCEEDED(SimConnect_CreateClientData(gSimConnect, AREA_RESPONSE, MSG_SIZE,
            SIMCONNECT_CREATE_CLIENT_DATA_FLAG_DEFAULT)) &&
        SUCCEEDED(SimConnect_AddToClientDataDefinition(gSimConnect, DEF_RESPONSE, 0, MSG_SIZE)) &&
        // PERIOD_ON_SET without FLAG_CHANGED + monotonic seq ensures identical repeated commands never drop.
        SUCCEEDED(SimConnect_RequestClientData(
            gSimConnect, AREA_COMMAND, REQ_COMMAND, DEF_COMMAND,
            SIMCONNECT_CLIENT_DATA_PERIOD_ON_SET, 0, 0, 0, 0));
    if (!ok) {
        SimConnect_Close(gSimConnect);
        gSimConnect = 0;
        return;
    }
    SimConnect_CallDispatch(gSimConnect, Dispatch, nullptr);
    char ready[64];
    std::snprintf(ready, sizeof(ready), "READY:%s", WASM_VERSION);
    SendResponse(0, ready);
}

extern "C" MSFS_CALLBACK void module_deinit(void) {
    if (gSimConnect) {
        SimConnect_Close(gSimConnect);
        gSimConnect = 0;
    }
}
