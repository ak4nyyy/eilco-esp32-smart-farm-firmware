#pragma once

#include "farm_logic.h"

#include <cstddef>
#include <cstdint>

enum RpcActionType : uint8_t {
    RPC_NOOP = 0,
    RPC_SET_OUTPUT = 1,
    RPC_ALERT = 2,
    RPC_PONG = 3,
    RPC_UNKNOWN = 4
};

struct RpcResponse {
    bool status_ok = false;
    RpcActionType type = RPC_UNKNOWN;
    char function_name[24] = {0};
    char name[24] = {0};
    bool has_on = false;
    bool on = false;
    char reason[32] = {0};
    char detail[64] = {0};
    bool has_forecast = false;
    float temperature_night_c = 0.0f;
    float humidity_night_pct = 0.0f;
    char cycle_date[16] = {0};
};

// Construit le JSON {"function":"tick","kwargs":{...,"components":{...}}}
// conforme à src/brain/service.py. Retourne la longueur écrite ou 0 si troncature.
size_t buildTickRequestJson(
    const SensorSnapshot& sensors,
    const ActuatorOutputs& outputs,
    const FarmStatusMeta& meta,
    char* buf,
    size_t buf_len
);

// Parse une réponse JSON retournée par POST /rpc.
bool parseRpcResponseJson(const char* json, RpcResponse* out);
