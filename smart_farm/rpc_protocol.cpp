#include "rpc_protocol.h"

#include <cctype>
#include <cmath>
#include <cstdarg>
#include <cstdlib>
#include <cstdio>
#include <cstring>

namespace {

void copyTruncated(char* dst, size_t dst_cap, const char* src) {
    if (!dst || dst_cap == 0) {
        return;
    }
    if (!src) {
        dst[0] = '\0';
        return;
    }
    std::strncpy(dst, src, dst_cap - 1);
    dst[dst_cap - 1] = '\0';
}

const char* boolStr(bool v) {
    return v ? "true" : "false";
}

float cleanFloat(float v, float fallback = 0.0f) {
    if (!std::isfinite(v)) {
        return fallback;
    }
    if (v > -0.005f && v < 0.005f) {
        return 0.0f;
    }
    return v;
}

bool appendFmt(char* buf, size_t buf_len, size_t* pos, const char* fmt, ...) {
    if (!buf || !pos || *pos >= buf_len) {
        return false;
    }
    va_list args;
    va_start(args, fmt);
    int written = std::vsnprintf(buf + *pos, buf_len - *pos, fmt, args);
    va_end(args);
    if (written < 0) {
        return false;
    }
    size_t uwritten = static_cast<size_t>(written);
    if (*pos + uwritten >= buf_len) {
        return false;
    }
    *pos += uwritten;
    return true;
}

const char* skipWs(const char* p) {
    while (p && (*p == ' ' || *p == '\t' || *p == '\n' || *p == '\r')) {
        ++p;
    }
    return p;
}

bool parseJsonString(const char* p, char* out, size_t out_cap, const char** next) {
    if (!p || *p != '"') {
        return false;
    }
    ++p;
    size_t idx = 0;
    while (*p != '\0') {
        char c = *p++;
        if (c == '"') {
            if (out && out_cap > 0) {
                out[idx] = '\0';
            }
            if (next) {
                *next = p;
            }
            return true;
        }
        if (c == '\\') {
            char esc = *p++;
            if (esc == '\0') {
                return false;
            }
            switch (esc) {
                case '"': c = '"'; break;
                case '\\': c = '\\'; break;
                case '/': c = '/'; break;
                case 'b': c = '\b'; break;
                case 'f': c = '\f'; break;
                case 'n': c = '\n'; break;
                case 'r': c = '\r'; break;
                case 't': c = '\t'; break;
                default: c = esc; break;
            }
        }
        if (out && out_cap > 0 && idx + 1 < out_cap) {
            out[idx++] = c;
        }
    }
    return false;
}

bool parseJsonBool(const char* p, bool* out, const char** next) {
    if (!p || !out) {
        return false;
    }
    if (std::strncmp(p, "true", 4) == 0) {
        *out = true;
        if (next) *next = p + 4;
        return true;
    }
    if (std::strncmp(p, "false", 5) == 0) {
        *out = false;
        if (next) *next = p + 5;
        return true;
    }
    return false;
}

bool parseJsonNumber(const char* p, float* out, const char** next) {
    if (!p || !out) {
        return false;
    }
    if (*p != '-' && !std::isdigit(static_cast<unsigned char>(*p))) {
        return false;
    }
    char* end = nullptr;
    float v = std::strtof(p, &end);
    if (end == p || !std::isfinite(v)) {
        return false;
    }
    *out = v;
    if (next) {
        *next = end;
    }
    return true;
}

bool skipJsonValue(const char* p, const char** next, int depth);

bool skipJsonContainer(const char* p, char open_ch, char close_ch, const char** next, int depth) {
    if (depth > 16 || !p || *p != open_ch) {
        return false;
    }
    ++p;
    p = skipWs(p);
    if (*p == close_ch) {
        if (next) *next = p + 1;
        return true;
    }
    while (*p != '\0') {
        if (open_ch == '{') {
            char key[8];
            if (!parseJsonString(p, key, sizeof(key), &p)) {
                return false;
            }
            p = skipWs(p);
            if (*p != ':') {
                return false;
            }
            p = skipWs(p + 1);
        }
        if (!skipJsonValue(p, &p, depth + 1)) {
            return false;
        }
        p = skipWs(p);
        if (*p == ',') {
            p = skipWs(p + 1);
            continue;
        }
        if (*p == close_ch) {
            if (next) *next = p + 1;
            return true;
        }
        return false;
    }
    return false;
}

bool skipJsonValue(const char* p, const char** next, int depth) {
    if (depth > 16 || !p) {
        return false;
    }
    p = skipWs(p);
    if (*p == '"') {
        return parseJsonString(p, nullptr, 0, next);
    }
    if (*p == '{') {
        return skipJsonContainer(p, '{', '}', next, depth);
    }
    if (*p == '[') {
        return skipJsonContainer(p, '[', ']', next, depth);
    }
    if (std::strncmp(p, "true", 4) == 0) {
        if (next) *next = p + 4;
        return true;
    }
    if (std::strncmp(p, "false", 5) == 0) {
        if (next) *next = p + 5;
        return true;
    }
    if (std::strncmp(p, "null", 4) == 0) {
        if (next) *next = p + 4;
        return true;
    }
    float dummy = 0.0f;
    return parseJsonNumber(p, &dummy, next);
}

RpcActionType mapFunctionType(const char* fn) {
    if (std::strcmp(fn, "noop") == 0) return RPC_NOOP;
    if (std::strcmp(fn, "set_output") == 0) return RPC_SET_OUTPUT;
    if (std::strcmp(fn, "alert") == 0) return RPC_ALERT;
    if (std::strcmp(fn, "pong") == 0) return RPC_PONG;
    return RPC_UNKNOWN;
}

}  // namespace

size_t buildTickRequestJson(
    const SensorSnapshot& sensors,
    const ActuatorOutputs& outputs,
    const FarmStatusMeta& meta,
    char* buf,
    size_t buf_len
) {
    if (!buf || buf_len == 0) {
        return 0;
    }
    buf[0] = '\0';
    size_t pos = 0;

    if (!appendFmt(buf, buf_len, &pos, "{\"function\":\"tick\",\"kwargs\":{")) {
        buf[0] = '\0';
        return 0;
    }

    // Brain._record_climate exige temperature_c ET humidity_pct ensemble (0 <= hum <= 100).
    // Si la lecture DHT11 est invalide, on omet les deux cles pour ne pas faire echouer le tick.
    bool include_dht = sensors.dht_valid &&
                       std::isfinite(sensors.temperature_c) &&
                       std::isfinite(sensors.humidity_pct) &&
                       sensors.humidity_pct >= 0.0f &&
                       sensors.humidity_pct <= 100.0f;
    if (include_dht) {
        if (!appendFmt(
                buf,
                buf_len,
                &pos,
                "\"temperature_c\":%.2f,\"humidity_pct\":%.1f,",
                cleanFloat(sensors.temperature_c),
                cleanFloat(sensors.humidity_pct)
            )) {
            buf[0] = '\0';
            return 0;
        }
    }

    if (!appendFmt(
            buf,
            buf_len,
            &pos,
            "\"soil_humidity_pct\":%.1f,"
            "\"water_level_pct\":%.1f,"
            "\"light_raw\":%d,"
            "\"light_pct\":%.1f,"
            "\"rain_raw\":%d,"
            "\"raining\":%s,"
            "\"distance_cm\":%d,"
            "\"pir_motion\":%s,"
            "\"night_mode\":%s,"
            "\"water_low\":%s,"
            "\"alarm_armed\":%s,"
            "\"irrigation_count\":%lu,"
            "\"components\":{"
            "\"alarme\":%s,"
            "\"pompe\":%s,"
            "\"led\":%s,"
            "\"ventilateur\":%s,"
            "\"porte\":%s"
            "}}}",
            cleanFloat(sensors.soil_pct),
            cleanFloat(sensors.water_pct),
            sensors.light_raw,
            cleanFloat(sensors.light_pct),
            sensors.rain_raw,
            boolStr(sensors.raining),
            sensors.distance_cm,
            boolStr(sensors.pir_confirmed),
            boolStr(meta.night_mode),
            boolStr(meta.water_low),
            boolStr(meta.alarm_armed),
            static_cast<unsigned long>(meta.irrigation_count),
            boolStr(outputs.alarme),
            boolStr(outputs.pompe),
            boolStr(outputs.led),
            boolStr(outputs.ventilateur),
            boolStr(outputs.porte)
        )) {
        buf[0] = '\0';
        return 0;
    }

    return pos;
}

bool parseRpcResponseJson(const char* json, RpcResponse* out) {
    if (!json || !out) {
        return false;
    }
    *out = RpcResponse{};

    const char* p = skipWs(json);
    if (*p != '{') {
        return false;
    }
    p = skipWs(p + 1);

    bool saw_status = false;
    bool saw_function = false;
    bool has_temp = false;
    bool has_hum = false;

    if (*p == '}') {
        return false;
    }

    while (*p != '\0') {
        char key[32] = {0};
        if (!parseJsonString(p, key, sizeof(key), &p)) {
            return false;
        }
        p = skipWs(p);
        if (*p != ':') {
            return false;
        }
        p = skipWs(p + 1);

        if (std::strcmp(key, "status") == 0) {
            char status_val[16] = {0};
            if (!parseJsonString(p, status_val, sizeof(status_val), &p)) {
                return false;
            }
            out->status_ok = (std::strcmp(status_val, "ok") == 0);
            saw_status = true;
        } else if (std::strcmp(key, "function") == 0) {
            if (!parseJsonString(p, out->function_name, sizeof(out->function_name), &p)) {
                return false;
            }
            out->type = mapFunctionType(out->function_name);
            saw_function = true;
        } else if (std::strcmp(key, "kwargs") == 0) {
            if (*p == '{') {
                p = skipWs(p + 1);
                if (*p != '}') {
                    while (*p != '\0') {
                        char kkey[32] = {0};
                        if (!parseJsonString(p, kkey, sizeof(kkey), &p)) {
                            return false;
                        }
                        p = skipWs(p);
                        if (*p != ':') {
                            return false;
                        }
                        p = skipWs(p + 1);

                        if (std::strcmp(kkey, "name") == 0) {
                            if (!parseJsonString(p, out->name, sizeof(out->name), &p)) {
                                return false;
                            }
                        } else if (std::strcmp(kkey, "on") == 0) {
                            bool on_val = false;
                            if (!parseJsonBool(p, &on_val, &p)) {
                                return false;
                            }
                            out->has_on = true;
                            out->on = on_val;
                        } else if (std::strcmp(kkey, "reason") == 0) {
                            if (!parseJsonString(p, out->reason, sizeof(out->reason), &p)) {
                                return false;
                            }
                        } else if (std::strcmp(kkey, "detail") == 0) {
                            if (!parseJsonString(p, out->detail, sizeof(out->detail), &p)) {
                                return false;
                            }
                        } else if (std::strcmp(kkey, "cycle_date") == 0) {
                            if (!parseJsonString(p, out->cycle_date, sizeof(out->cycle_date), &p)) {
                                return false;
                            }
                        } else if (std::strcmp(kkey, "temperature_night_c") == 0) {
                            if (!parseJsonNumber(p, &out->temperature_night_c, &p)) {
                                return false;
                            }
                            has_temp = true;
                        } else if (std::strcmp(kkey, "humidity_night_pct") == 0) {
                            if (!parseJsonNumber(p, &out->humidity_night_pct, &p)) {
                                return false;
                            }
                            has_hum = true;
                        } else {
                            if (!skipJsonValue(p, &p, 1)) {
                                return false;
                            }
                        }

                        p = skipWs(p);
                        if (*p == ',') {
                            p = skipWs(p + 1);
                            continue;
                        }
                        if (*p == '}') {
                            break;
                        }
                        return false;
                    }
                }
                ++p;  // passe '}' de kwargs
            } else if (std::strncmp(p, "null", 4) == 0) {
                p += 4;
            } else {
                return false;
            }
        } else {
            if (!skipJsonValue(p, &p, 0)) {
                return false;
            }
        }

        p = skipWs(p);
        if (*p == ',') {
            p = skipWs(p + 1);
            continue;
        }
        if (*p == '}') {
            p = skipWs(p + 1);
            break;
        }
        return false;
    }

    if (*p != '\0') {
        return false;
    }
    if (!saw_status || !saw_function) {
        return false;
    }
    out->has_forecast = (has_temp && has_hum);
    if (out->type == RPC_ALERT && out->name[0] == '\0') {
        copyTruncated(out->name, sizeof(out->name), "alarme");
    }
    return true;
}
