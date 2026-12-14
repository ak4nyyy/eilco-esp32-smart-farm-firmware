#include "farm_logic.h"
#include "rpc_protocol.h"

#include <algorithm>
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <cstring>

namespace {

float sanitizeFloat(float v, float fallback) {
    return std::isfinite(v) ? v : fallback;
}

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
        *pos = buf_len - 1;
        buf[buf_len - 1] = '\0';
        return false;
    }
    *pos += uwritten;
    return true;
}

}  // namespace

void SoilRollingFilter::reset() {
    std::memset(samples_, 0, sizeof(samples_));
    head_ = 0;
    count_ = 0;
    window_ = 10;
}

void SoilRollingFilter::add(int raw, int window_size) {
    int clamped_window = std::max(1, std::min(window_size, kMaxCapacity));
    if (clamped_window != window_) {
        window_ = clamped_window;
        if (count_ > window_) {
            count_ = window_;
        }
        if (head_ >= window_) {
            head_ %= window_;
        }
    }
    samples_[head_] = raw;
    head_ = (head_ + 1) % window_;
    if (count_ < window_) {
        ++count_;
    }
}

float SoilRollingFilter::averageRaw() const {
    if (count_ <= 0) {
        return 0.0f;
    }
    long sum = 0;
    for (int i = 0; i < count_; ++i) {
        sum += samples_[i];
    }
    return static_cast<float>(sum) / static_cast<float>(count_);
}

float SoilRollingFilter::percent(int raw_dry, int raw_wet) const {
    if (count_ <= 0 || raw_dry == raw_wet) {
        return 0.0f;
    }
    float avg = averageRaw();
    float pct = 100.0f * (avg - static_cast<float>(raw_dry)) /
                static_cast<float>(raw_wet - raw_dry);
    return std::max(0.0f, std::min(100.0f, pct));
}

const char* eventTypeName(EventType type) {
    switch (type) {
        case EVT_BOOT: return "BOOT";
        case EVT_NIGHT_START: return "NIGHT_START";
        case EVT_NIGHT_END: return "NIGHT_END";
        case EVT_IRRIGATION_START: return "IRRIGATION_START";
        case EVT_IRRIGATION_STOP: return "IRRIGATION_STOP";
        case EVT_WATER_LOW: return "WATER_LOW";
        case EVT_WATER_RESTORED: return "WATER_RESTORED";
        case EVT_PUMP_SAFETY_CUTOFF: return "PUMP_SAFETY_60S";
        case EVT_FAN_ON: return "FAN_ON";
        case EVT_FAN_OFF: return "FAN_OFF";
        case EVT_FAN_SAFETY_CUTOFF: return "FAN_SAFETY_CUTOFF";
        case EVT_RAIN_START: return "RAIN_START";
        case EVT_RAIN_STOP: return "RAIN_STOP";
        case EVT_TEMP_ANOMALY: return "TEMP_ANOMALY";
        case EVT_DHT_ERROR: return "DHT_ERROR";
        case EVT_INTRUSION_PIR: return "INTRUSION_PIR";
        case EVT_INTRUSION_SERVER: return "INTRUSION_SERVER";
        case EVT_ALARM_CLEARED: return "ALARM_CLEARED";
        case EVT_ALARM_ACK: return "ALARM_ACK";
        case EVT_ALARM_ARMED: return "ALARM_ARMED";
        case EVT_ALARM_DISARMED: return "ALARM_DISARMED";
        case EVT_DOOR_OPEN: return "DOOR_OPEN";
        case EVT_DOOR_CLOSE: return "DOOR_CLOSE";
        case EVT_RPC_SET_OUTPUT: return "RPC_SET_OUTPUT";
        case EVT_RPC_ERROR: return "RPC_ERROR";
    }
    return "UNKNOWN";
}

void EventRingBuffer::clear() {
    head_ = 0;
    count_ = 0;
}

void EventRingBuffer::push(
    int64_t epoch_s,
    uint32_t uptime_ms,
    EventType type,
    float value,
    const char* detail
) {
    FarmEvent evt;
    evt.epoch_s = epoch_s;
    evt.uptime_ms = uptime_ms;
    evt.type = type;
    evt.value = sanitizeFloat(value, 0.0f);
    copyTruncated(evt.detail, sizeof(evt.detail), detail);

    items_[head_] = evt;
    head_ = (head_ + 1) % kCapacity;
    if (count_ < kCapacity) {
        ++count_;
    }
}

bool EventRingBuffer::getNewest(size_t index, FarmEvent* out) const {
    if (!out || index >= count_) {
        return false;
    }
    size_t pos = (head_ + kCapacity - 1 - index) % kCapacity;
    *out = items_[pos];
    return true;
}

bool EventRingBuffer::getOldest(size_t index, FarmEvent* out) const {
    if (!out || index >= count_) {
        return false;
    }
    size_t oldest = (count_ < kCapacity) ? 0 : head_;
    size_t pos = (oldest + index) % kCapacity;
    *out = items_[pos];
    return true;
}

void NightReportStats::reset(int64_t epoch_s) {
    active = true;
    has_climate_samples = false;
    has_soil_water_samples = false;
    started_epoch_s = epoch_s;
    ended_epoch_s = 0;
    min_temp_c = 0.0f;
    max_temp_c = 0.0f;
    min_hum_pct = 0.0f;
    max_hum_pct = 0.0f;
    min_soil_pct = 100.0f;
    min_water_pct = 100.0f;
    irrigation_count = 0;
    pir_intrusions = 0;
    server_alerts = 0;
    pump_safety_cutoffs = 0;
    temp_anomalies = 0;
}

void NightReportStats::recordClimate(float temp_c, float hum_pct) {
    if (!std::isfinite(temp_c) || !std::isfinite(hum_pct)) {
        return;
    }
    if (!has_climate_samples) {
        has_climate_samples = true;
        min_temp_c = temp_c;
        max_temp_c = temp_c;
        min_hum_pct = hum_pct;
        max_hum_pct = hum_pct;
        return;
    }
    min_temp_c = std::min(min_temp_c, temp_c);
    max_temp_c = std::max(max_temp_c, temp_c);
    min_hum_pct = std::min(min_hum_pct, hum_pct);
    max_hum_pct = std::max(max_hum_pct, hum_pct);
}

void NightReportStats::recordSoilAndWater(float soil_pct, float water_pct) {
    if (!std::isfinite(soil_pct) || !std::isfinite(water_pct)) {
        return;
    }
    if (!has_soil_water_samples) {
        has_soil_water_samples = true;
        min_soil_pct = soil_pct;
        min_water_pct = water_pct;
        return;
    }
    min_soil_pct = std::min(min_soil_pct, soil_pct);
    min_water_pct = std::min(min_water_pct, water_pct);
}

size_t NightReportStats::formatNightReport(
    char* buf,
    size_t buf_len,
    const NightForecast& forecast
) const {
    if (!buf || buf_len == 0) {
        return 0;
    }
    buf[0] = '\0';
    size_t pos = 0;

    appendFmt(buf, buf_len, &pos, "Rapport nocturne (%s)\n", active ? "en cours" : "termine");
    if (has_climate_samples) {
        appendFmt(
            buf,
            buf_len,
            &pos,
            "- Air T: %.1f..%.1f C | HR: %.0f..%.0f %%\n",
            min_temp_c,
            max_temp_c,
            min_hum_pct,
            max_hum_pct
        );
    } else {
        appendFmt(buf, buf_len, &pos, "- Air T/HR: aucune mesure valide\n");
    }

    if (has_soil_water_samples) {
        appendFmt(
            buf,
            buf_len,
            &pos,
            "- Sol min: %.0f %% | Eau min: %.0f %%\n",
            min_soil_pct,
            min_water_pct
        );
    }

    appendFmt(
        buf,
        buf_len,
        &pos,
        "- Arrosages: %lu (coupures 60s: %lu)\n"
        "- Intrusions PIR: %lu | Alertes serveur: %lu | Anomalies T: %lu",
        static_cast<unsigned long>(irrigation_count),
        static_cast<unsigned long>(pump_safety_cutoffs),
        static_cast<unsigned long>(pir_intrusions),
        static_cast<unsigned long>(server_alerts),
        static_cast<unsigned long>(temp_anomalies)
    );

    if (forecast.valid) {
        appendFmt(
            buf,
            buf_len,
            &pos,
            "\n- Prevision serveur (%s): T~%.1f C, HR~%.0f %%",
            forecast.cycle_date[0] ? forecast.cycle_date : "nuit",
            forecast.temperature_night_c,
            forecast.humidity_night_pct
        );
    }
    return pos;
}

float FarmController::mapPercentClamped(int raw, int raw_min, int raw_max) {
    if (raw_min == raw_max) {
        return 0.0f;
    }
    float pct = 100.0f * static_cast<float>(raw - raw_min) /
                static_cast<float>(raw_max - raw_min);
    return std::max(0.0f, std::min(100.0f, pct));
}

void FarmController::init(const FarmConfig& cfg, uint32_t now_ms, int64_t epoch_s) {
    cfg_ = cfg;
    soil_filter_.reset();
    sensors_ = SensorSnapshot{};
    outputs_ = ActuatorOutputs{};
    events_.clear();
    night_report_.reset(epoch_s);
    night_report_.active = false;
    forecast_ = NightForecast{};

    boot_ms_ = now_ms;
    last_server_online_ms_ = now_ms;
    has_sensor_data_ = false;
    first_sensor_update_ = true;

    night_mode_ = false;
    water_low_ = false;
    water_low_muted_ = false;
    raining_ = false;
    temp_anomaly_ = false;
    dht_error_logged_ = false;

    pir_high_tracking_ = false;
    pir_high_since_ms_ = 0;

    alarm_armed_ = true;
    local_pir_alarm_ = false;
    remote_server_alarm_ = false;
    local_alarm_last_motion_ms_ = 0;
    remote_alarm_started_ms_ = 0;
    silence_cooldown_active_ = false;
    silence_cooldown_start_ms_ = 0;
    sound_mode_ = SOUND_NONE;
    alarm_reason_[0] = '\0';

    pump_started_ms_ = 0;
    pump_cooldown_active_ = false;
    pump_cooldown_start_ms_ = 0;
    fan_started_ms_ = 0;
    fan_cooldown_active_ = false;
    fan_cooldown_start_ms_ = 0;

    feeder_hold_active_ = false;
    feeder_last_trigger_ms_ = 0;

    pump_override_active_ = false;
    pump_override_target_ = false;
    led_override_active_ = false;
    led_override_target_ = false;
    fan_override_active_ = false;
    fan_override_target_ = false;
    door_override_active_ = false;
    door_override_target_ = false;

    irrigation_count_total_ = 0;
    pump_safety_cutoffs_total_ = 0;
    pending_pir_alert_ = false;
    telegram_pir_sent_once_ = false;
    last_telegram_pir_ms_ = 0;
    pending_water_low_alert_ = false;
    pending_night_report_ = false;

    events_.push(epoch_s, now_ms, EVT_BOOT, 0.0f, "init");
}

void FarmController::updateSensors(const SensorSnapshot& raw, uint32_t now_ms, int64_t epoch_s) {
    sensors_.dht_error_count = raw.dht_error_count;
    bool valid_dht = raw.dht_valid &&
                     std::isfinite(raw.temperature_c) &&
                     std::isfinite(raw.humidity_pct) &&
                     raw.humidity_pct >= 0.0f &&
                     raw.humidity_pct <= 100.0f;
    sensors_.dht_valid = valid_dht;
    if (valid_dht) {
        sensors_.temperature_c = raw.temperature_c;
        sensors_.humidity_pct = raw.humidity_pct;
        dht_error_logged_ = false;
    } else if (raw.dht_error_count >= cfg_.dht_max_consecutive_errors && !dht_error_logged_) {
        dht_error_logged_ = true;
        events_.push(
            epoch_s,
            now_ms,
            EVT_DHT_ERROR,
            static_cast<float>(raw.dht_error_count),
            "dht11_echec"
        );
    }

    sensors_.soil_raw = raw.soil_raw;
    soil_filter_.add(raw.soil_raw, cfg_.soil_avg_samples);
    sensors_.soil_pct = soil_filter_.percent(cfg_.soil_raw_dry, cfg_.soil_raw_wet);

    sensors_.water_raw = raw.water_raw;
    sensors_.water_pct = mapPercentClamped(raw.water_raw, cfg_.water_raw_empty, cfg_.water_raw_full);

    sensors_.light_raw = raw.light_raw;
    sensors_.light_pct = mapPercentClamped(raw.light_raw, 0, 4095);

    sensors_.rain_raw = raw.rain_raw;
    sensors_.distance_cm = raw.distance_cm;
    sensors_.pir_raw = raw.pir_raw;

    // Hystérésis niveau d'eau (SEUIL_BAS < 20 % / SEUIL_HAUT >= 35 %)
    if (!water_low_ && sensors_.water_pct < cfg_.water_level_low_pct) {
        water_low_ = true;
        water_low_muted_ = false;
        pending_water_low_alert_ = true;
        events_.push(epoch_s, now_ms, EVT_WATER_LOW, sensors_.water_pct, "reservoir_bas");
    } else if (water_low_ && sensors_.water_pct >= cfg_.water_level_high_pct) {
        water_low_ = false;
        water_low_muted_ = false;
        events_.push(epoch_s, now_ms, EVT_WATER_RESTORED, sensors_.water_pct, "reservoir_ok");
    }

    // Hystérésis pluie
    if (!raining_ && raw.rain_raw >= cfg_.rain_start_raw) {
        raining_ = true;
        events_.push(epoch_s, now_ms, EVT_RAIN_START, static_cast<float>(raw.rain_raw), "pluie");
    } else if (raining_ && raw.rain_raw <= cfg_.rain_stop_raw) {
        raining_ = false;
        events_.push(epoch_s, now_ms, EVT_RAIN_STOP, static_cast<float>(raw.rain_raw), "sec");
    }
    sensors_.raining = raining_;

    // Hystérésis mode jour / nuit
    if (first_sensor_update_) {
        first_sensor_update_ = false;
        if (raw.light_raw <= cfg_.light_night_enter_raw) {
            night_mode_ = true;
            night_report_.reset(epoch_s);
            events_.push(epoch_s, now_ms, EVT_NIGHT_START, static_cast<float>(raw.light_raw), "nuit_boot");
        } else {
            night_mode_ = false;
        }
    } else {
        if (!night_mode_ && raw.light_raw <= cfg_.light_night_enter_raw) {
            night_mode_ = true;
            led_override_active_ = false;
            night_report_.reset(epoch_s);
            events_.push(epoch_s, now_ms, EVT_NIGHT_START, static_cast<float>(raw.light_raw), "nuit");
        } else if (night_mode_ && raw.light_raw >= cfg_.light_night_exit_raw) {
            night_mode_ = false;
            led_override_active_ = false;
            night_report_.active = false;
            night_report_.ended_epoch_s = epoch_s;
            pending_night_report_ = true;
            events_.push(epoch_s, now_ms, EVT_NIGHT_END, static_cast<float>(raw.light_raw), "jour");
        }
    }

    // Surveillance températures anormales (FC2) et statistiques nocturnes
    if (valid_dht) {
        if (night_mode_) {
            night_report_.recordClimate(raw.temperature_c, raw.humidity_pct);
        }
        bool out_of_bounds = (raw.temperature_c <= cfg_.temp_min_alert_c ||
                              raw.temperature_c >= cfg_.temp_max_alert_c);
        bool back_in_bounds = (raw.temperature_c >= (cfg_.temp_min_alert_c + 1.0f) &&
                               raw.temperature_c <= (cfg_.temp_max_alert_c - 1.0f));
        if (!temp_anomaly_ && out_of_bounds) {
            temp_anomaly_ = true;
            if (night_mode_) {
                ++night_report_.temp_anomalies;
            }
            events_.push(
                epoch_s,
                now_ms,
                EVT_TEMP_ANOMALY,
                raw.temperature_c,
                raw.temperature_c <= cfg_.temp_min_alert_c ? "temp_basse" : "temp_haute"
            );
        } else if (temp_anomaly_ && back_in_bounds) {
            temp_anomaly_ = false;
        }
    }

    if (night_mode_) {
        night_report_.recordSoilAndWater(sensors_.soil_pct, sensors_.water_pct);
    }

    // Confirmation PIR après période de stabilisation
    bool warmed_up = (static_cast<uint32_t>(now_ms - boot_ms_) >= cfg_.pir_warmup_ms);
    if (warmed_up && raw.pir_raw) {
        if (!pir_high_tracking_) {
            pir_high_tracking_ = true;
            pir_high_since_ms_ = now_ms;
        }
        sensors_.pir_confirmed =
            (static_cast<uint32_t>(now_ms - pir_high_since_ms_) >= cfg_.pir_confirm_ms);
    } else {
        pir_high_tracking_ = false;
        sensors_.pir_confirmed = false;
    }

    has_sensor_data_ = true;
}

void FarmController::step(uint32_t now_ms, int64_t epoch_s, bool server_online) {
    if (server_online) {
        last_server_online_ms_ = now_ms;
    }
    bool server_timed_out =
        !server_online &&
        (static_cast<uint32_t>(now_ms - last_server_online_ms_) >= cfg_.server_offline_threshold_ms);

    // Expiration des cooldowns (arithmétique non signée anti-débordement millis())
    if (pump_cooldown_active_ &&
        static_cast<uint32_t>(now_ms - pump_cooldown_start_ms_) >= cfg_.pump_cooldown_ms) {
        pump_cooldown_active_ = false;
    }
    if (fan_cooldown_active_ &&
        static_cast<uint32_t>(now_ms - fan_cooldown_start_ms_) >= cfg_.fan_cooldown_ms) {
        fan_cooldown_active_ = false;
    }
    if (silence_cooldown_active_ &&
        static_cast<uint32_t>(now_ms - silence_cooldown_start_ms_) >= cfg_.button_silence_cooldown_ms) {
        silence_cooldown_active_ = false;
    }

    // --- Sous-système A1 : Pompe + sécurités prioritaires ---
    if (outputs_.pompe && water_low_) {
        pump_override_active_ = false;
        setPumpState(false, now_ms, epoch_s, "water_low");
    } else if (outputs_.pompe &&
               static_cast<uint32_t>(now_ms - pump_started_ms_) >= cfg_.pump_max_runtime_ms) {
        pump_override_active_ = false;
        pump_cooldown_active_ = true;
        pump_cooldown_start_ms_ = now_ms;
        ++pump_safety_cutoffs_total_;
        if (night_mode_) {
            ++night_report_.pump_safety_cutoffs;
        }
        events_.push(
            epoch_s,
            now_ms,
            EVT_PUMP_SAFETY_CUTOFF,
            static_cast<float>(cfg_.pump_max_runtime_ms / 1000UL),
            "max_60s"
        );
        setPumpState(false, now_ms, epoch_s, "safety_60s");
    } else if (water_low_ || pump_cooldown_active_) {
        if (pump_override_active_ && pump_override_target_) {
            pump_override_active_ = false;
        }
        setPumpState(false, now_ms, epoch_s, water_low_ ? "water_low" : "cooldown");
    } else {
        bool next_pump = outputs_.pompe;
        if (pump_override_active_) {
            next_pump = pump_override_target_;
            if (!pump_override_target_ && has_sensor_data_ && sensors_.soil_pct >= cfg_.soil_wet_stop_pct) {
                pump_override_active_ = false;
            }
        } else if (has_sensor_data_) {
            bool rain_blocks = cfg_.skip_auto_irrigation_on_rain && raining_;
            if (!outputs_.pompe) {
                if (sensors_.soil_pct < cfg_.soil_dry_start_pct && !rain_blocks) {
                    next_pump = true;
                }
            } else {
                if (sensors_.soil_pct >= cfg_.soil_wet_stop_pct || rain_blocks) {
                    next_pump = false;
                }
            }
        }
        setPumpState(next_pump, now_ms, epoch_s, pump_override_active_ ? "rpc" : "auto");
    }

    // --- Sous-système A2 : Éclairage (LED) ---
    outputs_.led = led_override_active_ ? led_override_target_ : night_mode_;

    // --- Sous-système A2 : Ventilateur + sécurité durée max ---
    if (outputs_.ventilateur &&
        static_cast<uint32_t>(now_ms - fan_started_ms_) >= cfg_.fan_max_runtime_ms) {
        fan_override_active_ = false;
        fan_cooldown_active_ = true;
        fan_cooldown_start_ms_ = now_ms;
        events_.push(epoch_s, now_ms, EVT_FAN_SAFETY_CUTOFF, 0.0f, "max_runtime");
        setFanState(false, now_ms, epoch_s, "safety");
    } else if (fan_cooldown_active_) {
        if (fan_override_active_ && fan_override_target_) {
            fan_override_active_ = false;
        }
        setFanState(false, now_ms, epoch_s, "cooldown");
    } else {
        bool next_fan = outputs_.ventilateur;
        if (fan_override_active_) {
            next_fan = fan_override_target_;
        } else if (has_sensor_data_ && sensors_.dht_valid) {
            if (!outputs_.ventilateur && sensors_.temperature_c >= cfg_.fan_temp_on_c) {
                next_fan = true;
            } else if (outputs_.ventilateur && sensors_.temperature_c <= cfg_.fan_temp_off_c) {
                next_fan = false;
            }
        }
        setFanState(next_fan, now_ms, epoch_s, fan_override_active_ ? "rpc" : "auto");
    }

    // --- Sous-système A3 : Sécurité PIR et alarme serveur ---
    bool pir_allowed = alarm_armed_ && (!cfg_.alarm_pir_only_at_night || night_mode_);
    if (pir_allowed && sensors_.pir_confirmed && !silence_cooldown_active_) {
        if (!local_pir_alarm_) {
            local_pir_alarm_ = true;
            local_alarm_last_motion_ms_ = now_ms;
            pending_pir_alert_ = true;
            copyTruncated(alarm_reason_, sizeof(alarm_reason_), "PIR intrusion");
            if (night_mode_) {
                ++night_report_.pir_intrusions;
            }
            events_.push(epoch_s, now_ms, EVT_INTRUSION_PIR, 1.0f, "pir");
        } else {
            local_alarm_last_motion_ms_ = now_ms;
        }
    }

    if (local_pir_alarm_ && !sensors_.pir_confirmed &&
        static_cast<uint32_t>(now_ms - local_alarm_last_motion_ms_) >= cfg_.alarm_max_duration_ms) {
        local_pir_alarm_ = false;
        events_.push(epoch_s, now_ms, EVT_ALARM_CLEARED, 0.0f, "pir_timeout");
    }

    if (remote_server_alarm_ && server_timed_out &&
        static_cast<uint32_t>(now_ms - remote_alarm_started_ms_) >= cfg_.alarm_max_duration_ms &&
        static_cast<uint32_t>(now_ms - last_server_online_ms_) >= cfg_.alarm_max_duration_ms) {
        remote_server_alarm_ = false;
        events_.push(epoch_s, now_ms, EVT_ALARM_CLEARED, 0.0f, "offline_timeout");
    }

    outputs_.alarme = local_pir_alarm_ || remote_server_alarm_;
    if (!outputs_.alarme) {
        alarm_reason_[0] = '\0';
    }
    updateSoundMode();

    // --- Sous-système A3 : Mangeoire intelligente (ultrasons + servo) ---
    bool next_door = outputs_.porte;
    if (outputs_.alarme) {
        feeder_hold_active_ = false;
        if (door_override_active_ && door_override_target_) {
            door_override_active_ = false;
        }
        next_door = false;
    } else if (door_override_active_) {
        next_door = door_override_target_;
    } else if (cfg_.feeder_auto_enabled) {
        bool in_range = has_sensor_data_ &&
                        sensors_.distance_cm >= cfg_.feeder_dist_min_cm &&
                        sensors_.distance_cm <= cfg_.feeder_dist_max_cm;
        if (in_range) {
            next_door = true;
            feeder_hold_active_ = true;
            feeder_last_trigger_ms_ = now_ms;
        } else if (feeder_hold_active_) {
            if (static_cast<uint32_t>(now_ms - feeder_last_trigger_ms_) >= cfg_.feeder_hold_ms) {
                feeder_hold_active_ = false;
                next_door = false;
            } else {
                next_door = true;
            }
        } else {
            next_door = false;
        }
    }
    setDoorState(
        next_door,
        now_ms,
        epoch_s,
        outputs_.alarme ? "alarme" : (door_override_active_ ? "rpc" : "ultrason")
    );
}

ButtonPressOutcome FarmController::onButtonShortPress(uint32_t now_ms, int64_t epoch_s) {
    if (outputs_.alarme) {
        local_pir_alarm_ = false;
        remote_server_alarm_ = false;
        outputs_.alarme = false;
        alarm_reason_[0] = '\0';
        silence_cooldown_active_ = true;
        silence_cooldown_start_ms_ = now_ms;
        updateSoundMode();
        events_.push(epoch_s, now_ms, EVT_ALARM_ACK, 0.0f, "bouton_stop");
        return BTN_SILENCED_ALARM;
    }
    if (water_low_ && !water_low_muted_) {
        water_low_muted_ = true;
        updateSoundMode();
        events_.push(epoch_s, now_ms, EVT_ALARM_ACK, 0.0f, "eau_muet");
        return BTN_MUTED_WATER;
    }
    alarm_armed_ = !alarm_armed_;
    events_.push(
        epoch_s,
        now_ms,
        alarm_armed_ ? EVT_ALARM_ARMED : EVT_ALARM_DISARMED,
        alarm_armed_ ? 1.0f : 0.0f,
        alarm_armed_ ? "armee" : "desarmee"
    );
    return alarm_armed_ ? BTN_ARMED : BTN_DISARMED;
}

ButtonPressOutcome FarmController::onButtonLongPress(uint32_t now_ms, int64_t epoch_s) {
    local_pir_alarm_ = false;
    remote_server_alarm_ = false;
    outputs_.alarme = false;
    alarm_reason_[0] = '\0';
    water_low_muted_ = true;
    pump_cooldown_active_ = false;
    fan_cooldown_active_ = false;
    silence_cooldown_active_ = true;
    silence_cooldown_start_ms_ = now_ms;
    updateSoundMode();
    events_.push(epoch_s, now_ms, EVT_ALARM_ACK, 0.0f, "long_reset");
    return BTN_LONG_RESET;
}

void FarmController::setAlarmArmed(bool armed, uint32_t now_ms, int64_t epoch_s) {
    if (alarm_armed_ == armed) {
        return;
    }
    alarm_armed_ = armed;
    if (!armed && local_pir_alarm_) {
        local_pir_alarm_ = false;
        outputs_.alarme = remote_server_alarm_;
        updateSoundMode();
    }
    events_.push(
        epoch_s,
        now_ms,
        armed ? EVT_ALARM_ARMED : EVT_ALARM_DISARMED,
        armed ? 1.0f : 0.0f,
        armed ? "cli_arm" : "cli_disarm"
    );
}

void FarmController::applyRpcAction(const RpcResponse& resp, uint32_t now_ms, int64_t epoch_s) {
    if (!resp.status_ok) {
        events_.push(epoch_s, now_ms, EVT_RPC_ERROR, 0.0f, resp.detail);
        return;
    }
    last_server_online_ms_ = now_ms;

    if (resp.type == RPC_NOOP) {
        if (resp.has_forecast) {
            forecast_.valid = true;
            forecast_.temperature_night_c = sanitizeFloat(resp.temperature_night_c, 0.0f);
            forecast_.humidity_night_pct = sanitizeFloat(resp.humidity_night_pct, 0.0f);
            copyTruncated(forecast_.cycle_date, sizeof(forecast_.cycle_date), resp.cycle_date);
        }
        return;
    }

    if (resp.type == RPC_ALERT) {
        if (!resp.has_on) {
            events_.push(epoch_s, now_ms, EVT_RPC_ERROR, 0.0f, "alert_sans_on");
            return;
        }
        bool prev_remote = remote_server_alarm_;
        remote_server_alarm_ = resp.on;
        if (resp.on) {
            if (!prev_remote) {
                remote_alarm_started_ms_ = now_ms;
                if (night_mode_) {
                    ++night_report_.server_alerts;
                }
            }
            const char* reason = resp.reason[0] ? resp.reason : "serveur";
            copyTruncated(alarm_reason_, sizeof(alarm_reason_), reason);
            events_.push(epoch_s, now_ms, EVT_INTRUSION_SERVER, 1.0f, reason);
        } else {
            local_pir_alarm_ = false;
            alarm_reason_[0] = '\0';
            events_.push(
                epoch_s,
                now_ms,
                EVT_ALARM_CLEARED,
                0.0f,
                resp.reason[0] ? resp.reason : "serveur_ok"
            );
        }
        return;
    }

    if (resp.type == RPC_SET_OUTPUT) {
        if (!resp.has_on || resp.name[0] == '\0') {
            events_.push(epoch_s, now_ms, EVT_RPC_ERROR, 0.0f, "set_output_invalide");
            return;
        }
        events_.push(epoch_s, now_ms, EVT_RPC_SET_OUTPUT, resp.on ? 1.0f : 0.0f, resp.name);
        if (std::strcmp(resp.name, "pompe") == 0) {
            if (resp.on && (water_low_ || pump_cooldown_active_)) {
                pump_override_active_ = false;
            } else {
                pump_override_active_ = true;
                pump_override_target_ = resp.on;
            }
        } else if (std::strcmp(resp.name, "led") == 0) {
            led_override_active_ = true;
            led_override_target_ = resp.on;
        } else if (std::strcmp(resp.name, "ventilateur") == 0) {
            if (resp.on && fan_cooldown_active_) {
                fan_override_active_ = false;
            } else {
                fan_override_active_ = true;
                fan_override_target_ = resp.on;
            }
        } else if (std::strcmp(resp.name, "porte") == 0) {
            if (resp.on && outputs_.alarme) {
                door_override_active_ = false;
            } else {
                door_override_active_ = true;
                door_override_target_ = resp.on;
            }
        } else if (std::strcmp(resp.name, "alarme") == 0) {
            if (resp.on) {
                bool prev = remote_server_alarm_;
                remote_server_alarm_ = true;
                if (!prev) {
                    remote_alarm_started_ms_ = now_ms;
                    if (night_mode_) {
                        ++night_report_.server_alerts;
                    }
                }
                copyTruncated(alarm_reason_, sizeof(alarm_reason_), "commande_rpc");
            } else {
                local_pir_alarm_ = false;
                remote_server_alarm_ = false;
                alarm_reason_[0] = '\0';
                silence_cooldown_active_ = true;
                silence_cooldown_start_ms_ = now_ms;
            }
        }
    }
}

bool FarmController::consumePendingPirAlert(uint32_t now_ms) {
    if (!pending_pir_alert_) {
        return false;
    }
    pending_pir_alert_ = false;
    if (telegram_pir_sent_once_ &&
        static_cast<uint32_t>(now_ms - last_telegram_pir_ms_) < cfg_.telegram_pir_cooldown_ms) {
        return false;
    }
    telegram_pir_sent_once_ = true;
    last_telegram_pir_ms_ = now_ms;
    return true;
}

bool FarmController::consumePendingWaterLowAlert() {
    if (!pending_water_low_alert_) {
        return false;
    }
    pending_water_low_alert_ = false;
    return true;
}

bool FarmController::consumePendingNightReport(NightReportStats* out) {
    if (!pending_night_report_) {
        return false;
    }
    pending_night_report_ = false;
    if (out) {
        *out = night_report_;
    }
    return true;
}

FarmStatusMeta FarmController::statusMeta() const {
    FarmStatusMeta meta;
    meta.night_mode = night_mode_;
    meta.water_low = water_low_;
    meta.alarm_armed = alarm_armed_;
    meta.irrigation_count = irrigation_count_total_;
    return meta;
}

void FarmController::updateSoundMode() {
    if (remote_server_alarm_) {
        sound_mode_ = SOUND_SERVER_ALERT;
    } else if (local_pir_alarm_) {
        sound_mode_ = SOUND_PIR_INTRUSION;
    } else if (water_low_ && !water_low_muted_) {
        sound_mode_ = SOUND_WATER_LOW;
    } else {
        sound_mode_ = SOUND_NONE;
    }
}

void FarmController::setPumpState(bool on, uint32_t now_ms, int64_t epoch_s, const char* detail) {
    if (outputs_.pompe == on) {
        return;
    }
    outputs_.pompe = on;
    if (on) {
        pump_started_ms_ = now_ms;
        ++irrigation_count_total_;
        if (night_mode_) {
            ++night_report_.irrigation_count;
        }
        events_.push(epoch_s, now_ms, EVT_IRRIGATION_START, sensors_.soil_pct, detail);
    } else {
        events_.push(epoch_s, now_ms, EVT_IRRIGATION_STOP, sensors_.soil_pct, detail);
    }
}

void FarmController::setFanState(bool on, uint32_t now_ms, int64_t epoch_s, const char* detail) {
    if (outputs_.ventilateur == on) {
        return;
    }
    outputs_.ventilateur = on;
    if (on) {
        fan_started_ms_ = now_ms;
        events_.push(epoch_s, now_ms, EVT_FAN_ON, sensors_.temperature_c, detail);
    } else {
        events_.push(epoch_s, now_ms, EVT_FAN_OFF, sensors_.temperature_c, detail);
    }
}

void FarmController::setDoorState(bool open, uint32_t now_ms, int64_t epoch_s, const char* detail) {
    if (outputs_.porte == open) {
        return;
    }
    outputs_.porte = open;
    events_.push(
        epoch_s,
        now_ms,
        open ? EVT_DOOR_OPEN : EVT_DOOR_CLOSE,
        static_cast<float>(sensors_.distance_cm),
        detail
    );
}
