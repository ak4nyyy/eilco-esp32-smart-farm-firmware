#pragma once

#include <cstddef>
#include <cstdint>

struct RpcResponse;

struct FarmConfig {
    // Capteurs & calibration
    int soil_avg_samples = 10;
    int soil_raw_dry = 300;
    int soil_raw_wet = 2800;
    int water_raw_empty = 200;
    int water_raw_full = 2800;
    int light_night_enter_raw = 400;
    int light_night_exit_raw = 700;
    int rain_start_raw = 800;
    int rain_stop_raw = 500;
    uint32_t dht_max_consecutive_errors = 5;

    // A1 : Arrosage & sécurités
    float soil_dry_start_pct = 30.0f;
    float soil_wet_stop_pct = 50.0f;
    float water_level_low_pct = 20.0f;
    float water_level_high_pct = 35.0f;
    uint32_t pump_max_runtime_ms = 60000UL;
    uint32_t pump_cooldown_ms = 120000UL;
    bool skip_auto_irrigation_on_rain = true;

    // A2 : Environnement & ventilation
    float fan_temp_on_c = 29.0f;
    float fan_temp_off_c = 26.0f;
    uint32_t fan_max_runtime_ms = 300000UL;
    uint32_t fan_cooldown_ms = 60000UL;
    float temp_min_alert_c = 4.0f;
    float temp_max_alert_c = 32.0f;

    // A3 : Alarme PIR, bouton & mangeoire
    bool alarm_pir_only_at_night = true;
    uint32_t pir_warmup_ms = 5000UL;
    uint32_t pir_confirm_ms = 300UL;
    uint32_t alarm_max_duration_ms = 60000UL;
    uint32_t button_silence_cooldown_ms = 10000UL;
    bool feeder_auto_enabled = true;
    int feeder_dist_min_cm = 2;
    int feeder_dist_max_cm = 7;
    uint32_t feeder_hold_ms = 3000UL;

    // A4 : Supervision & réseau
    uint32_t server_offline_threshold_ms = 15000UL;
    uint32_t telegram_pir_cooldown_ms = 60000UL;
};

class SoilRollingFilter {
public:
    static constexpr int kMaxCapacity = 16;

    void reset();
    void add(int raw, int window_size = 10);
    float averageRaw() const;
    float percent(int raw_dry, int raw_wet) const;
    int sampleCount() const { return count_; }

private:
    int samples_[kMaxCapacity] = {0};
    int head_ = 0;
    int count_ = 0;
    int window_ = 10;
};

struct SensorSnapshot {
    bool dht_valid = false;
    float temperature_c = 0.0f;
    float humidity_pct = 0.0f;
    uint32_t dht_error_count = 0;

    int soil_raw = 0;
    float soil_pct = 0.0f;

    int water_raw = 0;
    float water_pct = 0.0f;

    int light_raw = 0;
    float light_pct = 0.0f;

    int rain_raw = 0;
    bool raining = false;

    int distance_cm = -1;
    bool pir_raw = false;
    bool pir_confirmed = false;
};

struct ActuatorOutputs {
    bool alarme = false;
    bool pompe = false;
    bool led = false;
    bool ventilateur = false;
    bool porte = false;  // true = ouverte (80 deg), false = fermee (180 deg)
};

struct FarmStatusMeta {
    bool night_mode = false;
    bool water_low = false;
    bool alarm_armed = true;
    uint32_t irrigation_count = 0;
};

enum AlarmSoundMode : uint8_t {
    SOUND_NONE = 0,
    SOUND_WATER_LOW = 1,
    SOUND_PIR_INTRUSION = 2,
    SOUND_SERVER_ALERT = 3
};

enum ButtonPressOutcome : uint8_t {
    BTN_SILENCED_ALARM = 0,
    BTN_MUTED_WATER = 1,
    BTN_ARMED = 2,
    BTN_DISARMED = 3,
    BTN_LONG_RESET = 4
};

enum EventType : uint8_t {
    EVT_BOOT = 0,
    EVT_NIGHT_START,
    EVT_NIGHT_END,
    EVT_IRRIGATION_START,
    EVT_IRRIGATION_STOP,
    EVT_WATER_LOW,
    EVT_WATER_RESTORED,
    EVT_PUMP_SAFETY_CUTOFF,
    EVT_FAN_ON,
    EVT_FAN_OFF,
    EVT_FAN_SAFETY_CUTOFF,
    EVT_RAIN_START,
    EVT_RAIN_STOP,
    EVT_TEMP_ANOMALY,
    EVT_DHT_ERROR,
    EVT_INTRUSION_PIR,
    EVT_INTRUSION_SERVER,
    EVT_ALARM_CLEARED,
    EVT_ALARM_ACK,
    EVT_ALARM_ARMED,
    EVT_ALARM_DISARMED,
    EVT_DOOR_OPEN,
    EVT_DOOR_CLOSE,
    EVT_RPC_SET_OUTPUT,
    EVT_RPC_ERROR
};

const char* eventTypeName(EventType type);

struct FarmEvent {
    int64_t epoch_s = 0;
    uint32_t uptime_ms = 0;
    EventType type = EVT_BOOT;
    float value = 0.0f;
    char detail[24] = {0};
};

class EventRingBuffer {
public:
    static constexpr size_t kCapacity = 64;

    void clear();
    void push(int64_t epoch_s, uint32_t uptime_ms, EventType type, float value = 0.0f, const char* detail = "");
    size_t count() const { return count_; }
    bool getNewest(size_t index, FarmEvent* out) const;
    bool getOldest(size_t index, FarmEvent* out) const;

private:
    FarmEvent items_[kCapacity];
    size_t head_ = 0;
    size_t count_ = 0;
};

struct NightForecast {
    bool valid = false;
    float temperature_night_c = 0.0f;
    float humidity_night_pct = 0.0f;
    char cycle_date[16] = {0};
};

struct NightReportStats {
    bool active = false;
    bool has_climate_samples = false;
    bool has_soil_water_samples = false;
    int64_t started_epoch_s = 0;
    int64_t ended_epoch_s = 0;
    float min_temp_c = 0.0f;
    float max_temp_c = 0.0f;
    float min_hum_pct = 0.0f;
    float max_hum_pct = 0.0f;
    float min_soil_pct = 100.0f;
    float min_water_pct = 100.0f;
    uint32_t irrigation_count = 0;
    uint32_t pir_intrusions = 0;
    uint32_t server_alerts = 0;
    uint32_t pump_safety_cutoffs = 0;
    uint32_t temp_anomalies = 0;

    void reset(int64_t epoch_s);
    void recordClimate(float temp_c, float hum_pct);
    void recordSoilAndWater(float soil_pct, float water_pct);
    size_t formatNightReport(char* buf, size_t buf_len, const NightForecast& forecast) const;
};

class FarmController {
public:
    void init(const FarmConfig& cfg, uint32_t now_ms, int64_t epoch_s = 0);

    void updateSensors(const SensorSnapshot& raw, uint32_t now_ms, int64_t epoch_s = 0);
    void step(uint32_t now_ms, int64_t epoch_s = 0, bool server_online = false);

    ButtonPressOutcome onButtonShortPress(uint32_t now_ms, int64_t epoch_s = 0);
    ButtonPressOutcome onButtonLongPress(uint32_t now_ms, int64_t epoch_s = 0);
    void setAlarmArmed(bool armed, uint32_t now_ms, int64_t epoch_s = 0);
    void applyRpcAction(const RpcResponse& resp, uint32_t now_ms, int64_t epoch_s = 0);

    bool consumePendingPirAlert(uint32_t now_ms);
    bool consumePendingWaterLowAlert();
    bool consumePendingNightReport(NightReportStats* out);

    const FarmConfig& config() const { return cfg_; }
    const SensorSnapshot& sensors() const { return sensors_; }
    const ActuatorOutputs& outputs() const { return outputs_; }
    FarmStatusMeta statusMeta() const;
    AlarmSoundMode soundMode() const { return sound_mode_; }
    const EventRingBuffer& events() const { return events_; }
    const NightReportStats& nightReport() const { return night_report_; }
    const NightForecast& forecast() const { return forecast_; }

    bool isNightMode() const { return night_mode_; }
    bool isWaterLow() const { return water_low_; }
    bool isWaterLowMuted() const { return water_low_muted_; }
    bool isAlarmArmed() const { return alarm_armed_; }
    bool isLocalPirAlarm() const { return local_pir_alarm_; }
    bool isRemoteServerAlarm() const { return remote_server_alarm_; }
    bool isPumpInCooldown() const { return pump_cooldown_active_; }
    bool isFanInCooldown() const { return fan_cooldown_active_; }
    bool isTempAnomaly() const { return temp_anomaly_; }
    uint32_t irrigationCount() const { return irrigation_count_total_; }
    uint32_t pumpSafetyCutoffs() const { return pump_safety_cutoffs_total_; }
    const char* alarmReason() const { return alarm_reason_; }

private:
    static float mapPercentClamped(int raw, int raw_min, int raw_max);
    void updateSoundMode();
    void setPumpState(bool on, uint32_t now_ms, int64_t epoch_s, const char* detail);
    void setFanState(bool on, uint32_t now_ms, int64_t epoch_s, const char* detail);
    void setDoorState(bool open, uint32_t now_ms, int64_t epoch_s, const char* detail);

    FarmConfig cfg_;
    SoilRollingFilter soil_filter_;
    SensorSnapshot sensors_;
    ActuatorOutputs outputs_;
    EventRingBuffer events_;
    NightReportStats night_report_;
    NightForecast forecast_;

    uint32_t boot_ms_ = 0;
    uint32_t last_server_online_ms_ = 0;
    bool has_sensor_data_ = false;
    bool first_sensor_update_ = true;

    // États environnement / hystérésis
    bool night_mode_ = false;
    bool water_low_ = false;
    bool water_low_muted_ = false;
    bool raining_ = false;
    bool temp_anomaly_ = false;
    bool dht_error_logged_ = false;

    // PIR
    bool pir_high_tracking_ = false;
    uint32_t pir_high_since_ms_ = 0;

    // Alarmes
    bool alarm_armed_ = true;
    bool local_pir_alarm_ = false;
    bool remote_server_alarm_ = false;
    uint32_t local_alarm_last_motion_ms_ = 0;
    uint32_t remote_alarm_started_ms_ = 0;
    bool silence_cooldown_active_ = false;
    uint32_t silence_cooldown_start_ms_ = 0;
    AlarmSoundMode sound_mode_ = SOUND_NONE;
    char alarm_reason_[32] = {0};

    // Pompe & ventilateur sécurités
    uint32_t pump_started_ms_ = 0;
    bool pump_cooldown_active_ = false;
    uint32_t pump_cooldown_start_ms_ = 0;
    uint32_t fan_started_ms_ = 0;
    bool fan_cooldown_active_ = false;
    uint32_t fan_cooldown_start_ms_ = 0;

    // Mangeoire
    bool feeder_hold_active_ = false;
    uint32_t feeder_last_trigger_ms_ = 0;

    // Overrides commandes distantes (/set via RPC / Telegram)
    bool pump_override_active_ = false;
    bool pump_override_target_ = false;
    bool led_override_active_ = false;
    bool led_override_target_ = false;
    bool fan_override_active_ = false;
    bool fan_override_target_ = false;
    bool door_override_active_ = false;
    bool door_override_target_ = false;

    // Compteurs et notifications différées
    uint32_t irrigation_count_total_ = 0;
    uint32_t pump_safety_cutoffs_total_ = 0;
    bool pending_pir_alert_ = false;
    bool telegram_pir_sent_once_ = false;
    uint32_t last_telegram_pir_ms_ = 0;
    bool pending_water_low_alert_ = false;
    bool pending_night_report_ = false;
};
