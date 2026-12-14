#include <Arduino.h>
#include <ESP32Servo.h>
#include <HTTPClient.h>
#include <LiquidCrystal_I2C.h>
#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <Wire.h>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <ctime>

#include "buzzer_player.h"
#include "config.h"
#include "farm_logic.h"
#include "rpc_protocol.h"

// Auto-détection de la bibliothèque DHT11 installée (Keyestudio dht11.h ou Adafruit DHT.h)
#if defined(DHT_USE_ADAFRUIT) || (!defined(DHT_USE_KEYESTUDIO) && !__has_include(<dht11.h>) && __has_include(<DHT.h>))
  #define SMARTFARM_DHT_ADAFRUIT 1
  #include <DHT.h>
#else
  #define SMARTFARM_DHT_ADAFRUIT 0
  #include <dht11.h>
#endif

namespace {

LiquidCrystal_I2C lcd(LCD_I2C_ADDR, LCD_COLS, LCD_ROWS);
Servo doorServo;
BuzzerPlayer buzzer;
FarmController controller;

#if SMARTFARM_DHT_ADAFRUIT
DHT dhtSensor(PIN_DHT11, DHT11);
#else
dht11 dhtSensor;
#endif

// Timers non bloquants
uint32_t last_sensor_read_ms = 0;
uint32_t last_rpc_tick_ms = 0;
uint32_t last_wifi_attempt_ms = 0;
uint32_t last_lcd_update_ms = 0;
uint32_t last_lcd_page_ms = 0;
uint32_t last_telegram_report_ms = 0;
uint8_t lcd_page = 0;

// État bouton poussoir (anti-rebond + court/long)
int btn_last_raw = HIGH;
int btn_stable_state = HIGH;
uint32_t btn_debounce_ms = 0;
uint32_t btn_press_start_ms = 0;
bool btn_long_handled = false;

// État matériel mémorisé (évite écritures redondantes & usure servo/LCD)
bool hw_initialized = false;
bool hw_pump = false;
bool hw_fan = false;
bool hw_door = false;
bool hw_led = false;
char prev_lcd_line0[17] = {0};
char prev_lcd_line1[17] = {0};

// Réseau & capteurs
bool wifi_configured = false;
bool server_online = false;
bool ntp_started = false;
int last_rpc_http_code = 0;
uint32_t dht_consecutive_errors = 0;
float last_valid_temp_c = 20.0f;
float last_valid_hum_pct = 50.0f;

// CLI série & mode test banc
bool calib_stream_enabled = false;
char cli_buf[64] = {0};
size_t cli_len = 0;

enum BenchTestTarget : uint8_t {
    TEST_NONE = 0,
    TEST_PUMP,
    TEST_FAN,
    TEST_LED,
    TEST_DOOR,
    TEST_ALARM
};
BenchTestTarget active_test = TEST_NONE;
uint32_t active_test_start_ms = 0;
constexpr uint32_t kBenchTestDurationMs = 3000UL;

FarmConfig buildFarmConfig() {
    FarmConfig cfg;
    cfg.soil_avg_samples = SOIL_AVG_SAMPLES;
    cfg.soil_raw_dry = SOIL_RAW_DRY;
    cfg.soil_raw_wet = SOIL_RAW_WET;
    cfg.water_raw_empty = WATER_RAW_EMPTY;
    cfg.water_raw_full = WATER_RAW_FULL;
    cfg.light_night_enter_raw = LIGHT_NIGHT_ENTER_RAW;
    cfg.light_night_exit_raw = LIGHT_NIGHT_EXIT_RAW;
    cfg.rain_start_raw = RAIN_START_RAW;
    cfg.rain_stop_raw = RAIN_STOP_RAW;
    cfg.dht_max_consecutive_errors = DHT_MAX_CONSECUTIVE_ERRORS;

    cfg.soil_dry_start_pct = SOIL_DRY_START_PCT;
    cfg.soil_wet_stop_pct = SOIL_WET_STOP_PCT;
    cfg.water_level_low_pct = WATER_LEVEL_LOW_PCT;
    cfg.water_level_high_pct = WATER_LEVEL_HIGH_PCT;
    cfg.pump_max_runtime_ms = PUMP_MAX_RUNTIME_MS;
    cfg.pump_cooldown_ms = PUMP_COOLDOWN_MS;
    cfg.skip_auto_irrigation_on_rain = SKIP_AUTO_IRRIGATION_ON_RAIN;

    cfg.fan_temp_on_c = FAN_TEMP_ON_C;
    cfg.fan_temp_off_c = FAN_TEMP_OFF_C;
    cfg.fan_max_runtime_ms = FAN_MAX_RUNTIME_MS;
    cfg.fan_cooldown_ms = FAN_COOLDOWN_MS;
    cfg.temp_min_alert_c = TEMP_MIN_ALERT_C;
    cfg.temp_max_alert_c = TEMP_MAX_ALERT_C;

    cfg.alarm_pir_only_at_night = ALARM_PIR_ONLY_AT_NIGHT;
    cfg.pir_warmup_ms = PIR_WARMUP_MS;
    cfg.pir_confirm_ms = PIR_CONFIRM_MS;
    cfg.alarm_max_duration_ms = ALARM_MAX_DURATION_MS;
    cfg.button_silence_cooldown_ms = BUTTON_SILENCE_COOLDOWN_MS;
    cfg.feeder_auto_enabled = FEEDER_AUTO_ENABLED;
    cfg.feeder_dist_min_cm = FEEDER_DIST_MIN_CM;
    cfg.feeder_dist_max_cm = FEEDER_DIST_MAX_CM;
    cfg.feeder_hold_ms = FEEDER_HOLD_MS;

    cfg.server_offline_threshold_ms = SERVER_OFFLINE_THRESHOLD_MS;
    cfg.telegram_pir_cooldown_ms = TELEGRAM_PIR_COOLDOWN_MS;
    return cfg;
}

int64_t currentEpochSeconds() {
    time_t now_t = time(nullptr);
    if (now_t > 1700000000) {
        return static_cast<int64_t>(now_t);
    }
    return 0;
}

void writeLcdLineIfChanged(uint8_t row, const char* text, char prev[17]) {
    char padded[17];
    size_t len = std::strlen(text);
    for (size_t i = 0; i < 16; ++i) {
        padded[i] = (i < len) ? text[i] : ' ';
    }
    padded[16] = '\0';

    if (std::strcmp(padded, prev) != 0) {
        std::memcpy(prev, padded, 17);
        lcd.setCursor(0, row);
        lcd.print(padded);
    }
}

void writeLcdLines(const char* line0, const char* line1) {
    writeLcdLineIfChanged(0, line0, prev_lcd_line0);
    writeLcdLineIfChanged(1, line1, prev_lcd_line1);
}

int readAnalogOversampled(uint8_t pin, int samples) {
    long acc = 0;
    for (int i = 0; i < samples; ++i) {
        acc += analogRead(pin);
    }
    return static_cast<int>(acc / samples);
}

int readUltrasonicCm() {
    digitalWrite(PIN_ULTRASONIC_TRIG, LOW);
    delayMicroseconds(2);
    digitalWrite(PIN_ULTRASONIC_TRIG, HIGH);
    delayMicroseconds(10);
    digitalWrite(PIN_ULTRASONIC_TRIG, LOW);

    unsigned long duration = pulseIn(PIN_ULTRASONIC_ECHO, HIGH, ULTRASONIC_TIMEOUT_US);
    if (duration == 0) {
        return -1;
    }
    int dist = static_cast<int>(duration / 58UL);
    if (dist <= 0 || dist > 400) {
        return -1;
    }
    return dist;
}

bool readDht11(float* temp_c, float* hum_pct) {
#if SMARTFARM_DHT_ADAFRUIT
    float t = dhtSensor.readTemperature();
    float h = dhtSensor.readHumidity();
    if (std::isnan(t) || std::isnan(h) || h < 0.0f || h > 100.0f) {
        return false;
    }
    *temp_c = t;
    *hum_pct = h;
    return true;
#else
    int chk = dhtSensor.read(PIN_DHT11);
    if (chk != DHTLIB_OK) {
        return false;
    }
    float t = static_cast<float>(dhtSensor.temperature);
    float h = static_cast<float>(dhtSensor.humidity);
    if (h < 0.0f || h > 100.0f) {
        return false;
    }
    *temp_c = t;
    *hum_pct = h;
    return true;
#endif
}

void readAllSensors(uint32_t now_ms) {
    SensorSnapshot raw;
    float t = 0.0f;
    float h = 0.0f;
    if (readDht11(&t, &h)) {
        raw.dht_valid = true;
        raw.temperature_c = t;
        raw.humidity_pct = h;
        last_valid_temp_c = t;
        last_valid_hum_pct = h;
        dht_consecutive_errors = 0;
    } else {
        raw.dht_valid = false;
        raw.temperature_c = last_valid_temp_c;
        raw.humidity_pct = last_valid_hum_pct;
        ++dht_consecutive_errors;
    }
    raw.dht_error_count = dht_consecutive_errors;

    raw.soil_raw = readAnalogOversampled(PIN_SOIL_HUMIDITY, ANALOG_OVERSAMPLES);
    raw.water_raw = readAnalogOversampled(PIN_WATER_LEVEL, ANALOG_OVERSAMPLES);
    raw.light_raw = readAnalogOversampled(PIN_PHOTORESISTOR, ANALOG_OVERSAMPLES);
    raw.rain_raw = readAnalogOversampled(PIN_STEAM_RAIN, ANALOG_OVERSAMPLES);
    raw.distance_cm = readUltrasonicCm();
    raw.pir_raw = (digitalRead(PIN_PIR) == HIGH);

    controller.updateSensors(raw, now_ms, currentEpochSeconds());

    if (calib_stream_enabled) {
        const SensorSnapshot& s = controller.sensors();
        Serial.printf(
            "[CALIB] T=%.1fC H=%.0f%% (ok=%d err=%lu) | Sol=%d (%.0f%%) | Eau=%d (%.0f%%) | "
            "Lum=%d (nuit=%d) | Pluie=%d (%d) | Dist=%dcm | PIR=%d (conf=%d)\n",
            s.temperature_c,
            s.humidity_pct,
            s.dht_valid ? 1 : 0,
            static_cast<unsigned long>(s.dht_error_count),
            s.soil_raw,
            s.soil_pct,
            s.water_raw,
            s.water_pct,
            s.light_raw,
            controller.isNightMode() ? 1 : 0,
            s.rain_raw,
            s.raining ? 1 : 0,
            s.distance_cm,
            s.pir_raw ? 1 : 0,
            s.pir_confirmed ? 1 : 0
        );
    }
}

void applyHardwareOutputs(const ActuatorOutputs& out, uint32_t now_ms) {
    bool target_pump = out.pompe;
    bool target_fan = out.ventilateur;
    bool target_door = out.porte;
    bool target_led = buzzer.hasLedOverride() ? buzzer.ledBlinkState() : out.led;

    if (active_test != TEST_NONE) {
        if (static_cast<uint32_t>(now_ms - active_test_start_ms) >= kBenchTestDurationMs) {
            active_test = TEST_NONE;
            buzzer.stop();
            buzzer.setMode(controller.soundMode(), now_ms);
            Serial.println(F("[TEST] Fin automatique du test actionneur."));
        } else {
            switch (active_test) {
                case TEST_PUMP:
                    target_pump = !controller.isWaterLow();
                    break;
                case TEST_FAN:
                    target_fan = true;
                    break;
                case TEST_LED:
                    target_led = true;
                    break;
                case TEST_DOOR:
                    target_door = true;
                    break;
                case TEST_ALARM:
                    target_led = buzzer.ledBlinkState();
                    break;
                case TEST_NONE:
                    break;
            }
        }
    }

    if (!hw_initialized || hw_pump != target_pump) {
        hw_pump = target_pump;
        digitalWrite(PIN_RELAY_PUMP, hw_pump ? HIGH : LOW);
    }

    if (!hw_initialized || hw_fan != target_fan) {
        hw_fan = target_fan;
        digitalWrite(PIN_FAN_IN_PLUS, hw_fan ? HIGH : LOW);
        digitalWrite(PIN_FAN_IN_MINUS, LOW);
    }

    if (!hw_initialized || hw_door != target_door) {
        hw_door = target_door;
        doorServo.write(hw_door ? SERVO_OPEN_ANGLE : SERVO_CLOSED_ANGLE);
    }

    if (!hw_initialized || hw_led != target_led) {
        hw_led = target_led;
        digitalWrite(PIN_LED, hw_led ? HIGH : LOW);
    }

    hw_initialized = true;
}

void updateButton(uint32_t now_ms) {
    int reading = digitalRead(PIN_BUTTON);
    if (reading != btn_last_raw) {
        btn_debounce_ms = now_ms;
        btn_last_raw = reading;
    }
    if (static_cast<uint32_t>(now_ms - btn_debounce_ms) < BUTTON_DEBOUNCE_MS) {
        return;
    }

    if (reading != btn_stable_state) {
        btn_stable_state = reading;
        if (btn_stable_state == LOW) {
            btn_press_start_ms = now_ms;
            btn_long_handled = false;
        } else {
            if (!btn_long_handled) {
                ButtonPressOutcome outcome = controller.onButtonShortPress(now_ms, currentEpochSeconds());
                if (outcome == BTN_ARMED) {
                    buzzer.playFeedbackBeep(true, now_ms);
                    Serial.println(F("[BTN] Alarme ARMEE"));
                } else if (outcome == BTN_DISARMED) {
                    buzzer.playFeedbackBeep(false, now_ms);
                    Serial.println(F("[BTN] Alarme DESARMEE"));
                } else if (outcome == BTN_SILENCED_ALARM) {
                    buzzer.playFeedbackBeep(false, now_ms);
                    Serial.println(F("[BTN] Alarme acquittee / coupee"));
                } else if (outcome == BTN_MUTED_WATER) {
                    buzzer.playFeedbackBeep(false, now_ms);
                    Serial.println(F("[BTN] Bip niveau d'eau mis en sourdine"));
                }
            }
        }
    } else if (btn_stable_state == LOW && !btn_long_handled) {
        if (static_cast<uint32_t>(now_ms - btn_press_start_ms) >= BUTTON_LONG_PRESS_MS) {
            btn_long_handled = true;
            controller.onButtonLongPress(now_ms, currentEpochSeconds());
            buzzer.playFeedbackBeep(true, now_ms);
            Serial.println(F("[BTN] Appui long : reinitialisation securites / alarmes"));
        }
    }
}

void connectWiFiInitial() {
    wifi_configured = (std::strlen(WIFI_SSID) > 0 && std::strcmp(WIFI_SSID, "VOTRE_SSID") != 0);
    if (!wifi_configured) {
        Serial.println(F("[WIFI] SSID non configure -> demarrage immediat en mode autonome local."));
        writeLcdLines("SmartFarm EILCO", "Mode local seul");
        return;
    }

    WiFi.mode(WIFI_STA);
    WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
    Serial.printf("[WIFI] Connexion a %s (max %lu ms)...\n",
                  WIFI_SSID,
                  static_cast<unsigned long>(WIFI_CONNECT_TIMEOUT_MS));

    uint32_t start = millis();
    uint8_t dots = 0;
    while (WiFi.status() != WL_CONNECTED &&
           static_cast<uint32_t>(millis() - start) < WIFI_CONNECT_TIMEOUT_MS) {
        char line1[17];
        std::snprintf(line1, sizeof(line1), "WiFi%.*s", (dots % 4) + 1, "....");
        writeLcdLines("SmartFarm EILCO", line1);
        ++dots;
        delay(250);
    }

    if (WiFi.status() == WL_CONNECTED) {
        Serial.print(F("[WIFI] Connecte ! IP = "));
        Serial.println(WiFi.localIP());
        configTzTime(NTP_TZ, "pool.ntp.org", "time.nist.gov");
        ntp_started = true;
        char ip_buf[17];
        std::snprintf(ip_buf, sizeof(ip_buf), "%s", WiFi.localIP().toString().c_str());
        writeLcdLines("WiFi Connecte", ip_buf);
    } else {
        Serial.println(F("[WIFI] Timeout 10s -> poursuite en mode autonome local."));
        writeLcdLines("WiFi Hors ligne", "Mode local actif");
    }
    last_wifi_attempt_ms = millis();
}

void maintainWiFi(uint32_t now_ms) {
    if (!wifi_configured) {
        return;
    }
    if (WiFi.status() == WL_CONNECTED) {
        if (!ntp_started) {
            configTzTime(NTP_TZ, "pool.ntp.org", "time.nist.gov");
            ntp_started = true;
        }
        return;
    }
    server_online = false;
    if (static_cast<uint32_t>(now_ms - last_wifi_attempt_ms) >= WIFI_RECONNECT_INTERVAL_MS) {
        last_wifi_attempt_ms = now_ms;
        Serial.println(F("[WIFI] Tentative de reconnexion en arriere-plan..."));
        WiFi.disconnect(false);
        WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
    }
}

void sendRpcTick(uint32_t now_ms) {
    if (!wifi_configured || WiFi.status() != WL_CONNECTED || std::strlen(SERVER_HOST) == 0) {
        server_online = false;
        return;
    }
    if (static_cast<uint32_t>(now_ms - last_rpc_tick_ms) < RPC_TICK_INTERVAL_MS) {
        return;
    }
    last_rpc_tick_ms = now_ms;

    char req_json[768];
    size_t req_len = buildTickRequestJson(
        controller.sensors(),
        controller.outputs(),
        controller.statusMeta(),
        req_json,
        sizeof(req_json)
    );
    if (req_len == 0) {
        Serial.println(F("[RPC] Erreur serialisation tick"));
        return;
    }

    char url[160];
    std::snprintf(url, sizeof(url), "http://%s:%d%s", SERVER_HOST, SERVER_PORT, SERVER_RPC_PATH);

    HTTPClient http;
    http.setConnectTimeout(HTTP_TIMEOUT_MS);
    http.setTimeout(HTTP_TIMEOUT_MS);
    if (!http.begin(url)) {
        server_online = false;
        return;
    }
    http.addHeader("Content-Type", "application/json");
    int code = http.POST(reinterpret_cast<uint8_t*>(req_json), req_len);
    last_rpc_http_code = code;

    if (code == 200) {
        String payload = http.getString();
        RpcResponse resp;
        if (parseRpcResponseJson(payload.c_str(), &resp)) {
            server_online = true;
            controller.applyRpcAction(resp, millis(), currentEpochSeconds());
            controller.step(millis(), currentEpochSeconds(), server_online);
            if (active_test == TEST_NONE) {
                buzzer.setMode(controller.soundMode(), millis());
            }
            applyHardwareOutputs(controller.outputs(), millis());
        } else {
            Serial.printf("[RPC] Reponse JSON illisible : %s\n", payload.c_str());
        }
    } else {
        server_online = false;
        Serial.printf("[RPC] Echec HTTP (%d) vers %s\n", code, url);
    }
    http.end();
}

String urlEncodeText(const char* text) {
    String encoded;
    if (!text) {
        return encoded;
    }
    encoded.reserve(std::strlen(text) * 2);
    const char hex[] = "0123456789ABCDEF";
    for (const unsigned char* p = reinterpret_cast<const unsigned char*>(text); *p != '\0'; ++p) {
        unsigned char c = *p;
        if ((c >= 'A' && c <= 'Z') || (c >= 'a' && c <= 'z') || (c >= '0' && c <= '9') ||
            c == '-' || c == '_' || c == '.' || c == '~') {
            encoded += static_cast<char>(c);
        } else if (c == ' ') {
            encoded += '+';
        } else {
            encoded += '%';
            encoded += hex[(c >> 4) & 0x0F];
            encoded += hex[c & 0x0F];
        }
    }
    return encoded;
}

bool sendTelegramMessage(const char* message) {
    if (std::strlen(TELEGRAM_BOT_TOKEN) == 0 || std::strlen(TELEGRAM_CHAT_ID) == 0) {
        return false;
    }
    if (WiFi.status() != WL_CONNECTED) {
        return false;
    }

    WiFiClientSecure client;
    client.setInsecure();
    HTTPClient https;
    https.setTimeout(HTTP_TIMEOUT_MS);

    String url = "https://api.telegram.org/bot";
    url += TELEGRAM_BOT_TOKEN;
    url += "/sendMessage";

    if (!https.begin(client, url)) {
        return false;
    }
    https.addHeader("Content-Type", "application/x-www-form-urlencoded");
    String body = "chat_id=";
    body += TELEGRAM_CHAT_ID;
    body += "&text=";
    body += urlEncodeText(message);

    int code = https.POST(body);
    https.end();
    return code >= 200 && code < 300;
}

void processTelegramNotifications(uint32_t now_ms) {
    if (std::strlen(TELEGRAM_BOT_TOKEN) == 0 || std::strlen(TELEGRAM_CHAT_ID) == 0) {
        return;
    }
    if (WiFi.status() != WL_CONNECTED) {
        return;
    }

    if (controller.consumePendingPirAlert(now_ms)) {
        char msg[192];
        const SensorSnapshot& s = controller.sensors();
        std::snprintf(
            msg,
            sizeof(msg),
            "ALERTE INTRUSION (PIR) : mouvement detecte la nuit ! T=%.1f C, Lum=%d",
            s.temperature_c,
            s.light_raw
        );
        sendTelegramMessage(msg);
    }

    if (controller.consumePendingWaterLowAlert()) {
        char msg[192];
        std::snprintf(
            msg,
            sizeof(msg),
            "ALERTE RESERVOIR BAS : niveau d'eau a %.0f %% (< 20 %%). Pompe coupee par securite.",
            controller.sensors().water_pct
        );
        sendTelegramMessage(msg);
    }

    NightReportStats finished_report;
    if (controller.consumePendingNightReport(&finished_report)) {
        char msg[440];
        finished_report.formatNightReport(msg, sizeof(msg), controller.forecast());
        sendTelegramMessage(msg);
    }

    if (TELEGRAM_REPORT_INTERVAL_MS > 0 &&
        static_cast<uint32_t>(now_ms - last_telegram_report_ms) >= TELEGRAM_REPORT_INTERVAL_MS) {
        last_telegram_report_ms = now_ms;
        const SensorSnapshot& s = controller.sensors();
        char msg[240];
        std::snprintf(
            msg,
            sizeof(msg),
            "Bilan Smart Farm : Air %.1f C / %.0f %% | Sol %.0f %% | Eau %.0f %% | Arrosages: %lu",
            s.temperature_c,
            s.humidity_pct,
            s.soil_pct,
            s.water_pct,
            static_cast<unsigned long>(controller.irrigationCount())
        );
        sendTelegramMessage(msg);
    }
}

void updateLcd(uint32_t now_ms) {
    if (static_cast<uint32_t>(now_ms - last_lcd_page_ms) >= LCD_ROTATE_INTERVAL_MS) {
        last_lcd_page_ms = now_ms;
        lcd_page = (lcd_page + 1) % 4;
    }
    if (static_cast<uint32_t>(now_ms - last_lcd_update_ms) < 400) {
        return;
    }
    last_lcd_update_ms = now_ms;

    const SensorSnapshot& s = controller.sensors();
    const ActuatorOutputs& out = controller.outputs();
    char l0[32];
    char l1[32];

    if (out.alarme) {
        std::snprintf(l0, sizeof(l0), "! ALARME ACTIVE!");
        const char* reason = controller.alarmReason();
        std::snprintf(l1, sizeof(l1), "%-16.16s", reason[0] ? reason : "Btn=Arret");
        writeLcdLines(l0, l1);
        return;
    }

    if (controller.isWaterLow()) {
        std::snprintf(l0, sizeof(l0), "! RESERVOIR BAS!");
        std::snprintf(l1, sizeof(l1), "Eau:%2.0f%% Pompe:0", s.water_pct);
        writeLcdLines(l0, l1);
        return;
    }

    switch (lcd_page) {
        case 0:
            if (s.dht_valid) {
                std::snprintf(l0, sizeof(l0), "T:%4.1fC  H:%3.0f%%", s.temperature_c, s.humidity_pct);
            } else {
                std::snprintf(l0, sizeof(l0), "DHT11: Erreur");
            }
            std::snprintf(l1, sizeof(l1), "S:%3.0f%% Eau:%3.0f%%", s.soil_pct, s.water_pct);
            break;
        case 1:
            std::snprintf(
                l0,
                sizeof(l0),
                "Mode:%s Pl:%c",
                controller.isNightMode() ? "Nuit" : "Jour",
                s.raining ? 'O' : 'N'
            );
            std::snprintf(
                l1,
                sizeof(l1),
                "P:%c V:%c L:%c D:%c",
                out.pompe ? '1' : '0',
                out.ventilateur ? '1' : '0',
                out.led ? '1' : '0',
                out.porte ? 'O' : 'F'
            );
            break;
        case 2:
            if (s.distance_cm >= 0) {
                std::snprintf(l0, sizeof(l0), "Dist:%3dcm Arm:%c", s.distance_cm, controller.isAlarmArmed() ? '1' : '0');
            } else {
                std::snprintf(l0, sizeof(l0), "Dist: ---  Arm:%c", controller.isAlarmArmed() ? '1' : '0');
            }
            std::snprintf(
                l1,
                sizeof(l1),
                "WF:%s RPC:%s",
                (WiFi.status() == WL_CONNECTED) ? "OK " : "OFF",
                server_online ? "OK" : "LOC"
            );
            break;
        default: {
            const NightForecast& fc = controller.forecast();
            if (fc.valid) {
                std::snprintf(l0, sizeof(l0), "Nuit prev:%4.1fC", fc.temperature_night_c);
                std::snprintf(l1, sizeof(l1), "HR:%3.0f%% Arr:%lu", fc.humidity_night_pct, static_cast<unsigned long>(controller.irrigationCount()));
            } else {
                std::snprintf(l0, sizeof(l0), "Arrosages: %lu", static_cast<unsigned long>(controller.irrigationCount()));
                std::snprintf(l1, sizeof(l1), "Coupure60s: %lu", static_cast<unsigned long>(controller.pumpSafetyCutoffs()));
            }
            break;
        }
    }
    writeLcdLines(l0, l1);
}

void printSerialStatus() {
    const SensorSnapshot& s = controller.sensors();
    const ActuatorOutputs& out = controller.outputs();
    Serial.println(F("=== ETAT SMART FARM ==="));
    Serial.printf("WiFi: %s | Serveur RPC: %s (HTTP %d)\n",
                  (WiFi.status() == WL_CONNECTED) ? "OK" : "Hors ligne",
                  server_online ? "OK" : "Mode local",
                  last_rpc_http_code);
    Serial.printf("Air: %.1f C, %.0f %% (DHT valid=%d, errs=%lu)\n",
                  s.temperature_c, s.humidity_pct, s.dht_valid ? 1 : 0,
                  static_cast<unsigned long>(s.dht_error_count));
    Serial.printf("Sol: %.0f %% (raw=%d) | Eau: %.0f %% (raw=%d, bas=%d)\n",
                  s.soil_pct, s.soil_raw, s.water_pct, s.water_raw,
                  controller.isWaterLow() ? 1 : 0);
    Serial.printf("Lumiere: raw=%d (nuit=%d) | Pluie: raw=%d (%s)\n",
                  s.light_raw, controller.isNightMode() ? 1 : 0,
                  s.rain_raw, s.raining ? "OUI" : "NON");
    Serial.printf("PIR: raw=%d conf=%d | Dist=%d cm\n",
                  s.pir_raw ? 1 : 0, s.pir_confirmed ? 1 : 0, s.distance_cm);
    Serial.printf("Sorties -> alarme:%d pompe:%d led:%d vent:%d porte:%s | armed=%d\n",
                  out.alarme ? 1 : 0, out.pompe ? 1 : 0, out.led ? 1 : 0,
                  out.ventilateur ? 1 : 0, out.porte ? "OUVERTE" : "FERMEE",
                  controller.isAlarmArmed() ? 1 : 0);
}

void printSerialReport() {
    char buf[512];
    controller.nightReport().formatNightReport(buf, sizeof(buf), controller.forecast());
    Serial.println(F("======================="));
    Serial.println(buf);
    Serial.println(F("--- Derniers evenements ---"));
    const EventRingBuffer& evts = controller.events();
    size_t n = evts.count();
    size_t show = (n < 15) ? n : 15;
    for (size_t i = 0; i < show; ++i) {
        FarmEvent e;
        if (evts.getNewest(i, &e)) {
            Serial.printf("  [%lus] %-18s val=%.1f (%s)\n",
                          static_cast<unsigned long>(e.uptime_ms / 1000UL),
                          eventTypeName(e.type),
                          e.value,
                          e.detail);
        }
    }
    Serial.println(F("======================="));
}

void executeSerialCommand(const char* cmd, uint32_t now_ms) {
    if (std::strcmp(cmd, "help") == 0) {
        Serial.println(F("Commandes : help | status | calib | report | arm | disarm | ack | test <pump|fan|led|door|alarm|stop>"));
    } else if (std::strcmp(cmd, "status") == 0) {
        printSerialStatus();
    } else if (std::strcmp(cmd, "calib") == 0) {
        calib_stream_enabled = !calib_stream_enabled;
        Serial.printf("[CLI] Flux calibration %s\n", calib_stream_enabled ? "ACTIVE" : "DESACTIVE");
    } else if (std::strcmp(cmd, "report") == 0) {
        printSerialReport();
    } else if (std::strcmp(cmd, "arm") == 0) {
        controller.setAlarmArmed(true, now_ms, currentEpochSeconds());
        Serial.println(F("[CLI] Alarme armee."));
    } else if (std::strcmp(cmd, "disarm") == 0) {
        controller.setAlarmArmed(false, now_ms, currentEpochSeconds());
        Serial.println(F("[CLI] Alarme desarmee."));
    } else if (std::strcmp(cmd, "ack") == 0) {
        controller.onButtonLongPress(now_ms, currentEpochSeconds());
        Serial.println(F("[CLI] Alarmes et verrouillages acquittes."));
    } else if (std::strcmp(cmd, "test stop") == 0) {
        active_test = TEST_NONE;
        buzzer.stop();
        buzzer.setMode(controller.soundMode(), now_ms);
        Serial.println(F("[TEST] Arrete."));
    } else if (std::strcmp(cmd, "test pump") == 0) {
        if (controller.isWaterLow()) {
            Serial.println(F("[TEST] Refuse : reservoir bas (<20%), securite anti-marche a sec active."));
        } else {
            active_test = TEST_PUMP;
            active_test_start_ms = now_ms;
            Serial.println(F("[TEST] Pompe ON pour 3 s."));
        }
    } else if (std::strcmp(cmd, "test fan") == 0) {
        active_test = TEST_FAN;
        active_test_start_ms = now_ms;
        Serial.println(F("[TEST] Ventilateur ON pour 3 s."));
    } else if (std::strcmp(cmd, "test led") == 0) {
        active_test = TEST_LED;
        active_test_start_ms = now_ms;
        Serial.println(F("[TEST] LED ON pour 3 s."));
    } else if (std::strcmp(cmd, "test door") == 0) {
        active_test = TEST_DOOR;
        active_test_start_ms = now_ms;
        Serial.println(F("[TEST] Porte OUVERTE (80 deg) pour 3 s."));
    } else if (std::strcmp(cmd, "test alarm") == 0) {
        active_test = TEST_ALARM;
        active_test_start_ms = now_ms;
        buzzer.playTestTone(880, kBenchTestDurationMs, now_ms);
        Serial.println(F("[TEST] Buzzer + LED pour 3 s."));
    } else if (cmd[0] != '\0') {
        Serial.printf("[CLI] Commande inconnue : '%s' (taper 'help')\n", cmd);
    }
}

void handleSerialCli(uint32_t now_ms) {
    while (Serial.available() > 0) {
        char c = static_cast<char>(Serial.read());
        if (c == '\r' || c == '\n') {
            if (cli_len > 0) {
                cli_buf[cli_len] = '\0';
                executeSerialCommand(cli_buf, now_ms);
                cli_len = 0;
            }
        } else if (cli_len + 1 < sizeof(cli_buf)) {
            cli_buf[cli_len++] = c;
        }
    }
}

}  // namespace

void setup() {
    Serial.begin(115200);

    // Initialisation sûre des actionneurs AVANT toute logique
    pinMode(PIN_RELAY_PUMP, OUTPUT);
    digitalWrite(PIN_RELAY_PUMP, LOW);

    pinMode(PIN_LED, OUTPUT);
    digitalWrite(PIN_LED, LOW);

    pinMode(PIN_FAN_IN_PLUS, OUTPUT);
    pinMode(PIN_FAN_IN_MINUS, OUTPUT);
    digitalWrite(PIN_FAN_IN_PLUS, LOW);
    digitalWrite(PIN_FAN_IN_MINUS, LOW);

    pinMode(PIN_ULTRASONIC_TRIG, OUTPUT);
    digitalWrite(PIN_ULTRASONIC_TRIG, LOW);
    pinMode(PIN_ULTRASONIC_ECHO, INPUT);

    pinMode(PIN_PIR, INPUT);
    pinMode(PIN_BUTTON, INPUT_PULLUP);

    pinMode(PIN_SOIL_HUMIDITY, INPUT);
    pinMode(PIN_WATER_LEVEL, INPUT);
    pinMode(PIN_PHOTORESISTOR, INPUT);
    pinMode(PIN_STEAM_RAIN, INPUT);

#if SMARTFARM_DHT_ADAFRUIT
    dhtSensor.begin();
#endif

    // Timer 0 pour le servomoteur ; canal LEDC 4 pour le buzzer (sans conflit)
    ESP32PWM::allocateTimer(0);
    doorServo.setPeriodHertz(50);
    doorServo.attach(PIN_SERVO_DOOR, 500, 2400);
    doorServo.write(SERVO_CLOSED_ANGLE);

    buzzer.begin(PIN_BUZZER, BUZZER_LEDC_CHANNEL);

    Wire.begin();
    lcd.init();
    lcd.backlight();
    lcd.clear();
    writeLcdLines("SmartFarm EILCO", "Initialisation..");

    uint32_t now = millis();
    controller.init(buildFarmConfig(), now, 0);

    connectWiFiInitial();

    // Première lecture immédiate pour initialiser les états avant la boucle
    readAllSensors(millis());
    controller.step(millis(), currentEpochSeconds(), server_online);
    applyHardwareOutputs(controller.outputs(), millis());

    last_sensor_read_ms = millis();
    last_rpc_tick_ms = millis();
    last_telegram_report_ms = millis();

    Serial.println(F("[BOOT] Smart Farm prete. Taper 'help' pour les commandes serie."));
}

void loop() {
    uint32_t now = millis();

    handleSerialCli(now);
    updateButton(now);

    if (static_cast<uint32_t>(now - last_sensor_read_ms) >= SENSOR_READ_INTERVAL_MS) {
        last_sensor_read_ms = now;
        readAllSensors(now);
    }

    controller.step(now, currentEpochSeconds(), server_online);
    if (active_test == TEST_NONE) {
        buzzer.setMode(controller.soundMode(), now);
    }
    buzzer.update(now);
    applyHardwareOutputs(controller.outputs(), now);

    maintainWiFi(now);
    sendRpcTick(now);
    processTelegramNotifications(now);
    updateLcd(now);
}
