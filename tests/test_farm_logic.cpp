#include "config.h"
#include "farm_logic.h"
#include "rpc_protocol.h"

#include <cassert>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>

namespace {

SensorSnapshot makeBaseSensors() {
    SensorSnapshot s;
    s.dht_valid = true;
    s.temperature_c = 21.0f;
    s.humidity_pct = 55.0f;
    s.dht_error_count = 0;
    s.soil_raw = 1800;   // ~60 % humide (dans 300..2800)
    s.water_raw = 2000;  // ~69 % plein (dans 200..2800)
    s.light_raw = 2000;  // Jour
    s.rain_raw = 100;    // Pas de pluie
    s.distance_cm = 30;  // Hors zone mangeoire
    s.pir_raw = false;
    return s;
}

FarmConfig makeTestConfig() {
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

// T01 : Moyenne glissante sur 10 échantillons + arrosage auto avec hystérésis
void test_T01_soil_rolling_average_and_irrigation() {
    FarmController fc;
    fc.init(makeTestConfig(), 1000, 1700000000);

    SensorSnapshot s = makeBaseSensors();
    s.soil_raw = 2000;  // ~68 %
    for (int i = 0; i < 10; ++i) {
        fc.updateSensors(s, 1000 + i * 2000U, 1700000000);
        fc.step(1000 + i * 2000U, 1700000000, true);
        assert(!fc.outputs().pompe);
    }

    // Un seul pic sec ne déclenche pas la pompe grâce à la moyenne glissante sur 10 mesures
    s.soil_raw = 300;  // 0 %
    fc.updateSensors(s, 25000, 1700000025);
    fc.step(25000, 1700000025, true);
    assert(fc.sensors().soil_pct > 50.0f);
    assert(!fc.outputs().pompe);

    // 9 autres lectures sèches font passer la moyenne sous 30 % -> arrosage démarre
    for (int i = 0; i < 9; ++i) {
        fc.updateSensors(s, 27000 + i * 2000U, 1700000030);
        fc.step(27000 + i * 2000U, 1700000030, true);
    }
    assert(fc.sensors().soil_pct < 30.0f);
    assert(fc.outputs().pompe);
    assert(fc.irrigationCount() == 1);

    // Dans la bande d'hystérésis (40 %), la pompe reste active
    s.soil_raw = 1300;  // (1300-300)/2500 = 40 %
    for (int i = 0; i < 10; ++i) {
        fc.updateSensors(s, 50000 + i * 1000U, 1700000050);
        fc.step(50000 + i * 1000U, 1700000050, true);
    }
    assert(fc.sensors().soil_pct >= 30.0f && fc.sensors().soil_pct < 50.0f);
    assert(fc.outputs().pompe);

    // Au-dessus de 50 % -> arrêt de la pompe
    s.soil_raw = 1800;  // 60 %
    for (int i = 0; i < 10; ++i) {
        fc.updateSensors(s, 65000 + i * 1000U, 1700000065);
        fc.step(65000 + i * 1000U, 1700000065, true);
    }
    assert(fc.sensors().soil_pct >= 50.0f);
    assert(!fc.outputs().pompe);
}

// T02 : Niveau d'eau bas (< 20 %), coupure immédiate, hystérésis 35 % et blocage RPC
void test_T02_water_level_hysteresis_and_dry_run_block() {
    FarmController fc;
    fc.init(makeTestConfig(), 0, 1700000000);

    SensorSnapshot s = makeBaseSensors();
    s.soil_raw = 400;   // 4 % -> sol très sec
    s.water_raw = 1800; // ~61.5 % -> eau suffisante
    fc.updateSensors(s, 1000, 1700000001);
    fc.step(1000, 1700000001, true);
    assert(fc.outputs().pompe);
    assert(!fc.isWaterLow());

    // Baisse sous 20 % (200 + 0.15 * 2600 = 590 -> 15 %)
    s.water_raw = 590;
    fc.updateSensors(s, 3000, 1700000003);
    fc.step(3000, 1700000003, true);
    assert(fc.isWaterLow());
    assert(!fc.outputs().pompe);
    assert(fc.soundMode() == SOUND_WATER_LOW);
    assert(fc.consumePendingWaterLowAlert());
    assert(!fc.consumePendingWaterLowAlert());

    // Même un ordre distant RPC ne doit pas faire tourner la pompe à vide
    RpcResponse rpc;
    assert(parseRpcResponseJson("{\"status\":\"ok\",\"function\":\"set_output\",\"kwargs\":{\"name\":\"pompe\",\"on\":true}}", &rpc));
    fc.applyRpcAction(rpc, 4000, 1700000004);
    fc.step(4000, 1700000004, true);
    assert(!fc.outputs().pompe);

    // Remontée à 27 % (entre 20 % et 35 %) -> reste verrouillé par hystérésis
    s.water_raw = 900;  // 26.9 %
    fc.updateSensors(s, 5000, 1700000005);
    fc.step(5000, 1700000005, true);
    assert(fc.isWaterLow());
    assert(!fc.outputs().pompe);

    // Remontée >= 35 % (200 + 0.40 * 2600 = 1240 -> 40 %) -> réautorise l'arrosage
    s.water_raw = 1240;
    fc.updateSensors(s, 7000, 1700000007);
    fc.step(7000, 1700000007, true);
    assert(!fc.isWaterLow());
    assert(fc.soundMode() == SOUND_NONE);
    assert(fc.outputs().pompe);
}

// T03 : Temporisation sécurité pompe 60 s + gestion du débordement millis() à 49,7 jours
void test_T03_pump_60s_safety_cutoff_and_millis_rollover() {
    FarmController fc;
    uint32_t t0 = 0xFFFFFF00U;  // 256 ms avant le débordement uint32_t
    fc.init(makeTestConfig(), t0, 1700000000);

    SensorSnapshot s = makeBaseSensors();
    s.soil_raw = 400;   // sec
    s.water_raw = 2200; // plein
    fc.updateSensors(s, t0 + 100U, 1700000000);
    fc.step(t0 + 100U, 1700000000, true);
    assert(fc.outputs().pompe);

    // À t0 + 100 + 59999 ms (après passage par 0), la pompe tourne encore
    uint32_t just_before = (t0 + 100U) + 59999U;
    fc.step(just_before, 1700000060, true);
    assert(fc.outputs().pompe);
    assert(!fc.isPumpInCooldown());

    // À exactement 60000 ms, coupure sécurité + cooldown 120 s
    uint32_t cutoff_t = (t0 + 100U) + 60000U;
    fc.step(cutoff_t, 1700000061, true);
    assert(!fc.outputs().pompe);
    assert(fc.isPumpInCooldown());
    assert(fc.pumpSafetyCutoffs() == 1);

    // Pendant le cooldown, un ordre distant RPC ne peut pas relancer la pompe
    RpcResponse rpc;
    assert(parseRpcResponseJson("{\"status\":\"ok\",\"function\":\"set_output\",\"kwargs\":{\"name\":\"pompe\",\"on\":true}}", &rpc));
    fc.applyRpcAction(rpc, cutoff_t + 5000U, 1700000066);
    fc.step(cutoff_t + 5000U, 1700000066, true);
    assert(!fc.outputs().pompe);

    // Après 120 s de repos, le cooldown est levé et la pompe redémarre (sol toujours sec)
    uint32_t after_cooldown = cutoff_t + 120000U;
    fc.step(after_cooldown, 1700000181, true);
    assert(!fc.isPumpInCooldown());
    assert(fc.outputs().pompe);
}

// T04 : Pluie détectée suspend l'arrosage automatique
void test_T04_rain_blocks_auto_irrigation() {
    FarmController fc;
    fc.init(makeTestConfig(), 1000, 1700000000);

    SensorSnapshot s = makeBaseSensors();
    s.soil_raw = 400;   // sec
    s.rain_raw = 1200;  // pluie >= 800
    fc.updateSensors(s, 1000, 1700000001);
    fc.step(1000, 1700000001, true);
    assert(fc.sensors().raining);
    assert(!fc.outputs().pompe);

    // Baisse à 600 (hystérésis : reste en pluie tant que > 500)
    s.rain_raw = 600;
    fc.updateSensors(s, 3000, 1700000003);
    fc.step(3000, 1700000003, true);
    assert(fc.sensors().raining);
    assert(!fc.outputs().pompe);

    // Baisse à 300 (<= 500) -> pluie terminée -> arrosage démarre
    s.rain_raw = 300;
    fc.updateSensors(s, 5000, 1700000005);
    fc.step(5000, 1700000005, true);
    assert(!fc.sensors().raining);
    assert(fc.outputs().pompe);
}

// T05 : Luminosité, hystérésis mode nuit et éclairage veilleuse
void test_T05_luminosity_night_mode_and_led_hysteresis() {
    FarmController fc;
    fc.init(makeTestConfig(), 1000, 1700000000);

    SensorSnapshot s = makeBaseSensors();
    s.light_raw = 1800;  // Jour
    fc.updateSensors(s, 1000, 1700000001);
    fc.step(1000, 1700000001, true);
    assert(!fc.isNightMode());
    assert(!fc.outputs().led);

    // Pénombre intermédiaire (500, > 400) -> reste en mode jour
    s.light_raw = 500;
    fc.updateSensors(s, 3000, 1700000003);
    fc.step(3000, 1700000003, true);
    assert(!fc.isNightMode());
    assert(!fc.outputs().led);

    // Nuit (300 <= 400) -> veilleuse ON
    s.light_raw = 300;
    fc.updateSensors(s, 5000, 1700000005);
    fc.step(5000, 1700000005, true);
    assert(fc.isNightMode());
    assert(fc.outputs().led);

    // Override RPC LED OFF pendant la nuit
    RpcResponse rpc;
    assert(parseRpcResponseJson("{\"status\":\"ok\",\"function\":\"set_output\",\"kwargs\":{\"name\":\"led\",\"on\":false}}", &rpc));
    fc.applyRpcAction(rpc, 6000, 1700000006);
    fc.step(6000, 1700000006, true);
    assert(!fc.outputs().led);

    // Retour au jour (800 >= 700) -> fin mode nuit + rapport nocturne prêt
    s.light_raw = 800;
    fc.updateSensors(s, 9000, 1700000009);
    fc.step(9000, 1700000009, true);
    assert(!fc.isNightMode());
    assert(!fc.outputs().led);
    NightReportStats rep;
    assert(fc.consumePendingNightReport(&rep));
}

// T06 : Ventilation automatique par hystérésis, sécurité durée et température anormale
void test_T06_temperature_fan_hysteresis_safety_and_anomaly() {
    FarmController fc;
    fc.init(makeTestConfig(), 1000, 1700000000);

    SensorSnapshot s = makeBaseSensors();
    s.temperature_c = 25.0f;
    fc.updateSensors(s, 1000, 1700000001);
    fc.step(1000, 1700000001, true);
    assert(!fc.outputs().ventilateur);
    assert(!fc.isTempAnomaly());

    // >= 29 °C -> ventilateur ON
    s.temperature_c = 29.5f;
    fc.updateSensors(s, 3000, 1700000003);
    fc.step(3000, 1700000003, true);
    assert(fc.outputs().ventilateur);

    // 27.5 °C (entre 26 et 29) -> reste ON par hystérésis
    s.temperature_c = 27.5f;
    fc.updateSensors(s, 5000, 1700000005);
    fc.step(5000, 1700000005, true);
    assert(fc.outputs().ventilateur);

    // >= 32 °C -> alerte anomalie thermique (FC2) + sécurité durée max ventilateur
    s.temperature_c = 33.0f;
    fc.updateSensors(s, 7000, 1700000007);
    fc.step(7000, 1700000007, true);
    assert(fc.isTempAnomaly());
    assert(fc.outputs().ventilateur);

    fc.step(3000 + 300000U, 1700000303, true);
    assert(!fc.outputs().ventilateur);
    assert(fc.isFanInCooldown());

    // Après cooldown et température normale (24 °C), tout redevient normal
    s.temperature_c = 24.0f;
    fc.updateSensors(s, 303000U + 60000U, 1700000363);
    fc.step(303000U + 60000U, 1700000363, true);
    assert(!fc.isFanInCooldown());
    assert(!fc.isTempAnomaly());
    assert(!fc.outputs().ventilateur);
}

// T07 : Détection PIR nocturne (warmup, confirmation 300 ms, cooldown Telegram 60 s, fermeture porte)
void test_T07_pir_night_only_warmup_confirmation_cooldown_and_door_lock() {
    FarmController fc;
    fc.init(makeTestConfig(), 0, 1700000000);

    SensorSnapshot s = makeBaseSensors();
    s.light_raw = 200;  // Nuit
    s.pir_raw = true;
    // Pendant la chauffe PIR (< 5000 ms) : pas d'alarme
    fc.updateSensors(s, 1000, 1700000001);
    fc.step(1000, 1700000001, true);
    assert(!fc.outputs().alarme);

    // De jour après warmup : PIR ignoré (SADT A2 -> A3)
    s.light_raw = 2000;
    fc.updateSensors(s, 6000, 1700000006);
    fc.updateSensors(s, 6500, 1700000006);
    fc.step(6500, 1700000006, true);
    assert(!fc.isNightMode());
    assert(!fc.outputs().alarme);

    // La nuit, porte ouverte puis mouvement confirmé >= 300 ms
    s.light_raw = 200;
    s.pir_raw = false;
    s.distance_cm = 4;  // Ouvre la porte mangeoire
    fc.updateSensors(s, 8000, 1700000008);
    fc.step(8000, 1700000008, true);
    assert(fc.outputs().porte);

    s.pir_raw = true;
    fc.updateSensors(s, 9000, 1700000009);
    fc.step(9000, 1700000009, true);
    assert(!fc.outputs().alarme);  // 0 ms < 300 ms confirmation

    fc.updateSensors(s, 9350, 1700000009);
    fc.step(9350, 1700000009, true);
    assert(fc.outputs().alarme);
    assert(fc.soundMode() == SOUND_PIR_INTRUSION);
    assert(!fc.outputs().porte);  // Sécurité : ferme la porte en alarme
    assert(fc.consumePendingPirAlert(9350));

    // Fin du mouvement -> extinction auto après 60 s (alarm_max_duration_ms)
    s.pir_raw = false;
    fc.updateSensors(s, 10000, 1700000010);
    fc.step(10000, 1700000010, true);
    assert(fc.outputs().alarme);

    fc.step(9350 + 60000U, 1700000069, true);
    assert(!fc.outputs().alarme);

    // Vérifier anti-spam Telegram 60 s : nouvelle alerte à 40 s (30 s après 9350 -> bloquée)
    // puis à 70 s (> 60 s après 9350 -> autorisée)
    FarmController fc2;
    fc2.init(makeTestConfig(), 0, 1700000000);
    SensorSnapshot s2 = makeBaseSensors();
    s2.light_raw = 200;
    s2.pir_raw = true;
    fc2.updateSensors(s2, 6000, 1700000006);
    fc2.updateSensors(s2, 6400, 1700000006);
    fc2.step(6400, 1700000006, true);
    assert(fc2.consumePendingPirAlert(6400));

    // Acquittement bouton puis redéclenchement à t=25000 (18,6 s < 60 s)
    assert(fc2.onButtonShortPress(7000, 1700000007) == BTN_SILENCED_ALARM);
    s2.pir_raw = false;
    fc2.updateSensors(s2, 18000, 1700000018);
    s2.pir_raw = true;
    fc2.updateSensors(s2, 24000, 1700000024);
    fc2.updateSensors(s2, 24400, 1700000024);
    fc2.step(24400, 1700000024, true);
    assert(fc2.outputs().alarme);
    assert(!fc2.consumePendingPirAlert(24400));  // Cooldown 60 s respecté !

    // Nouveau cycle après 60 s (t = 90000)
    assert(fc2.onButtonShortPress(25000, 1700000025) == BTN_SILENCED_ALARM);
    s2.pir_raw = false;
    fc2.updateSensors(s2, 85000, 1700000085);
    s2.pir_raw = true;
    fc2.updateSensors(s2, 90000, 1700000090);
    fc2.updateSensors(s2, 90400, 1700000090);
    fc2.step(90400, 1700000090, true);
    assert(fc2.consumePendingPirAlert(90400));
}

// T08 : Bouton poussoir (arrêt alarme, silence eau basse, armer/désarmer, appui long)
void test_T08_button_short_and_long_press() {
    FarmController fc;
    fc.init(makeTestConfig(), 0, 1700000000);

    // Hors alarme : désarme puis réarme
    assert(fc.isAlarmArmed());
    assert(fc.onButtonShortPress(1000, 1700000001) == BTN_DISARMED);
    assert(!fc.isAlarmArmed());
    assert(fc.onButtonShortPress(2000, 1700000002) == BTN_ARMED);
    assert(fc.isAlarmArmed());

    // Eau basse : appui court met en sourdine
    SensorSnapshot s = makeBaseSensors();
    s.water_raw = 300;  // < 20 %
    fc.updateSensors(s, 3000, 1700000003);
    fc.step(3000, 1700000003, true);
    assert(fc.soundMode() == SOUND_WATER_LOW);
    assert(fc.onButtonShortPress(3500, 1700000003) == BTN_MUTED_WATER);
    assert(fc.soundMode() == SOUND_NONE);

    // Alarme serveur active : appui court coupe immédiatement l'alarme
    RpcResponse rpc;
    assert(parseRpcResponseJson("{\"status\":\"ok\",\"function\":\"alert\",\"kwargs\":{\"on\":true,\"reason\":\"renard\",\"name\":\"alarme\"}}", &rpc));
    fc.applyRpcAction(rpc, 4000, 1700000004);
    fc.step(4000, 1700000004, true);
    assert(fc.outputs().alarme);
    assert(fc.soundMode() == SOUND_SERVER_ALERT);
    assert(fc.onButtonShortPress(4500, 1700000004) == BTN_SILENCED_ALARM);
    assert(!fc.outputs().alarme);

    // Appui long réinitialise tout
    assert(fc.onButtonLongPress(6000, 1700000006) == BTN_LONG_RESET);
    assert(!fc.outputs().alarme);
    assert(!fc.isPumpInCooldown());
}

// T09 : Mangeoire automatique par ultrasons et servomoteur
void test_T09_feeder_ultrasonic_and_servo_door() {
    FarmController fc;
    fc.init(makeTestConfig(), 0, 1700000000);

    SensorSnapshot s = makeBaseSensors();
    s.distance_cm = -1;  // Timeout ignoré
    fc.updateSensors(s, 1000, 1700000001);
    fc.step(1000, 1700000001, true);
    assert(!fc.outputs().porte);

    // Animal détecté entre 2 et 7 cm -> ouverture porte
    s.distance_cm = 5;
    fc.updateSensors(s, 2000, 1700000002);
    fc.step(2000, 1700000002, true);
    assert(fc.outputs().porte);

    // Animal s'éloigne : maintien pendant 3 s (feeder_hold_ms)
    s.distance_cm = 20;
    fc.updateSensors(s, 4000, 1700000004);
    fc.step(4000, 1700000004, true);
    assert(fc.outputs().porte);

    // À 2000 + 3000 = 5000 ms -> fermeture
    fc.step(5000, 1700000005, true);
    assert(!fc.outputs().porte);
}

// T10 : Contrat JSON POST /rpc (sérialisation et parsing de toutes les réponses)
void test_T10_rpc_serialization_and_response_parsing() {
    FarmController fc;
    fc.init(makeTestConfig(), 1000, 1700000000);
    SensorSnapshot s = makeBaseSensors();
    fc.updateSensors(s, 1000, 1700000001);
    fc.step(1000, 1700000001, true);

    char json[768];
    size_t n = buildTickRequestJson(fc.sensors(), fc.outputs(), fc.statusMeta(), json, sizeof(json));
    assert(n > 0);
    assert(std::strstr(json, "\"function\":\"tick\"") != nullptr);
    assert(std::strstr(json, "\"temperature_c\":21.00") != nullptr);
    assert(std::strstr(json, "\"humidity_pct\":55.0") != nullptr);
    assert(std::strstr(json, "\"components\":{\"alarme\":false,\"pompe\":false,\"led\":false,\"ventilateur\":false,\"porte\":false}") != nullptr);

    // En cas d'erreur DHT11, temperature_c et humidity_pct doivent être absents tous les deux
    s.dht_valid = false;
    s.dht_error_count = 5;
    fc.updateSensors(s, 3000, 1700000003);
    n = buildTickRequestJson(fc.sensors(), fc.outputs(), fc.statusMeta(), json, sizeof(json));
    assert(n > 0);
    assert(std::strstr(json, "\"temperature_c\"") == nullptr);
    assert(std::strstr(json, "\"humidity_pct\"") == nullptr);

    // Parsing noop avec prévision météo
    RpcResponse resp;
    assert(parseRpcResponseJson(
        "{\"status\":\"ok\",\"function\":\"noop\",\"kwargs\":{\"temperature_night_c\":11.4,\"humidity_night_pct\":76.5,\"cycle_date\":\"2026-12-14\"}}",
        &resp
    ));
    assert(resp.status_ok);
    assert(resp.type == RPC_NOOP);
    assert(resp.has_forecast);
    assert(std::fabs(resp.temperature_night_c - 11.4f) < 0.01f);
    assert(std::fabs(resp.humidity_night_pct - 76.5f) < 0.01f);
    assert(std::strcmp(resp.cycle_date, "2026-12-14") == 0);
    fc.applyRpcAction(resp, 4000, 1700000004);
    assert(fc.forecast().valid);

    // Parsing set_output pour les 5 composants + exécution
    const char* comps[] = {"pompe", "led", "ventilateur", "porte", "alarme"};
    for (int i = 0; i < 5; ++i) {
        char payload[256];
        std::snprintf(
            payload,
            sizeof(payload),
            "{\"status\":\"ok\",\"function\":\"set_output\",\"kwargs\":{\"name\":\"%s\",\"on\":true}}",
            comps[i]
        );
        assert(parseRpcResponseJson(payload, &resp));
        assert(resp.status_ok && resp.type == RPC_SET_OUTPUT && resp.has_on && resp.on);
        assert(std::strcmp(resp.name, comps[i]) == 0);
    }

    // Parsing alert sans "name" ni "reason" (ex: Telegram /alert on)
    assert(parseRpcResponseJson("{\"status\":\"ok\",\"function\":\"alert\",\"kwargs\":{\"on\":true}}", &resp));
    assert(resp.status_ok && resp.type == RPC_ALERT && resp.on);
    assert(std::strcmp(resp.name, "alarme") == 0);

    // Parsing erreur serveur
    assert(parseRpcResponseJson("{\"status\":\"error\",\"function\":\"noop\",\"kwargs\":{\"detail\":\"unknown function\"}}", &resp));
    assert(!resp.status_ok);
    assert(std::strcmp(resp.detail, "unknown function") == 0);

    // JSON invalide rejeté
    assert(!parseRpcResponseJson("{invalid", &resp));
    assert(!parseRpcResponseJson("{\"status\":\"ok\"}", &resp));
}

// T11 : Mode autonome hors ligne et extinction sécurisée d'une alarme serveur sans réseau
void test_T11_offline_fallback_and_server_alarm_timeout() {
    FarmController fc;
    fc.init(makeTestConfig(), 0, 1700000000);

    SensorSnapshot s = makeBaseSensors();
    s.soil_raw = 400;   // Sec
    s.light_raw = 250;  // Nuit
    fc.updateSensors(s, 1000, 1700000001);

    RpcResponse alert_on;
    assert(parseRpcResponseJson(
        "{\"status\":\"ok\",\"function\":\"alert\",\"kwargs\":{\"on\":true,\"reason\":\"renard\",\"name\":\"alarme\"}}",
        &alert_on
    ));
    fc.applyRpcAction(alert_on, 1000, 1700000001);
    fc.step(1000, 1700000001, true);
    assert(fc.outputs().alarme);
    assert(fc.outputs().pompe);  // Arrosage autonome fonctionne en parallèle
    assert(fc.outputs().led);

    // Le serveur disparaît : après alarm_max_duration_ms (60 s), la sirène distante s'éteint
    fc.step(65000, 1700000065, false);
    assert(!fc.outputs().alarme);
}

// T12 : Journal circulaire d'événements et rapport nocturne complet
void test_T12_events_and_night_report() {
    FarmController fc;
    fc.init(makeTestConfig(), 0, 1700000000);

    // Entrée dans la nuit
    SensorSnapshot s = makeBaseSensors();
    s.light_raw = 200;
    s.temperature_c = 3.0f;  // Anomalie basse (<= 4 °C)
    s.humidity_pct = 82.0f;
    s.soil_raw = 400;        // Déclenche arrosage
    fc.updateSensors(s, 6000, 1700000006);
    fc.step(6000, 1700000006, true);

    // Intrusion PIR la nuit
    s.pir_raw = true;
    fc.updateSensors(s, 7000, 1700000007);
    fc.updateSensors(s, 7400, 1700000007);
    fc.step(7400, 1700000007, true);

    // Prévision météo serveur
    RpcResponse fc_resp;
    assert(parseRpcResponseJson(
        "{\"status\":\"ok\",\"function\":\"noop\",\"kwargs\":{\"temperature_night_c\":9.2,\"humidity_night_pct\":80.0,\"cycle_date\":\"2026-12-14\"}}",
        &fc_resp
    ));
    fc.applyRpcAction(fc_resp, 8000, 1700000008);

    // Lever du jour -> rapport nocturne généré
    s.light_raw = 1200;
    s.pir_raw = false;
    s.temperature_c = 12.0f;
    fc.updateSensors(s, 12000, 1700000012);
    fc.step(12000, 1700000012, true);

    NightReportStats rep;
    assert(fc.consumePendingNightReport(&rep));
    assert(!rep.active);
    assert(rep.has_climate_samples);
    assert(std::fabs(rep.min_temp_c - 3.0f) < 0.01f);
    assert(rep.irrigation_count == 1);
    assert(rep.pir_intrusions == 1);
    assert(rep.temp_anomalies == 1);

    char txt[512];
    size_t len = rep.formatNightReport(txt, sizeof(txt), fc.forecast());
    assert(len > 0);
    assert(std::strstr(txt, "Rapport nocturne (termine)") != nullptr);
    assert(std::strstr(txt, "Arrosages: 1") != nullptr);
    assert(std::strstr(txt, "Intrusions PIR: 1") != nullptr);
    assert(std::strstr(txt, "Prevision serveur") != nullptr);

    // Vérifier le comportement circulaire de EventRingBuffer au-delà de 64 événements
    EventRingBuffer ring;
    for (int i = 0; i < 80; ++i) {
        ring.push(1700000000 + i, static_cast<uint32_t>(i * 100), EVT_BOOT, static_cast<float>(i), "ring");
    }
    assert(ring.count() == EventRingBuffer::kCapacity);
    FarmEvent newest;
    FarmEvent oldest;
    assert(ring.getNewest(0, &newest) && static_cast<int>(newest.value) == 79);
    assert(ring.getOldest(0, &oldest) && static_cast<int>(oldest.value) == 16);
}

int runCliMode(int argc, char** argv) {
    if (std::strcmp(argv[1], "--emit-tick") == 0) {
        FarmController fc;
        fc.init(makeTestConfig(), 1000, 1700000000);
        SensorSnapshot s = makeBaseSensors();
        s.temperature_c = 18.2f;
        s.humidity_pct = 64.0f;
        fc.updateSensors(s, 1000, 1700000001);
        fc.step(1000, 1700000001, true);

        ActuatorOutputs out = fc.outputs();
        if (argc >= 7) {
            out.alarme = (std::atoi(argv[2]) != 0);
            out.pompe = (std::atoi(argv[3]) != 0);
            out.led = (std::atoi(argv[4]) != 0);
            out.ventilateur = (std::atoi(argv[5]) != 0);
            out.porte = (std::atoi(argv[6]) != 0);
        }

        char json[768];
        size_t n = buildTickRequestJson(fc.sensors(), out, fc.statusMeta(), json, sizeof(json));
        if (n == 0) {
            return 2;
        }
        std::printf("%s\n", json);
        return 0;
    }

    if (std::strcmp(argv[1], "--emit-tick-no-dht") == 0) {
        FarmController fc;
        fc.init(makeTestConfig(), 1000, 1700000000);
        SensorSnapshot s = makeBaseSensors();
        s.dht_valid = false;
        s.dht_error_count = 3;
        fc.updateSensors(s, 1000, 1700000001);
        fc.step(1000, 1700000001, true);

        char json[768];
        size_t n = buildTickRequestJson(fc.sensors(), fc.outputs(), fc.statusMeta(), json, sizeof(json));
        if (n == 0) {
            return 2;
        }
        std::printf("%s\n", json);
        return 0;
    }

    if (std::strcmp(argv[1], "--parse-response") == 0 && argc >= 3) {
        RpcResponse resp;
        if (!parseRpcResponseJson(argv[2], &resp)) {
            return 1;
        }
        std::printf(
            "status_ok=%d type=%d fn=%s name=%s has_on=%d on=%d reason=%s detail=%s has_forecast=%d t=%.2f h=%.1f date=%s\n",
            resp.status_ok ? 1 : 0,
            static_cast<int>(resp.type),
            resp.function_name,
            resp.name,
            resp.has_on ? 1 : 0,
            resp.on ? 1 : 0,
            resp.reason,
            resp.detail,
            resp.has_forecast ? 1 : 0,
            resp.temperature_night_c,
            resp.humidity_night_pct,
            resp.cycle_date
        );
        return 0;
    }

    return 2;
}

}  // namespace

int main(int argc, char** argv) {
    if (argc > 1) {
        return runCliMode(argc, argv);
    }

    test_T01_soil_rolling_average_and_irrigation();
    test_T02_water_level_hysteresis_and_dry_run_block();
    test_T03_pump_60s_safety_cutoff_and_millis_rollover();
    test_T04_rain_blocks_auto_irrigation();
    test_T05_luminosity_night_mode_and_led_hysteresis();
    test_T06_temperature_fan_hysteresis_safety_and_anomaly();
    test_T07_pir_night_only_warmup_confirmation_cooldown_and_door_lock();
    test_T08_button_short_and_long_press();
    test_T09_feeder_ultrasonic_and_servo_door();
    test_T10_rpc_serialization_and_response_parsing();
    test_T11_offline_fallback_and_server_alarm_timeout();
    test_T12_events_and_night_report();

    std::printf("Tous les tests T01..T12 du firmware Smart Farm ont reussi !\n");
    return 0;
}
