#pragma once

#include <cstdint>

// ============================================================================
// Configuration matérielle et métier — Smart Farm EILCO (Keyestudio KS0567)
// ============================================================================

#if __has_include("secrets.h")
#include "secrets.h"
#endif

// --- Paramètres réseau & serveur RPC (valeurs par défaut si secrets.h absent) ---
#ifndef WIFI_SSID
#define WIFI_SSID "VOTRE_SSID"
#endif

#ifndef WIFI_PASSWORD
#define WIFI_PASSWORD "VOTRE_MOT_DE_PASSE"
#endif

#ifndef SERVER_HOST
#define SERVER_HOST "192.168.1.100"
#endif

#ifndef SERVER_PORT
#define SERVER_PORT 8000
#endif

#ifndef SERVER_RPC_PATH
#define SERVER_RPC_PATH "/rpc"
#endif

#ifndef TELEGRAM_BOT_TOKEN
#define TELEGRAM_BOT_TOKEN ""
#endif

#ifndef TELEGRAM_CHAT_ID
#define TELEGRAM_CHAT_ID ""
#endif

#ifndef NTP_TZ
// Fuseau horaire France métropolitaine (Europe/Paris)
#define NTP_TZ "CET-1CEST,M3.5.0,M10.5.0/3"
#endif

// ============================================================================
// Brochage exact Keyestudio KS0567 (Étape 11) & Rapport d'avancement EILCO
// Remarque : toutes les entrées analogiques sont sur ADC1 (GPIO 32..35) afin de
// rester compatibles avec le Wi-Fi de l'ESP32 (ADC2 indisponible sous Wi-Fi).
// ============================================================================

constexpr uint8_t PIN_DHT11 = 17;            // Capteur température/humidité air DHT11
constexpr uint8_t PIN_SOIL_HUMIDITY = 32;    // Capteur humidité du sol (ADC1_CH4)
constexpr uint8_t PIN_WATER_LEVEL = 33;      // Capteur niveau d'eau (ADC1_CH5)
constexpr uint8_t PIN_PHOTORESISTOR = 34;    // Photorésistance (ADC1_CH6, entrée seule)
constexpr uint8_t PIN_STEAM_RAIN = 35;       // Capteur pluie / vapeur (ADC1_CH7, entrée seule)
constexpr uint8_t PIN_PIR = 23;              // Détecteur de mouvement PIR
constexpr uint8_t PIN_BUTTON = 5;            // Bouton poussoir (INPUT_PULLUP, actif à LOW)
constexpr uint8_t PIN_ULTRASONIC_TRIG = 12;  // Capteur ultrason SR01 V3 TRIG
constexpr uint8_t PIN_ULTRASONIC_ECHO = 13;  // Capteur ultrason SR01 V3 ECHO

constexpr uint8_t PIN_RELAY_PUMP = 25;       // Relais 5V -> Pompe à eau DC 3V (actif HIGH)
constexpr uint8_t PIN_LED = 27;              // Module LED blanche (actif HIGH)
constexpr uint8_t PIN_BUZZER = 16;           // Buzzer passif (PWM LEDC)
constexpr uint8_t PIN_FAN_IN_PLUS = 19;      // Moteur 130 ventilateur IN+
constexpr uint8_t PIN_FAN_IN_MINUS = 18;     // Moteur 130 ventilateur IN-
constexpr uint8_t PIN_SERVO_DOOR = 26;       // Servomoteur 9G porte mangeoire

constexpr uint8_t BUZZER_LEDC_CHANNEL = 4;   // Canal dédié (évite conflit timer ESP32Servo)
constexpr uint8_t LCD_I2C_ADDR = 0x27;       // Adresse I2C de l'écran LCD 1602
constexpr uint8_t LCD_COLS = 16;
constexpr uint8_t LCD_ROWS = 2;

constexpr int SERVO_OPEN_ANGLE = 80;         // Porte ouverte (KS0567 5.6.3)
constexpr int SERVO_CLOSED_ANGLE = 180;      // Porte fermée (KS0567 5.6.3)

// ============================================================================
// Acquisition capteurs & étalonnage ADC (0..4095 sur ESP32 12 bits)
// Ajuster ces valeurs après relevé via la commande série "calib".
// ============================================================================

constexpr uint32_t SENSOR_READ_INTERVAL_MS = 2000UL;
constexpr int SOIL_AVG_SAMPLES = 10;         // Moyenne glissante sur 10 échantillons (6.1)
constexpr int ANALOG_OVERSAMPLES = 16;       // Sur-échantillonnage ADC (6.1)
constexpr uint32_t ULTRASONIC_TIMEOUT_US = 25000UL;
constexpr uint32_t DHT_MAX_CONSECUTIVE_ERRORS = 5;

constexpr int SOIL_RAW_DRY = 300;            // Valeur brute sol sec (0 %)
constexpr int SOIL_RAW_WET = 2800;           // Valeur brute sol humide (100 %)

constexpr int WATER_RAW_EMPTY = 200;         // Réservoir vide (0 %)
constexpr int WATER_RAW_FULL = 2800;         // Réservoir plein (100 %)

// Photorésistance : plus il fait sombre, plus la valeur analogRead() est faible.
// Note : le rapport 7.1 mentionne un seuil provisoire de 20 avant étalonnage ;
// 400 / 700 offre une hystérésis robuste sur maquette, à affiner avec "calib".
constexpr int LIGHT_NIGHT_ENTER_RAW = 400;   // Passage en mode nuit si <= 400
constexpr int LIGHT_NIGHT_EXIT_RAW = 700;    // Retour en mode jour si >= 700

constexpr int RAIN_START_RAW = 800;          // Pluie détectée si >= 800 (KS0567 5.4.2)
constexpr int RAIN_STOP_RAW = 500;           // Fin de pluie si <= 500 (hystérésis)

// ============================================================================
// Sous-système A1 : Arrosage intelligent & sécurités matérielles
// ============================================================================

constexpr float SOIL_DRY_START_PCT = 30.0f;  // Démarrage arrosage si sol < 30 %
constexpr float SOIL_WET_STOP_PCT = 50.0f;   // Arrêt arrosage si sol >= 50 %

constexpr float WATER_LEVEL_LOW_PCT = 20.0f;   // SEUIL_BAS : arrêt pompe + alerte (8.2)
constexpr float WATER_LEVEL_HIGH_PCT = 35.0f;  // SEUIL_HAUT : hystérésis réarmement (6.2)

constexpr uint32_t PUMP_MAX_RUNTIME_MS = 60000UL;   // Coupure sécurité après 60 s (FC3)
constexpr uint32_t PUMP_COOLDOWN_MS = 120000UL;     // Repos 2 min après coupure 60 s
constexpr bool SKIP_AUTO_IRRIGATION_ON_RAIN = true; // Économie d'eau s'il pleut

// ============================================================================
// Sous-système A2 : Environnement, ventilation & surveillance thermique
// ============================================================================

constexpr float FAN_TEMP_ON_C = 29.0f;       // Seuil ventilateur KS0567 5.7.4
constexpr float FAN_TEMP_OFF_C = 26.0f;      // Hystérésis d'arrêt ventilateur
constexpr uint32_t FAN_MAX_RUNTIME_MS = 300000UL;   // Sécurité 5 min max continu
constexpr uint32_t FAN_COOLDOWN_MS = 60000UL;

constexpr float TEMP_MIN_ALERT_C = 4.0f;     // Gel / température basse anormale (FC2)
constexpr float TEMP_MAX_ALERT_C = 32.0f;    // Surchauffe anormale (FC2)

// ============================================================================
// Sous-système A3 : Sécurité intrusion, alarme & mangeoire intelligente
// ============================================================================

constexpr bool ALARM_PIR_ONLY_AT_NIGHT = true;      // SADT A2 -> A3 (surveillance nocturne)
constexpr uint32_t PIR_WARMUP_MS = 5000UL;          // Stabilisation capteur PIR au boot
constexpr uint32_t PIR_CONFIRM_MS = 300UL;          // Anti-fausse alerte PIR
constexpr uint32_t ALARM_MAX_DURATION_MS = 60000UL; // Extinction auto après 60 s sans mouvement

constexpr uint32_t BUTTON_DEBOUNCE_MS = 50UL;
constexpr uint32_t BUTTON_LONG_PRESS_MS = 2000UL;
constexpr uint32_t BUTTON_SILENCE_COOLDOWN_MS = 10000UL;

constexpr bool FEEDER_AUTO_ENABLED = true;
constexpr int FEEDER_DIST_MIN_CM = 2;        // Fenêtre animal proche (KS0567 5.6.3)
constexpr int FEEDER_DIST_MAX_CM = 7;
constexpr uint32_t FEEDER_HOLD_MS = 3000UL;  // Maintien porte ouverte 3 s

// ============================================================================
// Sous-système A4 : Wi-Fi, RPC serveur Mac, LCD & notifications Telegram
// ============================================================================

constexpr uint32_t WIFI_CONNECT_TIMEOUT_MS = 10000UL;     // Timeout 10 s non bloquant (8.1)
constexpr uint32_t WIFI_RECONNECT_INTERVAL_MS = 30000UL;
constexpr uint32_t RPC_TICK_INTERVAL_MS = 3000UL;
constexpr int HTTP_TIMEOUT_MS = 3000;
constexpr uint32_t SERVER_OFFLINE_THRESHOLD_MS = 15000UL;

constexpr uint32_t LCD_ROTATE_INTERVAL_MS = 3000UL;
constexpr uint32_t TELEGRAM_PIR_COOLDOWN_MS = 60000UL;    // Anti-spam 60 s (8.2)
constexpr uint32_t TELEGRAM_REPORT_INTERVAL_MS = 3600000UL; // Bilan périodique 1 h
