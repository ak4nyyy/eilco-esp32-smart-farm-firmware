// ============================================================================
// Diagnostic Materiel Autonome — Smart Farm EILCO (Keyestudio KS0567)
// ============================================================================
// Sketch autonome en un seul fichier pour tester individuellement ou en sequence
// tous les capteurs (8) et actionneurs (6) de la maquette Keyestudio KS0567,
// ainsi que le bus I2C et la radio Wi-Fi 2,4 GHz.
//
// Bibliothèques requises (Arduino IDE -> Gestionnaire de bibliothèques) :
//   - DHT sensor library (Adafruit) + Adafruit Unified Sensor
//   - ESP32Servo (Kevin Harrington / John K. Bennett)
//   - LiquidCrystal I2C (Frank de Brabander, ou pack Keyestudio)
//   - Extension carte : esp32 by Espressif Systems -> "ESP32 Dev Module"
//
// Moniteur série : 115200 bauds (NL / CR). Taper "help" pour la liste des tests.
// Alimentation   : brancher le bloc 6x AA (ou 5 V >= 1,5 A) pour tester le
//                  servomoteur, le ventilateur et la pompe à eau.
// ============================================================================

#include <Arduino.h>
#include <DHT.h>
#include <ESP32Servo.h>
#include <LiquidCrystal_I2C.h>
#include <WiFi.h>
#include <Wire.h>
#include <cctype>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>

// ============================================================================
// Brochage exact Keyestudio KS0567 (identique à smart_farm/config.h)
// ============================================================================

// Entrées / Capteurs (ADC1 sur GPIO 32..35 compatible Wi-Fi)
constexpr uint8_t PIN_DHT11 = 17;            // Capteur température/humidité air DHT11
constexpr uint8_t PIN_SOIL_HUMIDITY = 32;    // Humidité du sol (ADC1_CH4)
constexpr uint8_t PIN_WATER_LEVEL = 33;      // Niveau d'eau (ADC1_CH5)
constexpr uint8_t PIN_PHOTORESISTOR = 34;    // Photorésistance (ADC1_CH6, entrée seule)
constexpr uint8_t PIN_STEAM_RAIN = 35;       // Capteur pluie / vapeur (ADC1_CH7, entrée seule)
constexpr uint8_t PIN_PIR = 23;              // Détecteur de mouvement PIR
constexpr uint8_t PIN_BUTTON = 5;            // Bouton poussoir (INPUT_PULLUP, actif LOW)
constexpr uint8_t PIN_ULTRASONIC_TRIG = 12;  // Ultrasons SR01 V3 TRIG
constexpr uint8_t PIN_ULTRASONIC_ECHO = 13;  // Ultrasons SR01 V3 ECHO

// Sorties / Actionneurs
constexpr uint8_t PIN_RELAY_PUMP = 25;       // Relais 5V + Pompe DC 3V (actif HIGH)
constexpr uint8_t PIN_LED = 27;              // Module LED blanche (actif HIGH)
constexpr uint8_t PIN_BUZZER = 16;           // Buzzer passif (PWM LEDC)
constexpr uint8_t PIN_FAN_IN_PLUS = 19;      // Ventilateur Moteur 130 IN+
constexpr uint8_t PIN_FAN_IN_MINUS = 18;     // Ventilateur Moteur 130 IN-
constexpr uint8_t PIN_SERVO_DOOR = 26;       // Servomoteur 9G porte mangeoire

constexpr uint8_t BUZZER_LEDC_CHANNEL = 4;   // Canal LEDC dédié (évite conflit ESP32Servo)
constexpr uint8_t LCD_I2C_ADDR = 0x27;       // Adresse I2C principale LCD 1602
constexpr uint8_t LCD_I2C_ADDR_ALT = 0x3F;   // Adresse I2C alternative LCD 1602
constexpr uint8_t LCD_COLS = 16;
constexpr uint8_t LCD_ROWS = 2;

constexpr int SERVO_OPEN_ANGLE = 80;         // Porte ouverte
constexpr int SERVO_CLOSED_ANGLE = 180;      // Porte fermée

// Constantes d'acquisition & seuils de référence
constexpr int ANALOG_OVERSAMPLES = 16;
constexpr uint32_t ULTRASONIC_TIMEOUT_US = 25000UL;
constexpr int SOIL_RAW_DRY = 300;
constexpr int SOIL_RAW_WET = 2800;
constexpr int WATER_RAW_EMPTY = 200;
constexpr int WATER_RAW_FULL = 2800;
constexpr int LIGHT_NIGHT_ENTER_RAW = 400;
constexpr int LIGHT_NIGHT_EXIT_RAW = 700;
constexpr int RAIN_START_RAW = 800;
constexpr int FEEDER_DIST_MIN_CM = 2;
constexpr int FEEDER_DIST_MAX_CM = 7;

constexpr uint32_t SENSOR_POLL_INTERVAL_MS = 2000UL;
constexpr uint32_t LCD_ROTATE_INTERVAL_MS = 2500UL;
constexpr uint32_t LCD_REFRESH_INTERVAL_MS = 400UL;
constexpr uint32_t BUTTON_DEBOUNCE_MS = 50UL;
constexpr uint32_t BUTTON_LONG_PRESS_MS = 2000UL;

// ============================================================================
// Objets & état global
// ============================================================================

struct HardwareSnapshot {
    bool dht_valid = false;
    float temperature_c = 0.0f;
    float humidity_pct = 0.0f;

    int soil_raw = 0;
    float soil_pct = 0.0f;

    int water_raw = 0;
    float water_pct = 0.0f;

    int light_raw = 0;
    float light_pct = 0.0f;

    int rain_raw = 0;
    bool raining = false;

    int distance_cm = -1;
    bool pir_active = false;
    bool button_pressed = false;
};

DHT dhtSensor(PIN_DHT11, DHT11);
Servo doorServo;
LiquidCrystal_I2C lcdPrimary(LCD_I2C_ADDR, LCD_COLS, LCD_ROWS);
LiquidCrystal_I2C lcdSecondary(LCD_I2C_ADDR_ALT, LCD_COLS, LCD_ROWS);
LiquidCrystal_I2C* lcd = &lcdPrimary;

uint8_t detected_lcd_addr = LCD_I2C_ADDR;
bool i2c_lcd_found = false;

char prev_lcd_line0[17] = {0};
char prev_lcd_line1[17] = {0};

HardwareSnapshot latest_snap;
bool stream_enabled = true;

uint32_t last_sensor_poll_ms = 0;
uint32_t last_lcd_rotate_ms = 0;
uint32_t last_lcd_refresh_ms = 0;
uint8_t lcd_page = 0;

// État bouton poussoir (anti-rebond & appui court/long)
int btn_last_raw = HIGH;
int btn_stable_state = HIGH;
uint32_t btn_debounce_ms = 0;
uint32_t btn_press_start_ms = 0;
bool btn_long_handled = false;
uint32_t button_press_count = 0;

// Bip non bloquant de confirmation bouton
bool button_beep_active = false;
uint32_t button_beep_end_ms = 0;

// Suivi des transitions PIR
bool last_pir_state = false;

// Buffer CLI série
char cli_buf[64] = {0};
size_t cli_len = 0;

// ============================================================================
// Utilitaires bas niveau (PWM buzzer, LCD, I2C, mise à l'échelle ADC)
// ============================================================================

void buzzerBegin() {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
    ledcAttachChannel(PIN_BUZZER, 1000, 8, BUZZER_LEDC_CHANNEL);
#else
    ledcSetup(BUZZER_LEDC_CHANNEL, 1000, 8);
    ledcAttachPin(PIN_BUZZER, BUZZER_LEDC_CHANNEL);
#endif
}

void buzzerTone(uint32_t freq_hz) {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
    ledcWriteTone(PIN_BUZZER, freq_hz);
#else
    ledcWriteTone(BUZZER_LEDC_CHANNEL, freq_hz);
#endif
}

void stopAllOutputs() {
    digitalWrite(PIN_RELAY_PUMP, LOW);
    digitalWrite(PIN_LED, LOW);
    digitalWrite(PIN_FAN_IN_PLUS, LOW);
    digitalWrite(PIN_FAN_IN_MINUS, LOW);
    buzzerTone(0);
    button_beep_active = false;
    doorServo.write(SERVO_CLOSED_ANGLE);
}

void writeLcdLineIfChanged(uint8_t row, const char* text, char prev[17]) {
    if (!lcd) {
        return;
    }
    char padded[17];
    size_t len = std::strlen(text);
    for (size_t i = 0; i < 16; ++i) {
        padded[i] = (i < len) ? text[i] : ' ';
    }
    padded[16] = '\0';

    if (std::strcmp(padded, prev) != 0) {
        std::memcpy(prev, padded, 17);
        lcd->setCursor(0, row);
        lcd->print(padded);
    }
}

void writeLcdLines(const char* line0, const char* line1) {
    writeLcdLineIfChanged(0, line0, prev_lcd_line0);
    writeLcdLineIfChanged(1, line1, prev_lcd_line1);
}

void invalidateLcdCache() {
    prev_lcd_line0[0] = '\0';
    prev_lcd_line1[0] = '\0';
}

float mapPercentClamped(int raw, int raw_min, int raw_max) {
    if (raw_max <= raw_min) {
        return 0.0f;
    }
    float pct = (static_cast<float>(raw - raw_min) * 100.0f) /
                static_cast<float>(raw_max - raw_min);
    if (pct < 0.0f) {
        return 0.0f;
    }
    if (pct > 100.0f) {
        return 100.0f;
    }
    return pct;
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

void readAllSensors(HardwareSnapshot* out) {
    if (!out) {
        return;
    }

    float t = dhtSensor.readTemperature();
    float h = dhtSensor.readHumidity();
    if (!std::isnan(t) && !std::isnan(h) && h >= 0.0f && h <= 100.0f) {
        out->dht_valid = true;
        out->temperature_c = t;
        out->humidity_pct = h;
    } else {
        out->dht_valid = false;
    }

    out->soil_raw = readAnalogOversampled(PIN_SOIL_HUMIDITY, ANALOG_OVERSAMPLES);
    out->soil_pct = mapPercentClamped(out->soil_raw, SOIL_RAW_DRY, SOIL_RAW_WET);

    out->water_raw = readAnalogOversampled(PIN_WATER_LEVEL, ANALOG_OVERSAMPLES);
    out->water_pct = mapPercentClamped(out->water_raw, WATER_RAW_EMPTY, WATER_RAW_FULL);

    out->light_raw = readAnalogOversampled(PIN_PHOTORESISTOR, ANALOG_OVERSAMPLES);
    out->light_pct = mapPercentClamped(out->light_raw, 0, 4095);

    out->rain_raw = readAnalogOversampled(PIN_STEAM_RAIN, ANALOG_OVERSAMPLES);
    out->raining = (out->rain_raw >= RAIN_START_RAW);

    out->distance_cm = readUltrasonicCm();
    out->pir_active = (digitalRead(PIN_PIR) == HIGH);
    out->button_pressed = (digitalRead(PIN_BUTTON) == LOW);
}

// ============================================================================
// Attente interruptible pendant les tests (bouton GPIO 5 ou commande "stop")
// ============================================================================

void normalizeCommand(char* s) {
    if (!s) {
        return;
    }
    size_t len = std::strlen(s);
    size_t start = 0;
    while (start < len && std::isspace(static_cast<unsigned char>(s[start]))) {
        ++start;
    }
    size_t end = len;
    while (end > start && std::isspace(static_cast<unsigned char>(s[end - 1]))) {
        --end;
    }
    size_t out_idx = 0;
    for (size_t i = start; i < end; ++i) {
        s[out_idx++] = static_cast<char>(std::tolower(static_cast<unsigned char>(s[i])));
    }
    s[out_idx] = '\0';
}

bool waitMsOrAbort(uint32_t ms) {
    uint32_t start = millis();
    int prev_btn = digitalRead(PIN_BUTTON);
    uint8_t low_confirm = 0;

    while (static_cast<uint32_t>(millis() - start) < ms) {
        // 1. Arrêt d'urgence par bouton poussoir (front descendant confirmé)
        int cur_btn = digitalRead(PIN_BUTTON);
        if (cur_btn == LOW) {
            if (prev_btn == HIGH || low_confirm > 0) {
                ++low_confirm;
                if (low_confirm >= 3) {
                    stopAllOutputs();
                    Serial.println(F("\n[ARRET] Sequence interrompue par le bouton poussoir (GPIO 5)."));
                    writeLcdLines("TEST INTERROMPU", "Bouton (GPIO 5)");
                    // Attendre le relâchement pour ne pas déclencher un appui court ensuite
                    uint32_t rel_t0 = millis();
                    while (digitalRead(PIN_BUTTON) == LOW &&
                           static_cast<uint32_t>(millis() - rel_t0) < 1500UL) {
                        delay(10);
                    }
                    btn_last_raw = HIGH;
                    btn_stable_state = HIGH;
                    btn_long_handled = false;
                    return false;
                }
            }
        } else {
            low_confirm = 0;
        }
        prev_btn = cur_btn;

        // 2. Arrêt d'urgence via commande série "stop"
        while (Serial.available() > 0) {
            char c = static_cast<char>(Serial.read());
            if (c == '\r' || c == '\n') {
                if (cli_len > 0) {
                    cli_buf[cli_len] = '\0';
                    cli_len = 0;
                    normalizeCommand(cli_buf);
                    if (std::strcmp(cli_buf, "stop") == 0) {
                        stopAllOutputs();
                        Serial.println(F("\n[ARRET] Sequence interrompue par la commande 'stop'."));
                        writeLcdLines("TEST INTERROMPU", "Commande stop");
                        return false;
                    }
                }
            } else if (cli_len + 1 < sizeof(cli_buf)) {
                cli_buf[cli_len++] = c;
            }
        }

        delay(10);
    }
    return true;
}

// ============================================================================
// Scans I2C et Wi-Fi
// ============================================================================

void scanI2CBus(bool select_lcd) {
    Serial.println(F("[I2C] Scan du bus I2C (SDA=GPIO 21, SCL=GPIO 22)..."));
    uint8_t found_count = 0;
    bool has_0x27 = false;
    bool has_0x3f = false;

    for (uint8_t addr = 1; addr < 127; ++addr) {
        Wire.beginTransmission(addr);
        uint8_t err = Wire.endTransmission();
        if (err == 0) {
            ++found_count;
            if (addr == LCD_I2C_ADDR) {
                has_0x27 = true;
            } else if (addr == LCD_I2C_ADDR_ALT) {
                has_0x3f = true;
            }
            Serial.printf("  - Peripherique detecte a 0x%02X%s\n",
                          addr,
                          (addr == LCD_I2C_ADDR || addr == LCD_I2C_ADDR_ALT) ? " (LCD 1602 probable)" : "");
        }
    }

    if (found_count == 0) {
        Serial.println(F("  [WARN] Aucun peripherique I2C detecte ! Verifier SDA=21, SCL=22, VCC=5V, GND."));
    } else {
        Serial.printf("[I2C] Total : %u peripherique(s).\n", found_count);
    }

    if (select_lcd) {
        if (has_0x27) {
            detected_lcd_addr = LCD_I2C_ADDR;
            lcd = &lcdPrimary;
            i2c_lcd_found = true;
        } else if (has_0x3f) {
            detected_lcd_addr = LCD_I2C_ADDR_ALT;
            lcd = &lcdSecondary;
            i2c_lcd_found = true;
        } else {
            detected_lcd_addr = LCD_I2C_ADDR;
            lcd = &lcdPrimary;
            i2c_lcd_found = false;
        }
    }
}

void scanWiFiNetworks() {
    Serial.println(F("[WIFI] Scan passif des reseaux Wi-Fi 2,4 GHz en cours..."));
    writeLcdLines("Scan Wi-Fi...", "2.4 GHz en cours");

    WiFi.mode(WIFI_STA);
    WiFi.disconnect(true);
    delay(100);

    int n = WiFi.scanNetworks();
    if (n < 0) {
        Serial.printf("[WIFI] [WARN] Echec du scan Wi-Fi (code %d).\n", n);
    } else if (n == 0) {
        Serial.println(F("[WIFI] [WARN] Aucun reseau 2,4 GHz detecte a portee."));
    } else {
        Serial.printf("[WIFI] [OK] %d reseau(x) trouve(s) (top 10) :\n", n);
        int limit = (n < 10) ? n : 10;
        for (int i = 0; i < limit; ++i) {
            Serial.printf("  %2d. %-28s | %4d dBm | Ch %2d | %s\n",
                          i + 1,
                          WiFi.SSID(i).c_str(),
                          WiFi.RSSI(i),
                          WiFi.channel(i),
                          (WiFi.encryptionType(i) == WIFI_AUTH_OPEN) ? "Ouvert" : "Securise");
        }
    }

    WiFi.scanDelete();
    WiFi.mode(WIFI_OFF);
    Serial.println(F("[WIFI] Radio Wi-Fi arretee (economie d'energie)."));
    invalidateLcdCache();
}

// ============================================================================
// Tests individuels des 6 actionneurs / sorties
// ============================================================================

bool testLcd() {
    Serial.printf("[TEST LCD] Ecran LCD 1602 I2C (adresse 0x%02X)...\n", detected_lcd_addr);
    Wire.beginTransmission(detected_lcd_addr);
    if (Wire.endTransmission() != 0) {
        Serial.printf("  [WARN] Pas d'ACK I2C a l'adresse 0x%02X (verifier cablage SDA=21/SCL=22).\n",
                      detected_lcd_addr);
    } else {
        Serial.printf("  [OK] ACK I2C recu a 0x%02X.\n", detected_lcd_addr);
    }

    invalidateLcdCache();
    writeLcdLines("0123456789ABCDEF", "################");
    if (!waitMsOrAbort(800)) {
        return false;
    }

    Serial.println(F("  -> Clignotement retroeclairage OFF puis ON"));
    lcd->noBacklight();
    if (!waitMsOrAbort(400)) {
        lcd->backlight();
        return false;
    }
    lcd->backlight();

    writeLcdLines("Test LCD OK !", "KS0567 I2C Pret");
    if (!waitMsOrAbort(800)) {
        return false;
    }
    Serial.println(F("  [OK] Sequence LCD terminee (verifier visuellement l'affichage + contraste)."));
    return true;
}

bool testLed() {
    Serial.println(F("[TEST LED] Module LED blanche (GPIO 27) : 3 clignotements + 1 s fixe..."));
    writeLcdLines("Test LED (GP27)", "Clignote x3 + 1s");

    for (int i = 0; i < 3; ++i) {
        digitalWrite(PIN_LED, HIGH);
        if (!waitMsOrAbort(250)) {
            return false;
        }
        digitalWrite(PIN_LED, LOW);
        if (!waitMsOrAbort(250)) {
            return false;
        }
    }

    digitalWrite(PIN_LED, HIGH);
    if (!waitMsOrAbort(1000)) {
        return false;
    }
    digitalWrite(PIN_LED, LOW);
    Serial.println(F("  [OK] LED eteinte."));
    return true;
}

bool testBuzzer() {
    Serial.println(F("[TEST BUZZER] Buzzer passif (GPIO 16, PWM LEDC ch. 4) : melodie 4 notes..."));
    writeLcdLines("Test Buzzer GP16", "Melodie 4 notes");

    static constexpr uint32_t kNotes[] = {523, 659, 784, 1047};
    static constexpr uint32_t kDurs[] = {220, 220, 220, 350};

    for (size_t i = 0; i < 4; ++i) {
        buzzerTone(kNotes[i]);
        if (!waitMsOrAbort(kDurs[i])) {
            return false;
        }
        buzzerTone(0);
        if (!waitMsOrAbort(40)) {
            return false;
        }
    }

    buzzerTone(0);
    Serial.println(F("  [OK] Sequence buzzer terminee."));
    return true;
}

bool testServo() {
    Serial.println(F("[TEST SERVO] Servomoteur 9G porte mangeoire (GPIO 26)..."));
    Serial.println(F("  [INFO] Alimentation 6x AA (ou 5V >= 1,5 A) recommandee si le servo broute."));

    writeLcdLines("Test Servo GP26", "Position 180 deg");
    doorServo.write(SERVO_CLOSED_ANGLE);
    if (!waitMsOrAbort(500)) {
        return false;
    }

    Serial.printf("  -> Ouverture porte (%d deg) pendant 1,5 s\n", SERVO_OPEN_ANGLE);
    writeLcdLines("Test Servo GP26", "Ouverture 80 deg");
    doorServo.write(SERVO_OPEN_ANGLE);
    if (!waitMsOrAbort(1500)) {
        return false;
    }

    Serial.printf("  -> Fermeture porte (%d deg)\n", SERVO_CLOSED_ANGLE);
    writeLcdLines("Test Servo GP26", "Fermeture 180d");
    doorServo.write(SERVO_CLOSED_ANGLE);
    if (!waitMsOrAbort(500)) {
        return false;
    }

    Serial.println(F("  [OK] Sequence servomoteur terminee."));
    return true;
}

bool testFan() {
    Serial.println(F("[TEST VENTILATEUR] Moteur 130 (GPIO 19=IN+, GPIO 18=IN-) pendant 2,5 s..."));
    Serial.println(F("  [INFO] Alimentation 6x AA (ou 5V >= 1,5 A) requise pour le moteur."));
    writeLcdLines("Test Ventilateur", "Marche 2.5 s...");

    digitalWrite(PIN_FAN_IN_MINUS, LOW);
    digitalWrite(PIN_FAN_IN_PLUS, HIGH);
    if (!waitMsOrAbort(2500)) {
        return false;
    }

    digitalWrite(PIN_FAN_IN_PLUS, LOW);
    digitalWrite(PIN_FAN_IN_MINUS, LOW);
    Serial.println(F("  [OK] Ventilateur arrete."));
    return true;
}

bool testPump() {
    Serial.println(F("[TEST POMPE] Relais 5V + Pompe a eau (GPIO 25) pendant 1,5 s..."));
    Serial.println(F("  [ATTENTION] La pompe va demarrer dans 1 s (appuyer sur BTN ou 'stop' pour annuler)."));
    writeLcdLines("Test Pompe GP25", "Demarre dans 1s");

    if (!waitMsOrAbort(1000)) {
        return false;
    }

    Serial.println(F("  -> Relais ON (1,5 s)"));
    writeLcdLines("Test Pompe ON", "Btn=Arret urg.");
    digitalWrite(PIN_RELAY_PUMP, HIGH);
    if (!waitMsOrAbort(1500)) {
        return false;
    }

    digitalWrite(PIN_RELAY_PUMP, LOW);
    Serial.println(F("  [OK] Relais OFF, pompe arretee."));
    return true;
}

// ============================================================================
// Affichage diagnostic des 8 capteurs & séquence globale
// ============================================================================

void printSensorsDiagnosticTable() {
    readAllSensors(&latest_snap);
    const HardwareSnapshot& s = latest_snap;

    const char* light_label = "INTERM.";
    if (s.light_raw <= LIGHT_NIGHT_ENTER_RAW) {
        light_label = "NUIT   ";
    } else if (s.light_raw >= LIGHT_NIGHT_EXIT_RAW) {
        light_label = "JOUR   ";
    }

    Serial.println(F(""));
    Serial.println(F("================ DIAGNOSTIC CAPTEURS (KS0567) ================"));

    if (s.dht_valid) {
        Serial.printf("[OK]   1. DHT11 (GPIO %2d)      : T = %5.1f C | Hum = %3.0f %%\n",
                      PIN_DHT11, s.temperature_c, s.humidity_pct);
    } else {
        Serial.printf("[WARN] 1. DHT11 (GPIO %2d)      : ERREUR LECTURE (verifier cablage / pull-up)\n",
                      PIN_DHT11);
    }

    bool soil_extreme = (s.soil_raw == 0 || s.soil_raw >= 4095);
    Serial.printf("[%s] 2. Sol (GPIO %2d ADC)    : raw = %4d / 4095 (%5.1f %%)\n",
                  soil_extreme ? "INFO" : "OK  ",
                  PIN_SOIL_HUMIDITY, s.soil_raw, s.soil_pct);

    const char* water_zone = (s.water_pct < 20.0f) ? "BAS <20%" :
                             (s.water_pct >= 35.0f ? "OK >=35%" : "HYST 20-35%");
    Serial.printf("[OK]   3. Eau (GPIO %2d ADC)    : raw = %4d / 4095 (%5.1f %%, %s)\n",
                  PIN_WATER_LEVEL, s.water_raw, s.water_pct, water_zone);

    Serial.printf("[OK]   4. Lumiere (GPIO %2d)    : raw = %4d / 4095 (%5.1f %%, %s)\n",
                  PIN_PHOTORESISTOR, s.light_raw, s.light_pct, light_label);

    Serial.printf("[OK]   5. Pluie (GPIO %2d)      : raw = %4d / 4095 (%s, seuil >= %d)\n",
                  PIN_STEAM_RAIN, s.rain_raw, s.raining ? "PLUIE" : "SEC  ", RAIN_START_RAW);

    Serial.printf("[OK]   6. PIR (GPIO %2d)        : %s\n",
                  PIN_PIR, s.pir_active ? "HIGH (Mouvement detecte)" : "LOW  (Calme)");

    Serial.printf("[OK]   7. Bouton (GPIO %2d)     : %s (appuis comptes: %lu)\n",
                  PIN_BUTTON,
                  s.button_pressed ? "LOW  (Appuye)" : "HIGH (Relache)",
                  static_cast<unsigned long>(button_press_count));

    if (s.distance_cm >= 0) {
        bool in_feeder = (s.distance_cm >= FEEDER_DIST_MIN_CM && s.distance_cm <= FEEDER_DIST_MAX_CM);
        Serial.printf("[OK]   8. Ultrasons (GP %2d/%2d) : %3d cm%s\n",
                      PIN_ULTRASONIC_TRIG, PIN_ULTRASONIC_ECHO, s.distance_cm,
                      in_feeder ? "  <-- ZONE MANGEOIRE (2..7 cm)" : "");
    } else {
        Serial.printf("[WARN] 8. Ultrasons (GP %2d/%2d) : TIMEOUT (-1, hors portee ou echo debranche)\n",
                      PIN_ULTRASONIC_TRIG, PIN_ULTRASONIC_ECHO);
    }

    Wire.beginTransmission(detected_lcd_addr);
    uint8_t i2c_err = Wire.endTransmission();
    if (i2c_err == 0) {
        Serial.printf("[OK]   Bus I2C LCD (SDA=21,SCL=22) : peripherique actif a 0x%02X\n",
                      detected_lcd_addr);
    } else {
        Serial.printf("[WARN] Bus I2C LCD (SDA=21,SCL=22) : aucun ACK a 0x%02X (err=%u)\n",
                      detected_lcd_addr, i2c_err);
    }

    Serial.println(F("=============================================================="));
}

void printCompactStreamLine(const HardwareSnapshot& s) {
    const char* light_tag = (s.light_raw <= LIGHT_NIGHT_ENTER_RAW) ? "NUIT" :
                            (s.light_raw >= LIGHT_NIGHT_EXIT_RAW ? "JOUR" : "INT ");
    Serial.printf(
        "[MESURE] DHT=%s(%.1fC,%.0f%%) | Sol=%4d(%.0f%%) | Eau=%4d(%.0f%%) | "
        "Lum=%4d(%s) | Pluie=%4d(%s) | Dist=%3dcm | PIR=%d | Btn=%s\n",
        s.dht_valid ? "OK " : "ERR",
        s.temperature_c,
        s.humidity_pct,
        s.soil_raw,
        s.soil_pct,
        s.water_raw,
        s.water_pct,
        s.light_raw,
        light_tag,
        s.rain_raw,
        s.raining ? "OUI" : "NON",
        s.distance_cm,
        s.pir_active ? 1 : 0,
        s.button_pressed ? "APP" : "REL"
    );
}

void runAllTests() {
    Serial.println(F(""));
    Serial.println(F("=============================================================="));
    Serial.println(F("  SEQUENCE COMPLETE DE TEST MATERIEL KS0567 (1/6 -> 6/6)"));
    Serial.println(F("  (Appuyer sur le bouton GPIO 5 ou taper 'stop' pour annuler)"));
    Serial.println(F("=============================================================="));

    stopAllOutputs();

    if (!testLcd()) return;
    if (!testLed()) return;
    if (!testBuzzer()) return;
    if (!testServo()) return;
    if (!testFan()) return;
    if (!testPump()) return;

    printSensorsDiagnosticTable();

    writeLcdLines("Tests OK !", "Voir moniteur");
    Serial.println(F("[TERMINE] Tous les tests actionneurs & capteurs ont ete executes."));
    Serial.println(F("[INFO] Appuyer sur le bouton (GPIO 5) ou passer la main devant le PIR pour tester en direct."));
    Serial.println(F("[INFO] Taper 'wifi' pour tester le scan 2,4 GHz ou 'i2c' pour rescanner le bus I2C."));
}

// ============================================================================
// Aide, CLI série, monitoring bouton / PIR et affichage LCD cyclique
// ============================================================================

void printHelpMenu() {
    Serial.println(F(""));
    Serial.println(F("=== MENU DIAGNOSTIC MATERIEL KS0567 (115200 bauds) ==="));
    Serial.println(F("  all     : Lance la sequence complete (6 actionneurs + bilan 8 capteurs)"));
    Serial.println(F("  sensors : Affiche le tableau detaille des 8 capteurs maintenant (alias: r)"));
    Serial.println(F("  stream  : Active/desactive l'affichage continu toutes les 2 s (alias: s)"));
    Serial.println(F("  lcd     : Teste l'ecran LCD 1602 I2C"));
    Serial.println(F("  led     : Teste la LED blanche (GPIO 27)"));
    Serial.println(F("  buzzer  : Teste le buzzer passif (GPIO 16)"));
    Serial.println(F("  servo   : Teste le servomoteur porte (GPIO 26 : 180 -> 80 -> 180)"));
    Serial.println(F("  fan     : Teste le ventilateur (GPIO 19/18) pendant 2,5 s"));
    Serial.println(F("  pump    : Teste le relais + pompe (GPIO 25) pendant 1,5 s"));
    Serial.println(F("  i2c     : Scanne toutes les adresses du bus I2C (0x01..0x7E)"));
    Serial.println(F("  wifi    : Scanne les reseaux Wi-Fi 2,4 GHz a portee"));
    Serial.println(F("  stop    : Coupe immediatement toutes les sorties"));
    Serial.println(F("  help    : Affiche ce menu (alias: h)"));
    Serial.println(F("======================================================"));
}

void executeCommand(char* cmd) {
    normalizeCommand(cmd);
    if (cmd[0] == '\0') {
        return;
    }

    if (std::strcmp(cmd, "help") == 0 || std::strcmp(cmd, "h") == 0) {
        printHelpMenu();
    } else if (std::strcmp(cmd, "all") == 0) {
        runAllTests();
    } else if (std::strcmp(cmd, "sensors") == 0 || std::strcmp(cmd, "r") == 0) {
        printSensorsDiagnosticTable();
    } else if (std::strcmp(cmd, "stream") == 0 || std::strcmp(cmd, "s") == 0) {
        stream_enabled = !stream_enabled;
        Serial.printf("[CLI] Flux continu capteurs : %s\n", stream_enabled ? "ACTIVE" : "DESACTIVE");
    } else if (std::strcmp(cmd, "lcd") == 0) {
        testLcd();
    } else if (std::strcmp(cmd, "led") == 0) {
        testLed();
    } else if (std::strcmp(cmd, "buzzer") == 0) {
        testBuzzer();
    } else if (std::strcmp(cmd, "servo") == 0) {
        testServo();
    } else if (std::strcmp(cmd, "fan") == 0) {
        testFan();
    } else if (std::strcmp(cmd, "pump") == 0) {
        testPump();
    } else if (std::strcmp(cmd, "i2c") == 0) {
        scanI2CBus(false);
    } else if (std::strcmp(cmd, "wifi") == 0) {
        scanWiFiNetworks();
    } else if (std::strcmp(cmd, "stop") == 0) {
        stopAllOutputs();
        Serial.println(F("[ARRET] Toutes les sorties ont ete coupees."));
        writeLcdLines("Sorties OFF", "Commande stop");
    } else {
        Serial.printf("[CLI] Commande inconnue : '%s' (taper 'help')\n", cmd);
    }
}

void handleSerialInput() {
    while (Serial.available() > 0) {
        char c = static_cast<char>(Serial.read());
        if (c == '\r' || c == '\n') {
            if (cli_len > 0) {
                cli_buf[cli_len] = '\0';
                cli_len = 0;
                executeCommand(cli_buf);
            }
        } else if (cli_len + 1 < sizeof(cli_buf)) {
            cli_buf[cli_len++] = c;
        }
    }
}

void updateButtonMonitor(uint32_t now_ms) {
    if (button_beep_active && static_cast<int32_t>(now_ms - button_beep_end_ms) >= 0) {
        button_beep_active = false;
        buzzerTone(0);
    }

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
            ++button_press_count;
            buzzerTone(880);
            button_beep_active = true;
            button_beep_end_ms = now_ms + 80UL;
            Serial.printf("[BOUTON] Appui detecte (GPIO 5 LOW, total=%lu)\n",
                          static_cast<unsigned long>(button_press_count));
        } else {
            if (!btn_long_handled) {
                Serial.println(F("[BOUTON] Appui COURT confirme (GPIO 5 relache)."));
            } else {
                Serial.println(F("[BOUTON] Relache apres appui long."));
            }
        }
    } else if (btn_stable_state == LOW && !btn_long_handled) {
        if (static_cast<uint32_t>(now_ms - btn_press_start_ms) >= BUTTON_LONG_PRESS_MS) {
            btn_long_handled = true;
            buzzerTone(1175);
            button_beep_active = true;
            button_beep_end_ms = now_ms + 180UL;
            Serial.println(F("[BOUTON] Appui LONG (>= 2 s) detecte !"));
        }
    }
}

void updatePirMonitor() {
    bool pir_now = (digitalRead(PIN_PIR) == HIGH);
    if (pir_now != last_pir_state) {
        last_pir_state = pir_now;
        if (pir_now) {
            Serial.println(F("[PIR] Mouvement DETECTE (GPIO 23 HIGH)"));
        } else {
            Serial.println(F("[PIR] Fin mouvement (GPIO 23 LOW)"));
        }
    }
}

void updateLcdPages(uint32_t now_ms) {
    if (static_cast<uint32_t>(now_ms - last_lcd_rotate_ms) >= LCD_ROTATE_INTERVAL_MS) {
        last_lcd_rotate_ms = now_ms;
        lcd_page = (lcd_page + 1) % 3;
    }
    if (static_cast<uint32_t>(now_ms - last_lcd_refresh_ms) < LCD_REFRESH_INTERVAL_MS) {
        return;
    }
    last_lcd_refresh_ms = now_ms;

    const HardwareSnapshot& s = latest_snap;
    char l0[32];
    char l1[32];

    switch (lcd_page) {
        case 0:
            if (s.dht_valid) {
                std::snprintf(l0, sizeof(l0), "T:%4.1fC  H:%3.0f%%", s.temperature_c, s.humidity_pct);
            } else {
                std::snprintf(l0, sizeof(l0), "DHT11: Erreur");
            }
            std::snprintf(l1, sizeof(l1), "S:%3.0f%% Eau:%3.0f%%", s.soil_pct, s.water_pct);
            break;
        case 1: {
            char lum_c = 'I';
            if (s.light_raw <= LIGHT_NIGHT_ENTER_RAW) {
                lum_c = 'N';
            } else if (s.light_raw >= LIGHT_NIGHT_EXIT_RAW) {
                lum_c = 'J';
            }
            std::snprintf(l0, sizeof(l0), "L:%4d %c Pl:%s", s.light_raw, lum_c, s.raining ? "OUI" : "NON");
            if (s.distance_cm >= 0) {
                std::snprintf(l1, sizeof(l1), "D:%3dcm PIR:%d", s.distance_cm, last_pir_state ? 1 : 0);
            } else {
                std::snprintf(l1, sizeof(l1), "D: ---  PIR:%d", last_pir_state ? 1 : 0);
            }
            break;
        }
        default:
            std::snprintf(l0,
                          sizeof(l0),
                          "Btn:%s App:%lu",
                          (btn_stable_state == LOW) ? "APP" : "REL",
                          static_cast<unsigned long>(button_press_count));
            std::snprintf(l1, sizeof(l1), "Moniteur 115200");
            break;
    }
    writeLcdLines(l0, l1);
}

// ============================================================================
// Points d'entrée Arduino : setup() et loop()
// ============================================================================

void setup() {
    // 1. Sorties à l'état sûr dès la mise sous tension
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

    Serial.begin(115200);
    uint32_t serial_t0 = millis();
    while (!Serial && static_cast<uint32_t>(millis() - serial_t0) < 500UL) {
        delay(10);
    }

    analogReadResolution(12);
    dhtSensor.begin();

    buzzerBegin();
    buzzerTone(0);

    // Timer 0 pour le servomoteur ; canal LEDC 4 pour le buzzer (sans conflit)
    ESP32PWM::allocateTimer(0);
    doorServo.setPeriodHertz(50);
    doorServo.attach(PIN_SERVO_DOOR, 500, 2400);
    doorServo.write(SERVO_CLOSED_ANGLE);

    Wire.begin();
    scanI2CBus(true);
    lcd->init();
    lcd->backlight();
    lcd->clear();
    writeLcdLines("Test Materiel", "KS0567 Pret");

    Serial.println(F(""));
    Serial.println(F("=============================================================="));
    Serial.println(F("  SMART FARM EILCO (KS0567) — TEST MATERIEL COMPLET"));
    Serial.println(F("=============================================================="));
    Serial.println(F("Brochage utilise :"));
    Serial.println(F("  Capteurs   : DHT11=17 | Sol=32 | Eau=33 | Lum=34 | Pluie=35"));
    Serial.println(F("               PIR=23 | Bouton=5 | Ultrasons TRIG=12 ECHO=13"));
    Serial.println(F("  Actionneurs: Pompe=25 | LED=27 | Buzzer=16 | Vent=19/18 | Servo=26"));
    Serial.printf("  I2C LCD    : SDA=21 | SCL=22 | Adresse=%s (0x%02X)\n",
                  i2c_lcd_found ? "DETECTEE" : "PAR DEFAUT",
                  detected_lcd_addr);

    printHelpMenu();

    last_pir_state = (digitalRead(PIN_PIR) == HIGH);
    readAllSensors(&latest_snap);
    printSensorsDiagnosticTable();
    Serial.println(F("[INFO] Flux continu des 8 capteurs ACTIVE (taper 'stream' pour couper, 'all' pour tout tester)."));

    uint32_t now = millis();
    last_sensor_poll_ms = now;
    last_lcd_rotate_ms = now;
    last_lcd_refresh_ms = now;
}

void loop() {
    uint32_t now = millis();

    handleSerialInput();
    updateButtonMonitor(now);
    updatePirMonitor();

    if (static_cast<uint32_t>(now - last_sensor_poll_ms) >= SENSOR_POLL_INTERVAL_MS) {
        last_sensor_poll_ms = now;
        readAllSensors(&latest_snap);
        if (stream_enabled) {
            printCompactStreamLine(latest_snap);
        }
    }

    updateLcdPages(now);
}
