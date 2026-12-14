# Ferme Intelligente Autonome et Sécurisée — Firmware ESP32 (Keyestudio KS0567)

Firmware embarqué complet pour la carte **KEYESTUDIO ESP32 PLUS** du kit **Keyestudio KS0567 (Smart Farm Kit)**, réalisé dans le cadre du projet EILCO (*Conception et réalisation d'une ferme intelligente autonome et sécurisée*).

Il implémente les **4 sous-systèmes SADT (A1–A4)**, toutes les sécurités matérielles, le mode **autonome local hors Wi-Fi** (repli après 10 s), le contrat **`POST /rpc`** compatible avec le serveur cerveau [ArseneD10/eilco-ESP32-FarmKit](https://github.com/ArseneD10/eilco-ESP32-FarmKit), les notifications Telegram optionnelles, le journal d'événements et le rapport nocturne.

---

## Architecture logicielle

```text
smart_farm/
├── smart_farm.ino      # Boucle principale 100 % non bloquante (millis), Wi-Fi, HTTP RPC, LCD, Telegram, CLI
├── config.h            # Brochage KS0567, seuils calibrables et temporisations A1–A4
├── secrets.h.example   # Modèle à copier vers smart_farm/secrets.h (ignoré par Git)
├── farm_logic.h/.cpp   # Machine à états pure C++17 (A1–A4, sécurités, journal, rapport nocturne)
├── rpc_protocol.h/.cpp # Sérialisation/parsing JSON strict pour POST /rpc (sans dépendance externe)
└── buzzer_player.h/.cpp# Pilote buzzer PWM non bloquant (ESP32 Core 2.x et 3.x) + flash LED
tests/
├── test_farm_logic.cpp # Suite automatisée C++17 couvrant T01–T12 + rollover millis() + RPC
└── test_rpc_contract.py# Validation du contrat JSON /rpc avec le binaire C++ compilé
docs/
└── TESTS_T01_T12.md    # Protocole détaillé des 12 essais T01 à T12 sur maquette
```

---

## Brochage matériel (Keyestudio KS0567 — Étape 11)

Toutes les entrées analogiques sont câblées sur **ADC1** (`GPIO 32..35`) afin de fonctionner simultanément avec le **Wi-Fi 2,4 GHz** (ADC2 est bloqué lorsque le Wi-Fi est actif sur ESP32).

| Composant KS0567 | Type | Broche ESP32 | Remarques |
| :--- | :--- | :--- | :--- |
| DHT11 (Température / Humidité air) | Capteur numérique | `GPIO 17` | Omet `temperature_c`/`humidity_pct` du `tick` si erreur |
| Humidité du sol | Analogique (ADC1_CH4) | `GPIO 32` | Moyenne glissante sur 10 mesures |
| Niveau d'eau | Analogique (ADC1_CH5) | `GPIO 33` | Sur-échantillonnage 16×, hystérésis 20 % / 35 % |
| Photorésistance | Analogique (ADC1_CH6) | `GPIO 34` | Entrée seule ; valeur faible = obscurité |
| Capteur pluie / vapeur | Analogique (ADC1_CH7) | `GPIO 35` | Entrée seule ; suspend l'arrosage auto sous la pluie |
| Détecteur PIR | Numérique | `GPIO 23` | Warmup 5 s + confirmation 300 ms, actif la nuit (A2→A3) |
| Bouton poussoir | Numérique (`INPUT_PULLUP`) | `GPIO 5` | Appui court : stop alarme / silence eau / armer ; long (2 s) : reset |
| Ultrasons SR01 V3 | Numérique (`TRIG`/`ECHO`) | `GPIO 12` / `GPIO 13` | Détection animal 2–7 cm (timeout `pulseIn` 25 ms) |
| Relais 5V + Pompe DC 3V | Sortie TOR (`HIGH`) | `GPIO 25` | Coupure < 20 % eau et temporisation max **60 s** |
| LED blanche | Sortie TOR (`HIGH`) | `GPIO 27` | Veilleuse nocturne auto + clignotement alarme |
| Buzzer passif | Sortie PWM (LEDC ch. 4) | `GPIO 16` | Mélodie PIR, sirène serveur, bips discrets eau basse |
| Ventilateur (Moteur 130) | Sortie pont (`IN+`/`IN-`) | `GPIO 19` / `GPIO 18` | Auto si `T >= 29 °C` (arrêt `<= 26 °C`) + sécurité durée |
| Servomoteur 9G (porte mangeoire) | PWM (`ESP32Servo`, timer 0) | `GPIO 26` | `80°` ouvert, `180°` fermé (forcé fermé en alarme) |
| Écran LCD 1602 | Bus I2C (`0x27`) | `SDA` (`21`) / `SCL` (`22`) | 4 pages sans scintillement + bandeau d'alerte prioritaire |

> **Sécurité électrique KS0567** : alimenter impérativement la carte avec le bloc **6 piles AA (ou alimentation 5 V / ≥ 1,5 A)** lorsque le ventilateur, le servomoteur et la pompe sont utilisés. Ne pas faire déborder les bacs d'eau à proximité des cartes électroniques.

---

## Fonctionnalités et conditions implémentées

### A1 — Gestion intelligente de l'arrosage
- Moyenne glissante sur 10 échantillons pour l'humidité du sol (`0–100 %`).
- Démarrage automatique sous `30 %`, arrêt à `>= 50 %` (hystérésis), suspendu automatiquement s'il pleut (`SKIP_AUTO_IRRIGATION_ON_RAIN`).
- **Sécurité anti-marche à sec** : arrêt immédiat et verrouillage de la pompe (même sur ordre distant RPC/Telegram) si niveau d'eau `< 20 %` (`SEUIL_BAS`) ; réautorisation uniquement au-dessus de `35 %` (`SEUIL_HAUT`).
- **Temporisation de sécurité 60 s (FC3)** : coupure matérielle après `60 s` continus via `millis()` (résistant au débordement à 49,7 jours), suivie d'un repos de `120 s`.

### A2 — Gestion de l'environnement et mode nuit
- Hystérésis jour/nuit sur la photorésistance (`<= 400` nuit, `>= 700` jour) commandant automatiquement la LED veilleuse.
- Ventilation automatique par hystérésis thermique (`>= 29 °C` ON, `<= 26 °C` OFF) avec sécurité de durée max.
- Surveillance des températures anormales (`<= 4 °C` ou `>= 32 °C`) et tolérance aux erreurs DHT11.

### A3 — Sécurité intrusion et mangeoire intelligente
- Détection PIR filtrée (chauffe `5 s`, confirmation `300 ms`), active la nuit par défaut (`ALARM_PIR_ONLY_AT_NIGHT`), avec alarme sonore (mélodie) + visuelle (LED clignotante) et anti-spam Telegram `60 s`.
- Bouton poussoir : arrêt immédiat de toute alarme (locale ou serveur) sur appui court, mise en sourdine du bip d'eau basse, armement/désarmement hors alarme, et acquittement/réarmement complet sur appui long (`2 s`).
- Mangeoire automatique par ultrasons (`2–7 cm` → ouverture à `80°` pendant `3 s`, sinon fermeture à `180°`). **Verrouillée fermée** dès qu'une alarme est active.

### A4 — Supervision, RPC (`eilco-ESP32-FarmKit`), repli local et rapport nocturne
- **Connexion Wi-Fi bornée à 10 s** au démarrage : si la box ou le serveur ne répond pas, la ferme bascule immédiatement en **mode autonome local** et retente en arrière-plan toutes les `30 s` sans jamais bloquer.
- **Contrat `POST /rpc` exact** :
  - Envoi toutes les `3 s` de `{"function":"tick","kwargs":{...,"components":{"alarme":...,"pompe":...,"led":...,"ventilateur":...,"porte":...}}}`.
  - Traitement des réponses serveur : `alert` (vision caméra `renard`/`passant` ou Telegram), `set_output` (sur les 5 composants), et `noop` (récupère la prévision météo nocturne `temperature_night_c` / `humidity_night_pct` pour l'écran LCD et le rapport).
- **Journal horodaté (64 événements) & Rapport nocturne** : généré automatiquement au lever du jour (min/max T° et HR, min sol/eau, nombre d'arrosages, intrusions PIR, alertes serveur, coupures 60 s, anomalies thermiques), consultable sur le port série (`report`) et envoyé sur Telegram.

---

## Installation et téléversement (Arduino IDE)

1. Installer l'extension carte **esp32 by Espressif Systems** (version recommandée par Keyestudio : **3.1.3**, compatible Core 2.x/3.x) et sélectionner **ESP32 Dev Module**.
2. Installer les bibliothèques du kit KS0567 dans Arduino IDE :
   - `LiquidCrystal I2C` (adresse `0x27`)
   - `ESP32Servo`
   - `dht11` (incluse dans le pack Keyestudio ; `DHT sensor library` d'Adafruit est également détectée automatiquement si `dht11.h` est absente)
3. Copier `smart_farm/secrets.h.example` vers `smart_farm/secrets.h` et renseigner :
   - `WIFI_SSID` / `WIFI_PASSWORD` (réseau **2,4 GHz** obligatoire)
   - `SERVER_HOST` / `SERVER_PORT` (IP du Mac/PC exécutant `uv run python main.py` sur `eilco-ESP32-FarmKit`)
   - Optionnel : `TELEGRAM_BOT_TOKEN` et `TELEGRAM_CHAT_ID` pour les notifications directes ESP32 (laisser vides si vous utilisez uniquement le bot du serveur Python).
4. Ouvrir `smart_farm/smart_farm.ino`, compiler et téléverser.

---

## Étalonnage et commandes série (`115200 bauds`)

Ouvrir le moniteur série Arduino à **`115200 bauds`** (`NL`/`CR`) :

- `help` : affiche l'aide des commandes.
- `status` : affiche l'état instantané complet (Wi-Fi, RPC, capteurs, sorties, alarmes).
- `calib` : active/désactive l'affichage toutes les 2 s des valeurs brutes `0..4095` pour ajuster `SOIL_RAW_DRY/WET`, `WATER_RAW_EMPTY/FULL`, `LIGHT_NIGHT_ENTER_RAW/EXIT_RAW` et `RAIN_START_RAW/STOP_RAW` dans `smart_farm/config.h`.
- `report` : affiche le rapport nocturne et les 15 derniers événements horodatés.
- `arm` / `disarm` / `ack` : arme, désarme ou acquitte les alarmes et sécurités.
- `test pump|fan|led|door|alarm|stop` : teste individuellement chaque actionneur pendant `3 s` (la pompe reste protégée si le niveau d'eau est `< 20 %`).

---

## Lancer les tests automatisés (Linux / macOS)

### 1. Tests unitaires C++17 (T01–T12, rollover `millis()`, protocole RPC)
```bash
g++ -std=c++17 -Wall -Wextra -Werror -Ismart_farm \
  smart_farm/farm_logic.cpp smart_farm/rpc_protocol.cpp tests/test_farm_logic.cpp \
  -o /tmp/test_farm_logic && /tmp/test_farm_logic
```

### 2. Tests contrat JSON `POST /rpc`
```bash
pytest tests/test_rpc_contract.py
```

Le protocole complet des 12 essais maquette/banc est détaillé dans [docs/TESTS_T01_T12.md](docs/TESTS_T01_T12.md).
