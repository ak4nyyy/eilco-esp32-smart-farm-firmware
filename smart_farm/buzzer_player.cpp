#include "buzzer_player.h"

#include <Arduino.h>

namespace {

// Mélodie d'alarme PIR inspirée du module 2 (rapport section 7.2)
constexpr uint16_t kPirMelody[] = {659, 523, 659, 523, 784, 659, 880, 0};
constexpr uint16_t kPirDurationsMs[] = {160, 160, 160, 160, 200, 160, 260, 300};
constexpr uint32_t kPirLen = sizeof(kPirMelody) / sizeof(kPirMelody[0]);

// Sirène serveur urgente (alerte vision/Telegram)
constexpr uint16_t kServerSirenFreqs[] = {880, 1320, 880, 1320, 0};
constexpr uint16_t kServerSirenDurationsMs[] = {150, 150, 150, 150, 200};
constexpr uint32_t kServerSirenLen = sizeof(kServerSirenFreqs) / sizeof(kServerSirenFreqs[0]);

// Avertissement discret niveau d'eau < 20 % (2 bips puis silence 9,5 s)
constexpr uint16_t kWaterFreqs[] = {523, 0, 659, 0};
constexpr uint16_t kWaterDurationsMs[] = {90, 70, 110, 9500};
constexpr uint32_t kWaterLen = sizeof(kWaterFreqs) / sizeof(kWaterFreqs[0]);

}  // namespace

void BuzzerPlayer::begin(uint8_t pin, uint8_t ledc_channel) {
    pin_ = pin;
    channel_ = ledc_channel;
#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
    ledcAttachChannel(pin_, 1000, 8, channel_);
#else
    ledcSetup(channel_, 1000, 8);
    ledcAttachPin(pin_, channel_);
#endif
    initialized_ = true;
    writeTone(0);
}

void BuzzerPlayer::writeTone(uint32_t freq_hz) {
    if (!initialized_) {
        return;
    }
#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
    ledcWriteTone(pin_, freq_hz);
#else
    ledcWriteTone(channel_, freq_hz);
#endif
}

void BuzzerPlayer::setMode(AlarmSoundMode mode, uint32_t now_ms) {
    if (mode_ == mode) {
        return;
    }
    mode_ = mode;
    step_index_ = 0;
    step_start_ms_ = now_ms;
    in_pause_ = false;
    led_blink_ = false;

    if (mode_ == SOUND_NONE && !feedback_active_ && !test_active_) {
        writeTone(0);
    }
}

void BuzzerPlayer::playFeedbackBeep(bool armed, uint32_t now_ms) {
    feedback_active_ = true;
    feedback_armed_ = armed;
    feedback_step_ = 0;
    feedback_step_ms_ = now_ms;
    writeTone(armed ? 784 : 440);
    led_blink_ = true;
}

void BuzzerPlayer::playTestTone(uint32_t freq_hz, uint32_t duration_ms, uint32_t now_ms) {
    test_active_ = true;
    test_start_ms_ = now_ms;
    test_duration_ms_ = duration_ms;
    writeTone(freq_hz);
    led_blink_ = (freq_hz > 0);
}

void BuzzerPlayer::stop() {
    mode_ = SOUND_NONE;
    feedback_active_ = false;
    test_active_ = false;
    led_blink_ = false;
    writeTone(0);
}

bool BuzzerPlayer::hasLedOverride() const {
    return (mode_ != SOUND_NONE) || test_active_;
}

void BuzzerPlayer::update(uint32_t now_ms) {
    if (test_active_) {
        if (static_cast<uint32_t>(now_ms - test_start_ms_) >= test_duration_ms_) {
            test_active_ = false;
            led_blink_ = false;
            writeTone(0);
        }
        return;
    }

    if (feedback_active_) {
        uint32_t elapsed = static_cast<uint32_t>(now_ms - feedback_step_ms_);
        if (feedback_armed_) {
            if (feedback_step_ == 0 && elapsed >= 70) {
                feedback_step_ = 1;
                feedback_step_ms_ = now_ms;
                writeTone(0);
                led_blink_ = false;
            } else if (feedback_step_ == 1 && elapsed >= 50) {
                feedback_step_ = 2;
                feedback_step_ms_ = now_ms;
                writeTone(1046);
                led_blink_ = true;
            } else if (feedback_step_ == 2 && elapsed >= 80) {
                feedback_active_ = false;
                led_blink_ = false;
                writeTone(0);
            }
        } else {
            if (elapsed >= 120) {
                feedback_active_ = false;
                led_blink_ = false;
                writeTone(0);
            }
        }
        return;
    }

    if (mode_ == SOUND_NONE) {
        led_blink_ = false;
        return;
    }

    const uint16_t* freqs = nullptr;
    const uint16_t* durs = nullptr;
    uint32_t len = 0;

    if (mode_ == SOUND_SERVER_ALERT) {
        freqs = kServerSirenFreqs;
        durs = kServerSirenDurationsMs;
        len = kServerSirenLen;
    } else if (mode_ == SOUND_PIR_INTRUSION) {
        freqs = kPirMelody;
        durs = kPirDurationsMs;
        len = kPirLen;
    } else if (mode_ == SOUND_WATER_LOW) {
        freqs = kWaterFreqs;
        durs = kWaterDurationsMs;
        len = kWaterLen;
    }

    if (!freqs || !durs || len == 0) {
        return;
    }

    if (step_index_ >= len) {
        step_index_ = 0;
    }

    uint16_t cur_freq = freqs[step_index_];
    uint16_t cur_dur = durs[step_index_];

    if (!in_pause_) {
        writeTone(cur_freq);
        led_blink_ = (cur_freq > 0);
        if (static_cast<uint32_t>(now_ms - step_start_ms_) >= cur_dur) {
            if (cur_freq > 0 && mode_ == SOUND_PIR_INTRUSION) {
                in_pause_ = true;
                step_start_ms_ = now_ms;
                writeTone(0);
                led_blink_ = false;
            } else {
                step_index_ = (step_index_ + 1) % len;
                step_start_ms_ = now_ms;
            }
        }
    } else {
        if (static_cast<uint32_t>(now_ms - step_start_ms_) >= 45) {
            in_pause_ = false;
            step_index_ = (step_index_ + 1) % len;
            step_start_ms_ = now_ms;
        }
    }
}
