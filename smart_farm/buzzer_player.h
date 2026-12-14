#pragma once

#include "farm_logic.h"

#include <cstdint>

class BuzzerPlayer {
public:
    void begin(uint8_t pin, uint8_t ledc_channel = 4);
    void setMode(AlarmSoundMode mode, uint32_t now_ms);
    void playFeedbackBeep(bool armed, uint32_t now_ms);
    void playTestTone(uint32_t freq_hz, uint32_t duration_ms, uint32_t now_ms);
    void stop();
    void update(uint32_t now_ms);

    bool hasLedOverride() const;
    bool ledBlinkState() const { return led_blink_; }
    AlarmSoundMode mode() const { return mode_; }

private:
    void writeTone(uint32_t freq_hz);

    uint8_t pin_ = 16;
    uint8_t channel_ = 4;
    bool initialized_ = false;

    AlarmSoundMode mode_ = SOUND_NONE;
    uint32_t step_index_ = 0;
    uint32_t step_start_ms_ = 0;
    bool in_pause_ = false;
    bool led_blink_ = false;

    bool feedback_active_ = false;
    bool feedback_armed_ = true;
    uint8_t feedback_step_ = 0;
    uint32_t feedback_step_ms_ = 0;

    bool test_active_ = false;
    uint32_t test_start_ms_ = 0;
    uint32_t test_duration_ms_ = 0;
};
