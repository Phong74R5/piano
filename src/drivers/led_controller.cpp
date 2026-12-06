#include "drivers/led_controller.h"
#include "core/config.h"

#include <Adafruit_NeoPixel.h>
#include <math.h>
#include <string.h>
#include <freertos/FreeRTOS.h>
#include <freertos/portmacro.h>

LedController Leds;

namespace {

struct KeyLedState {
    bool held;
    uint32_t fadeColor;
    uint32_t releaseMs;
    uint16_t fadeDurationMs;

    uint32_t flashColor;
    uint32_t flashStartMs;
    uint32_t flashEndMs;
    uint16_t flashPeriodMs;
};

struct LedRenderSnapshot {
    uint8_t brightnessPct;
    uint8_t capPct;
    bool enabled;
    int8_t targetKey;
    uint32_t targetColor;
    KeyLedState keys[NUM_LEDS];
};

static Adafruit_NeoPixel s_strip(NUM_LEDS, PIN_LED_DATA, NEO_GRB + NEO_KHZ800);
static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;
static LedRenderSnapshot s_state;
static LedRenderSnapshot s_renderSnap;

static inline uint8_t chanR(uint32_t c) { return (uint8_t)((c >> 16) & 0xFF); }
static inline uint8_t chanG(uint32_t c) { return (uint8_t)((c >> 8) & 0xFF); }
static inline uint8_t chanB(uint32_t c) { return (uint8_t)(c & 0xFF); }

} // namespace

void LedController::begin() {
    portENTER_CRITICAL(&s_mux);
    memset(&s_state, 0, sizeof(s_state));
    s_state.brightnessPct = LED_BRI_DEFAULT;
    s_state.capPct = 100;
    s_state.enabled = true;
    s_state.targetKey = -1;
    s_state.targetColor = 0;
    portEXIT_CRITICAL(&s_mux);

    s_strip.begin();
    s_strip.clear();
    s_strip.show();
}

void LedController::setBrightness(uint8_t pct) {
    uint8_t clamped = clampv<uint8_t>(pct, 0, 100);
    portENTER_CRITICAL(&s_mux);
    s_state.brightnessPct = clamped;
    portEXIT_CRITICAL(&s_mux);
}

void LedController::setBrightnessCap(uint8_t pct) {
    uint8_t clamped = clampv<uint8_t>(pct, 0, 100);
    portENTER_CRITICAL(&s_mux);
    s_state.capPct = clamped;
    portEXIT_CRITICAL(&s_mux);
}

void LedController::setEnabled(bool on) {
    portENTER_CRITICAL(&s_mux);
    s_state.enabled = on;
    portEXIT_CRITICAL(&s_mux);
}

void LedController::keyHeld(uint8_t key, uint32_t color) {
    if (key >= NUM_LEDS) {
        return;
    }
    portENTER_CRITICAL(&s_mux);
    s_state.keys[key].held = true;
    s_state.keys[key].fadeColor = color;
    s_state.keys[key].fadeDurationMs = 0;
    portEXIT_CRITICAL(&s_mux);
}

void LedController::keyReleased(uint8_t key, uint16_t fadeMs) {
    if (key >= NUM_LEDS) {
        return;
    }
    uint32_t now = millis();
    portENTER_CRITICAL(&s_mux);
    s_state.keys[key].held = false;
    s_state.keys[key].releaseMs = now;
    s_state.keys[key].fadeDurationMs = fadeMs;
    portEXIT_CRITICAL(&s_mux);
}

void LedController::setTarget(int8_t key, uint32_t color) {
    portENTER_CRITICAL(&s_mux);
    if (key < 0 || key >= (int8_t)NUM_LEDS) {
        s_state.targetKey = -1;
        s_state.targetColor = 0;
    } else {
        s_state.targetKey = key;
        s_state.targetColor = color;
    }
    portEXIT_CRITICAL(&s_mux);
}

void LedController::flash(uint8_t key, uint32_t color, uint8_t blinks, uint16_t periodMs) {
    if (key >= NUM_LEDS || blinks == 0) {
        return;
    }
    uint16_t period = (periodMs > 0) ? periodMs : 100;
    uint32_t now = millis();
    portENTER_CRITICAL(&s_mux);
    s_state.keys[key].flashColor = color;
    s_state.keys[key].flashStartMs = now;
    s_state.keys[key].flashPeriodMs = period;
    s_state.keys[key].flashEndMs = now + (uint32_t)blinks * (uint32_t)period;
    portEXIT_CRITICAL(&s_mux);
}

void LedController::clearAll() {
    portENTER_CRITICAL(&s_mux);
    s_state.targetKey = -1;
    s_state.targetColor = 0;
    memset(s_state.keys, 0, sizeof(s_state.keys));
    portEXIT_CRITICAL(&s_mux);
}

void LedController::update(uint32_t nowMs) {
    LedRenderSnapshot& snap = s_renderSnap;
    portENTER_CRITICAL(&s_mux);
    snap = s_state;
    portEXIT_CRITICAL(&s_mux);

    if (!snap.enabled) {
        s_strip.clear();
        s_strip.show();
        return;
    }

    uint8_t effPct = (snap.brightnessPct < snap.capPct) ? snap.brightnessPct : snap.capPct;
    float scale = ((float)effPct / 100.0f) * ((float)LED_MAX_VALUE / 255.0f);

    // Hiệu ứng "thở" nhẹ 0.70..1.00 chu kỳ 1.5s cho nốt hướng dẫn
    float phaseRad = (float)(nowMs % 1500UL) * (2.0f * (float)M_PI / 1500.0f);
    float breath = 0.85f + 0.15f * sinf(phaseRad);

    for (uint8_t i = 0; i < NUM_LEDS; ++i) {
        const KeyLedState& ks = snap.keys[i];

        float r = 0.0f;
        float g = 0.0f;
        float b = 0.0f;

        // Lớp 1: Target
        if ((int8_t)i == snap.targetKey) {
            r = (float)chanR(snap.targetColor) * breath;
            g = (float)chanG(snap.targetColor) * breath;
            b = (float)chanB(snap.targetColor) * breath;
        }

        // Lớp 2: Held / Fade
        float fadeLevel = 0.0f;
        if (ks.held) {
            fadeLevel = 1.0f;
        } else if (ks.fadeDurationMs > 0) {
            int32_t elapsed = (int32_t)(nowMs - ks.releaseMs);
            if (elapsed >= 0 && elapsed < (int32_t)ks.fadeDurationMs) {
                fadeLevel = 1.0f - ((float)elapsed / (float)ks.fadeDurationMs);
            }
        }

        if (fadeLevel > 0.0f) {
            float rf = (float)chanR(ks.fadeColor) * fadeLevel;
            float gf = (float)chanG(ks.fadeColor) * fadeLevel;
            float bf = (float)chanB(ks.fadeColor) * fadeLevel;
            if (rf > r) r = rf;
            if (gf > g) g = gf;
            if (bf > b) b = bf;
        }

        // Lớp 3: Flash cảnh báo (sáng nửa đầu mỗi chu kỳ)
        if (ks.flashPeriodMs > 0 &&
            (int32_t)(ks.flashEndMs - nowMs) > 0 &&
            (int32_t)(nowMs - ks.flashStartMs) >= 0) {
            uint32_t phase = (uint32_t)(nowMs - ks.flashStartMs) % (uint32_t)ks.flashPeriodMs;
            if (phase < (uint32_t)(ks.flashPeriodMs / 2U)) {
                r = (float)chanR(ks.flashColor);
                g = (float)chanG(ks.flashColor);
                b = (float)chanB(ks.flashColor);
            }
        }

        uint8_t outR = clampv<uint8_t>((uint8_t)(r * scale + 0.5f), 0, 255);
        uint8_t outG = clampv<uint8_t>((uint8_t)(g * scale + 0.5f), 0, 255);
        uint8_t outB = clampv<uint8_t>((uint8_t)(b * scale + 0.5f), 0, 255);

        uint32_t packed = ((uint32_t)outR << 16) | ((uint32_t)outG << 8) | (uint32_t)outB;
        uint32_t gammaCorrected = s_strip.gamma32(packed);

        uint8_t hwIdx = LED_REVERSE ? (uint8_t)(NUM_LEDS - 1 - i) : i;
        s_strip.setPixelColor(hwIdx, gammaCorrected);
    }

    s_strip.show();
}
