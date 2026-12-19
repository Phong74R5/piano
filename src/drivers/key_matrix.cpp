#include "drivers/key_matrix.h"
#include "core/config.h"
#include "drivers/power_manager.h"
#include "drivers/rtc_manager.h"
#include <Wire.h>

#include <freertos/FreeRTOS.h>
#include <freertos/portmacro.h>
#include <string.h>

KeyMatrix Matrix;

namespace {

static const uint8_t TOTAL_SWITCHES = NUM_PIANO_KEYS + BTN_COUNT;
static const uint8_t EXPANDER_ADDR = 0x20;

struct SwitchState {
    bool stable;
    uint16_t cnt;
    uint32_t pressMs;
    uint32_t nextRepeatMs;
};

static SwitchState s_sw[TOTAL_SWITCHES];
static InputCallback s_callback = NULL;
static uint64_t s_keyMask = 0;
static portMUX_TYPE s_maskMux = portMUX_INITIALIZER_UNLOCKED;
static bool s_pwrBtnReleasedSinceBoot = false;
static bool s_pwrHoldTriggered = false;

static uint64_t loadMask() {
    portENTER_CRITICAL(&s_maskMux);
    uint64_t value = s_keyMask;
    portEXIT_CRITICAL(&s_maskMux);
    return value;
}

static void storeMask(uint64_t value) {
    portENTER_CRITICAL(&s_maskMux);
    s_keyMask = value;
    portEXIT_CRITICAL(&s_maskMux);
}

} // namespace

void KeyMatrix::begin(InputCallback cb) {
    s_callback = cb;
    memset(s_sw, 0, sizeof(s_sw));
    storeMask(0);

    pinMode(BTN_CONFIG_PIN, INPUT_PULLUP);
    pinMode(KEY_INT_PIN, INPUT_PULLUP);
    s_pwrBtnReleasedSinceBoot = (digitalRead(BTN_CONFIG_PIN) != LOW);
    s_pwrHoldTriggered = false;

    if (Rtc.lockBus()) {
        Wire.beginTransmission(EXPANDER_ADDR);
        Wire.write(uint8_t(0xFF));
        Wire.write(uint8_t(0xFF));
        if (Wire.endTransmission() != 0)
            Serial.println("[Keys] PCF8575 0x20 missing");
        Rtc.unlockBus();
    }
}

void KeyMatrix::scan(uint32_t nowMs) {
    uint64_t mask = loadMask();
    bool rawKeys[NUM_PIANO_KEYS] = {};
    bool rawBtns[BTN_COUNT] = {};
    bool valid = false;
    if (Rtc.lockBus(10)) {
        valid = true;
        for (uint8_t r = 0; r < MATRIX_ROWS; ++r) {
            const uint16_t outputs = (uint16_t)~(1U << ROW_PINS[r]);
            Wire.beginTransmission(EXPANDER_ADDR);
            Wire.write((uint8_t)outputs);
            Wire.write((uint8_t)(outputs >> 8));
            if (Wire.endTransmission() != 0) { valid = false; break; }
            delayMicroseconds(MATRIX_SETTLE_US);
            if (Wire.requestFrom((int)EXPANDER_ADDR, 2) != 2) { valid = false; break; }
            const uint8_t lo = Wire.read();
            const uint8_t hi = Wire.read();
            const uint16_t input = (uint16_t)lo | ((uint16_t)hi << 8);
            for (uint8_t c = 0; c < MATRIX_COLS; ++c) {
                const bool pressed = (input & (1U << COL_PINS[c])) == 0;
                const uint8_t key = (uint8_t)(r * MATRIX_COLS + c);
                if (key < NUM_PIANO_KEYS) {
                    rawKeys[key] = pressed;
                }
                if (r == 5) {
                    if (c == 2) rawBtns[BTN_MENU] = pressed;
                    else if (c == 3) rawBtns[BTN_UP] = pressed;
                    else if (c == 4) rawBtns[BTN_DOWN] = pressed;
                    else if (c == 5) rawBtns[BTN_SEL] = pressed;
                }
            }
        }
        Wire.beginTransmission(EXPANDER_ADDR);
        Wire.write(uint8_t(0xFF));
        Wire.write(uint8_t(0xFF));
        if (Wire.endTransmission() != 0) valid = false;
        Rtc.unlockBus();
    }

    const bool cfgRaw = (digitalRead(BTN_CONFIG_PIN) == LOW);
    if (!s_pwrBtnReleasedSinceBoot) {
        if (!cfgRaw) {
            s_pwrBtnReleasedSinceBoot = true;
        }
        rawBtns[BTN_CONFIG] = false;
    } else {
        rawBtns[BTN_CONFIG] = cfgRaw;
    }

    for (uint8_t idx = 0; idx < TOTAL_SWITCHES; ++idx) {
        const bool isBtn = (idx >= NUM_PIANO_KEYS);
        const uint8_t btnId = isBtn ? (uint8_t)(idx - NUM_PIANO_KEYS) : 0;
        if (!valid && (!isBtn || btnId != BTN_CONFIG)) {
            continue;
        }
        const bool raw = isBtn ? rawBtns[btnId] : rawKeys[idx];
        SwitchState& sw = s_sw[idx];

        uint16_t debounceTicks = isBtn ? (uint16_t)(BTN_DEBOUNCE_MS / SCAN_PERIOD_MS)
                                       : (uint16_t)(KEY_DEBOUNCE_MS / SCAN_PERIOD_MS);
        if (debounceTicks == 0) {
            debounceTicks = 1;
        }

        if (raw != sw.stable) {
            sw.cnt++;
            if (sw.cnt >= debounceTicks) {
                sw.stable = raw;
                sw.cnt = 0;

                if (!isBtn) {
                    if (raw) {
                        mask |= (1ULL << idx);
                    } else {
                        mask &= ~(1ULL << idx);
                    }
                    storeMask(mask);

                    if (s_callback != NULL) {
                        InputEvent ev;
                        ev.type = raw ? InputType::KeyDown : InputType::KeyUp;
                        ev.id = idx;
                        ev.timeMs = nowMs;
                        s_callback(ev);
                    }
                } else {
                    if (raw) {
                        sw.pressMs = nowMs;
                        sw.nextRepeatMs = nowMs + AUTOREPEAT_DELAY_MS;
                        if (s_callback != NULL) {
                            InputEvent ev;
                            ev.type = InputType::ButtonPress;
                            ev.id = btnId;
                            ev.timeMs = nowMs;
                            s_callback(ev);
                        }
                    } else {
                        if (s_callback != NULL) {
                            InputEvent ev;
                            ev.type = InputType::ButtonRelease;
                            ev.id = btnId;
                            ev.timeMs = nowMs;
                            s_callback(ev);
                        }
                    }
                }
            }
        } else {
            sw.cnt = 0;

            if (isBtn && sw.stable) {
                if (btnId == BTN_CONFIG && s_pwrBtnReleasedSinceBoot && !s_pwrHoldTriggered &&
                    (uint32_t)(nowMs - sw.pressMs) >= BTN_POWEROFF_HOLD_MS) {
                    s_pwrHoldTriggered = true;
                    Power.powerOff();
                }
                // Auto-repeat chỉ áp dụng cho nút BTN_UP và BTN_DOWN
                if ((btnId == BTN_UP || btnId == BTN_DOWN) &&
                    (int32_t)(nowMs - sw.nextRepeatMs) >= 0) {
                    if (s_callback != NULL) {
                        InputEvent ev;
                        ev.type = InputType::ButtonRepeat;
                        ev.id = btnId;
                        ev.timeMs = nowMs;
                        s_callback(ev);
                    }
                    uint32_t heldMs = (uint32_t)(nowMs - sw.pressMs);
                    uint32_t rate = (heldMs >= AUTOREPEAT_FAST_AFTER_MS)
                                        ? AUTOREPEAT_FAST_RATE_MS
                                        : AUTOREPEAT_RATE_MS;
                    sw.nextRepeatMs = nowMs + rate;
                }
            }
        }
    }
}

uint64_t KeyMatrix::keyMask() const {
    return loadMask();
}
