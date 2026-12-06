#include "drivers/key_matrix.h"
#include "core/config.h"

#include <atomic>
#include <string.h>

KeyMatrix Matrix;

namespace {

static const uint8_t TOTAL_SWITCHES = MATRIX_ROWS * MATRIX_COLS; // 30 nút

struct SwitchState {
    bool stable;
    uint16_t cnt;
    uint32_t pressMs;
    uint32_t nextRepeatMs;
};

static SwitchState s_sw[TOTAL_SWITCHES];
static InputCallback s_callback = NULL;
static std::atomic<uint32_t> s_keyMask(0);

} // namespace

void KeyMatrix::begin(InputCallback cb) {
    s_callback = cb;
    memset(s_sw, 0, sizeof(s_sw));
    s_keyMask.store(0);

    // Rev 3: TTP223B -> 3.3V buffer -> NMOS. Source=ROW; COL -> diode -> drain.
    // Inactive rows MUST be driven HIGH to turn unselected row MOSFETs off.
    // Preload HIGH before enabling the output to avoid a transient selected row.
    for (uint8_t r = 0; r < MATRIX_ROWS; ++r) {
        digitalWrite(ROW_PINS[r], HIGH);
        pinMode(ROW_PINS[r], OUTPUT);
    }

    // Lưu ý: GPIO 39..42 là chân JTAG pad nhưng mặc định ESP32-S3 dùng USB-JTAG,
    // hàm pinMode() sẽ chuyển các chân này sang chế độ GPIO bình thường.
    // Khuyến nghị gắn thêm trở kéo lên ngoài 10k Ohm trên các chân COL để chống nhiễu.
    for (uint8_t c = 0; c < MATRIX_COLS; ++c) {
        pinMode(COL_PINS[c], INPUT_PULLUP);
    }
}

void KeyMatrix::scan(uint32_t nowMs) {
    uint32_t mask = s_keyMask.load();

    for (uint8_t r = 0; r < MATRIX_ROWS; ++r) {
        digitalWrite(ROW_PINS[r], LOW);
        delayMicroseconds(MATRIX_SETTLE_US);

        for (uint8_t c = 0; c < MATRIX_COLS; ++c) {
            bool raw = (digitalRead(COL_PINS[c]) == LOW);
            uint8_t idx = (uint8_t)(r * MATRIX_COLS + c);
            SwitchState& sw = s_sw[idx];

            bool isBtn = (idx >= NUM_PIANO_KEYS);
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
                            mask |= (1UL << idx);
                        } else {
                            mask &= ~(1UL << idx);
                        }
                        s_keyMask.store(mask);

                        if (s_callback != NULL) {
                            InputEvent ev;
                            ev.type = raw ? InputType::KeyDown : InputType::KeyUp;
                            ev.id = idx;
                            ev.timeMs = nowMs;
                            s_callback(ev);
                        }
                    } else {
                        uint8_t btnId = (uint8_t)(idx - NUM_PIANO_KEYS);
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

                // Auto-repeat chỉ áp dụng cho nút BTN_UP và BTN_DOWN
                if (isBtn && sw.stable) {
                    uint8_t btnId = (uint8_t)(idx - NUM_PIANO_KEYS);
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

        digitalWrite(ROW_PINS[r], HIGH);
    }
}

uint32_t KeyMatrix::keyMask() const {
    return s_keyMask.load();
}
