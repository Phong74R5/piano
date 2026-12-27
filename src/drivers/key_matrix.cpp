/**
 * @file key_matrix.cpp
 * @brief Triển khai driver quét ma trận phím PCF8575 (0x20), chống dội và lặp nút tự động.
 *
 * Phần cứng & Giao thức I2C:
 * - IC PCF8575 (quasi-bidirectional I/O) giao tiếp qua bus I2C0 dùng chung với RTC (100 kHz).
 * - Mỗi lượt quét kéo lần lượt 1 trong 6 chân hàng (P00..P05) xuống LOW, 15 chân còn lại giữ HIGH
 *   để đọc trạng thái kéo thấp (active-LOW) trên 7 chân cột (P10..P16) sau thời gian ổn định
 *   MATRIX_SETTLE_US (4 us). Sau khi quét xong, xuất 0xFFFF đưa tất cả chân về mức cao.
 * - Nút BTN_CONFIG nối trực tiếp GPIO2 (active-LOW), được đọc độc lập với bus I2C để đảm bảo
 *   tính năng giữ 2 giây tắt nguồn mềm luôn hoạt động kể cả khi bus I2C bận hoặc lỗi.
 *
 * Ngữ cảnh FreeRTOS & Đồng bộ:
 * - scan() chạy tuần hoàn trong InputTask (Core 1), khóa bus I2C0 qua Rtc.lockBus(10).
 * - Biến 64-bit s_keyMask được bảo vệ bằng spinlock s_maskMux vì phép đọc/ghi 64-bit không
 *   nguyên tử trên kiến trúc 32-bit của ESP32-S3.
 */
#include "drivers/key_matrix.h"
#include "core/app_log.h"
#include "core/config.h"
#include "drivers/power_manager.h"
#include "drivers/rtc_manager.h"
#include <Wire.h>

#include <freertos/FreeRTOS.h>
#include <freertos/portmacro.h>
#include <string.h>

KeyMatrix Matrix;

namespace {

// ============================================================================
// HẰNG SỐ NỘI BỘ & TRẠNG THÁI CHỐNG DỘI CHO TỪNG CÔNG TẮC
// ============================================================================

/// Nhãn log cho module quét phím.
static const char* const TAG = "Keys";

/// Tổng số công tắc được quản lý: 37 phím đàn (0..36) + 5 nút UI (37..41).
static const uint8_t TOTAL_SWITCHES = NUM_PIANO_KEYS + BTN_COUNT;

/// Địa chỉ I2C 7-bit của IC mở rộng 16-bit PCF8575 (A2=A1=A0=GND).
static const uint8_t EXPANDER_ADDR = 0x20;

/**
 * @brief Trạng thái lọc chống dội và hẹn giờ auto-repeat của một công tắc vật lý.
 */
struct SwitchState {
    bool stable;           ///< Trạng thái logic ổn định sau khi đã qua bộ lọc chống dội (true = đang nhấn)
    uint16_t cnt;          ///< Số chu kỳ quét liên tiếp có mức thô khác với trạng thái stable
    uint32_t pressMs;      ///< Mốc thời gian millis() tại thời điểm xác nhận nhấn xuống
    uint32_t nextRepeatMs; ///< Mốc thời gian millis() kế tiếp để phát sự kiện ButtonRepeat
};

/// Mảng trạng thái của toàn bộ 42 công tắc (37 phím đàn + 5 nút UI).
static SwitchState s_sw[TOTAL_SWITCHES];

/// Callback nhận sự kiện đầu vào do lớp ứng dụng đăng ký qua begin().
static InputCallback s_callback = NULL;

/// Mặt nạ 64-bit lưu trạng thái nhấn của 37 phím đàn (bit i tương ứng phím i).
static uint64_t s_keyMask = 0;

/// Spinlock bảo vệ truy cập nguyên tử tới s_keyMask giữa InputTask và các task đọc khác.
static portMUX_TYPE s_maskMux = portMUX_INITIALIZER_UNLOCKED;

/// Cờ đánh dấu người dùng đã nhả nút BTN_CONFIG ít nhất một lần kể từ lúc bật nguồn
/// (tránh nhận nhầm thao tác nhấn giữ bật máy thành bấm nút UI hoặc kích hoạt tắt nguồn).
static bool s_pwrBtnReleasedSinceBoot = false;

/// Cờ chốt một lần đảm bảo chỉ gọi Power.powerOff() đúng 1 lần khi giữ BTN_CONFIG đủ 2 giây.
static bool s_pwrHoldTriggered = false;

/**
 * @brief Đọc nguyên tử mặt nạ phím 64-bit trong vùng găng spinlock.
 * @return Giá trị bitmask hiện tại của các phím đang giữ.
 */
static uint64_t loadMask() {
    portENTER_CRITICAL(&s_maskMux);
    uint64_t value = s_keyMask;
    portEXIT_CRITICAL(&s_maskMux);
    return value;
}

/**
 * @brief Ghi nguyên tử mặt nạ phím 64-bit trong vùng găng spinlock.
 * @param value Giá trị bitmask mới cần cập nhật.
 */
static void storeMask(uint64_t value) {
    portENTER_CRITICAL(&s_maskMux);
    s_keyMask = value;
    portEXIT_CRITICAL(&s_maskMux);
}

} // namespace

// ============================================================================
// TRIỂN KHAI CÁC PHƯƠNG THỨC CÔNG KHAI CỦA KeyMatrix
// ============================================================================

void KeyMatrix::begin(InputCallback cb) {
    s_callback = cb;
    memset(s_sw, 0, sizeof(s_sw));
    storeMask(0);

    // Cấu hình nút nguồn/cấu hình trực tiếp (GPIO2) và chân ngắt open-drain INT# của PCF8575
    pinMode(BTN_CONFIG_PIN, INPUT_PULLUP);
    pinMode(KEY_INT_PIN, INPUT_PULLUP);
    // Chỉ cho phép xử lý BTN_CONFIG ngay nếu lúc khởi động nút đã ở trạng thái thả (HIGH)
    s_pwrBtnReleasedSinceBoot = (digitalRead(BTN_CONFIG_PIN) != LOW);
    s_pwrHoldTriggered = false;

    // Ghi 0xFFFF ra PCF8575 để đặt toàn bộ 16 chân ở chế độ kéo lên yếu (sẵn sàng làm ngõ vào/nhả hàng)
    if (Rtc.lockBus()) {
        Wire.beginTransmission(EXPANDER_ADDR);
        Wire.write(uint8_t(0xFF));
        Wire.write(uint8_t(0xFF));
        if (Wire.endTransmission() != 0)
            ESP_LOGE(TAG, "PCF8575 0x20 missing");
        Rtc.unlockBus();
    }
}

void KeyMatrix::scan(uint32_t nowMs) {
    uint64_t mask = loadMask();
    bool rawKeys[NUM_PIANO_KEYS] = {};
    bool rawBtns[BTN_COUNT] = {};
    bool valid = false;

    // ------------------------------------------------------------------------
    // 1. Quét ma trận 6 hàng x 7 cột qua PCF8575 (giữ khóa bus I2C0 tối đa 10 ms)
    // ------------------------------------------------------------------------
    if (Rtc.lockBus(10)) {
        valid = true;
        for (uint8_t r = 0; r < MATRIX_ROWS; ++r) {
            // Kéo duy nhất 1 chân hàng r xuống mức LOW (bit = 0), giữ 15 chân còn lại mức HIGH (bit = 1)
            const uint16_t outputs = (uint16_t)~(1U << ROW_PINS[r]);
            Wire.beginTransmission(EXPANDER_ADDR);
            // PCF8575 nhận 2 byte theo thứ tự little-endian: Port 0 (P00..P07) trước, Port 1 (P10..P17) sau
            Wire.write((uint8_t)outputs);
            Wire.write((uint8_t)(outputs >> 8));
            if (Wire.endTransmission() != 0) { valid = false; break; }

            // Chờ điện dung ký sinh đường mạch hàng/cột ổn định trước khi đọc trạng thái cột
            delayMicroseconds(MATRIX_SETTLE_US);

            if (Wire.requestFrom((int)EXPANDER_ADDR, 2) != 2) { valid = false; break; }
            const uint8_t lo = Wire.read();
            const uint8_t hi = Wire.read();
            const uint16_t input = (uint16_t)lo | ((uint16_t)hi << 8);

            // Giải mã từng cột c trên hàng r: phím nhấn kéo chân cột xuống LOW qua diode chống ghosting
            for (uint8_t c = 0; c < MATRIX_COLS; ++c) {
                const bool pressed = (input & (1U << COL_PINS[c])) == 0;
                const uint8_t key = (uint8_t)(r * MATRIX_COLS + c);
                if (key < NUM_PIANO_KEYS) {
                    rawKeys[key] = pressed;
                }
                // Hàng 5 có 2 phím đàn cuối (cột 0..1: B5, C6) và 4 nút UI (cột 2..5)
                if (r == 5) {
                    if (c == 2) rawBtns[BTN_MENU] = pressed;
                    else if (c == 3) rawBtns[BTN_UP] = pressed;
                    else if (c == 4) rawBtns[BTN_DOWN] = pressed;
                    else if (c == 5) rawBtns[BTN_SEL] = pressed;
                }
            }
        }
        // Trả toàn bộ 16 chân PCF8575 về HIGH để giảm dòng tĩnh và chuẩn bị trạng thái nghỉ
        Wire.beginTransmission(EXPANDER_ADDR);
        Wire.write(uint8_t(0xFF));
        Wire.write(uint8_t(0xFF));
        if (Wire.endTransmission() != 0) valid = false;
        Rtc.unlockBus();
    }

    // ------------------------------------------------------------------------
    // 2. Đọc nút nguồn/cấu hình trực tiếp trên GPIO2 (độc lập với trạng thái bus I2C)
    // ------------------------------------------------------------------------
    const bool cfgRaw = (digitalRead(BTN_CONFIG_PIN) == LOW);
    if (!s_pwrBtnReleasedSinceBoot) {
        // Bỏ qua tín hiệu nhấn cho tới khi người dùng nhả nút sau thao tác bật nguồn
        if (!cfgRaw) {
            s_pwrBtnReleasedSinceBoot = true;
        }
        rawBtns[BTN_CONFIG] = false;
    } else {
        rawBtns[BTN_CONFIG] = cfgRaw;
    }

    // ------------------------------------------------------------------------
    // 3. Chống dội (debounce), cập nhật bitmask, phát sự kiện & xử lý giữ/lặp nút
    // ------------------------------------------------------------------------
    for (uint8_t idx = 0; idx < TOTAL_SWITCHES; ++idx) {
        const bool isBtn = (idx >= NUM_PIANO_KEYS);
        const uint8_t btnId = isBtn ? (uint8_t)(idx - NUM_PIANO_KEYS) : 0;
        // Nếu lượt đọc I2C thất bại, bỏ qua các công tắc trên PCF8575 nhưng vẫn xử lý BTN_CONFIG
        if (!valid && (!isBtn || btnId != BTN_CONFIG)) {
            continue;
        }
        const bool raw = isBtn ? rawBtns[btnId] : rawKeys[idx];
        SwitchState& sw = s_sw[idx];

        // Số mẫu ổn định liên tiếp cần đạt để xác nhận đổi trạng thái (tối thiểu 1 chu kỳ quét)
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
                    // Cập nhật bitmask nguyên tử cho phím đàn trước khi gọi callback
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
                        // Ghi nhận mốc nhấn nút để tính thời gian giữ tắt nguồn và chu kỳ lặp đầu tiên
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
            // Tín hiệu khớp trạng thái ổn định hiện tại -> xóa bộ đếm nhiễu
            sw.cnt = 0;

            if (isBtn && sw.stable) {
                // Giữ nút BTN_CONFIG đủ BTN_POWEROFF_HOLD_MS (2 giây) -> kích hoạt quy trình tắt nguồn mềm
                if (btnId == BTN_CONFIG && s_pwrBtnReleasedSinceBoot && !s_pwrHoldTriggered &&
                    (uint32_t)(nowMs - sw.pressMs) >= BTN_POWEROFF_HOLD_MS) {
                    s_pwrHoldTriggered = true;
                    Power.powerOff();
                }
                // Lặp tự động (auto-repeat) 2 tốc độ chỉ áp dụng cho nút BTN_UP và BTN_DOWN.
                // Dùng hiệu có dấu (int32_t) để so sánh an toàn khi millis() tràn 32-bit.
                if ((btnId == BTN_UP || btnId == BTN_DOWN) &&
                    (int32_t)(nowMs - sw.nextRepeatMs) >= 0) {
                    if (s_callback != NULL) {
                        InputEvent ev;
                        ev.type = InputType::ButtonRepeat;
                        ev.id = btnId;
                        ev.timeMs = nowMs;
                        s_callback(ev);
                    }
                    // Tăng tốc độ lặp từ AUTOREPEAT_RATE_MS sang AUTOREPEAT_FAST_RATE_MS sau khi giữ lâu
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
