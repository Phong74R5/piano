/**
 * @file led_controller.cpp
 * @brief Triển khai điều khiển dải 37 LED WS2812D-F5 với kiến trúc hòa trộn 3 lớp và hiệu chỉnh gamma.
 *
 * Giao diện phần cứng:
 * - Điều khiển qua thư viện Adafruit_NeoPixel (tự động dùng ngoại vi RMT trên ESP32-S3),
 *   thứ tự byte màu NEO_GRB, tốc độ 800 kHz trên chân PIN_LED_DATA (GPIO16).
 * - Độ sáng đầu ra bị giới hạn nhân thêm tỷ lệ LED_MAX_VALUE / 255 để khống chế dòng tiêu thụ đỉnh
 *   trên đường nguồn 5V của mạch.
 *
 * Mô hình đồng bộ & bộ nhớ:
 * - Các tác vụ điều khiển (InputTask, PowerTask, UiTask) cập nhật s_state trong vùng găng spinlock s_mux.
 * - LedTask (Core 1) chụp nguyên tử s_state sang vùng đệm tĩnh s_renderSnap trong vài micro giây,
 *   nhả spinlock rồi mới tính toán dấu phẩy động và truyền dữ liệu RMT, tránh chặn các tác vụ khác
 *   và tránh tốn vùng nhớ stack của LedTask.
 */
#include "drivers/led_controller.h"
#include "core/config.h"

#include <Adafruit_NeoPixel.h>
#include <math.h>
#include <string.h>
#include <freertos/FreeRTOS.h>
#include <freertos/portmacro.h>

LedController Leds;

namespace {

// ============================================================================
// CẤU TRÚC TRẠNG THÁI LED & BIẾN TĨNH NỘI BỘ
// ============================================================================

/**
 * @brief Trạng thái hiệu ứng tức thời của một bóng LED ứng với một phím đàn.
 */
struct KeyLedState {
    bool held;               ///< true nếu phím đang được giữ (Lớp 2 sáng 100%)
    uint32_t fadeColor;      ///< Màu 0xRRGGBB dùng cho cả trạng thái đang giữ và pha mờ dần sau nhả
    uint32_t releaseMs;      ///< Mốc millis() lúc phím vừa được nhả để tính tỷ lệ mờ dần
    uint16_t fadeDurationMs; ///< Thời lượng mờ dần sau khi nhả phím (ms); 0 = tắt ngay

    uint32_t flashColor;     ///< Màu 0xRRGGBB cho lớp cảnh báo nhấp nháy (Lớp 3)
    uint32_t flashStartMs;   ///< Mốc bắt đầu hiệu ứng nhấp nháy (millis())
    uint32_t flashEndMs;     ///< Mốc kết thúc hiệu ứng nhấp nháy (flashStartMs + blinks * period)
    uint16_t flashPeriodMs;  ///< Chu kỳ một lần nháy (ms); sáng trong nửa đầu chu kỳ
};

/**
 * @brief Bản chụp toàn bộ trạng thái cần thiết để kết xuất một khung hình 37 LED.
 */
struct LedRenderSnapshot {
    uint8_t brightnessPct;    ///< Độ sáng người dùng cài đặt (0..100%)
    uint8_t capPct;           ///< Trần độ sáng bảo vệ nguồn / pin yếu (0..100%)
    bool enabled;             ///< Cờ bật/tắt tổng đầu ra LED
    int8_t targetKey;         ///< Chỉ số phím hướng dẫn Lớp 1 (0..36), -1 nếu không có
    uint32_t targetColor;     ///< Mã màu 0xRRGGBB của phím hướng dẫn Lớp 1
    KeyLedState keys[NUM_LEDS]; ///< Trạng thái chi tiết của 37 bóng LED theo thứ tự phím đàn
};

/// Đối tượng quản lý phần cứng dải LED WS2812D-F5 (37 LED, chuẩn màu GRB, 800 kHz).
static Adafruit_NeoPixel s_strip(NUM_LEDS, PIN_LED_DATA, NEO_GRB + NEO_KHZ800);

/// Spinlock đồng bộ truy cập giữa các task ghi trạng thái và LedTask đọc snapshot.
static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;

/// Trạng thái chính dùng chung giữa các task (chỉ đọc/ghi bên trong s_mux).
static LedRenderSnapshot s_state;

/// Bản chụp tĩnh dùng riêng cho LedTask trong update() nhằm tránh cấp phát ~1 KiB trên stack.
static LedRenderSnapshot s_renderSnap;

/// Cờ đánh dấu đã gửi khung hình đen ra dải LED khi tắt, tránh lặp lại s_strip.show() vô ích.
static bool s_clearedOff = false;

// ============================================================================
// HÀM TIỆN ÍCH TÁCH KÊNH MÀU 8-BIT TỪ MÃ RGB 24-BIT (0xRRGGBB)
// ============================================================================

static inline uint8_t chanR(uint32_t c) { return (uint8_t)((c >> 16) & 0xFF); }
static inline uint8_t chanG(uint32_t c) { return (uint8_t)((c >> 8) & 0xFF); }
static inline uint8_t chanB(uint32_t c) { return (uint8_t)(c & 0xFF); }

} // namespace

// ============================================================================
// TRIỂN KHAI CÁC PHƯƠNG THỨC CÔNG KHAI CỦA LedController
// ============================================================================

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
    // Lấy mốc millis() trước khi vào vùng găng để giữ thời gian khóa spinlock ngắn nhất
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
    // 1. Chụp nhanh toàn bộ trạng thái trong vùng găng rồi nhả spinlock ngay lập tức
    LedRenderSnapshot& snap = s_renderSnap;
    portENTER_CRITICAL(&s_mux);
    snap = s_state;
    portEXIT_CRITICAL(&s_mux);

    // 2. Khi LED đang tắt (chế độ ngủ Sleep), chỉ đẩy khung hình tối ra phần cứng đúng 1 lần
    if (!snap.enabled) {
        if (!s_clearedOff) {
            s_strip.clear();
            s_strip.show();
            s_clearedOff = true;
        }
        return;
    }
    s_clearedOff = false;

    // 3. Tính hệ số khuếch đại độ sáng tổng: min(người dùng, trần pin yếu) * giới hạn phần cứng LED_MAX_VALUE
    uint8_t effPct = (snap.brightnessPct < snap.capPct) ? snap.brightnessPct : snap.capPct;
    float scale = ((float)effPct / 100.0f) * ((float)LED_MAX_VALUE / 255.0f);

    // 4. Hiệu ứng "thở" sin mượt dao động trong đoạn [0.70, 1.00] với chu kỳ 1.5 giây cho nốt hướng dẫn
    float phaseRad = (float)(nowMs % 1500UL) * (2.0f * (float)M_PI / 1500.0f);
    float breath = 0.85f + 0.15f * sinf(phaseRad);

    // 5. Hòa trộn 3 lớp ưu tiên cho từng LED trong 37 phím đàn
    for (uint8_t i = 0; i < NUM_LEDS; ++i) {
        const KeyLedState& ks = snap.keys[i];

        float r = 0.0f;
        float g = 0.0f;
        float b = 0.0f;

        // Lớp 1 (Nền): Phím mục tiêu hướng dẫn với hiệu ứng nhịp thở
        if ((int8_t)i == snap.targetKey) {
            r = (float)chanR(snap.targetColor) * breath;
            g = (float)chanG(snap.targetColor) * breath;
            b = (float)chanB(snap.targetColor) * breath;
        }

        // Lớp 2 (Tương tác phím): Sáng tối đa khi đang giữ hoặc giảm tuyến tính theo thời gian sau khi nhả
        float fadeLevel = 0.0f;
        if (ks.held) {
            fadeLevel = 1.0f;
        } else if (ks.fadeDurationMs > 0) {
            int32_t elapsed = (int32_t)(nowMs - ks.releaseMs);
            if (elapsed >= 0 && elapsed < (int32_t)ks.fadeDurationMs) {
                fadeLevel = 1.0f - ((float)elapsed / (float)ks.fadeDurationMs);
            }
        }

        // Hòa trộn Lớp 2 lên Lớp 1 bằng phép cực đại từng kênh (lighten/max blend) để giữ rõ sắc thái màu
        if (fadeLevel > 0.0f) {
            float rf = (float)chanR(ks.fadeColor) * fadeLevel;
            float gf = (float)chanG(ks.fadeColor) * fadeLevel;
            float bf = (float)chanB(ks.fadeColor) * fadeLevel;
            if (rf > r) r = rf;
            if (gf > g) g = gf;
            if (bf > b) b = bf;
        }

        // Lớp 3 (Cảnh báo ưu tiên cao nhất): Ghi đè màu nhấp nháy trong nửa đầu mỗi chu kỳ (duty 50%).
        // Phép trừ có dấu (int32_t) đảm bảo so sánh chính xác khi bộ đếm millis() tràn 32-bit.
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

        // Áp dụng hệ số độ sáng tổng (làm tròn gần nhất +0.5f), kẹp [0..255] và hiệu chỉnh gamma mắt người
        uint8_t outR = clampv<uint8_t>((uint8_t)(r * scale + 0.5f), 0, 255);
        uint8_t outG = clampv<uint8_t>((uint8_t)(g * scale + 0.5f), 0, 255);
        uint8_t outB = clampv<uint8_t>((uint8_t)(b * scale + 0.5f), 0, 255);

        uint32_t packed = ((uint32_t)outR << 16) | ((uint32_t)outG << 8) | (uint32_t)outB;
        uint32_t gammaCorrected = s_strip.gamma32(packed);

        // Hỗ trợ đảo chiều vật lý dải LED (C6 -> C3) thông qua cờ biên dịch LED_REVERSE
        uint8_t hwIdx = LED_REVERSE ? (uint8_t)(NUM_LEDS - 1 - i) : i;
        s_strip.setPixelColor(hwIdx, gammaCorrected);
    }

    // 6. Phát chuỗi xung điều chế độ rộng bit WS2812 ra GPIO16 qua RMT
    s_strip.show();
}
