/**
 * @file power_manager.cpp
 * @brief Triển khai quản lý nguồn, lọc điện áp pin EMA, điều khiển đèn nền PWM và máy trạng thái ngủ.
 *
 * Phần cứng & Ngoại vi sử dụng:
 * - Soft-power latch trên PWR_HOLD_PIN (GPIO42), tắt tiếng khuếch đại PAM8406DR trên AMP_MUTE_PIN (GPIO41).
 * - Cảm biến cắm nguồn USB 5V trên USB_5V_DET_PIN (GPIO15) qua cầu phân áp 100k/100k (chống nhiễu 3 mẫu).
 * - ADC1 trên BAT_ADC_PIN (GPIO1), độ phân giải 12-bit, suy hao 11 dB, lấy trung bình 16 mẫu
 *   analogReadMilliVolts() mỗi 500 ms rồi lọc EMA (alpha = 0.25) và nội suy theo đường cong xả Li-Ion 1S.
 * - LEDC PWM kênh 0 tần số 5 kHz, 8-bit điều khiển độ sáng đèn nền LCD (PIN_LCD_BL = GPIO14).
 * - CPU DFS chuyển giữa 240 MHz (hoạt động) và 80 MHz (ngủ Sleep, giữ nguyên xung APB 80 MHz để mọi
 *   ngoại vi SPI/I2C/UART/LEDC/USB tiếp tục chạy ổn định không bị sai tốc độ baud/clock).
 *
 * Mô hình khóa & Ngữ cảnh FreeRTOS:
 * - s_mux (portMUX_TYPE): spinlock rất ngắn bảo vệ cấu trúc s_status và các biến trạng thái nội bộ.
 * - s_hwMutex (SemaphoreHandle_t): mutex tuần tự hóa mọi thao tác phần cứng có độ trễ lớn hơn
 *   (tạm dừng I2S, thay đổi xung CPU, ghi LEDC/GPIO) bên ngoài spinlock.
 * - s_idleAtomic & s_lastActivityMs (std::atomic): cho phép InputTask / LedTask kiểm tra không khóa.
 */
#include "drivers/power_manager.h"
#include "audio/audio_engine.h"
#include "core/app_log.h"
#include "core/config.h"
#include "core/settings.h"
#include "drivers/led_controller.h"
#include "network/ble_provisioning.h"
#include "network/net_ota_manager.h"
#include "storage/midi_recorder.h"

#include <atomic>
#include <math.h>
#include <freertos/FreeRTOS.h>
#include <freertos/portmacro.h>
#include <freertos/semphr.h>

PowerManager Power;

namespace {

// ============================================================================
// BẢNG ĐƯỜNG CONG XẢ PIN LI-ION 1S & HÀM TIỆN ÍCH PHẦN CỨNG
// ============================================================================

/// Nhãn log cho module quản lý nguồn.
static const char* const TAG = "Power";

/**
 * @brief Một điểm mốc (điện áp -> phần trăm dung lượng) trên đường cong xả pin Li-Ion 1S.
 */
struct VoltPctPoint {
    float voltage;   ///< Điện áp cực pin (V)
    uint8_t percent; ///< Phần trăm dung lượng còn lại tương ứng (0..100%)
};

/// Bảng tra 10 điểm đặc trưng đường cong xả phi tuyến của cell Li-Ion 1S (sắp xếp giảm dần theo điện áp).
static const VoltPctPoint BAT_CURVE[] = {
    {4.20f, 100},
    {4.10f, 90},
    {4.00f, 78},
    {3.90f, 62},
    {3.80f, 45},
    {3.70f, 30},
    {3.60f, 18},
    {3.50f, 9},
    {3.40f, 4},
    {3.20f, 0}
};

/**
 * @brief Quy đổi điện áp pin Li-Ion 1S sang phần trăm dung lượng bằng nội suy tuyến tính từng đoạn.
 * @param v Điện áp pin đã lọc EMA (Volt).
 * @return Phần trăm dung lượng pin trong đoạn [0, 100].
 */
static uint8_t voltageToPercent(float v) {
    if (v >= BAT_CURVE[0].voltage) {
        return 100;
    }
    const size_t n = sizeof(BAT_CURVE) / sizeof(BAT_CURVE[0]);
    if (v <= BAT_CURVE[n - 1].voltage) {
        return 0;
    }
    // Tìm đoạn [vLo, vHi] chứa điện áp v rồi nội suy tuyến tính giữa hai điểm mốc kề nhau
    for (size_t i = 0; i < n - 1; ++i) {
        float vHi = BAT_CURVE[i].voltage;
        float vLo = BAT_CURVE[i + 1].voltage;
        if (v >= vLo && v <= vHi) {
            float ratio = (v - vLo) / (vHi - vLo);
            float p = (float)BAT_CURVE[i + 1].percent +
                      ratio * (float)(BAT_CURVE[i].percent - BAT_CURVE[i + 1].percent);
            return clampv<uint8_t>((uint8_t)(p + 0.5f), 0, 100);
        }
    }
    return 0;
}

/**
 * @brief Quy đổi phần trăm độ sáng (0..100%) sang chu kỳ nhiệm vụ PWM và ghi trực tiếp ra kênh LEDC.
 * @param pct Phần trăm độ sáng đèn nền LCD (0..100).
 */
static void writeBacklightHardware(uint8_t pct) {
    uint8_t clamped = clampv<uint8_t>(pct, 0, 100);
    // Giá trị duty tối đa theo độ phân giải PWM (8-bit -> 255); cộng 50 trước khi chia 100 để làm tròn gần nhất
    uint32_t maxDuty = (1UL << LCD_BL_PWM_RES) - 1UL;
    uint32_t duty = ((uint32_t)clamped * maxDuty + 50UL) / 100UL;
    ledcWrite(LCD_BL_LEDC_CH, duty);
}

// ============================================================================
// CƠ CHẾ ĐỒNG BỘ & BIẾN TRẠNG THÁI TĨNH NỘI BỘ
// ============================================================================

/// Spinlock bảo vệ truy cập nhanh tới s_status, s_version và các biến trạng thái bên trong module.
static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;

/// Mutex tuần tự hóa các thao tác đồng bộ phần cứng (CPU DFS, I2S suspend, AMP mute, LEDC, LED cap).
static SemaphoreHandle_t s_hwMutex = NULL;

/// Trạng thái nguồn tổng hợp hiện hành.
static PowerStatus s_status = {0.0f, 0, false, false, false, false, false, false};

/// Bộ đếm phiên bản trạng thái (tăng mỗi khi một trường hiển thị của s_status thay đổi).
static uint32_t s_version = 0;

/// Yêu cầu bật loa từ hệ thống (chưa xét trạng thái ngủ idle và cờ userMuted).
static bool s_ampRequested = false;

/// Độ sáng đèn nền LCD do người dùng chọn (0..100%), lưu lại để khôi phục khi thoát Sleep.
static uint8_t s_userBacklightPct = 0;

/// Mốc millis() của thao tác người dùng / sự kiện MIDI gần nhất (đọc/ghi nguyên tử từ nhiều task).
static std::atomic<uint32_t> s_lastActivityMs(0);

/// Bản sao nguyên tử của s_status.idle phục vụ isIdle() đọc nhanh lock-free trên InputTask / LedTask.
static std::atomic<bool> s_idleAtomic(false);

/// Mốc millis() khi bắt đầu vào chế độ ngủ Sleep (dùng đếm hạn Auto Power-Off 15 phút khi chạy pin).
static uint32_t s_idleStartMs = 0;

/// Tần số CPU hiện tại (MHz) được theo dõi để tránh gọi setCpuFrequencyMhz() lặp lại không cần thiết.
static uint32_t s_curCpuMhz = CPU_FREQ_ACTIVE_MHZ;

/// Trạng thái thô lần đọc gần nhất của chân phát hiện nguồn USB 5V (phục vụ lọc chống nhiễu 3 mẫu).
static bool s_adapterLastRaw = false;

/// Số chu kỳ đọc liên tiếp giống nhau của USB_5V_DET_PIN (đạt 3 mẫu = 300 ms mới chốt đổi trạng thái).
static uint8_t s_adapterStableCount = 0;

/// Cờ đánh dấu bộ lọc EMA điện áp pin đã được nạp giá trị khởi tạo đầu tiên hay chưa.
static bool s_batInitialized = false;

/// Giá trị điện áp pin sau lọc trung bình trượt hàm mũ EMA (Volt).
static float s_batEmaV = 0.0f;

/// Mốc millis() của lần lấy mẫu ADC điện áp pin gần nhất.
static uint32_t s_lastBatSampleMs = 0;

/**
 * @brief Đồng bộ toàn bộ đầu ra phần cứng (AMP, I2S, LED, đèn nền LCD, xung CPU) theo s_status hiện tại.
 *
 * Bảo đảm thứ tự chống tiếng nổ (anti-pop):
 * - Khi vào Sleep: tắt loa trước -> tạm dừng I2S/DSP -> tắt LED -> giảm sáng LCD -> hạ CPU 80 MHz.
 * - Khi thức dậy: nâng CPU 240 MHz trước -> chạy lại I2S -> bật loa -> khôi phục LCD & LED.
 *
 * @note Luôn chạy ngoài spinlock s_mux và được bảo vệ bằng s_hwMutex (timeout 50 ms).
 */
static void syncHardwareOutputs() {
    if (s_hwMutex == NULL || xSemaphoreTake(s_hwMutex, pdMS_TO_TICKS(50)) != pdTRUE) {
        ESP_LOGW(TAG, "Hardware output mutex unavailable");
        return;
    }
    // Chụp nhanh các cờ điều khiển từ spinlock rồi nhả ngay trước khi tương tác ngoại vi
    bool ampOn, idle, lowBattery, onAdapter;
    uint8_t backlight;
    portENTER_CRITICAL(&s_mux);
    ampOn = s_status.ampOn;
    idle = s_status.idle;
    lowBattery = s_status.lowBattery;
    onAdapter = s_status.onAdapter;
    backlight = s_userBacklightPct;
    portEXIT_CRITICAL(&s_mux);

    if (idle) {
        // Ngắt loa trước -> dừng I2S/DSP -> tắt LED -> giảm đèn nền -> hạ xung CPU 80 MHz (không pop loa)
        digitalWrite(AMP_MUTE_PIN, LOW);
        Audio.setSuspended(true);
        Leds.setEnabled(false);
        // Độ sáng ở chế độ đồng hồ chờ khi ngủ phân biệt cắm USB hay chạy pin, nhưng không vượt mức người dùng đặt
        uint8_t idleDim = onAdapter ? LCD_IDLE_USB_DIM_PCT : LCD_IDLE_DIM_PCT;
        if (idleDim > backlight) idleDim = backlight;
        writeBacklightHardware(idleDim);
        if (s_curCpuMhz != CPU_FREQ_SLEEP_MHZ) {
            setCpuFrequencyMhz(CPU_FREQ_SLEEP_MHZ);
            s_curCpuMhz = getCpuFrequencyMhz();
            ESP_LOGI(TAG, "Sleep active: CPU=%lu MHz | I2S=PAUSED | BL=%u%% | AutoOff=%s",
                     (unsigned long)s_curCpuMhz, (unsigned)idleDim,
                     onAdapter ? "OFF (USB)" : "15m (BAT)");
        }
    } else {
        // Phục hồi CPU 240 MHz trước -> đánh thức I2S -> bật loa & LED & đèn nền
        if (s_curCpuMhz != CPU_FREQ_ACTIVE_MHZ) {
            setCpuFrequencyMhz(CPU_FREQ_ACTIVE_MHZ);
            s_curCpuMhz = getCpuFrequencyMhz();
            ESP_LOGI(TAG, "Woke from sleep: CPU=%lu MHz | I2S=ACTIVE", (unsigned long)s_curCpuMhz);
        }
        Audio.setSuspended(false);
        digitalWrite(AMP_MUTE_PIN, ampOn ? HIGH : LOW);
        writeBacklightHardware(backlight);
        Leds.setEnabled(true);
        // Tự hạ trần sáng dải LED khi pin yếu để hạn chế sụt áp nguồn 5V
        Leds.setBrightnessCap(lowBattery ? LED_LOWBAT_CAP_PCT : 100);
    }
    xSemaphoreGive(s_hwMutex);
}

} // namespace

// ============================================================================
// TRIỂN KHAI CÁC PHƯƠNG THỨC CÔNG KHAI CỦA PowerManager
// ============================================================================

void PowerManager::begin() {
    if (s_hwMutex == NULL) {
        s_hwMutex = xSemaphoreCreateMutex();
        if (s_hwMutex == NULL) {
            ESP_LOGE(TAG, "Failed to create hardware output mutex");
        }
    }
    // Khóa chốt nguồn mềm ở mức HIGH và giữ khuếch đại Class-D tắt tiếng (LOW) trong suốt quá trình boot
    pinMode(PWR_HOLD_PIN, OUTPUT);
    digitalWrite(PWR_HOLD_PIN, HIGH);

    pinMode(AMP_MUTE_PIN, OUTPUT);
    digitalWrite(AMP_MUTE_PIN, LOW);

    // Cầu phân áp ngoài 100k/100k (R_UDET1/R_UDET2) tạo ~2.5V từ USB 5V và tự kéo xuống GND khi rút cáp.
    // Không dùng INPUT_PULLDOWN vì điện trở kéo xuống nội (~45k) sẽ kéo áp xuống ~1.18V (đọc sai thành LOW).
    pinMode(USB_5V_DET_PIN, INPUT);

    // Cấu hình ADC 12-bit, suy hao 11 dB (dải đo tối ưu tới ~3.1V cho đầu ra cầu phân áp pin 4.2V/2 = 2.1V)
    analogReadResolution(12);
    analogSetPinAttenuation(BAT_ADC_PIN, ADC_11db);

    // Khởi tạo kênh PWM LEDC điều khiển đèn nền LCD ở mức tắt (duty = 0) trước khi UI sẵn sàng
    ledcSetup(LCD_BL_LEDC_CH, LCD_BL_PWM_FREQ, LCD_BL_PWM_RES);
    ledcAttachPin(PIN_LCD_BL, LCD_BL_LEDC_CH);
    ledcWrite(LCD_BL_LEDC_CH, 0);

    bool adapterInit = (digitalRead(USB_5V_DET_PIN) == HIGH);

    portENTER_CRITICAL(&s_mux);
    s_status.batteryV = 0.0f;
    s_status.percent = 0;
    s_status.batteryPresent = false;
    s_status.onAdapter = adapterInit;
    s_status.lowBattery = false;
    s_status.idle = false;
    s_status.ampOn = false;
    s_status.userMuted = false;
    s_version = 1;
    s_ampRequested = false;
    s_userBacklightPct = 0;
    s_adapterLastRaw = adapterInit;
    s_adapterStableCount = 3;
    s_batInitialized = false;
    s_batEmaV = 0.0f;
    s_lastBatSampleMs = 0;
    s_idleStartMs = 0;
    portEXIT_CRITICAL(&s_mux);

    s_curCpuMhz = getCpuFrequencyMhz();
    s_idleAtomic.store(false, std::memory_order_release);
    s_lastActivityMs.store(millis());
}

void PowerManager::setAmpEnabled(bool on) {
    bool hwOn = false;
    bool changed = false;

    portENTER_CRITICAL(&s_mux);
    s_ampRequested = on;
    // Loa chỉ được phép bật khi đồng thời: hệ thống yêu cầu, không ngủ Sleep và người dùng không tắt tiếng
    hwOn = s_ampRequested && !s_status.idle && !s_status.userMuted;
    if (s_status.ampOn != hwOn) {
        s_status.ampOn = hwOn;
        s_version++;
        changed = true;
    }
    portEXIT_CRITICAL(&s_mux);

    if (changed) syncHardwareOutputs();
}

void PowerManager::setUserMuted(bool muted) {
    bool changed = false;

    portENTER_CRITICAL(&s_mux);
    if (s_status.userMuted != muted) {
        s_status.userMuted = muted;
        s_status.ampOn = s_ampRequested && !s_status.idle && !s_status.userMuted;
        s_version++;
        changed = true;
    }
    portEXIT_CRITICAL(&s_mux);

    if (changed) syncHardwareOutputs();
}

bool PowerManager::isUserMuted() const {
    bool m;
    portENTER_CRITICAL(&s_mux);
    m = s_status.userMuted;
    portEXIT_CRITICAL(&s_mux);
    return m;
}

void PowerManager::powerOff() {
    ESP_LOGI(TAG, "Soft-power off requested");
    // 1. Đóng an toàn tệp thu/phát MIDI trên microSD để tránh lỗi hệ thống tệp FAT
    if (MidiRec.isRecording()) {
        MidiRec.stopRecording();
    }
    if (MidiRec.isPlaying()) {
        MidiRec.stopPlayback();
    }
    // 2. Ngắt loa chống tiếng nổ, tạm dừng âm thanh và ép lưu ngay cấu hình xuống NVS
    digitalWrite(AMP_MUTE_PIN, LOW);
    Audio.setSuspended(true);
    Settings::saveNow();
    // 3. Tắt toàn bộ LED và đèn nền LCD, chờ 150 ms ổn định trước khi thả chốt giữ nguồn
    Leds.setEnabled(false);
    writeBacklightHardware(0);
    vTaskDelay(pdMS_TO_TICKS(150));
    digitalWrite(PWR_HOLD_PIN, LOW);
    // 4. Giữ CPU trong vòng lặp chờ mạch nguồn ngoài cắt điện hoàn toàn (hoặc giữ an toàn khi đang cắm USB)
    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(100));
    }
}

void PowerManager::update(uint32_t nowMs) {
    // ------------------------------------------------------------------------
    // 1. Đọc chân phát hiện nguồn USB 5V (yêu cầu 3 mẫu liên tiếp giống nhau để chống nhiễu)
    // ------------------------------------------------------------------------
    bool adapterRaw = (digitalRead(USB_5V_DET_PIN) == HIGH);

    // ------------------------------------------------------------------------
    // 2. Đo điện áp pin theo chu kỳ BAT_SAMPLE_PERIOD_MS (500 ms) hoặc ngay lần đầu tiên
    // ------------------------------------------------------------------------
    bool doBatSample = (!s_batInitialized) ||
                       ((uint32_t)(nowMs - s_lastBatSampleMs) >= BAT_SAMPLE_PERIOD_MS);
    float sampledV = 0.0f;
    if (doBatSample) {
        // Lấy trung bình 16 lần đọc mV đã hiệu chuẩn bằng eFuse của ESP32-S3 để giảm nhiễu ADC
        uint32_t sumMv = 0;
        for (int i = 0; i < 16; ++i) {
            sumMv += analogReadMilliVolts(BAT_ADC_PIN);
        }
        float avgMv = (float)sumMv / 16.0f;
        // Nhân ngược tỷ lệ cầu phân áp 100k/100k (2.0) và hệ số hiệu chuẩn thực tế
        sampledV = (avgMv / 1000.0f) * BAT_DIVIDER_RATIO * BAT_CAL_FACTOR;
        s_lastBatSampleMs = nowMs;
    }

    uint32_t lastAct = s_lastActivityMs.load();

    // Cờ quyết định hành động phần cứng sẽ thực thi sau khi thoát spinlock s_mux
    bool syncOutputs = false;
    bool doAutoPowerOff = false;

    portENTER_CRITICAL(&s_mux);
    bool statusChanged = false;

    // ------------------------------------------------------------------------
    // 3. Máy trạng thái lọc chống nhiễu phát hiện nguồn USB-C 5V
    // ------------------------------------------------------------------------
    if (adapterRaw != s_status.onAdapter) {
        if (adapterRaw == s_adapterLastRaw) {
            if (s_adapterStableCount < 3) {
                s_adapterStableCount++;
            }
        } else {
            s_adapterLastRaw = adapterRaw;
            s_adapterStableCount = 1;
        }

        if (s_adapterStableCount >= 3) {
            bool prevAdapter = s_status.onAdapter;
            s_status.onAdapter = adapterRaw;
            statusChanged = true;
            if (s_status.idle) {
                s_idleStartMs = nowMs; // Đặt lại mốc đếm Auto Power-Off khi cắm/rút USB-C
                syncOutputs = true;    // Cập nhật độ sáng Sleep khi cắm/rút USB-C
            }

            // Khi rút cáp USB 5V chuyển sang chạy Pin, đặt lại mốc hoạt động để đếm lại đủ IDLE_TIMEOUT_MS
            if (prevAdapter && !adapterRaw) {
                lastAct = nowMs;
                s_lastActivityMs.store(nowMs);
            }
        }
    } else {
        s_adapterLastRaw = adapterRaw;
        s_adapterStableCount = 3;
    }

    // ------------------------------------------------------------------------
    // 4. Lọc trung bình trượt hàm mũ (EMA, alpha = 0.25) và tính phần trăm pin
    // ------------------------------------------------------------------------
    if (doBatSample) {
        if (!s_batInitialized) {
            // Lần đo đầu tiên nạp trực tiếp để điện áp hội tụ ngay thay vì tăng dần từ 0V
            s_batEmaV = sampledV;
            s_batInitialized = true;
        } else {
            s_batEmaV = 0.25f * sampledV + 0.75f * s_batEmaV;
        }

        // Chỉ báo statusChanged khi điện áp thay đổi ít nhất 0.1V, hoặc đổi trạng thái có pin / phần trăm
        int prevTenths = (int)lroundf(s_status.batteryV * 10.0f);
        int newTenths = (int)lroundf(s_batEmaV * 10.0f);
        bool newPresent = (s_batEmaV >= BAT_PRESENT_MIN_V);
        uint8_t newPct = newPresent ? voltageToPercent(s_batEmaV) : 0;

        if (prevTenths != newTenths ||
            s_status.batteryPresent != newPresent ||
            s_status.percent != newPct) {
            statusChanged = true;
        }

        s_status.batteryV = s_batEmaV;
        s_status.batteryPresent = newPresent;
        s_status.percent = newPct;
    }

    // ------------------------------------------------------------------------
    // 5. Cảnh báo pin yếu có độ trễ (hysteresis: bật < 3.40V, tắt > 3.55V)
    // ------------------------------------------------------------------------
    bool newLowBat = s_status.lowBattery;
    if (s_status.onAdapter || !s_status.batteryPresent) {
        newLowBat = false;
    } else {
        if (!s_status.lowBattery && s_status.batteryV < BAT_LOW_V) {
            newLowBat = true;
        } else if (s_status.lowBattery && s_status.batteryV > BAT_LOW_RECOVER_V) {
            newLowBat = false;
        }
    }

    if (s_status.lowBattery != newLowBat) {
        s_status.lowBattery = newLowBat;
        statusChanged = true;
        syncOutputs = true;
    }

    // ------------------------------------------------------------------------
    // 6. Máy trạng thái chuyển sang ngủ Sleep sau IDLE_TIMEOUT_MS (60s) không thao tác
    //    Chặn tự ngủ khi đang thu/phát MIDI, đang cập nhật OTA hoặc đang cấp phát Wi-Fi BLE
    // ------------------------------------------------------------------------
    bool busyNoSleep = MidiRec.isRecording() || MidiRec.isPlaying() ||
                       NetOta.isUpdating() || BleProvision.isActive();
    bool shouldIdle = s_status.idle;
    if (busyNoSleep) {
        shouldIdle = false;
        s_lastActivityMs.store(nowMs);
    } else if (!s_status.idle && (int32_t)(nowMs - lastAct) > (int32_t)IDLE_TIMEOUT_MS) {
        shouldIdle = true;
    }

    if (s_status.idle != shouldIdle) {
        s_status.idle = shouldIdle;
        s_idleAtomic.store(shouldIdle, std::memory_order_release);
        if (shouldIdle) {
            s_idleStartMs = nowMs;
        }
        statusChanged = true;

        bool nextAmp = s_ampRequested && !shouldIdle && !s_status.userMuted;
        if (s_status.ampOn != nextAmp) {
            s_status.ampOn = nextAmp;
        }
        syncOutputs = true;
    }

    // ------------------------------------------------------------------------
    // 7. Tự tắt nguồn hoàn toàn (PWR_HOLD = LOW -> ~0 uA) sau 15 phút Sleep khi chạy Pin
    //    (tránh dòng tĩnh của dải 37 LED WS2812 và mạch nguồn làm xả kiệt pin)
    // ------------------------------------------------------------------------
    if (s_status.idle && !s_status.onAdapter &&
        (uint32_t)(nowMs - s_idleStartMs) >= AUTO_POWEROFF_SLEEP_MS) {
        doAutoPowerOff = true;
    }

    if (statusChanged) {
        s_version++;
    }
    portEXIT_CRITICAL(&s_mux);

    // Thực thi hành động có độ trễ lớn hoặc không quay lại hoàn toàn bên ngoài spinlock
    if (doAutoPowerOff) {
        ESP_LOGI(TAG, "Auto power-off after %lu min sleep on battery",
                 (unsigned long)(AUTO_POWEROFF_SLEEP_MS / 60000UL));
        powerOff();
        return;
    }

    if (syncOutputs) syncHardwareOutputs();
}

bool PowerManager::notifyActivity() {
    s_lastActivityMs.store(millis());

    bool woke = false;

    portENTER_CRITICAL(&s_mux);
    if (s_status.idle) {
        s_status.idle = false;
        s_idleAtomic.store(false, std::memory_order_release);
        s_status.ampOn = s_ampRequested && !s_status.userMuted;
        s_version++;
        woke = true;
    }
    portEXIT_CRITICAL(&s_mux);

    if (woke) {
        Audio.setSuspended(false); // Đánh thức AudioTask trên Core 0 ngay lập tức (< 50 us) để phím đàn đầu tiên không bị mất âm
        syncHardwareOutputs();
    }

    return woke;
}

void PowerManager::enterSleep() {
    // Không cho phép ép vào Sleep nếu tác vụ thu/phát microSD, OTA hoặc BLE Wi-Fi Provisioning đang chạy
    if (MidiRec.isRecording() || MidiRec.isPlaying() ||
        NetOta.isUpdating() || BleProvision.isActive()) {
        ESP_LOGW(TAG, "Cannot enter sleep while recording/playing/OTA/WiFiProv is active");
        return;
    }
    bool changed = false;
    uint32_t nowMs = millis();
    portENTER_CRITICAL(&s_mux);
    if (!s_status.idle) {
        s_status.idle = true;
        s_idleAtomic.store(true, std::memory_order_release);
        s_idleStartMs = nowMs;
        s_status.ampOn = false;
        s_version++;
        changed = true;
    }
    portEXIT_CRITICAL(&s_mux);
    if (changed) {
        syncHardwareOutputs();
    }
}

bool PowerManager::isIdle() const {
    return s_idleAtomic.load(std::memory_order_acquire);
}

void PowerManager::setBacklight(uint8_t pct) {
    uint8_t clamped = clampv<uint8_t>(pct, 0, 100);
    portENTER_CRITICAL(&s_mux);
    s_userBacklightPct = clamped;
    portEXIT_CRITICAL(&s_mux);
    syncHardwareOutputs();
}

PowerStatus PowerManager::status() const {
    PowerStatus copy;
    portENTER_CRITICAL(&s_mux);
    copy = s_status;
    portEXIT_CRITICAL(&s_mux);
    return copy;
}

uint32_t PowerManager::version() const {
    uint32_t v;
    portENTER_CRITICAL(&s_mux);
    v = s_version;
    portEXIT_CRITICAL(&s_mux);
    return v;
}
