#include "drivers/power_manager.h"
#include "core/config.h"
#include "drivers/led_controller.h"

#include <atomic>
#include <math.h>
#include <freertos/FreeRTOS.h>
#include <freertos/portmacro.h>

PowerManager Power;

namespace {

struct VoltPctPoint {
    float voltage;
    uint8_t percent;
};

static const VoltPctPoint BAT_CURVE[] = {
    {12.6f, 100},
    {12.3f, 90},
    {12.0f, 78},
    {11.7f, 62},
    {11.4f, 45},
    {11.1f, 30},
    {10.8f, 18},
    {10.5f, 9},
    {10.2f, 4},
    {9.9f,  0}
};

static uint8_t voltageToPercent(float v) {
    if (v >= BAT_CURVE[0].voltage) {
        return 100;
    }
    const size_t n = sizeof(BAT_CURVE) / sizeof(BAT_CURVE[0]);
    if (v <= BAT_CURVE[n - 1].voltage) {
        return 0;
    }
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

static void writeBacklightHardware(uint8_t pct) {
    uint8_t clamped = clampv<uint8_t>(pct, 0, 100);
    uint32_t maxDuty = (1UL << LCD_BL_PWM_RES) - 1UL;
    uint32_t duty = ((uint32_t)clamped * maxDuty + 50UL) / 100UL;
    ledcWrite(LCD_BL_LEDC_CH, duty);
}

static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;

static PowerStatus s_status = {0.0f, 0, false, false, false, false, false};
static uint32_t s_version = 0;

static bool s_ampRequested = false;
static uint8_t s_userBacklightPct = 0;
static std::atomic<uint32_t> s_lastActivityMs(0);

static bool s_adapterLastRaw = false;
static uint8_t s_adapterStableCount = 0;

static bool s_batInitialized = false;
static float s_batEmaV = 0.0f;
static uint32_t s_lastBatSampleMs = 0;
static int8_t s_lastLedCapState = -1; // -1: chưa áp dụng, 0: bình thường, 1: pin yếu

} // namespace

void PowerManager::begin() {
    pinMode(AMP_MUTE_PIN, OUTPUT);
    digitalWrite(AMP_MUTE_PIN, LOW);

    pinMode(ADAPTER_DETECT_PIN, INPUT_PULLDOWN);

    analogReadResolution(12);
    analogSetPinAttenuation(BAT_ADC_PIN, ADC_11db);

    ledcSetup(LCD_BL_LEDC_CH, LCD_BL_PWM_FREQ, LCD_BL_PWM_RES);
    ledcAttachPin(PIN_LCD_BL, LCD_BL_LEDC_CH);
    ledcWrite(LCD_BL_LEDC_CH, 0);

    bool adapterInit = (digitalRead(ADAPTER_DETECT_PIN) == HIGH);

    portENTER_CRITICAL(&s_mux);
    s_status.batteryV = 0.0f;
    s_status.percent = 0;
    s_status.batteryPresent = false;
    s_status.onAdapter = adapterInit;
    s_status.lowBattery = false;
    s_status.idle = false;
    s_status.ampOn = false;
    s_version = 1;
    s_ampRequested = false;
    s_userBacklightPct = 0;
    s_adapterLastRaw = adapterInit;
    s_adapterStableCount = 3;
    s_batInitialized = false;
    s_batEmaV = 0.0f;
    s_lastBatSampleMs = 0;
    s_lastLedCapState = -1;
    portEXIT_CRITICAL(&s_mux);

    s_lastActivityMs.store(millis());
}

void PowerManager::setAmpEnabled(bool on) {
    bool hwOn = false;
    bool changed = false;

    portENTER_CRITICAL(&s_mux);
    s_ampRequested = on;
    hwOn = s_ampRequested && !s_status.idle;
    if (s_status.ampOn != hwOn) {
        s_status.ampOn = hwOn;
        s_version++;
        changed = true;
    }
    portEXIT_CRITICAL(&s_mux);

    if (changed) {
        digitalWrite(AMP_MUTE_PIN, hwOn ? HIGH : LOW);
    }
}

void PowerManager::update(uint32_t nowMs) {
    // 1. Đọc chân phát hiện Adapter (3 lần liên tiếp giống nhau để chống nhiễu)
    bool adapterRaw = (digitalRead(ADAPTER_DETECT_PIN) == HIGH);

    // 2. Đo điện áp pin theo chu kỳ BAT_SAMPLE_PERIOD_MS (hoặc ngay lần đầu)
    bool doBatSample = (!s_batInitialized) ||
                       ((uint32_t)(nowMs - s_lastBatSampleMs) >= BAT_SAMPLE_PERIOD_MS);
    float sampledV = 0.0f;
    if (doBatSample) {
        uint32_t sumMv = 0;
        for (int i = 0; i < 16; ++i) {
            sumMv += analogReadMilliVolts(BAT_ADC_PIN);
        }
        float avgMv = (float)sumMv / 16.0f;
        sampledV = (avgMv / 1000.0f) * BAT_DIVIDER_RATIO * BAT_CAL_FACTOR;
        s_lastBatSampleMs = nowMs;
    }

    uint32_t lastAct = s_lastActivityMs.load();

    // Biến cục bộ để thực thi phần cứng bên ngoài spinlock
    bool writeAmp = false;
    bool targetAmpOn = false;
    bool writeBl = false;
    uint8_t targetBlPct = 0;
    int8_t writeLedEnabled = -1; // -1: giữ nguyên, 0: tắt, 1: bật
    int8_t writeLedCap = -1;     // -1: giữ nguyên, 0: 100%, 1: LED_LOWBAT_CAP_PCT

    portENTER_CRITICAL(&s_mux);
    bool statusChanged = false;

    // Xử lý chống nhiễu Adapter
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

            // Khi rút Adapter chuyển sang chạy Pin, đặt lại mốc hoạt động để đếm lại 60s
            if (prevAdapter && !adapterRaw) {
                lastAct = nowMs;
                s_lastActivityMs.store(nowMs);
            }
        }
    } else {
        s_adapterLastRaw = adapterRaw;
        s_adapterStableCount = 3;
    }

    // Cập nhật lọc EMA và phần trăm pin
    if (doBatSample) {
        if (!s_batInitialized) {
            s_batEmaV = sampledV;
            s_batInitialized = true;
        } else {
            s_batEmaV = 0.25f * sampledV + 0.75f * s_batEmaV;
        }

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

    // Xét cảnh báo pin yếu với hysteresis (chỉ khi chạy Pin và có Pin)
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
    }

    int8_t desiredCapState = newLowBat ? 1 : 0;
    if (s_lastLedCapState != desiredCapState) {
        s_lastLedCapState = desiredCapState;
        writeLedCap = desiredCapState;
    }

    // Xét trạng thái nghỉ tiết kiệm pin (Idle sau 60s không thao tác khi dùng Pin)
    bool shouldIdle = s_status.idle;
    if (s_status.onAdapter) {
        shouldIdle = false;
    } else if (!s_status.idle && (int32_t)(nowMs - lastAct) > (int32_t)IDLE_TIMEOUT_MS) {
        shouldIdle = true;
    }

    if (s_status.idle != shouldIdle) {
        s_status.idle = shouldIdle;
        statusChanged = true;

        bool nextAmp = s_ampRequested && !shouldIdle;
        if (s_status.ampOn != nextAmp) {
            s_status.ampOn = nextAmp;
        }
        writeAmp = true;
        targetAmpOn = nextAmp;

        writeBl = true;
        targetBlPct = shouldIdle ? LCD_IDLE_DIM_PCT : s_userBacklightPct;
        writeLedEnabled = shouldIdle ? 0 : 1;
    }

    if (statusChanged) {
        s_version++;
    }
    portEXIT_CRITICAL(&s_mux);

    // Thực thi thay đổi phần cứng ngoài vùng spinlock
    if (writeAmp) {
        digitalWrite(AMP_MUTE_PIN, targetAmpOn ? HIGH : LOW);
    }
    if (writeBl) {
        writeBacklightHardware(targetBlPct);
    }
    if (writeLedEnabled >= 0) {
        Leds.setEnabled(writeLedEnabled == 1);
    }
    if (writeLedCap >= 0) {
        Leds.setBrightnessCap((writeLedCap == 1) ? LED_LOWBAT_CAP_PCT : 100);
    }
}

bool PowerManager::notifyActivity() {
    s_lastActivityMs.store(millis());

    bool woke = false;
    bool targetAmpOn = false;
    uint8_t userBl = 0;

    portENTER_CRITICAL(&s_mux);
    if (s_status.idle) {
        s_status.idle = false;
        targetAmpOn = s_ampRequested;
        s_status.ampOn = targetAmpOn;
        userBl = s_userBacklightPct;
        s_version++;
        woke = true;
    }
    portEXIT_CRITICAL(&s_mux);

    if (woke) {
        digitalWrite(AMP_MUTE_PIN, targetAmpOn ? HIGH : LOW);
        writeBacklightHardware(userBl);
        Leds.setEnabled(true);
    }

    return woke;
}

void PowerManager::setBacklight(uint8_t pct) {
    uint8_t clamped = clampv<uint8_t>(pct, 0, 100);
    bool isIdle = false;

    portENTER_CRITICAL(&s_mux);
    s_userBacklightPct = clamped;
    isIdle = s_status.idle;
    portEXIT_CRITICAL(&s_mux);

    if (!isIdle) {
        writeBacklightHardware(clamped);
    }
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
