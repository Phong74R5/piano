/**
 * @file rtc_manager.cpp
 * @brief Triển khai driver RTC DS1307Z+ / DS3231MZ qua bus I2C0 và bộ trọng tài khóa bus dùng chung.
 *
 * Phần cứng & Thanh ghi I2C (địa chỉ 0x68 trên bus I2C0 - GPIO21 SDA / GPIO47 SCL):
 * - Cả DS1307 và DS3231 dùng chung bản đồ 7 thanh ghi BCD 0x00..0x06 (Giây, Phút, Giờ, Thứ, Ngày, Tháng, Năm).
 * - Khác biệt được tách bằng cờ biên dịch RTC_USE_DS1307:
 *   + DS1307Z+: bit 7 thanh ghi 0x00 là cờ dừng dao động CH (Clock Halt); không có cảm biến nhiệt
 *     và địa chỉ 0x0E/0x0F là RAM người dùng (tuyệt đối không ghi đè như DS3231).
 *   + DS3231MZ: bit 7 thanh ghi 0x0E là EOSC (xóa về 0 để chạy dao động khi dùng pin VBAT),
 *     bit 7 thanh ghi 0x0F là cờ OSF (Oscillator Stop Flag), thanh ghi 0x11..0x12 chứa nhiệt độ 10-bit.
 *
 * Ngữ cảnh FreeRTOS & Đồng bộ:
 * - s_i2cMutex điều phối quyền truy cập I2C0 giữa PowerTask (Rtc.update), InputTask (KeyMatrix.scan)
 *   và UsbTask/UiTask (Rtc.setDateTime).
 * - s_stateMux (spinlock) bảo vệ bộ đệm trạng thái s_hwPresent, nhiệt độ và các mốc chu kỳ.
 * - getNow() đọc đồng hồ nội POSIX nên không chạm bus I2C, đồng bộ chống trôi mỗi 10 phút từ PowerTask.
 */
#include "drivers/rtc_manager.h"
#include "core/app_log.h"
#include "core/config.h"

#include <Wire.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/time.h>
#include <time.h>
#include <freertos/FreeRTOS.h>
#include <freertos/portmacro.h>
#include <freertos/semphr.h>

RtcManager Rtc;

namespace {

// ============================================================================
// BIẾN ĐỒNG BỘ & TRẠNG THÁI NỘI BỘ
// ============================================================================

/// Nhãn log cho module RTC.
static const char* const TAG = "RTC";

/// Mutex dùng chung cho toàn bộ bus I2C0 (chia sẻ giữa RTC 0x68 và PCF8575 0x20).
static SemaphoreHandle_t s_i2cMutex = NULL;

/// Spinlock bảo vệ các biến trạng thái nhiệt độ, cờ có phần cứng và mốc thời gian cập nhật.
static portMUX_TYPE s_stateMux = portMUX_INITIALIZER_UNLOCKED;

/// true nếu IC RTC phản hồi ACK khi thăm dò lúc begin().
static bool s_hwPresent = false;

/// Nhiệt độ gần nhất đọc từ cảm biến DS3231 (đơn vị: °C).
static float s_tempC = 0.0f;

/// Byte phần nguyên nhiệt độ thô (thanh ghi 0x11 của DS3231).
static uint8_t s_tempMsb = 0;

/// Byte phần lẻ nhiệt độ thô (thanh ghi 0x12 của DS3231; 6 bit thấp phải bằng 0).
static uint8_t s_tempLsb = 0;

/// true nếu đã đọc thành công thanh ghi nhiệt độ DS3231 ít nhất một lần.
static bool s_tempValid = false;

/// Mốc millis() lần đồng bộ RTC -> đồng hồ hệ thống gần nhất (chu kỳ RTC_SYNC_PERIOD_MS = 10 phút).
static uint32_t s_lastSyncMs = 0;

/// Mốc millis() lần đọc cảm biến nhiệt độ DS3231 gần nhất (chu kỳ RTC_TEMP_PERIOD_MS = 30 giây).
static uint32_t s_lastTempMs = 0;

// ============================================================================
// HÀM TIỆN ÍCH CHUYỂN ĐỔI BCD, TÍNH THỨ TRONG TUẦN & KHÓA BUS I2C
// ============================================================================

/**
 * @brief Chuyển đổi 1 byte mã BCD nén (0x00..0x99) sang số nhị phân (0..99).
 * @note Nibble cao biểu diễn chữ số hàng chục (trọng số 16 trong nhị phân thay vì 10),
 *       nên trừ đi 6 * (val >> 4) cho ra giá trị thập phân chính xác.
 */
static inline uint8_t bcd2bin(uint8_t val) {
    return (uint8_t)(val - 6U * (val >> 4));
}

/**
 * @brief Chuyển đổi số nhị phân (0..99) sang mã BCD nén (0x00..0x99) để ghi vào thanh ghi RTC.
 * @note Mỗi đơn vị hàng chục cần bù thêm 6 để đẩy sang nibble cao.
 */
static inline uint8_t bin2bcd(uint8_t val) {
    return (uint8_t)(val + 6U * (val / 10U));
}

/**
 * @brief Tính thứ trong tuần theo thuật toán Sakamoto (chuẩn lịch Gregory).
 * @param y Năm dương lịch đầy đủ (VD: 2026).
 * @param m Tháng (1..12).
 * @param d Ngày (1..31).
 * @return Giá trị thứ theo quy ước thanh ghi DS1307/DS3231: 1 = Chủ Nhật .. 7 = Thứ Bảy.
 */
static uint8_t calcDayOfWeek(uint16_t y, uint8_t m, uint8_t d) {
    // Bảng bù tháng của thuật toán Sakamoto -> kết quả 0=Chủ Nhật..6=Thứ Bảy -> cộng 1 thành 1..7
    static const uint8_t T[] = {0, 3, 2, 5, 0, 3, 5, 1, 4, 6, 2, 4};
    if (m < 3) {
        y--;
    }
    uint8_t dow0 = (uint8_t)((y + y / 4 - y / 100 + y / 400 + T[m - 1] + d) % 7U);
    return (uint8_t)(dow0 + 1U);
}

/**
 * @brief Phân tích ngày giờ biên dịch firmware (__DATE__, __TIME__) làm mốc khởi tạo dự phòng.
 * @return Cấu trúc RtcDateTime hợp lệ khi không có RTC hoặc RTC mới thay pin dự phòng.
 */
static RtcDateTime parseCompileDateTime() {
    RtcDateTime dt;
    dt.year = 2026;
    dt.month = 1;
    dt.day = 1;
    dt.hour = 12;
    dt.minute = 0;
    dt.second = 0;

    // Định dạng chuẩn macro __DATE__: "Mmm dd yyyy" (VD: "Dec  3 2026")
    static const char* const MONTHS[12] = {
        "Jan", "Feb", "Mar", "Apr", "May", "Jun",
        "Jul", "Aug", "Sep", "Oct", "Nov", "Dec"
    };
    const char* dStr = __DATE__;
    for (uint8_t i = 0; i < 12; ++i) {
        if (strncmp(dStr, MONTHS[i], 3) == 0) {
            dt.month = (uint8_t)(i + 1U);
            break;
        }
    }
    int dayVal = atoi(dStr + 4);
    int yearVal = atoi(dStr + 7);
    if (dayVal >= 1 && dayVal <= 31) {
        dt.day = (uint8_t)dayVal;
    }
    if (yearVal >= 2024 && yearVal <= 2099) {
        dt.year = (uint16_t)yearVal;
    }

    // Định dạng chuẩn macro __TIME__: "hh:mm:ss" (VD: "19:55:30")
    int hh = 12, mm = 0, ss = 0;
    if (sscanf(__TIME__, "%d:%d:%d", &hh, &mm, &ss) == 3) {
        dt.hour = (uint8_t)clampv<int>(hh, 0, 23);
        dt.minute = (uint8_t)clampv<int>(mm, 0, 59);
        dt.second = (uint8_t)clampv<int>(ss, 0, 59);
    }

    dt.dayOfWeek = calcDayOfWeek(dt.year, dt.month, dt.day);
    return dt;
}

/**
 * @brief Chiếm mutex bus I2C0 với thời gian chờ giới hạn.
 * @param timeoutMs Thời gian chờ tối đa (ms).
 * @return true nếu lấy được mutex; false nếu chưa khởi tạo hoặc hết thời gian chờ.
 */
static bool lockI2c(uint32_t timeoutMs = 50) {
    if (s_i2cMutex == NULL) {
        return false;
    }
    return (xSemaphoreTake(s_i2cMutex, pdMS_TO_TICKS(timeoutMs)) == pdTRUE);
}

/**
 * @brief Giải phóng mutex bus I2C0.
 */
static void unlockI2c() {
    if (s_i2cMutex != NULL) {
        xSemaphoreGive(s_i2cMutex);
    }
}

} // namespace

// ============================================================================
// API TRỌNG TÀI BUS I2C0 & TRUY CẬP PHẦN CỨNG MỨC THẤP (YÊU CẦU ĐÃ KHÓA BUS)
// ============================================================================

bool RtcManager::lockBus(uint32_t timeoutMs) { return lockI2c(timeoutMs); }
void RtcManager::unlockBus() { unlockI2c(); }

bool RtcManager::probeHardware() {
    Wire.beginTransmission(RTC_I2C_ADDR);
    return (Wire.endTransmission() == 0);
}

bool RtcManager::readHwDateTime(RtcDateTime& out, bool& osfFlag) {
    // Đặt con trỏ thanh ghi về 0x00 bằng Repeated START (endTransmission(false)) rồi đọc liền 7 byte 0x00..0x06
    Wire.beginTransmission(RTC_I2C_ADDR);
    Wire.write((uint8_t)0x00);
    if (Wire.endTransmission(false) != 0) {
        return false;
    }
    if (Wire.requestFrom((int)RTC_I2C_ADDR, 7) != 7) {
        return false;
    }

    uint8_t rawSec = Wire.read();
    uint8_t rawMin = Wire.read();
    uint8_t rawHr  = Wire.read();
    uint8_t rawDow = Wire.read();
    uint8_t rawDay = Wire.read();
    uint8_t rawMon = Wire.read();
    uint8_t rawYr  = Wire.read();

    // Tách 7 bit thấp cho giây/phút (bỏ qua bit 7 CH của DS1307)
    out.second = bcd2bin(rawSec & 0x7FU);
    out.minute = bcd2bin(rawMin & 0x7FU);
    if (rawHr & 0x40U) {
        // Thanh ghi giờ đang ở chế độ 12 giờ (bit 6 = 1, bit 5 = AM/PM) -> quy đổi sang hệ 24 giờ
        uint8_t h = bcd2bin(rawHr & 0x1FU);
        bool pm = ((rawHr & 0x20U) != 0);
        if (h == 12) {
            h = pm ? 12 : 0;
        } else if (pm) {
            h = (uint8_t)(h + 12U);
        }
        out.hour = h;
    } else {
        // Chế độ 24 giờ: các bit 5..0 biểu diễn giờ 00..23 dạng BCD
        out.hour = bcd2bin(rawHr & 0x3FU);
    }

    out.dayOfWeek = clampv<uint8_t>(bcd2bin(rawDow & 0x07U), 1, 7);
    out.day       = clampv<uint8_t>(bcd2bin(rawDay & 0x3FU), 1, 31);
    out.month     = clampv<uint8_t>(bcd2bin(rawMon & 0x1FU), 1, 12);
    out.year      = (uint16_t)(2000U + bcd2bin(rawYr));

    if (RTC_USE_DS1307) {
        // DS1307: bit 7 (CH - Clock Halt) trong thanh ghi giây 0x00 báo bộ dao động đang dừng
        osfFlag = ((rawSec & 0x80U) != 0);
        return true;
    }

    // DS3231M: đọc thanh ghi trạng thái 0x0F để kiểm tra cờ OSF (bit 7 = mất dao động / hết pin)
    osfFlag = false;
    Wire.beginTransmission(RTC_I2C_ADDR);
    Wire.write((uint8_t)0x0F);
    if (Wire.endTransmission(false) == 0 && Wire.requestFrom((int)RTC_I2C_ADDR, 1) == 1) {
        uint8_t statusReg = Wire.read();
        osfFlag = ((statusReg & 0x80U) != 0);
    }
    return true;
}

bool RtcManager::writeHwDateTime(const RtcDateTime& dt) {
    uint8_t dow = (dt.dayOfWeek >= 1 && dt.dayOfWeek <= 7)
                      ? dt.dayOfWeek
                      : calcDayOfWeek(dt.year, dt.month, dt.day);
    uint8_t yr = (dt.year >= 2000 && dt.year <= 2099) ? (uint8_t)(dt.year - 2000U) : 26U;

    // Ghi liên tiếp 7 thanh ghi 0x00..0x06 dạng BCD; giây 0..59 có bit 7 = 0 nên tự xóa bit CH của DS1307
    Wire.beginTransmission(RTC_I2C_ADDR);
    Wire.write((uint8_t)0x00);
    Wire.write(bin2bcd(clampv<uint8_t>(dt.second, 0, 59)));
    Wire.write(bin2bcd(clampv<uint8_t>(dt.minute, 0, 59)));
    Wire.write(bin2bcd(clampv<uint8_t>(dt.hour, 0, 23))); // Chế độ 24h (bit 6 = 0)
    Wire.write(bin2bcd(dow));
    Wire.write(bin2bcd(clampv<uint8_t>(dt.day, 1, 31)));
    Wire.write(bin2bcd(clampv<uint8_t>(dt.month, 1, 12)));
    Wire.write(bin2bcd(yr));
    if (Wire.endTransmission() != 0) {
        return false;
    }

    if (RTC_USE_DS1307) {
        // DS1307 không có thanh ghi điều khiển/trạng thái ở 0x0E/0x0F;
        // các địa chỉ này là RAM. Ghi giây ở trên đã xóa bit CH.
        return true;
    }

    // DS3231M: xóa bit EOSC (bit 7 thanh ghi 0x0E) để đảm bảo bộ dao động vẫn chạy khi dùng pin VBAT
    Wire.beginTransmission(RTC_I2C_ADDR);
    Wire.write((uint8_t)0x0E);
    if (Wire.endTransmission(false) == 0 && Wire.requestFrom((int)RTC_I2C_ADDR, 1) == 1) {
        uint8_t ctrl = Wire.read();
        ctrl &= (uint8_t)(~0x80U);
        Wire.beginTransmission(RTC_I2C_ADDR);
        Wire.write((uint8_t)0x0E);
        Wire.write(ctrl);
        Wire.endTransmission();
    }

    // DS3231M: xóa cờ OSF (bit 7 thanh ghi 0x0F) sau khi đã nạp giờ hợp lệ
    Wire.beginTransmission(RTC_I2C_ADDR);
    Wire.write((uint8_t)0x0F);
    if (Wire.endTransmission(false) == 0 && Wire.requestFrom((int)RTC_I2C_ADDR, 1) == 1) {
        uint8_t stat = Wire.read();
        stat &= (uint8_t)(~0x80U);
        Wire.beginTransmission(RTC_I2C_ADDR);
        Wire.write((uint8_t)0x0F);
        Wire.write(stat);
        Wire.endTransmission();
    }
    return true;
}

bool RtcManager::readHwTemp(float& outC, uint8_t& msb, uint8_t& lsb) {
    // Thanh ghi nhiệt độ DS3231 nằm tại 0x11 (MSB: phần nguyên bù 2) và 0x12 (bit 7..6: phần lẻ * 0.25 °C)
    Wire.beginTransmission(RTC_I2C_ADDR);
    Wire.write((uint8_t)0x11);
    if (Wire.endTransmission(false) != 0) {
        return false;
    }
    if (Wire.requestFrom((int)RTC_I2C_ADDR, 2) != 2) {
        return false;
    }
    msb = (uint8_t)Wire.read();
    lsb = (uint8_t)Wire.read();
    outC = (float)(int8_t)msb + ((float)(lsb >> 6) * 0.25f);
    return true;
}

void RtcManager::applyToSystemClock(const RtcDateTime& dt) {
    // Chuyển RtcDateTime (giờ địa phương theo TZ="ICT-7") sang epoch UTC qua mktime() và nạp vào đồng hồ hệ thống
    struct tm tmv;
    memset(&tmv, 0, sizeof(tmv));
    tmv.tm_year = (int)dt.year - 1900;
    tmv.tm_mon  = (int)clampv<uint8_t>(dt.month, 1, 12) - 1;
    tmv.tm_mday = (int)clampv<uint8_t>(dt.day, 1, 31);
    tmv.tm_hour = (int)clampv<uint8_t>(dt.hour, 0, 23);
    tmv.tm_min  = (int)clampv<uint8_t>(dt.minute, 0, 59);
    tmv.tm_sec  = (int)clampv<uint8_t>(dt.second, 0, 59);
    tmv.tm_isdst = 0;

    time_t epoch = mktime(&tmv);
    struct timeval tv;
    tv.tv_sec = epoch;
    tv.tv_usec = 0;
    settimeofday(&tv, NULL);
}

// ============================================================================
// TRIỂN KHAI CÁC PHƯƠNG THỨC CÔNG KHAI CỦA RtcManager
// ============================================================================

bool RtcManager::begin() {
    // Thiết lập múi giờ chuẩn Việt Nam (UTC+7; quy ước POSIX TZ đảo dấu nên ghi "ICT-7")
    setenv("TZ", "ICT-7", 1);
    tzset();

    // Tạo mutex dùng chung cho bus I2C0 trước khi bất kỳ tác vụ nào truy cập Wire
    if (s_i2cMutex == NULL) {
        s_i2cMutex = xSemaphoreCreateMutex();
        if (s_i2cMutex == NULL) ESP_LOGE(TAG, "Failed to create I2C mutex");
    }

    // Khởi tạo ngoại vi I2C0 ở 100 kHz kèm timeout 20 ms tránh treo task khi thiết bị trên bus bị lỗi
    Wire.begin(PIN_RTC_SDA, PIN_RTC_SCL, RTC_I2C_FREQ);
    Wire.setTimeOut(RTC_I2C_TIMEOUT_MS);

    bool present = false;
    float initTemp = 0.0f;
    uint8_t initTempMsb = 0;
    uint8_t initTempLsb = 0;
    bool initTempValid = false;
    RtcDateTime initDt = parseCompileDateTime();

    if (lockI2c(100)) {
        present = probeHardware();
        if (present) {
            RtcDateTime hwDt;
            bool osf = false;
            if (readHwDateTime(hwDt, osf) && !osf && hwDt.year >= 2024 && hwDt.year <= 2099) {
                initDt = hwDt;
            } else {
                // Pin mới lắp hoặc cờ CH/OSF bật -> tự khởi tạo bằng giờ biên dịch
                writeHwDateTime(initDt);
                ESP_LOGW(TAG, "%s time invalid; initializing from build time",
                         RTC_USE_DS1307 ? "DS1307" : "DS3231MZ");
            }
            if (!RTC_USE_DS1307) {
                initTempValid = readHwTemp(initTemp, initTempMsb, initTempLsb);
            }
        }
        unlockI2c();
    }

    // Nạp thời gian đã đọc (hoặc giờ biên dịch dự phòng) vào đồng hồ hệ thống POSIX
    applyToSystemClock(initDt);

    uint32_t now = millis();
    portENTER_CRITICAL(&s_stateMux);
    s_hwPresent = present;
    s_tempC = initTemp;
    s_tempMsb = initTempMsb;
    s_tempLsb = initTempLsb;
    s_tempValid = initTempValid;
    s_lastSyncMs = now;
    s_lastTempMs = now;
    portEXIT_CRITICAL(&s_stateMux);

    if (present) {
        ESP_LOGI(TAG, "%s OK (SDA=%d, SCL=%d): %04u-%02u-%02u %02u:%02u:%02u",
                 RTC_USE_DS1307 ? "DS1307" : "DS3231MZ",
                 PIN_RTC_SDA, PIN_RTC_SCL,
                 (unsigned)initDt.year, (unsigned)initDt.month, (unsigned)initDt.day,
                 (unsigned)initDt.hour, (unsigned)initDt.minute, (unsigned)initDt.second);
        if (RTC_USE_DS1307) {
            ESP_LOGD(TAG, "Temp: N/A (DS1307 has no temperature sensor)");
        } else if (initTempValid) {
            // Trên DS3231 chuẩn, 6 bit thấp của thanh ghi 0x12 luôn bằng 0; khác 0 là dấu hiệu dữ liệu lỗi
            if ((initTempLsb & 0x3FU) == 0) {
                ESP_LOGI(TAG, "Temp: %.2f C | raw: 0x%02X 0x%02X",
                         initTemp, initTempMsb, initTempLsb);
            } else {
                ESP_LOGW(TAG, "Temp: INVALID | raw: 0x%02X 0x%02X (reserved bits set)",
                         initTempMsb, initTempLsb);
            }
        } else {
            ESP_LOGW(TAG, "Temp: read failed");
        }
    } else {
        ESP_LOGW(TAG, "%s not found (0x%02X); using ESP32 clock: %04u-%02u-%02u %02u:%02u:%02u",
                 RTC_USE_DS1307 ? "DS1307" : "DS3231MZ",
                 (unsigned)RTC_I2C_ADDR,
                 (unsigned)initDt.year, (unsigned)initDt.month, (unsigned)initDt.day,
                 (unsigned)initDt.hour, (unsigned)initDt.minute, (unsigned)initDt.second);
    }

    return present;
}

void RtcManager::update(uint32_t nowMs) {
    bool present = false;
    uint32_t lastSync = 0;
    uint32_t lastTemp = 0;

    portENTER_CRITICAL(&s_stateMux);
    present = s_hwPresent;
    lastSync = s_lastSyncMs;
    lastTemp = s_lastTempMs;
    portEXIT_CRITICAL(&s_stateMux);

    if (!present) {
        return;
    }

    // Chỉ khóa bus I2C0 khi thực sự đến chu kỳ đọc nhiệt độ hoặc đồng bộ chống trôi để tránh tranh chấp InputTask
    bool needTemp = !RTC_USE_DS1307 && ((uint32_t)(nowMs - lastTemp) >= RTC_TEMP_PERIOD_MS);
    bool needSync = ((uint32_t)(nowMs - lastSync) >= RTC_SYNC_PERIOD_MS);
    if (!needTemp && !needSync) {
        return;
    }

    if (!lockI2c(20)) {
        return;
    }

    if (needTemp) {
        float t = 0.0f;
        uint8_t msb = 0;
        uint8_t lsb = 0;
        if (readHwTemp(t, msb, lsb)) {
            portENTER_CRITICAL(&s_stateMux);
            s_tempC = t;
            s_tempMsb = msb;
            s_tempLsb = lsb;
            s_tempValid = true;
            s_lastTempMs = nowMs;
            portEXIT_CRITICAL(&s_stateMux);
        }
    }

    if (needSync) {
        // Đồng bộ lại đồng hồ nội của ESP32 với RTC mỗi 10 phút để triệt tiêu sai số thạch anh nội
        RtcDateTime hwDt;
        bool osf = false;
        if (readHwDateTime(hwDt, osf) && !osf && hwDt.year >= 2024 && hwDt.year <= 2099) {
            applyToSystemClock(hwDt);
        }
        portENTER_CRITICAL(&s_stateMux);
        s_lastSyncMs = nowMs;
        portEXIT_CRITICAL(&s_stateMux);
    }

    unlockI2c();
}

void RtcManager::getNow(RtcDateTime& out) const {
    // Đọc đồng hồ POSIX cục bộ bằng localtime_r() (an toàn đa luồng, không dùng bộ nhớ tĩnh chung)
    time_t nowSec = time(NULL);
    struct tm tmv;
    localtime_r(&nowSec, &tmv);

    out.year      = (uint16_t)(tmv.tm_year + 1900);
    out.month     = (uint8_t)(tmv.tm_mon + 1);
    out.day       = (uint8_t)tmv.tm_mday;
    out.hour      = (uint8_t)tmv.tm_hour;
    out.minute    = (uint8_t)tmv.tm_min;
    out.second    = (uint8_t)tmv.tm_sec;
    out.dayOfWeek = (uint8_t)(tmv.tm_wday + 1);
}

bool RtcManager::setDateTime(const RtcDateTime& dt) {
    // Chuẩn hóa giá trị đầu vào trong dải hợp lệ và tự tính lại thứ trong tuần
    RtcDateTime norm = dt;
    norm.year   = clampv<uint16_t>(norm.year, 2024, 2099);
    norm.month  = clampv<uint8_t>(norm.month, 1, 12);
    norm.day    = clampv<uint8_t>(norm.day, 1, 31);
    norm.hour   = clampv<uint8_t>(norm.hour, 0, 23);
    norm.minute = clampv<uint8_t>(norm.minute, 0, 59);
    norm.second = clampv<uint8_t>(norm.second, 0, 59);
    norm.dayOfWeek = calcDayOfWeek(norm.year, norm.month, norm.day);

    // Áp dụng ngay cho đồng hồ hệ thống để màn hình/log thấy thay đổi tức thì
    applyToSystemClock(norm);

    bool present = isHardwarePresent();
    if (!present) {
        return true;
    }

    bool ok = false;
    if (lockI2c(100)) {
        ok = writeHwDateTime(norm);
        unlockI2c();
    }
    return ok;
}

bool RtcManager::isHardwarePresent() const {
    bool p;
    portENTER_CRITICAL(&s_stateMux);
    p = s_hwPresent;
    portEXIT_CRITICAL(&s_stateMux);
    return p;
}

float RtcManager::temperatureC() const {
    float t;
    portENTER_CRITICAL(&s_stateMux);
    t = s_tempC;
    portEXIT_CRITICAL(&s_stateMux);
    return t;
}

bool RtcManager::temperatureRaw(uint8_t& msb, uint8_t& lsb) const {
    portENTER_CRITICAL(&s_stateMux);
    bool valid = s_tempValid;
    msb = s_tempMsb;
    lsb = s_tempLsb;
    portEXIT_CRITICAL(&s_stateMux);
    return valid && !RTC_USE_DS1307;
}

bool RtcManager::temperatureValid() const {
    portENTER_CRITICAL(&s_stateMux);
    bool valid = !RTC_USE_DS1307 && s_tempValid && ((s_tempLsb & 0x3FU) == 0);
    portEXIT_CRITICAL(&s_stateMux);
    return valid;
}
