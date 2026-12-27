/**
 * @file app_log.h
 * @brief Tầng cấu hình và chuẩn hóa macro ghi log ứng dụng (AppLog) trên ESP32-S3.
 *
 * Vai trò chính:
 * - Tách biệt mức độ chi tiết log biên dịch (APP_LOG_LEVEL) của firmware ứng dụng
 *   khỏi CORE_DEBUG_LEVEL của Arduino-ESP32 để tránh phình Flash và loại bỏ spam log
 *   từ các thư viện lõi (Wi-Fi, Bluetooth, ESP-IDF).
 * - Khôi phục nhóm macro ESP_LOGE/W/I/D/V gọi trực tiếp esp_log_write() chuẩn ESP-IDF
 *   khi Arduino HAL ghi đè bằng log_x(), kèm lựa chọn nhãn thời gian hệ thống hoặc ms.
 *
 * Ngữ cảnh thực thi & Thread-safety:
 * - Các macro ESP_LOGx đi qua esp_log_write() (được bảo vệ bởi khóa nội bộ của ESP-IDF),
 *   an toàn khi gọi từ nhiều FreeRTOS task trên cả Core 0 và Core 1.
 * - Không gọi ESP_LOGx trực tiếp từ trình phục vụ ngắt (ISR).
 * - AppLog::begin() chỉ gọi một lần duy nhất trong setup() trước khi tạo task.
 */

#pragma once

#include <Arduino.h>
#include <esp_log.h>

// ============================================================================
// CẤU HÌNH MỨC LOG BIÊN DỊCH & ĐỊNH DẠNG NHÃN THỜI GIAN
// ============================================================================

/**
 * Mức log tối đa được biên dịch cho mã nguồn ứng dụng:
 * 0 = ESP_LOG_NONE, 1 = ESP_LOG_ERROR, 2 = ESP_LOG_WARN,
 * 3 = ESP_LOG_INFO, 4 = ESP_LOG_DEBUG, 5 = ESP_LOG_VERBOSE.
 * Các mức lớn hơn APP_LOG_LEVEL sẽ bị trình biên dịch tối ưu loại bỏ hoàn toàn
 * (dead-code elimination) giúp tiết kiệm bộ nhớ Flash và thời gian CPU.
 */
#ifndef APP_LOG_LEVEL
#define APP_LOG_LEVEL ESP_LOG_INFO
#endif

/**
 * Lựa chọn định dạng nhãn thời gian đầu mỗi dòng log:
 * - 1: dùng giờ hệ thống HH:MM:SS.sss (esp_log_system_timestamp(), đồng bộ từ RTC/NTP).
 * - 0: dùng số mili-giây tính từ lúc khởi động (esp_log_timestamp()).
 */
#ifndef APP_LOG_SYSTEM_TIME
#define APP_LOG_SYSTEM_TIME 1
#endif

// ============================================================================
// KHÔI PHỤC MACRO ESP_LOGx CHUẨN ESP-IDF KHI BIÊN DỊCH VỚI ARDUINO-ESP32
// ============================================================================

// Arduino-ESP32 mặc định đặt CONFIG_ARDUHAL_ESP_LOG=1 và chuyển hướng ESP_LOGx sang log_x()
// (phụ thuộc CORE_DEBUG_LEVEL). Khối này hủy định nghĩa cũ và định tuyến thẳng qua esp_log_write()
// để ứng dụng tự kiểm soát mức log độc lập theo TAG và hỗ trợ nhãn thời gian chuẩn.
#if defined(CONFIG_ARDUHAL_ESP_LOG) && !defined(USE_ESP_IDF_LOG)
#undef ESP_LOGE
#undef ESP_LOGW
#undef ESP_LOGI
#undef ESP_LOGD
#undef ESP_LOGV

// Chọn chuỗi định dạng và hàm lấy mốc thời gian tương ứng với APP_LOG_SYSTEM_TIME
#if APP_LOG_SYSTEM_TIME
#define APP_LOG_FMT(letter, format) LOG_SYSTEM_TIME_FORMAT(letter, format)
#define APP_LOG_TS()                esp_log_system_timestamp()
#else
#define APP_LOG_FMT(letter, format) LOG_FORMAT(letter, format)
#define APP_LOG_TS()                esp_log_timestamp()
#endif

// Ghi log mức LỖI (Error) — các sự cố nghiêm trọng ảnh hưởng hoạt động hệ thống
#define ESP_LOGE(tag, format, ...)                                                                        \
    do {                                                                                                  \
        if (APP_LOG_LEVEL >= ESP_LOG_ERROR) {                                                             \
            esp_log_write(ESP_LOG_ERROR, tag, APP_LOG_FMT(E, format), APP_LOG_TS(), tag, ##__VA_ARGS__);  \
        }                                                                                                 \
    } while (0)

// Ghi log mức CẢNH BÁO (Warn) — tình huống bất thường có thể tự phục hồi (ví dụ đầy hàng đợi)
#define ESP_LOGW(tag, format, ...)                                                                        \
    do {                                                                                                  \
        if (APP_LOG_LEVEL >= ESP_LOG_WARN) {                                                              \
            esp_log_write(ESP_LOG_WARN, tag, APP_LOG_FMT(W, format), APP_LOG_TS(), tag, ##__VA_ARGS__);   \
        }                                                                                                 \
    } while (0)

// Ghi log mức THÔNG TIN (Info) — các cột mốc trạng thái và chuyển đổi chế độ quan trọng
#define ESP_LOGI(tag, format, ...)                                                                        \
    do {                                                                                                  \
        if (APP_LOG_LEVEL >= ESP_LOG_INFO) {                                                              \
            esp_log_write(ESP_LOG_INFO, tag, APP_LOG_FMT(I, format), APP_LOG_TS(), tag, ##__VA_ARGS__);   \
        }                                                                                                 \
    } while (0)

// Ghi log mức GỠ LỖI (Debug) — chi tiết chẩn đoán khi phát triển firmware
#define ESP_LOGD(tag, format, ...)                                                                        \
    do {                                                                                                  \
        if (APP_LOG_LEVEL >= ESP_LOG_DEBUG) {                                                             \
            esp_log_write(ESP_LOG_DEBUG, tag, APP_LOG_FMT(D, format), APP_LOG_TS(), tag, ##__VA_ARGS__);  \
        }                                                                                                 \
    } while (0)

// Ghi log mức CHI TIẾT CAO (Verbose) — luồng sự kiện tần suất cao phục vụ truy vết sâu
#define ESP_LOGV(tag, format, ...)                                                                        \
    do {                                                                                                  \
        if (APP_LOG_LEVEL >= ESP_LOG_VERBOSE) {                                                           \
            esp_log_write(ESP_LOG_VERBOSE, tag, APP_LOG_FMT(V, format), APP_LOG_TS(), tag, ##__VA_ARGS__); \
        }                                                                                                 \
    } while (0)
#endif

// ============================================================================
// API KHỞI TẠO MỨC LOG RUNTIME
// ============================================================================

namespace AppLog {

/**
 * @brief Cấu hình mức log runtime (esp_log_level_set) cho toàn bộ TAG của firmware.
 *
 * Giữ mức mặc định toàn cục ("*") ở ESP_LOG_ERROR để các stack Wi-Fi/BT/ESP-IDF
 * không gây nhiễu cổng UART/USB-CDC, đồng thời mở mức APP_LOG_LEVEL riêng cho
 * các phân hệ nội bộ của ứng dụng. Gọi một lần trong setup().
 */
void begin();

} // namespace AppLog
