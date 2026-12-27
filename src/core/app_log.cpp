/**
 * @file app_log.cpp
 * @brief Triển khai thiết lập mức log runtime cho toàn bộ các TAG của ứng dụng.
 *
 * Ngữ cảnh thực thi & Thread-safety:
 * - Được gọi một lần trong setup() trên Core 1 ngay sau Serial.begin(), trước khi
 *   các FreeRTOS task khác bắt đầu ghi log.
 * - Thao tác esp_log_level_set() cập nhật bảng ánh xạ TAG -> mức log trong bộ nhớ
 *   của ESP-IDF mà không ảnh hưởng tới mức lọc mặc định ("*") của các thư viện lõi.
 */

#include "core/app_log.h"

namespace AppLog {

/**
 * @brief Đăng ký mức log runtime (APP_LOG_LEVEL) cho danh sách TAG nội bộ.
 *
 * Mọi phân hệ mới trong firmware cần thêm chuỗi TAG tương ứng vào bảng kAppTags[]
 * nếu muốn log mức INFO/WARN/DEBUG của phân hệ đó xuất hiện trên UART.
 */
void begin() {
    // Danh sách toàn bộ TAG được sử dụng xuyên suốt các module của firmware
    static const char* const kAppTags[] = {
        "Main",      // Trình tự khởi động và vòng đời FreeRTOS task (main.cpp)
        "App",       // Bộ điều khiển chế độ chơi và trạng thái MIDI (app_controller)
        "Audio",     // Bộ tổng hợp âm thanh đa âm và luồng I2S DMA (audio_engine)
        "Settings",  // Quản lý cấu hình người dùng và ghi trễ NVS (settings)
        "Keys",      // Quét ma trận phím PCF8575 và chống dội nút bấm (key_matrix)
        "Power",     // Giám sát pin Li-Ion, nguồn USB-C, Sleep và soft-power (power_manager)
        "RTC",       // Đồng hồ thời gian thực DS1307 trên bus I2C0 (rtc_manager)
        "BLE-MIDI",  // Dịch vụ Bluetooth LE MIDI 1.0 (MMA) (ble_midi)
        "BLE-PROV",  // Cấp phát thông tin Wi-Fi qua BLE (ble_provisioning)
        "NetOTA",    // Điều phối kết nối Wi-Fi, MQTT và tiến trình OTA (net_ota_manager)
        "MQTT",      // Giao tiếp bản tin điều khiển/trạng thái MQTT
        "OTA",       // Tải và xác thực cập nhật firmware qua HTTP OTA
        "MidiRec",   // Bộ ghi tập tin chuẩn MIDI SMF xuống thẻ nhớ (midi_recorder)
        "SD",        // Driver khe cắm thẻ nhớ microSD trên bus FSPI (sd_storage)
        "UI",        // Giao diện đồ họa LCD ILI9341 và xử lý menu (ui_manager)
        "USB",       // Thiết bị ghép Composite USB-MIDI + USB-CDC CLI (usb_manager)
    };

    // Áp dụng đồng loạt mức log biên dịch (APP_LOG_LEVEL) cho từng TAG ứng dụng
    const esp_log_level_t level = (esp_log_level_t)APP_LOG_LEVEL;
    for (size_t i = 0; i < (sizeof(kAppTags) / sizeof(kAppTags[0])); ++i) {
        esp_log_level_set(kAppTags[i], level);
    }
}

} // namespace AppLog
