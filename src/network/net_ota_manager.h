/**
 * @file net_ota_manager.h
 * @brief Giao diện quản lý mạng Wi-Fi STA, khách hàng MQTT, đồng bộ giờ NTP và cập nhật HTTP OTA.
 *
 * Vai trò module:
 * - Xác nhận tính hợp lệ của phân vùng firmware khi khởi động nhằm ngăn bootloader
 *   tự động rollback sau các lần cập nhật OTA thành công.
 * - Quản lý máy trạng thái kết nối Wi-Fi STA, tự động đồng bộ giờ NTP về RTC phần cứng,
 *   duy trì kết nối MQTT (gửi telemetry định kỳ + nhận lệnh điều khiển/OTA từ xa) và
 *   tải nạp firmware mới qua giao thức HTTP OTA.
 *
 * Kiến trúc FreeRTOS & vòng đời:
 * - Toàn bộ vòng lặp mạng chạy trong FreeRTOS task riêng (`NetTask` trên Core 1,
 *   ưu tiên thấp `NET_TASK_PRIO = 1` để không ảnh hưởng âm thanh/nhập phím).
 * - Khởi chạy lười (lazy start): ở chế độ chờ tắt mạng mặc định (`NET_DEFAULT_ENABLED = 0`),
 *   hệ thống không tạo `NetTask` và không bật khối RF Wi-Fi cho tới khi được kích hoạt
 *   qua NVS, BLE Provisioning hoặc lệnh USB-CDC CLI.
 * - Phối hợp tài nguyên với `BleProvisioning` thông qua `pauseForProvisioning()` và
 *   `resumeAfterProvisioning()` để tạm dừng MQTT và giải phóng RAM khi đổi Wi-Fi.
 *
 * An toàn đa luồng & lưu trữ:
 * - Cấu hình bền vững được lưu trong NVS namespace `"piano_net"`.
 * - Các biến trạng thái chia sẻ giữa `NetTask`, callback sự kiện MQTT, `UiTask` và
 *   `UsbTask` được bảo vệ bởi spinlock `portMUX_TYPE` bên trong tệp cài đặt.
 */
#pragma once

#include <stddef.h>
#include <stdint.h>

/**
 * @brief Bản chụp trạng thái tổng hợp của phân hệ mạng Wi-Fi, MQTT, NTP và tiến trình OTA.
 */
struct NetOtaStatus {
    bool enabled;         ///< true nếu tính năng mạng đang được bật; false khi ở chế độ chờ tắt mạng.
    bool wifiConnected;   ///< true khi Wi-Fi STA đã kết nối và nhận địa chỉ IP hợp lệ.
    bool mqttConnected;   ///< true khi đã thiết lập phiên với MQTT broker và đăng ký topic lệnh.
    bool ntpSynced;       ///< true khi đã đồng bộ thời gian từ máy chủ NTP xuống RTC phần cứng.
    bool otaUpdating;     ///< true khi tiến trình tải và ghi firmware HTTP OTA đang diễn ra.
    uint8_t otaProgress;  ///< Tiến độ tải/ghi OTA tính theo phần trăm (0..100).
    int8_t rssi;          ///< Cường độ tín hiệu Wi-Fi gần nhất (đơn vị dBm).
    char ssid[33];        ///< Tên mạng Wi-Fi (SSID) đang được cấu hình (tối đa 32 ký tự + null).
    char ipStr[20];       ///< Địa chỉ IPv4 hiện tại dạng chuỗi (mặc định "0.0.0.0" khi chưa có mạng).
    char otaMessage[48];  ///< Thông điệp trạng thái hoặc mã lỗi gần nhất của tiến trình OTA.
};

/**
 * @brief Bộ quản lý kết nối Wi-Fi/MQTT/NTP và cập nhật firmware HTTP OTA.
 */
class NetOtaManager {
public:
    /**
     * @brief Xác nhận trạng thái boot OTA hợp lệ, lấy DeviceID/nhãn phân vùng và nạp cấu hình NVS.
     * @note Không tự khởi tạo `NetTask` hay bật Wi-Fi ngay; cần gọi `startTaskIfEnabled()` sau khi hệ thống sẵn sàng.
     */
    void begin();

    /**
     * @brief Khởi tạo và chạy `NetTask` nếu cấu hình mạng đang bật và đã có SSID hợp lệ.
     */
    void startTaskIfEnabled();

    /**
     * @brief Bật hoặc tắt phân hệ mạng Wi-Fi/MQTT và lưu cấu hình vào NVS `"piano_net"`.
     * @param enable true để bật kết nối mạng (tự tạo `NetTask` nếu chưa chạy),
     *               false để chuyển sang chế độ chờ tắt mạng (`WIFI_OFF`).
     */
    void setEnabled(bool enable);

    /**
     * @brief Cập nhật thông tin Wi-Fi (SSID, mật khẩu), lưu vào NVS và tự động bật phân hệ mạng.
     * @param ssid Tên mạng Wi-Fi đích (bỏ qua nếu nullptr).
     * @param pass Mật khẩu Wi-Fi (có thể nullptr hoặc chuỗi rỗng với mạng mở).
     */
    void configureWifi(const char* ssid, const char* pass);

    /**
     * @brief Cập nhật địa chỉ MQTT broker URI và (tùy chọn) tiền tố topic, lưu bền vững vào NVS.
     * @param brokerUri URI kết nối MQTT (ví dụ `"mqtt://broker.hivemq.com:1883"`).
     * @param topicPrefix Tiền tố topic tùy chỉnh; truyền nullptr hoặc chuỗi rỗng để giữ nguyên tiền tố hiện tại.
     */
    void configureMqtt(const char* brokerUri, const char* topicPrefix = nullptr);

    /**
     * @brief Gửi yêu cầu thực thi cập nhật firmware HTTP OTA từ URL chỉ định.
     * @param url Đường dẫn HTTP trỏ tới tệp ảnh firmware `.bin`.
     * @return true nếu yêu cầu được tiếp nhận (chưa có phiên OTA nào đang chạy),
     *         false nếu URL rỗng hoặc đang cập nhật OTA.
     */
    bool requestOta(const char* url);

    /**
     * @brief Tạm dừng MQTT và vòng lặp kết nối lại Wi-Fi trong lúc BLE Provisioning hoạt động.
     *
     * Giải phóng ~15-20 KiB RAM từ `esp_mqtt_client` cho ngăn xếp Bluedroid và ngăn
     * phát sinh lỗi DNS/TLS cũng như tranh chấp trạng thái quét Wi-Fi STA.
     */
    void pauseForProvisioning();

    /**
     * @brief Cho phép `NetTask` tiếp tục kết nối Wi-Fi và khởi chạy lại MQTT sau khi BLE Provisioning kết thúc.
     */
    void resumeAfterProvisioning();

    /** @brief Kiểm tra phân hệ mạng có đang được bật hay không (an toàn đa luồng). */
    bool isEnabled() const;

    /** @brief Kiểm tra Wi-Fi STA có đang kết nối hay không (an toàn đa luồng). */
    bool isWifiConnected() const;

    /** @brief Kiểm tra phiên MQTT tới broker có đang kết nối hay không (an toàn đa luồng). */
    bool isMqttConnected() const;

    /** @brief Kiểm tra tiến trình tải/ghi firmware OTA có đang diễn ra hay không (an toàn đa luồng). */
    bool isUpdating() const;

    /** @brief Trả về phần trăm tiến độ cập nhật OTA hiện tại (0..100, an toàn đa luồng). */
    uint8_t otaProgress() const;

    /**
     * @brief Lấy bản chụp đồng nhất toàn bộ trạng thái mạng và OTA (an toàn đa luồng).
     * @param out Cấu trúc đích nhận dữ liệu trạng thái.
     */
    void getStatus(NetOtaStatus& out) const;

    /** @brief Trả về chuỗi mã định danh thiết bị 6 ký tự hex (suy từ eFuse MAC). */
    const char* deviceId() const;

    /** @brief Trả về nhãn phân vùng OTA đang chạy (ví dụ `"app0"` hoặc `"app1"`). */
    const char* activePartitionLabel() const;

private:
    /** @brief Tạo `NetTask` trên `NET_TASK_CORE` nếu chưa tồn tại (chống tạo trùng bằng spinlock). */
    void ensureTaskStarted();

    /** @brief Điểm vào tĩnh chuẩn FreeRTOS, chuyển quyền điều khiển sang `taskLoop()`. */
    static void taskEntry(void* arg);

    /** @brief Vòng lặp chính vận hành máy trạng thái Wi-Fi / NTP / MQTT / HTTP OTA. */
    void taskLoop();

    /** @brief Khởi tạo và bắt đầu `esp_mqtt_client` kèm cấu hình LWT và callback sự kiện. */
    void startMqttClient();

    /** @brief Dừng và giải phóng hoàn toàn `esp_mqtt_client` cùng bộ đệm mạng liên quan. */
    void stopMqttClient();

    /** @brief Đóng gói JSON thông số hệ thống (pin, RSSI, RTC, âm lượng, chế độ) và gửi lên topic status (retained). */
    void publishTelemetry();

    /** @brief Phát bản tin JSON tiến độ/lỗi OTA lên topic `ota_prog`. */
    void publishOtaProgress(const char* state, uint8_t pct, const char* msg);

    /** @brief Tải và nạp ảnh firmware qua HTTP OTA kèm kiểm tra mức pin và khóa loa chống rè khi ghi Flash. */
    void performOta(const char* url);
};

/** @brief Thể hiện toàn cục duy nhất của bộ quản lý mạng và OTA. */
extern NetOtaManager NetOta;
