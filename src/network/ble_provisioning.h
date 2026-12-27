/**
 * @file ble_provisioning.h
 * @brief Giao diện cấu hình Wi-Fi qua BLE (Espressif WiFiProv - Bluedroid + Security 1).
 *
 * Vai trò module:
 * - Cho phép người dùng cấu hình SSID và mật khẩu Wi-Fi cho đàn piano từ ứng dụng
 *   di động tương thích giao thức Espressif BLE Provisioning (quét mã QR hoặc dò BLE),
 *   kèm xác thực bằng mã Proof-of-Possession (PoP) sinh cố định từ eFuse MAC.
 *
 * Đồng tồn tại Bluedroid / NimBLE & quản lý bộ nhớ:
 * - Không bật Bluedroid lúc khởi động để tiết kiệm RAM heap và năng lượng pin.
 * - Trước khi kích hoạt, start() tự động tắt BleMidi (NimBLE) để nhường bộ điều khiển
 *   Bluetooth và tạm dừng NetOta (MQTT/Wi-Fi reconnect) để giải phóng RAM và tránh
 *   xung đột quét mạng Wi-Fi STA.
 * - Khi hoàn tất hoặc dừng phiên, Bluedroid và BT controller được tắt sạch về trạng thái
 *   IDLE nhưng KHÔNG giải phóng vĩnh viễn vùng nhớ BT, đảm bảo BLE-MIDI (NimBLE) vẫn bật
 *   lại được bình thường mà không cần khởi động lại thiết bị.
 *
 * Ngữ cảnh FreeRTOS & an toàn đa luồng:
 * - Trạng thái hiển thị được bảo vệ bằng spinlock nội bộ, an toàn truy vấn từ UiTask.
 * - Chu trình start()/stop()/poll() được tuần tự hóa bằng mutex nội bộ.
 * - poll() phải được gọi định kỳ từ UsbTask (Core 1) để xử lý lưu NVS và giải phóng
 *   Bluedroid bên ngoài ngữ cảnh event loop của Wi-Fi/ESP-IDF.
 */
#pragma once

#include <stddef.h>
#include <stdint.h>

/**
 * @brief Các trạng thái trong máy trạng thái cấp phát Wi-Fi qua BLE.
 */
enum class BleProvState : uint8_t {
    Idle = 0,     ///< Chưa khởi chạy hoặc phiên cấu hình đã dừng.
    Advertising,  ///< Đang phát quảng bá BLE, chờ ứng dụng quét QR hoặc kết nối.
    Connecting,   ///< Đã nhận SSID/mật khẩu, đang thử kết nối tới điểm truy cập Wi-Fi.
    Success,      ///< Đã kết nối Wi-Fi thành công với thông tin cấu hình mới.
    Failed        ///< Kết nối Wi-Fi thất bại (sai mật khẩu hoặc không thấy AP), chờ thử lại.
};

/**
 * @brief Bản chụp trạng thái hiện tại của phiên BLE Provisioning dùng cho giao diện UI/CLI.
 */
struct BleProvStatus {
    BleProvState state;   ///< Trạng thái hiện tại của máy trạng thái provisioning.
    bool active;          ///< true khi phiên BLE provisioning đang hoạt động hoặc chờ dọn dẹp.
    uint32_t version;     ///< Bộ đếm tăng dần mỗi khi trạng thái/thông điệp thay đổi (hỗ trợ tối ưu vẽ lại UI).
    char serviceName[20]; ///< Tên dịch vụ quảng bá BLE dạng "PROV_XXXXXX".
    char pop[12];         ///< Mã xác thực Proof-of-Possession dạng 6 ký tự hex viết hoa.
    char ssid[36];        ///< Tên mạng Wi-Fi (SSID) mới nhất vừa nhận từ ứng dụng cấu hình.
    char message[40];     ///< Thông điệp mô tả trạng thái ngắn gọn để hiển thị lên màn hình LCD.
};

/**
 * @brief Bộ quản lý cấp phát thông tin mạng Wi-Fi qua BLE dùng Espressif WiFiProv.
 */
class BleProvisioning {
public:
    /**
     * @brief Khởi tạo sẵn tên dịch vụ BLE và mã PoP từ eFuse MAC (nếu chưa khởi tạo).
     * @note KHÔNG bật ngăn xếp Bluedroid lúc boot để tiết kiệm RAM và năng lượng pin.
     */
    void beginIfNeeded();

    /**
     * @brief Bật phiên cấp phát Wi-Fi qua BLE (Security 1 + PoP).
     *
     * Tự động tắt BLE-MIDI (NimBLE) trước khi khóa mutex để tránh deadlock, tạm dừng
     * MQTT/Wi-Fi reconnect của NetOta, đưa Wi-Fi STA về trạng thái rảnh hoàn toàn để
     * quét danh sách AP ổn định, rồi khởi chạy Bluedroid WiFiProv.
     *
     * @return true nếu khởi chạy thành công (hoặc đang chạy), false nếu Bluedroid lỗi hoặc quá thời gian chờ mutex.
     */
    bool start();

    /**
     * @brief Dừng phiên cấp phát Wi-Fi, lưu thông tin Wi-Fi vào NVS (nếu đã thành công) và thu hồi Bluedroid.
     * @note Tự động gọi NetOta.resumeAfterProvisioning() sau khi giải phóng tài nguyên BLE.
     */
    void stop();

    /**
     * @brief Đảo trạng thái bật/tắt phiên BLE Provisioning.
     * @return true nếu đang bật sau khi chuyển đổi, false nếu đã tắt.
     */
    bool toggle();

    /**
     * @brief Hoàn tất lưu cấu hình Wi-Fi vào NVS và thu hồi Bluedroid ngoài event callback.
     * @note Không chặn; cần gọi định kỳ từ UsbTask (Core 1) để xử lý dọn dẹp trì hoãn sau ARDUINO_EVENT_PROV_DEINIT.
     */
    void poll();

    /**
     * @brief Kiểm tra phiên BLE Provisioning có đang hoạt động hay không (đọc nguyên tử, không chặn).
     */
    bool isActive() const;

    /**
     * @brief Lấy bản chụp đồng nhất trạng thái provisioning hiện tại (an toàn đa luồng).
     * @param out Tham chiếu cấu trúc đích nhận dữ liệu trạng thái.
     */
    void getStatus(BleProvStatus& out) const;

    /**
     * @brief Sinh chuỗi JSON payload chuẩn Espressif dùng để vẽ mã QR cấu hình BLE.
     * @param out Bộ đệm đích nhận chuỗi JSON (`{"ver":"v1","name":"...","pop":"...","transport":"ble"}`).
     * @param outSz Kích thước bộ đệm đích (tính theo byte, bao gồm ký tự kết thúc null).
     */
    void getQrPayload(char* out, size_t outSz) const;

    /**
     * @brief Trả về con trỏ chuỗi tĩnh chứa tên dịch vụ BLE (`PROV_XXXXXX`).
     */
    const char* serviceName() const;

    /**
     * @brief Trả về con trỏ chuỗi tĩnh chứa mã Proof-of-Possession (`XXXXXX`).
     */
    const char* popCode() const;
};

/** @brief Thể hiện toàn cục duy nhất của bộ quản lý BLE Provisioning. */
extern BleProvisioning BleProvision;
