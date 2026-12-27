/**
 * @file rtc_manager.h
 * @brief Bộ quản lý đồng hồ thời gian thực (RTC) I2C và trọng tài mutex cho bus I2C0 dùng chung.
 *
 * Giao diện phần cứng:
 * - Bus I2C0 (Wire) trên PIN_RTC_SDA (GPIO21) và PIN_RTC_SCL (GPIO47), tốc độ 100 kHz, timeout 20 ms.
 * - Hỗ trợ song song IC DS1307Z+ và DS3231MZ tại địa chỉ I2C 0x68 (chọn qua hằng RTC_USE_DS1307).
 * - Bus I2C0 dùng chung với IC mở rộng ma trận phím PCF8575 (địa chỉ 0x20), vì vậy mọi giao dịch
 *   trên Wire đều phải đi qua cặp hàm lockBus() / unlockBus().
 *
 * Ngữ cảnh FreeRTOS & An toàn luồng:
 * - begin() gọi trong setup() trước KeyMatrix::begin(); update() gọi định kỳ từ PowerTask (Core 1).
 * - getNow() đọc đồng hồ hệ thống POSIX (localtime_r) nên không chặn bus I2C (< 2 us), an toàn
 *   gọi từ UiTask, MidiRecorder, UsbTask hay NetOtaTask.
 * - Trạng thái phần cứng & nhiệt độ được bảo vệ bởi spinlock portMUX_TYPE; truy cập bus I2C0
 *   được bảo vệ bởi FreeRTOS mutex nội bộ.
 */
#pragma once

#include <stdint.h>

/**
 * @brief Cấu trúc ngày giờ đầy đủ theo định dạng 24 giờ, tương thích với thanh ghi RTC DS1307/DS3231.
 */
struct RtcDateTime {
    uint16_t year;      ///< Năm dương lịch đầy đủ (VD: 2026, dải hỗ trợ 2024..2099)
    uint8_t month;      ///< Tháng trong năm (1..12)
    uint8_t day;        ///< Ngày trong tháng (1..31)
    uint8_t hour;       ///< Giờ theo hệ 24 giờ (0..23)
    uint8_t minute;     ///< Phút (0..59)
    uint8_t second;     ///< Giây (0..59)
    uint8_t dayOfWeek;  ///< Thứ trong tuần theo chuẩn thanh ghi RTC: 1 = Chủ Nhật .. 7 = Thứ Bảy
};

/**
 * @brief Lớp quản lý đồng bộ thời gian giữa RTC phần cứng, đồng hồ hệ thống ESP32 và khóa bus I2C0.
 */
class RtcManager {
public:
    /**
     * @brief Cấu hình múi giờ Việt Nam (ICT-7), khởi tạo bus I2C0, dò RTC và đồng bộ đồng hồ hệ thống.
     * @return true nếu phát hiện có IC RTC phản hồi ACK tại RTC_I2C_ADDR (0x68); false nếu chạy bằng đồng hồ nội.
     * @note Phải gọi trong setup() trước khi KeyMatrix::begin() truy cập bus I2C0.
     */
    bool begin();

    /**
     * @brief Bảo trì định kỳ: đọc cảm biến nhiệt độ (DS3231) và đồng bộ lại đồng hồ nội chống trôi.
     * @param nowMs Thời điểm hiện tại theo millis().
     * @note Gọi định kỳ từ PowerTask (Core 1); chỉ chiếm bus I2C0 khi thực sự đến chu kỳ.
     */
    void update(uint32_t nowMs); // Gọi định kỳ từ PowerTask (Core 1)

    /**
     * @brief Lấy ngày giờ hiện tại trực tiếp từ đồng hồ hệ thống POSIX của ESP32.
     * @param out Tham chiếu cấu trúc nhận kết quả ngày giờ hiện tại.
     * @note Không chặn bus I2C (< 2 us), an toàn gọi từ mọi task.
     */
    void getNow(RtcDateTime& out) const;        // Không chặn (< 2 us), đọc từ system time

    /**
     * @brief Cài đặt ngày giờ mới cho đồng hồ hệ thống và ghi xuống thanh ghi RTC phần cứng (nếu có).
     * @param dt Giá trị ngày giờ cần thiết lập (tự kẹp biên hợp lệ và tự tính lại dayOfWeek).
     * @return true nếu cập nhật thành công (hoặc không có RTC phần cứng); false nếu ghi I2C thất bại.
     * @note Có thể chặn tối đa 100 ms để chờ khóa bus I2C0.
     */
    bool setDateTime(const RtcDateTime& dt);    // Cập nhật system time + ghi xuống DS3231 nếu có

    /**
     * @brief Kiểm tra IC RTC phần cứng có được phát hiện lúc khởi động hay không.
     * @return true nếu có mặt DS1307/DS3231 trên bus I2C0.
     */
    bool isHardwarePresent() const;

    /**
     * @brief Đọc nhiệt độ gần nhất đo từ cảm biến tích hợp của DS3231 (đơn vị: °C, bước 0.25 °C).
     * @return Giá trị nhiệt độ theo °C (0.0f nếu dùng DS1307 hoặc chưa đọc được).
     */
    float temperatureC() const;

    /**
     * @brief Đọc 2 byte thanh ghi nhiệt độ thô (0x11 MSB, 0x12 LSB) gần nhất từ DS3231 phục vụ chẩn đoán.
     * @param msb Byte phần nguyên có dấu (thanh ghi 0x11).
     * @param lsb Byte phần lẻ 2 bit cao (thanh ghi 0x12).
     * @return true nếu dữ liệu nhiệt độ đã từng đọc thành công và không dùng DS1307.
     */
    bool temperatureRaw(uint8_t& msb, uint8_t& lsb) const;

    /**
     * @brief Kiểm tra giá trị nhiệt độ DS3231 hợp lệ (đã đọc thành công và 6 bit dự phòng LSB bằng 0).
     * @return true nếu nhiệt độ đáng tin cậy để hiển thị.
     */
    bool temperatureValid() const;

    /**
     * @brief Chiếm quyền sử dụng độc quyền bus I2C0 dùng chung giữa RTC (0x68) và PCF8575 (0x20).
     * @param timeoutMs Thời gian chờ tối đa (ms) để lấy mutex bus I2C0.
     * @return true nếu chiếm được mutex; false nếu hết thời gian chờ hoặc mutex chưa khởi tạo.
     */
    bool lockBus(uint32_t timeoutMs = 20);

    /**
     * @brief Giải phóng mutex bus I2C0 sau khi hoàn tất giao dịch Wire.
     * @note Chỉ được gọi bởi task vừa gọi lockBus() thành công.
     */
    void unlockBus();

private:
    /// Thăm dò sự hiện diện của IC RTC trên bus I2C0 (yêu cầu đã khóa bus).
    bool probeHardware();

    /// Đọc 7 thanh ghi thời gian (0x00..0x06) và cờ dừng dao động CH/OSF từ RTC (yêu cầu đã khóa bus).
    bool readHwDateTime(RtcDateTime& out, bool& osfFlag);

    /// Ghi 7 thanh ghi thời gian chế độ 24h và xóa cờ CH/EOSC/OSF xuống RTC (yêu cầu đã khóa bus).
    bool writeHwDateTime(const RtcDateTime& dt);

    /// Đọc 2 thanh ghi nhiệt độ (0x11..0x12) của DS3231 và quy đổi sang °C (yêu cầu đã khóa bus).
    bool readHwTemp(float& outC, uint8_t& msb, uint8_t& lsb);

    /// Nạp ngày giờ RtcDateTime vào đồng hồ hệ thống POSIX thông qua settimeofday().
    void applyToSystemClock(const RtcDateTime& dt);
};

/// Thể hiện toàn cục duy nhất quản lý RTC và mutex bus I2C0.
extern RtcManager Rtc;
