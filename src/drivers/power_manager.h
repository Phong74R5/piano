/**
 * @file power_manager.h
 * @brief Bộ quản lý nguồn toàn hệ thống: mạch giữ nguồn mềm, đo pin ADC, đèn nền PWM và DFS ngủ.
 *
 * Giao diện phần cứng:
 * - PWR_HOLD_PIN (GPIO42): Chân chốt mạch nguồn mềm (HIGH = giữ nguồn, LOW = cắt hoàn toàn ~0 uA).
 * - AMP_MUTE_PIN (GPIO41): Điều khiển bật/tắt tiếng khuếch đại Class-D PAM8406DR (HIGH = bật loa).
 * - USB_5V_DET_PIN (GPIO15): Phát hiện cắm nguồn USB-C 5V qua cầu phân áp 100k/100k (~2.5V).
 * - BAT_ADC_PIN (GPIO1): Đo điện áp pin Li-Ion 1S qua cầu phân áp 100k/100k (ADC 12-bit, suy hao 11 dB).
 * - PIN_LCD_BL (GPIO14): Điều khiển độ sáng đèn nền LCD bằng LEDC PWM (kênh 0, 5 kHz, 8-bit).
 * - CPU DFS (Dynamic Frequency Scaling): Chuyển động tần số CPU 240 MHz <-> 80 MHz khi hoạt động/ngủ.
 *
 * Ngữ cảnh FreeRTOS & An toàn luồng:
 * - begin() gọi trong setup(); update() chạy định kỳ trong PowerTask (Core 1, chu kỳ 100 ms).
 * - isIdle() và notifyActivity() dùng std::atomic cho đường đọc nhanh từ InputTask / LedTask / UsbTask.
 * - Trạng thái logic bảo vệ bởi spinlock portMUX_TYPE; thao tác ghi phần cứng (I2S/AMP/LEDC/CPU)
 *   được tuần tự hóa qua FreeRTOS mutex riêng bên ngoài spinlock.
 */
#pragma once

#include <stdint.h>

/**
 * @brief Bản chụp tổng hợp trạng thái nguồn, pin, khuếch đại loa và chế độ ngủ của thiết bị.
 */
struct PowerStatus {
    float batteryV;      ///< Điện áp pin Li-Ion đã lọc EMA (đơn vị: Volt)
    uint8_t percent;     ///< Phần trăm dung lượng pin ước lượng từ đường cong xả (0..100%)
    bool batteryPresent; ///< true nếu phát hiện có lắp pin (batteryV >= BAT_PRESENT_MIN_V)
    bool onAdapter;      ///< Đang cấp nguồn qua USB-C 5V (USB_5V_DET đã lọc chống nhiễu)
    bool lowBattery;     ///< Cờ cảnh báo pin yếu có độ trễ (hysteresis), chỉ bật khi chạy pin
    bool idle;           ///< true nếu thiết bị đang ở chế độ ngủ Sleep (chế độ đồng hồ chờ khi ngủ)
    bool ampOn;          ///< Trạng thái thực tế của chân AMP_MUTE_PIN (true = loa đang bật)
    bool userMuted;      ///< Người dùng tắt tiếng loa ngoài (vẫn đánh USB/BLE MIDI bình thường)
};

/**
 * @brief Lớp quản lý trạng thái nguồn, pin, đèn nền LCD, chế độ ngủ Sleep và tắt nguồn mềm.
 */
class PowerManager {
public:
    /**
     * @brief Khởi tạo GPIO giữ nguồn/mute/phát hiện USB, cấu hình ADC pin và PWM đèn nền LCD.
     * @note Gọi sớm trong setup() ngay sau Settings::begin().
     */
    void begin();

    /**
     * @brief Yêu cầu hệ thống bật hoặc tắt mạch khuếch đại loa Class-D.
     * @param on true để cho phép bật loa (loa chỉ bật thực sự khi không ngủ và không bị userMuted).
     * @note An toàn luồng; tự đồng bộ ra chân phần cứng nếu trạng thái thực tế thay đổi.
     */
    void setAmpEnabled(bool on);

    /**
     * @brief Bật hoặc tắt chế độ im lặng loa ngoài theo lựa chọn người dùng.
     * @param muted true để tắt tiếng loa ngoài, false để cho phép phát loa trở lại.
     * @note An toàn luồng.
     */
    void setUserMuted(bool muted);

    /**
     * @brief Kiểm tra người dùng có đang bật chế độ tắt tiếng loa ngoài hay không.
     * @return true nếu loa ngoài đang bị người dùng tắt tiếng.
     * @note An toàn luồng (đọc qua spinlock).
     */
    bool isUserMuted() const;

    /**
     * @brief Thực hiện quy trình tắt nguồn mềm an toàn: dừng ghi/phát MIDI, lưu NVS và kéo PWR_HOLD LOW.
     * @note Hàm không quay lại (giữ vòng lặp vô hạn chờ mạch nguồn ngắt điện hoàn toàn).
     */
    void powerOff();

    /**
     * @brief Cập nhật chu kỳ đo pin ADC, chống nhiễu USB 5V, xét pin yếu, Sleep và Auto Power-Off.
     * @param nowMs Thời điểm hiện tại theo millis().
     * @note Gọi định kỳ mỗi POWER_TASK_PERIOD_MS (100 ms) từ PowerTask (Core 1).
     */
    void update(uint32_t nowMs);

    /**
     * @brief Ghi nhận có tương tác người dùng/MIDI và đánh thức hệ thống ngay nếu đang ở chế độ ngủ.
     * @return true nếu lời gọi này vừa đánh thức hệ thống từ trạng thái idle; false nếu đang thức sẵn.
     * @note Gọi được từ InputTask, UsbTask, BleMidi; đánh thức AudioEngine Core 0 trong < 50 us.
     */
    bool notifyActivity();          // Trả về true nếu vừa đánh thức từ trạng thái idle

    /**
     * @brief Chuyển ngay vào chế độ ngủ Sleep (màn hình đồng hồ chờ khi ngủ, tạm dừng I2S, hạ CPU 80 MHz).
     * @note Bị từ chối nếu hệ thống đang thu/phát MIDI, cập nhật OTA hoặc bật cấp phát Wi-Fi BLE.
     */
    void enterSleep();              // Chuyển ngay vào chế độ ngủ Sleep (hiện Logo + Đồng hồ)

    /**
     * @brief Kiểm tra nhanh trạng thái ngủ Sleep mà không cần khóa spinlock/mutex.
     * @return true nếu thiết bị đang ở chế độ ngủ Sleep.
     * @note Đọc lock-free qua std::atomic (memory_order_acquire) cho InputTask / LedTask.
     */
    bool isIdle() const;            // Đọc nhanh lock-free cho InputTask / LedTask

    /**
     * @brief Cập nhật mức sáng đèn nền LCD mong muốn của người dùng (0..100%).
     * @param pct Phần trăm độ sáng, tự động kẹp vào [0, 100]; khi ngủ đèn nền bị giới hạn theo mức chờ.
     * @note An toàn luồng.
     */
    void setBacklight(uint8_t pct); // Giá trị người dùng; chỉ áp dụng khi không idle

    /**
     * @brief Lấy bản sao nhất quán toàn bộ trạng thái nguồn hiện tại.
     * @return Cấu trúc PowerStatus được sao chép nguyên tử trong spinlock.
     */
    PowerStatus status() const;

    /**
     * @brief Lấy bộ đếm phiên bản trạng thái (tăng mỗi khi PowerStatus thay đổi) để UI tối ưu vẽ lại.
     * @return Số phiên bản đơn điệu tăng dần.
     */
    uint32_t version() const;
};

/// Thể hiện toàn cục duy nhất quản lý nguồn, pin và trạng thái ngủ của đàn.
extern PowerManager Power;
