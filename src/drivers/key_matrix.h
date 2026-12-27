/**
 * @file key_matrix.h
 * @brief Driver quét ma trận 37 phím đàn (C3..C6) và 5 nút điều khiển giao diện người dùng.
 *
 * Giao diện phần cứng:
 * - IC mở rộng GPIO I2C PCF8575 (địa chỉ 0x20) chia sẻ bus I2C0 (GPIO21 SDA / GPIO47 SCL) với RTC,
 *   tổ chức thành ma trận 6 hàng (P00..P05) x 7 cột (P10..P16) phục vụ 37 phím đàn và 4 nút UI
 *   (BTN_MENU, BTN_UP, BTN_DOWN, BTN_SEL) tại hàng 5.
 * - Nút nguồn/cấu hình (BTN_CONFIG) nối trực tiếp vào GPIO2 (active-LOW), hỗ trợ giữ 2 giây để
 *   kích hoạt tắt nguồn mềm ngay cả khi bus I2C gặp sự cố.
 *
 * Ngữ cảnh FreeRTOS & An toàn luồng:
 * - begin() gọi một lần trong setup(); scan() chạy định kỳ trong InputTask (Core 1).
 * - Truy cập bus I2C0 được đồng bộ bằng mutex Rtc.lockBus() / Rtc.unlockBus().
 * - Trạng thái bitmask phím (keyMask()) đọc/ghi nguyên tử qua spinlock portMUX_TYPE, an toàn
 *   gọi từ mọi task (UiTask, AppController, v.v.).
 */
#pragma once

#include <stdint.h>

/**
 * @brief Phân loại các sự kiện đầu vào sinh ra sau bước chống dội (debounce).
 */
enum class InputType : uint8_t {
    KeyDown,       ///< Phím đàn vừa được nhấn xuống ổn định
    KeyUp,         ///< Phím đàn vừa được nhả ra ổn định
    ButtonPress,   ///< Nút điều khiển UI vừa được nhấn xuống ổn định
    ButtonRepeat,  ///< Sự kiện lặp tự động (auto-repeat) khi giữ nút BTN_UP hoặc BTN_DOWN
    ButtonRelease  ///< Nút điều khiển UI vừa được nhả ra ổn định
};

/**
 * @brief Cấu trúc dữ liệu mô tả một sự kiện phím đàn hoặc nút điều khiển UI.
 */
struct InputEvent {
    InputType type;  ///< Loại sự kiện đầu vào
    uint8_t id;      ///< 0..36 (0..NUM_PIANO_KEYS-1) cho 37 phím đàn C3..C6; 0..4 (UiButton) cho 5 nút UI
    uint32_t timeMs; ///< Dấu thời gian hệ thống (millis()) tại thời điểm xác nhận sự kiện
};

/**
 * @brief Hàm callback nhận sự kiện đầu vào, được gọi đồng bộ trong ngữ cảnh InputTask (Core 1).
 * @param ev Sự kiện phím hoặc nút vừa phát sinh.
 */
typedef void (*InputCallback)(const InputEvent& ev);

/**
 * @brief Lớp quản lý quét ma trận phím PCF8575, chống dội, lặp nút và phát hiện giữ tắt nguồn.
 */
class KeyMatrix {
public:
    /**
     * @brief Khởi tạo phần cứng quét phím, đặt trạng thái ban đầu và đăng ký callback.
     * @param cb Con trỏ hàm callback xử lý sự kiện (có thể NULL nếu chỉ đọc qua keyMask()).
     * @note Gọi một lần trong setup() sau khi Rtc.begin() đã khởi tạo bus I2C0.
     */
    void begin(InputCallback cb);

    /**
     * @brief Quét toàn bộ ma trận phím + nút nguồn, thực hiện chống dội và phát sinh sự kiện.
     * @param nowMs Thời điểm hiện tại theo millis().
     * @note Gọi định kỳ từ InputTask (Core 1); khóa bus I2C0 tối đa 10 ms cho mỗi chu kỳ quét.
     */
    void scan(uint32_t nowMs);

    /**
     * @brief Đọc mặt nạ bit 64-bit biểu diễn các phím đàn đang được giữ (bit k = 1 nếu phím k đang nhấn).
     * @return Bitmask 37 bit thấp tương ứng 37 phím đàn C3..C6.
     * @note An toàn luồng (đọc nguyên tử qua spinlock), không chặn bus I2C.
     */
    uint64_t keyMask() const;
};

/// Thể hiện toàn cục duy nhất quản lý bàn phím và các nút bấm vật lý.
extern KeyMatrix Matrix;
