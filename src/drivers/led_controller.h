/**
 * @file led_controller.h
 * @brief Bộ điều khiển dải 37 LED địa chỉ WS2812D-F5 gắn theo từng phím đàn (C3..C6).
 *
 * Giao diện phần cứng:
 * - Tín hiệu dữ liệu đơn dây 800 kHz (chuẩn màu GRB) xuất ra chân PIN_LED_DATA (GPIO16),
 *   đi qua IC đệm dịch mức 3.3V -> 5V (74AHCT1G125), điều khiển bằng ngoại vi RMT thông qua
 *   thư viện Adafruit_NeoPixel.
 * - Hỗ trợ hòa trộn 3 lớp hiệu ứng ưu tiên: Lớp 1 Target (nhịp thở dẫn đường), Lớp 2 Held/Fade
 *   (sáng khi nhấn giữ và mờ dần tuyến tính khi nhả), Lớp 3 Flash (nhấp nháy cảnh báo ưu tiên cao nhất).
 *
 * Ngữ cảnh FreeRTOS & An toàn luồng:
 * - update() chỉ chạy trong LedTask (Core 1, 50 FPS khi hoạt động / 10 FPS khi ngủ Sleep).
 * - Tất cả các hàm thiết lập trạng thái (setBrightness, keyHeld, setTarget, flash, ...) đều
 *   ngắn gọn, không chặn và được bảo vệ bằng spinlock portMUX_TYPE nên có thể gọi an toàn từ
 *   InputTask, UiTask, PowerTask hoặc AppController.
 */
#pragma once

#include <stdint.h>

/**
 * @brief Lớp quản lý trạng thái và kết xuất khung hình cho dải 37 LED WS2812D-F5.
 */
class LedController {
public:
    /**
     * @brief Khởi tạo trạng thái mặc định và đẩy khung hình tắt (toàn bộ LED = 0) ra phần cứng.
     * @note Gọi một lần trong setup() trước khi khởi chạy LedTask.
     */
    void begin();

    /**
     * @brief Kết xuất một khung hình LED hoàn chỉnh (hòa trộn 3 lớp + gamma) và phát qua RMT.
     * @param nowMs Thời điểm hiện tại theo millis().
     * @note Chỉ gọi từ LedTask (Core 1). Nếu LED đang tắt, chỉ phát lệnh clear() đúng một lần.
     */
    void update(uint32_t nowMs);

    /**
     * @brief Đặt độ sáng mong muốn của người dùng (0..100%).
     * @param pct Phần trăm độ sáng, tự động kẹp vào đoạn [0, 100].
     * @note An toàn luồng, không chặn.
     */
    void setBrightness(uint8_t pct);

    /**
     * @brief Đặt giới hạn trần độ sáng phần mềm (0..100%), dùng khi pin yếu để giảm tải dòng 5V.
     * @param pct Phần trăm trần độ sáng, độ sáng hiệu dụng là min(brightnessPct, capPct).
     * @note An toàn luồng, không chặn.
     */
    void setBrightnessCap(uint8_t pct);

    /**
     * @brief Bật hoặc tắt toàn bộ đầu ra dải LED (ví dụ tắt hoàn toàn khi vào chế độ ngủ Sleep).
     * @param on true để cho phép hiển thị, false để tắt toàn bộ LED.
     * @note An toàn luồng, không chặn.
     */
    void setEnabled(bool on);

    /**
     * @brief Đánh dấu phím đang được nhấn giữ với màu RGB chỉ định (Lớp 2 - mức sáng 100%).
     * @param key Chỉ số phím đàn 0..NUM_LEDS-1 (bỏ qua nếu vượt phạm vi).
     * @param color Mã màu 24-bit 0xRRGGBB.
     * @note An toàn luồng, không chặn.
     */
    void keyHeld(uint8_t key, uint32_t color);

    /**
     * @brief Chuyển phím sang pha mờ dần tuyến tính sau khi nhả phím (Lớp 2).
     * @param key Chỉ số phím đàn 0..NUM_LEDS-1 (bỏ qua nếu vượt phạm vi).
     * @param fadeMs Thời gian mờ dần tính bằng ms (0 = tắt ngay lập tức).
     * @note An toàn luồng, không chặn.
     */
    void keyReleased(uint8_t key, uint16_t fadeMs);

    /**
     * @brief Thiết lập phím mục tiêu hướng dẫn có hiệu ứng nhịp thở (Lớp 1, chế độ luyện tập).
     * @param key Chỉ số phím mục tiêu 0..NUM_LEDS-1; truyền -1 (hoặc ngoài phạm vi) để tắt LED hướng dẫn.
     * @param color Mã màu 24-bit 0xRRGGBB.
     * @note An toàn luồng, không chặn.
     */
    void setTarget(int8_t key, uint32_t color); // -1 = tắt LED hướng dẫn

    /**
     * @brief Kích hoạt hiệu ứng nhấp nháy cảnh báo ưu tiên cao nhất trên một phím (Lớp 3).
     * @param key Chỉ số phím đàn 0..NUM_LEDS-1.
     * @param color Mã màu 24-bit 0xRRGGBB (ví dụ đỏ báo bấm sai).
     * @param blinks Số chu kỳ nhấp nháy (bỏ qua nếu bằng 0).
     * @param periodMs Độ dài một chu kỳ nháy tính bằng ms (mặc định 100 ms nếu truyền 0; duty 50%).
     * @note An toàn luồng, không chặn.
     */
    void flash(uint8_t key, uint32_t color, uint8_t blinks, uint16_t periodMs);

    /**
     * @brief Xóa sạch toàn bộ trạng thái phím giữ, mờ dần, nhấp nháy và phím mục tiêu.
     * @note Giữ nguyên cấu hình độ sáng, trần độ sáng và cờ enabled. An toàn luồng, không chặn.
     */
    void clearAll();
};

/// Thể hiện toàn cục duy nhất điều khiển dải 37 LED WS2812D-F5.
extern LedController Leds;
