#pragma once

// ============================================================================
// sd_storage.h — Quản lý thẻ nhớ microSD trên bus FSPI độc lập (Core 1)
// ============================================================================
// Vai trò module:
//   - Đóng gói việc khởi tạo bus SPI chuyên biệt (FSPI: CS=GPIO4, MOSI=GPIO5,
//     SCLK=GPIO6, MISO=GPIO7) cho khe thẻ nhớ microSD định dạng FAT32; hoàn toàn
//     tách rời khỏi màn hình LCD ILI9341 (chạy trên HSPI) nhằm loại trừ xung đột bus.
//   - Hỗ trợ phát hiện cắm nóng (hot-plug) cực nhanh (~1 ms) bằng chuỗi lệnh
//     SPI thô CMD0 + CMD8 ở 400 kHz trước khi gọi SD.begin() ở 20 MHz, tránh
//     hiện tượng treo giao diện ~1 giây khi không gắn thẻ nhớ.
//
// Bối cảnh Task & mô hình khóa (Thread-safety):
//   - Được gọi từ các tác vụ trên Core 1 (setup, MidiRecorder trong InputTask,
//     lệnh console trên UsbTask, giao diện trong UiTask). Không bao giờ gọi từ
//     AudioTask (Core 0) để tránh trễ I/O ảnh hưởng luồng DMA I2S.
//   - Toàn bộ thao tác mount/unmount và truy cập hệ thống tệp SD chia sẻ một
//     FreeRTOS Mutex duy nhất thông qua cặp hàm lock()/unlock().
// ============================================================================

#include <stddef.h>
#include <stdint.h>

/**
 * @brief Lớp quản lý trạng thái kết nối, cắm nóng và khóa độc quyền cho thẻ microSD.
 */
class SdStorage {
public:
    /**
     * @brief Khởi tạo mutex, cấu hình bus FSPI và thử mount thẻ microSD lúc khởi động.
     * @return true nếu phát hiện thẻ hợp lệ và mount FAT32 thành công ở 20 MHz.
     * @note Không chặn lâu khi thiếu thẻ nhờ bước probe nhanh CMD0+CMD8 (~1 ms).
     */
    bool begin();

    /**
     * @brief Đảm bảo thẻ microSD đang sẵn sàng; tự động remount nếu thẻ mới được cắm nóng.
     * @return true nếu thẻ đang mount hợp lệ sau khi kiểm tra/mount lại.
     * @note Hàm tự lấy và nhả mutex nội bộ (timeout 500 ms); không gọi khi đang giữ lock().
     */
    bool ensureMounted();

    /** @brief Kiểm tra cờ trạng thái thẻ microSD đã mount hay chưa (không tạo giao dịch SPI). */
    bool available() const;

    /** @brief Trả về tổng dung lượng vật lý của thẻ nhớ (byte), hoặc 0 nếu chưa mount. */
    uint64_t capacityBytes() const;

    /** @brief Trả về dung lượng đã sử dụng trên phân vùng FAT32 (byte), hoặc 0 nếu chưa mount. */
    uint64_t usedBytes() const;

    /**
     * @brief Chiếm mutex độc quyền trước khi thực hiện mọi thao tác đọc/ghi trên đối tượng SD.
     * @param timeoutMs Thời gian chờ tối đa tính bằng mili giây (mặc định 500 ms).
     * @return true nếu chiếm khóa thành công; false nếu quá hạn hoặc chưa thể tạo mutex.
     */
    bool lock(uint32_t timeoutMs = 500);

    /** @brief Nhả mutex độc quyền sau khi hoàn tất thao tác với thẻ microSD. */
    void unlock();
};

extern SdStorage SdCard;
