/**
 * @file usb_manager.h
 * @brief Bộ quản lý giao tiếp USB Native Composite (USB-MIDI 1.0 + USB-CDC) và dòng lệnh CLI.
 *
 * Giao diện phần cứng:
 * - Ngoại vi USB OTG tích hợp trên ESP32-S3 (GPIO19 D- / GPIO20 D+), chạy chồng giao thức TinyUSB
 *   khi biên dịch với ARDUINO_USB_MODE == 0 để công bố đồng thời thiết bị USB-MIDI và cổng nối tiếp USB-CDC.
 * - Phục vụ song song dòng lệnh chẩn đoán/điều khiển CLI trên cả UART0 (Serial) lẫn Native USB-CDC.
 * - Đóng vai trò điểm phát sự kiện MIDI thống nhất: mọi lệnh sendNoteOn/Off/AllNotesOff đều được
 *   chuyển tiếp đồng thời tới BLE-MIDI không dây và hàng đợi phát USB-MIDI.
 *
 * Ngữ cảnh FreeRTOS & An toàn luồng:
 * - begin() và startTask() gọi một lần trong setup().
 * - UsbTask chạy tuần hoàn trên Core 1 (chu kỳ 2 ms, ưu tiên USB_TASK_PRIO = 4, cao hơn LedTask & UiTask)
 *   để đảm bảo độ trễ MIDI thấp và không rớt gói khi LCD đang vẽ.
 * - Các hàm sendNoteOn(), sendNoteOff(), sendAllNotesOff() sử dụng hàng đợi FreeRTOS không chặn
 *   (xQueueSend với timeout = 0), an toàn gọi từ InputTask hoặc AppController.
 */
#pragma once

#include <stddef.h>
#include <stdint.h>

class Stream;

/**
 * @brief Lớp quản lý thiết bị TinyUSB Composite (USB-MIDI + USB-CDC), định tuyến MIDI và CLI.
 */
class UsbManager {
public:
    /**
     * @brief Tạo hàng đợi phát USB-MIDI, đăng ký descriptor Composite TinyUSB (MIDI + CDC) và khởi chạy USB.
     * @note Gọi một lần trong setup() sau NetOta.begin() (cần deviceId làm chuỗi USB Serial Number).
     */
    void begin(); // Khởi tạo Composite TinyUSB (USB-MIDI + USB-CDC)

    /**
     * @brief Khởi tạo FreeRTOS task UsbTask trên Core 1 để xử lý USB-MIDI, BLE-MIDI poll và CLI.
     */
    void startTask();

    /**
     * @brief Gửi thông điệp MIDI Note On ra đồng thời BLE-MIDI và hàng đợi phát USB-MIDI.
     * @param midiNote Số nốt MIDI chuẩn 7-bit (0..127, VD: 60 = C4).
     * @param velocity Cường độ nhấn phím 7-bit (1..127).
     * @note Không chặn (non-blocking), an toàn gọi từ InputTask / AppController.
     */
    void sendNoteOn(uint8_t midiNote, uint8_t velocity);

    /**
     * @brief Gửi thông điệp MIDI Note Off ra đồng thời BLE-MIDI và hàng đợi phát USB-MIDI.
     * @param midiNote Số nốt MIDI chuẩn 7-bit (0..127).
     * @note Không chặn (non-blocking), an toàn gọi từ InputTask / AppController.
     */
    void sendNoteOff(uint8_t midiNote);

    /**
     * @brief Gửi thông điệp Control Change CC 123 (All Notes Off) ra đồng thời BLE-MIDI và USB-MIDI.
     * @note Không chặn (non-blocking), dùng khi đổi chế độ hoặc kích hoạt Panic tắt toàn bộ nốt.
     */
    void sendAllNotesOff();

    /**
     * @brief Kiểm tra cổng USB Type-C đã kết nối và hoàn tất nhận dạng (enumerate) với máy chủ Host chưa.
     * @return true nếu TinyUSB đã mounted; false nếu chưa cắm cáp hoặc tắt TinyUSB.
     */
    bool isMounted() const; // True khi cổng USB Type-C đã kết nối & nhận dạng với PC/Host

private:
    /// Điểm vào tĩnh cho xTaskCreatePinnedToCore, chuyển tiếp sang taskLoop().
    static void taskEntry(void* arg);

    /// Vòng lặp chính của UsbTask (chu kỳ 2 ms): xả MIDI TX, poll BLE, đọc MIDI RX và đọc CLI.
    void taskLoop();

    /// Đọc và lọc các gói USB-MIDI 4-byte gửi từ máy tính/DAW vào hàng đợi lệnh của AppController.
    void processInboundMidi();

    /// Đọc ký tự không chặn từ luồng Stream (UART0 hoặc USB-CDC), gom theo dòng tới CR/LF rồi thực thi.
    void processCliStream(Stream& io, char* buf, size_t& len, size_t cap);

    /// Phân tích cú pháp và thực thi một dòng lệnh CLI chẩn đoán/cấu hình.
    void executeCliCommand(Stream& io, char* line);
};

/// Thể hiện toàn cục duy nhất quản lý USB Composite (MIDI + CDC) và CLI.
extern UsbManager Usb;
