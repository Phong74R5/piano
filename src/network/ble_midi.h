/**
 * @file ble_midi.h
 * @brief Giao diện quản lý MIDI không dây theo chuẩn Bluetooth LE MIDI 1.0 (MMA).
 *
 * Vai trò module:
 * - Cung cấp kênh truyền/nhận sự kiện MIDI qua BLE (GATT Server, ngăn xếp NimBLE)
 *   cho đàn piano điện tử ESP32-S3, hoạt động song song với USB-MIDI.
 *
 * Vòng đời bộ nhớ & đồng tồn tại giữa NimBLE và Bluedroid:
 * - Lúc khởi động hệ thống, begin() CHỈ cấp phát mutex điều khiển và hàng đợi TX,
 *   KHÔNG khởi tạo BLE/RF để tiết kiệm SRAM và năng lượng pin.
 * - NimBLE (BLE-MIDI) và Bluedroid (WiFiProv trong BleProvisioning) dùng chung
 *   bộ điều khiển Bluetooth phần cứng nên không thể chạy đồng thời:
 *   + Khi bật BLE-MIDI, setEnabled(true) tự động tắt BleProvisioning trước khi
 *     khởi chạy NimBLE.
 *   + Khi tắt BLE-MIDI, setEnabled(false) giải phóng hoàn toàn ngăn xếp NimBLE
 *     và trả bộ điều khiển BT về trạng thái rảnh để có thể tái sử dụng.
 *
 * Ngữ cảnh FreeRTOS & an toàn đa luồng:
 * - Các hàm truy vấn trạng thái (isEnabled, isConnected) đọc cờ nguyên tử không khóa.
 * - Các hàm gửi MIDI (sendNoteOn, sendNoteOff, sendAllNotesOff) đẩy vào hàng đợi
 *   FreeRTOS không chặn (timeout = 0), an toàn gọi từ InputTask hoặc bộ ghi/phát MIDI.
 * - pollTx() xả hàng đợi TX thành các gói BLE-MIDI GATT Notify, cần được gọi định kỳ
 *   trong UsbTask trên Core 1.
 * - Thao tác bật/tắt ngăn xếp BLE được tuần tự hóa bằng mutex nội bộ.
 */
#pragma once

#include <stdint.h>

/**
 * @brief Bộ quản lý kết nối và truyền nhận gói tin Bluetooth LE MIDI 1.0.
 */
class BleMidiManager {
public:
    /**
     * @brief Khởi tạo tài nguyên RTOS (mutex điều khiển và hàng đợi TX).
     * @note KHÔNG khởi động ngăn xếp BLE hay phần cứng RF lúc boot để tiết kiệm RAM/pin.
     */
    void begin();

    /**
     * @brief Bật hoặc tắt ngăn xếp NimBLE BLE-MIDI.
     *
     * Nếu enable == true và BleProvisioning (Bluedroid) đang hoạt động, hàm sẽ tự động
     * dừng WiFiProv trước khi khởi chạy NimBLE để tránh xung đột bộ điều khiển Bluetooth.
     * Nếu enable == false, toàn bộ kết nối hiện tại sẽ được ngắt và ngăn xếp NimBLE được
     * giải phóng hoàn toàn (deinit).
     *
     * @param enable true để bật quảng bá/nhận kết nối BLE-MIDI, false để tắt và thu hồi RAM.
     * @return true nếu chuyển trạng thái thành công (hoặc đã ở đúng trạng thái yêu cầu),
     *         false nếu không thể lấy mutex điều khiển trong thời gian chờ.
     */
    bool setEnabled(bool enable);

    /**
     * @brief Đảo trạng thái bật/tắt BLE-MIDI hiện tại.
     * @return Trạng thái bật (true) hoặc tắt (false) sau khi thực hiện chuyển đổi.
     */
    bool toggle();

    /**
     * @brief Xóa toàn bộ danh sách thiết bị đã ghép nối (bonding) khỏi lưu trữ NimBLE.
     * @note Chỉ thực thi khi ngăn xếp NimBLE đang ở trạng thái đã khởi tạo.
     */
    void clearBonds();

    /**
     * @brief Kiểm tra BLE-MIDI có đang được bật hay không (đọc nguyên tử, không chặn).
     */
    bool isEnabled() const;

    /**
     * @brief Kiểm tra hiện có ít nhất một thiết bị trung tâm BLE đang kết nối hay không.
     * @note Đọc nguyên tử, an toàn gọi từ bất kỳ task nào (UiTask, InputTask, UsbTask).
     */
    bool isConnected() const;

    /**
     * @brief Đẩy sự kiện MIDI Note On vào hàng đợi phát BLE không chặn.
     * @param midiNote Số nốt MIDI (7-bit: 0..127).
     * @param velocity Lực nhấn phím MIDI (7-bit: 0..127).
     * @note An toàn gọi từ InputTask / MidiRec; tự bỏ qua nếu chưa bật, chưa kết nối hoặc chưa subscribe Notify.
     */
    void sendNoteOn(uint8_t midiNote, uint8_t velocity);

    /**
     * @brief Đẩy sự kiện MIDI Note Off (velocity = 0) vào hàng đợi phát BLE không chặn.
     * @param midiNote Số nốt MIDI (7-bit: 0..127).
     */
    void sendNoteOff(uint8_t midiNote);

    /**
     * @brief Đẩy thông điệp Control Change CC123 (All Notes Off) vào hàng đợi phát BLE không chặn.
     */
    void sendAllNotesOff();

    /**
     * @brief Xả hàng đợi TX sang các gói GATT Notify theo định dạng Bluetooth LE MIDI 1.0.
     * @note Được gọi định kỳ trong UsbTask trên Core 1; giới hạn số gói mỗi lượt để không nghẽn buffer BLE.
     */
    void pollTx();
};

/** @brief Thể hiện toàn cục duy nhất của bộ quản lý BLE-MIDI. */
extern BleMidiManager BleMidi;
