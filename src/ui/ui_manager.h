#pragma once

// ============================================================================
// QUẢN LÝ GIAO DIỆN LCD TFT 2.4" ILI9341 (320x240 NGANG — CHẠY TRÊN CORE 1)
// - Điều phối toàn bộ màn hình hiển thị: Chơi đàn, Thư viện bài/chế độ,
//   Control Center cài đặt, Giám sát hệ thống, Cài đặt Wi-Fi QR, Thông tin
//   thiết bị & màn hình ngủ tiết kiệm pin (Logo Piano + Đồng hồ lớn).
// - Nhận sự kiện nút bấm bất đồng bộ qua hàng đợi FreeRTOS (postButton) và
//   thông báo nổi từ mọi task khác một cách an toàn luồng (notify).
// ============================================================================

#include <stdint.h>
#include "drivers/key_matrix.h"

// Danh sách các màn hình chính của hệ thống giao diện
enum class Screen : uint8_t {
    Play,      // Màn hình chơi đàn chính (Free Play / Practice / Demo)
    Menu,      // Thư viện chọn chế độ chơi, bài hát mẫu và bản thu microSD
    Config,    // Control Center 1 cột dọc chứa toàn bộ cài đặt âm thanh/hệ thống
    Monitor,   // Màn hình giám sát tải CPU 2 nhân, DSP, RAM và Stack từng task
    WifiProv,  // Màn hình cấu hình Wi-Fi qua BLE Provisioning kèm mã QR
    About      // Màn hình thông tin phần cứng/firmware và khôi phục cài đặt gốc
};

// Phân loại mức độ trực quan cho banner thông báo trượt từ đỉnh màn hình
enum class UiToastKind : uint8_t {
    Info = 0,    // Thông tin chung (màu xanh dương)
    Success = 1, // Thao tác thành công (màu xanh lá)
    Warn = 2,    // Cảnh báo người dùng (màu cam)
    Error = 3    // Lỗi hoặc từ chối thao tác (màu đỏ)
};

class UiManager {
public:
    // Khởi tạo TFT ILI9341, cấp phát sprite 16-bit dùng chung (320x54), đăng ký
    // FreeRTOS tick hook đo CPU 2 nhân và vẽ màn hình khởi động (Logo + thanh tiến trình)
    void begin();

    // Cập nhật thanh tiến trình khởi động (0..100%) — chỉ gọi trong setup() trước khi UiTask chạy
    void bootProgress(uint8_t pct, const char* msg);

    // Đẩy sự kiện nút bấm UI vào hàng đợi không chặn (gọi được từ InputTask hoặc CLI)
    void postButton(const InputEvent& ev);

    // Hiển thị banner thông báo nổi ở đỉnh màn hình (an toàn gọi từ mọi task/core).
    // Nếu rejectShake = true, phần tử đang chọn sẽ rung ngang cảnh báo từ chối thao tác.
    void notify(const char* title, const char* msg, UiToastKind kind = UiToastKind::Info, bool rejectShake = false);

    // Vòng lặp chính vô hạn của UiTask trên Core 1 (vẽ khung hình, xử lý nút, animation, Sleep)
    void run();
};

extern UiManager Ui;
