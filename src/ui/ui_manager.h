#pragma once

#include <stdint.h>
#include "drivers/key_matrix.h"

enum class Screen : uint8_t {
    Play,
    Menu,
    Config,
    Monitor
};

class UiManager {
public:
    void begin();   // Khởi tạo LCD + vẽ màn hình boot (logo piano + thanh tiến trình)
    void bootProgress(uint8_t pct, const char* msg); // Cập nhật thanh loading (chỉ gọi trước khi UiTask chạy)
    void postButton(const InputEvent& ev);
    void run(); // Vòng lặp vô hạn của UI Task trên Core 1
};

extern UiManager Ui;
