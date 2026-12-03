#pragma once

#include <stdint.h>

namespace Settings {

// Khởi tạo NVS (Preferences) và nạp các thông số đã lưu
void begin();

// Đọc / ghi thông số vào RAM (thread-safe, không chặn)
uint8_t volume();
void setVolume(uint8_t v);

uint8_t ledBrightness();
void setLedBrightness(uint8_t v);

uint8_t lcdBrightness();
void setLcdBrightness(uint8_t v);

uint16_t tempo();
void setTempo(uint16_t bpm);

uint8_t mode();
void setMode(uint8_t m);

uint8_t song();
void setSong(uint8_t s);

// Đánh dấu cấu hình đã thay đổi để hoãn ghi xuống Flash
void requestSave();

// Chỉ gọi các hàm thao tác Flash (service / saveNow / factoryReset) từ UI task
// hoặc trong setup() trước khi tạo các FreeRTOS task.
void service(uint32_t nowMs, bool audioIdle);
void saveNow();
void factoryReset();

} // namespace Settings
