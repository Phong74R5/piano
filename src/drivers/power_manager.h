#pragma once

#include <stdint.h>

struct PowerStatus {
    float batteryV;
    uint8_t percent;
    bool batteryPresent;
    bool onAdapter;
    bool lowBattery;
    bool idle;
    bool ampOn;
};

class PowerManager {
public:
    void begin();
    void setAmpEnabled(bool on);
    void powerOff();
    void update(uint32_t nowMs);
    bool notifyActivity();          // Trả về true nếu vừa đánh thức từ trạng thái idle
    void setBacklight(uint8_t pct); // Giá trị người dùng; chỉ áp dụng khi không idle
    PowerStatus status() const;
    uint32_t version() const;
};

extern PowerManager Power;
