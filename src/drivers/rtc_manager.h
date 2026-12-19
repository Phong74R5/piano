#pragma once

#include <stdint.h>

struct RtcDateTime {
    uint16_t year;      // VD: 2026
    uint8_t month;      // 1..12
    uint8_t day;        // 1..31
    uint8_t hour;       // 0..23
    uint8_t minute;     // 0..59
    uint8_t second;     // 0..59
    uint8_t dayOfWeek;  // 1=Chu Nhat .. 7=Thu Bay
};

class RtcManager {
public:
    bool begin();
    void update(uint32_t nowMs); // Gọi định kỳ từ PowerTask (Core 1)

    void getNow(RtcDateTime& out) const;        // Không chặn (< 2 us), đọc từ system time
    bool setDateTime(const RtcDateTime& dt);    // Cập nhật system time + ghi xuống DS3231 nếu có

    bool isHardwarePresent() const;
    float temperatureC() const;
    bool temperatureRaw(uint8_t& msb, uint8_t& lsb) const;
    bool temperatureValid() const;

    // Shared I2C bus also serves the three keyboard expanders.
    bool lockBus(uint32_t timeoutMs = 20);
    void unlockBus();

private:
    bool probeHardware();
    bool readHwDateTime(RtcDateTime& out, bool& osfFlag);
    bool writeHwDateTime(const RtcDateTime& dt);
    bool readHwTemp(float& outC, uint8_t& msb, uint8_t& lsb);
    void applyToSystemClock(const RtcDateTime& dt);
};

extern RtcManager Rtc;
