#pragma once

#include <stdint.h>

class LedController {
public:
    void begin();
    void update(uint32_t nowMs);

    void setBrightness(uint8_t pct);
    void setBrightnessCap(uint8_t pct);
    void setEnabled(bool on);

    void keyHeld(uint8_t key, uint32_t color);
    void keyReleased(uint8_t key, uint16_t fadeMs);
    void setTarget(int8_t key, uint32_t color); // -1 = tắt LED hướng dẫn
    void flash(uint8_t key, uint32_t color, uint8_t blinks, uint16_t periodMs);
    void clearAll();
};

extern LedController Leds;
