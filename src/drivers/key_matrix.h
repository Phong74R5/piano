#pragma once

#include <stdint.h>

enum class InputType : uint8_t {
    KeyDown,
    KeyUp,
    ButtonPress,
    ButtonRepeat,
    ButtonRelease
};

struct InputEvent {
    InputType type;
    uint8_t id;      // 0..24 cho phím đàn, 0..4 (UiButton) cho nút UI
    uint32_t timeMs;
};

typedef void (*InputCallback)(const InputEvent& ev);

class KeyMatrix {
public:
    void begin(InputCallback cb);
    void scan(uint32_t nowMs);
    uint32_t keyMask() const;
};

extern KeyMatrix Matrix;
