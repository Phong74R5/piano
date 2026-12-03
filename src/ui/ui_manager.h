#pragma once

#include <stdint.h>
#include "drivers/key_matrix.h"

enum class Screen : uint8_t {
    Play,
    Menu,
    Config
};

class UiManager {
public:
    void begin();
    void postButton(const InputEvent& ev);
    void run(); // Vòng lặp vô hạn của UI Task trên Core 1
};

extern UiManager Ui;
