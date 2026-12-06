#pragma once

#include <stdint.h>
#include "core/config.h"

enum class AudioCmdType : uint8_t {
    NoteOn,
    NoteOff,
    AllOff
};

struct AudioCmd {
    AudioCmdType type;
    uint8_t key;
    uint8_t velocity;
};

class AudioEngine {
public:
    bool begin();                                             // Khởi tạo wavetable, I2S DMA và tạo Task trên Core 0
    bool noteOn(uint8_t key, uint8_t velocity = KEY_VELOCITY); // Không chặn (xQueueSend timeout = 0)
    bool noteOff(uint8_t key);
    void allNotesOff();

    void setVolume(uint8_t pct);
    uint8_t activeVoices() const;
    bool isRunning() const;
    uint32_t renderBusyMicros() const;

private:
    static void taskEntry(void* arg);
    void taskLoop();
    void handleCommand(const AudioCmd& cmd);
    void renderBlock(int16_t* out);
};

extern AudioEngine Audio;
