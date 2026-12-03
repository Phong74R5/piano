#pragma once

#include <stdint.h>
#include "drivers/key_matrix.h"

enum class PlayMode : uint8_t {
    FreePlay = 0,
    Practice = 1,
    Demo = 2
};

enum class AppCmdType : uint8_t {
    SetMode,
    SelectSong,
    Restart,
    TogglePause,
    Panic,
    MidiNoteOn,
    MidiNoteOff
};

struct AppCmd {
    AppCmdType type;
    uint8_t arg;
    uint8_t vel;
};

struct AppSnapshot {
    uint32_t version;
    PlayMode mode;
    uint8_t song;
    uint32_t heldMask;
    uint16_t pos;
    uint16_t total;
    int8_t currentKey;
    int8_t nextKeys[4];
    uint8_t nextCount;
    uint16_t correct;
    uint16_t wrong;
    bool finished;
    bool paused;
    bool started;
    int8_t lastWrongKey;
    uint32_t lastWrongMs;
};

class AppController {
public:
    void begin(PlayMode m, uint8_t song);
    bool postCommand(const AppCmd& cmd); // Không chặn, có thể gọi từ bất kỳ task nào
    void onInput(const InputEvent& ev);  // Chỉ xử lý phím đàn trong Input Task
    void tick(uint32_t nowMs);           // Chạy trong Input Task mỗi 1 ms
    void getSnapshot(AppSnapshot& out) const;
};

extern AppController App;
