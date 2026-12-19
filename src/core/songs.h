#pragma once

#include <stdint.h>
#include "core/config.h"

// ============================================================================
// ĐỊNH NGHĨA NỐT NHẠC TRONG PHẠM VI 25 PHÍM (C4 ĐẾN C6)
// Dùng tiền tố N_ để tránh xung đột với macro/hằng số A4, B4... của Arduino.
// ============================================================================
enum : uint8_t {
    N_C4 = 0, N_CS4, N_D4, N_DS4, N_E4, N_F4, N_FS4, N_G4, N_GS4, N_A4, N_AS4, N_B4,
    N_C5,     N_CS5, N_D5, N_DS5, N_E5, N_F5, N_FS5, N_G5, N_GS5, N_A5, N_AS5, N_B5,
    N_C6, N_CS6, N_D6, N_DS6, N_E6, N_F6, N_FS6, N_G6, N_GS6, N_A6, N_AS6, N_B6,
    N_C7,
    N_REST = 0xFF
};

// Trường độ nốt tính theo đơn vị nốt móc kép (1/16)
enum : uint8_t {
    L16 = 1,  // Móc kép (1/16)
    L8  = 2,  // Móc đơn (1/8)
    L8D = 3,  // Móc đơn chấm dôi
    L4  = 4,  // Nốt đen (1/4)
    L4D = 6,  // Nốt đen chấm dôi
    L2  = 8,  // Nốt trắng (1/2)
    L2D = 12, // Nốt trắng chấm dôi
    L1  = 16  // Nốt tròn (1/1)
};

struct SongNote {
    uint8_t key; // N_C4..N_C6 hoặc N_REST
    uint8_t len; // Trường độ (L16..L1)
};

struct Song {
    const char* title;      // Tên đầy đủ (ASCII không dấu cho LCD)
    const char* shortTitle; // Tên rút gọn cho màn hình Play
    const SongNote* notes;
    uint16_t count;
};

#define SONG_LEN(a) ((uint16_t)(sizeof(a) / sizeof((a)[0])))

// Trả về tên nốt nhạc ("C4", "C#4", ... "C6") hoặc "--" nếu ngoài dải
inline const char* keyName(uint8_t k) {
    static const char* const NAMES[NUM_PIANO_KEYS] = {
        "C4", "C#4", "D4", "D#4", "E4", "F4", "F#4", "G4", "G#4", "A4", "A#4", "B4",
        "C5", "C#5", "D5", "D#5", "E5", "F5", "F#5", "G5", "G#5", "A5", "A#5", "B5",
        "C6", "C#6", "D6", "D#6", "E6", "F6", "F#6", "G6", "G#6", "A6", "A#6", "B6", "C7"
    };
    return (k < NUM_PIANO_KEYS) ? NAMES[k] : "--";
}

// ============================================================================
// DANH SÁCH BÀI TEST MẪU
// ============================================================================

// 1. Twinkle Twinkle Little Star (Giọng C trưởng)
static const SongNote SONG_TWINKLE[] = {
    {N_C4, L4}, {N_C4, L4}, {N_G4, L4}, {N_G4, L4}, {N_A4, L4}, {N_A4, L4}, {N_G4, L2},
    {N_F4, L4}, {N_F4, L4}, {N_E4, L4}, {N_E4, L4}, {N_D4, L4}, {N_D4, L4}, {N_C4, L2},
    {N_G4, L4}, {N_G4, L4}, {N_F4, L4}, {N_F4, L4}, {N_E4, L4}, {N_E4, L4}, {N_D4, L2},
    {N_G4, L4}, {N_G4, L4}, {N_F4, L4}, {N_F4, L4}, {N_E4, L4}, {N_E4, L4}, {N_D4, L2},
    {N_C4, L4}, {N_C4, L4}, {N_G4, L4}, {N_G4, L4}, {N_A4, L4}, {N_A4, L4}, {N_G4, L2},
    {N_F4, L4}, {N_F4, L4}, {N_E4, L4}, {N_E4, L4}, {N_D4, L4}, {N_D4, L4}, {N_C4, L2}
};

// 2. Happy Birthday (Nhịp 3/4)
static const SongNote SONG_HAPPY_BDAY[] = {
    {N_G4, L8D}, {N_G4, L16}, {N_A4, L4}, {N_G4, L4}, {N_C5, L4}, {N_B4, L2},
    {N_G4, L8D}, {N_G4, L16}, {N_A4, L4}, {N_G4, L4}, {N_D5, L4}, {N_C5, L2},
    {N_G4, L8D}, {N_G4, L16}, {N_G5, L4}, {N_E5, L4}, {N_C5, L4}, {N_B4, L4}, {N_A4, L4},
    {N_F5, L8D}, {N_F5, L16}, {N_E5, L4}, {N_C5, L4}, {N_D5, L4}, {N_C5, L2D}
};

// 3. Ode to Joy (Giọng G trưởng)
static const SongNote SONG_ODE_TO_JOY[] = {
    {N_B4, L4},  {N_B4, L4},  {N_C5, L4},  {N_D5, L4},
    {N_D5, L4},  {N_C5, L4},  {N_B4, L4},  {N_A4, L4},
    {N_G4, L4},  {N_G4, L4},  {N_A4, L4},  {N_B4, L4},
    {N_B4, L4D}, {N_A4, L8},  {N_A4, L2},

    {N_B4, L4},  {N_B4, L4},  {N_C5, L4},  {N_D5, L4},
    {N_D5, L4},  {N_C5, L4},  {N_B4, L4},  {N_A4, L4},
    {N_G4, L4},  {N_G4, L4},  {N_A4, L4},  {N_B4, L4},
    {N_A4, L4D}, {N_G4, L8},  {N_G4, L2},

    {N_A4, L4},  {N_A4, L4},  {N_B4, L4},  {N_G4, L4},
    {N_A4, L4},  {N_B4, L8},  {N_C5, L8},  {N_B4, L4},  {N_G4, L4},
    {N_A4, L4},  {N_B4, L8},  {N_C5, L8},  {N_B4, L4},  {N_A4, L4},
    {N_G4, L4},  {N_A4, L4},  {N_D4, L2},

    {N_B4, L4},  {N_B4, L4},  {N_C5, L4},  {N_D5, L4},
    {N_D5, L4},  {N_C5, L4},  {N_B4, L4},  {N_A4, L4},
    {N_G4, L4},  {N_G4, L4},  {N_A4, L4},  {N_B4, L4},
    {N_A4, L4D}, {N_G4, L8},  {N_G4, L2}
};

// Bảng tổng hợp các bài hát (thêm bài mới tại đây)
static const Song SONGS[] = {
    {"Twinkle Twinkle Little Star", "Twinkle Star", SONG_TWINKLE,    SONG_LEN(SONG_TWINKLE)},
    {"Happy Birthday",              "Happy Bday",   SONG_HAPPY_BDAY, SONG_LEN(SONG_HAPPY_BDAY)},
    {"Ode to Joy",                  "Ode to Joy",   SONG_ODE_TO_JOY, SONG_LEN(SONG_ODE_TO_JOY)}
};

static const uint8_t SONG_COUNT = (uint8_t)(sizeof(SONGS) / sizeof(SONGS[0]));
