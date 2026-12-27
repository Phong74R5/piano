/**
 * @file songs.h
 * @brief Bảng mã nốt nhạc 37 phím (C3..C6), bảng trường độ và kho bài hát mẫu cài sẵn.
 *
 * Vai trò chính:
 * - Cung cấp hằng số chỉ số phím (0..36 tương ứng C3..C6, 0xFF = dấu lặng) và trường độ
 *   nốt nhạc dùng chung cho chế độ Practice (tập đàn theo đèn) và Demo (tự phát theo BPM).
 * - Lưu trữ dữ liệu bài hát mẫu ở dạng bảng hằng (static const trong Flash RODATA), không
 *   tiêu tốn bộ nhớ heap/RAM động.
 *
 * Ngữ cảnh sử dụng & Thread-safety:
 * - Toàn bộ dữ liệu là hằng số chỉ đọc (immutable) và hàm keyName() không giữ trạng thái
 *   biến thiên -> an toàn tuyệt đối khi đọc đồng thời từ InputTask, UiTask và Settings.
 */

#pragma once

#include <stdint.h>
#include "core/config.h"

// ============================================================================
// 1. ĐỊNH NGHĨA CHỈ SỐ PHÍM TRONG PHẠM VI 37 PHÍM (C3 ĐẾN C6)
//    Chỉ số k (0..36) ánh xạ sang mã nốt MIDI gốc: midiNote = MIDI_NOTE_BASE + k (48..84).
//    Dùng tiền tố N_ để tránh xung đột với macro chân analog/hằng số A4, B4... của Arduino.
// ============================================================================
enum : uint8_t {
    N_C3 = 0, N_CS3, N_D3, N_DS3, N_E3, N_F3, N_FS3, N_G3, N_GS3, N_A3, N_AS3, N_B3, // Quãng tám 3 (MIDI 48..59)
    N_C4,     N_CS4, N_D4, N_DS4, N_E4, N_F4, N_FS4, N_G4, N_GS4, N_A4, N_AS4, N_B4, // Quãng tám 4 - Đô giữa (MIDI 60..71)
    N_C5,     N_CS5, N_D5, N_DS5, N_E5, N_F5, N_FS5, N_G5, N_GS5, N_A5, N_AS5, N_B5, // Quãng tám 5 (MIDI 72..83)
    N_C6,                                                                             // Nốt cao nhất trên bàn phím (MIDI 84)
    N_REST = 0xFF                                                                     // Dấu lặng (không phát tiếng, vẫn chiếm thời lượng ở Demo)
};

// ============================================================================
// 2. BẢNG TRƯỜNG ĐỘ NỐT (ĐƠN VỊ: NỐT MÓC KÉP = 1/16)
//    Trong AppController::tickDemo(), thời lượng mili-giây được tính theo BPM hiện tại:
//      durMs = (len * 60000) / (bpm * 4)
//    (vì 1 phách nốt đen L4 = 4 đơn vị 1/16, có độ dài 60000 / bpm ms).
// ============================================================================
enum : uint8_t {
    L16 = 1,  // Móc kép (1/16) — 1/4 phách
    L8  = 2,  // Móc đơn (1/8)  — 1/2 phách
    L8D = 3,  // Móc đơn chấm dôi (3/16) — 3/4 phách
    L4  = 4,  // Nốt đen (1/4)  — 1 phách
    L4D = 6,  // Nốt đen chấm dôi (3/8) — 1.5 phách
    L2  = 8,  // Nốt trắng (1/2) — 2 phách
    L2D = 12, // Nốt trắng chấm dôi (3/4) — 3 phách
    L1  = 16  // Nốt tròn (1/1) — 4 phách
};

// ============================================================================
// 3. CẤU TRÚC DỮ LIỆU BÀI HÁT & HÀM TRA CỨU TÊN NỐT
// ============================================================================

/**
 * @brief Một bước nốt đơn trong bản nhạc (2 byte gọn nhẹ).
 */
struct SongNote {
    uint8_t key; // Chỉ số phím N_C3..N_C6 (0..36) hoặc N_REST (0xFF) cho dấu lặng
    uint8_t len; // Trường độ tính theo bội số 1/16 (L16..L1)
};

/**
 * @brief Siêu dữ liệu mô tả một bài hát mẫu cài sẵn trong Flash.
 */
struct Song {
    const char* title;      // Tên đầy đủ (ASCII không dấu dùng cho danh sách chọn bài trên LCD)
    const char* shortTitle; // Tên rút gọn vừa khung tiêu đề màn hình Play
    const SongNote* notes;  // Con trỏ tới mảng nốt nhạc cố định
    uint16_t count;         // Tổng số phần tử trong mảng notes (bao gồm cả dấu lặng N_REST)
};

/// Tính số phần tử của mảng bài hát tĩnh tại thời điểm biên dịch.
#define SONG_LEN(a) ((uint16_t)(sizeof(a) / sizeof((a)[0])))

/**
 * @brief Trả về chuỗi tên nốt nhạc chuẩn quốc tế ("C3", "C#3", ..., "C6").
 *
 * @param k Chỉ số phím vật lý (0..NUM_PIANO_KEYS-1).
 * @return Chuỗi hằng ký hiệu nốt, hoặc "--" nếu k nằm ngoài phạm vi 37 phím (ví dụ N_REST).
 */
inline const char* keyName(uint8_t k) {
    static const char* const NAMES[NUM_PIANO_KEYS] = {
        "C3", "C#3", "D3", "D#3", "E3", "F3", "F#3", "G3", "G#3", "A3", "A#3", "B3",
        "C4", "C#4", "D4", "D#4", "E4", "F4", "F#4", "G4", "G#4", "A4", "A#4", "B4",
        "C5", "C#5", "D5", "D#5", "E5", "F5", "F#5", "G5", "G#5", "A5", "A#5", "B5", "C6"
    };
    return (k < NUM_PIANO_KEYS) ? NAMES[k] : "--";
}

// ============================================================================
// 4. DANH SÁCH BÀI HÁT MẪU CÀI SẴN (BUILT-IN SONGS)
// ============================================================================

// Bài 1: Twinkle Twinkle Little Star (Giọng Đô trưởng / C Major, nhịp 4/4)
static const SongNote SONG_TWINKLE[] = {
    {N_C4, L4}, {N_C4, L4}, {N_G4, L4}, {N_G4, L4}, {N_A4, L4}, {N_A4, L4}, {N_G4, L2},
    {N_F4, L4}, {N_F4, L4}, {N_E4, L4}, {N_E4, L4}, {N_D4, L4}, {N_D4, L4}, {N_C4, L2},
    {N_G4, L4}, {N_G4, L4}, {N_F4, L4}, {N_F4, L4}, {N_E4, L4}, {N_E4, L4}, {N_D4, L2},
    {N_G4, L4}, {N_G4, L4}, {N_F4, L4}, {N_F4, L4}, {N_E4, L4}, {N_E4, L4}, {N_D4, L2},
    {N_C4, L4}, {N_C4, L4}, {N_G4, L4}, {N_G4, L4}, {N_A4, L4}, {N_A4, L4}, {N_G4, L2},
    {N_F4, L4}, {N_F4, L4}, {N_E4, L4}, {N_E4, L4}, {N_D4, L4}, {N_D4, L4}, {N_C4, L2}
};

// Bài 2: Happy Birthday (Giọng Đô trưởng / C Major, nhịp 3/4 với tiết tấu móc đơn chấm dôi)
static const SongNote SONG_HAPPY_BDAY[] = {
    {N_G4, L8D}, {N_G4, L16}, {N_A4, L4}, {N_G4, L4}, {N_C5, L4}, {N_B4, L2},
    {N_G4, L8D}, {N_G4, L16}, {N_A4, L4}, {N_G4, L4}, {N_D5, L4}, {N_C5, L2},
    {N_G4, L8D}, {N_G4, L16}, {N_G5, L4}, {N_E5, L4}, {N_C5, L4}, {N_B4, L4}, {N_A4, L4},
    {N_F5, L8D}, {N_F5, L16}, {N_E5, L4}, {N_C5, L4}, {N_D5, L4}, {N_C5, L2D}
};

// Bài 3: Ode to Joy — Giao hưởng số 9 (Giọng Son trưởng / G Major, nhịp 4/4)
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

// ============================================================================
// 5. BẢNG TỔNG HỢP THƯ VIỆN BÀI HÁT (THÊM BÀI MỚI TẠI ĐÂY)
// ============================================================================

static const Song SONGS[] = {
    {"Twinkle Twinkle Little Star", "Twinkle Star", SONG_TWINKLE,    SONG_LEN(SONG_TWINKLE)},
    {"Happy Birthday",              "Happy Bday",   SONG_HAPPY_BDAY, SONG_LEN(SONG_HAPPY_BDAY)},
    {"Ode to Joy",                  "Ode to Joy",   SONG_ODE_TO_JOY, SONG_LEN(SONG_ODE_TO_JOY)}
};

/// Tổng số bài hát mẫu hiện có (tự động cập nhật theo kích thước mảng SONGS[]).
static const uint8_t SONG_COUNT = (uint8_t)(sizeof(SONGS) / sizeof(SONGS[0]));
