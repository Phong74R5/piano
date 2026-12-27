// ============================================================================
// audio_engine.cpp — Động cơ tổng hợp âm thanh đa âm & hậu kỳ DSP trên Core 0
// ============================================================================
// Kiến trúc phần cứng & ngoại vi I2S0 DMA:
//   - Chạy chuyên biệt trong FreeRTOS task AudioTask trên Core 0
//     (AUDIO_TASK_CORE = 0, ưu tiên AUDIO_TASK_PRIO = 18, stack 6144 byte).
//   - Xuất PCM stereo 16-bit @ SAMPLE_RATE = 44,100 Hz qua I2S0 Master TX tới
//     bộ giải mã DAC ngoài PCM5102A (BCLK=GPIO38, LRC=GPIO40, DIN=GPIO39;
//     tắt APLL vì ESP32-S3 không hỗ trợ, dùng tx_desc_auto_clear = true).
//   - Vòng đệm DMA gồm 8 buffer x 128 khung stereo (~2.90 ms/block, tổng đệm
//     ~23.2 ms), tốc độ vòng lặp được đồng bộ tự nhiên bởi lời gọi chặn i2s_write.
//
// Đường ống xử lý tín hiệu số (DSP Pipeline):
//   1. Bảng sóng Wavetable Q15: 5 bảng int16_t kích thước 512 mẫu + 1 mẫu bọc
//      biên (WT_BITS = 9, tổng ~5.0 KiB DRAM), bộ tích lũy pha 32-bit cố định
//      (9 bit chỉ mục + 23 bit phần lẻ nội suy tuyến tính).
//   2. Tổng hợp đa âm MAX_POLYPHONY = 8 voice cho 6 nhạc cụ:
//        - Grand Piano   : 3 dây (2 dây đồng âm lệch ±0.45 cent + hài 2 lệch
//                          inharmonicity), lọc thông thấp 2 cực biến thiên + búa nỉ.
//        - Electric Piano: điều biến pha FM tỉ lệ 1:1 + chuông thanh rung (tine)
//                          7:1 + LFO tremolo stereo 4.4 Hz.
//        - Pipe Organ    : drawbar 7 ống + sub-octave 16' + chorus + rotary LFO.
//        - Nylon Guitar  : thân gỗ lọc 2 cực tắt nhanh + nhiễu móng gảy 1.8 kHz.
//        - Warm Strings  : 3 dây detune ±7 cent, attack chậm 140 ms, release dài.
//        - Music Box     : chuông FM 3:1 kết hợp hài lệch 4.02x sáng trong.
//   3. Pedal vang ảo (Virtual Sustain): khi bật sustain, NoteOff đưa voice vào
//      cờ sustained thay vì release; chỉ giải phóng khi nhận lệnh SustainOff.
//   4. Stereo Hall Reverb kiểu Schroeder chạy ở nửa tần số 22.05 kHz (4 Damped
//      Comb song song + 2 Allpass nối tiếp cho mỗi kênh L/R, nội suy tuyến tính
//      lên 44.1 kHz, chỉ chiếm ~12.5 KiB DRAM và giảm một nửa tải CPU).
//   5. Bộ gõ nhịp Metronome chuẩn mẫu (sample-accurate) chạy trực tiếp trên
//      Core 0, trộn khô sau reverb để tiếng click sắc nét, không bị trôi nhịp.
//   6. Làm mượt Master Gain (đáp tuyến bình phương), Peak Limiter tấn công nhanh
//      nhả chậm (ngưỡng 0.82) và Soft-Clipper hữu tỉ Padé của hàm tanh().
//   7. Tạm dừng/khôi phục khi Sleep: xóa sạch voice/reverb, gọi i2s_stop() để
//      PCM5102A tự vào chế độ ngủ chờ (power-down ~0.5 mA), thức dậy < 50 us qua TaskNotify.
//
// Mô hình đồng bộ & an toàn đa luồng (Core 0 vs Core 1):
//   - Toàn bộ trạng thái DSP (s_voices, delay line reverb, bộ đệm mix, biến
//     metronome) thuộc sở hữu độc quyền của AudioTask (Core 0) -> không cần khóa.
//   - Core 1 chỉ giao tiếp qua hàng đợi s_cmdQueue (non-blocking) và std::atomic.
// ============================================================================

#include "audio/audio_engine.h"
#include "core/app_log.h"
#include "storage/midi_recorder.h"

#include <atomic>
#include <math.h>
#include <string.h>
#include <driver/i2s.h>
#include <esp_intr_alloc.h>
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <freertos/task.h>

AudioEngine Audio;

namespace {

// ============================================================================
// HẰNG SỐ WAVETABLE & BẢNG MÔ TẢ 6 NHẠC CỤ
// ============================================================================
static const char* const TAG = "Audio";
static const uint8_t WT_BITS = 9;                // 9 bit chỉ mục bảng => 2^9 = 512 mẫu/chu kỳ
static const uint16_t WT_SIZE = (1U << WT_BITS); // 512 mẫu int16 (~5.0 KiB cho cả 5 bảng, tiết kiệm DRAM)
static const uint32_t WT_FRAC_BITS = 32U - WT_BITS;            // 23 bit thấp làm phần lẻ nội suy pha 32-bit
static const float WT_FRAC_INV = 1.0f / (float)(1UL << WT_FRAC_BITS); // Hệ số 2^-23 đổi phần lẻ sang [0, 1)

// 5 bảng wavetable lưu trong DRAM nội (int16 Q15 — khớp độ phân giải 16-bit I2S).
// Mỗi bảng có thêm 1 phần tử bọc biên ở cuối ([WT_SIZE] = [0]) để nội suy tuyến
// tính tbl[idx + 1] không cần phép chia lấy dư (modulo) trong vòng DSP nóng.
static int16_t s_wtSine[WT_SIZE + 1];
static int16_t s_wtPianoWarm[WT_SIZE + 1];
static int16_t s_wtPianoBright[WT_SIZE + 1];
static int16_t s_wtOrgan[WT_SIZE + 1];
static int16_t s_wtStrings[WT_SIZE + 1];

// Tên đầy đủ của 6 nhạc cụ (dùng cho màn hình chi tiết và log hệ thống)
static const char* const kInstNames[(uint8_t)Instrument::Count] = {
    "Grand Piano",
    "Electric Piano",
    "Pipe Organ",
    "Nylon Guitar",
    "Warm Strings",
    "Music Box"
};

// Tên viết tắt 5 ký tự của 6 nhạc cụ (hiển thị trên thanh trạng thái LCD)
static const char* const kInstShortNames[(uint8_t)Instrument::Count] = {
    "GRAND",
    "E.PNO",
    "ORGAN",
    "GUITR",
    "STRNG",
    "MSBOX"
};

// Hệ số trộn tín hiệu vang (wet mặc định tại mức cài đặt reverb = 50%) theo từng nhạc cụ
static const float kInstReverbWet[(uint8_t)Instrument::Count] = {
    0.28f, // Grand Piano: phòng hòa nhạc ấm
    0.24f, // Electric Piano
    0.34f, // Pipe Organ: vang nhà thờ
    0.22f, // Nylon Guitar: phòng gỗ
    0.38f, // Warm Strings: dàn dây vang dày
    0.36f  // Music Box: trong trẻo lấp lánh
};

// ============================================================================
// STEREO HALL REVERB KIỂU SCHROEDER (CHẠY NỬA TẦN SỐ 22.05 kHz)
// Cấu trúc mỗi kênh: 4 Damped Comb song song -> 2 Allpass nối tiếp.
// - Độ dài trễ chọn là các số nguyên tố khác nhau giữa kênh L và R (~25..36 ms
//   cho Comb, ~5..13 ms cho Allpass ở 22.05 kHz) nhằm triệt tiêu cộng hưởng
//   đứng kim loại và tạo trường âm stereo rộng tự nhiên.
// - Tổng bộ nhớ delay line: 6258 mẫu int16 (~12.2 KiB DRAM), giảm một nửa
//   RAM & tải CPU so với chạy toàn tốc 44.1 kHz trong khi đuôi vang vẫn ấm mượt.
// ============================================================================
static const uint16_t COMB_LEN_L[4] = {557, 641, 709, 787};
static const uint16_t COMB_LEN_R[4] = {577, 653, 727, 797};
static const uint16_t AP_LEN_L[2]   = {113, 277};
static const uint16_t AP_LEN_R[2]   = {127, 293};

// Các vòng đệm trễ Q15 tĩnh nằm trong DRAM nội (truy cập nhanh từ IRAM DSP)
static int16_t s_combBufL0[557], s_combBufL1[641], s_combBufL2[709], s_combBufL3[787];
static int16_t s_combBufR0[577], s_combBufR1[653], s_combBufR2[727], s_combBufR3[797];
static int16_t s_apBufL0[113], s_apBufL1[277];
static int16_t s_apBufR0[127], s_apBufR1[293];

// Trạng thái một bộ lọc lược có suy hao cao tần (Lowpass-Feedback Comb Filter)
struct CombFilter {
    int16_t* buf; // Vòng đệm trễ lưu mẫu Q15
    uint16_t len; // Độ dài trễ (tính bằng số mẫu @ 22.05 kHz)
    uint16_t idx; // Con trỏ đọc/ghi hiện tại trong vòng đệm [0..len-1]
    float lp;     // Thanh ghi lọc thông thấp 1 cực trong vòng hồi tiếp (mô phỏng tường hút âm cao)
};

// Trạng thái một bộ lọc thông tất cả Schroeder (khuếch tán mật độ phản xạ)
struct AllpassFilter {
    int16_t* buf; // Vòng đệm trễ lưu mẫu Q15
    uint16_t len; // Độ dài trễ (số mẫu @ 22.05 kHz)
    uint16_t idx; // Con trỏ đọc/ghi hiện tại trong vòng đệm [0..len-1]
};

static CombFilter s_combL[4];
static CombFilter s_combR[4];
static AllpassFilter s_apL[2];
static AllpassFilter s_apR[2];
static float s_revWetSmooth = 0.28f; // Hệ số trộn wet làm mượt chống tiếng lộp bộp khi chỉnh reverb
static float s_revPrevL = 0.0f;      // Mẫu reverb kênh trái chu kỳ 22.05 kHz trước (dùng nội suy lên 44.1 kHz)
static float s_revPrevR = 0.0f;      // Mẫu reverb kênh phải chu kỳ 22.05 kHz trước (dùng nội suy lên 44.1 kHz)

/**
 * @brief Gán con trỏ bộ đệm và xóa 0 toàn bộ delay line của Stereo Hall Reverb.
 * @note Gọi lúc khởi tạo begin() và khi tạm dừng vào Sleep để tránh đuôi vang cũ khi thức dậy.
 */
static void initReverb() {
    int16_t* cL[4] = {s_combBufL0, s_combBufL1, s_combBufL2, s_combBufL3};
    int16_t* cR[4] = {s_combBufR0, s_combBufR1, s_combBufR2, s_combBufR3};
    int16_t* aL[2] = {s_apBufL0, s_apBufL1};
    int16_t* aR[2] = {s_apBufR0, s_apBufR1};

    for (int i = 0; i < 4; ++i) {
        memset(cL[i], 0, (size_t)COMB_LEN_L[i] * sizeof(int16_t));
        s_combL[i] = {cL[i], COMB_LEN_L[i], 0, 0.0f};
        memset(cR[i], 0, (size_t)COMB_LEN_R[i] * sizeof(int16_t));
        s_combR[i] = {cR[i], COMB_LEN_R[i], 0, 0.0f};
    }
    for (int i = 0; i < 2; ++i) {
        memset(aL[i], 0, (size_t)AP_LEN_L[i] * sizeof(int16_t));
        s_apL[i] = {aL[i], AP_LEN_L[i], 0};
        memset(aR[i], 0, (size_t)AP_LEN_R[i] * sizeof(int16_t));
        s_apR[i] = {aR[i], AP_LEN_R[i], 0};
    }
}

/**
 * @brief Xử lý 1 mẫu qua bộ lọc lược có suy hao cao tần (Damped Comb Filter).
 * @param c    Cấu trúc trạng thái bộ lọc lược.
 * @param in   Tín hiệu đầu vào đã giảm mức để tránh tràn vòng đệm.
 * @param fb   Hệ số hồi tiếp quyết định thời gian đuôi vang RT60 (0 < fb < 1).
 * @param damp Hệ số lọc thông thấp 1 cực trong vòng hồi tiếp (càng nhỏ càng đục/ấm).
 * @return Mẫu trễ đọc ra từ vòng đệm (miền chuẩn hóa [-1.0, +1.0]).
 */
static inline float IRAM_ATTR processComb(CombFilter& c, float in, float fb, float damp) {
    float y = (float)c.buf[c.idx] * (1.0f / 32767.0f);
    // Lọc thông thấp 1 cực trong vòng hồi tiếp để âm cao tắt nhanh hơn âm trầm
    c.lp += damp * (y - c.lp);
    float w = clampv<float>(in + c.lp * fb, -0.999f, 0.999f);
    c.buf[c.idx] = (int16_t)(w * 32767.0f);
    if (++c.idx >= c.len) {
        c.idx = 0;
    }
    return y;
}

/**
 * @brief Xử lý 1 mẫu qua bộ lọc Schroeder Allpass (hệ số g = 0.5).
 * @details Giữ đáp ứng biên độ phẳng theo tần số nhưng làm lệch pha và nhân dày
 *          mật độ xung phản xạ để đuôi vang hòa quyện, không nghe rõ từng tiếng vọng rời.
 */
static inline float IRAM_ATTR processAllpass(AllpassFilter& a, float in) {
    float bufOut = (float)a.buf[a.idx] * (1.0f / 32767.0f);
    float y = -in + bufOut;
    float w = clampv<float>(in + bufOut * 0.5f, -0.999f, 0.999f);
    a.buf[a.idx] = (int16_t)(w * 32767.0f);
    if (++a.idx >= a.len) {
        a.idx = 0;
    }
    return y;
}

// ============================================================================
// CẤU TRÚC GIỌNG ĐÀN (VOICE) & TRẠNG THÁI TỔNG HỢP DSP
// ============================================================================
struct Voice {
    bool active;     // true nếu slot giọng đang phát âm thanh
    bool released;   // true nếu đã nhận lệnh nhả phím (đang chạy pha release)
    bool sustained;  // true nếu phím đã nhả nhưng đang được giữ bởi pedal vang ảo
    uint8_t note;    // Cao độ MIDI [0..127] gắn với giọng này (dùng khi NoteOff/retrigger)
    Instrument inst; // Nhạc cụ cố định của giọng (đổi nhạc cụ không cắt ngang nốt cũ)

    // 3 bộ tích lũy pha 32-bit và bước nhảy pha mỗi mẫu (0..2^32 ứng với 0..2*pi)
    uint32_t ph1;
    uint32_t ph2;
    uint32_t ph3;
    uint32_t inc1;
    uint32_t inc2;
    uint32_t inc3;

    // Đường dốc tấn công (Attack Ramp) chống nổ tiếng (pop/click) kể cả khi retrigger
    float attackPos;  // Tiến độ attack [0.0 -> 1.0]
    float attackInc;  // Bước tăng tiến độ mỗi mẫu (= 1 / (T_attack * Fs))
    float attackFrom; // Biên độ tức thời trước khi retrigger để nối mượt đường bao

    // Đường bao biên độ 2 thành phần suy giảm mũ + duy trì + nhả phím:
    //   env = (e1 + e2) * rel, trong đó e1 tắt nhanh (xung đầu), e2 ngân dài (thân âm)
    float e1;      // Thành phần suy giảm nhanh (transient body)
    float e2;      // Thành phần suy giảm chậm / ngân chính
    float k1;      // Hệ số nhân mỗi mẫu của e1: exp(-1 / (tau1 * Fs))
    float k2;      // Hệ số nhân mỗi mẫu của e2: exp(-1 / (tau2 * Fs))
    float sustain; // > 0 cho nhạc cụ ngân giữ vô hạn khi đè phím (Organ, Strings); 0 cho nhạc cụ gõ
    float rel;     // Hệ số suy giảm khi đã nhả phím [1.0 -> 0.0]
    float kRel;    // Hệ số nhân mỗi mẫu trong pha release

    // Đường bao bộ lọc thông thấp 2 cực (Piano/Guitar/Strings) hoặc chỉ số điều biến FM (E.Piano/MusicBox)
    float filtEnv;  // Đường bao điều biến [1.0 -> 0.0]
    float kFilt;    // Hệ số suy giảm mỗi mẫu của filtEnv
    float filtBase; // Ngưỡng nền (alpha bộ lọc tối thiểu hoặc chỉ số FM dư)
    float filtSpan; // Biên độ mở rộng theo vận tốc đánh và filtEnv
    float lp1;      // Thanh ghi cực lọc thông thấp thứ 1
    float lp2;      // Thanh ghi cực lọc thông thấp thứ 2 (tạo độ dốc -12 dB/octave)

    // Bộ tạo nhiễu xung kích đầu nốt (tiếng búa nỉ gõ dây Piano / tiếng móng gảy Guitar)
    float noiseEnv;     // Biên độ bao nhiễu [1.0 -> 0.0]
    float kNoise;       // Hệ số tắt nhanh của xung nhiễu
    float noiseLp;      // Thanh ghi lọc thông thấp 1 cực cho nhiễu trắng LCG
    float noiseLpCoeff; // Hệ số alpha cắt tần của nhiễu (trầm ấm cho búa nỉ, sáng hơn cho móng gảy)
    float noiseGain;    // Tỉ lệ trộn xung nhiễu theo lực đánh

    // Bộ dao động tần số thấp LFO (cho tremolo stereo piano điện / rotary đàn ống)
    uint32_t lfoPh;  // Pha hiện tại 32-bit của LFO
    uint32_t lfoInc; // Bước pha mỗi mẫu tương ứng tần số LFO (4.4 Hz / 5.6 Hz)

    // Hệ số khuếch đại, định vị âm hình stereo (constant-power pan) & thứ tự cấp phát
    float gain;     // Hệ số âm lượng giọng theo lực đánh (velocity curve)
    float gainL;    // Hệ số pan kênh trái: cos(pan * pi/2)
    float gainR;    // Hệ số pan kênh phải: sin(pan * pi/2)
    float level;    // Mức đường bao ở mẫu gần nhất (dùng chọn voice yếu nhất khi voice stealing)
    uint32_t order; // Số thứ tự tăng đơn điệu mỗi lần kích hoạt (dùng tìm voice cũ nhất)
};

// Mảng giọng đa âm, bộ đếm thứ tự voice và hạt giống PRNG nhiễu trắng (chỉ Core 0 truy cập)
static Voice s_voices[MAX_POLYPHONY];
static uint32_t s_voiceOrder = 0;
static uint32_t s_noiseSeed = 0x12345678UL; // Trạng thái bộ sinh giả ngẫu nhiên LCG 32-bit

// Trạng thái tầng đầu ra (chỉ Core 0 truy cập)
static float s_masterGain = 0.0f; // Âm lượng tổng đã làm mượt (tránh zipper noise)
static float s_limEnv = 0.0f;     // Đường bao đỉnh tức thời của Peak Limiter

// Bộ đệm trộn nổi stereo và bộ đệm PCM 16-bit xen kẽ (L, R) xuất sang I2S DMA
static float s_mixL[AUDIO_BLOCK_FRAMES];
static float s_mixR[AUDIO_BLOCK_FRAMES];
static int16_t s_audioBuf[AUDIO_BLOCK_FRAMES * 2];

// Tay cầm FreeRTOS & các biến atomic trao đổi không khóa giữa Core 1 và Core 0
static QueueHandle_t s_cmdQueue = NULL;
static TaskHandle_t s_audioTask = NULL;
static std::atomic<uint32_t> s_renderBusyUs(0);
static std::atomic<uint8_t> s_volumePct(VOL_DEFAULT);
static std::atomic<uint8_t> s_instrumentIdx(INSTRUMENT_DEFAULT);
static std::atomic<int8_t> s_octaveShift(OCTAVE_DEFAULT);
static std::atomic<uint8_t> s_reverbPct(REVERB_DEFAULT);
static std::atomic<bool> s_sustainOn(false);
static std::atomic<bool> s_metronomeOn(false);
static std::atomic<uint16_t> s_metroBpm(TEMPO_DEFAULT);
static std::atomic<uint8_t> s_metroBeat(0);
static std::atomic<uint8_t> s_activeVoices(0);
static std::atomic<bool> s_running(false);
static std::atomic<bool> s_suspended(false);

// Bộ phát tiếng click Metronome chuẩn mẫu trên Core 0 (đếm chính xác theo số mẫu
// ở 44.1 kHz, hoàn toàn không jitter, không cần bảng mẫu PCM riêng)
static bool s_metroPrevOn = false;     // Ghi nhớ trạng thái bật/tắt block trước để phát hiện sườn lên
static uint32_t s_metroCountdown = 0;  // Số mẫu còn lại cho tới phách kế tiếp
static uint16_t s_metroClickLeft = 0;  // Số mẫu còn lại của xung click hiện đang phát
static uint32_t s_metroPh = 0;         // Pha dao động sin của tiếng click
static uint32_t s_metroInc = 0;        // Bước pha ứng với 1320 Hz (phách mạnh) hoặc 920 Hz (phách nhẹ)
static float s_metroEnv = 0.0f;        // Đường bao suy giảm mũ của xung click
static float s_metroDecay = 0.992f;    // Hệ số suy giảm mỗi mẫu của tiếng click
static uint8_t s_metroCurBeat = 0;     // Phách hiện tại trong nhịp 4/4 [0..3]

// ============================================================================
// HÀM TIỆN ÍCH TẠO BẢNG WAVETABLE & TOÁN HỌC DSP CƠ BẢN
// ============================================================================

/**
 * @brief Chuẩn hóa mảng sóng float một chu kỳ về biên độ đỉnh Q15 [-32767..+32767].
 * @details Sao chép phần tử đầu vào vị trí WT_SIZE để nội suy tuyến tính không cần kiểm tra biên.
 */
static void normalizeToInt16(const float* src, int16_t* dst) {
    float peak = 0.0f;
    for (uint16_t i = 0; i < WT_SIZE; ++i) {
        float a = fabsf(src[i]);
        if (a > peak) {
            peak = a;
        }
    }
    float scale = (peak > 1e-6f) ? (32767.0f / peak) : 0.0f;
    for (uint16_t i = 0; i < WT_SIZE; ++i) {
        dst[i] = (int16_t)clampv<float>(src[i] * scale, -32767.0f, 32767.0f);
    }
    dst[WT_SIZE] = dst[0];
}

/**
 * @brief Tổng hợp cộng tính (Additive Synthesis) 5 bảng sóng 512 mẫu lúc khởi động.
 * @details Chọn pha khởi đầu phi tuyến cho các họa âm nhằm giảm đỉnh nhọn (crest factor),
 *          tạo chất âm mộc ấm tự nhiên thay vì gắt kiểu sóng răng cưa kỹ thuật số.
 */
static void buildWavetables() {
    // 6 họa âm thân ấm cho Grand Piano (độ lệch pha phân tán giảm đỉnh nhọn)
    static const float PIANO_WARM_AMP[] = {1.00f, 0.44f, 0.20f, 0.085f, 0.035f, 0.015f};
    static const float PIANO_WARM_PH[]  = {0.00f, 0.62f, 1.48f, 2.31f,  0.94f,  1.87f};

    // 14 họa âm sáng cho dây Grand Piano khi gõ mạnh và thân Guitar dây nilon
    static const float PIANO_BRIGHT_AMP[] = {
        1.00f, 0.68f, 0.46f, 0.30f, 0.21f, 0.14f, 0.095f,
        0.065f, 0.044f, 0.030f, 0.020f, 0.013f, 0.008f, 0.005f
    };
    static const float PIANO_BRIGHT_PH[] = {
        0.00f, 0.85f, 1.92f, 0.41f, 2.57f, 1.18f, 2.94f,
        0.63f, 1.75f, 2.41f, 0.29f, 1.52f, 2.13f, 0.91f
    };

    // 7 ống Drawbar đàn ống cổ điển (8', 4', 2-2/3', 2', 1-3/5', 1-1/3', 1')
    static const uint8_t ORGAN_H[]  = {1, 2, 3, 4, 5, 6, 8};
    static const float ORGAN_AMP[]  = {1.00f, 0.62f, 0.38f, 0.30f, 0.16f, 0.14f, 0.12f};

    float tmp[WT_SIZE];

    // 1. Sóng sin thuần (dùng cho FM, sub-octave, hài inharmonicity, LFO và Metronome)
    for (uint16_t i = 0; i < WT_SIZE; ++i) {
        float theta = (2.0f * (float)M_PI * (float)i) / (float)WT_SIZE;
        s_wtSine[i] = (int16_t)(sinf(theta) * 32767.0f);
    }
    s_wtSine[WT_SIZE] = s_wtSine[0];

    // 2. Sóng Piano ấm (6 họa âm)
    for (uint16_t i = 0; i < WT_SIZE; ++i) {
        float theta = (2.0f * (float)M_PI * (float)i) / (float)WT_SIZE;
        float pw = 0.0f;
        for (size_t h = 0; h < sizeof(PIANO_WARM_AMP) / sizeof(PIANO_WARM_AMP[0]); ++h) {
            pw += PIANO_WARM_AMP[h] * sinf((float)(h + 1) * theta + PIANO_WARM_PH[h]);
        }
        tmp[i] = pw;
    }
    normalizeToInt16(tmp, s_wtPianoWarm);

    // 3. Sóng Piano sáng (14 họa âm)
    for (uint16_t i = 0; i < WT_SIZE; ++i) {
        float theta = (2.0f * (float)M_PI * (float)i) / (float)WT_SIZE;
        float pb = 0.0f;
        for (size_t h = 0; h < sizeof(PIANO_BRIGHT_AMP) / sizeof(PIANO_BRIGHT_AMP[0]); ++h) {
            pb += PIANO_BRIGHT_AMP[h] * sinf((float)(h + 1) * theta + PIANO_BRIGHT_PH[h]);
        }
        tmp[i] = pb;
    }
    normalizeToInt16(tmp, s_wtPianoBright);

    // 4. Sóng Pipe Organ drawbar (7 ống hài đồng pha)
    for (uint16_t i = 0; i < WT_SIZE; ++i) {
        float theta = (2.0f * (float)M_PI * (float)i) / (float)WT_SIZE;
        float og = 0.0f;
        for (size_t h = 0; h < sizeof(ORGAN_H) / sizeof(ORGAN_H[0]); ++h) {
            og += ORGAN_AMP[h] * sinf((float)ORGAN_H[h] * theta);
        }
        tmp[i] = og;
    }
    normalizeToInt16(tmp, s_wtOrgan);

    // 5. Sóng Warm Strings (14 họa âm dạng răng cưa có suy hao bậc hai để dịu dải cao)
    for (uint16_t i = 0; i < WT_SIZE; ++i) {
        float theta = (2.0f * (float)M_PI * (float)i) / (float)WT_SIZE;
        float st = 0.0f;
        for (int h = 1; h <= 14; ++h) {
            float roll = 1.0f / ((float)h * (1.0f + 0.04f * (float)(h * h)));
            st += roll * sinf((float)h * theta + (float)h * 0.37f);
        }
        tmp[i] = st;
    }
    normalizeToInt16(tmp, s_wtStrings);
}

/**
 * @brief Tra bảng wavetable Q15 có nội suy tuyến tính bằng bộ tích lũy pha 32-bit.
 * @param tbl Con trỏ bảng wavetable gồm WT_SIZE + 1 mẫu int16_t.
 * @param ph  Pha 32-bit (9 bit cao chọn chỉ mục [0..511], 23 bit thấp là trọng số nội suy).
 * @return Giá trị mẫu sóng chuẩn hóa trong miền [-1.0, +1.0].
 */
static inline float IRAM_ATTR lookupTable(const int16_t* tbl, uint32_t ph) {
    uint32_t idx = ph >> WT_FRAC_BITS;
    float frac = (float)(ph & ((1UL << WT_FRAC_BITS) - 1UL)) * WT_FRAC_INV;
    float a = (float)tbl[idx];
    float b = (float)tbl[idx + 1];
    return (a + (b - a) * frac) * (1.0f / 32767.0f);
}

/**
 * @brief Hàm nén mềm bậc 3 xấp xỉ hữu tỉ Padé của tanh(x) cho tầng đầu ra.
 * @details Công thức x * (27 + x^2) / (27 + 9 * x^2) kẹp mượt trong [-1.0, +1.0]
 *          khi |x| >= 3.0, chi phí tính toán cực thấp so với gọi hàm siêu việt tanhf().
 */
static inline float IRAM_ATTR softClip(float x) {
    if (x >= 3.0f) return 1.0f;
    if (x <= -3.0f) return -1.0f;
    float x2 = x * x;
    return x * (27.0f + x2) / (27.0f + 9.0f * x2);
}

/**
 * @brief Quy đổi tần số cắt (Hz) sang hệ số làm mượt alpha của bộ lọc thông thấp 1 cực IIR.
 * @details Phương trình vi phân rời rạc: y[n] = y[n-1] + alpha * (x[n] - y[n-1]),
 *          với w = 2*pi*fc/Fs và alpha = w / (1 + w) (luôn ổn định thuộc (0, 1)).
 */
static inline float hzToAlpha(float fcHz) {
    float fc = clampv<float>(fcHz, 80.0f, 14000.0f);
    float w = 2.0f * (float)M_PI * fc / (float)SAMPLE_RATE;
    return w / (1.0f + w);
}

// ============================================================================
// KHỞI TẠO & CẤP PHÁT GIỌNG ĐÀN (VOICE ALLOCATION / STEALING)
// ============================================================================

/**
 * @brief Nạp toàn bộ tham số tổng hợp DSP cho một voice khi có sự kiện NoteOn.
 * @param v        Tham chiếu slot voice đã được allocateVoice() chọn.
 * @param midiNote Cao độ MIDI 0..127 (nội bộ kẹp trong dải 12..108 để ổn định filter/FM).
 * @param velocity Lực nhấn 0..127 (chuẩn hóa về [0.10..1.0] để điều khiển động lực học).
 */
static void startVoice(Voice& v, uint8_t midiNote, uint8_t velocity) {
    // Lưu biên độ cũ để nối mượt đường attack khi retrigger cùng slot, tránh tiếng click
    bool wasActive = v.active;
    float prevLevel = wasActive ? v.level : 0.0f;

    Instrument inst = (Instrument)clampv<uint8_t>(
        s_instrumentIdx.load(std::memory_order_relaxed),
        0,
        (uint8_t)Instrument::Count - 1
    );

    // Chuyển đổi MIDI sang tần số chuẩn 12-TET (A4 = MIDI 69 = 440 Hz)
    int midiInt = clampv<int>((int)midiNote, 12, 108);
    float midi = (float)midiInt;
    float f = 440.0f * powf(2.0f, (midi - 69.0f) / 12.0f);
    float velNorm = clampv<float>((float)velocity / 127.0f, 0.10f, 1.0f);
    float keyNorm = clampv<float>(((float)midiInt - 21.0f) / 87.0f, 0.0f, 1.0f); // Vị trí chuẩn hóa trên dải 88 phím A0..C8
    float ps = clampv<float>(powf(261.63f / f, 0.52f), 0.35f, 2.20f); // Hệ số tỉ lệ thời gian ngân (nốt trầm ngân lâu hơn nốt cao)

    // Chỉ xóa pha & thanh ghi lọc khi khởi tạo giọng mới hoặc đổi sang nhạc cụ khác
    if (!wasActive || v.inst != inst) {
        v.ph1 = 0;
        v.ph2 = 0;
        v.ph3 = 0;
        v.lp1 = 0.0f;
        v.lp2 = 0.0f;
        v.noiseLp = 0.0f;
    }

    v.inst = inst;
    v.note = midiNote;
    v.released = false;
    v.sustained = false;
    v.rel = 1.0f;
    v.attackPos = 0.0f;
    v.attackFrom = prevLevel;
    v.sustain = 0.0f;
    v.noiseEnv = 0.0f;
    v.kNoise = 0.99f;
    v.noiseLpCoeff = 0.10f;
    v.noiseGain = 0.0f;
    v.lfoPh = 0;
    v.lfoInc = 0;

    // Hằng số chuyển đổi tần số (Hz) sang bước pha cố định 32-bit: inc = f * (2^32 / Fs)
    const double freqScale = 4294967296.0 / (double)SAMPLE_RATE;

    switch (inst) {
    case Instrument::GrandPiano: {
        // 3 dây đàn: 2 dây đồng âm lệch nhẹ (~±0.45 cent) tạo độ dày + hài bậc 2 lệch inharmonicity (+0.09%)
        v.inc1 = (uint32_t)((double)f * 0.99975 * freqScale);
        v.inc2 = (uint32_t)((double)f * 1.00028 * freqScale);
        v.inc3 = (uint32_t)((double)f * 2.00180 * freqScale);

        // Đường bao 2 pha đặc trưng dây gõ: pha đập ban đầu tắt nhanh (tau1), pha cộng hưởng thân ngân lâu (tau2)
        float tau1 = 0.22f * ps;
        float tau2 = 3.20f * ps;
        v.k1 = expf(-1.0f / (tau1 * (float)SAMPLE_RATE));
        v.k2 = expf(-1.0f / (tau2 * (float)SAMPLE_RATE));
        v.e1 = 0.48f;
        v.e2 = 0.52f;
        v.kRel = expf(-1.0f / ((0.09f + 0.05f * (1.0f - keyNorm)) * (float)SAMPLE_RATE));
        v.attackInc = 1.0f / (0.0025f * (float)SAMPLE_RATE); // Attack nhanh 2.5 ms

        // Bộ lọc thông thấp 2 cực mở rộng theo lực đánh (velocity) rồi khép dần tạo chất gỗ ấm
        float fcLow = f * (1.7f + 0.9f * (1.0f - keyNorm));
        float fcHi  = f * (3.6f + 4.8f * velNorm * (1.0f - 0.55f * keyNorm));
        v.filtBase = hzToAlpha(fcLow);
        v.filtSpan = hzToAlpha(fcHi) - v.filtBase;
        if (v.filtSpan < 0.0f) v.filtSpan = 0.0f;
        v.filtEnv = 1.0f;
        v.kFilt = expf(-1.0f / ((0.18f + 0.24f * ps) * (float)SAMPLE_RATE));

        // Tiếng nỉ búa gõ trầm ấm (~420..680 Hz, tắt nhanh trong 11 ms)
        v.noiseEnv = 1.0f;
        v.kNoise = expf(-1.0f / (0.011f * (float)SAMPLE_RATE));
        v.noiseLpCoeff = hzToAlpha(420.0f + 260.0f * velNorm);
        v.noiseGain = 0.28f * velNorm;

        v.gain = (0.18f + 0.24f * velNorm * velNorm);
        break;
    }

    case Instrument::ElectricPiano: {
        // Piano điện kiểu thanh rung (tine): điều biến pha FM 1:1 ấm + tiếng chuông tine 7:1 ngắn + tremolo stereo
        v.inc1 = (uint32_t)((double)f * freqScale);
        v.inc2 = (uint32_t)((double)f * 1.0000 * freqScale);
        v.inc3 = (uint32_t)((double)f * 7.0000 * freqScale);

        float tau1 = 0.35f * ps;
        float tau2 = 3.60f * ps;
        v.k1 = expf(-1.0f / (tau1 * (float)SAMPLE_RATE));
        v.k2 = expf(-1.0f / (tau2 * (float)SAMPLE_RATE));
        v.e1 = 0.35f;
        v.e2 = 0.65f;
        v.kRel = expf(-1.0f / (0.12f * (float)SAMPLE_RATE));
        v.attackInc = 1.0f / (0.002f * (float)SAMPLE_RATE); // Attack 2.0 ms

        // Tái sử dụng filtEnv để điều khiển chỉ số điều biến FM (đỉnh gắt "bark" và chuông tine tắt nhanh)
        v.filtEnv = 1.0f;
        v.kFilt = expf(-1.0f / (0.11f * (float)SAMPLE_RATE));
        v.filtBase = 0.25f * velNorm; // Mức FM dư nhẹ giữ thân âm ấm
        v.filtSpan = 1.45f * velNorm; // Đỉnh điều biến FM ngay lúc gõ phím

        v.lfoInc = (uint32_t)(4.4 * freqScale); // LFO tremolo stereo 4.4 Hz
        v.gain = (0.20f + 0.20f * velNorm);
        break;
    }

    case Instrument::PipeOrgan: {
        // Đàn ống Drawbar: thân chính 8' + ống trầm sub-octave 16' (0.5x) + hàng ống chorus (+4.5 cent), ngân đều
        v.inc1 = (uint32_t)((double)f * freqScale);
        v.inc2 = (uint32_t)((double)f * 0.5000 * freqScale);
        v.inc3 = (uint32_t)((double)f * 1.0026 * freqScale);

        v.e1 = 0.15f;
        v.e2 = 0.85f;
        v.k1 = expf(-1.0f / (0.04f * (float)SAMPLE_RATE)); // Chút nhấn hơi đầu ống (40 ms)
        v.k2 = 1.0f;
        v.sustain = 0.85f; // Duy trì biên độ cố định chừng nào phím chưa nhả
        v.kRel = expf(-1.0f / (0.045f * (float)SAMPLE_RATE));
        v.attackInc = 1.0f / (0.007f * (float)SAMPLE_RATE); // Attack êm 7 ms

        v.filtBase = hzToAlpha(2600.0f + 1600.0f * velNorm);
        v.filtSpan = 0.0f;
        v.filtEnv = 0.0f;
        v.kFilt = 1.0f;

        v.lfoInc = (uint32_t)(5.6 * freqScale); // Hiệu ứng loa xoay (rotary) nhẹ 5.6 Hz
        v.gain = (0.16f + 0.14f * velNorm);
        break;
    }

    case Instrument::NylonGuitar: {
        // Guitar dây nilon: gảy sắc gọn, hài bậc cao tắt nhanh về thân gỗ ấm
        v.inc1 = (uint32_t)((double)f * freqScale);
        v.inc2 = (uint32_t)((double)f * 1.0005 * freqScale);
        v.inc3 = (uint32_t)((double)f * 2.0000 * freqScale);

        float tau1 = 0.14f * ps;
        float tau2 = 1.55f * ps;
        v.k1 = expf(-1.0f / (tau1 * (float)SAMPLE_RATE));
        v.k2 = expf(-1.0f / (tau2 * (float)SAMPLE_RATE));
        v.e1 = 0.55f;
        v.e2 = 0.45f;
        v.kRel = expf(-1.0f / (0.10f * (float)SAMPLE_RATE));
        v.attackInc = 1.0f / (0.0018f * (float)SAMPLE_RATE); // Gảy gọn 1.8 ms

        // Bộ lọc 2 cực khép nhanh trong 110 ms mô phỏng sự tiêu hao sóng đứng dây nilon
        float fcLow = f * 1.6f;
        float fcHi  = f * (5.2f + 4.0f * velNorm);
        v.filtBase = hzToAlpha(fcLow);
        v.filtSpan = hzToAlpha(fcHi) - v.filtBase;
        if (v.filtSpan < 0.0f) v.filtSpan = 0.0f;
        v.filtEnv = 1.0f;
        v.kFilt = expf(-1.0f / (0.11f * (float)SAMPLE_RATE));

        // Tiếng móng tay gảy dây (lọc thông thấp 1800 Hz, tắt siêu nhanh 4.5 ms)
        v.noiseEnv = 1.0f;
        v.kNoise = expf(-1.0f / (0.0045f * (float)SAMPLE_RATE));
        v.noiseLpCoeff = hzToAlpha(1800.0f);
        v.noiseGain = 0.24f * velNorm;

        v.gain = (0.20f + 0.22f * velNorm);
        break;
    }

    case Instrument::WarmStrings: {
        // Dàn dây kéo giao hưởng: 3 nhóm dây detune ±7 cent (0.9960 / 1.0000 / 1.0042), attack chậm, release dài
        v.inc1 = (uint32_t)((double)f * 0.9960 * freqScale);
        v.inc2 = (uint32_t)((double)f * 1.0000 * freqScale);
        v.inc3 = (uint32_t)((double)f * 1.0042 * freqScale);

        v.e1 = 0.0f;
        v.e2 = 1.0f;
        v.k1 = 1.0f;
        v.k2 = 1.0f;
        v.sustain = 1.0f;
        v.kRel = expf(-1.0f / (0.42f * (float)SAMPLE_RATE)); // Đuôi tắt chậm 420 ms
        v.attackInc = 1.0f / (0.140f * (float)SAMPLE_RATE);  // Kéo vĩ êm dần trong 140 ms

        v.filtBase = hzToAlpha(1400.0f + 1200.0f * velNorm);
        v.filtSpan = hzToAlpha(2600.0f) - v.filtBase;
        if (v.filtSpan < 0.0f) v.filtSpan = 0.0f;
        v.filtEnv = 1.0f;
        v.kFilt = expf(-1.0f / (0.60f * (float)SAMPLE_RATE));

        v.gain = (0.15f + 0.13f * velNorm);
        break;
    }

    case Instrument::MusicBox:
    default: {
        // Hộp nhạc / Celesta: điều biến pha FM chuông 3:1 trong trẻo + hài chuông lệch nhẹ 4.02x
        v.inc1 = (uint32_t)((double)f * freqScale);
        v.inc2 = (uint32_t)((double)f * 3.0000 * freqScale);
        v.inc3 = (uint32_t)((double)f * 4.0200 * freqScale);

        float tau1 = 0.16f * ps;
        float tau2 = 2.10f * ps;
        v.k1 = expf(-1.0f / (tau1 * (float)SAMPLE_RATE));
        v.k2 = expf(-1.0f / (tau2 * (float)SAMPLE_RATE));
        v.e1 = 0.40f;
        v.e2 = 0.60f;
        v.kRel = expf(-1.0f / (0.28f * (float)SAMPLE_RATE));
        v.attackInc = 1.0f / (0.0012f * (float)SAMPLE_RATE); // Gảy răng thép 1.2 ms

        v.filtEnv = 1.0f;
        v.kFilt = expf(-1.0f / (0.09f * (float)SAMPLE_RATE));
        v.filtBase = 0.08f;
        v.filtSpan = 1.35f * velNorm;

        v.gain = (0.18f + 0.18f * velNorm);
        break;
    }
    }

    // Phân bố âm hình stereo tự nhiên theo vị trí phím (trầm lệch nhẹ trái 0.25, cao lệch nhẹ phải 0.75)
    // Dùng định luật công suất đều (cos/sin) để giữ tổng năng lượng ổn định trên toàn dải phím
    float pan = 0.25f + 0.50f * keyNorm;
    v.gainL = cosf(pan * ((float)M_PI * 0.5f));
    v.gainR = sinf(pan * ((float)M_PI * 0.5f));

    v.order = ++s_voiceOrder;
    v.active = true;
}

/**
 * @brief Chọn slot giọng phù hợp cho nốt MIDI mới theo 4 cấp ưu tiên chiếm giọng (voice stealing).
 * @param midiNote Cao độ MIDI cần kích hoạt.
 * @return Chỉ số slot trong mảng s_voices [0..MAX_POLYPHONY - 1].
 */
static int allocateVoice(uint8_t midiNote) {
    // Mức 1: Ưu tiên tái kích hoạt (retrigger) đúng voice đang phát cùng nốt MIDI để tiết kiệm đa âm
    for (int i = 0; i < MAX_POLYPHONY; ++i) {
        if (s_voices[i].active && s_voices[i].note == midiNote) {
            return i;
        }
    }
    // Mức 2: Lấy slot hoàn toàn rảnh
    for (int i = 0; i < MAX_POLYPHONY; ++i) {
        if (!s_voices[i].active) {
            return i;
        }
    }
    // Mức 3: Chiếm voice đã nhả phím (released) hoặc chỉ còn giữ bằng pedal ảo (sustained) có biên độ thấp nhất
    int bestRelIdx = -1;
    float lowestLevel = 1e9f;
    for (int i = 0; i < MAX_POLYPHONY; ++i) {
        if ((s_voices[i].released || s_voices[i].sustained) && s_voices[i].level < lowestLevel) {
            lowestLevel = s_voices[i].level;
            bestRelIdx = i;
        }
    }
    if (bestRelIdx >= 0) {
        return bestRelIdx;
    }
    // Mức 4: Khi tất cả 8 phím vẫn đang giữ tay, chiếm voice cũ nhất (order nhỏ nhất)
    int oldestIdx = 0;
    uint32_t oldestOrder = s_voices[0].order;
    for (int i = 1; i < MAX_POLYPHONY; ++i) {
        if (s_voices[i].order < oldestOrder) {
            oldestOrder = s_voices[i].order;
            oldestIdx = i;
        }
    }
    return oldestIdx;
}

} // namespace

// ============================================================================
// GIAO DIỆN CÔNG KHAI CỦA AudioEngine (GỌI AN TOÀN TỪ CORE 1)
// ============================================================================

bool AudioEngine::begin() {
    // Dựng sẵn 5 bảng wavetable 512 mẫu và xóa trắng các vòng đệm Stereo Reverb
    buildWavetables();
    initReverb();
    memset(s_voices, 0, sizeof(s_voices));

    // Khởi tạo âm lượng tổng theo đáp tuyến bình phương (tự nhiên hơn với tai người)
    float initVol = (float)s_volumePct.load() / 100.0f;
    s_masterGain = initVol * initVol;
    s_limEnv = 0.0f;
    s_running.store(false);
    s_activeVoices.store(0);

    // Hàng đợi lệnh không khóa từ Core 1 sang Core 0 (sức chứa AUDIO_QUEUE_LEN = 128 lệnh)
    s_cmdQueue = xQueueCreate(AUDIO_QUEUE_LEN, sizeof(AudioCmd));
    if (s_cmdQueue == NULL) {
        ESP_LOGE(TAG, "Failed to create FreeRTOS command queue");
        return false;
    }

    // Cấu hình driver I2S0 Legacy cho DAC PCM5102A (khởi tạo chuẩn C++11 không dùng designated initializer)
    i2s_config_t i2sCfg = {};
    i2sCfg.mode = (i2s_mode_t)(I2S_MODE_MASTER | I2S_MODE_TX);
    i2sCfg.sample_rate = SAMPLE_RATE;
    i2sCfg.bits_per_sample = I2S_BITS_PER_SAMPLE_16BIT;
    i2sCfg.channel_format = I2S_CHANNEL_FMT_RIGHT_LEFT;
    i2sCfg.communication_format = I2S_COMM_FORMAT_STAND_I2S;
    i2sCfg.intr_alloc_flags = ESP_INTR_FLAG_LEVEL1;
    i2sCfg.dma_buf_count = I2S_DMA_BUF_COUNT; // 8 bộ đệm DMA
    i2sCfg.dma_buf_len = I2S_DMA_BUF_LEN;     // 128 khung/đệm (~2.90 ms)
    i2sCfg.use_apll = false;                  // ESP32-S3 không hỗ trợ APLL
    i2sCfg.tx_desc_auto_clear = true;         // Tự xóa 0 nếu xảy ra underrun tránh lặp tiếng rè
    i2sCfg.fixed_mclk = 0;                    // PCM5102A tự sinh nội bộ từ BCLK, không cần chân MCLK

    esp_err_t err = i2s_driver_install(I2S_NUM_0, &i2sCfg, 0, NULL);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "i2s_driver_install failed: %d", (int)err);
        vQueueDelete(s_cmdQueue);
        s_cmdQueue = NULL;
        return false;
    }

    // Ánh xạ chân vật lý I2S0 (chỉ chiều phát TX, không dùng MCLK và DIN)
    i2s_pin_config_t pinCfg = {};
    pinCfg.mck_io_num = I2S_PIN_NO_CHANGE;
    pinCfg.bck_io_num = PIN_I2S_BCLK;
    pinCfg.ws_io_num = PIN_I2S_LRC;
    pinCfg.data_out_num = PIN_I2S_DIN;
    pinCfg.data_in_num = I2S_PIN_NO_CHANGE;

    err = i2s_set_pin(I2S_NUM_0, &pinCfg);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "i2s_set_pin failed: %d", (int)err);
        i2s_driver_uninstall(I2S_NUM_0);
        vQueueDelete(s_cmdQueue);
        s_cmdQueue = NULL;
        return false;
    }

    // Đảm bảo toàn bộ đệm DMA mang giá trị im lặng trước khi kích hoạt AudioTask
    err = i2s_zero_dma_buffer(I2S_NUM_0);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "i2s_zero_dma_buffer returned %d", (int)err);
    }

    // Ghim AudioTask chuyên biệt trên Core 0 (cô lập khỏi UI/LCD/SD/USB ở Core 1)
    BaseType_t ok = xTaskCreatePinnedToCore(
        taskEntry,
        "AudioTask",
        AUDIO_TASK_STACK,
        this,
        AUDIO_TASK_PRIO,
        &s_audioTask,
        AUDIO_TASK_CORE
    );
    if (ok != pdPASS) {
        ESP_LOGE(TAG, "Failed to create AudioTask on Core 0");
        s_audioTask = NULL;
        i2s_driver_uninstall(I2S_NUM_0);
        vQueueDelete(s_cmdQueue);
        s_cmdQueue = NULL;
        return false;
    }

    return true;
}

bool AudioEngine::noteOnMidi(uint8_t midiNote, uint8_t velocity) {
    if (s_cmdQueue == NULL || midiNote >= 128U) {
        return false;
    }
    // Tự động đánh thức bộ tổng hợp và bật lại xung I2S nếu đang ở trạng thái Sleep
    if (s_suspended.load(std::memory_order_relaxed)) {
        setSuspended(false);
    }
    // Ghi nhận sự kiện sang trình thu SMF (non-blocking, chỉ ghi ring buffer RAM)
    if (MidiRec.isRecording()) {
        MidiRec.onNoteOn(midiNote, velocity);
    }
    AudioCmd cmd;
    cmd.type = AudioCmdType::NoteOn;
    cmd.note = midiNote;
    cmd.velocity = velocity;
    return (xQueueSend(s_cmdQueue, &cmd, 0) == pdTRUE);
}

bool AudioEngine::noteOffMidi(uint8_t midiNote) {
    if (s_cmdQueue == NULL || midiNote >= 128U) {
        return false;
    }
    if (MidiRec.isRecording()) {
        MidiRec.onNoteOff(midiNote);
    }
    AudioCmd cmd;
    cmd.type = AudioCmdType::NoteOff;
    cmd.note = midiNote;
    cmd.velocity = 0;
    return (xQueueSend(s_cmdQueue, &cmd, 0) == pdTRUE);
}

bool AudioEngine::noteOn(uint8_t key, uint8_t velocity) {
    if (key >= NUM_PIANO_KEYS) {
        return false;
    }
    return noteOnMidi((uint8_t)(MIDI_NOTE_BASE + key), velocity);
}

bool AudioEngine::noteOff(uint8_t key) {
    if (key >= NUM_PIANO_KEYS) {
        return false;
    }
    return noteOffMidi((uint8_t)(MIDI_NOTE_BASE + key));
}

void AudioEngine::allNotesOff() {
    if (s_cmdQueue == NULL) {
        return;
    }
    if (MidiRec.isRecording()) {
        MidiRec.onAllNotesOff();
    }
    AudioCmd cmd;
    cmd.type = AudioCmdType::AllOff;
    cmd.note = 0;
    cmd.velocity = 0;
    xQueueSend(s_cmdQueue, &cmd, 0);
}

void AudioEngine::setVolume(uint8_t pct) {
    s_volumePct.store(clampv<uint8_t>(pct, VOL_MIN, VOL_MAX));
}

void AudioEngine::setInstrument(uint8_t idx) {
    uint8_t clamped = clampv<uint8_t>(idx, 0, (uint8_t)Instrument::Count - 1);
    s_instrumentIdx.store(clamped, std::memory_order_relaxed);
    if (MidiRec.isRecording()) {
        MidiRec.onInstrumentChanged(clamped);
    }
}

uint8_t AudioEngine::instrument() const {
    return s_instrumentIdx.load(std::memory_order_relaxed);
}

void AudioEngine::setOctaveShift(int8_t oct) {
    s_octaveShift.store(clampv<int8_t>(oct, OCTAVE_MIN, OCTAVE_MAX), std::memory_order_relaxed);
}

int8_t AudioEngine::octaveShift() const {
    return s_octaveShift.load(std::memory_order_relaxed);
}

void AudioEngine::setReverbLevel(uint8_t pct) {
    s_reverbPct.store(clampv<uint8_t>(pct, REVERB_MIN, REVERB_MAX), std::memory_order_relaxed);
}

uint8_t AudioEngine::reverbLevel() const {
    return s_reverbPct.load(std::memory_order_relaxed);
}

void AudioEngine::setSustain(bool on) {
    // Phát hiện sườn xuống (bật -> tắt) bằng atomic exchange để giải phóng các voice đang sustained
    bool prev = s_sustainOn.exchange(on, std::memory_order_acq_rel);
    if (prev && !on && s_cmdQueue != NULL) {
        AudioCmd cmd = {AudioCmdType::SustainOff, 0, 0};
        xQueueSend(s_cmdQueue, &cmd, 0);
    }
}

bool AudioEngine::sustain() const {
    return s_sustainOn.load(std::memory_order_acquire);
}

void AudioEngine::setMetronome(bool on) {
    s_metronomeOn.store(on, std::memory_order_release);
}

bool AudioEngine::metronome() const {
    return s_metronomeOn.load(std::memory_order_acquire);
}

void AudioEngine::setMetronomeBpm(uint16_t bpm) {
    s_metroBpm.store(clampv<uint16_t>(bpm, TEMPO_MIN, TEMPO_MAX), std::memory_order_relaxed);
}

uint8_t AudioEngine::metronomeBeat() const {
    return s_metroBeat.load(std::memory_order_relaxed);
}

uint8_t AudioEngine::instrumentCount() {
    return (uint8_t)Instrument::Count;
}

const char* AudioEngine::instrumentName(uint8_t idx) {
    if (idx >= (uint8_t)Instrument::Count) {
        idx = 0;
    }
    return kInstNames[idx];
}

const char* AudioEngine::instrumentShortName(uint8_t idx) {
    if (idx >= (uint8_t)Instrument::Count) {
        idx = 0;
    }
    return kInstShortNames[idx];
}

uint8_t AudioEngine::activeVoices() const {
    return s_activeVoices.load();
}

bool AudioEngine::isRunning() const {
    return s_running.load();
}

void AudioEngine::setSuspended(bool suspend) {
    // Nếu đang ngủ mà chuyển sang hoạt động, gửi Task Notification đánh thức AudioTask tức thì (< 50 us)
    bool prev = s_suspended.exchange(suspend, std::memory_order_acq_rel);
    if (prev && !suspend && s_audioTask != NULL) {
        xTaskNotifyGive(s_audioTask);
    }
}

bool AudioEngine::isSuspended() const {
    return s_suspended.load(std::memory_order_acquire);
}

uint32_t AudioEngine::renderBusyMicros() const {
    return s_renderBusyUs.load(std::memory_order_relaxed);
}

// ============================================================================
// VÒNG LẶP FREERTOS TASK & XỬ LÝ LỆNH TRÊN CORE 0
// ============================================================================

void AudioEngine::taskEntry(void* arg) {
    AudioEngine* self = static_cast<AudioEngine*>(arg);
    self->taskLoop();
}

void AudioEngine::taskLoop() {
    AudioCmd cmd;
    bool i2sPaused = false;

    for (;;) {
        // 1. Nhánh tạm dừng khi hệ thống vào chế độ Sleep tiết kiệm pin
        if (s_suspended.load(std::memory_order_acquire)) {
            if (!i2sPaused) {
                // Dừng sạch toàn bộ voice + reverb & ngắt xung BCLK/LRC để PCM5102A tự vào ngủ chờ (~0.5 mA)
                memset(s_voices, 0, sizeof(s_voices));
                s_activeVoices.store(0);
                s_masterGain = 0.0f;
                s_limEnv = 0.0f;
                s_metroClickLeft = 0;
                initReverb();
                i2s_zero_dma_buffer(I2S_NUM_0);
                i2s_stop(I2S_NUM_0);
                i2sPaused = true;
            }
            // Ngủ nhẹ trên Core 0 (chu kỳ kiểm tra 50 ms), thức dậy trong < 50 us ngay khi có xTaskNotifyGive()
            ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(50));
            continue;
        }

        // 2. Nhánh khôi phục I2S sau khi thoát Sleep (xóa đệm DMA trước khi bật lại xung)
        if (i2sPaused) {
            i2s_zero_dma_buffer(I2S_NUM_0);
            i2s_start(I2S_NUM_0);
            i2sPaused = false;
        }

        // 3. Rút cạn toàn bộ lệnh NoteOn/NoteOff/SustainOff/AllOff đang chờ trong hàng đợi
        while (xQueueReceive(s_cmdQueue, &cmd, 0) == pdTRUE) {
            handleCommand(cmd);
        }

        // 4. Tổng hợp 128 khung stereo (~2.90 ms âm thanh) và tích lũy thời gian bận CPU Core 0
        uint32_t renderStartUs = (uint32_t)esp_timer_get_time();
        renderBlock(s_audioBuf);
        s_renderBusyUs.fetch_add((uint32_t)esp_timer_get_time() - renderStartUs,
                                 std::memory_order_relaxed);

        // 5. Đẩy khối 512 byte (128 khung x 2 kênh x 16-bit) xuống DMA I2S0 (tự điều nhịp theo 44.1 kHz)
        size_t bytesWritten = 0;
        esp_err_t err = i2s_write(I2S_NUM_0, s_audioBuf, sizeof(s_audioBuf),
                                  &bytesWritten, pdMS_TO_TICKS(100));
        if (err != ESP_OK) vTaskDelay(pdMS_TO_TICKS(5));

        if (!s_running.load()) {
            s_running.store(true);
        }
    }
}

void AudioEngine::handleCommand(const AudioCmd& cmd) {
    switch (cmd.type) {
    case AudioCmdType::NoteOn: {
        if (cmd.note < 128U) {
            int idx = allocateVoice(cmd.note);
            startVoice(s_voices[idx], cmd.note, cmd.velocity);
        }
        break;
    }
    case AudioCmdType::NoteOff: {
        // Nếu pedal vang ảo đang bật, đánh dấu sustained để giữ tiếng cho tới khi nhả pedal
        bool sust = s_sustainOn.load(std::memory_order_acquire);
        for (int i = 0; i < MAX_POLYPHONY; ++i) {
            if (s_voices[i].active && !s_voices[i].released && s_voices[i].note == cmd.note) {
                if (sust) {
                    s_voices[i].sustained = true;
                } else {
                    s_voices[i].released = true;
                }
            }
        }
        break;
    }
    case AudioCmdType::SustainOff: {
        // Nhả đồng loạt các voice đang chờ giữ bởi pedal vang ảo
        for (int i = 0; i < MAX_POLYPHONY; ++i) {
            if (s_voices[i].active && s_voices[i].sustained) {
                s_voices[i].sustained = false;
                s_voices[i].released = true;
            }
        }
        break;
    }
    case AudioCmdType::AllOff: {
        // Đưa mọi voice đang kêu (bất kể đang sustain) sang pha release êm
        for (int i = 0; i < MAX_POLYPHONY; ++i) {
            if (s_voices[i].active) {
                s_voices[i].sustained = false;
                s_voices[i].released = true;
            }
        }
        break;
    }
    }
}

// ============================================================================
// HÀM TỔNG HỢP KHỐI DSP (IRAM_ATTR — CHẠY MỖI ~2.90 ms TRÊN CORE 0)
// ============================================================================

/**
 * @brief Tổng hợp 128 khung âm thanh stereo hoàn chỉnh và ghi ra bộ đệm PCM 16-bit xen kẽ.
 * @param out Con trỏ mảng AUDIO_BLOCK_FRAMES * 2 phần tử int16_t ([L0, R0, L1, R1, ...]).
 * @details Gồm 3 tầng:
 *          (1) Tổng hợp từng voice đang hoạt động vào s_mixL / s_mixR.
 *          (2) Stereo Hall Reverb nửa tần số 22.05 kHz (nội suy tuyến tính lên 44.1 kHz)
 *              kết hợp bộ gõ nhịp Metronome chuẩn mẫu trộn khô sau reverb.
 *          (3) Làm mượt âm lượng tổng, Peak Limiter mượt và Soft-Clipper bậc 3.
 */
void IRAM_ATTR AudioEngine::renderBlock(int16_t* out) {
    memset(s_mixL, 0, sizeof(s_mixL));
    memset(s_mixR, 0, sizeof(s_mixR));

    uint8_t activeCount = 0;

    // ------------------------------------------------------------------------
    // Tầng 1: Tổng hợp đa âm cho tối đa MAX_POLYPHONY (8) voice
    // ------------------------------------------------------------------------
    for (int vi = 0; vi < MAX_POLYPHONY; ++vi) {
        Voice& v = s_voices[vi];
        if (!v.active) {
            continue;
        }

        for (uint16_t i = 0; i < AUDIO_BLOCK_FRAMES; ++i) {
            float osc = 0.0f;
            float panModL = 1.0f;
            float panModR = 1.0f;

            switch (v.inst) {
            case Instrument::GrandPiano: {
                // Trộn 2 dây chính (ấm + sáng) và hài bậc 2 lệch inharmonicity giảm dần theo filtEnv
                float w1 = lookupTable(s_wtPianoWarm, v.ph1);
                float w2 = lookupTable(s_wtPianoBright, v.ph2);
                float w3 = lookupTable(s_wtSine, v.ph3); // Hài 2 lệch inharmonicity
                float raw = (0.58f * w1 + 0.36f * w2 + 0.14f * w3 * (0.25f + 0.75f * v.filtEnv));

                // Bộ lọc thông thấp 2 cực nối tiếp (-12 dB/oct) khép dần theo đường bao filtEnv
                float alpha = v.filtBase + v.filtSpan * v.filtEnv;
                v.lp1 += alpha * (raw - v.lp1);
                v.lp2 += alpha * (v.lp1 - v.lp2);
                osc = v.lp2;
                v.filtEnv *= v.kFilt;
                break;
            }

            case Instrument::ElectricPiano: {
                // Điều biến pha FM (carrier sin bị lệch pha bởi modulator 1:1) + chuông thanh rung (tine) 7:1
                // Hằng số 340,000,000 (~0.5 rad * 2^32 / 2*pi) quy đổi độ sâu FM sang độ lệch pha 32-bit
                float mod = lookupTable(s_wtSine, v.ph2);
                float fmIdx = v.filtBase + v.filtSpan * v.filtEnv;
                uint32_t pm = v.ph1 + (uint32_t)(int32_t)(mod * fmIdx * 340000000.0f);
                float body = lookupTable(s_wtSine, pm);
                float tine = lookupTable(s_wtSine, v.ph3) * v.filtEnv * 0.18f;
                osc = body * 0.88f + tine;
                v.filtEnv *= v.kFilt;

                // Tremolo stereo đảo pha nhẹ (±14%) giữa kênh L và R bằng LFO 4.4 Hz
                float lfo = lookupTable(s_wtSine, v.lfoPh);
                v.lfoPh += v.lfoInc;
                panModL = 1.0f + 0.14f * lfo;
                panModR = 1.0f - 0.14f * lfo;
                break;
            }

            case Instrument::PipeOrgan: {
                // Trộn ống chính 8' + sub-octave 16' + hàng ống chorus qua lọc thông thấp 1 cực cố định
                float o1 = lookupTable(s_wtOrgan, v.ph1);
                float o2 = lookupTable(s_wtSine, v.ph2);  // Sub 16'
                float o3 = lookupTable(s_wtOrgan, v.ph3); // Chorus
                float raw = 0.50f * o1 + 0.24f * o2 + 0.26f * o3;
                v.lp1 += v.filtBase * (raw - v.lp1);
                osc = v.lp1;

                // Hiệu ứng loa xoay stereo nhẹ (±8%) ở 5.6 Hz
                float lfo = lookupTable(s_wtSine, v.lfoPh);
                v.lfoPh += v.lfoInc;
                panModL = 1.0f + 0.08f * lfo;
                panModR = 1.0f - 0.08f * lfo;
                break;
            }

            case Instrument::NylonGuitar: {
                // Kết hợp sóng sáng + sin nền + hài bậc 2 suy giảm nhanh, lọc 2 cực tạo thân gỗ ấm
                float g1 = lookupTable(s_wtPianoBright, v.ph1);
                float g2 = lookupTable(s_wtSine, v.ph2);
                float g3 = lookupTable(s_wtSine, v.ph3) * v.filtEnv * 0.22f;
                float raw = 0.56f * g1 + 0.34f * g2 + g3;
                float alpha = v.filtBase + v.filtSpan * v.filtEnv;
                v.lp1 += alpha * (raw - v.lp1);
                v.lp2 += alpha * (v.lp1 - v.lp2);
                osc = v.lp2;
                v.filtEnv *= v.kFilt;
                break;
            }

            case Instrument::WarmStrings: {
                // Trung bình 3 bộ dao động dây lệch ±7 cent qua bộ lọc thông thấp 2 cực mở rộng dịu
                float s1 = lookupTable(s_wtStrings, v.ph1);
                float s2 = lookupTable(s_wtStrings, v.ph2);
                float s3 = lookupTable(s_wtStrings, v.ph3);
                float raw = (s1 + s2 + s3) * 0.3333f;
                float alpha = v.filtBase + v.filtSpan * v.filtEnv;
                v.lp1 += alpha * (raw - v.lp1);
                v.lp2 += alpha * (v.lp1 - v.lp2);
                osc = v.lp2;
                v.filtEnv *= v.kFilt;
                break;
            }

            case Instrument::MusicBox:
            default: {
                // Tổng hợp FM chuông tỉ lệ 3:1 (hệ số lệch pha 260,000,000) + hài ánh kim 4.02x
                float mod = lookupTable(s_wtSine, v.ph2);
                float fmIdx = v.filtBase + v.filtSpan * v.filtEnv;
                uint32_t pm = v.ph1 + (uint32_t)(int32_t)(mod * fmIdx * 260000000.0f);
                float bell = lookupTable(s_wtSine, pm);
                float chime = lookupTable(s_wtSine, v.ph3) * v.filtEnv * 0.28f;
                osc = bell * 0.80f + chime;
                v.filtEnv *= v.kFilt;
                break;
            }
            }

            // Đường bao biên độ (hỗ trợ cả nhạc cụ gõ tự tắt và nhạc cụ ngân giữ vô hạn khi đè phím)
            float env = (v.e1 + v.e2) * v.rel;
            v.e1 *= v.k1;
            if (v.sustain <= 0.0f) {
                v.e2 *= v.k2;
            }
            if (v.released) {
                v.rel *= v.kRel;
            }
            // Nội suy tuyến tính từ mức cũ (attackFrom) lên env mục tiêu trong pha attack để loại bỏ click
            if (v.attackPos < 1.0f) {
                env = v.attackFrom + (env - v.attackFrom) * v.attackPos;
                v.attackPos += v.attackInc;
            }

            // Tiếng nỉ búa gõ / móng gảy đầu nốt: nhiễu trắng LCG 32-bit qua lọc thông thấp 1 cực
            float thump = 0.0f;
            if (v.noiseEnv > 1e-4f && v.noiseGain > 0.0f) {
                s_noiseSeed = s_noiseSeed * 1664525UL + 1013904223UL;
                float n = (float)(int32_t)s_noiseSeed * (1.0f / 2147483648.0f);
                v.noiseLp += v.noiseLpCoeff * (n - v.noiseLp);
                thump = v.noiseLp * v.noiseEnv * v.noiseGain;
                v.noiseEnv *= v.kNoise;
            }

            // Trộn giọng vào 2 bus nổi L/R theo hệ số pan tĩnh và biến điệu pan động (LFO)
            float s = (osc * env + thump) * v.gain;
            s_mixL[i] += s * v.gainL * panModL;
            s_mixR[i] += s * v.gainR * panModR;

            // Tịnh tiến 3 bộ tích lũy pha 32-bit (tràn tự nhiên modulo 2^32)
            v.ph1 += v.inc1;
            v.ph2 += v.inc2;
            v.ph3 += v.inc3;
            v.level = env;

            // Tự động thu hồi slot khi đường bao tắt dưới ngưỡng -70 dBFS (3e-4) sau pha attack
            if (v.attackPos >= 1.0f &&
                ((v.released && env < 3e-4f) || (v.sustain <= 0.0f && (v.e1 + v.e2) < 3e-4f))) {
                v.active = false;
                break;
            }
        }

        if (v.active) {
            activeCount++;
        }
    }

    s_activeVoices.store(activeCount);

    // ------------------------------------------------------------------------
    // Tầng 2: Nạp tham số mục tiêu cho khối (âm lượng, reverb, metronome)
    // ------------------------------------------------------------------------
    float volNorm = (float)s_volumePct.load() / 100.0f;
    float targetGain = volNorm * volNorm; // Đáp tuyến bình phương khớp độ nhạy thính giác

    uint8_t instIdx = clampv<uint8_t>(
        s_instrumentIdx.load(std::memory_order_relaxed),
        0,
        (uint8_t)Instrument::Count - 1
    );
    // Tỉ lệ reverb người dùng (50% = 1.0x mặc định của từng nhạc cụ), giới hạn trần wet = 0.62
    float revScale = (float)s_reverbPct.load(std::memory_order_relaxed) / 50.0f;
    float targetWet = clampv<float>(kInstReverbWet[instIdx] * revScale, 0.0f, 0.62f);

    // Phát hiện sườn lên/xuống của Metronome: bật lên đánh ngay phách mạnh đầu ô nhịp (beat 0)
    bool metroOn = s_metronomeOn.load(std::memory_order_acquire);
    if (metroOn && !s_metroPrevOn) {
        s_metroCountdown = 0;
        s_metroCurBeat = 0;
    } else if (!metroOn) {
        s_metroClickLeft = 0;
    }
    s_metroPrevOn = metroOn;
    uint16_t bpm = clampv<uint16_t>(s_metroBpm.load(std::memory_order_relaxed), TEMPO_MIN, TEMPO_MAX);
    uint32_t samplesPerBeat = (SAMPLE_RATE * 60UL) / (uint32_t)bpm;

    // Tham số Stereo Hall Reverb nửa tần số 22.05 kHz (nội suy tuyến tính ra 44.1 kHz)
    const float revFb = 0.78f;   // Hệ số hồi tiếp tạo độ ngân phòng hòa nhạc
    const float revDamp = 0.42f; // Hệ số suy hao tần số cao trong vòng lặp comb
    float revCurL = s_revPrevL;
    float revCurR = s_revPrevR;

    // ------------------------------------------------------------------------
    // Tầng 3: Xử lý hậu kỳ từng mẫu (Reverb 22.05 kHz -> Metronome -> Limiter -> Soft-Clip)
    // ------------------------------------------------------------------------
    for (uint16_t i = 0; i < AUDIO_BLOCK_FRAMES; ++i) {
        // Làm mượt 1 cực (tau ~22.6 ms) giúp thay đổi âm lượng & reverb không gây tiếng sột soạt
        s_masterGain += (targetGain - s_masterGain) * 0.001f;
        s_revWetSmooth += (targetWet - s_revWetSmooth) * 0.001f;

        float dryL = s_mixL[i];
        float dryR = s_mixR[i];
        float rL, rR;

        // Xử lý Stereo Schroeder Reverb ở nửa tần số (22.05 kHz):
        // - Mẫu chẵn: lấy trung bình 2 mẫu liên tiếp (decimation 2x chống aliasing nhẹ), trộn chéo
        //   stereo (75% cùng bên + 25% đối bên), chạy 4 Comb song song + 2 Allpass nối tiếp và
        //   xuất giá trị nội suy giữa mẫu 22.05 kHz trước và mới.
        // - Mẫu lẻ  : xuất thẳng giá trị mới và lưu làm mẫu trước cho chu kỳ tiếp theo.
        if ((i & 1U) == 0U) {
            float avgL = (dryL + s_mixL[i + 1U]) * 0.5f;
            float avgR = (dryR + s_mixR[i + 1U]) * 0.5f;
            float revInL = (avgL * 0.75f + avgR * 0.25f) * 0.30f;
            float revInR = (avgR * 0.75f + avgL * 0.25f) * 0.30f;

            float cL = processComb(s_combL[0], revInL, revFb, revDamp)
                     + processComb(s_combL[1], revInL, revFb, revDamp)
                     + processComb(s_combL[2], revInL, revFb, revDamp)
                     + processComb(s_combL[3], revInL, revFb, revDamp);
            float cR = processComb(s_combR[0], revInR, revFb, revDamp)
                     + processComb(s_combR[1], revInR, revFb, revDamp)
                     + processComb(s_combR[2], revInR, revFb, revDamp)
                     + processComb(s_combR[3], revInR, revFb, revDamp);

            revCurL = processAllpass(s_apL[1], processAllpass(s_apL[0], cL * 0.28f));
            revCurR = processAllpass(s_apR[1], processAllpass(s_apR[0], cR * 0.28f));
            rL = (s_revPrevL + revCurL) * 0.5f;
            rR = (s_revPrevR + revCurR) * 0.5f;
        } else {
            rL = revCurL;
            rR = revCurR;
            s_revPrevL = revCurL;
            s_revPrevR = revCurR;
        }

        // Tiếng gõ nhịp Metronome chuẩn mẫu, khô gọn sắc nét (trộn sau reverb để không bị vang nhòe)
        float metroSample = 0.0f;
        if (metroOn) {
            if (s_metroCountdown == 0) {
                bool downbeat = (s_metroCurBeat == 0); // Phách 0 mạnh (1320 Hz, ~14 ms), phách 1..3 nhẹ (920 Hz, ~10.4 ms)
                s_metroBeat.store(s_metroCurBeat, std::memory_order_relaxed);
                s_metroCurBeat = (uint8_t)((s_metroCurBeat + 1U) & 3U);
                s_metroCountdown = samplesPerBeat;
                s_metroClickLeft = downbeat ? 620U : 460U;
                s_metroPh = 0;
                const double fClick = downbeat ? 1320.0 : 920.0;
                s_metroInc = (uint32_t)(fClick * (4294967296.0 / (double)SAMPLE_RATE));
                s_metroEnv = downbeat ? 0.24f : 0.16f;
                s_metroDecay = downbeat ? 0.992f : 0.990f;
            }
            s_metroCountdown--;
            if (s_metroClickLeft > 0) {
                metroSample = lookupTable(s_wtSine, s_metroPh) * s_metroEnv;
                s_metroPh += s_metroInc;
                s_metroEnv *= s_metroDecay;
                s_metroClickLeft--;
            }
        }

        // Trộn tín hiệu khô/ướt (giảm nhẹ phần khô khi wet tăng để giữ tổng âm lượng ổn định)
        float wet = s_revWetSmooth;
        float dry = 1.0f - 0.35f * wet;
        float l = (dryL * dry + rL * wet + metroSample) * s_masterGain;
        float r = (dryR * dry + rR * wet + metroSample) * s_masterGain;

        // Bộ giới hạn đỉnh stereo liên kết (Linked Peak Limiter):
        // Tấn công nhanh (coeff = 0.02, ~1.1 ms) và nhả chậm (coeff = 0.0002, ~113 ms),
        // bắt đầu nén mượt khi đỉnh vượt ngưỡng 0.82 để bảo vệ loa khi đánh hợp âm dày.
        float absL = fabsf(l);
        float absR = fabsf(r);
        float peak = (absL > absR) ? absL : absR;
        float coeff = (peak > s_limEnv) ? 0.02f : 0.0002f;
        s_limEnv += (peak - s_limEnv) * coeff;
        float gr = (s_limEnv > 0.82f) ? (0.82f / s_limEnv) : 1.0f;

        l *= gr;
        r *= gr;

        // Nén mềm bậc 3 chống cắt ngọn cứng (hard clip), chừa dự phòng 5% headroom ra PCM 16-bit
        float outL = clampv<float>(softClip(l), -1.0f, 1.0f) * 0.95f * 32767.0f;
        float outR = clampv<float>(softClip(r), -1.0f, 1.0f) * 0.95f * 32767.0f;

        out[i * 2] = (int16_t)outL;
        out[i * 2 + 1] = (int16_t)outR;
    }
}
