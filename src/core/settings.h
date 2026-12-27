/**
 * @file settings.h
 * @brief Giao diện quản lý cấu hình người dùng lưu bền vững trên NVS (Flash).
 *
 * Kiến trúc lưu trữ RAM-first + Deferred Flash Write:
 * - Bản sao làm việc của mọi thông số được giữ trong biến nguyên tử (std::atomic) trên RAM:
 *   tất cả các hàm đọc/ghi (getter/setter) đều không khóa (lock-free), không chặn (non-blocking)
 *   và an toàn đa luồng từ mọi FreeRTOS task (kể cả AudioTask trên Core 0).
 * - Khi người dùng chỉnh thông số, caller gọi requestSave() để đánh dấu trạng thái "dirty".
 *   Thao tác ghi thật xuống SPI Flash được gom nhóm và hoãn bởi service() nhằm giảm hao mòn
 *   Flash (wear leveling) và tránh khóa cache Flash khi Audio Engine đang phát âm thanh.
 *
 * Quy tắc ngữ cảnh gọi (Thread-safety & Core context):
 * - Mọi getter/setter và requestSave(): an toàn khi gọi từ bất kỳ task nào trên Core 0 / Core 1.
 * - begin(), service(), saveNow(), factoryReset(): CHỈ được gọi từ UiTask (Core 1) hoặc trong
 *   setup() trước khi khởi tạo các FreeRTOS task (vì đối tượng Preferences không thread-safe).
 */

#pragma once

#include <stdint.h>

namespace Settings {

// ============================================================================
// KHỞI TẠO NVS
// ============================================================================

/**
 * @brief Mở namespace NVS ("piano") và nạp toàn bộ thông số vào bộ đệm RAM.
 *
 * Nếu phát hiện phiên bản lược đồ NVS (schema version) chưa khớp, tự động khởi tạo
 * và ghi bộ giá trị mặc định xuống Flash. Chỉ gọi một lần trong setup().
 */
void begin();

// ============================================================================
// ĐỌC / GHI THÔNG SỐ TRONG RAM (LOCK-FREE, THREAD-SAFE, KHÔNG CHẶN)
// Các setter tự động kẹp giá trị vào dải hợp lệ trong config.h nhưng KHÔNG tự ghi Flash;
// cần gọi thêm requestSave() nếu muốn lưu bền vững qua chu kỳ tắt/mở nguồn.
// ============================================================================

/// Đọc âm lượng tổng hiện tại (VOL_MIN..VOL_MAX, đơn vị %).
uint8_t volume();
/// Đặt âm lượng tổng trong RAM (tự kẹp trong VOL_MIN..VOL_MAX).
void setVolume(uint8_t v);

/// Đọc độ sáng dải LED phím hiện tại (LED_BRI_MIN..LED_BRI_MAX, đơn vị %).
uint8_t ledBrightness();
/// Đặt độ sáng dải LED phím trong RAM (tự kẹp trong LED_BRI_MIN..LED_BRI_MAX).
void setLedBrightness(uint8_t v);

/// Đọc độ sáng đèn nền LCD khi hoạt động (LCD_BRI_MIN..LCD_BRI_MAX, đơn vị %).
uint8_t lcdBrightness();
/// Đặt độ sáng đèn nền LCD trong RAM (tự kẹp trong LCD_BRI_MIN..LCD_BRI_MAX).
void setLcdBrightness(uint8_t v);

/// Đọc tốc độ nhịp Tempo cho Demo và Metronome (TEMPO_MIN..TEMPO_MAX, đơn vị BPM).
uint16_t tempo();
/// Đặt tốc độ nhịp Tempo trong RAM (tự kẹp trong TEMPO_MIN..TEMPO_MAX).
void setTempo(uint16_t bpm);

/// Đọc chế độ chơi hiện tại (0 = FreePlay, 1 = Practice, 2 = Demo).
uint8_t mode();
/// Đặt chế độ chơi trong RAM (tự kẹp trong 0..2).
void setMode(uint8_t m);

/// Đọc chỉ số bài hát đang chọn (0..SONG_COUNT-1).
uint8_t song();
/// Đặt chỉ số bài hát đang chọn trong RAM (tự kẹp theo SONG_COUNT).
void setSong(uint8_t s);

/// Đọc chỉ số nhạc cụ đang chọn (0..INSTRUMENT_COUNT-1).
uint8_t instrument();
/// Đặt chỉ số nhạc cụ trong RAM (tự kẹp trong 0..INSTRUMENT_COUNT-1).
void setInstrument(uint8_t inst);

/// Đọc chủ đề giao diện màn hình LCD: 0 = Tối (Dark, mặc định), 1 = Sáng (Light).
uint8_t uiTheme();
/// Đặt chủ đề giao diện màn hình LCD trong RAM (tự kẹp 0..1).
void setUiTheme(uint8_t theme);

/// Đọc độ dịch quãng tám cho bàn phím 37 phím (OCTAVE_MIN..OCTAVE_MAX; mặc định 0 = C3..C6).
int8_t octaveShift();
/// Đặt độ dịch quãng tám trong RAM (tự kẹp trong OCTAVE_MIN..OCTAVE_MAX).
void setOctaveShift(int8_t oct);

/// Đọc mức độ vang Stereo Hall Reverb (REVERB_MIN..REVERB_MAX, đơn vị %; mặc định 50%).
uint8_t reverbLevel();
/// Đặt mức độ vang Stereo Hall Reverb trong RAM (tự kẹp trong REVERB_MIN..REVERB_MAX).
void setReverbLevel(uint8_t pct);

// ============================================================================
// ĐỒNG BỘ XUỐNG FLASH NVS (DEFERRED WRITE & FACTORY RESET)
// ============================================================================

/**
 * @brief Đánh dấu cấu hình đã thay đổi và đặt lại mốc thời gian hoãn ghi Flash.
 *
 * An toàn khi gọi từ bất kỳ task nào (UI, USB-CDC CLI, MQTT). Nếu người dùng
 * chỉnh liên tục, bộ đếm trễ sẽ trượt theo lần gọi gần nhất để gom thành một lần ghi.
 */
void requestSave();

/**
 * @brief Kiểm tra điều kiện hoãn ghi và thực thi lưu xuống Flash khi thích hợp.
 *
 * Chỉ gọi định kỳ từ UiTask (Core 1).
 * @param nowMs     Thời điểm hiện tại tính theo millis().
 * @param audioIdle true nếu Audio Engine không còn giọng nào đang phát (ưu tiên ghi lúc rảnh).
 */
void service(uint32_t nowMs, bool audioIdle);

/**
 * @brief Ghi ngay toàn bộ thông số hiện tại trong RAM xuống phân vùng NVS.
 *
 * Chỉ gọi từ UiTask hoặc trong setup() (gây tạm dừng Flash cache trong vài ms).
 */
void saveNow();

/**
 * @brief Khôi phục toàn bộ thông số về giá trị mặc định gốc và ghi ngay xuống Flash.
 *
 * Chỉ gọi từ UiTask hoặc trong setup().
 */
void factoryReset();

} // namespace Settings
