/**
 * @file config.h
 * @brief Bảng hằng số cấu hình trung tâm cho Đàn Piano Số ESP32-S3 (PCB Rev 6/7).
 *
 * Bao gồm toàn bộ định nghĩa phần cứng, tham số thời gian thực và cấu hình hệ thống:
 * - Bản đồ chân GPIO trên mô-đun ESP32-S3-WROOM-1 (N16R8 / N8R8):
 *   + Bus I2C0 (GPIO 21 SDA, GPIO 47 SCL, điện trở kéo lên 4.7kΩ, 100 kHz):
 *     dùng chung giữa RTC DS1307Z+ (0x68) và IC mở rộng ma trận phím PCF8575 (0x20).
 *   + Bus I2S0 (GPIO 38 BCLK, GPIO 39 DIN, GPIO 40 LRC) + GPIO 41 AMP_MUTE:
 *     xuất âm thanh stereo 16-bit 44.1 kHz sang DAC PCM5102A -> ampli Class-D PAM8406DR.
 *   + Bus SPI2 / HSPI (GPIO 9..13, write-only) + GPIO 14 LEDC PWM:
 *     màn hình LCD TFT 2.4" ILI9341 độ phân giải 320x240 ngang.
 *   + Bus FSPI độc lập (GPIO 4..7): khe cắm thẻ nhớ microSD (tách riêng bus LCD).
 *   + LED phím (GPIO 16): chuỗi 37 LED WS2812D-F5 qua IC dịch mức 74AHCT1G125.
 *   + Native USB OTG (GPIO 19 D-, GPIO 20 D+): Composite USB-MIDI + USB-CDC + DFU.
 *   + Chân dành riêng: GPIO 35, 36, 37 cho Octal PSRAM (cấm sử dụng, để NC);
 *     GPIO 0 (nút BOOT), GPIO 45, 46 là chân strapping (để NC).
 * - Thông số phân bổ FreeRTOS task trên Dual-Core (Core 0: Audio; Core 1: Input/USB/LED/UI/Power/Net).
 * - Dải giới hạn hợp lệ cho các thông số NVS và cấu hình mặc định mạng/OTA.
 *
 * Ngữ cảnh sử dụng:
 * - Header chỉ chứa hằng số biên dịch (compile-time constants), enum và hàm tiện ích
 *   inline không trạng thái — an toàn khi include từ mọi file C/C++ và mọi core.
 */

#pragma once

#include <Arduino.h>
#include <stddef.h>
#include <stdint.h>

// Tự động nạp header kiểm tra phiên bản Arduino-ESP32 nếu trình biên dịch hỗ trợ
#if defined(__has_include)
#if __has_include(<esp_arduino_version.h>)
#include <esp_arduino_version.h>
#endif
#endif

// Chặn biên dịch nhầm trên Arduino-ESP32 3.x (API I2S/LEDC/USB đã thay đổi so với 2.0.x)
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
#error "Can Arduino-ESP32 2.0.x (espressif32@6.x)"
#endif

// ============================================================================
// PHIÊN BẢN FIRMWARE & HÀM TIỆN ÍCH CHUNG
// ============================================================================

// Chuỗi phiên bản firmware hiển thị trên màn hình boot, UI About, CLI và bản tin MQTT/OTA
static const char* const FW_VERSION_STR = "2.1.0-test";

/**
 * @brief Giới hạn giá trị v nằm trong đoạn đóng [lo, hi] (chuẩn C++11).
 *
 * Tránh xung đột với macro min()/max() của Arduino và không đánh giá tham số nhiều lần
 * ngoài một phép so sánh sạch kiểu.
 */
template <typename T>
static inline T clampv(T v, T lo, T hi) {
    return (v < lo) ? lo : ((v > hi) ? hi : v);
}

// ============================================================================
// 1. MA TRẬN PHÍM PCF8575 (0x20) 6x7 & NÚT NGUỒN/CẤU HÌNH TRỰC TIẾP GPIO2 (REV 6/7)
//    - Port 0 (P00..P05): ROW_0..ROW_5 (bit 0..5).
//    - Port 1 (P10..P16): COL_0..COL_6 (bit 8..14).
//    - 37 phím đàn (C3..C6): ánh xạ tuyến tính row = k / 7, col = k % 7 (Hàng 0..4 đủ 35 phím
//      + Hàng 5 Cột 0..1 là 2 phím B5, C6).
//    - 4 nút UI trên Hàng 5: COL_2 = MENU, COL_3 = UP, COL_4 = DOWN, COL_5 = SELECT.
// ============================================================================

static const uint8_t MATRIX_ROWS = 6;                            // Số hàng quét của ma trận phím
static const uint8_t MATRIX_COLS = 7;                            // Số cột đọc của ma trận phím
static const uint8_t ROW_PINS[MATRIX_ROWS] = {0, 1, 2, 3, 4, 5}; // Chỉ số bit hàng trên PCF8575 (P00..P05)
static const uint8_t COL_PINS[MATRIX_COLS] = {8, 9, 10, 11, 12, 13, 14}; // Chỉ số bit cột trên PCF8575 (P10..P16)

static const uint8_t NUM_PIANO_KEYS = 37; // Tổng số phím đàn vật lý (từ C3 đến C6, 3 quãng tám + 1 nốt)
static const uint8_t MIDI_NOTE_BASE = 48; // Mã nốt MIDI gốc ứng với phím 0 (48 = C3)

static const int BTN_CONFIG_PIN = 2;              // Nút CONFIG/PWR trực tiếp active-LOW kiêm chân đọc trạng thái nút nguồn mềm (hoán đổi rev6/main_v2)
static const int KEY_INT_PIN = 48;                // Chân ngắt INT# của PCF8575 (open-drain, active-LOW khi trạng thái ngõ vào đổi)
static const uint32_t BTN_POWEROFF_HOLD_MS = 2000; // Thời gian nhấn giữ nút PWR (ms) để thực hiện tắt nguồn mềm

/**
 * @brief Định danh 5 nút điều khiển giao diện người dùng (UI).
 *
 * Gồm 4 nút nằm trên Hàng 5 của ma trận PCF8575 (COL_2..COL_5) và 1 nút
 * CONFIG/PWR đọc trực tiếp trên GPIO2 (BTN_CONFIG_PIN).
 */
enum UiButton : uint8_t {
    BTN_MENU = 0,   // Hàng 5, Cột 2 — Mở/đóng menu chính hoặc quay lại
    BTN_CONFIG = 1, // GPIO2 trực tiếp (active-LOW) — Cài đặt nhanh / giữ 2 giây để tắt nguồn
    BTN_UP = 2,     // Hàng 5, Cột 3 — Di chuyển lên / tăng giá trị
    BTN_DOWN = 3,   // Hàng 5, Cột 4 — Di chuyển xuống / giảm giá trị
    BTN_SEL = 4,    // Hàng 5, Cột 5 — Chọn / xác nhận / phát-tạm dừng Demo
    BTN_COUNT = 5   // Tổng số nút UI dùng để kiểm tra biên và cấp phát mảng
};

// Tham số chống dội (debounce), tự động lặp (auto-repeat 2 cấp) và chu kỳ quét
static const uint16_t KEY_DEBOUNCE_MS = 5;            // Thời gian chống dội phím đàn (5 ms — đủ nhanh cho thao tác đánh nốt liên tiếp)
static const uint16_t BTN_DEBOUNCE_MS = 20;           // Thời gian chống dội nút bấm UI (20 ms — lọc nhiễu cơ khí nút tact switch)
static const uint16_t AUTOREPEAT_DELAY_MS = 450;      // Độ trễ trước khi bắt đầu tự động lặp khi giữ nút UP/DOWN (ms)
static const uint16_t AUTOREPEAT_RATE_MS = 90;        // Chu kỳ lặp mức chuẩn (~11 lần/giây)
static const uint16_t AUTOREPEAT_FAST_AFTER_MS = 1500; // Sau khi giữ quá 1.5 giây thì chuyển sang tốc độ lặp nhanh
static const uint16_t AUTOREPEAT_FAST_RATE_MS = 40;   // Chu kỳ lặp nhanh (25 lần/giây) giúp cuộn/chỉnh tham số nhanh
static const uint16_t MATRIX_SETTLE_US = 4;           // Thời gian chờ ổn định điện áp đường hàng ma trận trước khi đọc cột (µs)
static const uint16_t SCAN_PERIOD_MS = 10;            // Chu kỳ quét ma trận phím qua I2C0 ở trạng thái Active (100 Hz)
static const uint16_t INPUT_MIDI_TICK_MS = 2;         // Chu kỳ vòng lặp InputTask xả hàng đợi MIDI mỗi 2 ms (I2C ma trận vẫn giữ 10 ms)

// ============================================================================
// 2. KHỐI ÂM THANH 5V (DAC I2S PCM5102A + AMPLI CLASS-D PAM8406DR)
// ============================================================================

static const int PIN_I2S_BCLK = 38; // Xung nhịp bit I2S (Bit Clock)
static const int PIN_I2S_LRC = 40;  // Xung chọn kênh trái/phải I2S (Word Select / LRCK)
static const int PIN_I2S_DIN = 39;  // Dữ liệu âm thanh nối tiếp I2S (Data Out từ ESP32-S3 sang PCM5102A)
static const int AMP_MUTE_PIN = 41; // Điều khiển bật/tắt ampli Class-D: HIGH = mở loa, LOW = tắt tiếng (mute)

static const uint32_t AMP_UNMUTE_DELAY_MS = 500; // Độ trễ sau khi I2S DMA chạy ổn định trước khi mở loa (chống tiếng bụp DC)
static const uint32_t SAMPLE_RATE = 44100;       // Tần số lấy mẫu âm thanh chuẩn CD (44.1 kHz)
static const uint16_t AUDIO_BLOCK_FRAMES = 128;  // Số mẫu stereo tổng hợp mỗi lượt (~2.90 ms/block ở 44.1 kHz)
static const int I2S_DMA_BUF_COUNT = 8;          // Số bộ đệm DMA vòng tròn của I2S0 (tổng độ trễ đệm ~23.2 ms)
static const int I2S_DMA_BUF_LEN = 128;          // Độ dài mỗi bộ đệm DMA (tính theo số frame stereo)
static const uint8_t MAX_POLYPHONY = 8;          // Số giọng phát đồng thời tối đa (8-voice polyphony)
static const uint8_t KEY_VELOCITY = 100;         // Lực đánh mặc định (MIDI velocity 0..127) cho phím vật lý không cảm biến lực
static const uint8_t DEMO_VELOCITY = 90;         // Lực đánh mặc định cho các nốt phát tự động ở chế độ Demo
static const uint16_t AUDIO_QUEUE_LEN = 128;     // Độ sâu hàng đợi lệnh gửi sang AudioTask (Core 0)
static const uint16_t APP_CMD_QUEUE_LEN = 256;   // Độ sâu hàng đợi lệnh gửi vào AppController (đủ lớn chịu hợp âm/dòng MIDI dày)

// ============================================================================
// 3. DẢI LED WS2812D-F5 (37 LED THEO PHÍM ĐÀN) & KHE THẺ NHỚ MICROSD (FSPI)
// ============================================================================

static const int PIN_LED_DATA = 16; // Chân tín hiệu dữ liệu 1-wire cho dải LED WS2812D-F5 (qua mạch dịch mức 74AHCT1G125)
static const uint8_t NUM_LEDS = 37; // Số LED tương ứng 1-1 với 37 phím đàn (C3..C6)

// Bus FSPI dành riêng cho khe cắm thẻ nhớ microSD trên bo mạch; màn hình LCD chạy độc lập trên HSPI
static const int PIN_SD_CS = 4;    // Chip Select thẻ microSD (active-LOW)
static const int PIN_SD_MISO = 7;  // Master In Slave Out (DO từ thẻ SD)
static const int PIN_SD_MOSI = 5;  // Master Out Slave In (DI vào thẻ SD)
static const int PIN_SD_SCLK = 6;  // Xung nhịp SPI cho thẻ microSD

static const bool LED_REVERSE = false;        // Đổi thành true nếu dây LED hàn ngược thứ tự từ C6 -> C3
static const uint8_t LED_MAX_VALUE = 200;     // Giới hạn độ sáng tối đa (0..255) để giới hạn dòng đỉnh bảo vệ nguồn 5V
static const uint16_t LED_FRAME_MS = 20;      // Chu kỳ cập nhật khung hình LED (20 ms = 50 FPS)
static const uint8_t LED_LOWBAT_CAP_PCT = 20; // Tự hạ trần độ sáng LED xuống 20% khi pin yếu để kéo dài thời gian sử dụng

// Bảng màu RGB 24-bit (0xRRGGBB) cho các trạng thái phản hồi trên dải LED phím
static const uint32_t COLOR_FREE = 0x0050FF;    // Xanh dương — màu mặc định chế độ chơi tự do (FreePlay)
static const uint32_t COLOR_TARGET = 0x00FF28;  // Xanh lá — chỉ dẫn nốt chờ bấm trong chế độ Practice
static const uint32_t COLOR_CORRECT = 0x00FFB4; // Xanh ngọc — phản hồi bấm đúng trong chế độ Practice
static const uint32_t COLOR_WRONG = 0x800000;   // Đỏ nhẹ — nháy cảnh báo bấm sai trong chế độ Practice
static const uint32_t COLOR_DEMO = 0xFF8C00;    // Cam — chiếu sáng phím đang tự phát trong chế độ Demo

// ============================================================================
// 4. MÀN HÌNH LCD TFT 2.4" ILI9341 (320x240 NGANG, SPI2 WRITE-ONLY)
// ============================================================================

static const int PIN_LCD_MOSI = 12; // Dữ liệu SPI ghi ra LCD (không dùng MISO do cấu hình write-only)
static const int PIN_LCD_SCLK = 13; // Xung nhịp SPI2 cho LCD (40 MHz)
static const int PIN_LCD_CS = 9;    // Chip Select màn hình LCD (active-LOW)
static const int PIN_LCD_DC = 11;   // Data/Command select (HIGH = dữ liệu pixel, LOW = lệnh ILI9341)
static const int PIN_LCD_RST = 10;  // Chân reset phần cứng LCD (active-LOW)
static const int PIN_LCD_BL = 14;   // Điều khiển đèn nền LCD bằng xung PWM (LEDC)

static const uint8_t LCD_BL_LEDC_CH = 0;        // Kênh bộ định thời LEDC PWM cho đèn nền LCD
static const uint32_t LCD_BL_PWM_FREQ = 5000;   // Tần số PWM 5 kHz (tránh nhấp nháy mắt thường và tránh rít cuộn cảm)
static const uint8_t LCD_BL_PWM_RES = 8;        // Độ phân giải PWM 8-bit (duty cycle 0..255)
static const uint8_t LCD_IDLE_DIM_PCT = 12;     // Độ sáng màn hình khi ngủ bằng Pin (12%, vẫn thấy rõ Logo + Giờ)
static const uint8_t LCD_IDLE_USB_DIM_PCT = 22; // Độ sáng màn hình khi ở chế độ đồng hồ chờ khi ngủ lúc cắm nguồn USB-C (22%)

static const int16_t SCREEN_W = 320;        // Chiều rộng màn hình ở hướng ngang (pixel)
static const int16_t SCREEN_H = 240;        // Chiều cao màn hình ở hướng ngang (pixel)
static const int16_t TOPBAR_H = 24;         // Chiều cao thanh trạng thái trên cùng (pixel)
static const uint32_t UI_FRAME_MIN_MS = 30; // Chu kỳ vẽ khung tối thiểu (30 ms -> ~33.3 FPS, ổn định trên SPI 40 MHz)
static const uint32_t UI_TASK_PERIOD_MS = 5; // Chu kỳ đánh thức UiTask xử lý hàng đợi nút bấm và đồng bộ trạng thái (ms)

// Kiểm tra tĩnh tại thời điểm biên dịch: bảo đảm chân cấu hình của thư viện TFT_eSPI trong platformio.ini khớp hoàn toàn config.h
#ifdef TFT_CS
static_assert(TFT_CS == PIN_LCD_CS && TFT_DC == PIN_LCD_DC &&
              TFT_MOSI == PIN_LCD_MOSI && TFT_SCLK == PIN_LCD_SCLK &&
              TFT_RST == PIN_LCD_RST,
              "TFT_eSPI pin settings in platformio.ini must match config.h");
#endif

// ============================================================================
// 5. QUẢN LÝ NGUỒN (PIN 1S LI-ION 3.2V-4.2V + USB 5V + SOFT-POWER LATCH)
// ============================================================================

static const int PWR_HOLD_PIN = 42;   // Chân chốt giữ nguồn mềm: HIGH = duy trì cấp nguồn, LOW = cắt nguồn hoàn toàn
static const int BAT_ADC_PIN = 1;     // Ngõ vào ADC1 đo điện áp pin Li-Ion 1S sau cầu phân áp
static const int USB_5V_DET_PIN = 15; // Chân phát hiện nguồn USB-C 5V (qua cầu phân áp 100k/100k -> ~2.5V, hoán đổi rev6/rev7)

static const float BAT_DIVIDER_RATIO = 2.0f;    // Tỉ số cầu phân áp đo pin 100kΩ / 100kΩ (qua khóa high-side AO3401A)
static const float BAT_CAL_FACTOR = 1.0f;       // Hệ số hiệu chỉnh sai số ADC/điện trở thực tế bằng đồng hồ VOM
static const float BAT_LOW_V = 3.40f;           // Ngưỡng điện áp kích hoạt cảnh báo pin yếu và hạ trần LED (V)
static const float BAT_LOW_RECOVER_V = 3.55f;   // Ngưỡng phục hồi thoát cảnh báo pin yếu (hysteresis 150 mV chống dao động)
static const float BAT_PRESENT_MIN_V = 2.50f;   // Ngưỡng tối thiểu để nhận diện có gắn pin (dưới 2.5V coi như chạy nguồn USB không pin)
static const uint32_t IDLE_TIMEOUT_MS = 60000;  // Thời gian không có thao tác để tự chuyển vào chế độ ngủ (60 giây)
static const uint32_t AUTO_POWEROFF_SLEEP_MS = 15UL * 60UL * 1000UL; // Tự cắt nguồn hẳn (PWR_HOLD LOW) sau 15 phút ngủ khi chạy bằng Pin
static const uint32_t CPU_FREQ_ACTIVE_MHZ = 240; // Tần số CPU khi hoạt động bình thường (240 MHz)
static const uint32_t CPU_FREQ_SLEEP_MHZ  = 80;  // Tần số CPU khi ngủ (80 MHz — giữ nguyên xung APB 80 MHz nên SPI/I2C/UART/LEDC/USB ổn định 100%)
static const uint32_t POWER_TASK_PERIOD_MS = 100; // Chu kỳ thực thi PowerTask (100 ms)
static const uint32_t BAT_SAMPLE_PERIOD_MS = 500; // Chu kỳ lấy mẫu và lọc điện áp pin (500 ms)

// ============================================================================
// 6. CẤU HÌNH FREERTOS TASK (PHÂN BỔ CORE, ĐỘ ƯU TIÊN, KÍCH THƯỚC STACK)
//    - Core 0: Chuyên dụng cho AudioTask thời gian thực (cùng các task BT/Wi-Fi của IDF).
//    - Core 1: Điều khiển ứng dụng theo thứ tự ưu tiên Input (5) > USB (4) > LED (3) > UI (2) > Power/Net (1).
// ============================================================================

static const BaseType_t AUDIO_TASK_CORE = 0;   // Chạy trên Core 0 tách biệt hoàn toàn với đồ họa LCD/I2C
static const UBaseType_t AUDIO_TASK_PRIO = 18; // Dưới ưu tiên BTU/BTC của Bluedroid (19-20) để không làm nghẽn kết nối BLE trên Core 0
static const uint32_t AUDIO_TASK_STACK = 6144; // Stack cho bộ tổng hợp đa âm và reverb (byte)

static const BaseType_t INPUT_TASK_CORE = 1;   // Quét phím, xử lý lệnh AppController, chạy nhịp Demo và MidiRec
static const UBaseType_t INPUT_TASK_PRIO = 5;  // Ưu tiên cao nhất trên Core 1 để độ trễ bấm phím/MIDI thấp nhất
static const uint32_t INPUT_TASK_STACK = 4096;

static const BaseType_t LED_TASK_CORE = 1;     // Kết xuất khung hình LED WS2812D
static const UBaseType_t LED_TASK_PRIO = 3;
static const uint32_t LED_TASK_STACK = 3072;

static const BaseType_t UI_TASK_CORE = 1;      // Vẽ đồ họa SPI lên màn hình ILI9341 và xử lý menu/NVS service
static const UBaseType_t UI_TASK_PRIO = 2;     // Thấp hơn Input/USB/LED để không bao giờ chặn phím hay làm rớt gói MIDI
static const uint32_t UI_TASK_STACK = 8192;    // Stack lớn cho sprite/định dạng chuỗi và thao tác ghi NVS/SD

static const BaseType_t USB_TASK_CORE = 1;     // Xử lý giao tiếp USB-MIDI và dòng lệnh USB-CDC
static const UBaseType_t USB_TASK_PRIO = 4;    // Cao hơn LedTask (3) & UiTask (2) để không bao giờ rớt gói USB-MIDI khi vẽ LCD
static const uint32_t USB_TASK_STACK = 4096;

static const BaseType_t POWER_TASK_CORE = 1;   // Giám sát pin, nguồn và cập nhật RTC
static const UBaseType_t POWER_TASK_PRIO = 1;
static const uint32_t POWER_TASK_STACK = 3072;

static const BaseType_t NET_TASK_CORE = 1;     // Kết nối Wi-Fi, MQTT client và tải cập nhật HTTP OTA
static const UBaseType_t NET_TASK_PRIO = 1;
static const uint32_t NET_TASK_STACK = 6144;   // Stack lớn cho ngăn xếp TCP/HTTP/TLS và bộ đệm tải OTA

// ============================================================================
// 7. DẢI THÔNG SỐ CẤU HÌNH NGƯỜI DÙNG & THỜI GIAN GHI TRỄ NVS
// ============================================================================

// Âm lượng tổng (%)
static const uint8_t VOL_MIN = 0;
static const uint8_t VOL_MAX = 100;
static const uint8_t VOL_STEP = 5;
static const uint8_t VOL_DEFAULT = 70;

// Độ sáng dải LED phím (%)
static const uint8_t LED_BRI_MIN = 0;
static const uint8_t LED_BRI_MAX = 100;
static const uint8_t LED_BRI_STEP = 10;
static const uint8_t LED_BRI_DEFAULT = 60;

// Độ sáng đèn nền LCD khi hoạt động (%; chặn dưới 20% tránh tối đen màn hình)
static const uint8_t LCD_BRI_MIN = 20;
static const uint8_t LCD_BRI_MAX = 100;
static const uint8_t LCD_BRI_STEP = 5;
static const uint8_t LCD_BRI_DEFAULT = 80;

// Tốc độ nhịp Tempo cho chế độ Demo & Metronome (BPM)
static const uint16_t TEMPO_MIN = 60;
static const uint16_t TEMPO_MAX = 160;
static const uint16_t TEMPO_STEP = 5;
static const uint16_t TEMPO_DEFAULT = 100;

// Độ dịch quãng tám cho bàn phím 37 phím (-2..+2 quãng tám, 0 = C3..C6)
static const int8_t OCTAVE_MIN = -2;
static const int8_t OCTAVE_MAX = 2;
static const int8_t OCTAVE_DEFAULT = 0;

// Mức hiệu ứng vang Stereo Hall Reverb (%)
static const uint8_t REVERB_MIN = 0;
static const uint8_t REVERB_MAX = 100;
static const uint8_t REVERB_STEP = 10;
static const uint8_t REVERB_DEFAULT = 50;

// Danh mục bộ tiếng nhạc cụ tổng hợp (0..5)
static const uint8_t INSTRUMENT_COUNT = 6;
static const uint8_t INSTRUMENT_DEFAULT = 0; // 0 = Grand Piano

// Thời gian hoãn ghi NVS (Flash wear-leveling & tránh gián đoạn âm thanh)
static const uint32_t SETTINGS_SAVE_DELAY_MS = 3000;  // Chờ 3 giây ổn định sau thao tác chỉnh cuối cùng mới ghi Flash
static const uint32_t SETTINGS_SAVE_FORCE_MS = 30000; // Tối đa 30 giây sẽ ép ghi ngay cả khi âm thanh chưa rảnh

// ============================================================================
// 8. ĐỒNG HỒ THỜI GIAN THỰC RTC & BUS I2C0 (DS1307Z+ + PCF8575)
// ============================================================================

static const bool RTC_USE_DS1307 = true;            // true = dùng chip DS1307Z+ (không có cảm biến nhiệt nội như DS3231)
static const int PIN_RTC_SDA = 21;                  // Chân dữ liệu bus I2C0 (kéo lên 4.7kΩ)
static const int PIN_RTC_SCL = 47;                  // Chân xung nhịp bus I2C0 (kéo lên 4.7kΩ)
static const uint8_t RTC_I2C_ADDR = 0x68;           // Địa chỉ I2C 7-bit chuẩn của DS1307/DS3231
static const uint32_t RTC_I2C_FREQ = 100000UL;      // Tần số chuẩn 100 kHz tương thích DS1307Z+ và PCF8575
static const uint16_t RTC_I2C_TIMEOUT_MS = 20;      // Timeout giao dịch I2C tránh treo task khi thiết bị không phản hồi
static const uint32_t RTC_SYNC_PERIOD_MS = 600000UL; // Chu kỳ đồng bộ lại giờ hệ thống với RTC mỗi 10 phút
static const uint32_t RTC_TEMP_PERIOD_MS = 30000UL;  // Chu kỳ đọc cảm biến nhiệt độ nội mỗi 30 giây (chỉ dùng khi gắn DS3231)

// ============================================================================
// 9. CỔNG NATIVE USB TYPE-C (GPIO19 D- / GPIO20 D+: USB-MIDI + USB-CDC)
// ============================================================================

static const int PIN_USB_DM = 19;                  // Đường dữ liệu vi sai USB D-
static const int PIN_USB_DP = 20;                  // Đường dữ liệu vi sai USB D+
#define ENABLE_USB_MIDI 1                          // Bật giao diện thiết bị USB-MIDI chuẩn lớp Audio/MIDI
#define ENABLE_USB_CDC  1                          // Bật cổng giao diện dòng lệnh nối tiếp ảo USB-CDC (CLI)
static const uint8_t USB_MIDI_CHANNEL = 0;         // Kênh MIDI phát mặc định: 0 tương ứng Channel 1 (phạm vi 0..15)
static const uint16_t USB_MIDI_TX_QUEUE_LEN = 128; // Độ sâu hàng đợi truyền gói MIDI đi ra máy tính/DAW
static const uint16_t USB_TASK_PERIOD_MS = 2;      // Chu kỳ phục vụ UsbTask (2 ms — độ trễ truyền/nhận USB-MIDI rất thấp)

// ============================================================================
// 10. BỘ KHUNG MẠNG WIFI / MQTT / HTTP OTA (MẶC ĐỊNH TẮT RF CHO TỚI KHI KÍCH HOẠT)
//     Để bật sẵn khi nạp firmware trong tương lai: đổi NET_DEFAULT_ENABLED thành 1
//     và điền WIFI SSID/PASS + MQTT URI bên dưới (hoặc cấu hình động qua CLI USB-CDC / BLE Prov).
// ============================================================================

#define NET_DEFAULT_ENABLED 0 // 0 = tắt Wi-Fi/MQTT mặc định khi khởi động để tiết kiệm RAM và pin
static const char* const NET_DEFAULT_WIFI_SSID = "";                             // SSID Wi-Fi mặc định (rỗng = chờ người dùng cấu hình)
static const char* const NET_DEFAULT_WIFI_PASS = "";                             // Mật khẩu Wi-Fi mặc định
static const char* const NET_DEFAULT_MQTT_URI  = "mqtt://broker.hivemq.com:1883"; // Địa chỉ broker MQTT mặc định
static const char* const NET_TOPIC_PREFIX      = "piano_s3";                     // Tiền tố chủ đề MQTT định danh thiết bị
static const uint32_t NET_STATUS_INTERVAL_MS   = 30000UL;                        // Chu kỳ gửi gói trạng thái thiết bị lên MQTT (30 giây)
static const uint8_t OTA_MIN_BAT_PCT           = 20;                             // Mức pin tối thiểu (%) cho phép tiến hành cập nhật OTA an toàn
