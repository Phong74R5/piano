#pragma once

#include <Arduino.h>
#include <stddef.h>
#include <stdint.h>

#if defined(__has_include)
#if __has_include(<esp_arduino_version.h>)
#include <esp_arduino_version.h>
#endif
#endif

#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
#error "Can Arduino-ESP32 2.0.x (espressif32@6.x)"
#endif

// ============================================================================
// PHIÊN BẢN FIRMWARE & LƯU Ý CHÂN GPIO TRÊN ESP32-S3-WROOM-1 (N16R8 / N8R8)
// - GPIO 35, 36, 37: Dành cho Octal PSRAM (cấm sử dụng, để NC).
// - GPIO 19, 20: Native USB Type-C (D-/D+) cho USB-MIDI + USB-CDC + DFU.
// - GPIO 0: Nút BOOT (Strapping). GPIO 45, 46: Strapping (để NC).
// - GPIO 13 (SDA), GPIO 3 (SCL): Bus I2C0 cho RTC DS3231MZ (trở kéo lên 4.7k).
//   (GPIO 3 mặc định bỏ qua lúc boot khi EFUSE_STRAP_JTAG_SEL=0; kéo HIGH cũng chọn USB-JTAG).
// ============================================================================
static const char* const FW_VERSION_STR = "2.1.0-test";

// Helper giới hạn giá trị chuẩn C++11, tránh xung đột macro/template min/max
template <typename T>
static inline T clampv(T v, T lo, T hi) {
    return (v < lo) ? lo : ((v > hi) ? hi : v);
}

// ============================================================================
// 1. REV 6: PCF8575 (0x20) 6 x 7 matrix + direct GPIO15 CONFIG/PWR button
//    P00..P05 = ROW_0..ROW_5 (bits 0..5), P10..P16 = COL_0..COL_6 (bits 8..14).
//    37 keys (C3..C6): row = k / 7, col = k % 7.
//    ROW_5 UI switches: COL_2=MENU, COL_3=UP, COL_4=DOWN, COL_5=SELECT.
// ============================================================================
static const uint8_t MATRIX_ROWS = 6;
static const uint8_t MATRIX_COLS = 7;
static const uint8_t ROW_PINS[MATRIX_ROWS] = {0, 1, 2, 3, 4, 5};
static const uint8_t COL_PINS[MATRIX_COLS] = {8, 9, 10, 11, 12, 13, 14};

static const uint8_t NUM_PIANO_KEYS = 37; // C3..C6
static const uint8_t MIDI_NOTE_BASE = 48; // C3

static const int BTN_CONFIG_PIN = 2; // Active-LOW direct input + soft-power latch sense (rev6/main_v2 swap)
static const int KEY_INT_PIN = 48;    // PCF8575 INT# (active-LOW, open-drain)
static const uint32_t BTN_POWEROFF_HOLD_MS = 2000;

// 5 nút điều khiển UI nằm ở Hàng 5 (index 25..29)
enum UiButton : uint8_t {
    BTN_MENU = 0,   // Row 5, Col 0
    BTN_CONFIG = 1, // Row 5, Col 1
    BTN_UP = 2,     // Row 5, Col 2
    BTN_DOWN = 3,   // Row 5, Col 3
    BTN_SEL = 4,    // Row 5, Col 4
    BTN_COUNT = 5
};

static const uint16_t KEY_DEBOUNCE_MS = 5;
static const uint16_t BTN_DEBOUNCE_MS = 20;
static const uint16_t AUTOREPEAT_DELAY_MS = 450;
static const uint16_t AUTOREPEAT_RATE_MS = 90;
static const uint16_t AUTOREPEAT_FAST_AFTER_MS = 1500;
static const uint16_t AUTOREPEAT_FAST_RATE_MS = 40;
static const uint16_t MATRIX_SETTLE_US = 4;
static const uint16_t SCAN_PERIOD_MS = 10;

// ============================================================================
// 2. KHỐI ÂM THANH 5V (PCM5102A I2S + AMP CLASS-D PAM8406DR)
// ============================================================================
static const int PIN_I2S_BCLK = 38;
static const int PIN_I2S_LRC = 40;
static const int PIN_I2S_DIN = 39;
static const int AMP_MUTE_PIN = 41; // HIGH = bật loa, LOW = tắt tiếng (mute)

static const uint32_t AMP_UNMUTE_DELAY_MS = 500;
static const uint32_t SAMPLE_RATE = 44100;
static const uint16_t AUDIO_BLOCK_FRAMES = 128;
static const int I2S_DMA_BUF_COUNT = 8;
static const int I2S_DMA_BUF_LEN = 128;
static const uint8_t MAX_POLYPHONY = 8;
static const uint8_t KEY_VELOCITY = 100;
static const uint8_t DEMO_VELOCITY = 90;
static const uint16_t AUDIO_QUEUE_LEN = 32;

// ============================================================================
// 3. DẢI LED WS2812D-F5 (37 LED THEO PHÍM ĐÀN, QUA 74AHCT1G125)
// ============================================================================
static const int PIN_LED_DATA = 16;
static const uint8_t NUM_LEDS = 37;
// Dedicated FSPI bus for the onboard microSD slot; LCD remains on HSPI.
static const int PIN_SD_CS = 4;
static const int PIN_SD_MISO = 7;
static const int PIN_SD_MOSI = 5;
static const int PIN_SD_SCLK = 6;
static const bool LED_REVERSE = false;       // Đổi thành true nếu hàn dây LED ngược từ C6 -> C4
static const uint8_t LED_MAX_VALUE = 200;    // Giới hạn độ sáng tối đa (0..255) để bảo vệ nguồn 5V
static const uint16_t LED_FRAME_MS = 20;
static const uint8_t LED_LOWBAT_CAP_PCT = 20; // Tự hạ trần sáng LED về 20% khi pin yếu

static const uint32_t COLOR_FREE = 0x0050FF;    // Xanh dương
static const uint32_t COLOR_TARGET = 0x00FF28;  // Xanh lá (nốt chờ bấm trong PRACTICE)
static const uint32_t COLOR_CORRECT = 0x00FFB4; // Xanh ngọc (khi bấm đúng trong PRACTICE)
static const uint32_t COLOR_WRONG = 0x800000;   // Đỏ nhẹ (khi bấm sai trong PRACTICE)
static const uint32_t COLOR_DEMO = 0xFF8C00;    // Cam (trong chế độ DEMO)

// ============================================================================
// 4. MÀN HÌNH LCD TFT 2.8" ILI9341 (320x240 NGANG, SPI2 WRITE-ONLY)
// ============================================================================
static const int PIN_LCD_MOSI = 12;
static const int PIN_LCD_SCLK = 13;
static const int PIN_LCD_CS = 9;
static const int PIN_LCD_DC = 11;
static const int PIN_LCD_RST = 10;
static const int PIN_LCD_BL = 14;

static const uint8_t LCD_BL_LEDC_CH = 0;
static const uint32_t LCD_BL_PWM_FREQ = 5000;
static const uint8_t LCD_BL_PWM_RES = 8;
static const uint8_t LCD_IDLE_DIM_PCT = 5;

static const int16_t SCREEN_W = 320;
static const int16_t SCREEN_H = 240;
static const int16_t TOPBAR_H = 24;
static const uint32_t UI_FRAME_MIN_MS = 33; // Mục tiêu khoảng 30 FPS khi nội dung thay đổi
static const uint32_t UI_TASK_PERIOD_MS = 5; // Kiểm tra đủ nhanh để không bị khóa ở 25 FPS

#ifdef TFT_CS
static_assert(TFT_CS == PIN_LCD_CS && TFT_DC == PIN_LCD_DC &&
              TFT_MOSI == PIN_LCD_MOSI && TFT_SCLK == PIN_LCD_SCLK &&
              TFT_RST == PIN_LCD_RST,
              "TFT_eSPI pin settings in platformio.ini must match config.h");
#endif

// ============================================================================
// 5. QUẢN LÝ NGUỒN (PIN 1S LI-ION 3.2V-4.2V + USB 5V + SOFT-POWER LATCH)
// ============================================================================
static const int PWR_HOLD_PIN = 42;
static const int BAT_ADC_PIN = 1;
static const int ADAPTER_DETECT_PIN = 15; // (rev6/main_v2 swap)
static const float BAT_DIVIDER_RATIO = 2.0f;    // Cầu phân áp 100k / 100k (AO3401A high-side switch)
static const float BAT_CAL_FACTOR = 1.0f;       // Hệ số hiệu chỉnh thực tế bằng đồng hồ VOM
static const float BAT_LOW_V = 3.40f;
static const float BAT_LOW_RECOVER_V = 3.55f;
static const float BAT_PRESENT_MIN_V = 2.50f;
static const uint32_t IDLE_TIMEOUT_MS = 60000;
static const uint32_t POWER_TASK_PERIOD_MS = 100;
static const uint32_t BAT_SAMPLE_PERIOD_MS = 500;

// ============================================================================
// 6. CẤU HÌNH FREERTOS TASK (CORE, ĐỘ ƯU TIÊN, STACK)
// ============================================================================
static const BaseType_t AUDIO_TASK_CORE = 0;
static const UBaseType_t AUDIO_TASK_PRIO = (configMAX_PRIORITIES - 3);
static const uint32_t AUDIO_TASK_STACK = 6144;

static const BaseType_t INPUT_TASK_CORE = 1;
static const UBaseType_t INPUT_TASK_PRIO = 5;
static const uint32_t INPUT_TASK_STACK = 4096;

static const BaseType_t LED_TASK_CORE = 1;
static const UBaseType_t LED_TASK_PRIO = 3;
static const uint32_t LED_TASK_STACK = 3072;

static const BaseType_t UI_TASK_CORE = 1;
static const UBaseType_t UI_TASK_PRIO = 2;
static const uint32_t UI_TASK_STACK = 8192;

static const BaseType_t USB_TASK_CORE = 1;
static const UBaseType_t USB_TASK_PRIO = 2;
static const uint32_t USB_TASK_STACK = 4096;

static const BaseType_t POWER_TASK_CORE = 1;
static const UBaseType_t POWER_TASK_PRIO = 1;
static const uint32_t POWER_TASK_STACK = 3072;

static const BaseType_t NET_TASK_CORE = 1;
static const UBaseType_t NET_TASK_PRIO = 1;
static const uint32_t NET_TASK_STACK = 6144;

// ============================================================================
// 7. DẢI THÔNG SỐ CẤU HÌNH & NVS
// ============================================================================
static const uint8_t VOL_MIN = 0;
static const uint8_t VOL_MAX = 100;
static const uint8_t VOL_STEP = 5;
static const uint8_t VOL_DEFAULT = 70;

static const uint8_t LED_BRI_MIN = 10;
static const uint8_t LED_BRI_MAX = 100;
static const uint8_t LED_BRI_STEP = 5;
static const uint8_t LED_BRI_DEFAULT = 60;

static const uint8_t LCD_BRI_MIN = 20;
static const uint8_t LCD_BRI_MAX = 100;
static const uint8_t LCD_BRI_STEP = 5;
static const uint8_t LCD_BRI_DEFAULT = 80;

static const uint16_t TEMPO_MIN = 60;
static const uint16_t TEMPO_MAX = 160;
static const uint16_t TEMPO_STEP = 5;
static const uint16_t TEMPO_DEFAULT = 100;

static const uint32_t SETTINGS_SAVE_DELAY_MS = 3000;
static const uint32_t SETTINGS_SAVE_FORCE_MS = 30000;

// ============================================================================
// 8. ĐỒNG HỒ THỜI GIAN THỰC RTC & MA TRẬN I2C0 (DS1307Z+ + PCF8575)
// ============================================================================
static const bool RTC_USE_DS1307 = true;
static const int PIN_RTC_SDA = 21;
static const int PIN_RTC_SCL = 47;
static const uint8_t RTC_I2C_ADDR = 0x68;
static const uint32_t RTC_I2C_FREQ = 100000UL;
static const uint16_t RTC_I2C_TIMEOUT_MS = 20;
static const uint32_t RTC_SYNC_PERIOD_MS = 600000UL; // Đồng bộ lại với RTC mỗi 10 phút
static const uint32_t RTC_TEMP_PERIOD_MS = 30000UL;  // Đọc cảm biến nhiệt DS3231 mỗi 30 giây

// ============================================================================
// 9. CỔNG NATIVE USB TYPE-C (GPIO19 D- / GPIO20 D+: USB-MIDI + USB-CDC)
// ============================================================================
static const int PIN_USB_DM = 19;
static const int PIN_USB_DP = 20;
#define ENABLE_USB_MIDI 1
#define ENABLE_USB_CDC  1
static const uint8_t USB_MIDI_CHANNEL = 0; // Kênh MIDI 1 (0..15)
static const uint16_t USB_MIDI_TX_QUEUE_LEN = 64;
static const uint16_t USB_TASK_PERIOD_MS = 2;

// ============================================================================
// 10. BỘ KHUNG MẠNG WIFI / MQTT / HTTP OTA (MẶC ĐỊNH TẮT RF CHO TỚI KHI KÍCH HOẠT)
//     Để bật sẵn khi nạp code tương lai: đổi NET_DEFAULT_ENABLED thành 1
//     và điền WIFI SSID/PASS + MQTT URI bên dưới (hoặc cấu hình qua lệnh USB-CDC).
// ============================================================================
#define NET_DEFAULT_ENABLED 0
static const char* const NET_DEFAULT_WIFI_SSID = "";
static const char* const NET_DEFAULT_WIFI_PASS = "";
static const char* const NET_DEFAULT_MQTT_URI  = "mqtt://broker.hivemq.com:1883";
static const char* const NET_TOPIC_PREFIX      = "piano_s3";
static const uint32_t NET_STATUS_INTERVAL_MS   = 30000UL;
static const uint8_t OTA_MIN_BAT_PCT           = 20;
