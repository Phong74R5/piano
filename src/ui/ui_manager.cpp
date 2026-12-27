/**
 * @file ui_manager.cpp
 * @brief Bộ quản lý giao diện đồ họa LCD 320x240 (ILI9341 / TFT_eSPI) trên Core 1.
 *
 * Kiến trúc tối ưu bộ nhớ và tốc độ khung hình trên ESP32-S3 (không cần PSRAM):
 * - Dùng chung DUY NHẤT 1 sprite 16-bit (320x54 px = 33.75 KiB) cho cả thanh TopBar (24 px)
 *   và 4 dải vẽ thân màn hình (4 x 54 px = 216 px) thông qua bộ dựng `renderBody()`.
 * - Đường vẽ siêu tốc (dirty-rect) cho màn hình Free Play: chỉ cập nhật đúng vùng pixel thay đổi
 *   (thẻ hợp âm, thanh đa âm, từng phím đàn vừa nhấn/nhả và thanh báo mép ngoài dải), đạt 60 FPS.
 * - Hiệu ứng chuyển màn hình trượt dọc 60 FPS chia 8 bước x 27 px, chỉ đẩy đúng dải mới xuất hiện
 *   cùng mép tay cầm 5 px lên bus SPI.
 * - Tích hợp bộ giám sát tải CPU 2 nhân qua FreeRTOS tick hook trong IRAM, trình vẽ mã QR cấu hình
 *   Wi-Fi từ bộ đệm bit tĩnh, banner thông báo trượt dọc, hiệu ứng rung ngang khi thao tác bị từ chối,
 *   và màn hình chờ tiết kiệm điện (logo dương cầm + đồng hồ RTC cập nhật 1 Hz).
 */
#include "ui/ui_manager.h"
#include "app/app_controller.h"
#include "audio/audio_engine.h"
#include "core/app_log.h"
#include "core/config.h"
#include "drivers/led_controller.h"
#include "network/ble_midi.h"
#include "network/ble_provisioning.h"
#include "network/net_ota_manager.h"
#include "drivers/power_manager.h"
#include "drivers/rtc_manager.h"
#include "core/settings.h"
#include "core/songs.h"
#include "storage/midi_recorder.h"
#include "storage/sd_storage.h"
#include "usb/usb_manager.h"
#include "ui/piano_logo.h"

#include <TFT_eSPI.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include <esp_freertos_hooks.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <freertos/task.h>
#if __has_include(<qrcode.h>)
#include <qrcode.h>
#define PIANO_HAS_QRCODE 1
#else
#define PIANO_HAS_QRCODE 0
#endif

UiManager Ui;

namespace {

// Cấu hình phân dải sprite dùng chung: chia vùng thân 216 px thành 4 dải 54 px
// để vừa khít bộ nhớ RAM nội bộ (320 x 54 x 2 B = 33.75 KiB) và tái sử dụng cho TopBar (24 px).
static const int16_t BODY_H = SCREEN_H - TOPBAR_H; // Chiều cao vùng thân màn hình: 216 px
static const uint8_t BODY_STRIPS = 4;              // Số dải ngang quét tuần tự khi dựng toàn trang
static const int16_t BODY_STRIP_H = BODY_H / BODY_STRIPS; // Chiều cao mỗi dải: 54 px
static_assert(BODY_H % BODY_STRIPS == 0, "BODY_H must be divisible by BODY_STRIPS");
static_assert(BODY_STRIP_H >= TOPBAR_H, "BODY_STRIP_H must fit TOPBAR_H for shared sprite");

// Chuyển đổi màu 24-bit RGB888 sang định dạng 16-bit RGB565 chuẩn màn hình TFT.
static inline uint16_t rgb565(uint8_t r, uint8_t g, uint8_t b) {
    return (uint16_t)(((r & 0xF8U) << 8) | ((g & 0xFCU) << 3) | (b >> 3));
}

// Nội suy tuyến tính giữa hai màu RGB565 theo hệ số t trong [0..255] (0 = c1, 255 = c2).
static inline uint16_t lerp565(uint16_t c1, uint16_t c2, uint8_t t) {
    uint8_t r1 = (uint8_t)((c1 >> 11) & 0x1FU);
    uint8_t g1 = (uint8_t)((c1 >> 5) & 0x3FU);
    uint8_t b1 = (uint8_t)(c1 & 0x1FU);
    uint8_t r2 = (uint8_t)((c2 >> 11) & 0x1FU);
    uint8_t g2 = (uint8_t)((c2 >> 5) & 0x3FU);
    uint8_t b2 = (uint8_t)(c2 & 0x1FU);
    uint8_t r = (uint8_t)(r1 + (((int16_t)r2 - (int16_t)r1) * (int16_t)t) / 255);
    uint8_t g = (uint8_t)(g1 + (((int16_t)g2 - (int16_t)g1) * (int16_t)t) / 255);
    uint8_t b = (uint8_t)(b1 + (((int16_t)b2 - (int16_t)b1) * (int16_t)t) / 255);
    return (uint16_t)((r << 11) | (g << 5) | b);
}

// Bảng màu giao diện 16-bit RGB565 tương phản cao cho màn hình TFT ILI9341 (chế độ Tối & Sáng).
// Mỗi vai trò màu ngữ nghĩa tách riêng nền chính, thẻ nổi, đường phân tách, chữ và các màu nhấn kèm nền tối tương ứng.
struct ThemePalette {
    uint16_t bg;
    uint16_t topbar;
    uint16_t topbarTop;
    uint16_t panel;
    uint16_t panelTop;
    uint16_t panelHi;
    uint16_t track;
    uint16_t sliderTrack;
    uint16_t border;
    uint16_t borderSub;
    uint16_t text;
    uint16_t textDim;
    uint16_t muted;
    uint16_t onAccent;
    uint16_t blue;
    uint16_t blueDark;
    uint16_t violet;
    uint16_t violetDark;
    uint16_t green;
    uint16_t greenDark;
    uint16_t orange;
    uint16_t orangeDark;
    uint16_t red;
    uint16_t redDark;
    uint16_t yellow;
    uint16_t yellowDark;
    uint16_t cyan;
    uint16_t cyanDark;
    uint16_t keyWhite;
    uint16_t keyBlack;
};

static const ThemePalette THEME_DARK = {
    rgb565(0, 0, 0),       // bg: nền đen thuần tương phản tuyệt đối (#000000)
    rgb565(12, 12, 14),    // topbar: nền thanh trạng thái tối đậm (#0C0C0E)
    rgb565(12, 12, 14),    // topbarTop: đỉnh thanh trạng thái
    rgb565(28, 28, 30),    // panel: nền thẻ nhóm chính chế độ tối (#1C1C1E)
    rgb565(36, 36, 38),    // panelTop: sắc độ viền trên thẻ
    rgb565(44, 44, 46),    // panelHi: nền thẻ khi được chọn/nổi bật (#2C2C2E)
    rgb565(18, 18, 20),    // track: nền khung chìm bên trong thẻ (#121214)
    rgb565(58, 58, 60),    // sliderTrack: rãnh thanh trượt và công tắc OFF (#3A3A3C)
    rgb565(108, 108, 112), // border: đường viền chính nổi rõ (#6C6C70)
    rgb565(56, 56, 58),    // borderSub: đường phân tách phụ mảnh (#38383A)
    rgb565(255, 255, 255), // text: chữ chính trắng tinh (#FFFFFF)
    rgb565(229, 229, 234), // textDim: chữ phụ độ sáng cao (#E5E5EA)
    rgb565(174, 174, 178), // muted: nhãn chú thích trung tính (#AEAEB2)
    rgb565(255, 255, 255), // onAccent: màu trắng nổi bật trên nền màu nhấn & núm gạt
    rgb565(10, 132, 255),  // blue: xanh dương nhấn chính (#0A84FF)
    rgb565(14, 38, 68),    // blueDark: nền phụ tông xanh dương
    rgb565(175, 82, 222),  // violet: tím nhấn nhạc cụ / bài hát (#AF52DE)
    rgb565(48, 22, 64),    // violetDark: nền phụ tông tím
    rgb565(48, 209, 88),   // green: xanh lá trạng thái bật / chính xác (#30D158)
    rgb565(16, 50, 26),    // greenDark: nền phụ tông xanh lá
    rgb565(255, 159, 10),  // orange: cam cảnh báo / phát nhạc / tắt loa (#FF9F0A)
    rgb565(64, 38, 8),     // orangeDark: nền phụ tông cam
    rgb565(255, 69, 58),   // red: đỏ ghi âm / báo lỗi / pin yếu (#FF453A)
    rgb565(68, 18, 16),    // redDark: nền phụ tông đỏ
    rgb565(255, 214, 10),  // yellow: vàng chế độ đang chỉnh / tạm dừng (#FFD60A)
    rgb565(62, 50, 8),     // yellowDark: nền phụ tông vàng
    rgb565(50, 173, 230),  // cyan: xanh ngọc mạng / USB / âm vang (#32ADE6)
    rgb565(16, 46, 64),    // cyanDark: nền phụ tông xanh ngọc
    rgb565(255, 255, 255), // keyWhite: màu phím trắng bàn phím ảo
    rgb565(20, 20, 22)     // keyBlack: màu phím đen bàn phím ảo
};

static const ThemePalette THEME_LIGHT = {
    rgb565(242, 242, 247), // bg: nền xám nhạt làm nổi khối thẻ trắng (#F2F2F7)
    rgb565(255, 255, 255), // topbar: thanh trạng thái trắng sạch (#FFFFFF)
    rgb565(255, 255, 255), // topbarTop: đỉnh thanh trạng thái
    rgb565(255, 255, 255), // panel: thẻ trắng nổi chế độ sáng (#FFFFFF)
    rgb565(248, 248, 250), // panelTop: sắc độ viền trên thẻ
    rgb565(228, 238, 252), // panelHi: nền chọn ánh xanh dịu (#E4EEFC)
    rgb565(229, 229, 234), // track: khung chìm xám sáng (#E5E5EA)
    rgb565(199, 199, 204), // sliderTrack: rãnh trượt trung tính (#C7C7CC)
    rgb565(142, 142, 147), // border: đường viền chính rõ nét (#8E8E93)
    rgb565(209, 209, 214), // borderSub: đường phân tách mảnh (#D1D1D6)
    rgb565(0, 0, 0),       // text: chữ chính đen thuần tương phản tối đa (#000000)
    rgb565(58, 58, 60),    // textDim: chữ phụ xám đậm dễ đọc (#3A3A3C)
    rgb565(99, 99, 102),   // muted: nhãn chú thích trung tính (#636366)
    rgb565(255, 255, 255), // onAccent: màu trắng nổi bật trên nền màu nhấn & núm gạt
    rgb565(0, 122, 255),   // blue: xanh dương nhấn chính nền sáng (#007AFF)
    rgb565(218, 235, 255), // blueDark: nền phụ tông xanh dương nhạt
    rgb565(137, 68, 171),  // violet: tím đậm dễ đọc trên nền sáng (#8944AB)
    rgb565(240, 224, 250), // violetDark: nền phụ tông tím nhạt
    rgb565(36, 138, 61),   // green: xanh lá đậm dễ đọc trên nền sáng (#248A3D)
    rgb565(216, 244, 224), // greenDark: nền phụ tông xanh lá nhạt
    rgb565(217, 107, 0),   // orange: cam đậm dễ đọc trên nền sáng (#D96B00)
    rgb565(255, 235, 212), // orangeDark: nền phụ tông cam nhạt
    rgb565(215, 0, 21),    // red: đỏ đậm cảnh báo trên nền sáng (#D70015)
    rgb565(255, 220, 220), // redDark: nền phụ tông đỏ nhạt
    rgb565(178, 80, 0),    // yellow: vàng hổ phách đậm dễ đọc trên nền sáng (#B25000)
    rgb565(255, 240, 196), // yellowDark: nền phụ tông vàng nhạt
    rgb565(0, 113, 164),   // cyan: xanh ngọc đậm trên nền sáng (#0071A4)
    rgb565(212, 238, 252), // cyanDark: nền phụ tông xanh ngọc nhạt
    rgb565(255, 255, 255), // keyWhite: màu phím trắng bàn phím ảo
    rgb565(28, 28, 30)     // keyBlack: màu phím đen bàn phím ảo
};

// Con trỏ bảng màu đang kích hoạt; chuyển đổi tức thì khi đổi chủ đề Sáng/Tối.
static const ThemePalette* s_pal = &THEME_DARK;

static inline void applyTheme() {
    s_pal = (Settings::uiTheme() != 0) ? &THEME_LIGHT : &THEME_DARK;
}

#define C_BG           (s_pal->bg)
#define C_TOPBAR       (s_pal->topbar)
#define C_TOPBAR_TOP   (s_pal->topbarTop)
#define C_PANEL        (s_pal->panel)
#define C_PANEL_TOP    (s_pal->panelTop)
#define C_PANEL_HI     (s_pal->panelHi)
#define C_TRACK        (s_pal->track)
#define C_SLIDER_TRACK (s_pal->sliderTrack)
#define C_BORDER       (s_pal->border)
#define C_BORDER_SUB   (s_pal->borderSub)
#define C_TEXT         (s_pal->text)
#define C_TEXT_DIM     (s_pal->textDim)
#define C_MUTED        (s_pal->muted)
#define C_ON_ACCENT    (s_pal->onAccent)
#define C_BLUE         (s_pal->blue)
#define C_BLUE_DARK    (s_pal->blueDark)
#define C_VIOLET       (s_pal->violet)
#define C_VIOLET_DARK  (s_pal->violetDark)
#define C_GREEN        (s_pal->green)
#define C_GREEN_DARK   (s_pal->greenDark)
#define C_ORANGE       (s_pal->orange)
#define C_ORANGE_DARK  (s_pal->orangeDark)
#define C_RED          (s_pal->red)
#define C_RED_DARK     (s_pal->redDark)
#define C_YELLOW       (s_pal->yellow)
#define C_YELLOW_DARK  (s_pal->yellowDark)
#define C_CYAN         (s_pal->cyan)
#define C_CYAN_DARK    (s_pal->cyanDark)
#define C_KEY_WHITE    (s_pal->keyWhite)
#define C_KEY_BLACK    (s_pal->keyBlack)

static TFT_eSPI s_tft;
static TFT_eSprite s_bodySpr(&s_tft);

static QueueHandle_t s_btnQueue = NULL;

static Screen s_screen = Screen::Play;
static bool s_navDirty = true;
static bool s_freePlayFrameValid = false;

// Trạng thái Menu (MODES + SONGS + SD RECORDINGS động)
static const uint8_t MENU_BASE_COUNT = (uint8_t)(5 + SONG_COUNT);
static const uint8_t MENU_VISIBLE_ROWS = 6;
static uint8_t s_menuCursor = 1;
static uint8_t s_menuScroll = 0;

static uint8_t menuItemCount() {
    uint8_t recCnt = MidiRec.fileCount();
    return (recCnt > 0) ? (uint8_t)(MENU_BASE_COUNT + 1U + recCnt) : MENU_BASE_COUNT;
}

// Trạng thái Control Center 1 cột dọc (17 mục, 5 hàng to rõ/trang, 100% thuận tay UP/DOWN/SEL)
static const uint8_t CONFIG_ITEM_COUNT = 17;
static const uint8_t CONFIG_VISIBLE_ROWS = 5;
static uint8_t s_configCursor = 0;
static uint8_t s_configScroll = 0;
static bool s_configEditing = false;

// Xác nhận 2 bước cho Factory Reset trên màn hình About
static const uint32_t RESET_ARM_MS = 3000UL;
static uint32_t s_aboutResetArmMs = 0;

// Hằng số layout danh sách để tính cuộn mượt & trượt con trỏ
static const int16_t MENU_ROW_H = 28;
static const int16_t MENU_Y_START = 24;
static const int16_t CONFIG_ROW_H = 34;
static const int16_t CONFIG_Y_START = 24;
static const int16_t MON_ROW_H = 15;
static const int16_t MON_LIST_Y = 144;

// Hiệu ứng chuyển màn hình trượt dọc (Control Center kéo từ trên xuống, Menu kéo từ dưới lên)
enum class TransMode : uint8_t {
    None = 0,
    SlideDown,   // Kéo màn hình phủ từ mép trên xuống (Control Center / Monitor / Wi-Fi / About)
    RetractUp,   // Thu màn hình phủ ngược lên mép trên, để lộ màn hình bên dưới
    SlideUp,     // Kéo trang danh sách thư viện từ mép dưới lên
    RetractDown  // Thu trang danh sách ngược xuống mép dưới, để lộ màn hình bên dưới
};
static const uint8_t TRANS_STEPS = 8; // 8 bước x 27 px = 216 px (~7-8 ms/bước, đạt 60 FPS, tổng ~128 ms)
static const int16_t TRANS_STEP_PX = BODY_H / TRANS_STEPS; // 27 px mỗi bước kéo
static_assert(BODY_H % TRANS_STEPS == 0, "BODY_H must be divisible by TRANS_STEPS");
static TransMode s_transMode = TransMode::None;
static uint8_t s_transStep = 0;
static uint64_t s_retractInitMask = 0;

// Biến vị trí nội suy mượt cho cuộn danh sách và trạng thái công tắc gạt (0.0 = OFF, 1.0 = ON)
static float s_menuScrollPx = 0.0f;
static float s_configScrollPx = 0.0f;
static float s_monScrollPx = 0.0f;
static float s_toggleSustAnim = 0.0f;
static float s_toggleMetroAnim = 0.0f;
static float s_toggleMuteAnim = 0.0f;
static float s_toggleRecAnim = 0.0f;
static float s_toggleThemeAnim = 0.0f;
static float s_toggleBleAnim = 0.0f;
static float s_toggleNetAnim = 0.0f;

// Hàm nội suy hàm mũ độc lập tốc độ khung hình (exponential ease-out); trả về true khi giá trị thay đổi.
static bool stepEase(float& cur, float target, float dtMs, float tauMs, float eps = 0.5f) {
    float diff = target - cur;
    if (fabsf(diff) <= eps) {
        if (cur != target) {
            cur = target;
            return true;
        }
        return false;
    }
    float alpha = 1.0f - expf(-dtMs / tauMs);
    if (alpha < 0.15f) alpha = 0.15f;
    if (alpha > 1.0f) alpha = 1.0f;
    cur += diff * alpha;
    if (fabsf(target - cur) <= eps) {
        cur = target;
    }
    return true;
}

// Cache tĩnh cho mã QR WiFiProv (tránh cấp phát lặp trên heap khi vẽ màn hình Change WiFi)
static const uint8_t QR_MAX_SIDE = 45;
static uint8_t s_qrSize = 0;
static uint8_t s_qrBits[(QR_MAX_SIDE * QR_MAX_SIDE + 7) / 8] = {};

#if PIANO_HAS_QRCODE
static void captureWifiProvQr(esp_qrcode_handle_t qrcode) {
    int sz = esp_qrcode_get_size(qrcode);
    if (sz <= 0 || sz > QR_MAX_SIDE) {
        s_qrSize = 0;
        return;
    }
    memset(s_qrBits, 0, sizeof(s_qrBits));
    s_qrSize = (uint8_t)sz;
    for (int y = 0; y < sz; ++y) {
        for (int x = 0; x < sz; ++x) {
            if (esp_qrcode_get_module(qrcode, x, y)) {
                size_t idx = (size_t)y * (size_t)sz + (size_t)x;
                s_qrBits[idx >> 3] |= (uint8_t)(1U << (idx & 7U));
            }
        }
    }
}
#endif

static void ensureWifiProvQr() {
#if PIANO_HAS_QRCODE
    if (s_qrSize > 0) {
        return;
    }
    char payload[96];
    BleProvision.getQrPayload(payload, sizeof(payload));
    esp_qrcode_config_t cfg = ESP_QRCODE_CONFIG_DEFAULT();
    cfg.display_func = captureWifiProvQr;
    cfg.max_qrcode_version = 6;
    cfg.qrcode_ecc_level = ESP_QRCODE_ECC_LOW;
    esp_qrcode_generate(&cfg, payload);
#endif
}

static inline bool qrModuleAt(int x, int y) {
    size_t idx = (size_t)y * (size_t)s_qrSize + (size_t)x;
    return (s_qrBits[idx >> 3] & (uint8_t)(1U << (idx & 7U))) != 0;
}

// Ghi tải hai core liên tục để xem lại lúc chơi; mỗi điểm là 1 giây, không cấp phát heap.
static const uint8_t MON_SAMPLES = 40;
static uint8_t s_monRam[MON_SAMPLES] = {};
static uint8_t s_monCore[2][MON_SAMPLES] = {};
static uint8_t s_monCount = 0;
static uint8_t s_monNext = 0;
static uint8_t s_monCpuNow = 0;
static uint8_t s_monRamNow = 0;
static uint8_t s_monCoreNow[2] = {};
static uint32_t s_monHeapUsed = 0;
static uint32_t s_monHeapTotal = 0;
static uint16_t s_monTaskCount = 0;
static uint8_t s_monVoices = 0;
static uint32_t s_monLastMs = 0;
static uint32_t s_monLastAudioUs = 0;
static uint32_t s_monLastTickTotal[2] = {};
static uint32_t s_monLastTickIdle[2] = {};
static volatile uint32_t s_monTickTotal[2] = {};
static volatile uint32_t s_monTickIdle[2] = {};
static TaskHandle_t s_monIdleTask[2] = {};
static bool s_monTickHookReady[2] = {};
static uint32_t s_monHeapFree = 0;
static uint32_t s_monHeapMin = 0;
static uint32_t s_monHeapLargest = 0;
static uint8_t s_monTaskScroll = 0;
static const uint8_t MON_APP_TASKS = 7;
static uint8_t s_monTaskStackPct[MON_APP_TASKS] = {};
static uint8_t s_monTaskState[MON_APP_TASKS] = {};
static TaskHandle_t s_monTaskHandles[MON_APP_TASKS] = {};

struct MonitorTaskDef {
    const char* name;
    uint8_t core;
    uint32_t stackBytes;
};

static const MonitorTaskDef MON_TASKS[MON_APP_TASKS] = {
    {"AudioTask", (uint8_t)AUDIO_TASK_CORE, AUDIO_TASK_STACK},
    {"InputTask", (uint8_t)INPUT_TASK_CORE, INPUT_TASK_STACK},
    {"LedTask", (uint8_t)LED_TASK_CORE, LED_TASK_STACK},
    {"UiTask", (uint8_t)UI_TASK_CORE, UI_TASK_STACK},
    {"UsbTask", (uint8_t)USB_TASK_CORE, USB_TASK_STACK},
    {"PowerTask", (uint8_t)POWER_TASK_CORE, POWER_TASK_STACK},
    {"NetTask", (uint8_t)NET_TASK_CORE, NET_TASK_STACK}
};

// Tick hook chạy trong ngữ cảnh ngắt nhịp hệ thống (IRAM) để đếm tổng số tick và số tick nhàn rỗi trên Core 0.
static void IRAM_ATTR monitorTickCore0() {
    s_monTickTotal[0] = s_monTickTotal[0] + 1U;
    if (xTaskGetCurrentTaskHandleForCPU(0) == s_monIdleTask[0]) {
        s_monTickIdle[0] = s_monTickIdle[0] + 1U;
    }
}

// Tick hook trong IRAM để đo tỷ lệ tải thực tế của Core 1.
static void IRAM_ATTR monitorTickCore1() {
    s_monTickTotal[1] = s_monTickTotal[1] + 1U;
    if (xTaskGetCurrentTaskHandleForCPU(1) == s_monIdleTask[1]) {
        s_monTickIdle[1] = s_monTickIdle[1] + 1U;
    }
}

// Trạng thái overlay âm lượng nhanh, banner thông báo trượt dọc và hiệu ứng rung ngang khi thao tác bị từ chối
static bool s_volOverlayActive = false;
static uint32_t s_volOverlayMs = 0;

static const uint32_t TOAST_IN_MS  = 150UL;
static const uint32_t TOAST_OUT_MS = 180UL;
static const uint32_t TOAST_DUR_MS = 2600UL;
static portMUX_TYPE s_toastMux = portMUX_INITIALIZER_UNLOCKED;
static bool s_toastActive = false;
static bool s_toastDirty = false;
static uint32_t s_toastStartMs = 0;
static UiToastKind s_toastKind = UiToastKind::Info;
static char s_toastTitle[24] = "";
static char s_toastMsg[48] = "";
static bool s_toastVisible = false;
static int16_t s_toastY = -46;
static UiToastKind s_toastDrawKind = UiToastKind::Info;
static char s_toastDrawTitle[24] = "";
static char s_toastDrawMsg[48] = "";

static const uint32_t SHAKE_DUR_MS = 260UL;
static bool s_shakeActive = false;
static bool s_shakePending = false;
static uint32_t s_shakeStartMs = 0;
static Screen s_shakeScreen = Screen::Play;
static int16_t s_shakeItemIdx = -1;
static int16_t s_shakeOffsetX = 0;

static bool s_screenFullDirty = true;

// Trạng thái giữ tên hợp âm/nốt và xung sáng bàn phím ảo trên màn hình Free Play
static const uint32_t FREE_KEY_PULSE_MS = 120UL;
static const uint32_t FREE_LIVE_DEBOUNCE_MS = 240UL;
static const uint32_t FREE_HARMONY_HOLD_MS = 2200UL;
static uint32_t s_lastHarmonyMs = 0;
static bool s_lastHarmonyIsChord = false;
static char s_lastHarmonyMain[18] = "";
static char s_lastHarmonySub[28] = "";
static uint32_t s_keyPulseUntil[NUM_PIANO_KEYS] = {};
static uint32_t s_outLowUntilMs = 0;
static uint32_t s_outHighUntilMs = 0;
static uint64_t s_freeVisualMask = 0;
static bool s_freeOutLow = false;
static bool s_freeOutHigh = false;
static bool s_freeLiveGlow = false;

// Cache trạng thái đã vẽ lên LCD ở Free Play để chỉ đẩy đúng vùng dirty nhỏ nhất (tốc độ 60+ FPS)
static uint64_t s_drawnKeyMask = 0;
static bool s_drawnOutLow = false;
static bool s_drawnOutHigh = false;
static uint8_t s_drawnVoices = 255;
static bool s_drawnLiveGlow = false;
static bool s_drawnHasHarmony = false;
static bool s_drawnIsChord = false;
static bool s_drawnRecOrPlay = false;
static bool s_drawnRecPulse = false;
static uint32_t s_drawnRecSec = 0xFFFFFFFFUL;
static char s_drawnHarmonyMain[18] = "";
static char s_drawnHarmonySub[28] = "";

// Trả về màu nhấn đặc trưng cho từng nhạc cụ trong danh sách synth.
static uint16_t instrumentAccentColor(uint8_t inst) {
    switch ((Instrument)inst) {
    case Instrument::GrandPiano:    return C_BLUE;
    case Instrument::ElectricPiano: return C_CYAN;
    case Instrument::PipeOrgan:     return C_VIOLET;
    case Instrument::NylonGuitar:   return C_ORANGE;
    case Instrument::WarmStrings:   return C_GREEN;
    case Instrument::MusicBox:      return C_YELLOW;
    default:                        return C_BLUE;
    }
}

// Chuyển mã nốt MIDI chuẩn 0..127 sang chuỗi tên nốt có quãng tám (ví dụ 60 -> "C4", 0 -> "C-1").
static void formatMidiNoteName(uint8_t midi, char* out, size_t cap) {
    static const char* const PC_NAMES[12] = {
        "C", "C#", "D", "D#", "E", "F", "F#", "G", "G#", "A", "A#", "B"
    };
    int16_t oct = (int16_t)(midi / 12U) - 1;
    snprintf(out, cap, "%s%d", PC_NAMES[midi % 12U], (int)oct);
}

// Nhận diện nốt / hợp âm thời gian thực (0 byte heap) từ bitmask 128 nốt MIDI chuẩn 0..127
static bool formatLiveHarmony(uint64_t midiLo, uint64_t midiHi, char* mainBuf, size_t mainCap,
                              char* subBuf, size_t subCap, bool& isChordOut) {
    uint8_t notes[8];
    uint8_t count = 0;
    uint16_t pcMask = 0;

    if (midiLo != 0ULL) {
        for (uint8_t n = 0; n < 64U; ++n) {
            if (midiLo & (1ULL << n)) {
                if (count < 8) notes[count] = n;
                count++;
                pcMask |= (uint16_t)(1U << (n % 12U));
            }
        }
    }
    if (midiHi != 0ULL) {
        for (uint8_t n = 0; n < 64U; ++n) {
            if (midiHi & (1ULL << n)) {
                uint8_t mn = (uint8_t)(64U + n);
                if (count < 8) notes[count] = mn;
                count++;
                pcMask |= (uint16_t)(1U << (mn % 12U));
            }
        }
    }
    if (count == 0) {
        isChordOut = false;
        return false;
    }

    isChordOut = (count >= 2);
    if (count == 1) {
        int16_t oct = (int16_t)(notes[0] / 12U) - 1;
        formatMidiNoteName(notes[0], mainBuf, mainCap);
        snprintf(subBuf, subCap, "MIDI %u  |  Oct %d", (unsigned)notes[0], (int)oct);
        return true;
    }

    // Dòng phụ liệt kê tối đa 4 nốt đang giữ (đúng tên & quãng tám thật)
    subBuf[0] = '\0';
    size_t pos = 0;
    uint8_t showN = (count > 4) ? 4 : count;
    for (uint8_t i = 0; i < showN && pos + 1 < subCap; ++i) {
        char nBuf[8];
        formatMidiNoteName(notes[i], nBuf, sizeof(nBuf));
        int n = snprintf(subBuf + pos, subCap - pos, "%s%s", (i > 0) ? " " : "", nBuf);
        if (n > 0) pos += (size_t)n;
    }
    if (count > 4 && pos + 1 < subCap) {
        snprintf(subBuf + pos, subCap - pos, " +%u", (unsigned)(count - 4U));
    }

    static const char* const PC_NAMES[12] = {
        "C", "C#", "D", "D#", "E", "F", "F#", "G", "G#", "A", "A#", "B"
    };
    struct ChordDef {
        uint16_t mask;
        const char* suffix;
    };
    static const ChordDef CHORDS[] = {
        {0x0891U, "maj7"}, // 0,4,7,11
        {0x0491U, "7"},    // 0,4,7,10
        {0x0489U, "m7"},   // 0,3,7,10
        {0x0889U, "mMaj7"},// 0,3,7,11
        {0x0291U, "6"},    // 0,4,7,9
        {0x0289U, "m6"},   // 0,3,7,9
        {0x0449U, "m7b5"}, // 0,3,6,10
        {0x0249U, "dim7"}, // 0,3,6,9
        {0x0095U, "add9"}, // 0,2,4,7
        {0x0091U, ""},     // 0,4,7 (Major)
        {0x0089U, "m"},    // 0,3,7 (Minor)
        {0x00A1U, "sus4"}, // 0,5,7
        {0x0085U, "sus2"}, // 0,2,7
        {0x0049U, "dim"},  // 0,3,6
        {0x0111U, "aug"},  // 0,4,8
        {0x0081U, "5"}     // 0,7 (Power)
    };

    uint8_t bassPc = (uint8_t)(notes[0] % 12U);
    // Thử gốc bass trước (ưu tiên thể gốc), sau đó mới xét hợp âm đảo (slash chord)
    for (uint8_t pass = 0; pass < 2; ++pass) {
        for (uint8_t r = 0; r < 12; ++r) {
            if ((pass == 0 && r != bassPc) || (pass == 1 && r == bassPc)) {
                continue;
            }
            if ((pcMask & (1U << r)) == 0) {
                continue;
            }
            uint16_t rot = (uint16_t)(((pcMask >> r) | (pcMask << (12U - r))) & 0x0FFFU);
            for (size_t c = 0; c < sizeof(CHORDS) / sizeof(CHORDS[0]); ++c) {
                if (rot == CHORDS[c].mask) {
                    if (r == bassPc) {
                        snprintf(mainBuf, mainCap, "%s%s", PC_NAMES[r], CHORDS[c].suffix);
                    } else {
                        snprintf(mainBuf, mainCap, "%s%s/%s", PC_NAMES[r], CHORDS[c].suffix, PC_NAMES[bassPc]);
                    }
                    return true;
                }
            }
        }
    }

    if (count == 2) {
        char n0[8], n1[8];
        formatMidiNoteName(notes[0], n0, sizeof(n0));
        formatMidiNoteName(notes[1], n1, sizeof(n1));
        snprintf(mainBuf, mainCap, "%s + %s", n0, n1);
    } else {
        snprintf(mainBuf, mainCap, "%u Notes", (unsigned)count);
    }
    return true;
}

// Gửi yêu cầu hiển thị banner thông báo nội bộ từ tác vụ UI (thread-safe qua spinlock s_toastMux).
static void showToastLocal(const char* title, const char* msg, UiToastKind kind, uint32_t nowMs) {
    if (msg == nullptr || msg[0] == '\0') {
        return;
    }
    portENTER_CRITICAL(&s_toastMux);
    strlcpy(s_toastTitle, (title != nullptr && title[0] != '\0') ? title : "Notice", sizeof(s_toastTitle));
    strlcpy(s_toastMsg, msg, sizeof(s_toastMsg));
    s_toastKind = kind;
    s_toastStartMs = nowMs;
    s_toastActive = true;
    s_toastDirty = true;
    portEXIT_CRITICAL(&s_toastMux);
    s_screenFullDirty = true;
    s_freePlayFrameValid = false;
}

// Kích hoạt hiệu ứng rung ngang giảm dần (damped sine) tại thẻ hoặc hàng vừa thao tác không hợp lệ.
static void triggerRejectShake(Screen scr, int16_t itemIdx, uint32_t nowMs) {
    s_shakeActive = true;
    s_shakeStartMs = nowMs;
    s_shakeScreen = scr;
    s_shakeItemIdx = itemIdx;
    s_shakeOffsetX = 7;
    s_screenFullDirty = true;
    s_freePlayFrameValid = false;
}

// Chuyển trạng thái màn hình hiện tại, đồng bộ vị trí cuộn/công tắc và khởi tạo hiệu ứng trượt dọc.
static void switchScreen(Screen next, TransMode mode) {
    bool changed = (next != s_screen);
    bool wasBusy = (s_transMode != TransMode::None);
    s_screen = next;
    s_freePlayFrameValid = false;
    s_screenFullDirty = true;
    if (next == Screen::Menu) {
        s_menuScrollPx = (float)s_menuScroll * (float)MENU_ROW_H;
    } else if (next == Screen::Config) {
        s_configScrollPx = (float)s_configScroll * (float)CONFIG_ROW_H;
        MidiRecStatus rs;
        MidiRec.getStatus(rs);
        s_toggleSustAnim = Audio.sustain() ? 1.0f : 0.0f;
        s_toggleMetroAnim = Audio.metronome() ? 1.0f : 0.0f;
        s_toggleMuteAnim = Power.isUserMuted() ? 1.0f : 0.0f;
        s_toggleRecAnim = rs.recording ? 1.0f : 0.0f;
        s_toggleThemeAnim = (Settings::uiTheme() != 0) ? 1.0f : 0.0f;
        s_toggleBleAnim = BleMidi.isEnabled() ? 1.0f : 0.0f;
        s_toggleNetAnim = NetOta.isEnabled() ? 1.0f : 0.0f;
    } else if (next == Screen::Monitor) {
        s_monScrollPx = (float)s_monTaskScroll * (float)MON_ROW_H;
    } else if (next == Screen::About) {
        s_aboutResetArmMs = 0;
    }
    if (!changed || mode == TransMode::None || wasBusy) {
        s_transMode = TransMode::None;
        s_transStep = 0;
    } else {
        s_transMode = mode;
        s_transStep = 0;
    }
}

static const char* const TAG = "UI";

// Cấp phát sprite 16-bit RGB565; tự động hạ xuống 8-bit nếu bộ nhớ heap nội bộ không đủ.
static void createSpriteWithFallback(TFT_eSprite& spr, int16_t w, int16_t h, const char* tag) {
    spr.setColorDepth(16);
    if (spr.createSprite(w, h) != nullptr) {
        return;
    }
    ESP_LOGW(TAG, "%s 16-bit allocation failed, trying 8-bit", tag);
    spr.setColorDepth(8);
    if (spr.createSprite(w, h) == nullptr) {
        ESP_LOGE(TAG, "Failed to allocate %s sprite", tag);
    }
}

// Vẽ dải mép tay cầm mảnh (5 px) tại biên kéo của trang trượt dọc
static void drawSheetEdgeLip(int16_t edgeY, bool bottomEdge, int16_t stripTop) {
    const int16_t lipH = 5;
    int16_t y0 = bottomEdge ? (edgeY - lipH) : edgeY;
    int16_t sy0 = y0 - stripTop;
    if (sy0 + lipH <= 0 || sy0 >= BODY_STRIP_H) return;
    s_bodySpr.fillRect(0, sy0, SCREEN_W, lipH, C_BG);
    int16_t lineY = bottomEdge ? (edgeY - 1 - stripTop) : (edgeY - stripTop);
    if (lineY >= 0 && lineY < BODY_STRIP_H) {
        s_bodySpr.drawFastHLine(0, lineY, SCREEN_W, C_BORDER);
    }
    int16_t pillY = bottomEdge ? (edgeY - 4 - stripTop) : (edgeY + 2 - stripTop);
    if (pillY >= 0 && pillY + 2 <= BODY_STRIP_H) {
        s_bodySpr.fillRoundRect(SCREEN_W / 2 - 20, pillY, 40, 2, 1, C_BORDER);
    }
}

static void fillClippedRect(int16_t x, int16_t y, int16_t w, int16_t h, uint16_t col, int16_t yOff) {
    int16_t sy = y + yOff;
    if (sy + h <= 0 || sy >= BODY_STRIP_H) return;
    s_bodySpr.fillRect(x, sy, w, h, col);
}

static void drawSmoothCard(int16_t x, int16_t y, int16_t w, int16_t h, int16_t r,
                           uint16_t fill, uint16_t border, uint16_t outerBg, int16_t yOff,
                           uint8_t borderPx = 1);

// Banner thông báo trượt từ mép trên (hiển thị phủ lên trên mọi màn hình khi có sự kiện)
static void drawNotificationBanner(int16_t yOff) {
    if (!s_toastVisible) {
        return;
    }
    const int16_t bx = 16;
    const int16_t by = s_toastY;
    const int16_t bw = SCREEN_W - 32; // 288 px
    const int16_t bh = 42;
    int16_t sy = by + yOff;
    if (sy + bh <= 0 || sy >= BODY_STRIP_H) {
        return;
    }

    uint16_t accent = C_BLUE;
    if (s_toastDrawKind == UiToastKind::Success) {
        accent = C_GREEN;
    } else if (s_toastDrawKind == UiToastKind::Warn) {
        accent = C_ORANGE;
    } else if (s_toastDrawKind == UiToastKind::Error) {
        accent = C_RED;
    }

    uint16_t bannerBg = (Settings::uiTheme() == 0) ? C_PANEL_HI : C_PANEL;
    drawSmoothCard(bx, by, bw, bh, 14, bannerBg, accent, C_BG, yOff, 2);

    // Khối biểu tượng bo góc màu đặc bên trái kết hợp ký hiệu trắng tương phản cao
    const int16_t ix = bx + 10;
    const int16_t iy = sy + 9;
    const int16_t isz = 24;
    s_bodySpr.fillSmoothRoundRect(ix, iy, isz, isz, 6, accent, bannerBg);
    const int16_t icx = ix + isz / 2;
    const int16_t icy = iy + isz / 2;
    if (s_toastDrawKind == UiToastKind::Warn || s_toastDrawKind == UiToastKind::Error) {
        // Dấu chấm than '!' đậm sắc nét
        s_bodySpr.fillRect(icx - 1, icy - 6, 3, 8, C_ON_ACCENT);
        s_bodySpr.fillRect(icx - 1, icy + 4, 3, 3, C_ON_ACCENT);
    } else if (s_toastDrawKind == UiToastKind::Success) {
        // Dấu tích kiểm 'v' đậm sắc nét
        s_bodySpr.drawLine(icx - 5, icy,     icx - 1, icy + 4, C_ON_ACCENT);
        s_bodySpr.drawLine(icx - 5, icy + 1, icx - 1, icy + 5, C_ON_ACCENT);
        s_bodySpr.drawLine(icx - 1, icy + 4, icx + 5, icy - 4, C_ON_ACCENT);
        s_bodySpr.drawLine(icx - 1, icy + 5, icx + 5, icy - 3, C_ON_ACCENT);
    } else {
        // Ký hiệu thông tin 'i'
        s_bodySpr.fillRect(icx - 1, icy - 6, 3, 3, C_ON_ACCENT);
        s_bodySpr.fillRect(icx - 1, icy - 1, 3, 7, C_ON_ACCENT);
    }

    s_bodySpr.setTextFont(1);
    s_bodySpr.setTextDatum(TL_DATUM);
    s_bodySpr.setTextColor(accent, bannerBg);
    s_bodySpr.drawString(s_toastDrawTitle, bx + 42, sy + 7);

    s_bodySpr.setTextFont(2);
    s_bodySpr.setTextColor(C_TEXT, bannerBg);
    s_bodySpr.drawString(s_toastDrawMsg, bx + 42, sy + 18);
}

// Đẩy 1 vùng hình chữ nhật con của s_bodySpr lên LCD trong ĐÚNG 1 lần setWindow + pushImage (nhanh gấp nhiều lần push theo từng dòng)
static void pushSpriteRectFast(int16_t dstX, int16_t dstY, int16_t srcX, int16_t srcY, int16_t w, int16_t h) {
    if (w <= 0 || h <= 0) return;
    if (srcX < 0) { dstX -= srcX; w += srcX; srcX = 0; }
    if (srcY < 0) { dstY -= srcY; h += srcY; srcY = 0; }
    if (srcX + w > SCREEN_W) w = (int16_t)(SCREEN_W - srcX);
    if (srcY + h > BODY_STRIP_H) h = (int16_t)(BODY_STRIP_H - srcY);
    if (w <= 0 || h <= 0) return;

    if (srcX == 0 && w == SCREEN_W) {
        s_bodySpr.pushSprite(dstX, dstY, 0, srcY, w, h);
        return;
    }
    if (s_bodySpr.getColorDepth() == 16) {
        uint16_t* buf = static_cast<uint16_t*>(s_bodySpr.getPointer());
        if (buf != nullptr) {
            for (int16_t r = 0; r < h; ++r) {
                memmove(buf + (int32_t)r * w,
                        buf + (int32_t)(srcY + r) * SCREEN_W + srcX,
                        (size_t)w * sizeof(uint16_t));
            }
            bool oldSwap = s_tft.getSwapBytes();
            s_tft.setSwapBytes(false);
            s_tft.pushImage(dstX, dstY, w, h, buf);
            s_tft.setSwapBytes(oldSwap);
            return;
        }
    }
    s_bodySpr.pushSprite(dstX, dstY, srcX, srcY, w, h);
}

// ============================================================================
// HÀM VẼ ĐỒ HỌA 16-BIT ANTI-ALIASED & RENDER 4 DẢI (KHÔNG TỐN THÊM RAM)
// ============================================================================
template <typename DrawFn>
static void renderBody(DrawFn&& fn, int16_t pushY0 = 0, int16_t pushY1 = BODY_H) {
    // Kéo màn hình dọc 60 FPS: mỗi bước chỉ đẩy đúng dải 27 px mới + mép tay cầm 5 px (~32 hàng = ~7-8 ms @ 26.67 MHz!)
    const int16_t lipH = 5;
    int16_t lipEdgeY = -1;
    bool lipBottom = true;
    bool retractLipOnly = false;

    if (s_transMode == TransMode::SlideDown) {
        uint8_t st = (s_transStep < TRANS_STEPS) ? s_transStep : (uint8_t)(TRANS_STEPS - 1);
        int16_t bandTop = (int16_t)((int16_t)st * TRANS_STEP_PX);
        int16_t bandBot = (int16_t)(bandTop + TRANS_STEP_PX);
        pushY0 = (st > 0) ? (int16_t)(bandTop - lipH) : 0; // Xóa mép tay cầm của bước trước
        pushY1 = bandBot;
        if (bandBot < BODY_H) {
            lipEdgeY = bandBot;
            lipBottom = true;
        }
    } else if (s_transMode == TransMode::SlideUp) {
        uint8_t st = (s_transStep < TRANS_STEPS) ? s_transStep : (uint8_t)(TRANS_STEPS - 1);
        int16_t bandBot = (int16_t)(BODY_H - (int16_t)st * TRANS_STEP_PX);
        int16_t bandTop = (int16_t)(bandBot - TRANS_STEP_PX);
        pushY0 = bandTop;
        pushY1 = (st > 0) ? (int16_t)(bandBot + lipH) : BODY_H; // Xóa mép tay cầm của bước trước
        if (bandTop > 0) {
            lipEdgeY = bandTop;
            lipBottom = false;
        }
    } else if (s_transMode == TransMode::RetractUp) {
        uint8_t st = (s_transStep < TRANS_STEPS) ? s_transStep : (uint8_t)(TRANS_STEPS - 1);
        int16_t bandBot = (int16_t)(BODY_H - (int16_t)st * TRANS_STEP_PX);
        int16_t bandTop = (int16_t)(bandBot - TRANS_STEP_PX);
        pushY0 = (bandTop > 0) ? (int16_t)(bandTop - lipH) : 0;
        pushY1 = bandBot;
        if (bandTop > 0) {
            lipEdgeY = bandTop;
            lipBottom = true;
            retractLipOnly = true;
        }
    } else if (s_transMode == TransMode::RetractDown) {
        uint8_t st = (s_transStep < TRANS_STEPS) ? s_transStep : (uint8_t)(TRANS_STEPS - 1);
        int16_t bandTop = (int16_t)((int16_t)st * TRANS_STEP_PX);
        int16_t bandBot = (int16_t)(bandTop + TRANS_STEP_PX);
        pushY0 = bandTop;
        pushY1 = (bandBot < BODY_H) ? (int16_t)(bandBot + lipH) : BODY_H;
        if (bandBot < BODY_H) {
            lipEdgeY = bandBot;
            lipBottom = false;
            retractLipOnly = true;
        }
    } else if (s_toastVisible) {
        pushY0 = 0; // Luôn cập nhật dải 0 chứa banner thông báo
    }

    if (pushY0 < 0) pushY0 = 0;
    if (pushY1 > BODY_H) pushY1 = BODY_H;
    for (uint8_t strip = 0; strip < BODY_STRIPS; ++strip) {
        int16_t stripTop = (int16_t)strip * BODY_STRIP_H;
        int16_t stripBot = stripTop + BODY_STRIP_H;
        int16_t clipY0 = (pushY0 > stripTop) ? pushY0 : stripTop;
        int16_t clipY1 = (pushY1 < stripBot) ? pushY1 : stripBot;
        if (clipY0 >= clipY1) {
            continue;
        }
        int16_t yOff = -stripTop;
        bool onlyLipStrip = retractLipOnly && lipEdgeY >= 0 &&
                            ((lipBottom && clipY1 <= lipEdgeY) || (!lipBottom && clipY0 >= lipEdgeY));
        if (onlyLipStrip) {
            drawSheetEdgeLip(lipEdgeY, lipBottom, stripTop);
        } else {
            s_bodySpr.fillSprite(C_BG);
            fn(yOff);
            if (lipEdgeY >= 0) {
                drawSheetEdgeLip(lipEdgeY, lipBottom, stripTop);
            }
            drawNotificationBanner(-stripTop);
        }
        if (clipY0 == stripTop && clipY1 == stripBot) {
            s_bodySpr.pushSprite(0, TOPBAR_H + stripTop);
        } else {
            s_bodySpr.pushSprite(0, TOPBAR_H + clipY0,
                                 0, clipY0 - stripTop,
                                 SCREEN_W, clipY1 - clipY0);
        }
    }
}

// Vẽ dải màu chuyển sắc ngang (horizontal gradient) có cắt theo dải sprite hiện tại.
static void drawHGradClipped(int16_t x, int16_t y, int16_t w, int16_t h,
                             uint16_t cLeft, uint16_t cRight, int16_t yOff) {
    if (w <= 0 || h <= 0) return;
    int16_t sy = y + yOff;
    if (sy + h <= 0 || sy >= BODY_STRIP_H) return;
    for (int16_t dx = 0; dx < w; ++dx) {
        uint8_t t = (w > 1) ? (uint8_t)(((int32_t)dx * 255L) / (w - 1)) : 0;
        s_bodySpr.drawFastVLine(x + dx, sy, h, lerp565(cLeft, cRight, t));
    }
}

// Vẽ thẻ bo góc khử răng cưa (anti-aliased) với viền 1 px hoặc 2 px và tự động bỏ qua nếu ngoài strip.
static void drawSmoothCard(int16_t x, int16_t y, int16_t w, int16_t h, int16_t r,
                           uint16_t fill, uint16_t border, uint16_t outerBg, int16_t yOff,
                           uint8_t borderPx) {
    int16_t sy = y + yOff;
    if (sy + h <= 0 || sy >= BODY_STRIP_H) return;
    if (border == fill) {
        s_bodySpr.fillSmoothRoundRect(x, sy, w, h, r, fill, outerBg);
        return;
    }
    s_bodySpr.fillSmoothRoundRect(x, sy, w, h, r, border, outerBg);
    int16_t bw = (borderPx > 1) ? 2 : 1;
    if (w > bw * 2 && h > bw * 2) {
        s_bodySpr.fillSmoothRoundRect(x + bw, sy + bw, w - bw * 2, h - bw * 2,
                                      (r > bw) ? (r - bw) : 0, fill, border);
    }
}

// Vẽ thanh tiến độ dạng viên thuốc (capsule bar) hỗ trợ chuyển sắc ngang từ cLeft sang cRight.
static void drawCapsuleBar(int16_t x, int16_t y, int16_t w, int16_t h,
                           uint32_t val, uint32_t maxVal,
                           uint16_t cLeft, uint16_t cRight,
                           uint16_t trackBg, uint16_t outerBg, int16_t yOff) {
    int16_t sy = y + yOff;
    if (sy + h <= 0 || sy >= BODY_STRIP_H) return;
    int16_t r = h / 2;
    if (h <= 10) {
        s_bodySpr.fillRoundRect(x, sy, w, h, r, trackBg);
    } else {
        s_bodySpr.fillSmoothRoundRect(x, sy, w, h, r, trackBg, outerBg);
    }
    if (maxVal == 0 || val == 0) return;
    if (val > maxVal) val = maxVal;
    int16_t fw = (int16_t)(((int32_t)val * w) / (int32_t)maxVal);
    if (fw < 2) fw = 2;
    if (fw > w) fw = w;
    if (cLeft == cRight) {
        s_bodySpr.fillRoundRect(x, sy, fw, h, (fw <= 2 * r) ? (fw / 2) : r, cLeft);
        return;
    }
    uint16_t cEnd = lerp565(cLeft, cRight, (uint8_t)(((int32_t)fw * 255L) / w));
    if (fw <= 2 * r + 1) {
        s_bodySpr.fillRoundRect(x, sy, fw, h, fw / 2, cLeft);
    } else {
        s_bodySpr.fillRoundRect(x, sy, 2 * r + 1, h, r, cLeft);
        s_bodySpr.fillRoundRect(x + fw - 2 * r - 1, sy, 2 * r + 1, h, r, cEnd);
        drawHGradClipped(x + r, y, fw - 2 * r, h, cLeft, cEnd, yOff);
    }
}

// Vẽ vòng tròn tiến độ khử răng cưa (arc progress) theo tỷ lệ phần trăm pct trong [0..100].
static void drawRingProgress(int16_t cx, int16_t cy, int16_t r, int16_t thick,
                             uint8_t pct, uint16_t fg, uint16_t track,
                             uint16_t cardBg, int16_t yOff) {
    int16_t sy = cy + yOff;
    if (sy + r + 2 < 0 || sy - r - 2 >= BODY_STRIP_H) return;
    int16_t ir = (r > thick) ? (r - thick) : 1;
    s_bodySpr.drawSmoothArc(cx, sy, r, ir, 0, 360, track, cardBg, false);
    if (pct >= 100) {
        s_bodySpr.drawSmoothArc(cx, sy, r, ir, 0, 360, fg, cardBg, false);
    } else if (pct > 0) {
        uint32_t sweep = ((uint32_t)pct * 360UL) / 100UL;
        if (sweep < 6UL) sweep = 6UL;
        uint32_t endA = (180UL + sweep) % 360UL;
        s_bodySpr.drawSmoothArc(cx, sy, r, ir, 180, endA, fg, track, true);
    }
}

// ============================================================================
// BỘ ICON VECTOR & THÀNH PHẦN UI HIỆN ĐẠI (SLIDER KNOB, TOGGLE, KEYCAP, SCROLL)
// ============================================================================
enum class UiIcon : uint8_t {
    Piano,
    Note,
    Play,
    Record,
    Speaker,
    Mute,
    Sun,
    Led,
    Tempo,
    Clock,
    Cpu,
    Sd,
    Bluetooth,
    Wifi,
    Theme,
    Sustain,
    Octave,
    Reverb,
    Network,
    Info
};

static void drawIconGlyph(int16_t cx, int16_t cy, UiIcon icon, uint16_t fg, uint16_t bg) {
    if (cy + 8 <= 0 || cy - 8 >= BODY_STRIP_H) return;
    switch (icon) {
    case UiIcon::Piano: {
        // 4 phím trắng + 2 phím đen mini
        int16_t px = cx - 6, py = cy - 4;
        s_bodySpr.fillRoundRect(px, py, 13, 9, 1, fg);
        s_bodySpr.drawFastVLine(px + 3, py + 1, 7, bg);
        s_bodySpr.drawFastVLine(px + 6, py + 1, 7, bg);
        s_bodySpr.drawFastVLine(px + 9, py + 1, 7, bg);
        s_bodySpr.fillRect(px + 2, py, 3, 5, bg);
        s_bodySpr.fillRect(px + 8, py, 3, 5, bg);
        break;
    }
    case UiIcon::Note: {
        s_bodySpr.fillCircle(cx - 3, cy + 3, 2, fg);
        s_bodySpr.fillCircle(cx + 3, cy + 2, 2, fg);
        s_bodySpr.drawFastVLine(cx - 1, cy - 4, 7, fg);
        s_bodySpr.drawFastVLine(cx + 5, cy - 5, 7, fg);
        s_bodySpr.drawLine(cx - 1, cy - 4, cx + 5, cy - 5, fg);
        s_bodySpr.drawLine(cx - 1, cy - 3, cx + 5, cy - 4, fg);
        break;
    }
    case UiIcon::Play: {
        s_bodySpr.fillTriangle(cx - 3, cy - 5, cx - 3, cy + 5, cx + 5, cy, fg);
        break;
    }
    case UiIcon::Record: {
        s_bodySpr.drawCircle(cx, cy, 5, fg);
        s_bodySpr.fillCircle(cx, cy, 3, fg);
        break;
    }
    case UiIcon::Speaker: {
        s_bodySpr.fillRect(cx - 6, cy - 2, 3, 5, fg);
        s_bodySpr.fillTriangle(cx - 3, cy - 2, cx + 1, cy - 5, cx + 1, cy + 5, fg);
        s_bodySpr.fillTriangle(cx - 3, cy - 2, cx - 3, cy + 2, cx + 1, cy + 5, fg);
        s_bodySpr.drawFastVLine(cx + 3, cy - 2, 5, fg);
        s_bodySpr.drawFastVLine(cx + 5, cy - 4, 9, fg);
        break;
    }
    case UiIcon::Mute: {
        s_bodySpr.fillRect(cx - 6, cy - 2, 3, 5, fg);
        s_bodySpr.fillTriangle(cx - 3, cy - 2, cx + 1, cy - 5, cx + 1, cy + 5, fg);
        s_bodySpr.fillTriangle(cx - 3, cy - 2, cx - 3, cy + 2, cx + 1, cy + 5, fg);
        s_bodySpr.drawLine(cx + 2, cy - 3, cx + 6, cy + 3, fg);
        s_bodySpr.drawLine(cx + 6, cy - 3, cx + 2, cy + 3, fg);
        break;
    }
    case UiIcon::Led: {
        s_bodySpr.fillCircle(cx, cy - 1, 3, fg);
        s_bodySpr.drawFastHLine(cx - 2, cy + 3, 5, fg);
        s_bodySpr.drawFastVLine(cx - 1, cy + 4, 2, fg);
        s_bodySpr.drawFastVLine(cx + 1, cy + 4, 2, fg);
        s_bodySpr.drawPixel(cx, cy - 6, fg);
        s_bodySpr.drawPixel(cx - 5, cy - 1, fg);
        s_bodySpr.drawPixel(cx + 5, cy - 1, fg);
        break;
    }
    case UiIcon::Sun: {
        s_bodySpr.fillCircle(cx, cy, 3, fg);
        s_bodySpr.drawFastVLine(cx, cy - 6, 2, fg);
        s_bodySpr.drawFastVLine(cx, cy + 5, 2, fg);
        s_bodySpr.drawFastHLine(cx - 6, cy, 2, fg);
        s_bodySpr.drawFastHLine(cx + 5, cy, 2, fg);
        s_bodySpr.drawPixel(cx - 4, cy - 4, fg);
        s_bodySpr.drawPixel(cx + 4, cy - 4, fg);
        s_bodySpr.drawPixel(cx - 4, cy + 4, fg);
        s_bodySpr.drawPixel(cx + 4, cy + 4, fg);
        break;
    }
    case UiIcon::Tempo: {
        s_bodySpr.drawTriangle(cx, cy - 5, cx - 5, cy + 5, cx + 5, cy + 5, fg);
        s_bodySpr.drawLine(cx, cy + 4, cx + 3, cy - 3, fg);
        s_bodySpr.fillCircle(cx + 2, cy - 1, 1, fg);
        break;
    }
    case UiIcon::Clock: {
        s_bodySpr.drawCircle(cx, cy, 5, fg);
        s_bodySpr.drawFastVLine(cx, cy - 3, 4, fg);
        s_bodySpr.drawFastHLine(cx, cy, 3, fg);
        break;
    }
    case UiIcon::Cpu: {
        s_bodySpr.drawRoundRect(cx - 4, cy - 4, 9, 9, 1, fg);
        s_bodySpr.fillRect(cx - 2, cy - 2, 5, 5, fg);
        s_bodySpr.drawFastVLine(cx - 2, cy - 6, 2, fg);
        s_bodySpr.drawFastVLine(cx + 2, cy - 6, 2, fg);
        s_bodySpr.drawFastVLine(cx - 2, cy + 5, 2, fg);
        s_bodySpr.drawFastVLine(cx + 2, cy + 5, 2, fg);
        s_bodySpr.drawFastHLine(cx - 6, cy - 2, 2, fg);
        s_bodySpr.drawFastHLine(cx - 6, cy + 2, 2, fg);
        s_bodySpr.drawFastHLine(cx + 5, cy - 2, 2, fg);
        s_bodySpr.drawFastHLine(cx + 5, cy + 2, 2, fg);
        break;
    }
    case UiIcon::Sd: {
        s_bodySpr.drawRoundRect(cx - 4, cy - 5, 9, 11, 1, fg);
        s_bodySpr.drawFastVLine(cx - 2, cy - 3, 3, fg);
        s_bodySpr.drawFastVLine(cx,     cy - 3, 3, fg);
        s_bodySpr.drawFastVLine(cx + 2, cy - 3, 3, fg);
        break;
    }
    case UiIcon::Bluetooth: {
        s_bodySpr.drawFastVLine(cx, cy - 5, 11, fg);
        s_bodySpr.drawLine(cx, cy - 5, cx + 4, cy - 2, fg);
        s_bodySpr.drawLine(cx + 4, cy - 2, cx - 3, cy + 3, fg);
        s_bodySpr.drawLine(cx, cy + 5, cx + 4, cy + 2, fg);
        s_bodySpr.drawLine(cx + 4, cy + 2, cx - 3, cy - 3, fg);
        break;
    }
    case UiIcon::Wifi: {
        s_bodySpr.fillCircle(cx, cy + 4, 1, fg);
        s_bodySpr.drawFastHLine(cx - 2, cy + 1, 5, fg);
        s_bodySpr.drawPixel(cx - 3, cy + 2, fg);
        s_bodySpr.drawPixel(cx + 3, cy + 2, fg);
        s_bodySpr.drawFastHLine(cx - 4, cy - 2, 9, fg);
        s_bodySpr.drawPixel(cx - 5, cy - 1, fg);
        s_bodySpr.drawPixel(cx + 5, cy - 1, fg);
        s_bodySpr.drawFastHLine(cx - 5, cy - 5, 11, fg);
        s_bodySpr.drawPixel(cx - 6, cy - 4, fg);
        s_bodySpr.drawPixel(cx + 6, cy - 4, fg);
        break;
    }
    case UiIcon::Theme: {
        s_bodySpr.drawCircle(cx, cy, 5, fg);
        s_bodySpr.fillRect(cx, cy - 4, 4, 9, fg);
        s_bodySpr.drawPixel(cx + 4, cy - 2, fg);
        s_bodySpr.drawPixel(cx + 4, cy - 1, fg);
        s_bodySpr.drawPixel(cx + 4, cy,     fg);
        s_bodySpr.drawPixel(cx + 4, cy + 1, fg);
        s_bodySpr.drawPixel(cx + 4, cy + 2, fg);
        s_bodySpr.drawPixel(cx + 3, cy - 4, bg);
        s_bodySpr.drawPixel(cx + 3, cy + 4, bg);
        break;
    }
    case UiIcon::Sustain: {
        // Biểu tượng bàn đạp Sustain (đế phẳng + cần đạp nghiêng)
        s_bodySpr.fillRect(cx - 6, cy + 3, 13, 3, fg);
        s_bodySpr.fillRect(cx - 5, cy - 1, 4, 4, fg);
        s_bodySpr.drawLine(cx - 2, cy + 1, cx + 5, cy - 4, fg);
        s_bodySpr.drawLine(cx - 1, cy + 2, cx + 6, cy - 3, fg);
        s_bodySpr.fillCircle(cx + 5, cy - 3, 1, fg);
        break;
    }
    case UiIcon::Octave: {
        // Biểu tượng mũi tên lên/xuống đổi quãng tám
        s_bodySpr.fillTriangle(cx - 3, cy - 5, cx - 6, cy - 1, cx, cy - 1, fg);
        s_bodySpr.drawFastVLine(cx - 3, cy - 1, 5, fg);
        s_bodySpr.fillTriangle(cx + 3, cy + 5, cx, cy + 1, cx + 6, cy + 1, fg);
        s_bodySpr.drawFastVLine(cx + 3, cy - 4, 5, fg);
        break;
    }
    case UiIcon::Reverb: {
        // Biểu tượng sóng vang phòng hòa nhạc đồng tâm
        s_bodySpr.fillCircle(cx - 3, cy, 2, fg);
        s_bodySpr.drawCircle(cx - 3, cy, 4, fg);
        s_bodySpr.drawFastVLine(cx + 3, cy - 4, 9, fg);
        s_bodySpr.drawFastVLine(cx + 5, cy - 2, 5, fg);
        break;
    }
    case UiIcon::Network: {
        // Biểu tượng địa cầu Network / Cloud OTA
        s_bodySpr.drawCircle(cx, cy, 5, fg);
        s_bodySpr.drawFastHLine(cx - 5, cy, 11, fg);
        s_bodySpr.drawFastVLine(cx, cy - 5, 11, fg);
        s_bodySpr.drawFastHLine(cx - 3, cy - 3, 7, fg);
        s_bodySpr.drawFastHLine(cx - 3, cy + 3, 7, fg);
        break;
    }
    case UiIcon::Info: {
        // Biểu tượng chữ i trong vòng tròn cho màn hình thông tin thiết bị
        s_bodySpr.drawCircle(cx, cy, 5, fg);
        s_bodySpr.fillRect(cx, cy - 3, 1, 2, fg);
        s_bodySpr.fillRect(cx, cy, 1, 4, fg);
        break;
    }
    }
}

// Vẽ khối biểu tượng bo góc vuông mềm (squircle) màu đặc chứa ký hiệu vector căn giữa.
static void drawIconTile(int16_t x, int16_t y, int16_t sz, UiIcon icon,
                         uint16_t fg, uint16_t bg, uint16_t outerBg, int16_t yOff) {
    int16_t sy = y + yOff;
    if (sy + sz <= 0 || sy >= BODY_STRIP_H) return;
    // Khối biểu tượng bo góc màu đặc đi kèm ký hiệu màu sáng căn giữa
    int16_t rad = (sz >= 22) ? 6 : 5;
    s_bodySpr.fillSmoothRoundRect(x, sy, sz, sz, rad, bg, outerBg);
    drawIconGlyph(x + sz / 2, sy + sz / 2, icon, fg, bg);
}

// Vẽ thanh trượt tiến độ có tùy chọn núm kéo tròn nổi khối khi đang chỉnh giá trị.
static void drawSliderBar(int16_t x, int16_t y, int16_t w, int16_t h,
                          uint32_t val, uint32_t maxVal,
                          uint16_t cLeft, uint16_t cRight,
                          uint16_t trackBg, uint16_t outerBg, bool withKnob, int16_t yOff) {
    drawCapsuleBar(x, y, w, h, val, maxVal, cLeft, cRight, trackBg, outerBg, yOff);
    if (!withKnob || maxVal == 0) return;
    int16_t sy = y + yOff;
    if (sy + h + 6 <= 0 || sy - 6 >= BODY_STRIP_H) return;
    if (val > maxVal) val = maxVal;
    int16_t kx = x + (int16_t)(((int32_t)val * (w - 4)) / (int32_t)maxVal) + 2;
    int16_t ky = sy + h / 2;
    // Núm trượt tròn trắng kèm đường viền mảnh tạo chiều sâu
    int16_t kr = (h / 2) + 4;
    s_bodySpr.fillCircle(kx, ky, kr, C_BORDER);
    s_bodySpr.fillCircle(kx, ky, kr - 1, C_ON_ACCENT);
}

// Vẽ công tắc gạt dạng viên thuốc (anim trong [0..1] điều khiển màu nền và vị trí núm trượt).
static void drawToggleSwitch(int16_t x, int16_t y, float anim, uint16_t onCol,
                             uint16_t outerBg, int16_t yOff) {
    int16_t sy = y + yOff;
    if (sy + 20 <= 0 || sy >= BODY_STRIP_H) return;
    if (anim < 0.0f) anim = 0.0f;
    if (anim > 1.0f) anim = 1.0f;
    uint8_t t = (uint8_t)(anim * 255.0f + 0.5f);
    // Rãnh công tắc viên thuốc không viền kết hợp núm tròn trắng trượt mượt giữa hai đầu OFF/ON
    const int16_t w = 36, h = 20;
    uint16_t pillCol = lerp565(C_SLIDER_TRACK, onCol, t);
    s_bodySpr.fillSmoothRoundRect(x, sy, w, h, h / 2, pillCol, outerBg);
    int16_t knobX = x + 10 + (int16_t)((float)(w - 20) * anim + 0.5f);
    s_bodySpr.fillCircle(knobX, sy + h / 2, 8, C_ON_ACCENT);
}

// Vẽ thanh cuộn dọc mảnh ở mép phải danh sách theo tọa độ cuộn mượt theo pixel.
static void drawScrollbarF(int16_t x, int16_t y, int16_t h,
                           float scrollPx, float maxScrollPx, uint8_t visible, uint8_t total, int16_t yOff) {
    if (total <= visible || h <= 8 || maxScrollPx <= 0.0f) return;
    int16_t sy = y + yOff;
    if (sy + h <= 0 || sy >= BODY_STRIP_H) return;
    s_bodySpr.fillSmoothRoundRect(x, sy, 3, h, 1, C_SLIDER_TRACK, C_BG);
    int16_t thumbH = (int16_t)(((int32_t)visible * h) / total);
    if (thumbH < 14) thumbH = 14;
    float frac = scrollPx / maxScrollPx;
    if (frac < 0.0f) frac = 0.0f;
    if (frac > 1.0f) frac = 1.0f;
    int16_t thumbY = sy + (int16_t)(frac * (float)(h - thumbH) + 0.5f);
    s_bodySpr.fillSmoothRoundRect(x, thumbY, 3, thumbH, 1, C_BLUE, C_SLIDER_TRACK);
}

// Vẽ thanh gợi ý phím bấm vật lý căn giữa ở đáy màn hình (tối đa 3 cặp phím - chức năng).
static void drawFooterKeycaps(const char* k1, const char* l1,
                              const char* k2, const char* l2,
                              const char* k3, const char* l3,
                              uint16_t accent1, int16_t yOff) {
    const int16_t fy = BODY_H - 16;
    int16_t sy = fy + yOff;
    if (sy + 16 <= 0 || sy >= BODY_STRIP_H) return;

    struct HintItem { const char* k; const char* l; uint16_t col; };
    HintItem hs[3] = {{k1, l1, accent1}, {k2, l2, C_BLUE}, {k3, l3, C_TEXT}};

    int16_t totalW = 0;
    int16_t kw[3] = {}, lw[3] = {};
    uint8_t cnt = 0;
    for (int i = 0; i < 3; ++i) {
        if (hs[i].k == NULL || hs[i].k[0] == '\0') continue;
        kw[i] = (int16_t)(s_bodySpr.textWidth(hs[i].k, 1) + 12);
        lw[i] = (int16_t)(s_bodySpr.textWidth(hs[i].l, 1) + 4);
        totalW += kw[i] + lw[i] + ((cnt > 0) ? 8 : 0);
        cnt++;
    }

    int16_t x = (SCREEN_W - totalW) / 2;
    for (int i = 0; i < 3; ++i) {
        if (hs[i].k == NULL || hs[i].k[0] == '\0') continue;
        // Nút gợi ý bo góc mảnh có viền phân tách rõ nhãn phím bấm
        s_bodySpr.fillSmoothRoundRect(x, sy, kw[i], 14, 4, C_BORDER_SUB, C_BG);
        s_bodySpr.fillSmoothRoundRect(x + 1, sy + 1, kw[i] - 2, 12, 3, C_PANEL, C_BORDER_SUB);
        s_bodySpr.setTextFont(1);
        s_bodySpr.setTextDatum(MC_DATUM);
        s_bodySpr.setTextColor(hs[i].col, C_PANEL);
        s_bodySpr.drawString(hs[i].k, x + kw[i] / 2, sy + 7);

        s_bodySpr.setTextDatum(ML_DATUM);
        s_bodySpr.setTextColor(C_TEXT_DIM, C_BG);
        s_bodySpr.drawString(hs[i].l, x + kw[i] + 4, sy + 7);
        x += kw[i] + lw[i] + 8;
    }
}

// Vẽ riêng phần khay 37 phím thực (C3..C6: 22 phím trắng + 15 phím đen) dùng chung cho cả vẽ toàn phần & cập nhật dirty-rect
static void drawLivePianoKeysOnly(int16_t x, int16_t y, uint64_t heldMask,
                                  uint16_t whiteHi, uint16_t blackHi, int16_t yOff) {
    // Khay phím chìm: 22 phím trắng x 13 px = 286 px căn giữa hoàn hảo trong 300 px
    const int16_t x0 = x + 7;
    const int16_t ky = y + 5 + yOff;
    const int16_t kh = 42;
    const int16_t kw = 12;
    const int16_t pitch = 13;
    if (ky + kh + 1 <= 0 || ky - 1 >= BODY_STRIP_H) return;

    const uint16_t trayCol = (Settings::uiTheme() == 0) ? C_TRACK : C_SLIDER_TRACK;
    s_bodySpr.fillRoundRect(x0 - 1, ky - 1, 22 * pitch + 1, kh + 2, 3, trayCol);

    static const int8_t WHITE_SLOT[12] = {0, -1, 1, -1, 2, 3, -1, 4, -1, 5, -1, 6};
    static const int8_t BLACK_LEFT[12] = {-1, 0, -1, 1, -1, -1, 3, -1, 4, -1, 5, -1};
    const uint16_t whitePressedTop = lerp565(whiteHi, C_KEY_BLACK, 64);
    const uint16_t blackBevelCol = lerp565(C_KEY_BLACK, C_KEY_WHITE, 64);

    // 1. Vẽ 22 phím trắng trước
    const int16_t octBase = (int16_t)MIDI_NOTE_BASE + (int16_t)Settings::octaveShift() * 12;
    for (uint8_t k = 0; k < NUM_PIANO_KEYS; ++k) {
        int8_t slot = WHITE_SLOT[k % 12U];
        if (slot < 0) continue;
        int16_t wi = (int16_t)(k / 12U) * 7 + slot;
        int16_t kx = x0 + wi * pitch;
        bool held = (heldMask & (1ULL << k)) != 0ULL;
        uint16_t col = held ? whiteHi : C_KEY_WHITE;
        s_bodySpr.fillRoundRect(kx, ky, kw, kh, 2, col);
        if (held) {
            s_bodySpr.fillRect(kx, ky, kw, 3, whitePressedTop);
        } else if ((k % 12U) == 0U) {
            // Chấm xanh dương định vị đúng phím Đô giữa C4 (MIDI 60) theo Octave Shift hiện tại
            bool isMiddleC = ((octBase + (int16_t)k) == 60);
            uint16_t dotCol = isMiddleC ? C_BLUE : C_SLIDER_TRACK;
            s_bodySpr.fillCircle(kx + kw / 2, ky + kh - 5, isMiddleC ? 2 : 1, dotCol);
        }
    }

    // 2. Vẽ đè 15 phím đen lên đúng rãnh giữa các phím trắng
    const int16_t bw = 7;
    const int16_t bh = 25;
    for (uint8_t k = 0; k < NUM_PIANO_KEYS; ++k) {
        int8_t leftSlot = BLACK_LEFT[k % 12U];
        if (leftSlot < 0) continue;
        int16_t wi = (int16_t)(k / 12U) * 7 + leftSlot;
        int16_t bx = x0 + (wi + 1) * pitch - 4;
        bool held = (heldMask & (1ULL << k)) != 0ULL;
        if (held) {
            s_bodySpr.fillRoundRect(bx, ky, bw, bh, 2, C_KEY_BLACK);
            s_bodySpr.fillRoundRect(bx + 1, ky + 1, bw - 2, bh - 2, 1, blackHi);
        } else {
            s_bodySpr.fillRoundRect(bx, ky, bw, bh, 2, C_KEY_BLACK);
            s_bodySpr.drawFastHLine(bx + 1, ky + bh - 3, bw - 2, blackBevelCol);
        }
    }
}

// Tính khoảng ngang nhỏ nhất [x0..x1] bao trọn các phím vừa thay đổi trên khay 37 phím
static bool pianoKeysDirtySpanX(int16_t cardX, uint64_t diffMask, int16_t& x0Out, int16_t& x1Out) {
    if (diffMask == 0ULL) return false;
    static const int8_t WHITE_SLOT[12] = {0, -1, 1, -1, 2, 3, -1, 4, -1, 5, -1, 6};
    static const int8_t BLACK_LEFT[12] = {-1, 0, -1, 1, -1, -1, 3, -1, 4, -1, 5, -1};
    const int16_t keyX0 = cardX + 7;
    const int16_t pitch = 13;
    const int16_t minX = keyX0 - 1;
    const int16_t maxX = keyX0 + 22 * pitch - 1;

    int16_t lo = maxX;
    int16_t hi = minX;
    for (uint8_t k = 0; k < NUM_PIANO_KEYS; ++k) {
        if ((diffMask & (1ULL << k)) == 0ULL) continue;
        int8_t slot = WHITE_SLOT[k % 12U];
        int16_t kl, kr;
        if (slot >= 0) {
            int16_t wi = (int16_t)(k / 12U) * 7 + slot;
            kl = keyX0 + wi * pitch - 4;
            kr = keyX0 + wi * pitch + 15;
        } else {
            int16_t wi = (int16_t)(k / 12U) * 7 + BLACK_LEFT[k % 12U];
            kl = keyX0 + (wi + 1) * pitch - 6;
            kr = keyX0 + (wi + 1) * pitch + 4;
        }
        if (kl < lo) lo = kl;
        if (kr > hi) hi = kr;
    }
    if (lo < minX) lo = minX;
    if (hi > maxX) hi = maxX;
    if (lo > hi) return false;
    x0Out = lo;
    x1Out = hi;
    return true;
}

// Thanh báo mép trái/phải khi có nốt MIDI trầm hơn hoặc cao hơn dải 37 phím hiện tại
static void drawPianoEdgeIndicators(int16_t x, int16_t y, bool outLow, bool outHigh,
                                    uint16_t accent, int16_t yOff) {
    const int16_t iy = y + 12 + yOff;
    const int16_t ih = 28;
    if (iy + ih <= 0 || iy >= BODY_STRIP_H) return;
    s_bodySpr.fillRoundRect(x + 2, iy, 3, ih, 1, outLow ? accent : C_PANEL);
    s_bodySpr.fillRoundRect(x + 295, iy, 3, ih, 1, outHigh ? accent : C_PANEL);
}

// Bàn phím trực quan 37 phím thực (22 phím trắng + 15 phím đen) sáng theo thời gian thực
static void drawLivePiano37(int16_t x, int16_t y, uint64_t heldMask,
                            bool outLow, bool outHigh,
                            uint16_t whiteHi, uint16_t blackHi, int16_t yOff) {
    const int16_t cardW = 300;
    const int16_t cardH = 52;
    int16_t sy = y + yOff;
    if (sy + cardH <= 0 || sy >= BODY_STRIP_H) return;

    drawSmoothCard(x, y, cardW, cardH, 12, C_PANEL, C_BORDER_SUB, C_BG, yOff);
    drawPianoEdgeIndicators(x, y, outLow, outHigh, whiteHi, yOff);
    drawLivePianoKeysOnly(x, y, heldMask, whiteHi, blackHi, yOff);
}

// Quy đổi cường độ tín hiệu Wi-Fi (RSSI tính bằng dBm) sang 0..4 vạch sóng hiển thị trên TopBar.
static uint8_t wifiSignalBars(bool connected, int8_t rssi) {
    if (!connected) return 0;
    if (rssi >= -60) return 4;
    if (rssi >= -70) return 3;
    if (rssi >= -80) return 2;
    return 1;
}

// Vẽ biểu tượng sóng Wi-Fi 4 cung đồng tâm khử răng cưa trên thanh trạng thái TopBar.
static void drawTopWifiSignal(TFT_eSprite& spr, int16_t cx, uint8_t bars) {
    uint16_t activeCol = C_GREEN;
    if (bars == 2) {
        activeCol = C_YELLOW;
    } else if (bars == 1) {
        activeCol = C_ORANGE;
    }
    const uint16_t dimCol = C_SLIDER_TRACK;
    const int16_t cy = 18;

    spr.drawSmoothArc(cx, cy, 12, 11, 134, 226, (bars >= 4) ? activeCol : dimCol, C_TOPBAR, true);
    spr.drawSmoothArc(cx, cy, 9,  8,  136, 224, (bars >= 3) ? activeCol : dimCol, C_TOPBAR, true);
    spr.drawSmoothArc(cx, cy, 6,  5,  138, 222, (bars >= 2) ? activeCol : dimCol, C_TOPBAR, true);
    spr.drawSpot((float)cx, 17.5f, 1.4f, (bars >= 1) ? activeCol : dimCol, C_TOPBAR);
}

// Vẽ biểu tượng Bluetooth (BLE MIDI / BLE Provisioning) trên thanh TopBar; thêm 2 chấm hai bên khi đã kết nối.
static void drawTopBleIcon(TFT_eSprite& spr, int16_t cx, bool connected, bool provActive) {
    uint16_t col = connected ? C_CYAN : (provActive ? C_GREEN : C_BLUE);
    spr.drawFastVLine(cx, 5, 13, col);
    spr.drawLine(cx, 5, cx + 4, 8, col);
    spr.drawLine(cx + 4, 8, cx - 3, 14, col);
    spr.drawLine(cx, 17, cx + 4, 14, col);
    spr.drawLine(cx + 4, 14, cx - 3, 8, col);
    if (connected) {
        spr.fillRect(cx - 5, 11, 2, 2, col);
        spr.fillRect(cx + 5, 11, 2, 2, col);
    }
}

// Vẽ biểu tượng kết nối USB (USB-MIDI / USB CDC) trên thanh TopBar.
static void drawTopUsbIcon(TFT_eSprite& spr, int16_t cx) {
    const uint16_t col = C_CYAN;
    spr.drawFastVLine(cx, 6, 11, col);
    spr.fillTriangle(cx, 4, cx - 2, 7, cx + 2, 7, col);
    spr.fillCircle(cx, 17, 1, col);
    spr.drawLine(cx, 13, cx - 4, 10, col);
    spr.fillCircle(cx - 4, 9, 1, col);
    spr.drawLine(cx, 12, cx + 4, 9, col);
    spr.fillRect(cx + 3, 7, 3, 3, col);
}

// Vẽ chỉ báo đang ghi âm (chấm đỏ nhấp nháy 1 Hz) hoặc đang phát lại tệp MIDI (tam giác cam) trên TopBar.
static void drawTopRecPlayIcon(TFT_eSprite& spr, int16_t cx, bool recOn, uint32_t nowMs) {
    if (recOn) {
        bool pulse = ((nowMs / 500UL) % 2UL) == 0UL;
        spr.drawCircle(cx, 11, 5, C_RED);
        spr.fillCircle(cx, 11, 3, pulse ? C_RED : C_RED_DARK);
    } else {
        spr.fillTriangle(cx - 4, 6, cx - 4, 16, cx + 5, 11, C_ORANGE);
    }
}

// ============================================================================
// THANH TRẠNG THÁI TOP BAR (320x24 — 16-BIT ANTI-ALIASED)
// ============================================================================
static void drawTopBar(const AppSnapshot& app, const PowerStatus& pwr, uint8_t volPct,
                       const RtcDateTime& dt, bool usbOn, const NetOtaStatus& ns,
                       bool recOn, bool playOn, bool bleOn, bool bleConn, bool provOn, uint32_t nowMs) {
    TFT_eSprite& s_topSpr = s_bodySpr; // Dùng chung 1 sprite 320x54 tiết kiệm ~15 KiB Heap
    // Nền thanh trạng thái phẳng kèm đường phân tách mảnh 1 px phía dưới
    s_topSpr.fillRect(0, 0, SCREEN_W, TOPBAR_H - 1, C_TOPBAR);
    s_topSpr.drawFastHLine(0, TOPBAR_H - 1, SCREEN_W, C_BORDER_SUB);

    // 1. Nhãn chế độ chơi dạng viên thuốc tô màu (FREE = Xanh dương, PRAC = Xanh lá, DEMO = Cam)
    const char* modeStr = "FREE";
    uint16_t modeFg = C_BLUE;
    uint16_t modeBg = C_BLUE_DARK;
    if (app.mode == PlayMode::Practice) {
        modeStr = "PRAC";
        modeFg = C_GREEN;
        modeBg = C_GREEN_DARK;
    } else if (app.mode == PlayMode::Demo) {
        modeStr = "DEMO";
        modeFg = C_ORANGE;
        modeBg = C_ORANGE_DARK;
    }

    s_topSpr.fillSmoothRoundRect(4, 3, 54, 17, 8, modeBg, C_TOPBAR);
    s_topSpr.drawSpot(12, 11.5f, 2.5f, modeFg, modeBg);
    s_topSpr.setTextFont(1);
    s_topSpr.setTextDatum(ML_DATUM);
    s_topSpr.setTextColor(modeFg, modeBg);
    s_topSpr.drawString(modeStr, 19, 12);

    // 2. Biểu tượng loa + Âm lượng (hiển thị MUTE màu cam khi người dùng tắt loa ngoài hoặc vàng khi ngủ Idle)
    int16_t spkX = 63;
    const bool spkMuted = (pwr.idle || pwr.userMuted);
    uint16_t spkCol = pwr.userMuted ? C_ORANGE : (pwr.idle ? C_YELLOW : C_TEXT_DIM);
    s_topSpr.fillRect(spkX, 9, 3, 5, spkCol);
    s_topSpr.fillTriangle(spkX + 3, 9, spkX + 7, 5, spkX + 7, 17, spkCol);
    s_topSpr.fillTriangle(spkX + 3, 9, spkX + 3, 13, spkX + 7, 17, spkCol);
    if (pwr.userMuted) {
        s_topSpr.drawLine(spkX, 17, spkX + 8, 5, C_ORANGE);
    }

    char volBuf[12];
    if (spkMuted) {
        snprintf(volBuf, sizeof(volBuf), "MUTE");
    } else {
        snprintf(volBuf, sizeof(volBuf), "%u%%", (unsigned)volPct);
    }
    s_topSpr.setTextFont(2);
    s_topSpr.setTextDatum(ML_DATUM);
    s_topSpr.setTextColor(spkMuted ? spkCol : C_TEXT, C_TOPBAR);
    s_topSpr.drawString(volBuf, spkX + 10, 12);

    // 2B. Đồng hồ RTC (dấu ':' sáng/mờ nhịp nhàng)
    char hhBuf[4], mmBuf[4];
    snprintf(hhBuf, sizeof(hhBuf), "%02u", (unsigned)dt.hour);
    snprintf(mmBuf, sizeof(mmBuf), "%02u", (unsigned)dt.minute);
    s_topSpr.setTextFont(2);
    s_topSpr.setTextDatum(MR_DATUM);
    s_topSpr.setTextColor(C_TEXT, C_TOPBAR);
    s_topSpr.drawString(hhBuf, 139, 12);
    s_topSpr.setTextDatum(MC_DATUM);
    s_topSpr.setTextColor(((dt.second % 2U) == 0U) ? C_BLUE : C_SLIDER_TRACK, C_TOPBAR);
    s_topSpr.drawString(":", 142, 11);
    s_topSpr.setTextDatum(ML_DATUM);
    s_topSpr.setTextColor(C_TEXT, C_TOPBAR);
    s_topSpr.drawString(mmBuf, 145, 12);

    // 3. Trạng thái nguồn bên phải (không hiện điện áp V; chỉ hiện % pin hoặc nguồn sạc)
    int16_t pwrLeftX = SCREEN_W - 8;
    if (pwr.lowBattery) {
        bool blinkOn = ((nowMs / 500UL) % 2UL) == 0UL;
        uint16_t bg = blinkOn ? C_RED : C_RED_DARK;
        uint16_t fg = blinkOn ? C_ON_ACCENT : C_RED;
        char lowBuf[16];
        if (pwr.batteryPresent) {
            snprintf(lowBuf, sizeof(lowBuf), "LOW %u%%", (unsigned)pwr.percent);
        } else {
            snprintf(lowBuf, sizeof(lowBuf), "LOW BAT");
        }
        pwrLeftX = 248;
        s_topSpr.fillSmoothRoundRect(248, 3, 66, 17, 8, bg, C_TOPBAR);
        s_topSpr.setTextFont(2);
        s_topSpr.setTextDatum(MC_DATUM);
        s_topSpr.setTextColor(fg, bg);
        s_topSpr.drawString(lowBuf, 281, 12);
    } else if (pwr.onAdapter) {
        char pwrBuf[16];
        if (pwr.batteryPresent) {
            snprintf(pwrBuf, sizeof(pwrBuf), "%u%%", (unsigned)pwr.percent);
        } else {
            snprintf(pwrBuf, sizeof(pwrBuf), "USB");
        }
        s_topSpr.setTextFont(2);
        int16_t wText = s_topSpr.textWidth(pwrBuf, 2);
        int16_t px = SCREEN_W - 8 - wText - 14;
        pwrLeftX = px - 1;
        s_topSpr.fillRect(px, 6, 2, 4, C_CYAN);
        s_topSpr.fillRect(px + 5, 6, 2, 4, C_CYAN);
        s_topSpr.fillSmoothRoundRect(px - 1, 9, 9, 6, 2, C_CYAN, C_TOPBAR);
        s_topSpr.drawFastVLine(px + 3, 15, 4, C_CYAN);

        s_topSpr.setTextDatum(MR_DATUM);
        s_topSpr.setTextColor(C_CYAN, C_TOPBAR);
        s_topSpr.drawString(pwrBuf, SCREEN_W - 8, 12);
    } else {
        char batBuf[16];
        if (!pwr.batteryPresent) {
            snprintf(batBuf, sizeof(batBuf), "--%%");
        } else {
            snprintf(batBuf, sizeof(batBuf), "%u%%", (unsigned)pwr.percent);
        }

        s_topSpr.setTextFont(2);
        int16_t wText = s_topSpr.textWidth(batBuf, 2);
        int16_t bx = SCREEN_W - 8 - wText - 26;
        int16_t by = 6;
        pwrLeftX = bx;

        s_topSpr.drawRoundRect(bx, by, 20, 11, 2, C_TEXT);
        s_topSpr.fillRect(bx + 20, by + 3, 2, 5, C_TEXT);

        if (pwr.batteryPresent) {
            uint16_t fillCol = C_GREEN;
            if (pwr.percent <= 20) {
                fillCol = C_RED;
            } else if (pwr.percent <= 50) {
                fillCol = C_YELLOW;
            }
            int16_t fillW = (int16_t)(((int32_t)pwr.percent * 16L + 50L) / 100L);
            if (fillW > 0) {
                s_topSpr.fillRoundRect(bx + 2, by + 2, fillW, 7, 1, fillCol);
            }
        }

        s_topSpr.setTextDatum(MR_DATUM);
        s_topSpr.setTextColor(C_TEXT, C_TOPBAR);
        s_topSpr.drawString(batBuf, SCREEN_W - 8, 12);
    }

    // 2C. Toàn bộ cụm icon trạng thái (Wi-Fi sóng + BLE + USB + REC/PLY) xếp sát nhau từ phải sang trái
    {
        const int16_t minLeft = 166;
        int16_t curRight = pwrLeftX - 7;

        const bool showWifi = ns.wifiConnected || (ns.enabled && ns.ssid[0] != '\0');
        if (showWifi && (curRight - 18) >= minLeft) {
            drawTopWifiSignal(s_topSpr, curRight - 9, wifiSignalBars(ns.wifiConnected, ns.rssi));
            curRight -= 22;
        }

        if (bleOn || provOn) {
            int16_t bw = bleConn ? 12 : 10;
            if ((curRight - bw) >= minLeft) {
                drawTopBleIcon(s_topSpr, curRight - bw / 2, bleConn, provOn);
                curRight -= (bw + 5);
            }
        }

        if (usbOn && (curRight - 11) >= minLeft) {
            drawTopUsbIcon(s_topSpr, curRight - 5);
            curRight -= 15;
        }

        if ((recOn || playOn) && (curRight - 11) >= minLeft) {
            drawTopRecPlayIcon(s_topSpr, curRight - 5, recOn, nowMs);
            curRight -= 15;
        }
    }

    s_topSpr.pushSprite(0, 0, 0, 0, SCREEN_W, TOPBAR_H);
}

// ============================================================================
// VẼ MÀN HÌNH CHƠI ĐÀN (PLAY_SCREEN — 16-BIT TỐI GIẢN HIỆN ĐẠI)
// ============================================================================
// Vẽ thẻ thông số nhanh nhỏ gọn (gồm biểu tượng, nhãn, giá trị và thanh trượt tiến độ).
static void drawMiniStatPill(int16_t x, int16_t y, int16_t w, int16_t h,
                             UiIcon icon, const char* label, uint8_t pct,
                             uint16_t cLeft, uint16_t cRight, uint16_t iconBg, int16_t yOff,
                             const char* overrideVal = nullptr, uint16_t overrideCol = 0) {
    (void)iconBg;
    // Khối thẻ điều khiển nhanh bo góc r = 12, biểu tượng màu nhấn nổi bật
    drawSmoothCard(x, y, w, h, 12, C_PANEL, C_BORDER_SUB, C_BG, yOff);
    drawIconTile(x + 7, y + 8, 22, icon, C_ON_ACCENT,
                 (overrideVal != nullptr && overrideCol != 0) ? overrideCol : cRight, C_PANEL, yOff);

    s_bodySpr.setTextFont(1);
    s_bodySpr.setTextDatum(TL_DATUM);
    s_bodySpr.setTextColor(C_MUTED, C_PANEL);
    s_bodySpr.drawString(label, x + 34, y + 7 + yOff);

    char valBuf[10];
    if (overrideVal != nullptr) {
        strlcpy(valBuf, overrideVal, sizeof(valBuf));
    } else {
        snprintf(valBuf, sizeof(valBuf), "%u%%", (unsigned)pct);
    }
    s_bodySpr.setTextFont(2);
    s_bodySpr.setTextDatum(TR_DATUM);
    s_bodySpr.setTextColor((overrideVal != nullptr && overrideCol != 0) ? overrideCol : C_TEXT, C_PANEL);
    s_bodySpr.drawString(valBuf, x + w - 9, y + 4 + yOff);

    drawSliderBar(x + 34, y + h - 11, w - 43, 5, (overrideVal != nullptr) ? 0U : pct, 100,
                  cLeft, cRight, C_SLIDER_TRACK, C_PANEL, false, yOff);
}

// Các thành phần con dùng chung cho vẽ toàn màn hình & cập nhật siêu tốc dirty-rect của Free Play:
// - drawFreePlayRecBadge(): huy hiệu trạng thái REC / PLAY góc phải thẻ chính.
static void drawFreePlayRecBadge(int16_t x, int16_t y, bool recording, bool pulse, int16_t yOff) {
    uint16_t stFg = recording ? C_RED : C_ORANGE;
    uint16_t stBg = recording ? C_RED_DARK : C_ORANGE_DARK;
    drawSmoothCard(x, y, 52, 18, 9, stBg, stBg, C_PANEL, yOff);
    s_bodySpr.drawSpot(x + 11, y + 9 + yOff, 2.8f,
                       recording ? (pulse ? C_RED : C_RED_DARK) : C_ORANGE, stBg);
    s_bodySpr.setTextFont(1);
    s_bodySpr.setTextDatum(ML_DATUM);
    s_bodySpr.setTextColor(stFg, stBg);
    s_bodySpr.drawString(recording ? "REC" : "PLAY", x + 19, y + 9 + yOff);
}

// Ô hiển thị hợp âm / tên nốt trực tiếp, bộ đếm REC/PLAY, hoặc dải phím & hiệu ứng hiện hành khi nghỉ.
static void drawFreePlayHarmonyTile(int16_t x, int16_t y, int16_t w, int16_t h,
                                    bool liveGlow, bool hasHarmony, bool isRecOrPlay,
                                    const MidiRecStatus& rec, uint16_t keyAccent, int16_t yOff) {
    drawSmoothCard(x, y, w, h, 10, C_TRACK, C_TRACK, C_PANEL, yOff);

    s_bodySpr.setTextFont(1);
    s_bodySpr.setTextDatum(TL_DATUM);
    s_bodySpr.setTextColor(C_MUTED, C_TRACK);
    if (hasHarmony) {
        s_bodySpr.drawString(s_lastHarmonyIsChord ? "CHORD" : "NOTE", x + 8, y + 4 + yOff);

        const int16_t pillW = 36, pillH = 12;
        const int16_t pillX = x + w - pillW - 6;
        const int16_t pillY = y + 2;
        uint16_t pBg = liveGlow ? keyAccent : C_PANEL;
        uint16_t pFg = liveGlow ? C_ON_ACCENT : C_MUTED;
        if (pillY + yOff + pillH > 0 && pillY + yOff < BODY_STRIP_H) {
            s_bodySpr.fillSmoothRoundRect(pillX, pillY + yOff, pillW, pillH, 6, pBg, C_TRACK);
            s_bodySpr.setTextFont(1);
            s_bodySpr.setTextDatum(MC_DATUM);
            s_bodySpr.setTextColor(pFg, pBg);
            s_bodySpr.drawString(liveGlow ? "LIVE" : "LAST", pillX + pillW / 2, pillY + 6 + yOff);
        }

        s_bodySpr.setFreeFont(&FreeSansBold12pt7b);
        if (s_bodySpr.textWidth(s_lastHarmonyMain) > 170) {
            s_bodySpr.setTextFont(2);
        }
        uint16_t mainCol = liveGlow ? keyAccent : C_TEXT_DIM;
        s_bodySpr.setTextDatum(ML_DATUM);
        s_bodySpr.setTextColor(mainCol, mainCol);
        s_bodySpr.drawString(s_lastHarmonyMain, x + 8, y + 24 + yOff);

        s_bodySpr.setTextFont(1);
        s_bodySpr.setTextDatum(TL_DATUM);
        s_bodySpr.setTextColor(C_MUTED, C_TRACK);
        s_bodySpr.drawString(s_lastHarmonySub, x + 8, y + 37 + yOff);
    } else if (isRecOrPlay) {
        s_bodySpr.drawString(rec.recording ? "RECORDING" : "PLAYING", x + 8, y + 4 + yOff);

        uint32_t sec = rec.elapsedMs / 1000UL;
        char timeBuf[16];
        snprintf(timeBuf, sizeof(timeBuf), "%02lu:%02lu",
                 (unsigned long)(sec / 60UL), (unsigned long)(sec % 60UL));
        uint16_t tCol = rec.recording ? C_RED : C_ORANGE;
        s_bodySpr.setFreeFont(&FreeSansBold12pt7b);
        s_bodySpr.setTextDatum(ML_DATUM);
        s_bodySpr.setTextColor(tCol, tCol);
        s_bodySpr.drawString(timeBuf, x + 8, y + 24 + yOff);

        s_bodySpr.setTextFont(1);
        s_bodySpr.setTextDatum(TL_DATUM);
        s_bodySpr.setTextColor(C_TEXT_DIM, C_TRACK);
        s_bodySpr.drawString((rec.fileName[0] != '\0') ? rec.fileName : "MIDI SD",
                             x + 8, y + 37 + yOff);
    } else {
        const int8_t oct = Settings::octaveShift();
        const uint8_t rev = Settings::reverbLevel();
        const bool sust = Audio.sustain();
        const bool metro = Audio.metronome();

        s_bodySpr.drawString("FREE PLAY", x + 8, y + 4 + yOff);
        if (oct != 0) {
            char octPill[10];
            snprintf(octPill, sizeof(octPill), "OCT %+d", (int)oct);
            const int16_t pw = 42, ph = 12;
            const int16_t px = x + w - pw - 6;
            const int16_t py = y + 2;
            if (py + yOff + ph > 0 && py + yOff < BODY_STRIP_H) {
                s_bodySpr.fillSmoothRoundRect(px, py + yOff, pw, ph, 6, C_VIOLET_DARK, C_TRACK);
                s_bodySpr.setTextFont(1);
                s_bodySpr.setTextDatum(MC_DATUM);
                s_bodySpr.setTextColor(C_VIOLET, C_VIOLET_DARK);
                s_bodySpr.drawString(octPill, px + pw / 2, py + 6 + yOff);
            }
        }

        char rangeBuf[28];
        snprintf(rangeBuf, sizeof(rangeBuf), "37 Keys  |  C%d - C%d", (int)(3 + oct), (int)(6 + oct));
        s_bodySpr.setTextFont(2);
        s_bodySpr.setTextDatum(TL_DATUM);
        s_bodySpr.setTextColor(C_TEXT_DIM, C_TRACK);
        s_bodySpr.drawString(rangeBuf, x + 8, y + 17 + yOff);

        char fxBuf[34];
        if (sust && metro) {
            snprintf(fxBuf, sizeof(fxBuf), "Sust ON | Metro %u", (unsigned)Settings::tempo());
        } else if (sust) {
            if (rev == 0) snprintf(fxBuf, sizeof(fxBuf), "Dry | Sustain ON");
            else snprintf(fxBuf, sizeof(fxBuf), "Rev %u%% | Sustain ON", (unsigned)rev);
        } else if (metro) {
            if (rev == 0) snprintf(fxBuf, sizeof(fxBuf), "Dry | Metro %u BPM", (unsigned)Settings::tempo());
            else snprintf(fxBuf, sizeof(fxBuf), "Rev %u%% | Metro %u", (unsigned)rev, (unsigned)Settings::tempo());
        } else if (rev == 0) {
            snprintf(fxBuf, sizeof(fxBuf), "Dry Audio | Play any key");
        } else {
            snprintf(fxBuf, sizeof(fxBuf), "Reverb %u%% | Play any key", (unsigned)rev);
        }
        s_bodySpr.setTextFont(1);
        s_bodySpr.setTextColor((sust || metro) ? C_CYAN : C_MUTED, C_TRACK);
        s_bodySpr.drawString(fxBuf, x + 8, y + 36 + yOff);
    }
}

// Ô đồng hồ 8 kênh đa âm (polyphony meter) dạng cột màu xanh-cam-đỏ và thời gian ghi/phát MIDI.
static void drawFreePlayVoicesTile(int16_t x, int16_t y, int16_t w, int16_t h,
                                   uint8_t voices, bool isRecOrPlay, const MidiRecStatus& rec,
                                   uint16_t instAccent, int16_t yOff) {
    drawSmoothCard(x, y, w, h, 10, C_TRACK, C_TRACK, C_PANEL, yOff);
    s_bodySpr.setTextFont(1);
    if (isRecOrPlay) {
        uint32_t sec = rec.elapsedMs / 1000UL;
        char tBuf[12];
        snprintf(tBuf, sizeof(tBuf), "%02lu:%02lu",
                 (unsigned long)(sec / 60UL), (unsigned long)(sec % 60UL));
        s_bodySpr.setTextDatum(TL_DATUM);
        s_bodySpr.setTextColor(C_MUTED, C_TRACK);
        s_bodySpr.drawString("TIME", x + 7, y + 4 + yOff);
        s_bodySpr.setTextDatum(TR_DATUM);
        s_bodySpr.setTextColor(rec.recording ? C_RED : C_ORANGE, C_TRACK);
        s_bodySpr.drawString(tBuf, x + w - 7, y + 4 + yOff);
    } else {
        char vBuf[8];
        snprintf(vBuf, sizeof(vBuf), "%u/%u", (unsigned)voices, (unsigned)MAX_POLYPHONY);
        s_bodySpr.setTextDatum(TL_DATUM);
        s_bodySpr.setTextColor(C_MUTED, C_TRACK);
        s_bodySpr.drawString("VOICES", x + 7, y + 4 + yOff);
        s_bodySpr.setTextDatum(TR_DATUM);
        s_bodySpr.setTextColor((voices > 0) ? instAccent : C_MUTED, C_TRACK);
        s_bodySpr.drawString(vBuf, x + w - 7, y + 4 + yOff);
    }

    const int16_t barX0 = x + 8;
    const int16_t barY = y + 19;
    for (uint8_t v = 0; v < MAX_POLYPHONY; ++v) {
        int16_t bx = barX0 + (int16_t)v * 10;
        uint16_t bCol = C_SLIDER_TRACK;
        if (v < voices) {
            bCol = (v < 4) ? C_GREEN : ((v < 6) ? C_ORANGE : C_RED);
        }
        s_bodySpr.fillRoundRect(bx, barY + yOff, 6, 22, 2, bCol);
    }
}

// Vẽ màn hình chính cho cả 3 chế độ chơi (Free Play, Practice, Demo).
// Ở chế độ Free Play khi partialOnly=true, chỉ dựng và đẩy đúng từng vùng con dirty để duy trì 60 FPS.
static void drawPlayScreen(const AppSnapshot& app, const MidiRecStatus& rec, uint32_t nowMs, bool partialOnly) {
    const bool volOverlayNow = s_volOverlayActive && (uint32_t)(nowMs - s_volOverlayMs) < 1500UL;
    const bool heroShake = (s_shakeActive && s_shakeScreen == Screen::Play);
    const bool partialHero = (partialOnly && app.mode == PlayMode::FreePlay && s_freePlayFrameValid &&
                              !volOverlayNow && !s_toastVisible && !heroShake &&
                              s_transMode == TransMode::None);
    const uint64_t visualMask = s_freeVisualMask | app.heldMask | rec.playHeldMask;
    const uint8_t voices = Audio.activeVoices();
    const bool isRecOrPlay = (rec.recording || rec.playing);
    const bool recPulse = ((nowMs / 500UL) % 2UL) == 0UL;
    const uint32_t recSec = rec.elapsedMs / 1000UL;
    const bool liveGlow = s_freeLiveGlow || (visualMask != 0ULL);
    const bool hasHarmony = (s_lastHarmonyMain[0] != '\0') &&
                            (liveGlow || (uint32_t)(nowMs - s_lastHarmonyMs) < FREE_HARMONY_HOLD_MS);

    const uint8_t inst = Settings::instrument();
    const uint16_t instAccent = instrumentAccentColor(inst);
    const uint16_t keyAccent = rec.recording ? C_RED : (rec.playing ? C_ORANGE : instAccent);
    const uint16_t blackKeyHi = (rec.recording || rec.playing) ? C_YELLOW : C_CYAN;

    const int16_t cx = 10, cy = 4, cw = 300, ch = 88;
    const int16_t subY = cy + 35; // 39
    const int16_t subH = 47;      // 39..85
    const int16_t leftX = cx + 8; // 18
    const int16_t leftW = 186;
    const int16_t rightX = leftX + leftW + 6; // 210
    const int16_t rightW = cw - 16 - leftW - 6; // 92

    // Đường nhanh siêu tốc Free Play: chỉ vẽ & đẩy ĐÚNG từng vùng nhỏ đã thay đổi (0.7 ms - 11 ms ở SPI 20 MHz!)
    if (partialHero) {
        if (isRecOrPlay && (recPulse != s_drawnRecPulse || !s_drawnRecOrPlay)) {
            s_bodySpr.fillRect(cx + cw - 60, 0, 52, 18, C_PANEL);
            drawFreePlayRecBadge(cx + cw - 60, cy + 9, rec.recording, recPulse, -(cy + 9));
            pushSpriteRectFast(cx + cw - 60, TOPBAR_H + cy + 9, cx + cw - 60, 0, 52, 18);
            s_drawnRecPulse = recPulse;
        }

        bool harmonyDirty = (liveGlow != s_drawnLiveGlow) ||
                            (hasHarmony != s_drawnHasHarmony) ||
                            (isRecOrPlay != s_drawnRecOrPlay) ||
                            (hasHarmony && (s_lastHarmonyIsChord != s_drawnIsChord ||
                                            strcmp(s_lastHarmonyMain, s_drawnHarmonyMain) != 0 ||
                                            strcmp(s_lastHarmonySub, s_drawnHarmonySub) != 0)) ||
                            (!hasHarmony && isRecOrPlay && recSec != s_drawnRecSec);
        if (harmonyDirty) {
            s_bodySpr.fillRect(leftX, 0, leftW, subH, C_PANEL);
            drawFreePlayHarmonyTile(leftX, subY, leftW, subH, liveGlow, hasHarmony, isRecOrPlay,
                                    rec, keyAccent, -subY);
            pushSpriteRectFast(leftX, TOPBAR_H + subY, leftX, 0, leftW, subH);
            s_drawnLiveGlow = liveGlow;
            s_drawnHasHarmony = hasHarmony;
            s_drawnIsChord = s_lastHarmonyIsChord;
            strlcpy(s_drawnHarmonyMain, s_lastHarmonyMain, sizeof(s_drawnHarmonyMain));
            strlcpy(s_drawnHarmonySub, s_lastHarmonySub, sizeof(s_drawnHarmonySub));
        }

        bool voicesDirty = (voices != s_drawnVoices) ||
                           (isRecOrPlay != s_drawnRecOrPlay) ||
                           (isRecOrPlay && recSec != s_drawnRecSec);
        if (voicesDirty) {
            s_bodySpr.fillRect(rightX, 0, rightW, subH, C_PANEL);
            drawFreePlayVoicesTile(rightX, subY, rightW, subH, voices, isRecOrPlay, rec,
                                   instAccent, -subY);
            pushSpriteRectFast(rightX, TOPBAR_H + subY, rightX, 0, rightW, subH);
            s_drawnVoices = voices;
        }

        s_drawnRecOrPlay = isRecOrPlay;
        s_drawnRecSec = recSec;

        uint64_t keyDiff = visualMask ^ s_drawnKeyMask;
        int16_t kx0 = 0, kx1 = 0;
        if (pianoKeysDirtySpanX(10, keyDiff, kx0, kx1)) {
            const int16_t kyTop = 102; // 98 + 5 - 1
            const int16_t kyH = 44;    // 42 + 2
            s_bodySpr.fillRect(kx0, 0, (int16_t)(kx1 - kx0 + 1), kyH, C_PANEL);
            drawLivePianoKeysOnly(10, 98, visualMask, keyAccent, blackKeyHi, -kyTop);
            pushSpriteRectFast(kx0, TOPBAR_H + kyTop, kx0, 0, (int16_t)(kx1 - kx0 + 1), kyH);
            s_drawnKeyMask = visualMask;
        }
        if (s_freeOutLow != s_drawnOutLow) {
            const int16_t eyTop = 110; // 98 + 12
            s_bodySpr.fillRect(12, 0, 3, 28, C_PANEL);
            s_bodySpr.fillRoundRect(12, 0, 3, 28, 1, s_freeOutLow ? keyAccent : C_PANEL);
            pushSpriteRectFast(12, TOPBAR_H + eyTop, 12, 0, 3, 28);
            s_drawnOutLow = s_freeOutLow;
        }
        if (s_freeOutHigh != s_drawnOutHigh) {
            const int16_t eyTop = 110; // 98 + 12
            s_bodySpr.fillRect(305, 0, 3, 28, C_PANEL);
            s_bodySpr.fillRoundRect(305, 0, 3, 28, 1, s_freeOutHigh ? keyAccent : C_PANEL);
            pushSpriteRectFast(305, TOPBAR_H + eyTop, 305, 0, 3, 28);
            s_drawnOutHigh = s_freeOutHigh;
        }
        return;
    }

    renderBody([&](int16_t yOff) {
        if (app.mode == PlayMode::FreePlay) {
            const int16_t sx = heroShake ? s_shakeOffsetX : 0;
            const int16_t hcx = cx + sx;

            // 1. Thẻ thông tin chính chế độ chơi tự do (Nhạc cụ + Màn hình hợp âm + Đồng hồ 8 kênh đa âm)
            uint16_t cardBorder = heroShake ? C_RED
                                : (rec.recording ? C_RED
                                : (rec.playing ? C_ORANGE : C_BORDER_SUB));
            drawSmoothCard(hcx, cy, cw, ch, 14, C_PANEL, cardBorder, C_BG, yOff,
                           (heroShake || isRecOrPlay) ? 2 : 1);

            // Hàng trên (100% nằm trong Strip 0: y = 4..35): Icon nhạc cụ + Tên nhạc cụ + Pill trạng thái
            drawIconTile(hcx + 8, cy + 6, 24, UiIcon::Piano, C_ON_ACCENT, instAccent, C_PANEL, yOff);

            s_bodySpr.setFreeFont(&FreeSansBold12pt7b);
            s_bodySpr.setTextDatum(ML_DATUM);
            s_bodySpr.setTextColor(C_TEXT, C_TEXT);
            s_bodySpr.drawString(AudioEngine::instrumentName(inst), hcx + 40, cy + 18 + yOff);
            s_bodySpr.setTextFont(1);

            if (isRecOrPlay) {
                drawFreePlayRecBadge(hcx + cw - 60, cy + 9, rec.recording, recPulse, yOff);
            } else {
                bool sdOk = SdCard.available();
                uint16_t sdFg = heroShake ? C_RED : (sdOk ? C_GREEN : C_MUTED);
                uint16_t sdBg = heroShake ? C_RED_DARK : (sdOk ? C_GREEN_DARK : C_TRACK);
                drawSmoothCard(hcx + cw - 60, cy + 9, 52, 18, 9, sdBg, sdBg, C_PANEL, yOff);
                s_bodySpr.setTextFont(1);
                s_bodySpr.setTextDatum(MC_DATUM);
                s_bodySpr.setTextColor(sdFg, sdBg);
                s_bodySpr.drawString(sdOk ? "SD OK" : "NO SD", hcx + cw - 34, cy + 18 + yOff);
            }

            // Hàng dưới (y = 39..85): Trái = Hợp âm/Nốt LCD | Phải = Đồng hồ 8-Voice
            drawFreePlayHarmonyTile(hcx + 8, subY, leftW, subH, liveGlow, hasHarmony, isRecOrPlay,
                                    rec, keyAccent, yOff);
            drawFreePlayVoicesTile(hcx + 8 + leftW + 6, subY, rightW, subH, voices, isRecOrPlay, rec,
                                   instAccent, yOff);

            // 2. Bàn phím 37 phím tương tác trực tiếp (sáng đúng phím trong dải + thanh mép ngoài dải)
            drawLivePiano37(10, 98, visualMask, s_freeOutLow, s_freeOutHigh, keyAccent, blackKeyHi, yOff);

            // 3. Hai khối thông số nhanh ở đáy màn hình (Volume & Key LED)
            const bool spkMuted = Power.isUserMuted();
            const uint8_t ledBri = Settings::ledBrightness();
            drawMiniStatPill(10, 156, 146, 38, spkMuted ? UiIcon::Mute : UiIcon::Speaker, "VOLUME",
                             Settings::volume(), C_BLUE, C_BLUE, C_BLUE_DARK, yOff,
                             spkMuted ? "MUTE" : nullptr, C_ORANGE);
            drawMiniStatPill(164, 156, 146, 38, UiIcon::Led, "KEY LED", ledBri,
                             C_GREEN, C_GREEN, C_GREEN_DARK, yOff,
                             (ledBri == 0) ? "OFF" : nullptr, C_MUTED);

            // 4. Footer phím tắt
            if (rec.playing) {
                drawFooterKeycaps("SEL", "Stop", "U/D", "Vol", "MENU", "Library", C_ORANGE, yOff);
            } else if (rec.recording) {
                drawFooterKeycaps("SEL", "Save", "U/D", "Vol", "MENU", "Library", C_RED, yOff);
            } else {
                drawFooterKeycaps("SEL", "Rec", "U/D", "Vol", "MENU", "Library", C_BLUE, yOff);
            }
        } else if (app.mode == PlayMode::Practice) {
            const char* title = (app.song < SONG_COUNT) ? SONGS[app.song].shortTitle : "--";
            uint8_t pct = (app.total > 0) ? (uint8_t)(((uint32_t)app.pos * 100UL) / app.total) : 0;

            s_bodySpr.setTextFont(2);
            s_bodySpr.setTextDatum(TL_DATUM);
            s_bodySpr.setTextColor(C_TEXT, C_BG);
            s_bodySpr.drawString(title, 14, 6 + yOff);

            char progBuf[24];
            snprintf(progBuf, sizeof(progBuf), "%u/%u  %u%%",
                     (unsigned)app.pos, (unsigned)app.total, (unsigned)pct);
            s_bodySpr.setTextDatum(TR_DATUM);
            s_bodySpr.setTextColor(C_GREEN, C_BG);
            s_bodySpr.drawString(progBuf, SCREEN_W - 14, 6 + yOff);

            drawCapsuleBar(14, 26, SCREEN_W - 28, 8, app.pos, app.total,
                           C_GREEN, C_GREEN, C_SLIDER_TRACK, C_BG, yOff);

            if (app.finished) {
                drawSmoothCard(14, 42, 292, 146, 16, C_PANEL, C_GREEN, C_BG, yOff);

                uint32_t totalTry = (uint32_t)app.correct + (uint32_t)app.wrong;
                uint8_t accPct = (totalTry > 0) ? (uint8_t)(((uint32_t)app.correct * 100UL) / totalTry) : 100;
                drawRingProgress(82, 115, 42, 6, accPct, C_GREEN, C_SLIDER_TRACK, C_PANEL, yOff);

                char accBuf[10];
                snprintf(accBuf, sizeof(accBuf), "%u%%", (unsigned)accPct);
                s_bodySpr.setTextFont(4);
                s_bodySpr.setTextDatum(MC_DATUM);
                s_bodySpr.setTextColor(C_TEXT, C_PANEL);
                s_bodySpr.drawString(accBuf, 82, 110 + yOff);
                s_bodySpr.setTextFont(1);
                s_bodySpr.setTextColor(C_MUTED, C_PANEL);
                s_bodySpr.drawString("ACCURACY", 82, 130 + yOff);

                s_bodySpr.setTextFont(4);
                s_bodySpr.setTextDatum(TL_DATUM);
                s_bodySpr.setTextColor(C_GREEN, C_PANEL);
                s_bodySpr.drawString("DONE!", 146, 62 + yOff);

                char statBuf[28];
                snprintf(statBuf, sizeof(statBuf), "Right: %u", (unsigned)app.correct);
                s_bodySpr.setTextFont(2);
                s_bodySpr.setTextColor(C_TEXT_DIM, C_PANEL);
                s_bodySpr.drawString(statBuf, 146, 98 + yOff);

                snprintf(statBuf, sizeof(statBuf), "Wrong: %u", (unsigned)app.wrong);
                s_bodySpr.setTextColor((app.wrong > 0) ? C_RED : C_MUTED, C_PANEL);
                s_bodySpr.drawString(statBuf, 146, 118 + yOff);

                drawSmoothCard(146, 146, 134, 26, 13, C_YELLOW_DARK, C_YELLOW, C_PANEL, yOff);
                s_bodySpr.setTextFont(2);
                s_bodySpr.setTextDatum(MC_DATUM);
                s_bodySpr.setTextColor(C_YELLOW, C_YELLOW_DARK);
                s_bodySpr.drawString("SEL: Replay", 213, 159 + yOff);
            } else {
                bool wrongFlash = (app.lastWrongKey >= 0 && app.lastWrongKey < NUM_PIANO_KEYS &&
                                   (uint32_t)(nowMs - app.lastWrongMs) < 300UL);

                // Thẻ trái: Khung vòng tròn tiến độ và tên nốt mục tiêu cần bấm
                drawSmoothCard(14, 42, 134, 146, 14, C_PANEL,
                               wrongFlash ? C_RED : C_GREEN, C_BG, yOff);

                s_bodySpr.setTextFont(1);
                s_bodySpr.setTextDatum(TC_DATUM);
                s_bodySpr.setTextColor(C_MUTED, C_PANEL);
                s_bodySpr.drawString("PLAY NOTE", 81, 51 + yOff);

                drawRingProgress(81, 112, 43, 4, pct,
                                 wrongFlash ? C_RED : C_GREEN, C_SLIDER_TRACK, C_PANEL, yOff);

                s_bodySpr.setFreeFont(&FreeSansBold24pt7b);
                s_bodySpr.setTextDatum(MC_DATUM);
                s_bodySpr.setTextColor(wrongFlash ? C_RED : C_GREEN, C_PANEL);
                const char* curName = (app.currentKey >= 0) ? keyName((uint8_t)app.currentKey) : "--";
                s_bodySpr.drawString(curName, 81, 113 + yOff);
                s_bodySpr.setTextFont(2);

                if (wrongFlash) {
                    char wBuf[16];
                    snprintf(wBuf, sizeof(wBuf), "Hit %s", keyName((uint8_t)app.lastWrongKey));
                    s_bodySpr.setTextDatum(BC_DATUM);
                    s_bodySpr.setTextColor(C_RED, C_PANEL);
                    s_bodySpr.drawString(wBuf, 81, 182 + yOff);
                } else {
                    s_bodySpr.setTextFont(1);
                    s_bodySpr.setTextDatum(BC_DATUM);
                    s_bodySpr.setTextColor(C_MUTED, C_PANEL);
                    s_bodySpr.drawString("Follow green LED", 81, 180 + yOff);
                }

                // Thẻ phải: 3 chip nốt kế tiếp + thống kê đúng/sai
                drawSmoothCard(156, 42, 150, 146, 14, C_PANEL, C_BORDER_SUB, C_BG, yOff);

                s_bodySpr.setTextFont(1);
                s_bodySpr.setTextDatum(TL_DATUM);
                s_bodySpr.setTextColor(C_MUTED, C_PANEL);
                s_bodySpr.drawString("UP NEXT", 168, 52 + yOff);

                if (app.nextCount == 0) {
                    s_bodySpr.setTextFont(2);
                    s_bodySpr.setTextColor(C_MUTED, C_PANEL);
                    s_bodySpr.drawString("End of song", 168, 74 + yOff);
                } else {
                    for (uint8_t i = 0; i < app.nextCount && i < 3; ++i) {
                        int16_t chipX = 166 + (int16_t)i * 44;
                        uint16_t chipBg = (i == 0) ? C_GREEN_DARK : C_TRACK;
                        uint16_t chipBd = (i == 0) ? C_GREEN : C_BORDER_SUB;
                        uint16_t chipFg = (i == 0) ? C_TEXT : C_TEXT_DIM;
                        drawSmoothCard(chipX, 66, 40, 28, 6, chipBg, chipBd, C_PANEL, yOff);
                        s_bodySpr.setTextFont(2);
                        s_bodySpr.setTextDatum(MC_DATUM);
                        s_bodySpr.setTextColor(chipFg, chipBg);
                        s_bodySpr.drawString(keyName((uint8_t)app.nextKeys[i]), chipX + 20, 80 + yOff);
                    }
                }

                s_bodySpr.drawFastHLine(168, 106 + yOff, 126, C_BORDER_SUB);

                char okBuf[12], errBuf[12];
                snprintf(okBuf, sizeof(okBuf), "%u", (unsigned)app.correct);
                snprintf(errBuf, sizeof(errBuf), "%u", (unsigned)app.wrong);

                s_bodySpr.setTextFont(2);
                s_bodySpr.setTextDatum(TL_DATUM);
                s_bodySpr.setTextColor(C_TEXT_DIM, C_PANEL);
                s_bodySpr.drawString("Right", 168, 116 + yOff);
                s_bodySpr.drawString("Wrong", 168, 138 + yOff);

                s_bodySpr.setTextDatum(TR_DATUM);
                s_bodySpr.setTextColor(C_GREEN, C_PANEL);
                s_bodySpr.drawString(okBuf, 294, 116 + yOff);
                s_bodySpr.setTextColor(C_RED, C_PANEL);
                s_bodySpr.drawString(errBuf, 294, 138 + yOff);

                uint32_t totalTry = (uint32_t)app.correct + (uint32_t)app.wrong;
                uint32_t accVal = (totalTry > 0) ? app.correct : 1;
                uint32_t accMax = (totalTry > 0) ? totalTry : 1;
                drawCapsuleBar(168, 166, 126, 6, accVal, accMax,
                               C_GREEN, C_GREEN, C_SLIDER_TRACK, C_PANEL, yOff);
            }

            s_bodySpr.setTextFont(1);
            s_bodySpr.setTextDatum(BC_DATUM);
            s_bodySpr.setTextColor(C_TEXT_DIM, C_BG);
            s_bodySpr.drawString("SEL: Restart    |    MENU: Songs    |    CFG: Setup",
                                 SCREEN_W / 2, BODY_H - 6 + yOff);
        } else {
            // DEMO_MODE — Giao diện trình phát nhạc hiện đại
            const char* title = (app.song < SONG_COUNT) ? SONGS[app.song].shortTitle : "--";
            uint8_t pct = (app.total > 0) ? (uint8_t)(((uint32_t)app.pos * 100UL) / app.total) : 0;

            s_bodySpr.setTextFont(2);
            s_bodySpr.setTextDatum(TL_DATUM);
            s_bodySpr.setTextColor(C_TEXT, C_BG);
            s_bodySpr.drawString(title, 14, 6 + yOff);

            char bpmBuf[20];
            snprintf(bpmBuf, sizeof(bpmBuf), "%u BPM", (unsigned)Settings::tempo());
            s_bodySpr.setTextDatum(TR_DATUM);
            s_bodySpr.setTextColor(C_ORANGE, C_BG);
            s_bodySpr.drawString(bpmBuf, SCREEN_W - 14, 6 + yOff);

            drawCapsuleBar(14, 26, SCREEN_W - 28, 8, app.pos, app.total,
                           C_ORANGE, C_ORANGE, C_SLIDER_TRACK, C_BG, yOff);

            const char* stStr = "PLAYING";
            uint16_t stCol = C_ORANGE;
            uint16_t stBg  = C_ORANGE_DARK;
            if (app.finished) {
                stStr = "FINISHED";
                stCol = C_CYAN;
                stBg  = C_CYAN_DARK;
            } else if (app.paused && !app.started) {
                stStr = "READY";
                stCol = C_GREEN;
                stBg  = C_GREEN_DARK;
            } else if (app.paused) {
                stStr = "PAUSED";
                stCol = C_YELLOW;
                stBg  = C_YELLOW_DARK;
            }

            drawSmoothCard(14, 42, 292, 146, 16, C_PANEL, stCol, C_BG, yOff);

            // Trái: Vòng tròn tiến độ mượt ôm lấy tên nốt đang phát
            drawRingProgress(94, 115, 48, 5, pct, stCol, C_SLIDER_TRACK, C_PANEL, yOff);
            s_bodySpr.setFreeFont(&FreeSansBold24pt7b);
            s_bodySpr.setTextDatum(MC_DATUM);
            s_bodySpr.setTextColor(C_TEXT, C_PANEL);
            const char* noteStr = (app.currentKey >= 0) ? keyName((uint8_t)app.currentKey) : "--";
            s_bodySpr.drawString(noteStr, 94, 115 + yOff);
            s_bodySpr.setTextFont(2);

            // Phải: Badge trạng thái viên thuốc + tiến độ + thanh equalizer
            drawSmoothCard(162, 58, 124, 26, 13, stBg, stBg, C_PANEL, yOff);
            s_bodySpr.drawSpot(176, 71 + yOff, 3.0f, stCol, stBg);
            s_bodySpr.setTextFont(2);
            s_bodySpr.setTextDatum(ML_DATUM);
            s_bodySpr.setTextColor(stCol, stBg);
            s_bodySpr.drawString(stStr, 186, 71 + yOff);

            char stepBuf[24];
            snprintf(stepBuf, sizeof(stepBuf), "Note %u / %u", (unsigned)app.pos, (unsigned)app.total);
            s_bodySpr.setTextDatum(TL_DATUM);
            s_bodySpr.setTextColor(C_TEXT, C_PANEL);
            s_bodySpr.drawString(stepBuf, 164, 96 + yOff);

            char pctBuf[20];
            snprintf(pctBuf, sizeof(pctBuf), "Progress  %u%%", (unsigned)pct);
            s_bodySpr.setTextColor(C_MUTED, C_PANEL);
            s_bodySpr.drawString(pctBuf, 164, 116 + yOff);

            // 7 thanh equalizer mảnh phía dưới
            bool isPlaying = (!app.finished && !app.paused);
            for (int i = 0; i < 7; ++i) {
                int16_t bh = 6;
                if (isPlaying) {
                    uint8_t seed = (uint8_t)((app.pos * 5U + (uint16_t)i * 11U + (uint16_t)(app.currentKey >= 0 ? app.currentKey : 0)) % 17U);
                    bh = (int16_t)(8 + seed);
                }
                int16_t bx = 166 + i * 17;
                int16_t by = 172 - bh;
                uint16_t eqCol = isPlaying ? lerp565(C_ORANGE, C_YELLOW, (uint8_t)(i * 42)) : C_SLIDER_TRACK;
                s_bodySpr.fillSmoothRoundRect(bx, by + yOff, 8, bh, 4, eqCol, C_PANEL);
            }

            s_bodySpr.setTextFont(1);
            s_bodySpr.setTextDatum(BC_DATUM);
            s_bodySpr.setTextColor(C_TEXT_DIM, C_BG);
            const char* hint = app.finished ? "SEL: Replay    |    MENU: Songs"
                             : (app.paused && !app.started) ? "SEL: Start    |    MENU: Songs"
                             : app.paused ? "SEL: Resume    |    MENU: Songs"
                             : "SEL: Pause    |    UP/DN: Vol";
            s_bodySpr.drawString(hint, SCREEN_W / 2, BODY_H - 6 + yOff);
        }

        // Overlay âm lượng dạng thẻ nổi giữa màn hình khi bấm UP/DOWN điều chỉnh nhanh
        if (volOverlayNow) {
            uint8_t vol = Settings::volume();
            drawSmoothCard(48, 62, 224, 78, 16, C_PANEL, C_BLUE, C_BG, yOff);

            s_bodySpr.setTextFont(1);
            s_bodySpr.setTextDatum(TC_DATUM);
            s_bodySpr.setTextColor(C_BLUE, C_PANEL);
            s_bodySpr.drawString("SPEAKER VOLUME", SCREEN_W / 2, 72 + yOff);

            char vBuf[16];
            snprintf(vBuf, sizeof(vBuf), "%u%%", (unsigned)vol);
            s_bodySpr.setTextFont(4);
            s_bodySpr.setTextDatum(MC_DATUM);
            s_bodySpr.setTextColor(C_TEXT, C_PANEL);
            s_bodySpr.drawString(vBuf, SCREEN_W / 2, 96 + yOff);

            drawCapsuleBar(68, 118, 184, 10, vol, 100, C_BLUE, C_BLUE, C_SLIDER_TRACK, C_PANEL, yOff);
        }
    }, 0, BODY_H);

    if (s_transMode == TransMode::RetractUp || s_transMode == TransMode::RetractDown) {
        if (s_transStep == 0) {
            s_retractInitMask = visualMask;
        }
        bool retractDoneClean = (s_transStep >= TRANS_STEPS - 1) && (visualMask == s_retractInitMask);
        s_freePlayFrameValid = (retractDoneClean && app.mode == PlayMode::FreePlay &&
                                !volOverlayNow && !s_toastVisible && !heroShake);
    } else {
        s_freePlayFrameValid = (app.mode == PlayMode::FreePlay && !volOverlayNow &&
                                !s_toastVisible && !heroShake && s_transMode == TransMode::None);
    }
    if (s_freePlayFrameValid) {
        s_drawnKeyMask = visualMask;
        s_drawnOutLow = s_freeOutLow;
        s_drawnOutHigh = s_freeOutHigh;
        s_drawnVoices = voices;
        s_drawnLiveGlow = liveGlow;
        s_drawnHasHarmony = hasHarmony;
        s_drawnIsChord = s_lastHarmonyIsChord;
        s_drawnRecOrPlay = isRecOrPlay;
        s_drawnRecPulse = recPulse;
        s_drawnRecSec = recSec;
        strlcpy(s_drawnHarmonyMain, s_lastHarmonyMain, sizeof(s_drawnHarmonyMain));
        strlcpy(s_drawnHarmonySub, s_lastHarmonySub, sizeof(s_drawnHarmonySub));
    }
}

// ============================================================================
// MÀN HÌNH MENU (MENU_SCREEN)
// ============================================================================
// Kiểm tra chỉ số dòng trong danh sách Library có được phép di chuyển con trỏ vào không (bỏ qua dòng tiêu đề nhóm).
static bool isMenuSelectable(uint8_t idx) {
    uint8_t total = menuItemCount();
    if (idx >= total || idx == 0 || idx == 4) {
        return false;
    }
    if (total > MENU_BASE_COUNT && idx == MENU_BASE_COUNT) {
        return false; // Header "SD RECORDINGS"
    }
    return true;
}

// Di chuyển con trỏ Library theo hướng dir (-1/+1), tự động bỏ qua dòng header và cập nhật cửa sổ cuộn.
static void moveMenuCursor(int8_t dir) {
    uint8_t total = menuItemCount();
    for (uint8_t step = 0; step < total; ++step) {
        int16_t next = (int16_t)s_menuCursor + (int16_t)dir;
        if (next < 0) {
            next = (int16_t)(total - 1);
        } else if (next >= total) {
            next = 0;
        }
        s_menuCursor = (uint8_t)next;
        if (isMenuSelectable(s_menuCursor)) {
            break;
        }
    }

    if (s_menuCursor < s_menuScroll) {
        s_menuScroll = s_menuCursor;
        if (s_menuScroll == 1) {
            s_menuScroll = 0;
        }
    } else if (s_menuCursor >= (uint8_t)(s_menuScroll + MENU_VISIBLE_ROWS)) {
        s_menuScroll = (uint8_t)(s_menuCursor - MENU_VISIBLE_ROWS + 1);
    }
}

// Vẽ màn hình thư viện (PLAY MODES, BUILTIN SONGS, SD RECORDINGS) hỗ trợ cập nhật cục bộ 2 dòng đổi chọn.
static void drawMenuScreen(const AppSnapshot& app, const MidiRecStatus& rec,
                           bool partialListOnly, uint8_t prevCursor, bool scrolling) {
    const uint8_t total = menuItemCount();
    const int16_t rowH = MENU_ROW_H;
    const int16_t yStart = MENU_Y_START;
    const int16_t listBot = BODY_H - 22;
    const int16_t cardW = (total > MENU_VISIBLE_ROWS) ? (SCREEN_W - 30) : (SCREEN_W - 24);
    const int16_t scrollPx = (int16_t)(s_menuScrollPx + 0.5f);

    int16_t firstIdx = (scrollPx / rowH) - 1;
    if (firstIdx < 0) firstIdx = 0;
    int16_t lastIdx = firstIdx + MENU_VISIBLE_ROWS + 2;
    if (lastIdx >= (int16_t)total) lastIdx = (int16_t)total - 1;

    char cntBuf[24];
    uint8_t recCnt = MidiRec.fileCount();
    if (recCnt > 0) {
        snprintf(cntBuf, sizeof(cntBuf), "%u songs  |  %u rec", (unsigned)SONG_COUNT, (unsigned)recCnt);
    } else {
        snprintf(cntBuf, sizeof(cntBuf), "%u songs", (unsigned)SONG_COUNT);
    }
    float maxScrollPx = (total > MENU_VISIBLE_ROWS)
                      ? (float)(total - MENU_VISIBLE_ROWS) * (float)rowH
                      : 0.0f;

    int16_t pushY0 = (partialListOnly && s_transMode == TransMode::None) ? yStart : 0;
    int16_t pushY1 = (partialListOnly && s_transMode == TransMode::None) ? listBot : BODY_H;
    if (partialListOnly && s_transMode == TransMode::None && !scrolling && !s_shakeActive && !s_toastVisible &&
        prevCursor < total && s_menuCursor < total) {
        int16_t ry1 = yStart + (int16_t)prevCursor * rowH - scrollPx;
        int16_t ry2 = yStart + (int16_t)s_menuCursor * rowH - scrollPx;
        int16_t loY = (ry1 < ry2) ? ry1 : ry2;
        int16_t hiY = ((ry1 > ry2) ? ry1 : ry2) + rowH;
        if (loY > pushY0) pushY0 = loY;
        if (hiY < pushY1) pushY1 = hiY;
        if (pushY0 >= pushY1) {
            pushY0 = yStart;
            pushY1 = listBot;
        }
    }

    renderBody([&](int16_t yOff) {
        // 1. Vẽ danh sách cuộn trước (bỏ qua ngay hàng ngoài strip hiện tại để tiết kiệm ~70% CPU)
        for (int16_t idx = firstIdx; idx <= lastIdx; ++idx) {
            int16_t ry = yStart + idx * rowH - scrollPx;
            if (ry + rowH <= yStart - 2 || ry >= listBot + 2) {
                continue;
            }
            if (ry + rowH + yOff <= 0 || ry + yOff >= BODY_STRIP_H) {
                continue;
            }

            if (idx == 0 || idx == 4 || (total > MENU_BASE_COUNT && idx == MENU_BASE_COUNT)) {
                const char* hdr = (idx == 0) ? "PLAY MODES" : ((idx == 4) ? "BUILTIN SONGS" : "SD RECORDINGS");
                uint16_t hCol = (idx == 0) ? C_BLUE : ((idx == 4) ? C_VIOLET : C_ORANGE);
                s_bodySpr.fillSmoothRoundRect(12, ry + 10 + yOff, 3, 8, 1, hCol, C_BG);
                s_bodySpr.setTextFont(1);
                s_bodySpr.setTextDatum(ML_DATUM);
                s_bodySpr.setTextColor(hCol, C_BG);
                s_bodySpr.drawString(hdr, 20, ry + 14 + yOff);
                int16_t lineX = 20 + s_bodySpr.textWidth(hdr, 1) + 8;
                s_bodySpr.drawFastHLine(lineX, ry + 14 + yOff, (12 + cardW) - lineX, C_BORDER_SUB);
                continue;
            }

            char recLabelBuf[36] = "";
            const char* label = "";
            bool isActive = false;
            UiIcon icon = UiIcon::Note;
            uint16_t accCol = C_VIOLET;
            uint16_t accBg = C_VIOLET_DARK;

            if (idx >= 1 && idx <= 3) {
                static const char* const MODE_NAMES[3] = {"Free Play", "Practice Mode", "Demo Player"};
                static const UiIcon MODE_ICONS[3] = {UiIcon::Piano, UiIcon::Note, UiIcon::Play};
                const uint16_t MODE_COLS[3] = {C_BLUE, C_GREEN, C_ORANGE};
                const uint16_t MODE_BGS[3]  = {C_BLUE_DARK, C_GREEN_DARK, C_ORANGE_DARK};
                uint8_t m = (uint8_t)(idx - 1);
                label = MODE_NAMES[m];
                icon = MODE_ICONS[m];
                accCol = MODE_COLS[m];
                accBg = MODE_BGS[m];
                isActive = ((uint8_t)app.mode == m && !rec.playing);
            } else if (idx < MENU_BASE_COUNT) {
                uint8_t sIdx = (uint8_t)(idx - 5);
                if (sIdx < SONG_COUNT) {
                    label = SONGS[sIdx].title;
                    icon = UiIcon::Note;
                    accCol = C_VIOLET;
                    accBg = C_VIOLET_DARK;
                    isActive = (app.song == sIdx && !rec.playing);
                }
            } else {
                uint8_t rIdx = (uint8_t)(idx - MENU_BASE_COUNT - 1U);
                MidiRecFileInfo info;
                if (MidiRec.getFileInfo(rIdx, info)) {
                    strlcpy(recLabelBuf, info.name, sizeof(recLabelBuf));
                    label = recLabelBuf;
                    icon = UiIcon::Sd;
                    accCol = C_ORANGE;
                    accBg = C_ORANGE_DARK;
                    isActive = (rec.playing && strcmp(rec.fileName, info.name) == 0);
                }
            }

            bool selected = ((uint8_t)idx == s_menuCursor);
            bool rowShake = (s_shakeActive && s_shakeScreen == Screen::Menu && idx == s_shakeItemIdx);
            int16_t rx = 12 + (rowShake ? s_shakeOffsetX : 0);
            uint16_t bg = selected ? C_PANEL_HI : C_PANEL;
            uint16_t bd = rowShake ? C_RED : (selected ? accCol : C_BORDER_SUB);
            // Thẻ dòng bo góc r = 10; viền nhấn 2 px khi đang chọn hoặc rung đỏ khi bị từ chối
            drawSmoothCard(rx, ry + 1, cardW, rowH - 4, 10, bg, bd, C_BG, yOff, (selected || rowShake) ? 2 : 1);

            drawIconTile(rx + 8, ry + 4, 18, icon, C_ON_ACCENT, accCol, bg, yOff);

            s_bodySpr.setTextFont(2);
            s_bodySpr.setTextDatum(ML_DATUM);
            s_bodySpr.setTextColor(selected ? C_TEXT : C_TEXT_DIM, bg);
            s_bodySpr.drawString(label, rx + 32, ry + (rowH - 2) / 2 + yOff);

            if (isActive) {
                const char* badge = (idx > MENU_BASE_COUNT) ? "PLAY" : "ON";
                int16_t bw = (idx > MENU_BASE_COUNT) ? 34 : 26;
                int16_t bx = rx + cardW - bw - 8;
                drawSmoothCard(bx, ry + 6, bw, 14, 7, accBg, accBg, bg, yOff);
                s_bodySpr.setTextFont(1);
                s_bodySpr.setTextDatum(MC_DATUM);
                s_bodySpr.setTextColor(accCol, accBg);
                s_bodySpr.drawString(badge, bx + bw / 2, ry + 13 + yOff);
            } else {
                // Mũi tên chỉ hướng mở mục bên phải dòng danh sách
                s_bodySpr.setTextFont(2);
                s_bodySpr.setTextDatum(MR_DATUM);
                s_bodySpr.setTextColor(rowShake ? C_RED : (selected ? accCol : C_BORDER), bg);
                s_bodySpr.drawString(">", rx + cardW - 10, ry + (rowH - 2) / 2 + yOff);
            }
        }

        // 2. Che mép header & footer rồi vẽ cố định đè lên trên
        if (!partialListOnly || s_transMode != TransMode::None) {
            if (yOff > -yStart) {
                fillClippedRect(0, 0, SCREEN_W, yStart, C_BG, yOff);
                s_bodySpr.setTextFont(2);
                s_bodySpr.setTextDatum(TL_DATUM);
                s_bodySpr.setTextColor(C_TEXT, C_BG);
                s_bodySpr.drawString("Library", 14, 4 + yOff);

                s_bodySpr.setTextFont(1);
                s_bodySpr.setTextDatum(TR_DATUM);
                s_bodySpr.setTextColor(C_MUTED, C_BG);
                s_bodySpr.drawString(cntBuf, SCREEN_W - 14, 8 + yOff);
            }
            if (listBot + yOff < BODY_STRIP_H) {
                fillClippedRect(0, listBot, SCREEN_W, BODY_H - listBot, C_BG, yOff);
                drawFooterKeycaps("U/D", "Move", "SEL", "Open", "MENU", "Back", C_BLUE, yOff);
            }
        }

        drawScrollbarF(SCREEN_W - 10, yStart + 2, MENU_VISIBLE_ROWS * rowH - 6,
                       s_menuScrollPx, maxScrollPx, MENU_VISIBLE_ROWS, total, yOff);
    }, pushY0, pushY1);
}

// ============================================================================
// MÀN HÌNH CẤU HÌNH (CONFIG_SCREEN) & MÀN HÌNH TIẾN ĐỘ OTA
// ============================================================================
// Vẽ màn hình khóa tiến độ cập nhật firmware OTA (vòng tròn % + thanh tiến độ ngang).
static void drawOtaScreen(const NetOtaStatus& ns) {
    renderBody([&](int16_t yOff) {
        drawSmoothCard(20, 20, 280, 172, 16, C_PANEL, C_BLUE, C_BG, yOff);

        s_bodySpr.setTextFont(2);
        s_bodySpr.setTextDatum(TC_DATUM);
        s_bodySpr.setTextColor(C_BLUE, C_PANEL);
        s_bodySpr.drawString("FIRMWARE UPDATE", SCREEN_W / 2, 34 + yOff);

        drawRingProgress(SCREEN_W / 2, 98, 34, 5, ns.otaProgress, C_BLUE, C_SLIDER_TRACK, C_PANEL, yOff);

        char pctBuf[12];
        snprintf(pctBuf, sizeof(pctBuf), "%u%%", (unsigned)ns.otaProgress);
        s_bodySpr.setTextFont(4);
        s_bodySpr.setTextDatum(MC_DATUM);
        s_bodySpr.setTextColor(C_TEXT, C_PANEL);
        s_bodySpr.drawString(pctBuf, SCREEN_W / 2, 98 + yOff);

        drawCapsuleBar(44, 144, 232, 8, ns.otaProgress, 100,
                       C_BLUE, C_BLUE, C_SLIDER_TRACK, C_PANEL, yOff);

        s_bodySpr.setTextFont(2);
        s_bodySpr.setTextColor(C_MUTED, C_PANEL);
        const char* msg = (ns.otaMessage[0] != '\0') ? ns.otaMessage : "Do not power off...";
        s_bodySpr.drawString(msg, SCREEN_W / 2, 170 + yOff);
    });
}

// Lấy mẫu thống kê tải Core 0 / Core 1 / Audio DSP và bộ nhớ Heap mỗi 1 giây vào vòng đệm 40 mẫu.
// Khi detailed=true (đang mở màn hình System Monitor), cập nhật thêm mức sử dụng stack của 7 tác vụ chính.
static void sampleMonitor(uint32_t nowMs, bool detailed) {
    uint32_t busyUs = Audio.renderBusyMicros();
    bool first = (s_monLastMs == 0);
    uint32_t elapsedMs = (uint32_t)(nowMs - s_monLastMs);
    if (!first && elapsedMs < 1000U) {
        return;
    }
    uint32_t tickTotal[2] = {};
    uint32_t tickIdle[2] = {};
    for (uint8_t core = 0; core < 2; ++core) {
        tickTotal[core] = s_monTickTotal[core];
        tickIdle[core] = s_monTickIdle[core];
    }
    if (!first) {
        uint32_t elapsedBusyUs = (uint32_t)(busyUs - s_monLastAudioUs);
        uint32_t cpu = elapsedBusyUs / (elapsedMs * 10U);
        s_monCpuNow = (uint8_t)clampv<uint32_t>(cpu, 0U, 100U);
        for (uint8_t core = 0; core < 2; ++core) {
            uint32_t totalDelta = tickTotal[core] - s_monLastTickTotal[core];
            uint32_t idleDelta = tickIdle[core] - s_monLastTickIdle[core];
            if (s_monTickHookReady[core] && totalDelta > 0) {
                uint32_t idlePct = (idleDelta * 100U) / totalDelta;
                s_monCoreNow[core] = (uint8_t)(100U - clampv<uint32_t>(idlePct, 0U, 100U));
            }
        }
    }
    s_monLastMs = nowMs;
    s_monLastAudioUs = busyUs;
    s_monLastTickTotal[0] = tickTotal[0];
    s_monLastTickTotal[1] = tickTotal[1];
    s_monLastTickIdle[0] = tickIdle[0];
    s_monLastTickIdle[1] = tickIdle[1];

    s_monHeapTotal = ESP.getHeapSize();
    s_monHeapFree = ESP.getFreeHeap();
    s_monHeapMin = ESP.getMinFreeHeap();
    s_monHeapLargest = ESP.getMaxAllocHeap();
    s_monHeapUsed = (s_monHeapFree <= s_monHeapTotal) ? (s_monHeapTotal - s_monHeapFree) : 0;
    s_monRamNow = s_monHeapTotal > 0
                      ? (uint8_t)clampv<uint32_t>((s_monHeapUsed * 100U) / s_monHeapTotal, 0U, 100U)
                      : 0;
    if (detailed) {
        s_monTaskCount = (uint16_t)uxTaskGetNumberOfTasks();
        s_monVoices = Audio.activeVoices();
        for (uint8_t i = 0; i < MON_APP_TASKS; ++i) {
            if (s_monTaskHandles[i] == NULL) {
                // Các task ứng dụng tồn tại suốt thời gian chạy; tìm handle một lần.
                s_monTaskHandles[i] = xTaskGetHandle(MON_TASKS[i].name);
            }
            TaskHandle_t task = s_monTaskHandles[i];
            if (task != NULL) {
                uint32_t freeStack = (uint32_t)uxTaskGetStackHighWaterMark(task);
                uint32_t usedStack = freeStack <= MON_TASKS[i].stackBytes
                                         ? MON_TASKS[i].stackBytes - freeStack : 0;
                s_monTaskStackPct[i] = (uint8_t)clampv<uint32_t>(
                    (usedStack * 100U) / MON_TASKS[i].stackBytes, 0U, 100U);
                s_monTaskState[i] = (uint8_t)eTaskGetState(task);
            } else {
                s_monTaskStackPct[i] = 0;
                s_monTaskState[i] = 255;
            }
        }
    }
    if (first) {
        return;
    }
    s_monRam[s_monNext] = s_monRamNow;
    s_monCore[0][s_monNext] = s_monCoreNow[0];
    s_monCore[1][s_monNext] = s_monCoreNow[1];
    s_monNext = (uint8_t)((s_monNext + 1U) % MON_SAMPLES);
    if (s_monCount < MON_SAMPLES) {
        ++s_monCount;
    }
}

// Vẽ màn hình System Monitor: thanh tải C0/C1/DSP/RAM, biểu đồ lịch sử 40 giây và bảng stack 7 tác vụ.
static void drawMonitorScreen(bool partialTasksOnly) {
    const int16_t monScrollPx = (int16_t)(s_monScrollPx + 0.5f);
    const int16_t monBot = BODY_H - 14;
    const bool listOnly = partialTasksOnly && (s_transMode == TransMode::None);
    int16_t pushY0 = listOnly ? MON_LIST_Y : 0;
    int16_t pushY1 = listOnly ? monBot : BODY_H;

    renderBody([&](int16_t yOff) {
        char line[64];
        if (!listOnly && (126 + yOff > 0)) {
            if (20 + yOff > 0 && 3 + yOff < BODY_STRIP_H) {
                s_bodySpr.setTextFont(2);
                s_bodySpr.setTextDatum(TL_DATUM);
                s_bodySpr.setTextColor(C_CYAN, C_BG);
                s_bodySpr.drawString("SYSTEM MONITOR", 12, 3 + yOff);
                uint8_t maxC0 = 0, maxC1 = 0;
                for (uint8_t i = 0; i < s_monCount; ++i) {
                    if (s_monCore[0][i] > maxC0) maxC0 = s_monCore[0][i];
                    if (s_monCore[1][i] > maxC1) maxC1 = s_monCore[1][i];
                }
                s_bodySpr.setTextDatum(TR_DATUM);
                s_bodySpr.setTextColor(C_MUTED, C_BG);
                s_bodySpr.setTextFont(1);
                snprintf(line, sizeof(line), "PEAK C0 %u%%  C1 %u%%", (unsigned)maxC0, (unsigned)maxC1);
                s_bodySpr.drawString(line, SCREEN_W - 12, 7 + yOff);
            }

            const int16_t bx = 56, bw = 204;
            s_bodySpr.setTextFont(1);
            s_bodySpr.setTextDatum(TL_DATUM);
            auto drawMeter = [&](const char* label, uint8_t pct, int16_t y, uint16_t c1, uint16_t c2) {
                if (y + 10 + yOff <= 0 || y + yOff >= BODY_STRIP_H) return;
                s_bodySpr.setTextColor(c1, C_BG);
                s_bodySpr.drawString(label, 14, y + 1 + yOff);
                drawCapsuleBar(bx, y + 1, bw, 8, pct, 100, c1, c2, C_SLIDER_TRACK, C_BG, yOff);
                snprintf(line, sizeof(line), "%u%%", (unsigned)pct);
                s_bodySpr.setTextDatum(TR_DATUM);
                s_bodySpr.setTextColor(C_TEXT_DIM, C_BG);
                s_bodySpr.drawString(line, 304, y + 1 + yOff);
                s_bodySpr.setTextDatum(TL_DATUM);
            };
            drawMeter("C0",  s_monCoreNow[0], 21, C_BLUE,   C_CYAN);
            drawMeter("C1",  s_monCoreNow[1], 34, C_ORANGE, C_YELLOW);
            drawMeter("DSP", s_monCpuNow,     47, C_CYAN,   C_GREEN);
            drawMeter("RAM", s_monRamNow,     60, C_GREEN,  C_CYAN);

            if (84 + yOff > 0 && 74 + yOff < BODY_STRIP_H) {
                s_bodySpr.setTextFont(1);
                s_bodySpr.setTextDatum(TL_DATUM);
                s_bodySpr.setTextColor(C_MUTED, C_BG);
                snprintf(line, sizeof(line), "Free %luK  Low %luK  Max %luK  Tasks %u  V%u",
                         (unsigned long)(s_monHeapFree / 1024U),
                         (unsigned long)(s_monHeapMin / 1024U),
                         (unsigned long)(s_monHeapLargest / 1024U), (unsigned)s_monTaskCount,
                         (unsigned)s_monVoices);
                s_bodySpr.drawString(line, 14, 74 + yOff);
            }

            const int16_t gx = 14, gy = 86, gw = 292, gh = 26;
            if (gy + gh + yOff > 0 && gy + yOff < BODY_STRIP_H) {
                drawSmoothCard(gx, gy, gw, gh, 8, C_PANEL, C_BORDER_SUB, C_BG, yOff);
                s_bodySpr.drawFastHLine(gx + 2, gy + gh / 2 + yOff, gw - 4, C_BORDER_SUB);
                uint8_t oldest = (uint8_t)((s_monNext + MON_SAMPLES - s_monCount) % MON_SAMPLES);
                for (uint8_t i = 1; i < s_monCount; ++i) {
                    uint8_t a = (uint8_t)((oldest + i - 1U) % MON_SAMPLES);
                    uint8_t b = (uint8_t)((oldest + i) % MON_SAMPLES);
                    int16_t x0 = gx + 8 + (int16_t)(i - 1U) * 7;
                    int16_t x1 = gx + 8 + (int16_t)i * 7;
                    s_bodySpr.drawLine(x0, gy + gh - 3 - (int16_t)s_monCore[0][a] * (gh - 6) / 100 + yOff,
                                       x1, gy + gh - 3 - (int16_t)s_monCore[0][b] * (gh - 6) / 100 + yOff, C_CYAN);
                    s_bodySpr.drawLine(x0, gy + gh - 3 - (int16_t)s_monCore[1][a] * (gh - 6) / 100 + yOff,
                                       x1, gy + gh - 3 - (int16_t)s_monCore[1][b] * (gh - 6) / 100 + yOff, C_ORANGE);
                    s_bodySpr.drawLine(x0, gy + gh - 3 - (int16_t)s_monRam[a] * (gh - 6) / 100 + yOff,
                                       x1, gy + gh - 3 - (int16_t)s_monRam[b] * (gh - 6) / 100 + yOff, C_GREEN);
                }
            }
            if (124 + yOff > 0 && 115 + yOff < BODY_STRIP_H) {
                s_bodySpr.setTextFont(1);
                s_bodySpr.setTextColor(C_CYAN, C_BG);
                s_bodySpr.drawString("C0", 16, 115 + yOff);
                s_bodySpr.setTextColor(C_ORANGE, C_BG);
                s_bodySpr.drawString("C1", 40, 115 + yOff);
                s_bodySpr.setTextColor(C_GREEN, C_BG);
                s_bodySpr.drawString("RAM", 64, 115 + yOff);
                s_bodySpr.setTextDatum(TR_DATUM);
                s_bodySpr.setTextColor(C_MUTED, C_BG);
                s_bodySpr.drawString("40s history", 304, 115 + yOff);
            }
        }

        // 1. Vẽ danh sách tác vụ cuộn mượt trước (bỏ qua dòng ngoài strip)
        for (uint8_t idx = 0; idx < MON_APP_TASKS; ++idx) {
            int16_t y = MON_LIST_Y + (int16_t)idx * MON_ROW_H - monScrollPx;
            if (y + MON_ROW_H <= MON_LIST_Y - 2 || y >= monBot + 2) {
                continue;
            }
            if (y + MON_ROW_H + yOff <= 0 || y + yOff >= BODY_STRIP_H) {
                continue;
            }
            uint16_t bg = (idx & 1U) ? C_BG : C_PANEL;
            s_bodySpr.fillRect(12, y + yOff, SCREEN_W - 24, 14, bg);
            s_bodySpr.setTextFont(1);
            s_bodySpr.setTextDatum(TL_DATUM);
            s_bodySpr.setTextColor(C_TEXT, bg);
            s_bodySpr.drawString(MON_TASKS[idx].name, 20, y + 3 + yOff);
            snprintf(line, sizeof(line), "%u", (unsigned)MON_TASKS[idx].core);
            s_bodySpr.drawString(line, 128, y + 3 + yOff);
            const char* state = "--";
            switch ((eTaskState)s_monTaskState[idx]) {
            case eRunning:   state = "RUN"; break;
            case eReady:     state = "RDY"; break;
            case eBlocked:   state = "BLK"; break;
            case eSuspended: state = "SUS"; break;
            default: break;
            }
            s_bodySpr.setTextColor(s_monTaskState[idx] == (uint8_t)eRunning ? C_GREEN : C_TEXT_DIM, bg);
            s_bodySpr.drawString(state, 152, y + 3 + yOff);
            drawCapsuleBar(206, y + 4, 58, 6,
                           (s_monTaskState[idx] != 255) ? s_monTaskStackPct[idx] : 0, 100,
                           (s_monTaskStackPct[idx] >= 80) ? C_ORANGE : C_BLUE,
                           (s_monTaskStackPct[idx] >= 80) ? C_RED : C_BLUE,
                           C_SLIDER_TRACK, bg, yOff);
            s_bodySpr.setTextDatum(TR_DATUM);
            s_bodySpr.setTextColor(C_TEXT_DIM, bg);
            if (s_monTaskState[idx] != 255) {
                snprintf(line, sizeof(line), "%u%%", (unsigned)s_monTaskStackPct[idx]);
            } else {
                snprintf(line, sizeof(line), "--");
            }
            s_bodySpr.drawString(line, 300, y + 3 + yOff);
            s_bodySpr.setTextDatum(TL_DATUM);
        }

        if (!listOnly) {
            fillClippedRect(0, 126, SCREEN_W, MON_LIST_Y - 126, C_BG, yOff);
            fillClippedRect(0, monBot, SCREEN_W, BODY_H - monBot, C_BG, yOff);

            if (141 + yOff > 0 && 127 + yOff < BODY_STRIP_H) {
                s_bodySpr.fillSmoothRoundRect(12, 127 + yOff, SCREEN_W - 24, 14, 7, C_PANEL_HI, C_BG);
                s_bodySpr.setTextFont(1);
                s_bodySpr.setTextDatum(TL_DATUM);
                s_bodySpr.setTextColor(C_TEXT, C_PANEL_HI);
                s_bodySpr.drawString("APP TASK", 20, 130 + yOff);
                s_bodySpr.drawString("C", 128, 130 + yOff);
                s_bodySpr.drawString("STATE", 152, 130 + yOff);
                s_bodySpr.drawString("STACK MAX", 206, 130 + yOff);
                snprintf(line, sizeof(line), "%u-%u/%u", (unsigned)(s_monTaskScroll + 1U),
                         (unsigned)(s_monTaskScroll + 4U), (unsigned)MON_APP_TASKS);
                s_bodySpr.setTextDatum(TR_DATUM);
                s_bodySpr.drawString(line, 300, 130 + yOff);
            }

            if (BODY_H - 14 + yOff < BODY_STRIP_H) {
                s_bodySpr.setTextFont(1);
                s_bodySpr.setTextDatum(BC_DATUM);
                s_bodySpr.setTextColor(C_TEXT_DIM, C_BG);
                s_bodySpr.drawString("UP/DN: Scroll   |   SEL/CFG: Back", SCREEN_W / 2, BODY_H - 4 + yOff);
            }
        }
    }, pushY0, pushY1);
}

// Phân loại kiểu tương tác cho từng mục trong danh sách Control Center 17 mục:
// 0 = Công tắc bật/tắt 1 chạm, 1 = Vào chế độ chỉnh giá trị (Edit), 2 = Mở màn hình phụ (Open).
static uint8_t cfgItemKind(uint8_t idx) {
    switch (idx) {
    case 2: case 3: case 4: case 5: case 11: case 12: case 14: return 0;
    case 13: case 15: case 16: return 2;
    default: return 1;
    }
}

// Trả về chỉ số nhóm chức năng (0=PLAY, 1=AUDIO, 2=DISPLAY, 3=WIRELESS, 4=SYSTEM) để hiển thị nhãn động trên header.
static uint8_t cfgSectionIdx(uint8_t idx) {
    if (idx <= 4) return 0;  // PLAY
    if (idx <= 8) return 1;  // AUDIO
    if (idx <= 11) return 2; // DISPLAY
    if (idx <= 14) return 3; // WIRELESS
    return 4;                // SYSTEM
}

// Vẽ màn hình Control Center 1 cột dọc (17 mục, 5 hàng/trang, hỗ trợ dirty-rect từng cặp hàng đổi chọn).
static void drawConfigScreen(const PowerStatus& pwr, const MidiRecStatus& rec, const NetOtaStatus& ns,
                             bool partialListOnly, uint8_t prevCursor, bool fullList) {
    const bool sustOn = Audio.sustain();
    const bool metroOn = Audio.metronome();
    const bool muted = pwr.userMuted;
    const bool sdReady = SdCard.available();
    const bool lightTheme = (Settings::uiTheme() != 0);
    const bool bleEn = BleMidi.isEnabled();
    const bool bleConn = BleMidi.isConnected();
    const bool provOn = BleProvision.isActive();
    const bool netEn = NetOta.isEnabled();
    const int8_t oct = Settings::octaveShift();
    const uint8_t inst = Settings::instrument();

    struct CfgItemView {
        const char* name;
        UiIcon icon;
        uint16_t val;
        uint16_t minVal;
        uint16_t maxVal;
        const char* unit;
        uint16_t accent;
    };

    const CfgItemView items[CONFIG_ITEM_COUNT] = {
        {"Instrument",     UiIcon::Piano,     inst,                                    0,           (uint16_t)(AudioEngine::instrumentCount() - 1), "",     instrumentAccentColor(inst)},
        {"Octave Shift",   UiIcon::Octave,    (uint16_t)(oct - OCTAVE_MIN),            0,           (uint16_t)(OCTAVE_MAX - OCTAVE_MIN),            "",     C_VIOLET},
        {"Sustain Pedal",  UiIcon::Sustain,   (uint16_t)(sustOn ? 1 : 0),              0,           1,           "",     C_GREEN},
        {"Metronome",      UiIcon::Tempo,     (uint16_t)(metroOn ? 1 : 0),             0,           1,           "",     C_ORANGE},
        {"Speaker Mute",   muted ? UiIcon::Mute : UiIcon::Speaker, (uint16_t)(muted ? 1 : 0), 0,    1,           "",     C_ORANGE},
        {"Record MIDI",    UiIcon::Record,    (uint16_t)(rec.recording ? 1 : 0),       0,           1,           "",     C_RED},
        {"Hall Reverb",    UiIcon::Reverb,    Settings::reverbLevel(),                 REVERB_MIN,  REVERB_MAX,  "%",    C_CYAN},
        {"Tempo",          UiIcon::Clock,     Settings::tempo(),                       TEMPO_MIN,   TEMPO_MAX,   " BPM", C_ORANGE},
        {"Volume",         UiIcon::Speaker,   Settings::volume(),                      VOL_MIN,     VOL_MAX,     "%",    C_BLUE},
        {"Key LEDs",       UiIcon::Led,       Settings::ledBrightness(),               LED_BRI_MIN, LED_BRI_MAX, "%",    C_GREEN},
        {"Brightness",     UiIcon::Sun,       Settings::lcdBrightness(),               LCD_BRI_MIN, LCD_BRI_MAX, "%",    C_CYAN},
        {"Appearance",     UiIcon::Theme,     (uint16_t)(lightTheme ? 1 : 0),          0,           1,           "",     C_CYAN},
        {"BLE MIDI",       UiIcon::Bluetooth, (uint16_t)(bleEn ? 1 : 0),               0,           1,           "",     C_BLUE},
        {"Wi-Fi Setup",    UiIcon::Wifi,      (uint16_t)(provOn ? 1 : 0),              0,           1,           "",     C_BLUE},
        {"Network / OTA",  UiIcon::Network,   (uint16_t)(netEn ? 1 : 0),               0,           1,           "",     C_CYAN},
        {"System Monitor", UiIcon::Cpu,       0,                                       0,           1,           "",     C_CYAN},
        {"About & Reset",  UiIcon::Info,      0,                                       0,           1,           "",     C_BLUE}
    };

    const int16_t yStart = CONFIG_Y_START; // 24
    const int16_t itemH = CONFIG_ROW_H;    // 34
    const int16_t cardH = itemH - 3;       // 31
    const int16_t listBot = yStart + CONFIG_VISIBLE_ROWS * itemH; // 194
    const int16_t cardW = SCREEN_W - 26;   // 294 (x = 10..304, scrollbar at 310)
    const int16_t scrollPx = (int16_t)(s_configScrollPx + 0.5f);

    int16_t firstIdx = (scrollPx / itemH) - 1;
    if (firstIdx < 0) firstIdx = 0;
    int16_t lastIdx = firstIdx + CONFIG_VISIBLE_ROWS + 2;
    if (lastIdx >= (int16_t)CONFIG_ITEM_COUNT) lastIdx = (int16_t)CONFIG_ITEM_COUNT - 1;

    static const char* const SEC_NAMES[5] = {"PLAY", "AUDIO", "DISPLAY", "WIRELESS", "SYSTEM"};
    const uint16_t SEC_COLS[5] = {C_BLUE, C_VIOLET, C_CYAN, C_GREEN, C_ORANGE};
    const uint16_t SEC_BGS[5]  = {C_BLUE_DARK, C_VIOLET_DARK, C_CYAN_DARK, C_GREEN_DARK, C_ORANGE_DARK};
    uint8_t sec = cfgSectionIdx(s_configCursor);
    const char* tagStr = s_configEditing ? "EDITING" : SEC_NAMES[sec];
    uint16_t tagCol = s_configEditing ? C_YELLOW : SEC_COLS[sec];
    uint16_t tagBg  = s_configEditing ? C_YELLOW_DARK : SEC_BGS[sec];

    char pageBuf[10];
    snprintf(pageBuf, sizeof(pageBuf), "%u/%u", (unsigned)(s_configCursor + 1U), (unsigned)CONFIG_ITEM_COUNT);
    float maxScrollPx = (CONFIG_ITEM_COUNT > CONFIG_VISIBLE_ROWS)
                      ? (float)(CONFIG_ITEM_COUNT - CONFIG_VISIBLE_ROWS) * (float)itemH
                      : 0.0f;

    const bool listOnly = partialListOnly && (s_transMode == TransMode::None);
    int16_t pushY0 = listOnly ? yStart : 0;
    int16_t pushY1 = listOnly ? listBot : BODY_H;
    if (listOnly && !fullList && !s_shakeActive && !s_toastVisible &&
        prevCursor < CONFIG_ITEM_COUNT && s_configCursor < CONFIG_ITEM_COUNT) {
        if (prevCursor != s_configCursor) {
            // Cập nhật nhanh pill nhóm + số trang (1/17) trên header (chỉ ~0.4 ms SPI)
            const int16_t hx = 176;
            const int16_t hw = SCREEN_W - hx;
            s_bodySpr.fillRect(hx, 0, hw, 18, C_BG);
            int16_t tw = (int16_t)(s_bodySpr.textWidth(tagStr, 1) + 14);
            int16_t tx = SCREEN_W - 46 - tw;
            drawSmoothCard(tx, 1, tw, 15, 7, tagBg, tagBg, C_BG, 0);
            s_bodySpr.setTextFont(1);
            s_bodySpr.setTextDatum(MC_DATUM);
            s_bodySpr.setTextColor(tagCol, tagBg);
            s_bodySpr.drawString(tagStr, tx + tw / 2, 8);
            s_bodySpr.setTextDatum(TR_DATUM);
            s_bodySpr.setTextColor(C_MUTED, C_BG);
            s_bodySpr.drawString(pageBuf, SCREEN_W - 12, 5);
            pushSpriteRectFast(hx, TOPBAR_H + 3, hx, 0, hw, 18);

            // Cập nhật nhanh footer nếu kiểu hành động nút SEL đổi (Toggle / Edit / Open)
            if (cfgItemKind(prevCursor) != cfgItemKind(s_configCursor)) {
                const int16_t fy = BODY_H - 16;
                s_bodySpr.fillRect(0, 0, SCREEN_W, 16, C_BG);
                uint8_t kind = cfgItemKind(s_configCursor);
                const char* selLbl = (kind == 0) ? "Toggle" : ((kind == 1) ? "Edit" : "Open");
                drawFooterKeycaps("U/D", "Move", "SEL", selLbl, "CFG", "Close", C_BLUE, -fy);
                pushSpriteRectFast(0, TOPBAR_H + fy, 0, 0, SCREEN_W, 16);
            }
        }
        int16_t iy1 = yStart + (int16_t)prevCursor * itemH - scrollPx;
        int16_t iy2 = yStart + (int16_t)s_configCursor * itemH - scrollPx;
        int16_t loY = (iy1 < iy2) ? iy1 : iy2;
        int16_t hiY = ((iy1 > iy2) ? iy1 : iy2) + itemH;
        if (loY > pushY0) pushY0 = loY;
        if (hiY < pushY1) pushY1 = hiY;
        if (pushY0 >= pushY1) {
            pushY0 = yStart;
            pushY1 = listBot;
        }
    }

    renderBody([&](int16_t yOff) {
        for (int16_t idx = firstIdx; idx <= lastIdx; ++idx) {
            uint8_t i = (uint8_t)idx;
            int16_t iy = yStart + idx * itemH - scrollPx;
            if (iy + itemH <= yStart - 2 || iy >= listBot + 2) {
                continue;
            }
            if (iy + itemH + yOff <= 0 || iy + yOff >= BODY_STRIP_H) {
                continue;
            }

            bool selected = (i == s_configCursor);
            bool editing = (selected && s_configEditing);
            bool rowShake = (s_shakeActive && s_shakeScreen == Screen::Config && (int16_t)i == s_shakeItemIdx);
            int16_t rx = 10 + (rowShake ? s_shakeOffsetX : 0);
            int16_t midY = iy + cardH / 2 + yOff;

            uint16_t bg = selected ? C_PANEL_HI : C_PANEL;
            uint16_t bd = rowShake ? C_RED
                        : (editing ? C_YELLOW
                        : ((i == 5 && rec.recording) ? C_RED
                        : ((i == 13 && provOn) ? C_GREEN
                        : (selected ? C_BLUE : C_BORDER_SUB))));

            drawSmoothCard(rx, iy, cardW, cardH, 9, bg, bd, C_BG, yOff, (selected || rowShake) ? 2 : 1);
            drawIconTile(rx + 6, iy + 5, 20, items[i].icon, C_ON_ACCENT, items[i].accent, bg, yOff);

            s_bodySpr.setTextFont(2);
            s_bodySpr.setTextDatum(ML_DATUM);
            s_bodySpr.setTextColor(selected ? C_TEXT : C_TEXT_DIM, bg);
            s_bodySpr.drawString(items[i].name, rx + 32, midY);

            // ---- 1. CÁC HÀNG CÔNG TẮC GẠT 1 CHẠM (TOGGLE SWITCH) ----
            if (cfgItemKind(i) == 0) {
                char statusStr[24] = "";
                uint16_t stCol = C_MUTED;
                float anim = 0.0f;
                uint16_t swCol = C_GREEN;

                if (i == 2) { // Sustain Pedal
                    strlcpy(statusStr, sustOn ? "Active" : "Off", sizeof(statusStr));
                    stCol = sustOn ? C_GREEN : C_MUTED;
                    anim = s_toggleSustAnim;
                    swCol = C_GREEN;
                } else if (i == 3) { // Metronome
                    if (metroOn) snprintf(statusStr, sizeof(statusStr), "%u BPM", (unsigned)Settings::tempo());
                    else strlcpy(statusStr, "Off", sizeof(statusStr));
                    stCol = metroOn ? C_ORANGE : C_MUTED;
                    anim = s_toggleMetroAnim;
                    swCol = C_ORANGE;
                } else if (i == 4) { // Speaker Mute
                    strlcpy(statusStr, muted ? "Muted" : "Spk On", sizeof(statusStr));
                    stCol = muted ? C_ORANGE : C_MUTED;
                    anim = s_toggleMuteAnim;
                    swCol = C_ORANGE;
                } else if (i == 5) { // Record MIDI
                    if (rec.recording) {
                        uint32_t secRec = rec.elapsedMs / 1000UL;
                        snprintf(statusStr, sizeof(statusStr), "REC %02lu:%02lu",
                                 (unsigned long)(secRec / 60UL), (unsigned long)(secRec % 60UL));
                        stCol = C_RED;
                    } else {
                        strlcpy(statusStr, sdReady ? "SD Ready" : "No SD", sizeof(statusStr));
                        stCol = rowShake ? C_RED : (sdReady ? C_GREEN : C_MUTED);
                    }
                    anim = s_toggleRecAnim;
                    swCol = C_RED;
                } else if (i == 11) { // Appearance
                    strlcpy(statusStr, lightTheme ? "Light" : "Dark", sizeof(statusStr));
                    stCol = C_CYAN;
                    anim = s_toggleThemeAnim;
                    swCol = C_GREEN;
                } else if (i == 12) { // BLE MIDI
                    strlcpy(statusStr, bleConn ? "Connected" : (bleEn ? "Advertising" : "Off"), sizeof(statusStr));
                    stCol = bleConn ? C_GREEN : (bleEn ? C_BLUE : C_MUTED);
                    anim = s_toggleBleAnim;
                    swCol = C_GREEN;
                } else if (i == 14) { // Network / OTA
                    if (!netEn) {
                        strlcpy(statusStr, "Offline", sizeof(statusStr));
                    } else if (ns.wifiConnected) {
                        snprintf(statusStr, sizeof(statusStr), "%s", ns.ipStr);
                        stCol = C_CYAN;
                    } else {
                        strlcpy(statusStr, "Connecting", sizeof(statusStr));
                        stCol = C_YELLOW;
                    }
                    anim = s_toggleNetAnim;
                    swCol = C_GREEN;
                }

                s_bodySpr.setTextFont(1);
                s_bodySpr.setTextDatum(MR_DATUM);
                s_bodySpr.setTextColor(stCol, bg);
                s_bodySpr.drawString(statusStr, rx + cardW - 50, midY);
                drawToggleSwitch(rx + cardW - 44, iy + 5, anim, swCol, bg, yOff);
                continue;
            }

            // ---- 2. CÁC HÀNG MỞ MÀN HÌNH PHỤ (Disclosure >) ----
            if (cfgItemKind(i) == 2) {
                char subStr[24] = "";
                uint16_t subCol = C_MUTED;
                if (i == 13) { // Wi-Fi Setup
                    if (provOn) {
                        strlcpy(subStr, "BLE Setup", sizeof(subStr));
                        subCol = C_GREEN;
                    } else if (ns.wifiConnected) {
                        snprintf(subStr, sizeof(subStr), "%.14s", (ns.ssid[0] != '\0') ? ns.ssid : ns.ipStr);
                        subCol = C_BLUE;
                    } else {
                        strlcpy(subStr, "Setup QR", sizeof(subStr));
                    }
                } else if (i == 15) { // System Monitor
                    strlcpy(subStr, "CPU / RAM", sizeof(subStr));
                } else { // About & Reset
                    snprintf(subStr, sizeof(subStr), "v%s", FW_VERSION_STR);
                }

                s_bodySpr.setTextFont(1);
                s_bodySpr.setTextDatum(MR_DATUM);
                s_bodySpr.setTextColor(rowShake ? C_RED : subCol, bg);
                s_bodySpr.drawString(subStr, rx + cardW - 22, midY);

                s_bodySpr.setTextFont(2);
                s_bodySpr.setTextColor(selected ? C_BLUE : C_BORDER, bg);
                s_bodySpr.drawString(">", rx + cardW - 10, midY);
                continue;
            }

            // ---- 3. MỤC 0: INSTRUMENT ----
            if (i == 0) {
                const char* iname = AudioEngine::instrumentName(inst);
                char valBuf[28];
                if (editing) snprintf(valBuf, sizeof(valBuf), "< %s >", iname);
                else strlcpy(valBuf, iname, sizeof(valBuf));

                uint8_t vf = (s_bodySpr.textWidth(valBuf, 2) <= 165) ? 2 : 1;
                s_bodySpr.setTextFont(vf);
                s_bodySpr.setTextDatum(MR_DATUM);
                s_bodySpr.setTextColor(editing ? C_YELLOW : items[i].accent, bg);
                s_bodySpr.drawString(valBuf, rx + cardW - 8, midY);
                continue;
            }

            // ---- 4. MỤC 1: OCTAVE SHIFT (-2..+2) ----
            if (i == 1) {
                char valBuf[24];
                if (editing) {
                    if (oct == 0) strlcpy(valBuf, "< 0 C3-C6 >", sizeof(valBuf));
                    else snprintf(valBuf, sizeof(valBuf), "< %+d C%d-C%d >", (int)oct, (int)(3 + oct), (int)(6 + oct));
                } else {
                    if (oct == 0) strlcpy(valBuf, "0  C3-C6", sizeof(valBuf));
                    else snprintf(valBuf, sizeof(valBuf), "%+d  C%d-C%d", (int)oct, (int)(3 + oct), (int)(6 + oct));
                }
                const uint8_t nOct = (uint8_t)(OCTAVE_MAX - OCTAVE_MIN + 1);
                const int16_t segX = rx + 122;
                for (uint8_t k = 0; k < nOct; ++k) {
                    uint16_t sc = (k == items[i].val) ? (editing ? C_YELLOW : C_VIOLET) : C_SLIDER_TRACK;
                    s_bodySpr.fillSmoothRoundRect(segX + (int16_t)k * 12, iy + 13 + yOff, 10, 5, 2, sc, bg);
                }
                s_bodySpr.setTextFont(2);
                s_bodySpr.setTextDatum(MR_DATUM);
                s_bodySpr.setTextColor(editing ? C_YELLOW : (oct != 0 ? C_VIOLET : C_TEXT), bg);
                s_bodySpr.drawString(valBuf, rx + cardW - 8, midY);
                continue;
            }

            // ---- 5. CÁC MỤC SLIDER SỐ (Hall Reverb, Tempo, Volume, Key LEDs, Brightness) ----
            char valBuf[20];
            uint16_t valCol = editing ? C_YELLOW : C_TEXT;
            if (i == 6 && items[i].val == 0) {
                strlcpy(valBuf, editing ? "< Dry >" : "Dry", sizeof(valBuf));
                if (!editing) valCol = C_MUTED;
            } else if (i == 8 && muted) {
                strlcpy(valBuf, editing ? "< MUTE >" : "MUTE", sizeof(valBuf));
                if (!editing) valCol = C_ORANGE;
            } else if (i == 9 && items[i].val == 0) {
                strlcpy(valBuf, editing ? "< OFF >" : "OFF", sizeof(valBuf));
                if (!editing) valCol = C_MUTED;
            } else {
                snprintf(valBuf, sizeof(valBuf), editing ? "< %u%s >" : "%u%s",
                         (unsigned)items[i].val, items[i].unit);
            }

            uint16_t span = (uint16_t)(items[i].maxVal - items[i].minVal);
            uint16_t cur  = (i == 8 && muted) ? 0U
                          : ((items[i].val >= items[i].minVal) ? (uint16_t)(items[i].val - items[i].minVal) : 0U);
            drawSliderBar(rx + 124, iy + 12, 74, 6, cur, span,
                          editing ? C_YELLOW : items[i].accent,
                          editing ? C_YELLOW : items[i].accent,
                          C_SLIDER_TRACK, bg, editing, yOff);

            s_bodySpr.setTextFont(2);
            s_bodySpr.setTextDatum(MR_DATUM);
            s_bodySpr.setTextColor(valCol, bg);
            s_bodySpr.drawString(valBuf, rx + cardW - 8, midY);
        }

        if (!listOnly) {
            if (yOff > -yStart) {
                fillClippedRect(0, 0, SCREEN_W, yStart, C_BG, yOff);
                s_bodySpr.setTextFont(2);
                s_bodySpr.setTextDatum(TL_DATUM);
                s_bodySpr.setTextColor(C_TEXT, C_BG);
                s_bodySpr.drawString("Control Center", 12, 4 + yOff);

                int16_t tw = (int16_t)(s_bodySpr.textWidth(tagStr, 1) + 14);
                int16_t tx = SCREEN_W - 46 - tw;
                drawSmoothCard(tx, 4, tw, 15, 7, tagBg, tagBg, C_BG, yOff);
                s_bodySpr.setTextFont(1);
                s_bodySpr.setTextDatum(MC_DATUM);
                s_bodySpr.setTextColor(tagCol, tagBg);
                s_bodySpr.drawString(tagStr, tx + tw / 2, 11 + yOff);

                s_bodySpr.setTextDatum(TR_DATUM);
                s_bodySpr.setTextColor(C_MUTED, C_BG);
                s_bodySpr.drawString(pageBuf, SCREEN_W - 12, 8 + yOff);
            }
            if (listBot + yOff < BODY_STRIP_H) {
                fillClippedRect(0, listBot, SCREEN_W, BODY_H - listBot, C_BG, yOff);
                if (s_configEditing) {
                    drawFooterKeycaps("U/D", "Adjust", "SEL", "Done", "CFG", "Cancel", C_YELLOW, yOff);
                } else {
                    uint8_t kind = cfgItemKind(s_configCursor);
                    const char* selLbl = (kind == 0) ? "Toggle" : ((kind == 1) ? "Edit" : "Open");
                    drawFooterKeycaps("U/D", "Move", "SEL", selLbl, "CFG", "Close", C_BLUE, yOff);
                }
            }
        }

        drawScrollbarF(SCREEN_W - 9, yStart + 2, CONFIG_VISIBLE_ROWS * itemH - 6,
                       s_configScrollPx, maxScrollPx, CONFIG_VISIBLE_ROWS, CONFIG_ITEM_COUNT, yOff);
    }, pushY0, pushY1);
}

// Vẽ màn hình About & Reset: thông số firmware/phân vùng, Device ID, mạng, microSD và nút Factory Reset 2 bước.
static void drawAboutScreen(const NetOtaStatus& ns, uint32_t nowMs) {
    const bool resetArmed = (s_aboutResetArmMs != 0UL && (uint32_t)(nowMs - s_aboutResetArmMs) < RESET_ARM_MS);

    char fwVal[32];
    snprintf(fwVal, sizeof(fwVal), "v%s (%s)", FW_VERSION_STR, NetOta.activePartitionLabel());

    char wifiVal[32];
    if (ns.wifiConnected) {
        snprintf(wifiVal, sizeof(wifiVal), "%s", ns.ipStr);
    } else if (ns.enabled) {
        strlcpy(wifiVal, "Connecting...", sizeof(wifiVal));
    } else {
        strlcpy(wifiVal, "Offline", sizeof(wifiVal));
    }

    char sdVal[24];
    if (SdCard.available()) {
        uint64_t mb = SdCard.capacityBytes() / (1024ULL * 1024ULL);
        snprintf(sdVal, sizeof(sdVal), "%lu MB Ready", (unsigned long)mb);
    } else {
        strlcpy(sdVal, "Not Inserted", sizeof(sdVal));
    }

    struct InfoRow { const char* k; const char* v; uint16_t col; };
    const InfoRow rows[5] = {
        {"Firmware",  fwVal,                       C_BLUE},
        {"Device ID", NetOta.deviceId(),           C_TEXT},
        {"Network",   wifiVal,                     ns.wifiConnected ? C_CYAN : C_MUTED},
        {"microSD",   sdVal,                       SdCard.available() ? C_GREEN : C_MUTED},
        {"Audio DSP", "44.1kHz | 8-Voice | Hall",  C_TEXT_DIM}
    };

    renderBody([&](int16_t yOff) {
        // Header
        if (yOff > -24) {
            s_bodySpr.setTextFont(2);
            s_bodySpr.setTextDatum(TL_DATUM);
            s_bodySpr.setTextColor(C_TEXT, C_BG);
            s_bodySpr.drawString("About Piano S3", 14, 4 + yOff);

            int16_t bw = (int16_t)(s_bodySpr.textWidth("ESP32-S3", 1) + 14);
            int16_t bx = SCREEN_W - 12 - bw;
            drawSmoothCard(bx, 4, bw, 16, 8, C_BLUE_DARK, C_BLUE_DARK, C_BG, yOff);
            s_bodySpr.setTextFont(1);
            s_bodySpr.setTextDatum(MC_DATUM);
            s_bodySpr.setTextColor(C_BLUE, C_BLUE_DARK);
            s_bodySpr.drawString("ESP32-S3", bx + bw / 2, 12 + yOff);
        }

        // Thẻ nhóm thông tin thiết bị gồm 5 hàng (mỗi hàng 25 px, tổng 128 px)
        const int16_t cardX = 12, cardY = 26, cardW = 296, cardH = 128;
        drawSmoothCard(cardX, cardY, cardW, cardH, 12, C_PANEL, C_BORDER_SUB, C_BG, yOff);

        for (uint8_t r = 0; r < 5; ++r) {
            int16_t ry = cardY + 2 + (int16_t)r * 25;
            if (ry + 25 + yOff <= 0 || ry + yOff >= BODY_STRIP_H) continue;
            if (r > 0) {
                s_bodySpr.drawFastHLine(cardX + 12, ry + yOff, cardW - 24, C_BORDER_SUB);
            }
            s_bodySpr.setTextFont(2);
            s_bodySpr.setTextDatum(ML_DATUM);
            s_bodySpr.setTextColor(C_MUTED, C_PANEL);
            s_bodySpr.drawString(rows[r].k, cardX + 12, ry + 13 + yOff);

            s_bodySpr.setTextDatum(MR_DATUM);
            s_bodySpr.setTextColor(rows[r].col, C_PANEL);
            s_bodySpr.drawString(rows[r].v, cardX + cardW - 12, ry + 13 + yOff);
        }

        // Nút Factory Reset xác nhận 2 bước (trong 3 giây) để chống xóa nhầm cấu hình
        const int16_t btnY = 162, btnH = 30;
        uint16_t btnBg = resetArmed ? C_RED : C_PANEL;
        uint16_t btnBd = C_RED;
        uint16_t btnFg = resetArmed ? C_ON_ACCENT : C_RED;
        drawSmoothCard(cardX, btnY, cardW, btnH, 12, btnBg, btnBd, C_BG, yOff, resetArmed ? 2 : 1);
        s_bodySpr.setTextFont(2);
        s_bodySpr.setTextDatum(MC_DATUM);
        s_bodySpr.setTextColor(btnFg, btnBg);
        s_bodySpr.drawString(resetArmed ? "Press SEL Again to Confirm!" : "Factory Reset Settings",
                             SCREEN_W / 2, btnY + btnH / 2 + yOff);

        drawFooterKeycaps("SEL", resetArmed ? "Confirm" : "Reset",
                          "CFG", "Back", nullptr, nullptr, C_RED, yOff);
    });
}

// ============================================================================
// MÀN HÌNH ĐỔI WI-FI QUA ESP BLE PROVISIONING (QR CODE + PROV/POP)
// ============================================================================
// Vẽ màn hình ghép nối Wi-Fi qua ESP BLE Provisioning (mã QR bên trái, tên BLE/PoP và trạng thái bên phải).
static void drawWifiProvScreen(const BleProvStatus& ps, const NetOtaStatus& ns) {
    ensureWifiProvQr();

    renderBody([&](int16_t yOff) {
        // Thanh tiêu đề tối giản kèm huy hiệu trạng thái BLE/Wi-Fi
        s_bodySpr.setTextFont(2);
        s_bodySpr.setTextDatum(TL_DATUM);
        s_bodySpr.setTextColor(C_TEXT, C_BG);
        s_bodySpr.drawString("Wi-Fi Setup", 14, 4 + yOff);

        const char* badgeTxt = ps.active ? "BLE ACTIVE" : (ns.wifiConnected ? "WIFI OK" : "STOPPED");
        uint16_t badgeCol = ps.active ? C_GREEN : (ns.wifiConnected ? C_CYAN : C_MUTED);
        uint16_t badgeBg  = ps.active ? C_GREEN_DARK : (ns.wifiConnected ? C_CYAN_DARK : C_PANEL);
        int16_t bw = (int16_t)(s_bodySpr.textWidth(badgeTxt, 1) + 14);
        int16_t bx = SCREEN_W - 12 - bw;
        drawSmoothCard(bx, 4, bw, 16, 8, badgeBg, badgeCol, C_BG, yOff);
        s_bodySpr.setTextFont(1);
        s_bodySpr.setTextDatum(MC_DATUM);
        s_bodySpr.setTextColor(badgeCol, badgeBg);
        s_bodySpr.drawString(badgeTxt, bx + bw / 2, 12 + yOff);

        // Cột trái: Thẻ trắng chứa mã QR chuẩn Espressif BLE Provisioning
        const int16_t cardX = 10;
        const int16_t cardY = 25;
        const int16_t cardS = 156;
        drawSmoothCard(cardX, cardY, cardS, cardS, 14, TFT_WHITE,
                       ps.active ? C_GREEN : C_BORDER_SUB, C_BG, yOff);

        if (s_qrSize > 0) {
            int16_t scale = (int16_t)((cardS - 20) / (int16_t)s_qrSize);
            if (scale < 2) scale = 2;
            int16_t qrPx = (int16_t)s_qrSize * scale;
            int16_t qrX0 = cardX + (cardS - qrPx) / 2;
            int16_t qrY0 = cardY + (cardS - qrPx) / 2;

            for (int my = 0; my < (int)s_qrSize; ++my) {
                int16_t py = qrY0 + (int16_t)my * scale + yOff;
                if (py + scale <= 0 || py >= BODY_STRIP_H) {
                    continue;
                }
                for (int mx = 0; mx < (int)s_qrSize; ++mx) {
                    if (qrModuleAt(mx, my)) {
                        s_bodySpr.fillRect(qrX0 + (int16_t)mx * scale, py, scale, scale, TFT_BLACK);
                    }
                }
            }
        } else {
            s_bodySpr.setTextFont(2);
            s_bodySpr.setTextDatum(MC_DATUM);
            s_bodySpr.setTextColor(TFT_BLACK, TFT_WHITE);
            s_bodySpr.drawString("Use BLE", cardX + cardS / 2, cardY + cardS / 2 - 8 + yOff);
            s_bodySpr.drawString("Manual Setup", cardX + cardS / 2, cardY + cardS / 2 + 10 + yOff);
        }

        // Cột phải: Thông tin ghép nối BLE + Trạng thái kết nối
        const int16_t rx = 176;
        const int16_t rw = 134;

        // Thẻ 1: Tên thiết bị BLE & Mã PoP
        drawSmoothCard(rx, 25, rw, 74, 12, C_PANEL, C_BORDER_SUB, C_BG, yOff);
        s_bodySpr.setTextFont(1);
        s_bodySpr.setTextDatum(TL_DATUM);
        s_bodySpr.setTextColor(C_BLUE, C_PANEL);
        s_bodySpr.drawString("ESP BLE PROV", rx + 10, 32 + yOff);

        s_bodySpr.setTextFont(2);
        s_bodySpr.setTextColor(C_TEXT, C_PANEL);
        s_bodySpr.drawString(ps.serviceName, rx + 10, 44 + yOff);

        s_bodySpr.drawFastHLine(rx + 10, 66 + yOff, rw - 20, C_BORDER_SUB);
        s_bodySpr.setTextFont(1);
        s_bodySpr.setTextColor(C_MUTED, C_PANEL);
        s_bodySpr.drawString("PoP", rx + 10, 77 + yOff);

        s_bodySpr.setTextFont(2);
        s_bodySpr.setTextDatum(TR_DATUM);
        s_bodySpr.setTextColor(C_YELLOW, C_PANEL);
        s_bodySpr.drawString(ps.pop, rx + rw - 10, 73 + yOff);

        // Thẻ 2: Trạng thái thời gian thực + Wi-Fi hiện tại
        uint16_t stCol = C_MUTED;
        const char* stHead = "Stopped";
        switch (ps.state) {
        case BleProvState::Advertising:
            stCol = C_GREEN;
            stHead = "Scan QR/BLE";
            break;
        case BleProvState::Connecting:
            stCol = C_YELLOW;
            stHead = "Connecting...";
            break;
        case BleProvState::Success:
            stCol = C_GREEN;
            stHead = "Connected!";
            break;
        case BleProvState::Failed:
            stCol = C_RED;
            stHead = "Retry on App";
            break;
        default:
            stCol = ns.wifiConnected ? C_CYAN : C_MUTED;
            stHead = ns.wifiConnected ? "WiFi Ready" : "Stopped";
            break;
        }

        drawSmoothCard(rx, 105, rw, 76, 12, C_PANEL,
                       (ps.state == BleProvState::Failed) ? C_RED
                       : ((ps.active || ps.state == BleProvState::Success) ? C_GREEN : C_BORDER_SUB),
                       C_BG, yOff);
        s_bodySpr.setTextFont(1);
        s_bodySpr.setTextDatum(TL_DATUM);
        s_bodySpr.setTextColor(C_MUTED, C_PANEL);
        s_bodySpr.drawString("STATUS", rx + 10, 112 + yOff);

        s_bodySpr.setTextFont(2);
        s_bodySpr.setTextColor(stCol, C_PANEL);
        s_bodySpr.drawString(stHead, rx + 10, 124 + yOff);

        char detailLine[24] = "";
        if (ps.state == BleProvState::Connecting && ps.ssid[0] != '\0') {
            snprintf(detailLine, sizeof(detailLine), "%.19s", ps.ssid);
        } else if (ps.state == BleProvState::Failed) {
            snprintf(detailLine, sizeof(detailLine), "%.19s", ps.message);
        } else if (ps.state == BleProvState::Success && ns.wifiConnected) {
            snprintf(detailLine, sizeof(detailLine), "IP: %s", ns.ipStr);
        } else if (ps.state == BleProvState::Success && ps.ssid[0] != '\0') {
            snprintf(detailLine, sizeof(detailLine), "%.19s", ps.ssid);
        } else if (ps.active) {
            snprintf(detailLine, sizeof(detailLine), "Open ESP BLE Prov");
        } else {
            snprintf(detailLine, sizeof(detailLine), "Press SEL to start");
        }
        s_bodySpr.setTextFont(1);
        s_bodySpr.setTextColor(C_TEXT_DIM, C_PANEL);
        s_bodySpr.drawString(detailLine, rx + 10, 146 + yOff);

        char curWifi[24] = "";
        uint16_t curCol = C_MUTED;
        if (ns.wifiConnected) {
            snprintf(curWifi, sizeof(curWifi), "IP %s", ns.ipStr);
            curCol = C_CYAN;
        } else if (ns.ssid[0] != '\0') {
            snprintf(curWifi, sizeof(curWifi), "WiFi: %.13s", ns.ssid);
        } else {
            snprintf(curWifi, sizeof(curWifi), "WiFi: Not set");
        }
        s_bodySpr.setTextColor(curCol, C_PANEL);
        s_bodySpr.drawString(curWifi, rx + 10, 162 + yOff);

        drawFooterKeycaps("SEL", ps.active ? "Stop" : "Start",
                          "CFG", "Back", nullptr, nullptr,
                          ps.active ? C_ORANGE : C_GREEN, yOff);
    });
}

// ============================================================================
// XỬ LÝ 5 NÚT ĐIỀU KHIỂN UI (STATE MACHINE)
// ============================================================================
// Tăng/giảm giá trị tham số đang chọn trong Control Center theo hướng dir (-1/+1) và áp dụng ngay cho phần cứng/DSP.
static void adjustConfigItem(uint8_t idx, int8_t dir) {
    switch (idx) {
    case 0: { // Instrument
        uint8_t cnt = AudioEngine::instrumentCount();
        uint8_t cur = Settings::instrument();
        uint8_t ni = (uint8_t)(((int16_t)cur + (int16_t)dir + (int16_t)cnt) % (int16_t)cnt);
        Settings::setInstrument(ni);
        Audio.setInstrument(ni);
        break;
    }
    case 1: { // Octave Shift
        int16_t o = (int16_t)Settings::octaveShift() + (int16_t)dir;
        int8_t no = (int8_t)clampv<int16_t>(o, OCTAVE_MIN, OCTAVE_MAX);
        Settings::setOctaveShift(no);
        Audio.setOctaveShift(no);
        break;
    }
    case 6: { // Hall Reverb
        int16_t r = (int16_t)Settings::reverbLevel() + (int16_t)dir * (int16_t)REVERB_STEP;
        uint8_t nr = (uint8_t)clampv<int16_t>(r, REVERB_MIN, REVERB_MAX);
        Settings::setReverbLevel(nr);
        Audio.setReverbLevel(nr);
        break;
    }
    case 7: { // Tempo
        int16_t v = (int16_t)Settings::tempo() + (int16_t)dir * (int16_t)TEMPO_STEP;
        uint16_t nv = (uint16_t)clampv<int16_t>(v, TEMPO_MIN, TEMPO_MAX);
        Settings::setTempo(nv);
        Audio.setMetronomeBpm(nv);
        break;
    }
    case 8: { // Volume
        if (dir > 0 && Power.isUserMuted()) {
            Power.setUserMuted(false);
        }
        int16_t v = (int16_t)Settings::volume() + (int16_t)dir * (int16_t)VOL_STEP;
        uint8_t nv = (uint8_t)clampv<int16_t>(v, VOL_MIN, VOL_MAX);
        Settings::setVolume(nv);
        Audio.setVolume(nv);
        break;
    }
    case 9: { // Key LEDs
        int16_t v = (int16_t)Settings::ledBrightness() + (int16_t)dir * (int16_t)LED_BRI_STEP;
        uint8_t nv = (uint8_t)clampv<int16_t>(v, LED_BRI_MIN, LED_BRI_MAX);
        Settings::setLedBrightness(nv);
        Leds.setBrightness(nv);
        break;
    }
    case 10: { // Brightness
        int16_t v = (int16_t)Settings::lcdBrightness() + (int16_t)dir * (int16_t)LCD_BRI_STEP;
        uint8_t nv = (uint8_t)clampv<int16_t>(v, LCD_BRI_MIN, LCD_BRI_MAX);
        Settings::setLcdBrightness(nv);
        Power.setBacklight(nv);
        break;
    }
    default:
        break;
    }
}

// Giữ dòng đang chọn luôn nằm trong vùng hiển thị 5 hàng của danh sách Control Center.
static void syncConfigScroll() {
    if (s_configCursor < s_configScroll) {
        s_configScroll = s_configCursor;
    } else if (s_configCursor >= (uint8_t)(s_configScroll + CONFIG_VISIBLE_ROWS)) {
        s_configScroll = (uint8_t)(s_configCursor - CONFIG_VISIBLE_ROWS + 1);
    }
}

// Máy trạng thái xử lý 5 nút điều hướng vật lý (MENU, CONFIG, UP, DOWN, SEL) theo màn hình hiện hành.
static void handleButton(const InputEvent& ev, uint32_t nowMs) {
    if (ev.type == InputType::ButtonRelease) {
        return;
    }

    bool isPress = (ev.type == InputType::ButtonPress);
    bool isRepeat = (ev.type == InputType::ButtonRepeat);
    if (!isPress && !isRepeat) {
        return;
    }

    // Chuyển màn hình Menu (trượt từ dưới lên) / Control Center (trượt từ trên xuống)
    if (isPress && ev.id == BTN_MENU) {
        if (s_screen == Screen::WifiProv && BleProvision.isActive()) {
            BleProvision.stop();
        }
        s_aboutResetArmMs = 0;
        if (s_screen == Screen::Menu) {
            switchScreen(Screen::Play, TransMode::RetractDown);
        } else {
            if (s_screen == Screen::Config) {
                s_configEditing = false;
                Settings::requestSave();
            }
            AppSnapshot snap;
            App.getSnapshot(snap);
            MidiRec.refreshFileList();
            s_menuCursor = (uint8_t)(1 + clampv<uint8_t>((uint8_t)snap.mode, 0, 2));
            s_menuScroll = 0;
            s_volOverlayActive = false;
            switchScreen(Screen::Menu, TransMode::SlideUp);
        }
        s_navDirty = true;
        return;
    }

    if (isPress && ev.id == BTN_CONFIG) {
        if (s_screen == Screen::WifiProv) {
            if (BleProvision.isActive()) {
                BleProvision.stop();
            }
            switchScreen(Screen::Config, TransMode::RetractUp);
        } else if (s_screen == Screen::Monitor || s_screen == Screen::About) {
            s_aboutResetArmMs = 0;
            switchScreen(Screen::Config, TransMode::RetractUp);
        } else if (s_screen == Screen::Config) {
            if (s_configEditing) {
                s_configEditing = false;
                Settings::requestSave();
            } else {
                Settings::requestSave();
                switchScreen(Screen::Play, TransMode::RetractUp);
            }
        } else {
            s_configEditing = false;
            s_volOverlayActive = false;
            switchScreen(Screen::Config, TransMode::SlideDown);
        }
        s_navDirty = true;
        return;
    }

    if (s_screen == Screen::Play) {
        if (ev.id == BTN_UP || ev.id == BTN_DOWN) {
            int8_t dir = (ev.id == BTN_UP) ? 1 : -1;
            if (dir > 0 && Power.isUserMuted()) {
                Power.setUserMuted(false);
            }
            int16_t v = (int16_t)Settings::volume() + (int16_t)dir * (int16_t)VOL_STEP;
            uint8_t nv = (uint8_t)clampv<int16_t>(v, VOL_MIN, VOL_MAX);
            Settings::setVolume(nv);
            Audio.setVolume(nv);
            Settings::requestSave();
            s_volOverlayActive = true;
            s_volOverlayMs = nowMs;
            s_navDirty = true;
        } else if (isPress && ev.id == BTN_SEL) {
            AppSnapshot snap;
            App.getSnapshot(snap);
            if (snap.mode == PlayMode::Practice) {
                AppCmd cmd = {AppCmdType::Restart, 0, 0};
                App.postCommand(cmd);
            } else if (snap.mode == PlayMode::Demo) {
                AppCmd cmd = {AppCmdType::TogglePause, 0, 0};
                App.postCommand(cmd);
            } else {
                if (MidiRec.isPlaying()) {
                    MidiRec.stopPlayback();
                    showToastLocal("MIDI PLAYER", "Playback stopped", UiToastKind::Info, nowMs);
                } else {
                    bool wasRec = MidiRec.isRecording();
                    bool nowRec = MidiRec.toggleRecording();
                    MidiRecStatus rs;
                    MidiRec.getStatus(rs);
                    if (!wasRec && !nowRec) {
                        const char* err = (rs.lastMessage[0] != '\0') ? rs.lastMessage : "No microSD card";
                        showToastLocal("MICROSD", err, UiToastKind::Warn, nowMs);
                        triggerRejectShake(Screen::Play, 0, nowMs);
                    } else if (nowRec) {
                        showToastLocal("MIDI RECORDER", rs.lastMessage, UiToastKind::Error, nowMs);
                    } else {
                        showToastLocal("MIDI RECORDER", rs.lastMessage, UiToastKind::Success, nowMs);
                    }
                }
            }
            s_navDirty = true;
        }
    } else if (s_screen == Screen::Menu) {
        if (ev.id == BTN_UP) {
            moveMenuCursor(-1);
            s_navDirty = true;
        } else if (ev.id == BTN_DOWN) {
            moveMenuCursor(1);
            s_navDirty = true;
        } else if (isPress && ev.id == BTN_SEL) {
            if (s_menuCursor >= 1 && s_menuCursor <= 3) {
                if (MidiRec.isPlaying()) {
                    MidiRec.stopPlayback();
                }
                uint8_t m = (uint8_t)(s_menuCursor - 1);
                AppCmd cmd = {AppCmdType::SetMode, m, 0};
                App.postCommand(cmd);
                Settings::setMode(m);
                Settings::requestSave();
                switchScreen(Screen::Play, TransMode::RetractDown);
            } else if (s_menuCursor >= 5 && s_menuCursor < MENU_BASE_COUNT) {
                if (MidiRec.isPlaying()) {
                    MidiRec.stopPlayback();
                }
                uint8_t sg = (uint8_t)(s_menuCursor - 5);
                AppCmd selCmd = {AppCmdType::SelectSong, sg, 0};
                App.postCommand(selCmd);
                Settings::setSong(sg);

                AppSnapshot snap;
                App.getSnapshot(snap);
                if (snap.mode == PlayMode::FreePlay) {
                    uint8_t prac = (uint8_t)PlayMode::Practice;
                    AppCmd modeCmd = {AppCmdType::SetMode, prac, 0};
                    App.postCommand(modeCmd);
                    Settings::setMode(prac);
                }

                Settings::requestSave();
                switchScreen(Screen::Play, TransMode::RetractDown);
            } else if (s_menuCursor > MENU_BASE_COUNT && s_menuCursor < menuItemCount()) {
                uint8_t rIdx = (uint8_t)(s_menuCursor - MENU_BASE_COUNT - 1U);
                bool ok = MidiRec.startPlaybackIndex(rIdx);
                MidiRecStatus rs;
                MidiRec.getStatus(rs);
                if (ok) {
                    AppCmd modeCmd = {AppCmdType::SetMode, (uint8_t)PlayMode::FreePlay, 0};
                    App.postCommand(modeCmd);
                    Settings::setMode((uint8_t)PlayMode::FreePlay);
                    showToastLocal("MIDI PLAYER", rs.lastMessage, UiToastKind::Info, nowMs);
                    switchScreen(Screen::Play, TransMode::RetractDown);
                } else {
                    const char* err = (rs.lastMessage[0] != '\0') ? rs.lastMessage : "Cannot play file";
                    showToastLocal("MICROSD", err, UiToastKind::Warn, nowMs);
                    triggerRejectShake(Screen::Menu, (int16_t)s_menuCursor, nowMs);
                }
            }
            s_navDirty = true;
        }
    } else if (s_screen == Screen::Monitor) {
        if (ev.id == BTN_UP && s_monTaskScroll > 0) {
            --s_monTaskScroll;
            s_navDirty = true;
        } else if (ev.id == BTN_DOWN && s_monTaskScroll + 4 < MON_APP_TASKS) {
            ++s_monTaskScroll;
            s_navDirty = true;
        } else if (isPress && ev.id == BTN_SEL) {
            switchScreen(Screen::Config, TransMode::RetractUp);
            s_navDirty = true;
        }
    } else if (s_screen == Screen::WifiProv) {
        if (isPress && ev.id == BTN_SEL) {
            BleProvision.toggle();
            s_navDirty = true;
        }
    } else if (s_screen == Screen::About) {
        if (isPress && ev.id == BTN_SEL) {
            bool armed = (s_aboutResetArmMs != 0UL && (uint32_t)(nowMs - s_aboutResetArmMs) < RESET_ARM_MS);
            if (!armed) {
                s_aboutResetArmMs = nowMs;
                showToastLocal("FACTORY RESET", "Press SEL again within 3s", UiToastKind::Warn, nowMs);
            } else {
                s_aboutResetArmMs = 0;
                Settings::factoryReset();
                Audio.allNotesOff();
                Audio.setInstrument(Settings::instrument());
                Audio.setVolume(Settings::volume());
                Audio.setOctaveShift(Settings::octaveShift());
                Audio.setReverbLevel(Settings::reverbLevel());
                Audio.setSustain(false);
                Audio.setMetronome(false);
                Audio.setMetronomeBpm(Settings::tempo());
                Power.setUserMuted(false);
                Power.setBacklight(Settings::lcdBrightness());
                Leds.setBrightness(Settings::ledBrightness());
                applyTheme();
                AppCmd modeCmd = {AppCmdType::SetMode, Settings::mode(), 0};
                App.postCommand(modeCmd);
                AppCmd songCmd = {AppCmdType::SelectSong, Settings::song(), 0};
                App.postCommand(songCmd);
                showToastLocal("FACTORY RESET", "Default settings restored", UiToastKind::Success, nowMs);
                switchScreen(Screen::Play, TransMode::RetractUp);
            }
            s_navDirty = true;
        }
    } else if (s_screen == Screen::Config) {
        if (!s_configEditing) {
            if (ev.id == BTN_UP) {
                s_configCursor = (s_configCursor == 0) ? (CONFIG_ITEM_COUNT - 1) : (uint8_t)(s_configCursor - 1);
                syncConfigScroll();
                s_navDirty = true;
            } else if (ev.id == BTN_DOWN) {
                s_configCursor = (uint8_t)((s_configCursor + 1) % CONFIG_ITEM_COUNT);
                syncConfigScroll();
                s_navDirty = true;
            } else if (isPress && ev.id == BTN_SEL) {
                switch (s_configCursor) {
                case 2: // Sustain Pedal
                    Audio.setSustain(!Audio.sustain());
                    break;
                case 3: // Metronome
                    Audio.setMetronome(!Audio.metronome());
                    break;
                case 4: { // Speaker Mute
                    bool nextMute = !Power.isUserMuted();
                    Power.setUserMuted(nextMute);
                    showToastLocal("SPEAKER",
                                   nextMute ? "Speaker muted (MIDI active)" : "Speaker unmuted",
                                   UiToastKind::Info, nowMs);
                    break;
                }
                case 5: { // Record MIDI
                    bool wasRec = MidiRec.isRecording();
                    bool nowRec = MidiRec.toggleRecording();
                    MidiRecStatus rs;
                    MidiRec.getStatus(rs);
                    if (!wasRec && !nowRec) {
                        const char* err = (rs.lastMessage[0] != '\0') ? rs.lastMessage : "No microSD card";
                        showToastLocal("MICROSD", err, UiToastKind::Warn, nowMs);
                        triggerRejectShake(Screen::Config, 5, nowMs);
                        s_toggleRecAnim = 0.30f;
                    } else if (nowRec) {
                        showToastLocal("MIDI RECORDER", rs.lastMessage, UiToastKind::Error, nowMs);
                    } else {
                        showToastLocal("MIDI RECORDER", rs.lastMessage, UiToastKind::Success, nowMs);
                    }
                    break;
                }
                case 11: { // Appearance
                    uint8_t nextTheme = (Settings::uiTheme() != 0) ? 0 : 1;
                    Settings::setUiTheme(nextTheme);
                    applyTheme();
                    Settings::requestSave();
                    s_screenFullDirty = true;
                    s_freePlayFrameValid = false;
                    break;
                }
                case 12: // BLE MIDI
                    BleMidi.toggle();
                    break;
                case 13: { // Wi-Fi Setup
                    ensureWifiProvQr();
                    if (!BleProvision.isActive() && !BleProvision.start()) {
                        showToastLocal("WI-FI SETUP", "BLE start failed", UiToastKind::Error, nowMs);
                        triggerRejectShake(Screen::Config, 13, nowMs);
                        s_navDirty = true;
                        return;
                    }
                    switchScreen(Screen::WifiProv, TransMode::SlideDown);
                    break;
                }
                case 14: { // Network / OTA
                    bool nextEn = !NetOta.isEnabled();
                    NetOta.setEnabled(nextEn);
                    showToastLocal("NETWORK / OTA",
                                   nextEn ? "Wi-Fi & OTA enabled" : "Network turned off",
                                   UiToastKind::Info, nowMs);
                    break;
                }
                case 15: // System Monitor
                    s_monTaskScroll = 0;
                    switchScreen(Screen::Monitor, TransMode::SlideDown);
                    break;
                case 16: // About & Reset
                    s_aboutResetArmMs = 0;
                    switchScreen(Screen::About, TransMode::SlideDown);
                    break;
                default: // Edit mode (Instrument, Octave, Reverb, Tempo, Volume, Key LEDs, Brightness)
                    s_configEditing = true;
                    break;
                }
                s_navDirty = true;
            }
        } else {
            if (ev.id == BTN_UP) {
                adjustConfigItem(s_configCursor, 1);
                s_navDirty = true;
            } else if (ev.id == BTN_DOWN) {
                adjustConfigItem(s_configCursor, -1);
                s_navDirty = true;
            } else if (isPress && ev.id == BTN_SEL) {
                Settings::requestSave();
                s_configEditing = false;
                s_navDirty = true;
            }
        }
    }
}

// Vẽ logo đại dương cầm 1-bit từ mảng bitmap (ui/piano_logo.h) nằm trong thẻ trắng bo góc khử răng cưa.
static void drawPianoLogo(int16_t cx, int16_t y0) {
    // Khối thẻ biểu tượng bo góc lớn (r = 20) tạo tương phản sắc nét trên cả hai chế độ Sáng/Tối
    const int16_t padX = 14, padY = 12;
    const int16_t cw = (int16_t)PIANO_LOGO_W + padX * 2;
    const int16_t ch = (int16_t)PIANO_LOGO_H + padY * 2;
    const int16_t x = cx - cw / 2;
    s_tft.fillSmoothRoundRect(x, y0, cw, ch, 20, C_BORDER_SUB, C_BG);
    s_tft.fillSmoothRoundRect(x + 1, y0 + 1, cw - 2, ch - 2, 19, C_KEY_WHITE, C_BORDER_SUB);
    s_tft.drawXBitmap(x + padX, y0 + padY, PIANO_LOGO_BITS,
                      PIANO_LOGO_W, PIANO_LOGO_H, TFT_BLACK);
}

// ============================================================================
// MÀN HÌNH CHỜ SLEEP TIẾT KIỆM ĐIỆN (LOGO ĐẠI DƯƠNG CẦM + ĐỒNG HỒ LỚN)
// ============================================================================
// Cập nhật riêng vùng đồng hồ HH:MM (140x48 px) mỗi giây không nhấp nháy thông qua sprite dùng chung.
static void drawSleepClockRegion(const RtcDateTime& dt) {
    const uint16_t bgCol = TFT_BLACK;
    const uint16_t digitCol = rgb565(245, 247, 252);
    const uint16_t colonCol = ((dt.second % 2U) == 0U)
                            ? rgb565(10, 132, 255)   // Xanh dương nổi bật theo nhịp giây chẵn
                            : rgb565(28, 44, 72);    // Xanh trầm mờ nhẹ theo nhịp giây lẻ

    const int16_t rx = 172, ry = 66, rw = 140, rh = 48;
    s_bodySpr.fillRect(0, 0, rw, rh, bgCol);

    char hhBuf[4], mmBuf[4];
    snprintf(hhBuf, sizeof(hhBuf), "%02u", (unsigned)dt.hour);
    snprintf(mmBuf, sizeof(mmBuf), "%02u", (unsigned)dt.minute);

    s_bodySpr.setFreeFont(&FreeSansBold24pt7b);
    s_bodySpr.setTextDatum(MR_DATUM);
    s_bodySpr.setTextColor(digitCol, bgCol);
    s_bodySpr.drawString(hhBuf, 62, 25);

    s_bodySpr.setTextDatum(MC_DATUM);
    s_bodySpr.setTextColor(colonCol, bgCol);
    s_bodySpr.drawString(":", 70, 22);

    s_bodySpr.setTextDatum(ML_DATUM);
    s_bodySpr.setTextColor(digitCol, bgCol);
    s_bodySpr.drawString(mmBuf, 78, 25);
    s_bodySpr.setTextFont(1);

    pushSpriteRectFast(rx, ry, 0, 0, rw, rh);
}

// Cập nhật vùng ngày tháng và huy hiệu nguồn Pin/USB (140x54 px) khi sang ngày mới hoặc đổi trạng thái nguồn.
static void drawSleepMetaRegion(const RtcDateTime& dt, const PowerStatus& pwr) {
    static const char* const DOW_NAMES[7] = {"Sun", "Mon", "Tue", "Wed", "Thu", "Fri", "Sat"};
    static const char* const MON_NAMES[12] = {
        "Jan", "Feb", "Mar", "Apr", "May", "Jun",
        "Jul", "Aug", "Sep", "Oct", "Nov", "Dec"
    };

    const uint16_t bgCol = TFT_BLACK;
    const uint16_t dateCol = rgb565(174, 178, 188);
    const uint16_t pillBg = rgb565(24, 24, 28);
    const uint16_t pillBd = rgb565(56, 56, 64);

    const int16_t rx = 172, ry = 122, rw = 140, rh = 54;
    s_bodySpr.fillRect(0, 0, rw, rh, bgCol);

    // 1. Thứ & ngày tháng (VD: "Sun, 27 Dec")
    const char* dow = (dt.dayOfWeek >= 1 && dt.dayOfWeek <= 7) ? DOW_NAMES[dt.dayOfWeek - 1] : "---";
    const char* mon = (dt.month >= 1 && dt.month <= 12) ? MON_NAMES[dt.month - 1] : "---";
    char dateBuf[24];
    snprintf(dateBuf, sizeof(dateBuf), "%s, %02u %s", dow, (unsigned)dt.day, mon);

    s_bodySpr.setTextFont(2);
    s_bodySpr.setTextDatum(MC_DATUM);
    s_bodySpr.setTextColor(dateCol, bgCol);
    s_bodySpr.drawString(dateBuf, rw / 2, 10);

    // 2. Pill trạng thái Pin / USB gọn gàng phía dưới ngày
    char pwrBuf[18];
    uint16_t pwrCol = rgb565(48, 209, 88); // Xanh lá báo mức pin tốt
    if (pwr.onAdapter) {
        if (pwr.batteryPresent) {
            snprintf(pwrBuf, sizeof(pwrBuf), "USB  %u%%", (unsigned)pwr.percent);
        } else {
            strlcpy(pwrBuf, "USB POWER", sizeof(pwrBuf));
        }
        pwrCol = rgb565(50, 173, 230); // Xanh ngọc báo đang cấp nguồn USB
    } else if (!pwr.batteryPresent) {
        strlcpy(pwrBuf, "STANDBY", sizeof(pwrBuf));
        pwrCol = dateCol;
    } else {
        snprintf(pwrBuf, sizeof(pwrBuf), "BAT  %u%%", (unsigned)pwr.percent);
        if (pwr.percent <= 20) pwrCol = rgb565(255, 69, 58);
        else if (pwr.percent <= 50) pwrCol = rgb565(255, 214, 10);
    }

    int16_t pw = (int16_t)(s_bodySpr.textWidth(pwrBuf, 1) + 22);
    if (pw > rw - 10) pw = rw - 10;
    int16_t px = (rw - pw) / 2;
    s_bodySpr.fillSmoothRoundRect(px, 28, pw, 20, 10, pillBd, bgCol);
    s_bodySpr.fillSmoothRoundRect(px + 1, 29, pw - 2, 18, 9, pillBg, pillBd);
    s_bodySpr.drawSpot((float)(px + 10), 38.0f, 2.5f, pwrCol, pillBg);
    s_bodySpr.setTextFont(1);
    s_bodySpr.setTextDatum(ML_DATUM);
    s_bodySpr.setTextColor(pwrCol, pillBg);
    s_bodySpr.drawString(pwrBuf, px + 17, 38);

    pushSpriteRectFast(rx, ry, 0, 0, rw, rh);
}

// Vẽ toàn màn hình chờ Sleep nền đen thuần: cột trái logo dương cầm, cột phải đồng hồ lớn & trạng thái nguồn.
static void drawSleepScreenFull(const RtcDateTime& dt, const PowerStatus& pwr) {
    const uint16_t bgCol = TFT_BLACK;
    const uint16_t logoCol = rgb565(226, 230, 238);
    const uint16_t titleCol = rgb565(128, 132, 144);
    const uint16_t divCol = rgb565(42, 42, 48);
    const uint16_t hintCol = rgb565(88, 90, 98);

    s_tft.fillScreen(bgCol);

    // Cột trái: Logo đại dương cầm sắc nét trực tiếp trên nền đen sâu (không chói mắt ban đêm)
    const int16_t logoX = 12;
    const int16_t logoY = 50;
    s_tft.drawXBitmap(logoX, logoY, PIANO_LOGO_BITS, PIANO_LOGO_W, PIANO_LOGO_H, logoCol);

    s_tft.setTextFont(2);
    s_tft.setTextDatum(MC_DATUM);
    s_tft.setTextColor(titleCol, bgCol);
    s_tft.drawString("PIANO S3", logoX + (int16_t)(PIANO_LOGO_W / 2U), 178);

    // Đường phân cách mảnh giữa Logo và Đồng hồ
    s_tft.drawFastVLine(166, 44, 144, divCol);

    // Cột phải: Đồng hồ lớn + Ngày tháng + Pin/USB
    drawSleepClockRegion(dt);
    drawSleepMetaRegion(dt, pwr);

    // Dòng gợi ý đánh thức nhẹ nhàng dưới đáy
    s_tft.setTextFont(1);
    s_tft.setTextDatum(MC_DATUM);
    s_tft.setTextColor(hintCol, bgCol);
    s_tft.drawString("Press any key to wake", SCREEN_W / 2, 222);
}

// Vẽ màn hình khởi động ban đầu kèm logo, tên sản phẩm và phiên bản firmware.
static void drawBootSplash() {
    s_tft.fillScreen(C_BG);
    drawPianoLogo(SCREEN_W / 2, 10);
    s_tft.setFreeFont(&FreeSansBold12pt7b);
    s_tft.setTextDatum(MC_DATUM);
    s_tft.setTextColor(C_TEXT, C_BG);
    s_tft.drawString("PIANO S3", SCREEN_W / 2, 158);
    s_tft.setTextFont(1);
    s_tft.setTextColor(C_MUTED, C_BG);
    char ver[32];
    snprintf(ver, sizeof(ver), "FW v%s  |  37-Key Digital Piano", FW_VERSION_STR);
    s_tft.drawString(ver, SCREEN_W / 2, 178);
}

} // namespace

// Khởi tạo màn hình TFT, hàng đợi nút nhấn, sprite dùng chung 320x54 và tick hook đo tải CPU hai nhân.
void UiManager::begin() {
    applyTheme();
    s_toggleSustAnim = Audio.sustain() ? 1.0f : 0.0f;
    s_toggleMetroAnim = Audio.metronome() ? 1.0f : 0.0f;
    s_toggleMuteAnim = Power.isUserMuted() ? 1.0f : 0.0f;
    s_toggleRecAnim = 0.0f;
    s_toggleThemeAnim = (Settings::uiTheme() != 0) ? 1.0f : 0.0f;
    s_toggleBleAnim = BleMidi.isEnabled() ? 1.0f : 0.0f;
    s_toggleNetAnim = NetOta.isEnabled() ? 1.0f : 0.0f;

    s_btnQueue = xQueueCreate(16, sizeof(InputEvent));
    if (s_btnQueue == NULL) ESP_LOGE(TAG, "Failed to create button queue");

    s_tft.init();
    // Chế độ ngang 320x240 (đổi sang 3 nếu màn hình bị xoay ngược 180 độ)
    s_tft.setRotation(1);
    s_tft.fillScreen(C_BG);

    drawBootSplash();
    Power.setBacklight(Settings::lcdBrightness());
    bootProgress(5, "Starting display...");

    uint32_t heapBeforeSprites = ESP.getFreeHeap();
    // 1 sprite 16-bit duy nhất (320x54 x 2B = 33.75 KiB) dùng chung cho TopBar và 4 dải Body
    createSpriteWithFallback(s_bodySpr, SCREEN_W, BODY_STRIP_H, "SharedStrip");
    uint32_t heapAfterSprites = ESP.getFreeHeap();
    ESP_LOGD(TAG, "Heap sprites: before=%lu B after=%lu B used=%lu B",
             (unsigned long)heapBeforeSprites, (unsigned long)heapAfterSprites,
             (unsigned long)(heapBeforeSprites >= heapAfterSprites
                                 ? heapBeforeSprites - heapAfterSprites : 0));

    s_monIdleTask[0] = xTaskGetIdleTaskHandleForCPU(0);
    s_monIdleTask[1] = xTaskGetIdleTaskHandleForCPU(1);
    s_monTickHookReady[0] = s_monIdleTask[0] != NULL &&
                            esp_register_freertos_tick_hook_for_cpu(monitorTickCore0, 0) == ESP_OK;
    s_monTickHookReady[1] = s_monIdleTask[1] != NULL &&
                            esp_register_freertos_tick_hook_for_cpu(monitorTickCore1, 1) == ESP_OK;
    if (!s_monTickHookReady[0] || !s_monTickHookReady[1]) {
        ESP_LOGW(TAG, "CPU monitor tick hook unavailable");
    }
}

// Cập nhật thanh tiến trình khởi động (0..100%) và dòng trạng thái tương ứng trên màn hình Boot Splash.
void UiManager::bootProgress(uint8_t pct, const char* msg) {
    if (pct > 100) {
        pct = 100;
    }
    // Thanh tiến độ mảnh bo tròn tối giản căn giữa phía dưới logo
    const int16_t bx = 54, by = 196, bw = SCREEN_W - 108, bh = 5;
    s_tft.fillSmoothRoundRect(bx, by, bw, bh, 2, C_SLIDER_TRACK, C_BG);
    int16_t fw = (int16_t)(((int32_t)bw * pct) / 100);
    if (fw >= 4) {
        s_tft.fillSmoothRoundRect(bx, by, fw, bh, 2, C_TEXT, C_SLIDER_TRACK);
    }

    s_tft.fillRect(0, 208, SCREEN_W, 20, C_BG);
    s_tft.setTextFont(1);
    s_tft.setTextDatum(MC_DATUM);
    s_tft.setTextColor(C_TEXT_DIM, C_BG);
    char buf[48];
    snprintf(buf, sizeof(buf), "%s  %u%%", (msg != NULL) ? msg : "", (unsigned)pct);
    s_tft.drawString(buf, SCREEN_W / 2, 218);
}

// Đẩy sự kiện nút điều hướng vào hàng đợi UI (non-blocking; gọi từ InputTask).
void UiManager::postButton(const InputEvent& ev) {
    if (s_btnQueue == NULL) {
        return;
    }
    xQueueSend(s_btnQueue, &ev, 0);
}

// Đăng ký banner thông báo trượt từ mép trên (thread-safe từ mọi task), kèm tùy chọn rung từ chối.
void UiManager::notify(const char* title, const char* msg, UiToastKind kind, bool rejectShake) {
    if (msg == nullptr || msg[0] == '\0') {
        return;
    }
    uint32_t now = millis();
    portENTER_CRITICAL(&s_toastMux);
    strlcpy(s_toastTitle, (title != nullptr && title[0] != '\0') ? title : "Notice", sizeof(s_toastTitle));
    strlcpy(s_toastMsg, msg, sizeof(s_toastMsg));
    s_toastKind = kind;
    s_toastStartMs = now;
    s_toastActive = true;
    s_toastDirty = true;
    if (rejectShake) {
        s_shakePending = true;
    }
    portEXIT_CRITICAL(&s_toastMux);
}

// Vòng lặp chính của UiTask (Core 1): xử lý nút nhấn, lưu NVS an toàn, đọc trạng thái toàn hệ thống,
// điều phối màn hình chờ Sleep 1 Hz, hiệu ứng chuyển trang 60 FPS và đường vẽ dirty-rect Free Play.
void UiManager::run() {
    uint32_t lastAppVer = 0;
    uint32_t lastPwrVer = 0;
    PlayMode lastMode = PlayMode::FreePlay;
    PlayMode lastBodyMode = PlayMode::FreePlay;
    uint8_t lastBodySong = 255;
    uint8_t lastVol = 255;
    uint8_t lastInst = 255;
    uint8_t lastTheme = 255;
    int8_t lastOct = 127;
    uint8_t lastRev = 255;
    uint8_t lastLcdBri = 255;
    uint8_t lastLedBri = 255;
    uint16_t lastTempo = 0;
    bool lastSust = false;
    bool lastMetro = false;
    bool lastUserMuted = false;
    bool lastNetEn = false;
    bool lastResetArmed = false;
    uint32_t lastBlinkStep = 0;
    uint8_t lastClockSec = 255;
    bool lastUsbMounted = false;
    bool lastShowWifi = false;
    uint8_t lastWifiBars = 255;
    bool lastBleOn = false;
    bool lastBleConn = false;
    bool lastTopProvOn = false;
    bool lastProvOn = false;
    uint32_t lastProvVer = 0;
    bool lastWifiConn = false;
    bool lastRecOn = false;
    bool lastPlayOn = false;
    uint32_t lastRecHalfSec = 0;
    bool lastOtaUpdating = false;
    uint8_t lastOtaPct = 255;
    uint8_t lastMenuCursor = 255;
    uint8_t lastCfgCursor = 255;
    bool lastCfgEditing = false;
    uint8_t lastMonScroll = 255;
    uint64_t lastFreeMidiLo = 0;
    uint64_t lastFreeMidiHi = 0;
    uint64_t lastVisualMask = 0;
    bool lastOutLow = false;
    bool lastOutHigh = false;
    uint32_t lastAppNoteSeq = 0;
    uint32_t lastPlayNoteSeq = 0;
    uint8_t lastFreeVoices = 0;
    bool prevLiveGlow = false;
    bool prevHarmonyHold = false;
    bool prevWrongFlash = false;
    bool wasSleeping = false;
    uint8_t lastSleepDay = 255;
    bool firstFrame = true;

    bool needBody = true;
    uint32_t lastBodyDrawMs = 0;
    uint32_t lastAnimMs = 0;

    TickType_t lastWake = xTaskGetTickCount();

    for (;;) {
        uint32_t now = millis();

        if (s_btnQueue != NULL) {
            InputEvent ev;
            while (xQueueReceive(s_btnQueue, &ev, 0) == pdTRUE) {
                handleButton(ev, now);
            }
        }

        // Bảo dưỡng ghi NVS an toàn trên Core 1 khi audio rảnh
        Settings::service(now, Audio.activeVoices() == 0);

        AppSnapshot app;
        App.getSnapshot(app);
        PowerStatus pwr = Power.status();
        uint32_t pwrVer = Power.version();
        uint8_t curVol = Settings::volume();
        uint8_t curInst = Settings::instrument();
        uint8_t curTheme = Settings::uiTheme();
        int8_t curOct = Settings::octaveShift();
        uint8_t curRev = Settings::reverbLevel();
        uint8_t curLcdBri = Settings::lcdBrightness();
        uint8_t curLedBri = Settings::ledBrightness();
        uint16_t curTempo = Settings::tempo();
        bool curSust = Audio.sustain();
        bool curMetro = Audio.metronome();
        bool curUserMuted = pwr.userMuted;
        bool themeChanged = (curTheme != lastTheme);
        if (themeChanged) {
            applyTheme();
            lastTheme = curTheme;
            s_screenFullDirty = true;
            s_freePlayFrameValid = false;
            needBody = true;
        }
        RtcDateTime dt;
        Rtc.getNow(dt);
        bool usbOn = Usb.isMounted();
        bool bleOn = BleMidi.isEnabled();
        bool bleConn = BleMidi.isConnected();
        BleProvStatus ps;
        BleProvision.getStatus(ps);
        bool provOn = ps.active;
        NetOtaStatus ns;
        NetOta.getStatus(ns);
        bool curNetEn = ns.enabled;
        MidiRecStatus rec;
        MidiRec.getStatus(rec);

        // Chế độ ngủ Sleep tiết kiệm điện: hiện toàn màn hình Logo Piano + Đồng hồ lớn (cập nhật 1 Hz siêu nhẹ)
        if (pwr.idle && !ns.otaUpdating) {
            if (!wasSleeping) {
                s_transMode = TransMode::None;
                s_transStep = 0;
                s_volOverlayActive = false;
                s_freePlayFrameValid = false;
                drawSleepScreenFull(dt, pwr);
                wasSleeping = true;
                lastClockSec = dt.second;
                lastSleepDay = dt.day;
                lastPwrVer = pwrVer;
            } else {
                if (dt.second != lastClockSec) {
                    drawSleepClockRegion(dt);
                    lastClockSec = dt.second;
                }
                if (dt.day != lastSleepDay || pwrVer != lastPwrVer) {
                    drawSleepMetaRegion(dt, pwr);
                    lastSleepDay = dt.day;
                    lastPwrVer = pwrVer;
                }
            }
            vTaskDelayUntil(&lastWake, pdMS_TO_TICKS(50));
            continue;
        } else if (wasSleeping) {
            // Vừa thức dậy từ Sleep -> vẽ lại toàn bộ TopBar và màn hình hiện tại ngay lập tức
            wasSleeping = false;
            s_screenFullDirty = true;
            s_freePlayFrameValid = false;
            firstFrame = true;
            needBody = true;
        }

        // Kiểm tra hết hạn xác nhận 2 bước Factory Reset trên màn hình About
        bool resetArmedNow = (s_aboutResetArmMs != 0UL && (uint32_t)(now - s_aboutResetArmMs) < RESET_ARM_MS);
        if (s_aboutResetArmMs != 0UL && !resetArmedNow) {
            s_aboutResetArmMs = 0;
        }
        if (resetArmedNow != lastResetArmed) {
            lastResetArmed = resetArmedNow;
            if (s_screen == Screen::About) {
                s_screenFullDirty = true;
                needBody = true;
            }
        }

        // Kiểm tra hết hạn overlay âm lượng & đồng bộ banner thông báo + hiệu ứng rung ngang từ chối
        if (s_volOverlayActive && (uint32_t)(now - s_volOverlayMs) >= 1500UL) {
            s_volOverlayActive = false;
            s_freePlayFrameValid = false;
            needBody = true;
        }

        bool toastActiveNow = false;
        uint32_t toastStartNow = 0;
        bool shakeReq = false;
        portENTER_CRITICAL(&s_toastMux);
        if (s_toastDirty) {
            s_toastDrawKind = s_toastKind;
            strlcpy(s_toastDrawTitle, s_toastTitle, sizeof(s_toastDrawTitle));
            strlcpy(s_toastDrawMsg, s_toastMsg, sizeof(s_toastDrawMsg));
            s_toastDirty = false;
            s_screenFullDirty = true;
            s_freePlayFrameValid = false;
            needBody = true;
        }
        toastActiveNow = s_toastActive;
        toastStartNow = s_toastStartMs;
        if (s_shakePending) {
            shakeReq = true;
            s_shakePending = false;
        }
        portEXIT_CRITICAL(&s_toastMux);

        if (shakeReq) {
            int16_t targetIdx = (s_screen == Screen::Config) ? (int16_t)s_configCursor
                              : ((s_screen == Screen::Menu) ? (int16_t)s_menuCursor : 0);
            triggerRejectShake(s_screen, targetIdx, now);
            needBody = true;
        }

        // Kiểm tra hết hạn nháy đỏ phím sai trên LCD (300 ms)
        bool wrongFlashNow = (app.lastWrongKey >= 0 && (uint32_t)(now - app.lastWrongMs) < 300UL);
        if (prevWrongFlash && !wrongFlashNow) {
            needBody = true;
        }
        prevWrongFlash = wrongFlashNow;

        uint32_t blinkStep = now / 500UL;
        bool blinkChanged = (pwr.lowBattery && blinkStep != lastBlinkStep);
        if (blinkChanged) {
            lastBlinkStep = blinkStep;
        }

        uint32_t recHalfSec = now / 500UL;
        bool recStateToggled = (rec.recording != lastRecOn) || (rec.playing != lastPlayOn);
        bool recChanged = recStateToggled || ((rec.recording || rec.playing) && recHalfSec != lastRecHalfSec);
        if (recChanged) {
            if (recStateToggled) {
                s_freePlayFrameValid = false;
            }
            lastRecOn = rec.recording;
            lastPlayOn = rec.playing;
            lastRecHalfSec = recHalfSec;
        }

        uint8_t wifiBars = wifiSignalBars(ns.wifiConnected, ns.rssi);
        bool showWifiTop = ns.wifiConnected || (ns.enabled && ns.ssid[0] != '\0');
        bool bleChanged = (bleOn != lastBleOn) || (bleConn != lastBleConn);
        bool provChanged = (provOn != lastProvOn) || (ps.version != lastProvVer) || (ns.wifiConnected != lastWifiConn);
        bool wifiTopChanged = (showWifiTop != lastShowWifi) || (wifiBars != lastWifiBars);
        bool clockChanged = (dt.second != lastClockSec);
        bool badgeChanged = (usbOn != lastUsbMounted) || wifiTopChanged || recChanged || bleChanged || (provOn != lastTopProvOn);

        bool needTop = firstFrame ||
                       themeChanged ||
                       (pwrVer != lastPwrVer) ||
                       (app.mode != lastMode) ||
                       (curVol != lastVol) ||
                       clockChanged ||
                       badgeChanged ||
                       blinkChanged;

        bool octChanged = (curOct != lastOct);
        bool revChanged = (curRev != lastRev);
        bool lcdBriChanged = (curLcdBri != lastLcdBri);
        bool ledBriChanged = (curLedBri != lastLedBri);
        bool tempoChanged = (curTempo != lastTempo);
        bool sustChanged = (curSust != lastSust);
        bool metroChanged = (curMetro != lastMetro);
        bool muteChanged = (curUserMuted != lastUserMuted);
        bool netEnChanged = (curNetEn != lastNetEn);

        if (octChanged || revChanged || lcdBriChanged || ledBriChanged || tempoChanged ||
            sustChanged || metroChanged || muteChanged || netEnChanged) {
            s_freePlayFrameValid = false;
            if (s_screen == Screen::Play || s_screen == Screen::Config || s_screen == Screen::About) {
                needBody = true;
            }
        }

        if ((recChanged || bleChanged) && (s_screen == Screen::Play || s_screen == Screen::Config)) {
            needBody = true;
        }
        if ((provChanged || netEnChanged) &&
            (s_screen == Screen::Config || s_screen == Screen::WifiProv || s_screen == Screen::About)) {
            needBody = true;
        }

        if (ns.otaUpdating != lastOtaUpdating || (ns.otaUpdating && ns.otaProgress != lastOtaPct)) {
            needBody = true;
        }
        uint32_t prevSampleMs = s_monLastMs;
        sampleMonitor(now, s_screen == Screen::Monitor && !ns.otaUpdating);
        if (s_screen == Screen::Monitor && !ns.otaUpdating &&
            prevSampleMs != 0 && s_monLastMs != prevSampleMs) {
            s_screenFullDirty = true;
            needBody = true;
        }

        if (s_navDirty || curVol != lastVol || curInst != lastInst) {
            s_freePlayFrameValid = false;
            if ((curVol != lastVol || curInst != lastInst) &&
                (s_screen == Screen::Play || s_screen == Screen::Config)) {
                needBody = true;
            }
            lastInst = curInst;
        }

        if (s_screen == Screen::Config && s_configEditing != lastCfgEditing) {
            s_screenFullDirty = true;
        }
        if (s_screen == Screen::Monitor && s_monTaskScroll != lastMonScroll) {
            s_screenFullDirty = true;
        }
        if (ns.otaUpdating != lastOtaUpdating) {
            s_screenFullDirty = true;
        }

        lastOct = curOct;
        lastRev = curRev;
        lastLcdBri = curLcdBri;
        lastLedBri = curLedBri;
        lastTempo = curTempo;
        lastSust = curSust;
        lastMetro = curMetro;
        lastUserMuted = curUserMuted;
        lastNetEn = curNetEn;

        bool freeLiveChanged = false;
        if (s_screen == Screen::Play && app.mode == PlayMode::FreePlay) {
            const uint64_t heldNow = app.heldMask | rec.playHeldMask;
            const uint64_t midiHeldLo = app.midiHeldLo | rec.playMidiLo;
            const uint64_t midiHeldHi = app.midiHeldHi | rec.playMidiHi;
            uint64_t hitMask = 0ULL;
            uint64_t hitMidiLo = 0ULL;
            uint64_t hitMidiHi = 0ULL;
            uint64_t appHitKey = 0ULL, appHitLo = 0ULL, appHitHi = 0ULL;
            if (App.consumeHits(appHitKey, appHitLo, appHitHi)) {
                hitMask |= appHitKey;
                hitMidiLo |= appHitLo;
                hitMidiHi |= appHitHi;
            }
            if (app.noteSeq != lastAppNoteSeq) {
                lastAppNoteSeq = app.noteSeq;
                hitMask |= app.lastHitMask;
                hitMidiLo |= app.midiLastLo;
                hitMidiHi |= app.midiLastHi;
            }
            uint64_t playHitKey = 0ULL, playHitLo = 0ULL, playHitHi = 0ULL;
            if (MidiRec.consumePlayHits(playHitKey, playHitLo, playHitHi)) {
                hitMask |= playHitKey;
                hitMidiLo |= playHitLo;
                hitMidiHi |= playHitHi;
            }
            if (rec.playNoteSeq != lastPlayNoteSeq) {
                lastPlayNoteSeq = rec.playNoteSeq;
                hitMask |= rec.playLastMask;
                hitMidiLo |= rec.playLastMidiLo;
                hitMidiHi |= rec.playLastMidiHi;
            }

            const uint64_t activeNow = heldNow | hitMask;
            if (activeNow != 0ULL) {
                for (uint8_t k = 0; k < NUM_PIANO_KEYS; ++k) {
                    if (activeNow & (1ULL << k)) {
                        s_keyPulseUntil[k] = now + FREE_KEY_PULSE_MS;
                    }
                }
            }

            uint64_t visualNow = heldNow;
            for (uint8_t k = 0; k < NUM_PIANO_KEYS; ++k) {
                if (s_keyPulseUntil[k] != 0UL) {
                    if ((int32_t)(s_keyPulseUntil[k] - now) > 0) {
                        visualNow |= (1ULL << k);
                    } else {
                        s_keyPulseUntil[k] = 0UL;
                    }
                }
            }
            s_freeVisualMask = visualNow;

            const uint64_t activeMidiLo = midiHeldLo | hitMidiLo;
            const uint64_t activeMidiHi = midiHeldHi | hitMidiHi;
            const int16_t winLo = (int16_t)MIDI_NOTE_BASE + (int16_t)curOct * 12;
            const int16_t winHi = winLo + (int16_t)NUM_PIANO_KEYS - 1;
            bool hitOutLow = false;
            bool hitOutHigh = false;
            if ((activeMidiLo | activeMidiHi) != 0ULL) {
                for (uint8_t n = 0; n < 64U && (activeMidiLo != 0ULL); ++n) {
                    if (activeMidiLo & (1ULL << n)) {
                        if ((int16_t)n < winLo) hitOutLow = true;
                        else if ((int16_t)n > winHi) hitOutHigh = true;
                    }
                }
                for (uint8_t n = 0; n < 64U && (activeMidiHi != 0ULL); ++n) {
                    if (activeMidiHi & (1ULL << n)) {
                        int16_t mn = (int16_t)(64U + n);
                        if (mn < winLo) hitOutLow = true;
                        else if (mn > winHi) hitOutHigh = true;
                    }
                }
            }
            if (hitOutLow) s_outLowUntilMs = now + FREE_KEY_PULSE_MS;
            if (hitOutHigh) s_outHighUntilMs = now + FREE_KEY_PULSE_MS;
            bool outLowNow = (s_outLowUntilMs != 0UL && (int32_t)(s_outLowUntilMs - now) > 0);
            bool outHighNow = (s_outHighUntilMs != 0UL && (int32_t)(s_outHighUntilMs - now) > 0);
            if (!outLowNow) s_outLowUntilMs = 0UL;
            if (!outHighNow) s_outHighUntilMs = 0UL;
            s_freeOutLow = outLowNow;
            s_freeOutHigh = outHighNow;
            if (outLowNow != lastOutLow || outHighNow != lastOutHigh) {
                lastOutLow = outLowNow;
                lastOutHigh = outHighNow;
                freeLiveChanged = true;
            }

            const uint8_t liveVoices = Audio.activeVoices();
            const bool hasActiveMidi = ((activeMidiLo | activeMidiHi) != 0ULL);
            if (hasActiveMidi) {
                s_lastHarmonyMs = now;
                bool useHeld = ((midiHeldLo | midiHeldHi) != 0ULL);
                uint64_t srcLo = useHeld ? midiHeldLo : hitMidiLo;
                uint64_t srcHi = useHeld ? midiHeldHi : hitMidiHi;
                if (srcLo != lastFreeMidiLo || srcHi != lastFreeMidiHi || (hitMidiLo | hitMidiHi) != 0ULL) {
                    formatLiveHarmony(srcLo, srcHi, s_lastHarmonyMain, sizeof(s_lastHarmonyMain),
                                      s_lastHarmonySub, sizeof(s_lastHarmonySub),
                                      s_lastHarmonyIsChord);
                    lastFreeMidiLo = srcLo;
                    lastFreeMidiHi = srcHi;
                    freeLiveChanged = true;
                }
            } else if ((lastFreeMidiLo | lastFreeMidiHi) != 0ULL) {
                lastFreeMidiLo = 0ULL;
                lastFreeMidiHi = 0ULL;
            }

            if (visualNow != lastVisualMask) {
                lastVisualMask = visualNow;
                freeLiveChanged = true;
            }
            if (liveVoices != lastFreeVoices) {
                lastFreeVoices = liveVoices;
                freeLiveChanged = true;
            }

            const bool liveGlowNow = (heldNow != 0ULL) || ((midiHeldLo | midiHeldHi) != 0ULL) ||
                                     (s_lastHarmonyMain[0] != '\0' &&
                                      (uint32_t)(now - s_lastHarmonyMs) < FREE_LIVE_DEBOUNCE_MS);
            s_freeLiveGlow = liveGlowNow;
            if (liveGlowNow != prevLiveGlow) {
                prevLiveGlow = liveGlowNow;
                freeLiveChanged = true;
            }

            const bool harmonyHoldNow = (s_lastHarmonyMain[0] != '\0' &&
                                         (uint32_t)(now - s_lastHarmonyMs) < FREE_HARMONY_HOLD_MS);
            if (prevHarmonyHold && !harmonyHoldNow) {
                s_lastHarmonyMain[0] = '\0';
                s_lastHarmonySub[0] = '\0';
                s_lastHarmonyIsChord = false;
                freeLiveChanged = true;
            }
            prevHarmonyHold = harmonyHoldNow;
        } else {
            uint64_t dropK = 0, dropLo = 0, dropHi = 0;
            App.consumeHits(dropK, dropLo, dropHi);
            MidiRec.consumePlayHits(dropK, dropLo, dropHi);
            lastFreeMidiLo = 0ULL;
            lastFreeMidiHi = 0ULL;
            lastVisualMask = 0ULL;
            lastOutLow = false;
            lastOutHigh = false;
            s_freeOutLow = false;
            s_freeOutHigh = false;
            s_outLowUntilMs = 0UL;
            s_outHighUntilMs = 0UL;
            lastFreeVoices = 0;
            lastAppNoteSeq = app.noteSeq;
            lastPlayNoteSeq = rec.playNoteSeq;
            s_freeVisualMask = 0ULL;
            s_freeLiveGlow = false;
            prevLiveGlow = false;
            prevHarmonyHold = false;
            memset(s_keyPulseUntil, 0, sizeof(s_keyPulseUntil));
        }

        bool appAffectsBody = (s_screen == Screen::Play &&
                               (app.mode != lastBodyMode ||
                                freeLiveChanged ||
                                (app.mode != PlayMode::FreePlay && app.version != lastAppVer))) ||
                              (s_screen == Screen::Menu &&
                               (app.mode != lastBodyMode || app.song != lastBodySong));
        if (firstFrame || appAffectsBody || s_navDirty) {
            needBody = true;
            s_navDirty = false;
        }

        // Cập nhật hiệu ứng chuyển trang trượt dọc (Control Center kéo xuống / Menu kéo lên)
        bool animActive = false;
        if (ns.otaUpdating) {
            s_transMode = TransMode::None;
            s_transStep = 0;
        } else if (s_transMode != TransMode::None) {
            animActive = true;
            needBody = true;
        }

        // Cập nhật animation banner thông báo trượt từ mép trên & hiệu ứng rung ngang từ chối
        if (toastActiveNow) {
            uint32_t el = (uint32_t)(now - toastStartNow);
            if (el >= TOAST_DUR_MS) {
                portENTER_CRITICAL(&s_toastMux);
                if (s_toastStartMs == toastStartNow) {
                    s_toastActive = false;
                }
                portEXIT_CRITICAL(&s_toastMux);
                s_toastVisible = false;
                s_toastY = -46;
                s_screenFullDirty = true;
                s_freePlayFrameValid = false;
                needBody = true;
            } else if (el < TOAST_IN_MS) {
                float u = 1.0f - (float)el / (float)TOAST_IN_MS;
                s_toastY = (int16_t)(6.0f - 52.0f * u * u + 0.5f);
                s_toastVisible = true;
                animActive = true;
                s_screenFullDirty = true;
                needBody = true;
            } else if (el > (TOAST_DUR_MS - TOAST_OUT_MS)) {
                float u = (float)(el - (TOAST_DUR_MS - TOAST_OUT_MS)) / (float)TOAST_OUT_MS;
                s_toastY = (int16_t)(6.0f - 52.0f * u * u + 0.5f);
                s_toastVisible = true;
                animActive = true;
                s_screenFullDirty = true;
                needBody = true;
            } else {
                if (s_toastY != 6 || !s_toastVisible) {
                    s_toastY = 6;
                    s_toastVisible = true;
                    s_screenFullDirty = true;
                    needBody = true;
                }
            }
        } else if (s_toastVisible) {
            s_toastVisible = false;
            s_toastY = -46;
            s_screenFullDirty = true;
            s_freePlayFrameValid = false;
            needBody = true;
        }

        if (s_shakeActive) {
            uint32_t el = (uint32_t)(now - s_shakeStartMs);
            if (el >= SHAKE_DUR_MS || s_screen != s_shakeScreen || ns.otaUpdating) {
                s_shakeActive = false;
                s_shakeOffsetX = 0;
                s_screenFullDirty = true;
                s_freePlayFrameValid = false;
                needBody = true;
            } else {
                float p = (float)el / (float)SHAKE_DUR_MS;
                s_shakeOffsetX = (int16_t)lroundf(sinf(p * 4.0f * 3.14159265f) * 8.0f * (1.0f - p));
                animActive = true;
                needBody = true;
            }
        }

        bool scrollPending = false;
        if (!ns.otaUpdating) {
            if (s_screen == Screen::Menu) {
                scrollPending = (fabsf((float)s_menuScroll * (float)MENU_ROW_H - s_menuScrollPx) > 0.5f);
            } else if (s_screen == Screen::Config) {
                scrollPending = (fabsf((float)s_configScroll * (float)CONFIG_ROW_H - s_configScrollPx) > 0.5f) ||
                                (fabsf((curSust ? 1.0f : 0.0f) - s_toggleSustAnim) > 0.02f) ||
                                (fabsf((curMetro ? 1.0f : 0.0f) - s_toggleMetroAnim) > 0.02f) ||
                                (fabsf((curUserMuted ? 1.0f : 0.0f) - s_toggleMuteAnim) > 0.02f) ||
                                (fabsf((rec.recording ? 1.0f : 0.0f) - s_toggleRecAnim) > 0.02f) ||
                                (fabsf((curTheme != 0 ? 1.0f : 0.0f) - s_toggleThemeAnim) > 0.02f) ||
                                (fabsf((bleOn ? 1.0f : 0.0f) - s_toggleBleAnim) > 0.02f) ||
                                (fabsf((curNetEn ? 1.0f : 0.0f) - s_toggleNetAnim) > 0.02f);
            } else if (s_screen == Screen::Monitor) {
                scrollPending = (fabsf((float)s_monTaskScroll * (float)MON_ROW_H - s_monScrollPx) > 0.5f);
            }
        }
        if (scrollPending) {
            animActive = true;
            needBody = true;
        } else {
            lastAnimMs = 0;
        }

        if (needTop) {
            drawTopBar(app, pwr, curVol, dt, usbOn, ns, rec.recording, rec.playing, bleOn, bleConn, provOn, now);
            lastPwrVer = pwrVer;
            lastMode = app.mode;
            lastVol = curVol;
            lastClockSec = dt.second;
            lastUsbMounted = usbOn;
            lastShowWifi = showWifiTop;
            lastWifiBars = wifiBars;
            lastBleOn = bleOn;
            lastBleConn = bleConn;
            lastTopProvOn = provOn;
        }

        // Cả Free Play dirty-rect lẫn chuyển trang dọc 27 px/bước đều chạy mượt 60 FPS (16 ms/khung)!
        const bool transRunning = (s_transMode != TransMode::None);
        const bool fastFreePlay = (s_screen == Screen::Play && app.mode == PlayMode::FreePlay &&
                                   s_freePlayFrameValid && !s_screenFullDirty && !s_toastVisible &&
                                   !s_shakeActive && !transRunning);
        uint32_t minFrameMs = (transRunning && s_transStep == 0) ? 0UL
                            : ((transRunning || fastFreePlay) ? 16UL
                            : (animActive ? 20UL : UI_FRAME_MIN_MS));
        if (needBody && (firstFrame || (uint32_t)(now - lastBodyDrawMs) >= minFrameMs)) {
            bool menuScrolling = false;
            bool cfgScrolling = false;
            if (scrollPending) {
                float animDt = (lastAnimMs == 0) ? 28.0f : (float)(uint32_t)(now - lastAnimMs);
                if (animDt < 8.0f) animDt = 8.0f;
                if (animDt > 80.0f) animDt = 80.0f;
                lastAnimMs = now;
                if (s_screen == Screen::Menu) {
                    menuScrolling = stepEase(s_menuScrollPx, (float)s_menuScroll * (float)MENU_ROW_H, animDt, 22.0f, 1.5f);
                } else if (s_screen == Screen::Config) {
                    cfgScrolling = stepEase(s_configScrollPx, (float)s_configScroll * (float)CONFIG_ROW_H, animDt, 22.0f, 1.5f);
                    stepEase(s_toggleSustAnim, curSust ? 1.0f : 0.0f, animDt, 24.0f, 0.04f);
                    stepEase(s_toggleMetroAnim, curMetro ? 1.0f : 0.0f, animDt, 24.0f, 0.04f);
                    stepEase(s_toggleMuteAnim, curUserMuted ? 1.0f : 0.0f, animDt, 24.0f, 0.04f);
                    stepEase(s_toggleRecAnim, rec.recording ? 1.0f : 0.0f, animDt, 24.0f, 0.04f);
                    stepEase(s_toggleThemeAnim, (curTheme != 0) ? 1.0f : 0.0f, animDt, 24.0f, 0.04f);
                    stepEase(s_toggleBleAnim, bleOn ? 1.0f : 0.0f, animDt, 24.0f, 0.04f);
                    stepEase(s_toggleNetAnim, curNetEn ? 1.0f : 0.0f, animDt, 24.0f, 0.04f);
                } else if (s_screen == Screen::Monitor) {
                    stepEase(s_monScrollPx, (float)s_monTaskScroll * (float)MON_ROW_H, animDt, 22.0f, 1.5f);
                }
            }
            if (ns.otaUpdating || s_screen != Screen::Play || transRunning) {
                s_freePlayFrameValid = false;
            }
            bool partialOnly = (!firstFrame && !s_screenFullDirty && !transRunning);
            if (ns.otaUpdating) {
                drawOtaScreen(ns);
            } else if (s_screen == Screen::Play) {
                drawPlayScreen(app, rec, now, partialOnly);
            } else if (s_screen == Screen::Menu) {
                bool fullMenuList = menuScrolling || recChanged || (app.mode != lastBodyMode) || (app.song != lastBodySong);
                drawMenuScreen(app, rec, partialOnly, lastMenuCursor, fullMenuList);
            } else if (s_screen == Screen::Monitor) {
                drawMonitorScreen(partialOnly);
            } else if (s_screen == Screen::WifiProv) {
                drawWifiProvScreen(ps, ns);
            } else if (s_screen == Screen::About) {
                drawAboutScreen(ns, now);
            } else {
                bool fullCfgList = cfgScrolling || recChanged || bleChanged || provChanged ||
                                   netEnChanged || sustChanged || metroChanged || muteChanged || scrollPending;
                drawConfigScreen(pwr, rec, ns, partialOnly, lastCfgCursor, fullCfgList);
            }
            if (s_transMode != TransMode::None) {
                s_transStep++;
                if (s_transStep >= TRANS_STEPS) {
                    s_transMode = TransMode::None;
                    s_transStep = 0;
                    s_screenFullDirty = false;
                    needBody = false;
                } else {
                    needBody = true; // Tiếp tục bước kéo tiếp theo ngay lập tức
                }
            } else {
                s_screenFullDirty = false;
                needBody = false;
            }
            lastBodyDrawMs = now;
            lastAppVer = app.version;
            lastBodyMode = app.mode;
            lastBodySong = app.song;
            lastOtaUpdating = ns.otaUpdating;
            lastOtaPct = ns.otaProgress;
            lastProvOn = provOn;
            lastProvVer = ps.version;
            lastWifiConn = ns.wifiConnected;
            lastMenuCursor = s_menuCursor;
            lastCfgCursor = s_configCursor;
            lastCfgEditing = s_configEditing;
            lastMonScroll = s_monTaskScroll;
            firstFrame = false;
            // Đồng bộ lại nhịp wake sau khi vẽ nặng để tránh lệch pha & giữ đều >= 30 FPS
            lastWake = xTaskGetTickCount();
        }

        if (animActive) {
            vTaskDelay(pdMS_TO_TICKS(1));
            lastWake = xTaskGetTickCount();
        } else {
            vTaskDelayUntil(&lastWake, pdMS_TO_TICKS(UI_TASK_PERIOD_MS));
        }
    }
}
