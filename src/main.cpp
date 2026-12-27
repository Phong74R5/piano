/**
 * @file main.cpp
 * @brief Điểm vào chính (entry point) của firmware Đàn Piano Số ESP32-S3.
 *
 * Vai trò chính:
 * - Điều phối trình tự khởi động phần cứng (boot sequence), bảo vệ nguồn giữ
 *   (soft-power latch) và tắt tiếng ampli chống bụp loa ngay từ những dòng đầu.
 * - Khởi tạo toàn bộ phân hệ: cấu hình NVS, quản lý nguồn, LCD, RTC, thẻ nhớ SD,
 *   bộ ghi MIDI, mạng/OTA, BLE-MIDI, USB-MIDI/CDC, Audio Engine, LED phím và ma trận phím.
 * - Khởi chạy kiến trúc đa nhiệm FreeRTOS trên 2 nhân ESP32-S3:
 *   + Core 0: AudioTask (tạo trong Audio.begin(), ưu tiên 18 — thấp hơn Bluedroid 19-20)
 *             phụ trách tổng hợp âm thanh thời gian thực và cấp dữ liệu I2S DMA.
 *   + Core 1: InputTask (prio 5), UsbTask (prio 4), LedTask (prio 3), UiTask (prio 2),
 *             PowerTask (prio 1) và NetTask (prio 1, chỉ chạy khi bật mạng).
 *
 * Mô hình đồng bộ / Thread-safety:
 * - Callback onInputEvent() luôn chạy đồng bộ trong ngữ cảnh InputTask nên biến
 *   s_consumedBtnMask chỉ có một luồng truy cập duy nhất, không cần khóa mutex.
 * - Giao tiếp liên task dùng các hàng đợi không chặn (Ui.postButton, App.postCommand)
 *   hoặc hàm thread-safe của từng phân hệ (Power, Audio, Leds, Settings).
 */

#include <Arduino.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

#include "app/app_controller.h"
#include "audio/audio_engine.h"
#include "core/app_log.h"
#include "core/config.h"
#include "drivers/key_matrix.h"
#include "drivers/led_controller.h"
#include "network/ble_midi.h"
#include "network/ble_provisioning.h"
#include "network/net_ota_manager.h"
#include "drivers/power_manager.h"
#include "drivers/rtc_manager.h"
#include "storage/midi_recorder.h"
#include "storage/sd_storage.h"
#include "core/settings.h"
#include "ui/ui_manager.h"
#include "usb/usb_manager.h"

namespace {

// ============================================================================
// TRẠNG THÁI CỤC BỘ & CALLBACK ĐẦU VÀO (CHỈ CHẠY TRONG INPUT TASK - CORE 1)
// ============================================================================

static const char* const TAG = "Main";

/**
 * Bitmask 8-bit ghi dấu các nút UI (bit 0..BTN_COUNT-1) đã bị "nuốt" (consumed)
 * khi người dùng nhấn để đánh thức hệ thống từ trạng thái nghỉ (Idle/Sleep).
 * Mục đích: ngăn thao tác đánh thức màn hình vô tình kích hoạt hành động UI,
 * đồng thời chặn cả các sự kiện ButtonRepeat/ButtonRelease đi kèm cho đến khi nhả nút.
 */
static uint8_t s_consumedBtnMask = 0;

/**
 * @brief Callback xử lý mọi sự kiện phím đàn và nút điều khiển từ KeyMatrix.
 *
 * Chạy đồng bộ trong InputTask (Core 1) mỗi khi Matrix.scan() phát hiện thay đổi.
 * - Phím đàn (KeyDown/KeyUp): luôn đánh thức hệ thống và chuyển thẳng cho AppController
 *   để phát âm thanh tức thì, không bị nuốt khi vừa thức dậy.
 * - Nút UI (ButtonPress/Repeat/Release): nếu nhấn nút làm hệ thống thức dậy từ Sleep
 *   (woke == true), sự kiện nhấn đó bị nuốt cùng các repeat/release tiếp theo của cùng lần giữ.
 *
 * @param ev Sự kiện đầu vào đã qua chống dội (debounce) từ KeyMatrix.
 */
static void onInputEvent(const InputEvent& ev) {
    bool woke = false;
    // Chỉ cạnh nhấn mới (KeyDown/ButtonPress) mới ghi nhận hoạt động để đặt lại bộ đếm Idle/đánh thức
    if (ev.type == InputType::KeyDown || ev.type == InputType::ButtonPress) {
        woke = Power.notifyActivity();
    }

    if (ev.type == InputType::KeyDown || ev.type == InputType::KeyUp) {
        // Phím đàn luôn được phát âm thanh ngay cả khi vừa đánh thức từ chế độ nghỉ
        App.onInput(ev);
        return;
    }

    // Lọc bảo vệ chỉ số nút UI trước khi dịch bit
    if (ev.id >= BTN_COUNT) {
        return;
    }
    uint8_t bit = (uint8_t)(1U << ev.id);

    if (ev.type == InputType::ButtonPress) {
        if (woke) {
            // Nuốt sự kiện nhấn nút đầu tiên dùng để đánh thức màn hình/loa
            s_consumedBtnMask |= bit;
            return;
        }
        s_consumedBtnMask &= (uint8_t)(~bit);
        Ui.postButton(ev);
    } else if (ev.type == InputType::ButtonRepeat) {
        // Chỉ gửi sự kiện tự động lặp nếu lần nhấn ban đầu không phải để đánh thức
        if ((s_consumedBtnMask & bit) == 0) {
            Ui.postButton(ev);
        }
    } else if (ev.type == InputType::ButtonRelease) {
        if (s_consumedBtnMask & bit) {
            // Kết thúc chu kỳ nuốt nút khi người dùng nhả tay
            s_consumedBtnMask &= (uint8_t)(~bit);
            return;
        }
        Ui.postButton(ev);
    }
}

// ============================================================================
// CÁC FREERTOS TASK CHUYÊN BIỆT (CHẠY TRÊN CORE 1)
// ============================================================================

/**
 * @brief Task xử lý đầu vào, nhịp ứng dụng và bộ ghi MIDI (Core 1, ưu tiên 5).
 *
 * Cơ chế điều tiết nhịp theo trạng thái nguồn (Sleep throttling):
 * - Chế độ hoạt động (Active): thức dậy mỗi INPUT_MIDI_TICK_MS (2 ms) để xả hàng đợi
 *   lệnh MIDI/UI với độ trễ thấp và giữ nhịp Demo chính xác, nhưng chỉ quét ma trận
 *   phím qua I2C0 mỗi SCAN_PERIOD_MS (10 ms) nhằm tránh chiếm dụng bus I2C quá mức.
 * - Chế độ nghỉ (Idle/Sleep, CPU hạ về 80 MHz): giãn chu kỳ vòng lặp lên 10 ms và
 *   giãn chu kỳ quét ma trận phím lên 30 ms để giảm tiêu thụ điện, nhưng vẫn đủ nhạy
 *   để đánh thức ngay khi người dùng chạm phím hoặc nút bấm.
 */
static void inputTask(void* arg) {
    (void)arg;
    TickType_t lastWake = xTaskGetTickCount();
    uint32_t lastScanMs = 0;
    for (;;) {
        bool sleeping = Power.isIdle();
        vTaskDelayUntil(&lastWake, pdMS_TO_TICKS(sleeping ? 10 : INPUT_MIDI_TICK_MS));
        uint32_t now = millis();
        uint32_t scanPeriod = sleeping ? 30UL : (uint32_t)SCAN_PERIOD_MS;
        // Dùng phép trừ unsigned (now - lastScanMs) an toàn khi millis() tràn 32-bit
        if (lastScanMs == 0 || (uint32_t)(now - lastScanMs) >= scanPeriod) {
            Matrix.scan(now);
            lastScanMs = now;
        }
        App.tick(now);
        MidiRec.tick(now);
    }
}

/**
 * @brief Task cập nhật hiệu ứng dải 37 LED phím WS2812D (Core 1, ưu tiên 3).
 *
 * Chạy ở tốc độ khung hình chuẩn mỗi LED_FRAME_MS (20 ms ~ 50 FPS) khi hoạt động,
 * và tự động hạ xuống mỗi 100 ms (10 FPS) khi hệ thống ở chế độ nghỉ (Idle/Sleep)
 * để tiết kiệm điện năng và giảm tải CPU.
 */
static void ledTask(void* arg) {
    (void)arg;
    TickType_t lastWake = xTaskGetTickCount();
    for (;;) {
        Leds.update(millis());
        vTaskDelayUntil(&lastWake, pdMS_TO_TICKS(Power.isIdle() ? 100 : LED_FRAME_MS));
    }
}

/**
 * @brief Task giám sát nguồn điện, pin Li-Ion và đồng hồ thời gian thực (Core 1, ưu tiên 1).
 *
 * Chạy định kỳ mỗi POWER_TASK_PERIOD_MS (100 ms):
 * - Power.update(now): đọc ADC pin, kiểm tra VBUS USB-C, quản lý chuyển đổi Active/Sleep
 *   và hẹn giờ tự ngắt nguồn (auto power-off) khi ngủ lâu trên pin.
 * - Rtc.update(now): duy trì đồng bộ thời gian hệ thống với RTC DS1307 trên bus I2C0.
 */
static void powerTask(void* arg) {
    (void)arg;
    TickType_t lastWake = xTaskGetTickCount();
    for (;;) {
        uint32_t now = millis();
        Power.update(now);
        Rtc.update(now);
        vTaskDelayUntil(&lastWake, pdMS_TO_TICKS(POWER_TASK_PERIOD_MS));
    }
}

/**
 * @brief Task quản lý giao diện đồ họa LCD ILI9341 và hàng đợi nút bấm (Core 1, ưu tiên 2).
 *
 * Trao quyền điều khiển cho vòng lặp vô hạn Ui.run(); gọi vTaskDelete(NULL) phòng hờ
 * nếu vòng lặp UI kết thúc để không trả về khỏi hàm entry của FreeRTOS task.
 */
static void uiTask(void* arg) {
    (void)arg;
    Ui.run();
    vTaskDelete(NULL);
}

} // namespace

// ============================================================================
// KHỞI ĐỘNG HỆ THỐNG (ARDUINO SETUP / LOOP)
// ============================================================================

/**
 * @brief Trình tự khởi động toàn bộ phần cứng, cấu hình và các FreeRTOS task.
 *
 * Thứ tự khởi tạo được thiết kế có chủ đích:
 * 1. Chốt nguồn giữ (PWR_HOLD_PIN) & tắt tiếng ampli (AMP_MUTE_PIN) ngay tức thì.
 * 2. Nạp cấu hình NVS và bật LCD sớm để hiển thị thanh tiến trình boot.
 * 3. Khởi tạo ngoại vi theo nhóm: RTC/SD/MidiRec -> Mạng/BLE -> USB -> Audio -> LED -> Bàn phím.
 * 4. Tạo các FreeRTOS task chuyên biệt rồi mới mở tiếng ampli sau khi I2S DMA ổn định.
 */
void setup() {
    // 1. Giữ nguồn soft-power latch HIGH ngay lập tức (tránh sập nguồn khi người dùng nhả nút PWR)
    //    và kéo AMP_MUTE_PIN xuống LOW để tắt tiếng ampli Class-D PAM8406DR chống bụp loa lúc boot
    pinMode(PWR_HOLD_PIN, OUTPUT);
    digitalWrite(PWR_HOLD_PIN, HIGH);
    pinMode(AMP_MUTE_PIN, OUTPUT);
    digitalWrite(AMP_MUTE_PIN, LOW);

    // 2. Khởi tạo UART debug và cấu hình bộ lọc log ứng dụng tách riêng khỏi Arduino core
    Serial.begin(115200);
    AppLog::begin();
    ESP_LOGI(TAG, "=== ESP32-S3 DIGITAL PIANO (FW v%s) ===", FW_VERSION_STR);
    ESP_LOGI(TAG, "Flash: %u bytes | PSRAM found: %s | PSRAM size: %u bytes",
             (unsigned)ESP.getFlashChipSize(),
             psramFound() ? "YES" : "NO",
             (unsigned)ESP.getPsramSize());

    // 3. Nạp tham số người dùng từ NVS và khởi tạo bộ giám sát nguồn/pin
    Settings::begin();
    Power.begin();

    // 4. Bật LCD sớm để hiển thị màn hình boot (logo + thanh tiến trình) trong lúc khởi tạo phần còn lại
    Ui.begin();
    Ui.bootProgress(15, "RTC clock...");
    Rtc.begin();
    SdCard.begin();
    MidiRec.begin();

    // 5. Khởi tạo tầng kết nối không dây & USB (mạng và BLE mặc định tắt RF để tiết kiệm RAM/pin)
    Ui.bootProgress(30, "Network and OTA...");
    NetOta.begin(); // Xác nhận OTA rollback health & đọc cấu hình NVS (mặc định tắt RF, chờ kích hoạt)
    BleProvision.beginIfNeeded(); // Chuẩn bị định danh cấp phát Wi-Fi qua BLE (chỉ bật khi chọn Settings -> WiFi Prov hoặc CLI 'PROV ON')
    BleMidi.begin(); // BLE-MIDI mặc định TẮT lúc boot để tiết kiệm ~55 KiB RAM; bật trong Settings hoặc CLI 'BLE ON'
    Ui.bootProgress(45, "USB MIDI...");
    Usb.begin();    // Khởi tạo thiết bị ghép Composite USB-MIDI + USB-CDC CLI trên GPIO19/20

    // 6. Khởi tạo Audio Engine (I2S DMA + AudioTask trên Core 0) và áp dụng toàn bộ thông số từ NVS
    Ui.bootProgress(60, "Audio...");
    if (!Audio.begin()) {
        ESP_LOGE(TAG, "Audio Engine initialization failed");
    }
    Audio.setVolume(Settings::volume());
    Audio.setInstrument(Settings::instrument());
    Audio.setOctaveShift(Settings::octaveShift());
    Audio.setReverbLevel(Settings::reverbLevel());
    Audio.setMetronomeBpm(Settings::tempo());

    // 7. Khởi tạo dải 37 LED phím WS2812D với độ sáng đã lưu
    Ui.bootProgress(75, "Key LEDs...");
    Leds.begin();
    Leds.setBrightness(Settings::ledBrightness());

    // 8. Khởi tạo bộ điều khiển ứng dụng và ma trận phím PCF8575 + nút GPIO2
    Ui.bootProgress(90, "Keyboard...");
    // Chế độ DEMO không tự phát khi khởi động: AppController đặt DEMO ở trạng thái "SAN SANG"
    App.begin((PlayMode)Settings::mode(), Settings::song());
    Matrix.begin(onInputEvent);
    Ui.bootProgress(100, "Ready");
    vTaskDelay(pdMS_TO_TICKS(400)); // Giữ màn hình boot thoáng qua để người dùng kịp quan sát

    // 9. Khởi tạo các FreeRTOS task trên Core 1 (AudioTask đã chạy độc lập trên Core 0)
    if (xTaskCreatePinnedToCore(inputTask, "InputTask", INPUT_TASK_STACK, NULL, INPUT_TASK_PRIO, NULL, INPUT_TASK_CORE) != pdPASS)
        ESP_LOGE(TAG, "Failed to create InputTask");
    if (xTaskCreatePinnedToCore(ledTask, "LedTask", LED_TASK_STACK, NULL, LED_TASK_PRIO, NULL, LED_TASK_CORE) != pdPASS)
        ESP_LOGE(TAG, "Failed to create LedTask");
    if (xTaskCreatePinnedToCore(uiTask, "UiTask", UI_TASK_STACK, NULL, UI_TASK_PRIO, NULL, UI_TASK_CORE) != pdPASS)
        ESP_LOGE(TAG, "Failed to create UiTask");
    if (xTaskCreatePinnedToCore(powerTask, "PowerTask", POWER_TASK_STACK, NULL, POWER_TASK_PRIO, NULL, POWER_TASK_CORE) != pdPASS)
        ESP_LOGE(TAG, "Failed to create PowerTask");
    Usb.startTask();
    NetOta.startTaskIfEnabled();

    // 10. Trình tự mở loa chống bụp (anti-pop): chờ I2S DMA chạy ổn định (timeout tối đa 1000 ms),
    //     sau đó giữ trễ thêm AMP_UNMUTE_DELAY_MS (500 ms) cho ngõ ra DAC ổn định DC rồi mới mở ampli
    uint32_t waitStart = millis();
    while (!Audio.isRunning() && (uint32_t)(millis() - waitStart) < 1000UL) {
        vTaskDelay(pdMS_TO_TICKS(10));
    }
    vTaskDelay(pdMS_TO_TICKS(AMP_UNMUTE_DELAY_MS));
    Power.setAmpEnabled(true);
    ESP_LOGI(TAG, "System ready; Class-D amplifier enabled");
}

/**
 * @brief Vòng lặp Arduino mặc định — tự hủy ngay sau setup() để thu hồi RAM stack.
 */
void loop() {
    // Mọi xử lý đã chạy trong các FreeRTOS task chuyên biệt
    vTaskDelete(NULL);
}
