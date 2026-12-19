#include <Arduino.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

#include "app/app_controller.h"
#include "audio/audio_engine.h"
#include "core/config.h"
#include "drivers/key_matrix.h"
#include "drivers/led_controller.h"
#include "network/net_ota_manager.h"
#include "network/ble_provisioning.h"
#include "drivers/power_manager.h"
#include "drivers/rtc_manager.h"
#include "storage/sd_storage.h"
#include "core/settings.h"
#include "ui/ui_manager.h"
#include "usb/usb_manager.h"

namespace {

static uint8_t s_consumedBtnMask = 0;

static void onInputEvent(const InputEvent& ev) {
    bool woke = false;
    if (ev.type == InputType::KeyDown || ev.type == InputType::ButtonPress) {
        woke = Power.notifyActivity();
    }

    if (ev.type == InputType::KeyDown || ev.type == InputType::KeyUp) {
        // Phím đàn luôn được phát âm thanh ngay cả khi vừa đánh thức từ chế độ nghỉ
        App.onInput(ev);
        return;
    }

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
        if ((s_consumedBtnMask & bit) == 0) {
            Ui.postButton(ev);
        }
    } else if (ev.type == InputType::ButtonRelease) {
        if (s_consumedBtnMask & bit) {
            s_consumedBtnMask &= (uint8_t)(~bit);
            return;
        }
        Ui.postButton(ev);
    }
}

static void inputTask(void* arg) {
    (void)arg;
    TickType_t lastWake = xTaskGetTickCount();
    for (;;) {
        vTaskDelayUntil(&lastWake, pdMS_TO_TICKS(SCAN_PERIOD_MS));
        uint32_t now = millis();
        Matrix.scan(now);
        App.tick(now);
    }
}

static void ledTask(void* arg) {
    (void)arg;
    TickType_t lastWake = xTaskGetTickCount();
    for (;;) {
        Leds.update(millis());
        vTaskDelayUntil(&lastWake, pdMS_TO_TICKS(LED_FRAME_MS));
    }
}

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

static void uiTask(void* arg) {
    (void)arg;
    Ui.run();
    vTaskDelete(NULL);
}

} // namespace

void setup() {
    // Giữ nguồn soft-power latch HIGH và tắt tiếng Amp Class-D ngay dòng đầu tiên
    pinMode(PWR_HOLD_PIN, OUTPUT);
    digitalWrite(PWR_HOLD_PIN, HIGH);
    pinMode(AMP_MUTE_PIN, OUTPUT);
    digitalWrite(AMP_MUTE_PIN, LOW);

    Serial.begin(115200);
    Serial.printf("\n=== ESP32-S3 DIGITAL PIANO (FW v%s) ===\n", FW_VERSION_STR);
    Serial.printf("Flash: %u bytes | PSRAM found: %s | PSRAM size: %u bytes\n",
                  (unsigned)ESP.getFlashChipSize(),
                  psramFound() ? "YES" : "NO",
                  (unsigned)ESP.getPsramSize());

    Settings::begin();
    Power.begin();

    // Bật LCD sớm để hiển thị màn hình boot (logo + thanh loading) trong lúc khởi tạo
    Ui.begin();
    Ui.bootProgress(15, "RTC clock...");
    Rtc.begin();
    SdCard.begin();
    Ui.bootProgress(30, "Network and OTA...");
    NetOta.begin(); // Xác nhận OTA rollback health & đọc cấu hình NVS (mặc định Standby)
    BleProvision.beginIfNeeded();
    Ui.bootProgress(45, "USB MIDI...");
    Usb.begin();    // Khởi tạo Composite USB-MIDI + USB-CDC CLI trên GPIO19/20

    Ui.bootProgress(60, "Audio...");
    if (!Audio.begin()) {
        Serial.println("[Main] Warning: Audio Engine initialization failed");
    }
    Audio.setVolume(Settings::volume());

    Ui.bootProgress(75, "Key LEDs...");
    Leds.begin();
    Leds.setBrightness(Settings::ledBrightness());

    Ui.bootProgress(90, "Keyboard...");
    // DEMO không tự phát khi khởi động: AppController đặt DEMO ở trạng thái "SAN SANG"
    App.begin((PlayMode)Settings::mode(), Settings::song());
    Matrix.begin(onInputEvent);
    Ui.bootProgress(100, "Ready");
    vTaskDelay(pdMS_TO_TICKS(400)); // Giữ màn hình boot thoáng qua cho người dùng thấy

    // Khởi tạo các FreeRTOS task trên Core 1 (AudioTask đã chạy độc lập trên Core 0)
    if (xTaskCreatePinnedToCore(inputTask, "InputTask", INPUT_TASK_STACK, NULL, INPUT_TASK_PRIO, NULL, INPUT_TASK_CORE) != pdPASS)
        Serial.println("[Main] Failed to create InputTask");
    if (xTaskCreatePinnedToCore(ledTask, "LedTask", LED_TASK_STACK, NULL, LED_TASK_PRIO, NULL, LED_TASK_CORE) != pdPASS)
        Serial.println("[Main] Failed to create LedTask");
    if (xTaskCreatePinnedToCore(uiTask, "UiTask", UI_TASK_STACK, NULL, UI_TASK_PRIO, NULL, UI_TASK_CORE) != pdPASS)
        Serial.println("[Main] Failed to create UiTask");
    if (xTaskCreatePinnedToCore(powerTask, "PowerTask", POWER_TASK_STACK, NULL, POWER_TASK_PRIO, NULL, POWER_TASK_CORE) != pdPASS)
        Serial.println("[Main] Failed to create PowerTask");
    Usb.startTask();
    NetOta.startTaskIfEnabled();

    // Chờ I2S DMA chạy ổn định và giữ trễ 500ms trước khi mở loa
    uint32_t waitStart = millis();
    while (!Audio.isRunning() && (uint32_t)(millis() - waitStart) < 1000UL) {
        vTaskDelay(pdMS_TO_TICKS(10));
    }
    vTaskDelay(pdMS_TO_TICKS(AMP_UNMUTE_DELAY_MS));
    Power.setAmpEnabled(true);
    Serial.println("[Main] System ready; Class-D amplifier enabled");
}

void loop() {
    // Mọi xử lý đã chạy trong các FreeRTOS task chuyên biệt
    vTaskDelete(NULL);
}
