#include "usb/usb_manager.h"
#include "app/app_controller.h"
#include "audio/audio_engine.h"
#include "core/config.h"
#include "network/net_ota_manager.h"
#include "drivers/power_manager.h"
#include "drivers/rtc_manager.h"
#include "core/settings.h"

#include <Arduino.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <freertos/task.h>

#if defined(ARDUINO_USB_MODE) && (ARDUINO_USB_MODE == 0)
#include "USB.h"
#include "USBCDC.h"
#include "esp32-hal-tinyusb.h"
extern "C" {
#include "tusb.h"
#include "class/midi/midi_device.h"
}
#define PIANO_HAS_TINYUSB 1
#else
#define PIANO_HAS_TINYUSB 0
#endif

UsbManager Usb;

namespace {

struct MidiPacket {
    uint8_t bytes[4];
};

static QueueHandle_t s_midiTxQueue = NULL;

#if PIANO_HAS_TINYUSB && ENABLE_USB_CDC
static USBCDC s_usbSerial(0);
#endif

#if PIANO_HAS_TINYUSB && ENABLE_USB_MIDI
static uint16_t loadMidiDescriptor(uint8_t* dst, uint8_t* itf) {
    uint8_t strIdx = tinyusb_add_string_descriptor("ESP32-S3 Piano MIDI");
    uint8_t epNum  = tinyusb_get_free_duplex_endpoint();
    uint8_t desc[TUD_MIDI_DESC_LEN] = {
        TUD_MIDI_DESCRIPTOR(*itf, strIdx, epNum, (uint8_t)(0x80U | epNum), 64)
    };
    memcpy(dst, desc, TUD_MIDI_DESC_LEN);
    *itf = (uint8_t)(*itf + 2U); // Audio Control + MIDI Streaming = 2 interfaces
    return TUD_MIDI_DESC_LEN;
}
#endif

static char s_uartLine[160];
static size_t s_uartLen = 0;

#if PIANO_HAS_TINYUSB && ENABLE_USB_CDC
static char s_usbLine[160];
static size_t s_usbLen = 0;
#endif

} // namespace

void UsbManager::begin() {
    s_midiTxQueue = xQueueCreate(USB_MIDI_TX_QUEUE_LEN, sizeof(MidiPacket));
    if (s_midiTxQueue == NULL) Serial.println("[USB] Failed to create MIDI TX queue");

#if PIANO_HAS_TINYUSB
    USB.productName("ESP32-S3 Digital Piano");
    USB.manufacturerName("PianoPCB");
    USB.serialNumber(NetOta.deviceId());
    // Doi bcdDevice de Windows bo cache descriptor cu (truoc day chua co MIDI)
    // va nhan lai thiet bi composite MIDI + CDC tu dau.
    USB.firmwareVersion(0x0201);

#if ENABLE_USB_MIDI
    tinyusb_enable_interface(USB_INTERFACE_MIDI, TUD_MIDI_DESC_LEN, loadMidiDescriptor);
#endif

#if ENABLE_USB_CDC
    s_usbSerial.begin(115200);
#endif

    USB.begin();
    Serial.println("[USB] Native TinyUSB Composite (USB-MIDI + USB-CDC) ready on GPIO19/20");
#else
    Serial.println("[USB] ARDUINO_USB_MODE=1 -> UART0 CLI only (TinyUSB MIDI disabled)");
#endif

}

void UsbManager::startTask() {
    if (xTaskCreatePinnedToCore(
        taskEntry,
        "UsbTask",
        USB_TASK_STACK,
        this,
        USB_TASK_PRIO,
        NULL,
        USB_TASK_CORE
    ) != pdPASS) Serial.println("[USB] Failed to create UsbTask");
}

void UsbManager::sendNoteOn(uint8_t midiNote, uint8_t velocity) {
#if PIANO_HAS_TINYUSB && ENABLE_USB_MIDI
    if (s_midiTxQueue == NULL) {
        return;
    }
    MidiPacket pkt;
    pkt.bytes[0] = 0x09U; // Cable 0, CIN = Note On
    pkt.bytes[1] = (uint8_t)(0x90U | (USB_MIDI_CHANNEL & 0x0FU));
    pkt.bytes[2] = (uint8_t)(midiNote & 0x7FU);
    pkt.bytes[3] = (uint8_t)(velocity & 0x7FU);
    xQueueSend(s_midiTxQueue, &pkt, 0);
#else
    (void)midiNote;
    (void)velocity;
#endif
}

void UsbManager::sendNoteOff(uint8_t midiNote) {
#if PIANO_HAS_TINYUSB && ENABLE_USB_MIDI
    if (s_midiTxQueue == NULL) {
        return;
    }
    MidiPacket pkt;
    pkt.bytes[0] = 0x08U; // Cable 0, CIN = Note Off
    pkt.bytes[1] = (uint8_t)(0x80U | (USB_MIDI_CHANNEL & 0x0FU));
    pkt.bytes[2] = (uint8_t)(midiNote & 0x7FU);
    pkt.bytes[3] = 0x00U;
    xQueueSend(s_midiTxQueue, &pkt, 0);
#else
    (void)midiNote;
#endif
}

void UsbManager::sendAllNotesOff() {
#if PIANO_HAS_TINYUSB && ENABLE_USB_MIDI
    if (s_midiTxQueue == NULL) {
        return;
    }
    MidiPacket pkt;
    pkt.bytes[0] = 0x0BU; // Cable 0, CIN = Control Change
    pkt.bytes[1] = (uint8_t)(0xB0U | (USB_MIDI_CHANNEL & 0x0FU));
    pkt.bytes[2] = 123U;  // CC 123: All Notes Off
    pkt.bytes[3] = 0x00U;
    xQueueSend(s_midiTxQueue, &pkt, 0);
#endif
}

bool UsbManager::isMounted() const {
#if PIANO_HAS_TINYUSB
    return tud_mounted();
#else
    return false;
#endif
}

void UsbManager::processInboundMidi() {
#if PIANO_HAS_TINYUSB && ENABLE_USB_MIDI
    if (!tud_midi_mounted()) {
        return;
    }
    uint8_t pkt[4];
    while (tud_midi_available()) {
        if (!tud_midi_packet_read(pkt)) {
            break;
        }
        uint8_t status = (uint8_t)(pkt[1] & 0xF0U);
        uint8_t data1  = (uint8_t)(pkt[2] & 0x7FU);
        uint8_t data2  = (uint8_t)(pkt[3] & 0x7FU);

        if (status == 0x90U && data2 > 0) {
            if (data1 >= MIDI_NOTE_BASE && data1 < (uint8_t)(MIDI_NOTE_BASE + NUM_PIANO_KEYS)) {
                Power.notifyActivity();
                AppCmd cmd = {AppCmdType::MidiNoteOn, (uint8_t)(data1 - MIDI_NOTE_BASE), data2};
                App.postCommand(cmd);
            }
        } else if (status == 0x80U || (status == 0x90U && data2 == 0)) {
            if (data1 >= MIDI_NOTE_BASE && data1 < (uint8_t)(MIDI_NOTE_BASE + NUM_PIANO_KEYS)) {
                AppCmd cmd = {AppCmdType::MidiNoteOff, (uint8_t)(data1 - MIDI_NOTE_BASE), 0};
                App.postCommand(cmd);
            }
        } else if (status == 0xB0U) {
            if (data1 == 7U) {
                // CC 7: Main Volume (0..127 -> 0..100%)
                uint8_t pct = (uint8_t)(((uint16_t)data2 * 100U + 63U) / 127U);
                Settings::setVolume(pct);
                Audio.setVolume(pct);
                Settings::requestSave();
            } else if (data1 == 120U || data1 == 123U) {
                AppCmd cmd = {AppCmdType::Panic, 0, 0};
                App.postCommand(cmd);
            }
        }
    }
#endif
}

void UsbManager::executeCliCommand(Stream& io, char* line) {
    // Bỏ khoảng trắng đầu/cuối
    while (*line == ' ' || *line == '\t') {
        line++;
    }
    size_t n = strlen(line);
    while (n > 0 && (line[n - 1] == ' ' || line[n - 1] == '\t' || line[n - 1] == '\r' || line[n - 1] == '\n')) {
        line[--n] = '\0';
    }
    if (n == 0) {
        return;
    }

    if (strcasecmp(line, "HELP") == 0) {
        io.println("=== PIANO S3 USB/UART CLI ===");
        io.println("  STATUS                       - Show RTC, power, USB, network and OTA status");
        io.println("  TIME YYYY-MM-DD HH:MM:SS     - Set RTC time");
        io.println("  WIFI \"<ssid>\" <password>   - Save WiFi (quote SSIDs with spaces)");
        io.println("  MQTT <mqtt://host:port>      - Save MQTT broker address");
        io.println("  NET ON | NET OFF             - Enable or disable WiFi and MQTT");
        io.println("  OTA <http://.../fw.bin>      - Start HTTP firmware update");
        return;
    }

    if (strcasecmp(line, "STATUS") == 0) {
        RtcDateTime dt;
        Rtc.getNow(dt);
        uint8_t tempMsb = 0;
        uint8_t tempLsb = 0;
        bool tempRead = Rtc.temperatureRaw(tempMsb, tempLsb);
        PowerStatus pwr = Power.status();
        NetOtaStatus ns;
        NetOta.getStatus(ns);

        io.printf("FW: %s | Partition: %s | ID: %s\n",
                  FW_VERSION_STR, NetOta.activePartitionLabel(), NetOta.deviceId());
        io.printf("RTC (%s): %04u-%02u-%02u %02u:%02u:%02u",
                  Rtc.isHardwarePresent() ? (RTC_USE_DS1307 ? "DS1307" : "DS3231MZ") : "INTERNAL",
                  (unsigned)dt.year, (unsigned)dt.month, (unsigned)dt.day,
                  (unsigned)dt.hour, (unsigned)dt.minute, (unsigned)dt.second);
        if (RTC_USE_DS1307 && Rtc.isHardwarePresent()) {
            io.println(" | Temp: N/A (DS1307 has no temperature sensor)");
        } else if (tempRead && Rtc.temperatureValid()) {
            io.printf(" | Temp: %.2f C | Raw: 0x%02X 0x%02X (last good read)\n",
                      Rtc.temperatureC(), tempMsb, tempLsb);
        } else if (tempRead) {
            io.printf(" | Temp: N/A | Raw: 0x%02X 0x%02X (invalid reserved bits)\n",
                      tempMsb, tempLsb);
        } else {
            io.println(" | Temp: N/A (read failed / unavailable)");
        }
        io.printf("Power: %.2fV (%u%%) | Adapter: %s | Amp: %s\n",
                  pwr.batteryV, (unsigned)pwr.percent,
                  pwr.onAdapter ? "YES" : "NO", pwr.ampOn ? "ON" : "MUTE");
        io.printf("Heap: free=%lu B | min=%lu B | largest=%lu B | total=%lu B | tasks=%u\n",
                  (unsigned long)ESP.getFreeHeap(), (unsigned long)ESP.getMinFreeHeap(),
                  (unsigned long)ESP.getMaxAllocHeap(), (unsigned long)ESP.getHeapSize(),
                  (unsigned)uxTaskGetNumberOfTasks());
        io.printf("USB Mounted: %s | Net: %s | WiFi: %s (%s) | MQTT: %s\n",
                  isMounted() ? "YES" : "NO",
                  ns.enabled ? "ON" : "STANDBY",
                  ns.wifiConnected ? "OK" : "DOWN", ns.ipStr,
                  ns.mqttConnected ? "OK" : "DOWN");
        return;
    }

    if (strncasecmp(line, "TIME ", 5) == 0) {
        int y, mo, d, h, mi, s;
        if (sscanf(line + 5, "%d-%d-%d %d:%d:%d", &y, &mo, &d, &h, &mi, &s) == 6) {
            RtcDateTime dt;
            dt.year = (uint16_t)y;
            dt.month = (uint8_t)mo;
            dt.day = (uint8_t)d;
            dt.hour = (uint8_t)h;
            dt.minute = (uint8_t)mi;
            dt.second = (uint8_t)s;
            dt.dayOfWeek = 1;
            bool ok = Rtc.setDateTime(dt);
            io.printf("RTC set %04d-%02d-%02d %02d:%02d:%02d -> %s\n",
                      y, mo, d, h, mi, s, ok ? "OK" : "ERR");
        } else {
            io.println("Usage: TIME YYYY-MM-DD HH:MM:SS");
        }
        return;
    }

    if (strncasecmp(line, "WIFI ", 5) == 0) {
        // SSIDs may contain spaces:
        //   WIFI "My Network" password123  (quoted SSID is recommended)
        //   WIFI My Network password123    (last token is the password)
        //   WIFI "My Network"               (open network)
        char ssid[33] = "";
        char pass[65] = "";
        char* p = line + 5;
        while (*p == ' ') p++;

        if (*p == '"' || *p == '\'') {
            char q = *p++;
            char* end = strchr(p, q);
            if (end == NULL) {
                io.println("Error: missing closing quote in SSID");
                return;
            }
            *end = '\0';
            strlcpy(ssid, p, sizeof(ssid));
            char* r = end + 1;
            while (*r == ' ') r++;
            size_t rl = strlen(r);
            if (rl >= 2 && (r[0] == '"' || r[0] == '\'') && r[rl - 1] == r[0]) {
                r[rl - 1] = '\0';
                r++;
            }
            strlcpy(pass, r, sizeof(pass));
        } else {
            size_t len = strlen(p);
            while (len > 0 && p[len - 1] == ' ') p[--len] = '\0';
            char* sp = strrchr(p, ' ');
            if (sp != NULL) {
                strlcpy(pass, sp + 1, sizeof(pass));
                while (sp > p && *(sp - 1) == ' ') sp--;
                *sp = '\0';
            }
            strlcpy(ssid, p, sizeof(ssid));
        }

        if (ssid[0] == '\0') {
            io.println("Usage: WIFI \"<ssid>\" <password>  (example: WIFI \"My Network\" password123)");
        } else if (pass[0] != '\0' && strlen(pass) < 8) {
            io.println("Error: WPA2 password must have at least 8 characters. Quote SSIDs with spaces.");
        } else {
            NetOta.configureWifi(ssid, pass);
            io.printf("Saved WiFi SSID='%s' (%s); connecting.\n",
                      ssid, pass[0] ? "password set" : "open network");
        }
        return;
    }

    if (strncasecmp(line, "MQTT ", 5) == 0) {
        char* uri = line + 5;
        while (*uri == ' ') uri++;
        if (*uri != '\0') {
            NetOta.configureMqtt(uri);
            io.printf("Saved MQTT broker='%s'.\n", uri);
        } else {
            io.println("Usage: MQTT mqtt://broker:1883");
        }
        return;
    }

    if (strcasecmp(line, "NET ON") == 0) {
        NetOta.setEnabled(true);
        io.println("WiFi/MQTT enabled.");
        return;
    }
    if (strcasecmp(line, "NET OFF") == 0) {
        NetOta.setEnabled(false);
        io.println("WiFi/MQTT disabled (standby).");
        return;
    }

    if (strncasecmp(line, "OTA ", 4) == 0) {
        char* url = line + 4;
        while (*url == ' ') url++;
        if (NetOta.requestOta(url)) {
            io.printf("OTA requested: %s\n", url);
        } else {
            io.println("Cannot start OTA (update in progress or empty URL).");
        }
        return;
    }

    io.printf("Unknown command: '%s' (type HELP for commands)\n", line);
}

void UsbManager::processCliStream(Stream& io, char* buf, size_t& len, size_t cap) {
    while (io.available() > 0) {
        int ch = io.read();
        if (ch < 0) {
            break;
        }
        if (ch == '\r' || ch == '\n') {
            if (len > 0) {
                buf[len] = '\0';
                executeCliCommand(io, buf);
                len = 0;
            }
        } else if (len + 1 < cap) {
            buf[len++] = (char)ch;
        }
    }
}

void UsbManager::taskEntry(void* arg) {
    UsbManager* self = static_cast<UsbManager*>(arg);
    self->taskLoop();
}

void UsbManager::taskLoop() {
    TickType_t lastWake = xTaskGetTickCount();
    MidiPacket pkt;

    for (;;) {
        // 1. Gửi hàng đợi USB-MIDI ra Host
#if PIANO_HAS_TINYUSB && ENABLE_USB_MIDI
        if (s_midiTxQueue != NULL) {
            if (tud_midi_mounted()) {
                while (xQueueReceive(s_midiTxQueue, &pkt, 0) == pdTRUE) {
                    tud_midi_packet_write(pkt.bytes);
                }
            } else {
                // Xả queue khi chưa cắm cáp USB để tránh đầy hàng đợi
                while (xQueueReceive(s_midiTxQueue, &pkt, 0) == pdTRUE) {}
            }
        }
#else
        (void)pkt;
#endif

        // 2. Nhận nốt USB-MIDI từ PC/DAW
        processInboundMidi();

        // 3. Xử lý lệnh CLI qua cả UART0 và Native USB-CDC
        processCliStream(Serial, s_uartLine, s_uartLen, sizeof(s_uartLine));
#if PIANO_HAS_TINYUSB && ENABLE_USB_CDC
        if (s_usbSerial) {
            processCliStream(s_usbSerial, s_usbLine, s_usbLen, sizeof(s_usbLine));
        }
#endif

        vTaskDelayUntil(&lastWake, pdMS_TO_TICKS(USB_TASK_PERIOD_MS));
    }
}
