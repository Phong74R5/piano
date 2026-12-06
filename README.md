# Piano Điện Di Động ESP32-S3 (PCB Rev 3 — 25 cảm biến TTP223B rời)

Firmware 2.1.0 giữ ma trận 6×5 và 25 LED; khởi tạo ROW ở HIGH trước khi bật OUTPUT để phù hợp tầng NMOS của cảm biến. Xem [cách nối, nguồn và giới hạn độ trễ](../sche_pcb/README.md). LED nằm trên dải ngoài PCB. Chỉ phần quét phím vừa sửa đã được biên dịch riêng bằng toolchain ESP32-S3; chưa có bản build đầy đủ mới hay kiểm thử trên phần cứng Rev 3.

Firmware và sơ đồ mạch nguyên lý (KiCad 10) cho đàn piano điện di động 25 phím (`C4`–`C6`), tổng hợp âm thanh polyphonic 8 nốt qua I2S DAC `PCM5102A` + Amp Class-D 12V `TPA3110D2`, 25 LED `WS2812B` hướng dẫn tập đàn, màn hình LCD TFT 2.8" `ILI9341` (320×240, SPI2 write-only), đồng hồ thời gian thực `DS3231MZ`, cổng **Native USB Type-C (USB-MIDI + USB-CDC)** và bộ khung chờ **WiFi / NTP / MQTT / HTTP OTA** (Dual-Bank OTA với cơ chế tự rollback).

---

## 1. Kiến trúc Schematic KiCad 10 (11 trang phân cấp — Rev 3)

Mở project chính tại `sche_pcb/esp32_piano_root.kicad_pro` (hoặc xem [PDF Rev 3](../sche_pcb/docs/esp32_piano_touch_v3.pdf)):

| Trang | File `.kicad_sch` | Nội dung chính |
|---:|---|---|
| **1** | `esp32_piano_root.kicad_sch` | Sơ đồ khối phân cấp kết nối 4 sheet con (A3) |
| **2** | `power_charger_3s.kicad_sch` | Sạc Pin 3S `CN3767`, Power Path `IRF4905`, Buck 5V/3A `TPS5430DDA`, đo áp Pin & Adapter |
| **3** | `audio_dac_amp.kicad_sch` | LDO 3.3V sạch riêng cho âm thanh (`AMS1117-3.3`), DAC `PCM5102A`, Amp Class-D `TPA3110D2` |
| **4** | `mcu_usb_rtc.kicad_sch` | **SMD `ESP32-S3-WROOM-1-N16R8`**, OR-ing nguồn `V_5V`/`USB VBUS` (`SS34`) -> LDO 3.3V 1A riêng cho MCU, nút `RST`/`BOOT`, header `J_UART`, **USB Type-C 16P + `5.1k` CC1/CC2 + `500mA` Polyfuse + `USBLC6-2SC6` ESD**, **RTC `DS3231MZ` + pin `CR2032`**, LCD `ILI9341` & `74AHCT1G125` |
| **5–11** | `mcu_keys_led.kicad_sch`, `touch_frontend.kicad_sch`, `touch_bank_1..5.kicad_sch` | 25 cảm biến TTP223B ngoài qua 5 buffer chịu input 5V, 25 NMOS + diode; 5 nút UI; nguồn riêng 3.3V; đầu nối 25 LED ngoài |

---

## 2. Cấu trúc thư mục mã nguồn (`firmware/src/`)

```text
firmware/src/
├── main.cpp                   # Điểm vào hệ thống & khởi tạo FreeRTOS task
├── core/                      # Cấu hình chân GPIO, lưu trữ NVS & kho bài mẫu
│   ├── config.h
│   ├── settings.h / .cpp
│   └── songs.h
├── app/                       # State machine điều khiển chế độ Free / Practice / Demo
│   └── app_controller.h / .cpp
├── audio/                     # DSP tổng hợp 8-voice trên Core 0 + I2S DMA
│   └── audio_engine.h / .cpp
├── drivers/                   # Driver phần cứng (Ma trận phím, LED WS2812B, Nguồn 3S, RTC DS3231)
│   ├── key_matrix.h / .cpp
│   ├── led_controller.h / .cpp
│   ├── power_manager.h / .cpp
│   └── rtc_manager.h / .cpp
├── ui/                        # Giao diện LCD ILI9341 (TopBar, Play, Menu, Config, OTA)
│   └── ui_manager.h / .cpp
├── usb/                       # Native USB Type-C (Composite USB-MIDI + USB-CDC CLI)
│   └── usb_manager.h / .cpp
└── network/                   # WiFi, đồng bộ NTP -> DS3231, MQTT Client & HTTP OTA
    └── net_ota_manager.h / .cpp
```

---

## 3. Kiến trúc phần mềm Dual-Core FreeRTOS

```mermaid
flowchart LR
    subgraph Core1["Core 1 — I/O, LED, UI, USB, RTC & MQTT/OTA"]
        IT["InputTask (Prio 5, 1 ms)<br/>KeyMatrix + AppController"]
        LT["LedTask (Prio 3, 20 ms)<br/>WS2812B Strip"]
        UT["UiTask (Prio 2, 20 ms)<br/>TFT_eSPI + RTC Clock + OTA UI"]
        UB["UsbTask (Prio 2, 2 ms)<br/>TinyUSB MIDI + CDC CLI"]
        PT["PowerTask (Prio 1, 100 ms)<br/>ADC Pin 3S + DS3231 Sync"]
        NT["NetTask (Prio 1, Standby)<br/>WiFi + NTP + MQTT + HTTP OTA"]
    end

    subgraph Core0["Core 0 — Real-time DSP"]
        AT["AudioTask (Prio MAX-3)<br/>8-Voice Polyphonic + I2S DMA"]
    end

    IT -->|"AudioCmd Queue"| AT
    IT <-->|"USB-MIDI Queue"| UB
    IT -->|"InputEvent Queue"| UT
    NT -->|"NTP -> DS3231"| PT
    NT -->|"Mute Amp & Flash"| AT
```

---

## 4. Sơ đồ chân GPIO (ESP32-S3-WROOM-1 N16R8 / N8R8)

| Khối chức năng | Tín hiệu | GPIO | Ghi chú |
|---|---|---:|---|
| **Ma trận Hàng (Rows)** | `ROW_0..5` | `15, 16, 17, 18, 38, 21` | Kéo LOW lần lượt; cathode diode `1N4148` quay về phía ROW |
| **Ma trận Cột (Cols)** | `COL_0..4` | `39, 40, 41, 42, 47` | `INPUT_PULLUP` + trở kéo lên ngoài `10 kΩ` (`R_COL0..4` lên `V_3V3`) |
| **Âm thanh I2S (`PCM5102A`)** | `BCLK` / `LRC` / `DIN` | `4, 5, 6` | Trở nối tiếp `33 Ω`, nguồn `V_3V3_AUD` cách ly nhiễu WiFi |
| **Amp Class-D 12V (`TPA3110D2`)** | `AMP_MUTE` | `8` | `HIGH` = bật loa, `LOW` = tắt tiếng (có trở pull-down `10 kΩ`) |
| **LED phím `WS2812B`** | `LED_DIN_3V3` | `7` | Qua IC dịch mức `74AHCT1G125` + trở `330 Ω` ra 25 LED 5V |
| **LCD `ILI9341` (SPI2)** | `MOSI` / `SCLK` / `CS` / `DC` / `RST` | `11, 12, 10, 9, 14` | Write-only (`MISO = -1`) |
| **Đèn nền LCD** | `LCD_BL` | `48` | LEDC PWM kênh 0, 5 kHz, 8-bit |
| **Quản lý nguồn** | `BAT_ADC` / `ADAPTER_DET` | `1, 2` | Cầu phân áp `100k/27k` và `100k/22k` + Zener 3.3V |
| **RTC `DS3231MZ` (I2C0)** | `I2C_SDA` / `I2C_SCL` | `13, 3` | Trở kéo lên `4.7 kΩ` lên `V_3V3`; pin backup `CR2032` (3V) |
| **Native USB Type-C** | `USB_D-` / `USB_D+` | `19, 20` | Qua TVS `USBLC6-2SC6` + trở `22 Ω`; hỗ trợ **USB-MIDI + USB-CDC + nạp DFU** |
| **UART0 Debug dự phòng** | `TXD0` / `RXD0` | `43, 44` | Đưa ra header `J_UART` 4 chân (`3V3, TX, RX, GND`) |

> **Các chân giữ NC / dành riêng:** `GPIO 35–37` (Octal PSRAM), `GPIO 0` (nút `BOOT`), `GPIO 45–46` (Strapping).

---

## 5. Build & Nạp Firmware (PlatformIO)

```bash
cd firmware
pio run                       # Build mặc định (8MB Dual-Bank OTA, chạy được trên cả N8R8 và N16R8)
pio run -e esp32s3_n16r8      # Build bật thêm 16MB Flash + Octal PSRAM cho N16R8
pio run -t upload
pio device monitor
```

- **Lần nạp đầu tiên trên module SMD trắng (`ESP32-S3-WROOM-1` mới hàn):** Giữ nút `SW_BOOT` (`IO0`), nhấn thả `SW_RST` (`EN`), rồi thả `SW_BOOT` để vào ROM USB Download Mode, sau đó cắm cáp USB-C và chạy `pio run -t upload`. Từ lần nạp thứ 2 trở đi, cổng USB-CDC hỗ trợ tự động reset vào bootloader.

---

## 6. Tính năng USB-MIDI, USB-CDC CLI & Đồng hồ RTC

- **USB-MIDI 2 chiều (Plug & Play, không cần driver):**
  - Đánh phím trên đàn sẽ gửi `NoteOn` / `NoteOff` (`C4–C6`, MIDI `60–84`) lên PC/Mac/iPad (FL Studio, GarageBand, Synthesia...).
  - Nhận `NoteOn`/`NoteOff`/`CC 7 (Volume)`/`CC 123 (All Notes Off)` từ máy tính để phát ra loa Class-D, sáng LED phím `WS2812B` và hiển thị hợp âm trên màn hình LCD.
- **Đồng hồ RTC (`DS3231MZ` trên PCB; Tiny RTC V1026 dùng `DS1307` khi thử module):**
  - Chọn loại chip bằng `RTC_USE_DS1307` trong `src/core/config.h`. Bản cấu hình hiện tại dùng `DS1307` cho module V1026; đặt `false` khi lắp DS3231MZ trên PCB. DS1307 không có cảm biến nhiệt nên trạng thái nhiệt độ là `N/A`.
  - DS1307 yêu cầu nguồn 5 V; cần chuyển mức I2C giữa module 5 V và ESP32-S3 3.3 V. Không nối SDA/SCL kéo lên 5 V trực tiếp vào ESP32-S3.
  - Tự động đọc RTC qua I2C `100 kHz`; nếu không thấy IC RTC sẽ tự chuyển sang đồng hồ nội ESP32 để không treo hệ thống.
  - Hiển thị giờ `HH:MM` trên thanh TopBar, cảm biến nhiệt độ `DS3231` và mục **Chỉnh Giờ / Chỉnh Phút (RTC)** trong màn hình `CONFIG`.
- **Monitor trong CONFIG:** Chọn `Monitor he thong` rồi nhấn `SEL`. Giao diện kiểu htop có thanh DSP/RAM, biểu đồ 40 giây, heap trống/thấp nhất/khối lớn nhất, tổng số task và bảng cuộn 7 task ứng dụng (core, trạng thái, mức stack dùng cao nhất). `UP/DOWN` cuộn bảng. CPU DSP không phải tải tổng của hai core hoặc CPU của từng task.
  - Sprite thân màn hình dùng màu 8-bit RGB332 để tiết kiệm 67,5 KiB heap; thanh trên giữ màu 16-bit.
- **Giao diện dòng lệnh CLI (qua cả cổng USB-C CDC và UART0 115200 bps):**
  - `HELP` — Xem danh sách lệnh
  - `STATUS` — Xem trạng thái Firmware, phân vùng OTA đang chạy, giờ RTC, nhiệt độ, Pin, USB, WiFi/MQTT
  - `TIME 2026-12-03 20:30:00` — Cài đặt trực tiếp đồng hồ `DS3231MZ`
  - `WIFI <ssid> <password>` — Lưu thông tin WiFi vào NVS & bật kết nối mạng
  - `MQTT mqtt://192.168.1.10:1883` — Lưu địa chỉ MQTT Broker
  - `NET ON` / `NET OFF` — Bật hoặc tắt hẳn WiFi/MQTT (chế độ Standby 0 mA RF)
  - `OTA http://192.168.1.10:8000/firmware.bin` — Kích hoạt cập nhật Firmware OTA trực tiếp

---

## 7. Bộ khung MQTT & Dual-Bank OTA (Sẵn sàng cho tương lai)

- **Bảng phân vùng `partitions_piano_ota.csv`:** Hai vùng app `ota_0` (`3.18 MB`) và `ota_1` (`3.18 MB`), cộng `1.5 MB` SPIFFS/LittleFS lưu bài nhạc mở rộng và tự động rollback nếu firmware mới lỗi boot.
- **Mặc định an toàn:** `NET_DEFAULT_ENABLED = 0` trong `src/core/config.h` (tắt hoàn toàn RF để tiết kiệm pin và sạch nền âm thanh). Để kích hoạt sẵn trong tương lai, chỉ cần đổi `NET_DEFAULT_ENABLED` thành `1` và điền `NET_DEFAULT_WIFI_SSID`, `NET_DEFAULT_WIFI_PASS`, `NET_DEFAULT_MQTT_URI` (hoặc cấu hình nóng qua lệnh CLI `WIFI` / `MQTT` / `NET ON`).
- **Tự đồng bộ NTP -> DS3231:** Khi có WiFi, hệ thống tự lấy giờ chuẩn từ `pool.ntp.org` (UTC+7) và ghi ngược vào chip `DS3231MZ`.
- **Cơ chế MQTT Topic (với `<id>` là 6 ký tự MAC Chip ID):**
  - Publish trạng thái (30s/lần): `piano_s3/<id>/status` (JSON: `fw`, `part`, `ip`, `rssi`, `bat_v`, `bat_pct`, `adapter`, `rtc`, `temp_c`, `mode`, `vol`)
  - Subscribe lệnh điều khiển: `piano_s3/<id>/cmd` và `piano_s3/all/ota`:
    - `{"cmd":"ota","url":"http://server/firmware.bin"}` (tự kiểm tra pin `>= 20%` hoặc đang cắm Adapter, khóa tắt tiếng Amp Class-D `AMP_MUTE = LOW` trước khi ghi Flash, hiện thanh tiến độ % trên màn hình LCD, xong tự khởi động lại!)
    - `{"cmd":"volume","val":80}` / `{"cmd":"mode","val":2}` / `{"cmd":"song","val":1}` / `{"cmd":"reboot"}`
  - Publish tiến độ OTA: `piano_s3/<id>/ota_prog`
