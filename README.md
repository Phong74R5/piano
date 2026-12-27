# Piano Điện Di Động 37 Phím ESP32-S3 — Rev 6

Firmware Dual-Core FreeRTOS (PlatformIO / Arduino-ESP32 2.0.17) và bộ vỏ 3D (`3D_model/`) cho đàn piano điện di động **37 phím (`C3`–`C6`, MIDI `48`–`84`)** chạy trên phần cứng **PCB Rev 6 (4 board: `esp32_piano_main` 2 lớp + `keyboard_37_left` 1 lớp + `keyboard_37_right` 1 lớp + `ui_buttons_5` 1 lớp)**.

| Tổng thể 3D (Iso) | Bố trí bên trong (4 PCB + 2 loa 52mm + LCD 2.4") |
|---|---|
| ![Tổng thể 3D Iso](3D_model/preview/preview_iso.png) | ![Bên trong 4 PCB + Loa + LCD](3D_model/preview/preview_internal.png) |

![Mặt sau 3 cổng kết nối: 3.5mm, USB-C, microSD](3D_model/preview/preview_rear.png)

### Tính năng chính
- **Tổng hợp âm thanh Polyphonic 8 nốt thời gian thực (Core 0):** I2S DAC `PCM5102A` (`44.1 kHz`) + Amp Class-D stereo 5V `PAM8406DR` ra **2 loa 52mm 3W 4Ω** + giắc tai nghe **3.5mm (`HP_DET` auto-mute loa ngoài)**.
- **37 phím bấm cơ + 37 LED `WS2812D-F5`:** Quét ma trận 6×7 qua I2C expander `PCF8575` (`0x20`, có ngắt `KEY_INT`), LED chiếu xuyên phím hỗ trợ chế độ **Free Play / Practice / Demo**.
- **5 nút điều khiển UI (`12×12 mm`):** `MENU`, `UP`, `DOWN`, `SEL` (trên hàng `ROW_5` ma trận) + nút **`CONFIG / PWR` (`GPIO2`)** kiêm bật/tắt nguồn mềm 0µA (`Soft-Power Latch`, giữ 2s để tắt nguồn).
- **Màn hình TFT LCD 2.4" `ILI9341` (320×240, HSPI write-only):** Giao diện TopBar, màn hình chơi đàn, menu bài hát, cài đặt, và System Monitor (htop).
- **Lưu trữ `microSD` (FSPI riêng) & Đồng hồ `DS1307Z+` RTC:** Đọc/lưu bài hát từ thẻ nhớ microSD gắn trực tiếp mặt sau; giữ giờ thực bằng pin `CR1220`.
- **Nguồn Pin 1S Li-ion (3.2V–4.2V) + USB-C 5V:** Sạc `TP4056`, bảo vệ pin `DW01A + 2× AO3400A`, mạch khóa nguồn 0µA, boost `MT3608` lên `5.1V/2A`, 2 LDO `AMS1117-3.3` tách riêng MCU và Audio (qua ferrite bead `600R@100MHz`).
- **Native USB Type-C (USB-MIDI 2 chiều + USB-CDC CLI) + BLE Wi-Fi Provisioning + MQTT / Dual-Bank HTTP OTA.**

---

## 1. Cấu trúc thư mục

```text
.
├── platformio.ini             # Cấu hình build PlatformIO (esp32s3_no_psram / esp32s3_n16r8)
├── partitions_piano_ota.csv   # Bảng phân vùng Dual-Bank OTA (ota_0, ota_1, SPIFFS)
├── 3D_model/                  # Vỏ 3D SolidCraft, STL in 3D, STEP linh kiện (xem 3D_model/README.md)
├── docs/schematics/           # Sơ đồ nguyên lý PDF Rev 6 (kèm 3D view) cho cả 4 board PCB
└── src/
    ├── main.cpp               # Khởi tạo hệ thống & các FreeRTOS task
    ├── core/                  # Cấu hình chân GPIO (config.h), NVS settings, kho bài mẫu (songs.h)
    ├── app/                   # State machine Free / Practice / Demo (app_controller)
    ├── audio/                 # DSP tổng hợp 8-voice trên Core 0 + I2S DMA (audio_engine)
    ├── drivers/               # key_matrix (PCF8575), led_controller (WS2812D), power_manager (1S), rtc_manager (DS1307)
    ├── storage/               # Driver thẻ nhớ microSD qua FSPI (sd_storage)
    ├── ui/                    # Giao diện LCD ILI9341 & logo (ui_manager, piano_logo.h)
    ├── usb/                   # Native USB Type-C: Composite USB-MIDI + USB-CDC CLI (usb_manager)
    └── network/               # BLE Wi-Fi Provisioning (ble_provisioning) + WiFi/NTP/MQTT/HTTP OTA (net_ota_manager)
```

---

## 2. Kiến trúc Dual-Core FreeRTOS

```mermaid
flowchart LR
    subgraph Core1["Core 1 — I/O, LED, UI, USB, SD, RTC & Network"]
        IT["InputTask (Prio 5, 10 ms)<br/>PCF8575 Matrix + AppController"]
        LT["LedTask (Prio 3, 20 ms)<br/>37× WS2812D-F5"]
        UT["UiTask (Prio 2, 5 ms)<br/>ILI9341 2.4in + RTC + Monitor"]
        UB["UsbTask (Prio 2, 2 ms)<br/>TinyUSB MIDI + CDC CLI"]
        PT["PowerTask (Prio 1, 100 ms)<br/>1S Latch + ADC + DS1307 Sync"]
        NT["NetTask (Prio 1, Standby)<br/>BLE Prov + WiFi/MQTT/OTA"]
    end

    subgraph Core0["Core 0 — Real-time Audio DSP"]
        AT["AudioTask (Prio MAX-3)<br/>8-Voice Polyphonic + I2S DMA"]
    end

    IT -->|"AudioCmd Queue"| AT
    IT <-->|"USB-MIDI Queue"| UB
    IT -->|"InputEvent Queue"| UT
    NT -->|"NTP -> DS1307"| PT
    NT -->|"Mute Amp & Flash"| AT
```

---

## 3. Sơ đồ chân GPIO (ESP32-S3-WROOM-1 — Rev 6)

| Khối chức năng | Tín hiệu | GPIO | Ghi chú phần cứng Rev 6 |
|---|---|---:|---|
| **microSD (FSPI)** | `SD_CS` / `MOSI` / `SCLK` / `MISO` | `4, 5, 6, 7` | Bus SPI riêng, pull-up `10 kΩ` lên `V_3V3`, khe cắm lộ mặt sau |
| **Nút Nguồn / Config** | `BTN_CONFIG_IN` | `2` | Active-LOW, kết hợp diode cách ly vào mạch khóa nguồn mềm |
| **LED phím (`WS2812D-F5`)** | `LED_DIN_3V3` | `16` | Qua IC dịch mức `74AHCT1G125` + trở `330 Ω` ra 37 LED 5V |
| **Native USB Type-C** | `USB_D-` / `USB_D+` | `19, 20` | Cặp vi sai 90Ω + `USBLC6-2SC6` + `22 Ω` (USB-MIDI + USB-CDC + DFU) |
| **LCD `ILI9341` (HSPI)** | `CS` / `RST` / `DC` / `MOSI` / `SCLK` | `9, 10, 11, 12, 13` | Write-only (`MISO = -1`), 40 MHz |
| **Đèn nền LCD** | `LCD_BL` | `14` | LEDC PWM kênh 0, 5 kHz, 8-bit (qua tầng kéo High-Side `AO3400A/AO3401A`) |
| **Bus I2C0 (RTC + Matrix)** | `I2C_SDA` / `I2C_SCL` | `21, 47` | Pull-up `4.7 kΩ` lên `V_3V3` (chung `PCF8575 @ 0x20`, `DS1307 @ 0x68`, `J_I2C1`) |
| **Ngắt phím (`PCF8575`)** | `KEY_INT` | `48` | Active-LOW open-drain, pull-up `10 kΩ` |
| **Âm thanh I2S (`PCM5102A`)** | `BCLK` / `DIN` / `LRC` | `38, 39, 40` | Trở nối tiếp `33 Ω`, cấp nguồn `V_3V3_AUD` cách ly |
| **Tắt tiếng Amp (`PAM8406DR`)** | `AMP_MUTE` | `41` | `HIGH` = bật loa, `LOW` = mute (chống bụp loa; `HP_DET` kéo mute tự động khi cắm tai nghe) |
| **Giữ nguồn mềm 0µA** | `PWR_HOLD` | `42` | `HIGH` = giữ nguồn hệ thống sau khi nhả nút nguồn |
| **Đo Pin 1S & USB 5V** | `BAT_ADC` / `USB_5V_DET` | `1, 15` | Cầu phân áp `100k/100k` (`×2.0`, ngắt rò qua `AO3401A`) + Zener `3.3V` |
| **UART0 Debug** | `TXD0` / `RXD0` | `43, 44` | Header `J_UART1` 4 chân (`3V3, TX, RX, GND`) |

- **Ma trận `PCF8575` (`0x20`):** `P00..P05 = ROW_0..ROW_5`, `P10..P16 = COL_0..COL_6`.
  - 37 phím đàn (`C3..C6`): `row = k / 7`, `col = k % 7`.
  - 4 nút UI trên `ROW_5`: `COL_2 = MENU`, `COL_3 = UP`, `COL_4 = DOWN`, `COL_5 = SEL` (nút thứ 5 `CONFIG/PWR` nối trực tiếp `GPIO2`).
- **Chân Strapping / Reserved:** `GPIO 35–37` (Octal PSRAM, để NC), `GPIO 0` (nút `SW_BOOT1`), `GPIO 45 & 46` (có trở pull-down `10 kΩ` cố định + test point `TP_IO45`/`TP_IO46`).

---

## 4. Build & Nạp Firmware (PlatformIO)

```bash
pio run                       # Build mặc định (esp32s3_no_psram, 8MB Dual-Bank OTA, chạy cả N8R8 & N16R8)
pio run -e esp32s3_n16r8      # Build mở rộng 16MB Flash + 8MB Octal PSRAM (cho module N16R8)
pio run -t upload
pio device monitor
```

- **Nạp lần đầu trên module trắng:** Giữ `SW_BOOT1` (`IO0`) → nhấn thả `SW_RST1` (`EN`) → thả `SW_BOOT1` để vào ROM USB Download Mode, cắm cáp USB-C và chạy `pio run -t upload`.

---

## 5. USB-MIDI, CLI, BLE Provisioning & OTA

- **USB-MIDI 2 chiều (Plug & Play):**
  - Gửi `NoteOn`/`NoteOff` (`C3–C6`, MIDI `48–84`) lên PC/Mac/iPad (FL Studio, GarageBand, Synthesia...).
  - Nhận `NoteOn`/`NoteOff`/`CC 7 (Volume)`/`CC 123 (All Notes Off)` từ máy tính để phát ra loa, sáng 37 LED phím và hiển thị trên LCD.
- **Lệnh CLI (USB-CDC hoặc UART0 115200 bps):**
  - `HELP`, `STATUS`, `TIME YYYY-MM-DD HH:MM:SS`
  - `WIFI "<ssid>" <password>`, `PROV [ON|OFF]`, `BLE [ON|OFF]`, `MQTT <uri>`, `NET ON` / `NET OFF`, `OTA <firmware_url>`
- **Mạng & Dual-Bank OTA (`partitions_piano_ota.csv`):**
  - Mặc định `NET_DEFAULT_ENABLED = 0` (tắt RF để tiết kiệm pin 1S và giữ sạch nền âm thanh). Có thể đổi Wi-Fi trực tiếp trên đàn qua **Settings → `Change WiFi`** (tự bật `WiFiProv` và hiện **mã QR + `PROV_XXXXXX` / `PoP`** để quét bằng app *ESP BLE Provisioning*) hoặc lệnh CLI `PROV ON` / `WIFI`. `WiFiProv` (Bluedroid) và `BLE-MIDI` (NimBLE) tự động chuyển đổi luân phiên, giải phóng sạch BT controller sau khi xong.
  - Hỗ trợ đồng bộ giờ NTP → `DS1307Z+`, điều khiển qua MQTT (`piano_s3/<chip_id>/cmd`), và cập nhật OTA an toàn (tự kiểm tra pin `>= 20%`, tắt tiếng `AMP_MUTE = LOW` trước khi ghi flash, tự rollback nếu boot lỗi).

---

## 6. Tài liệu liên quan

- **Sơ đồ nguyên lý PDF (Rev 6 — kèm ảnh 3D PCB):**
  - [esp32_piano_main_schematic.pdf](docs/schematics/esp32_piano_main_schematic.pdf) — Mainboard 2 lớp (MCU, Power 1S, Audio, USB-C, microSD, RTC, PCF8575)
  - [keyboard_37_left_schematic.pdf](docs/schematics/keyboard_37_left_schematic.pdf) — Board phím mảnh trái 17 phím `C3–E4` + 17 LED `WS2812D-F5` (1 lớp `B.Cu`, DIY A4)
  - [keyboard_37_right_schematic.pdf](docs/schematics/keyboard_37_right_schematic.pdf) — Board phím mảnh phải 20 phím `F4–C6` + 20 LED `WS2812D-F5` (1 lớp `B.Cu`, DIY A4)
  - [ui_buttons_5_schematic.pdf](docs/schematics/ui_buttons_5_schematic.pdf) — Board 5 nút chức năng `12×12 mm` (1 lớp `B.Cu`)
- **Vỏ 3D & hướng dẫn in 3D:** [3D_model/README.md](3D_model/README.md)
- **File STEP 4 board PCB Rev 6 tham chiếu:** [3D_model/assets_step/](3D_model/assets_step/)
