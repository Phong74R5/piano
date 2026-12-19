# Vỏ 3D Piano Điện Tử 37 Phím — Rev 6 (V4 Full Assembly)

Thiết kế vỏ cơ khí 3D hoàn chỉnh bằng **SolidCraft**, khớp 100% với bộ **3 board PCB Rev 6** (`esp32_piano_main`, `keyboard_37_led`, `ui_buttons_5`), **2 loa 52×23 mm**, **màn hình TFT 2.4" ILI9341**, **5 nút nhấn 12×12 mm**, và **3 cổng kết nối lộ trực tiếp mặt sau** (microSD, USB-C bo tròn, giắc tai nghe 3.5mm).

### Preview 3D Full Assembly

| Tổng thể góc nhìn Iso | Bố trí bên trong (ẩn `TopShell`) |
|---|---|
| ![Tổng thể 3D Iso](preview/preview_iso.png) | ![Bên trong 3 PCB + Loa + LCD](preview/preview_internal.png) |

**Mặt sau (microSD + USB-C bo tròn + giắc 3.5mm):**

![Mặt sau 3 cổng kết nối](preview/preview_rear.png)

---

## 1. Cấu trúc thư mục

```text
3D_model/
├── README.md                          # Tài liệu hướng dẫn này
├── piano_37_full_assembly.sc          # File nguồn SolidCraft đầy đủ (vỏ + 37 phím + 3 PCB + linh kiện 3D thật)
├── piano_37_full_assembly.3mf         # File 3MF chỉ gồm vỏ & 37 phím (dùng kiểm tra & cắt lớp in 3D)
├── preview/                           # Ảnh render preview 3D (Iso, bên trong, mặt sau)
├── print_stl/                         # Bộ file STL mới nhất (chất lượng Fine) sẵn sàng in 3D
│   ├── piano_37_top_shell.stl         # Vỏ trên (hốc loa 53mm, lỗ LCD 50×37.8mm, 3 lỗ cổng sau)
│   ├── piano_37_bottom_cover.stl      # Nắp đáy (4 trụ M3 gá mainboard ở giữa mặt sau)
│   ├── piano_37_white_keys.stl        # 22 phím trắng liền khối (in nhựa trong/bán trong cho LED chiếu xuyên)
│   ├── piano_37_black_keys.stl        # 15 phím đen liền khối (in nhựa trong/khói cho LED chiếu xuyên)
│   └── piano_37_pivot_rod.stl         # Trục xoay phím (hoặc thay bằng ty inox/nhôm Ø4mm)
├── assets_step/                       # File 3D STEP tham chiếu đã nhúng vào full assembly
│   ├── esp32_piano_main.step          # Mainboard 4 lớp (145 × 62 mm)
│   ├── keyboard_37_led.step           # Board phím 1 lớp THT WS2812D-F5 (484 × 112 mm)
│   ├── ui_buttons_5.step              # Board 5 nút chức năng 1 lớp (120 × 29 mm)
│   ├── Speaker.step                   # Củ loa tròn 3W 4Ω (Ø52.65 × 21.7 mm)
│   ├── TFT LCD 2.4 inch ILI9341 touch.step  # Module màn hình LCD 2.4" ILI9341
│   ├── bouton_12x12mm.step            # Nút nhấn 12×12 mm kèm mũ chụp Capuchon
│   ├── TypC_port.step                 # Cổng USB-C 16P
│   └── MicroSD_Socket.step            # Khe cắm thẻ nhớ microSD push-push
└── archive/                           # Lưu trữ bản V3 cũ (bak_v3_orig, baffle/diffuser & STL cũ không còn dùng)
```

---

## 2. Thông số tổng thể & Tọa độ lắp ráp (Hệ tọa độ vỏ `mm`)

- **Kích thước phủ bì (`TopShell`):** `506.0 × 185.0 × 36.0 mm` (`X ∈ [-253, +253]`, `Y ∈ [-92.5, +92.5]`, `Z ∈ [0, 36]`, độ dày thành `wall = 2.5 mm`).
- **Tâm gốc `(0, 0, 0)`:** Giữa mặt đáy nắp dưới (`BottomCover`), `+X` sang phải, `+Y` về mặt sau đàn, `+Z` hướng lên trên.

### 2.1. Vị trí 3 board PCB (Rev 6)
| Board PCB | Kích thước | Tọa độ trong vỏ (`X`, `Y`, `Z` đáy FR4) | Trụ bắt ốc / Định vị |
|---|---|---|---|
| **`esp32_piano_main`** (4 lớp) | `145.0 × 62.0 mm` | `X ∈ [-72.5, +72.5]`, `Y ∈ [+28.0, +90.0]`, `Z = 7.5 mm` | 4 trụ M3 `BottomCover`: `(-37.0, 78.5)`, `(+42.5, 78.0)`, `(-37.0, 39.0)`, `(+42.5, 39.0)` |
| **`keyboard_37_led`** (1 lớp `B.Cu`) | `484.0 × 112.0 mm` | `X ∈ [-242.0, +242.0]`, `Y ∈ [-89.5, +22.5]`, `Z = 18.4 mm` | 6 trụ M3 + 2 chốt định vị `Ø2.4 mm` (lỗ PCB `Ø2.7 mm`) tại `(±232.0, -35.0)` |
| **`ui_buttons_5`** (1 lớp `B.Cu`) | `120.0 × 29.0 mm` | `X ∈ [-4.0, +116.0]`, `Y ∈ [+33.5, +62.5]`, `Z = 25.4 mm` | 2 trụ M3 `TopShell` tại `(+2.0, +48.0)` và `(+110.0, +48.0)` |

### 2.2. Cổng kết nối mặt sau (`TopShell`, `Y = +90.0 .. +92.5 mm`)
Cả 3 cổng được hàn trực tiếp trên cạnh sau (`Y = 0`) của `esp32_piano_main`, lộ thẳng ra thành sau vỏ (không dùng board phụ hay dây nối dài):
- **Khe microSD (`J_SD1`):** tâm `X = -64.0 mm, Z = 10.1 mm` — khe chữ nhật `14.5 × 3.2 mm`.
- **Cổng USB-C (`J_USB1`):** tâm `X = -49.0 mm, Z = 10.7 mm` — khe stadium bo tròn `10.2 × 4.2 mm` (`R = 2.1 mm`).
- **Giắc tai nghe 3.5mm (`J_HP_JACK1`):** tâm `X = +53.5 mm, Z = 11.6 mm` — lỗ tròn `Ø6.8 mm`.

### 2.3. Loa, Màn hình LCD & Nút chức năng
- **2 Loa stereo 3W 4Ω (`52 × 23 mm`, thực tế `Ø52.65 × 21.7 mm`):** tâm tại **`(±185.0, +60.0)`**, hốc vành loa `spk_d = 53.0 mm`, 4 trụ ốc mỗi bên cách tâm `±22.0 mm`. Cách mainboard `> 110 mm` và tách khỏi giắc `J_COL1`/`J_LED_IN1` của board phím `8.8 mm`.
- **Màn hình TFT 2.4" ILI9341:** 4 trụ bắt ốc `LCDBoss` tại `(-60.0 ± 35.5, +48.0 ± 18.25)`, cao độ đáy trụ `lcd_z = 29.2 mm`; cửa sổ màn hình `50.0 × 37.8 mm` căn đúng tâm vùng hiển thị **`(-55.16, +48.01)`**.
- **5 nút nhấn 12×12 mm (`UI_Btn1..5`):** hàng ngang tại `X = 20, 38, 56, 74, 92 mm`, `Y = +48.0 mm`, lỗ mặt vỏ `Ø12.8 mm`.

---

## 3. Hướng dẫn In 3D & Lắp ráp

### Khuyến nghị in 3D (`print_stl/`)
| File STL | Vật liệu gợi ý | Lưu ý cắt lớp (Slicer) |
|---|---|---|
| `piano_37_top_shell.stl` | PLA+ / PETG (màu tối hoặc tùy chọn) | Đặt ngửa mặt trên lên bàn in (hoặc lật úp tùy máy), layer `0.20 mm`, 3–4 walls, infill `15–20%`, bật support cho hốc phím & cửa sổ. |
| `piano_37_bottom_cover.stl` | PLA+ / PETG | Đặt phẳng mặt đáy xuống bàn in, không cần support, layer `0.20 mm`, 3 walls. |
| `piano_37_white_keys.stl` | **PLA / PETG trong suốt hoặc trắng sữa mỏng** | Mặt phím liền khối không khoét lỗ LED — dùng nhựa xuyên sáng để LED 5mm `WS2812D-F5` chiếu xuyên trực tiếp qua phím. |
| `piano_37_black_keys.stl` | **PETG khói (smoky translucent) hoặc đen mờ** | Tương tự phím trắng, không cần thanh tản sáng rời. |
| `piano_37_pivot_rod.stl` | PLA+ / PETG (hoặc mua ty tròn Ø4mm) | Khuyến nghị dùng ty thép/nhôm Ø4mm dài `486 mm` để phím xoay cứng cáp và mượt nhất. |

### Thứ tự lắp ráp cơ bản
1. Gắn **2 loa 52mm**, **màn hình LCD 2.4"**, và **board `ui_buttons_5`** (đã hàn 5 nút 12×12mm + mũ chụp) vào mặt trong `TopShell`.
2. Luồn **37 phím bấm** qua trục `PivotRod` vào đúng rãnh trên `TopShell`.
3. Đặt **`keyboard_37_led`** khớp vào 2 chốt định vị `(±232, -35)` và bắt 6 ốc M3.
4. Bắt **`esp32_piano_main`** lên 4 trụ M3 trên `BottomCover`, cắm các cáp JST-XH (`ROW`, `COL`, `LED`, `UI`, `LCD`, `SPK_L`, `SPK_R`, pin 1S).
5. Đóng `BottomCover` vào `TopShell` (kiểm tra 3 cổng microSD / USB-C / 3.5mm lọt khớp thành sau) và vặn 8 ốc M3 cố định vỏ.
