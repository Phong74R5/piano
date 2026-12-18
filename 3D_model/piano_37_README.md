# Đàn Piano Điện Tử 37 Phím Cơ Khí Rời — Phiên Bản V3 (`Piano37FullEnclosure`)

Thiết kế vỏ 3D parametric hoàn chỉnh **V3** cho đàn piano điện tử 37 phím (`C3` – `C6`, gồm 22 phím trắng kiểu **waterfall** và 15 phím đen), kế thừa toàn bộ kiểu dáng chuyên nghiệp của V2 (**yếm phím hạ bậc**, **má đàn vát mượt**, **rãnh dán nỉ đỏ + bậc vát 45°**, **cặp loa stereo âm vỏ kèm buồng cộng hưởng**, **khe giá đỡ điện thoại / iPad âm vỏ nghiêng 10°**) và bổ sung **2 nâng cấp cơ khí – quang học lớn** trong khi vẫn **tương thích cơ khí 100%** với toàn bộ tọa độ 37 switch, trục xoay `Ø3 mm`, màn hình TFT LCD ILI9341 2.4", 5 nút chức năng `12×12 mm`, cổng USB-C / jack 3.5 mm mặt sau, và nắp đáy `BottomCover`:

1. **Hệ thống gá giữ PCB nhựa chuyên dụng & Trụ chống võng (Keyboard PCB + Main MCU PCB + Kẹp dây C-Clip)**.
2. **Hệ thống LED dẫn hướng học đàn Parametric (`enable_key_led` / `led_mode`)** với 37 cửa sổ khuếch tán phẳng mặt phím (22 phím trắng + 15 phím đen) và khung vách ngăn quang học 37 khoang `KeyLedBaffle` chống lọt sáng tuyệt đối giữa các phím kế cận.

---

## 1. Thông số tổng thể & Nâng cấp V2 → V3

- **Kích thước bao thân vỏ (`TopShell`)**: `506 × 185 × 36 mm` (yếm trước hạ bậc xuống `26.0 mm`, đỉnh phím đen `39.5 mm`)
- **Độ dày thành vỏ**: `2.5 mm`, bo tròn cạnh ngoài bán kính `6.0 mm` (cạnh trước yếm phím bo công thái học `R = 2.0 mm`)
- **Các đặc điểm V2 được bảo toàn 100%**:
  - **Yếm phím trước hạ bậc (`front_lip_z = 26.0 mm`)**, mặt trong `Z = 23.5 mm`, kèm gân tăng cứng dọc `1.8 × 3.5 mm` (`Z = 20.0..23.5 mm`).
  - **Má đàn piano (`cheek_w = 11.0 mm`, `X = ±242..±253 mm`)** giữ nguyên lỗ luồn trục `Ø3.2 mm` tại `(X = +253, Y = +11, Z = 29)`.
  - **Bậc chuyển console & rãnh nỉ đỏ** (`3.0 × 1.5 mm` tại `Y = +6.5..+9.5 mm`, bậc vát 45° tại `Y = +11.0 mm`).
  - **22 phím trắng kiểu Waterfall** (`Z_skirt = 27.5 mm`, mấu móc giữ phím `Z = 21.8..23.2 mm`) & **15 phím đen** (`Z_top = 39.5 mm`).
  - **Hệ thống loa Stereo đối xứng tại `(±185.0, +52.0) mm`**: hốc lưới stadium `64 × 32 mm`, buồng cộng hưởng kín `ID = 40.4 mm` (`Z = 26.5..33.5 mm`), 4 trụ M2 mỗi bên.
  - **Khe giá đỡ điện thoại / iPad âm vỏ (`220 × 12 × 13 mm`, nghiêng sau `10°`, máng kín nước `Z_bottom = 20.8 mm`)** kèm hốc vát vuốt cạnh trước `60 × 3.5 mm`.
- **Các nâng cấp mới trong V3**:
  - **Khung gá & chống võng Keyboard PCB (`TopShell` + `BottomCover`)**:
    - Giữ nguyên 6 trụ M3 (`X = -220, 0, +220`, `Y = -86.5, +19.0`, `Z = 20.0 mm`); bổ sung **4 trụ đệm trung gian không vít** tại `X = ±110.0 mm, Y = -86.5 / +19.0 mm` (`Z = 20.0 mm`).
    - Bổ sung **2 chốt định vị vát đầu (`Ø2.4 mm`)** tại `X = ±232.0 mm, Y = -35.0 mm` (treo từ cầu gá thành má đàn ở `Z = 24.3..27.3 mm`, xuyên qua lỗ định vị `KeyLedBaffle` và vươn xuống từ `Z = 20.0 → 18.0 mm` có đầu côn dẫn hướng), cùng **4 gân định vị chữ L** ôm 4 góc bao `484 × 112 mm` (xuống `Z = 18.0 mm`).
    - Bổ sung **4 ngàm gài snap-fit đàn hồi** (`snap_clip_t = 1.6 mm`, móc `snap_overhang = 1.0 mm` bắt mặt dưới PCB `Z = 18.4 mm`) tại `(±110.0, +22.5)` và `(±242.0, -33.5)`.
    - **8 trụ chống võng trên `BottomCover`** (`Ø7.0 mm` kèm 4 gân tam giác tăng cứng ở chân, đỉnh trụ tại `Z = 18.2 mm` chừa khe `kb_support_clearance = 0.2 mm` dưới đáy Keyboard PCB `Z = 18.4 mm`) đặt hoàn toàn trong vùng trống linh kiện tại `Y = -78.0 mm` và `Y = -6.0 mm`, `X = -165, -55, +55, +165 mm`.
  - **Khung gá Main MCU PCB & Kẹp đi dây (`BottomCover`)**:
    - Giữ nguyên 4 trụ M3 (`X = +145, +205`, `Y = +35, +75`, mặt trụ `Z = 7.5 mm`, mặt trên PCB tại `Z = 9.1 mm`).
    - Bổ sung **4 tường định vị chữ L** (`2.0 mm`, cao `Z = 2.5..10.5 mm`, khe lắp `0.3 mm`) ôm bao `70 × 50 mm` quanh `(X = +175, Y = +55)`.
    - Bổ sung **2 ngàm snap-fit tháo lắp không cần vít** đối xứng ở cạnh trái/phải (`X = +140, +210, Y = +55`, đỉnh ngàm `Z = 11.1 mm`, chừa khoảng thoáng **`15.4 mm`** dưới đáy buồng loa phải `Z = 26.5 mm`).
    - Bổ sung **2 kẹp dây chữ C hở trên** (`rãnh trong 8 × 4 mm`) tại `(X = +115.0, Y = +32.0)` và `(X = +128.0, Y = +18.0)` dẫn gọn cáp ribbon/JST giữa Main PCB, Keyboard PCB và dây tín hiệu LED.
  - **Hệ thống LED dẫn hướng từng phím (`enable_key_led = 1`, `led_mode = "in_key"`)**:
    - **22 cửa sổ khuếch tán phím trắng (`WhiteKeyDiffuser_1`..`22`)**: khoét hốc bo góc `6.0 × 12.0 mm (R = 1.5 mm)` tại `(X_wk, Y = -53.5 mm)` kèm bậc chặn trong `0.8 mm` ở `Z = 34.5 mm`; thanh khuếch tán lắp phẳng mặt phím (`Z = 36.0 mm`, khe lắp `0.15 mm`), ống dẫn sáng kéo xuống `Z = 25.5 mm`.
    - **15 thanh khuếch tán phím đen (`BlackKeyDiffuser_1`..`20`)**: khoét rãnh bo góc `4.0 × 14.0 mm (R = 1.2 mm)` tại `(X_bk, Y = -20.0 mm)` kèm bậc chặn trong `0.8 mm` ở `Z = 38.0 mm`; thanh khuếch tán lắp phẳng đỉnh phím đen (`Z = 39.5 mm`, khe lắp `0.15 mm`), ống dẫn sáng kéo xuống `Z = 25.5 mm`.
    - **Khung vách ngăn quang học 37 khoang (`KeyLedBaffle`)**: 1 chi tiết in nhựa đen nhám nằm trên mặt Keyboard PCB (`Z = 20.0..24.0 mm`), định vị vào 2 chốt `Ø2.4 mm` tại `(±232.0, -35.0)` qua lỗ `Ø2.6 mm`, gồm **37 ống khói cách ly sáng** (`lòng 7.5 × 9.5 mm`, thành `1.2 mm`) và **37 cửa sổ thoát switch `10 × 10 mm`**; khoảng hở tĩnh tới đuôi thanh khuếch tán là **`1.50 mm`** (thoáng hoàn toàn ngay cả khi ấn hết hành trình phím).
    - **Tùy chọn thanh dẫn sáng console (`led_mode` = `"guide_bar"` hoặc `"both"`)**: có sẵn trong thư mục timeline `KeyLED_GuideBar` (mặc định đang **suppressed** ở chế độ `"in_key"` để bảo toàn rãnh nỉ đỏ `3.0 × 1.5 mm`; chỉ cần bỏ suppress thư mục `KeyLED_GuideBar` trong SolidCraft để mở rộng rãnh `Y = +8.5 mm` thành kênh `484 × 5.0 mm` kèm thanh dẫn sáng 37 ô `ConsoleLedBar`).
- **Số chi tiết (bodies)** ở cấu hình mặc định (`in_key`): **`78` chi tiết kín (`closed: true`)**:
  - `1` Vỏ trên (`TopShell`)
  - `1` Nắp đáy (`BottomCover`)
  - `1` Thanh trục xoay (`PivotRod`)
  - `22` Phím trắng có hốc LED (`WhiteKey_1`..`WhiteKey_22`)
  - `15` Phím đen có rãnh LED (`BlackKey_1`, `BlackKey_2`, `BlackKey_4`, ..., `BlackKey_20`)
  - `22` Thanh khuếch tán phím trắng (`WhiteKeyDiffuser_1`..`WhiteKeyDiffuser_22`)
  - `15` Thanh khuếch tán phím đen (`BlackKeyDiffuser_1`, ..., `BlackKeyDiffuser_20`)
  - `1` Khung vách ngăn quang học 37 khoang (`KeyLedBaffle`)
- **Kiểm tra va chạm (`inspect.interference`)**: **`0` va chạm** trên toàn bộ **`78` body** (`checked: 78`, `unchecked: []`, `budget_exceeded: false`), cũng như `0` va chạm khi bật thêm `ConsoleLedBar` (`79` body).

---

## 2. Danh sách file 3D & nguồn Parametric đã xuất

| File | Nội dung | Dung lượng | Ghi chú in 3D (V3) |
|---|---|---|---|
| `piano_37_top_shell.stl` | Vỏ trên V3 (`TopShell`) kèm khung gá Keyboard PCB, chốt định vị & 4 ngàm snap-fit | `11,824,984` bytes | **In úp mặt điều khiển (`Z = 36 mm`) xuống bàn in**: bật **Tree/Snug Support** đỡ vùng yếm trước hạ bậc, 2 dốc má đàn và 2 cầu chốt định vị tại `X = ±232, Y = -35`. Các trụ, gân chữ L và 4 ngàm snap-fit hướng thẳng lên nên in sắc nét. |
| `piano_37_bottom_cover.stl` | Nắp đáy V3 (`BottomCover`) + 8 trụ chống võng + khung & ngàm MCU + 2 kẹp dây C-Clip | `2,149,284` bytes | In phẳng mặt đáy (`Z = 0`) xuống bàn in, hầu như không cần support (gờ móc ngàm MCU `1.0 mm` và môi C-clip `2.0 mm` bắc cầu trực tiếp). |
| `piano_37_white_keys.stl` | Bộ `22` phím trắng rời kiểu waterfall có hốc đèn LED & bậc chặn `0.8 mm` | `26,283,684` bytes | In nhựa trắng/trắng ngà; bật support nhẹ (Snug/Tree) cho mấu móc hạ thấp (`Z = 21.8..23.2`), tai bản lề và chốt nhấn. |
| `piano_37_black_keys.stl` | Bộ `15` phím đen rời có rãnh đèn LED & bậc chặn `0.8 mm` | `26,163,284` bytes | In nhựa đen nhám (cản sáng tốt), support nhẹ cho tai bản lề & chốt nhấn. |
| `piano_37_led_diffusers.stl` | Trọn bộ `37` thanh khuếch tán ánh sáng (`22` trắng + `15` đen) | `26,479,584` bytes | **In nhựa trong suốt / trắng sữa (Clear hoặc Milky-White PLA/PETG)**, 100% infill (hoặc 3–4 wall + concentric infill), đặt úp mặt phẳng đỉnh phím xuống bàn in mịn (Smooth PEI) để mặt khuếch tán phẳng đẹp như gương. |
| `piano_37_led_baffle.stl` | Khung vách ngăn quang học 37 khoang (`KeyLedBaffle`, `478 × 59.5 × 4.0 mm`) | `2,347,184` bytes | **In nhựa đen nhám (Matte Black PLA/PETG)** để hấp thụ ánh sáng lạc tuyệt đối; đặt phẳng mặt đáy (`Z = 20 mm`) lên bàn in, **không cần support**. |
| `piano_37_full_assembly.3mf` | Toàn bộ cụm `78` chi tiết V3 (có gán màu vật liệu & độ mờ khuếch tán) | `10,997,728` bytes | Dùng xem lắp ráp hoặc tách từng chi tiết trong slicer (Bambu Studio / OrcaSlicer / PrusaSlicer). |
| `piano_37_full_assembly.sc` | File nguồn CAD parametric SolidCraft V3 | `17,651,477` bytes | Chứa đầy đủ `83` biến parametric (gồm `23` biến mới cho PCB Retention & Key LED) và 3 thư mục timeline (`PCB_Retention`, `KeyLED_InKey`, `KeyLED_GuideBar`). |

> Lưu ý: Chiều dài `506 mm` vượt khổ bàn in phổ thông (`220–256 mm`). Có thể cắt đôi `TopShell`, `BottomCover` và `KeyLedBaffle` theo mặt phẳng giữa (`X = 0`) trong slicer kèm chốt định vị/dowel.

---

## 3. Danh sách linh kiện (BOM)

### Điện tử, Âm thanh & Hệ thống LED học đàn
- **37 × Tactile Switch `6×6×5 mm`** (chân cắm hoặc dán, tổng chiều cao `5.0 mm`)
- **37 × Diode `1N4148`** (mắc ma trận phím chống ghosting, vd `6×7` dùng `13` GPIO)
- **37 × LED RGB SMD định địa chỉ `WS2812B-3535`** (hoặc **`SK6812 Mini-E` / `SK6812-3535`** kích thước `3.5 × 3.5 mm`, nối tiếp 1 dây dữ liệu `DIN → DOUT` theo thứ tự `C3 → C6`)
- **37 × Tụ lọc gốm `100 nF` (0603/0805)** (đặt sát chân `VDD–GND` của mỗi LED để ổn định nguồn)
- **1 × Điện trở `330 Ω`** (mắc nối tiếp trên đường tín hiệu `DIN` đầu chuỗi LED) + tùy chọn **1 × Tụ hóa `470–1000 µF / 6.3V–10V`** trên nguồn `5V` cấp chuỗi LED
- **5 × Tactile Switch `12×12×7.3 mm`** + **5 × Nắp tròn `Ø12 mm`** (Config, Up, Down, Menu, Select)
- **1 × Module màn hình TFT LCD ILI9341 2.4 inch SPI** (lỗ bắt vít `71.0 × 36.5 mm`, cửa sổ `51.0 × 38.5 mm`)
- **2 × Loa tròn mỏng `Ø40 mm`, `8Ω 2W–3W`** (chiều dày `≤ 7–10 mm`, lắp vào vòng cộng hưởng `ID = 40.4 mm` tại `(±185, +52) mm`)
- **1 × Module khuếch đại âm thanh stereo** (vd: `PAM8403` hoặc `2× MAX98357A`)
- **1 × Bo mạch vi điều khiển (MCU)** (ESP32 / RP2040 / STM32... kích thước bao tối đa `70 × 50 mm`, lưới lỗ bắt vít `60 × 40 mm`)
- **1 × Cổng USB-C** + **1 × Jack 3.5 mm** (mặt sau vỏ)
- **1 × Pin Li-Po 1S / 18650 + mạch sạc** (khoang trái dưới loa trái, chiều cao trống `24.0 mm`)

### Cơ khí, Ốc vít & Hoàn thiện
- **1 × Thanh trục tròn `Ø3.0 mm × 499 mm`** (inox, thép mạ hoặc sợi carbon)
- **8 × Vít M3 đầu bằng (Countersunk)** dài `6–8 mm` (bắt `BottomCover` vào `TopShell`)
- **12–16 × Vít M3 đầu dù/trụ** (lỗ mồi `Ø2.8 mm`):
  - `3` vít `M3×4 mm` cho hàng trụ trước Keyboard PCB *(lỗ sâu tối đa `4.5 mm`)*
  - `3` vít `M3×5–6 mm` cho hàng trụ sau Keyboard PCB
  - `4` vít `M3×4–5 mm` cho màn hình LCD 2.4"
  - `2` vít `M3×5–6 mm` cho PCB 5 nút nhấn
  - `0–4` vít `M3×5–6 mm` cho PCB MCU *(tùy chọn bổ sung lực kẹp cùng 2 ngàm snap-fit tích hợp)*
- **4–8 × Vít `M2×5 mm`** (kẹp 2 loa `Ø40 mm`)
- **1 × Dải vải nỉ đỏ trang trí** (`3.0 × 1.5 × 484 mm`, dùng cho chế độ `led_mode = "in_key"`)
- **Tùy chọn**: `8` miếng đệm xốp EVA mỏng `Ø6 × 0.2–0.5 mm` dán lên đỉnh 8 trụ chống võng trên `BottomCover` để triệt tiêu rung động khi đánh mạnh.

---

## 4. Bảng tọa độ thiết kế PCB & Lắp ghép (Gốc tâm X/Y, đáy vỏ tại `Z = 0`)

> **Quy ước trục**: `X` trái (`-253`) → phải (`+253`); `Y` mép trước (`-92.5`) → mép sau (`+92.5`); `Z` mặt đáy ngoài (`0`) → mặt điều khiển (`+36.0 mm`).

### 4.1. PCB Bàn phím 37 phím (`484.0 × 112.0 × 1.6 mm`, mặt trên `Z = 20.0 mm`, mặt dưới `Z = 18.4 mm`)
- **Đường bao ngoài PCB**:
  - `X ∈ [-242.0, +242.0] mm` (`kb_pcb_w = 484.0 mm`)
  - `Y ∈ [-89.5, +22.5] mm` (`kb_pcb_h = 112.0 mm`, tâm `kb_pcb_y_center = -33.5 mm`)
- **6 lỗ bắt vít M3 trên PCB (`Ø3.2–3.4 mm`)**:
  - `X = -220.0, 0.0, +220.0 mm` tại hàng trước `Y = -86.5 mm` (lỗ mồi sâu `4.5 mm`) và hàng sau `Y = +19.0 mm` (lỗ mồi sâu `8.0 mm`).
- **2 lỗ định vị PCB không mạ (NPTH `Ø2.6 mm`)**:
  - **`X = -232.0 mm, Y = -35.0 mm`** và **`X = +232.0 mm, Y = -35.0 mm`** *(khớp với 2 chốt định vị vát đầu `Ø2.4 mm` của `TopShell` và 2 lỗ `Ø2.6 mm` của `KeyLedBaffle`)*.
- **4 vùng tì đệm trung gian trên mặt trên PCB (`keepout` đường kính `Ø6.5 mm`)**:
  - `X = ±110.0 mm`, `Y = -86.5 mm` và `Y = +19.0 mm`.
- **4 vùng móc ngàm snap-fit ở mép dưới PCB (`keepout` sâu `1.5 mm` từ mép)**:
  - Mép sau: `X = ±110.0 mm` (`±4.5 mm`), `Y = +22.5 mm`.
  - Mép hông: `X = ±242.0 mm`, `Y = -33.5 mm` (`±4.5 mm`).
- **8 vùng tì trụ chống võng mặt dưới PCB (`keepout` linh kiện chân cắm đường kính `Ø8.0 mm`)**:
  - Hàng trước: **`Y = -78.0 mm`** tại `X = -165.0, -55.0, +55.0, +165.0 mm`
  - Hàng sau: **`Y = -6.0 mm`** tại `X = -165.0, -55.0, +55.0, +165.0 mm`
  - *(Đỉnh 8 trụ trên `BottomCover` ở `Z = 18.2 mm`, cách mặt dưới PCB `0.2 mm`, hoàn toàn tách biệt khỏi chân hàn switch `Y = -64 / -38` và LED `Y = -53.5 / -20.0`.)*

### 4.2. Bảng tọa độ đầy đủ 37 Tactile Switch & 37 SMD RGB LED (`WS2812B-3535` / `SK6812 Mini-E`)

- **Công thức 22 phím trắng** (`i = 0..21`): `X_wk = -231.0 + i × 22.0 mm`, Switch tại **`Y = -64.0 mm`**, SMD RGB LED tại **`Y = -53.5 mm`**.
- **Công thức 15 phím đen** (`b = 0..19`, bỏ qua `b ∈ {2, 6, 9, 13, 16}`): `X_bk = -220.0 + b × 22.0 mm`, Switch tại **`Y = -38.0 mm`**, SMD RGB LED tại **`Y = -20.0 mm`**.

| # (Chromatic) | Nốt | Loại phím | Body Key / Diffuser | Tọa độ X (mm) | Switch Y (mm) | LED Y (mm) |
|---:|---|---|---|---:|---:|---:|
| 1 | `C3` | Trắng (`i=0`) | `WhiteKey_1` / `WhiteKeyDiffuser_1` | `-231.0` | `-64.0` | `-53.5` |
| 2 | `C#3` | Đen (`b=0`) | `BlackKey_1` / `BlackKeyDiffuser_1` | `-220.0` | `-38.0` | `-20.0` |
| 3 | `D3` | Trắng (`i=1`) | `WhiteKey_2` / `WhiteKeyDiffuser_2` | `-209.0` | `-64.0` | `-53.5` |
| 4 | `D#3` | Đen (`b=1`) | `BlackKey_2` / `BlackKeyDiffuser_2` | `-198.0` | `-38.0` | `-20.0` |
| 5 | `E3` | Trắng (`i=2`) | `WhiteKey_3` / `WhiteKeyDiffuser_3` | `-187.0` | `-64.0` | `-53.5` |
| 6 | `F3` | Trắng (`i=3`) | `WhiteKey_4` / `WhiteKeyDiffuser_4` | `-165.0` | `-64.0` | `-53.5` |
| 7 | `F#3` | Đen (`b=3`) | `BlackKey_4` / `BlackKeyDiffuser_4` | `-154.0` | `-38.0` | `-20.0` |
| 8 | `G3` | Trắng (`i=4`) | `WhiteKey_5` / `WhiteKeyDiffuser_5` | `-143.0` | `-64.0` | `-53.5` |
| 9 | `G#3` | Đen (`b=4`) | `BlackKey_5` / `BlackKeyDiffuser_5` | `-132.0` | `-38.0` | `-20.0` |
| 10 | `A3` | Trắng (`i=5`) | `WhiteKey_6` / `WhiteKeyDiffuser_6` | `-121.0` | `-64.0` | `-53.5` |
| 11 | `A#3` | Đen (`b=5`) | `BlackKey_6` / `BlackKeyDiffuser_6` | `-110.0` | `-38.0` | `-20.0` |
| 12 | `B3` | Trắng (`i=6`) | `WhiteKey_7` / `WhiteKeyDiffuser_7` | `-99.0` | `-64.0` | `-53.5` |
| 13 | `C4` | Trắng (`i=7`) | `WhiteKey_8` / `WhiteKeyDiffuser_8` | `-77.0` | `-64.0` | `-53.5` |
| 14 | `C#4` | Đen (`b=7`) | `BlackKey_8` / `BlackKeyDiffuser_8` | `-66.0` | `-38.0` | `-20.0` |
| 15 | `D4` | Trắng (`i=8`) | `WhiteKey_9` / `WhiteKeyDiffuser_9` | `-55.0` | `-64.0` | `-53.5` |
| 16 | `D#4` | Đen (`b=8`) | `BlackKey_9` / `BlackKeyDiffuser_9` | `-44.0` | `-38.0` | `-20.0` |
| 17 | `E4` | Trắng (`i=9`) | `WhiteKey_10` / `WhiteKeyDiffuser_10` | `-33.0` | `-64.0` | `-53.5` |
| 18 | `F4` | Trắng (`i=10`) | `WhiteKey_11` / `WhiteKeyDiffuser_11` | `-11.0` | `-64.0` | `-53.5` |
| 19 | `F#4` | Đen (`b=10`) | `BlackKey_11` / `BlackKeyDiffuser_11` | `0.0` | `-38.0` | `-20.0` |
| 20 | `G4` | Trắng (`i=11`) | `WhiteKey_12` / `WhiteKeyDiffuser_12` | `+11.0` | `-64.0` | `-53.5` |
| 21 | `G#4` | Đen (`b=11`) | `BlackKey_12` / `BlackKeyDiffuser_12` | `+22.0` | `-38.0` | `-20.0` |
| 22 | `A4` | Trắng (`i=12`) | `WhiteKey_13` / `WhiteKeyDiffuser_13` | `+33.0` | `-64.0` | `-53.5` |
| 23 | `A#4` | Đen (`b=12`) | `BlackKey_13` / `BlackKeyDiffuser_13` | `+44.0` | `-38.0` | `-20.0` |
| 24 | `B4` | Trắng (`i=13`) | `WhiteKey_14` / `WhiteKeyDiffuser_14` | `+55.0` | `-64.0` | `-53.5` |
| 25 | `C5` | Trắng (`i=14`) | `WhiteKey_15` / `WhiteKeyDiffuser_15` | `+77.0` | `-64.0` | `-53.5` |
| 26 | `C#5` | Đen (`b=14`) | `BlackKey_15` / `BlackKeyDiffuser_15` | `+88.0` | `-38.0` | `-20.0` |
| 27 | `D5` | Trắng (`i=15`) | `WhiteKey_16` / `WhiteKeyDiffuser_16` | `+99.0` | `-64.0` | `-53.5` |
| 28 | `D#5` | Đen (`b=15`) | `BlackKey_16` / `BlackKeyDiffuser_16` | `+110.0` | `-38.0` | `-20.0` |
| 29 | `E5` | Trắng (`i=16`) | `WhiteKey_17` / `WhiteKeyDiffuser_17` | `+121.0` | `-64.0` | `-53.5` |
| 30 | `F5` | Trắng (`i=17`) | `WhiteKey_18` / `WhiteKeyDiffuser_18` | `+143.0` | `-64.0` | `-53.5` |
| 31 | `F#5` | Đen (`b=17`) | `BlackKey_18` / `BlackKeyDiffuser_18` | `+154.0` | `-38.0` | `-20.0` |
| 32 | `G5` | Trắng (`i=18`) | `WhiteKey_19` / `WhiteKeyDiffuser_19` | `+165.0` | `-64.0` | `-53.5` |
| 33 | `G#5` | Đen (`b=18`) | `BlackKey_19` / `BlackKeyDiffuser_19` | `+176.0` | `-38.0` | `-20.0` |
| 34 | `A5` | Trắng (`i=19`) | `WhiteKey_20` / `WhiteKeyDiffuser_20` | `+187.0` | `-64.0` | `-53.5` |
| 35 | `A#5` | Đen (`b=19`) | `BlackKey_20` / `BlackKeyDiffuser_20` | `+198.0` | `-38.0` | `-20.0` |
| 36 | `B5` | Trắng (`i=20`) | `WhiteKey_21` / `WhiteKeyDiffuser_21` | `+209.0` | `-64.0` | `-53.5` |
| 37 | `C6` | Trắng (`i=21`) | `WhiteKey_22` / `WhiteKeyDiffuser_22` | `+231.0` | `-64.0` | `-53.5` |

- **Kiểm tra khoảng hở quang học & cơ khí quanh LED**:
  - Đáy ống dẫn sáng khuếch tán (`Z = 25.5 mm`) ↔ đỉnh `KeyLedBaffle` (`Z = 24.0 mm`): **`1.50 mm`** (thoáng hoàn toàn dưới hành trình ấn phím).
  - Hốc LED phím trắng (`Y = -59.5..-47.5`) ↔ chốt nhấn switch trắng (`Y = -66.25..-61.75`): **`2.25 mm`** (`3.20 mm` tới đuôi khuếch tán).
  - Rãnh LED phím đen (`Y = -27.0..-13.0`) ↔ chốt nhấn switch đen (`Y = -40.25..-35.75`): **`8.75 mm`** (`9.70 mm` tới đuôi khuếch tán).

### 4.3. Màn hình LCD 2.4", 5 Nút chức năng, Loa Stereo, Main MCU PCB & Kẹp dây
- **Màn hình LCD ILI9341 2.4" (`Z = 30.0 mm`)**: tâm `(-60.0, +48.0)`, cửa sổ `51.0 × 38.5 mm (R2.0)`, 4 trụ M3 tại `X = -95.5, -24.5`, `Y = +29.75, +66.25`.
- **PCB 5 nút `12×12 mm` (`Z = 27.0 mm`)**: tâm 5 nút tại `Y = +48.0`, `X = +20, +38, +56, +74, +92 mm`, 2 trụ M3 tại `X = +2.0, +110.0, Y = +48.0`.
- **2 Cụm loa Stereo (`TopShell`)**: tâm `(±185.0, +52.0)`, vòng cộng hưởng `ID = 40.4 mm / OD = 44.8 mm`, `Z = 26.5..33.5 mm`, 4 trụ M2 mỗi bên.
- **Main MCU PCB (`BottomCover`, bao `70 × 50 × 1.6 mm`, tâm `X = +175.0, Y = +55.0`)**:
  - 4 trụ M3 tại `X = +145.0, +205.0`, `Y = +35.0, +75.0`, mặt trụ `Z = 7.5 mm` → mặt trên PCB tại `Z = 9.1 mm`.
  - 4 tường định vị chữ L (`2.0 mm`, `Z = 2.5..10.5 mm`, lòng `70.6 × 50.6 mm` chừa khe `0.3 mm`).
  - 2 ngàm snap-fit tại `X = +140.0` và `+210.0 mm`, `Y = +55.0 mm`, mặt móc giữ tại `Z = 9.1 mm`, đỉnh ngàm `Z = 11.1 mm` → khoảng thoáng dọc dưới buồng loa phải (`Z = 26.5 mm`) là **`15.4 mm`** (`≥ 14 mm`).
- **2 Kẹp đi dây chữ C (`BottomCover`)**:
  - Tâm tại **`(X = +115.0, Y = +32.0)`** và **`(X = +128.0, Y = +18.0)`**, rãnh trong `8.0 × 4.0 mm` (`Z = 2.5..6.5 mm`), khe mở trên `4.0 mm` để gài dây ribbon/JST không cấn đáy Keyboard PCB (`Z = 18.4 mm`).
- **Cổng mặt sau & Trục xoay**: USB-C `(-150, +92.5, 14)` (`9.5 × 3.8 mm`), Jack 3.5 mm `(-125, +92.5, 14)` (`Ø6.5 mm`), lỗ trục xoay hông phải `(+253, +11, 29)` (`Ø3.2 mm`).
- **Khe giá đỡ điện thoại / iPad (`TopShell`)**: tâm `(0, +82.0)` tại `Z = 36.0`, lọt lòng `220 × 12 × 13 mm`, nghiêng sau `10°`, máng kín nước đáy ngoài `Z = 20.8 mm`, hốc vát vuốt giữa `60 × 3.5 mm`.
- **Nắp đáy (`BottomCover`)**: `500.5 × 179.5 × 2.5 mm (R3.25)`, 8 lỗ vít M3 countersunk tại `X = -240, -80, +80, +240`, `Y = -86, +86`.

---

## 5. Hướng dẫn lắp ráp (V3)

1. **Làm sạch support & thông lỗ trục**:
   - Tháo sạch support ở vùng yếm trước, má đàn và 2 cầu chốt định vị của `TopShell`, cùng vùng mấu móc trên phím trắng. Dùng mũi khoan tay `Ø3.1–3.2 mm` thông nhẹ qua 4 gối đỡ trục và 37 tai bản lề.
2. **Gài 37 thanh khuếch tán LED vào phím**:
   - Ấn từng thanh **`WhiteKeyDiffuser_1`..`22`** từ mặt trên phím trắng xuống cho tới khi vai trên tì sát bậc chặn `0.8 mm` (`Z = 34.5 mm`) và phẳng tuyệt đối với mặt phím (`Z = 36.0 mm`).
   - Ấn từng thanh **`BlackKeyDiffuser_1`..`20`** từ mặt trên phím đen xuống sát bậc chặn `Z = 38.0 mm`, phẳng với đỉnh phím (`Z = 39.5 mm`). Nếu khe lắp hơi lỏng do sai số máy in, chấm 1 giọt nhỏ keo CA/UV ở cạnh dưới bậc chặn.
3. **Dán nỉ đỏ, lắp 2 loa stereo & lắp 37 phím lên `TopShell`**:
   - Dán dải nỉ đỏ `3 × 1.5 × 484 mm` vào rãnh sau phím; lắp 2 loa `Ø40 mm` vào 2 vòng cộng hưởng và siết vít `M2×5 mm`.
   - Đưa lần lượt 37 phím đã gắn khuếch tán vào cửa sổ phím, xỏ thanh trục `PivotRod` (`Ø3 × 499 mm`) từ lỗ hông phải xuyên qua toàn bộ 37 phím tới thành chặn trái rồi bịt lỗ.
4. **Đặt khung vách ngăn `KeyLedBaffle` & gài Keyboard PCB**:
   - Lật ngửa `TopShell`, thả **`KeyLedBaffle`** (mặt phẳng hướng lên trên về phía PCB, các ống khói quay xuống hướng về đuôi khuếch tán phím) lồng khớp vào **2 chốt định vị `Ø2.4 mm`** tại `X = ±232.0, Y = -35.0 mm`.
   - Đặt **Keyboard PCB** (đã hàn 37 switch + 37 LED RGB) lồng vào 2 chốt định vị và 4 góc gân chữ L, ấn đều tay để **4 ngàm snap-fit** (`X = ±110, Y = +22.5` và `X = ±242, Y = -33.5`) tách nhẹ và **tách-khóa** chặt mặt dưới PCB (`Z = 18.4 mm`).
   - Siết thêm 6 vít M3 (`M3×4 mm` cho 3 lỗ hàng trước, `M3×5–6 mm` cho 3 lỗ hàng sau) để cố định vĩnh viễn.
5. **Lắp màn hình LCD, 5 nút, Main MCU PCB & đi dây gọn**:
   - Bắt màn hình ILI9341 2.4" (`4 × M3×4–5 mm`) và PCB 5 nút (`2 × M3×5–6 mm`) lên `TopShell`.
   - Đặt **Main MCU PCB** (`70 × 50 mm`) lọt vào khung 4 góc chữ L trên `BottomCover`, ấn nhẹ xuống cho **2 ngàm snap-fit** tại `X = +140 / +210` gài chặt mép trên PCB (`Z = 9.1 mm`); có thể bắt thêm 4 vít `M3×5 mm` nếu muốn cố định kép.
   - Luồn bó dây ribbon/JST (ma trận phím + dây `5V / GND / DIN` của 37 LED) qua **2 kẹp dây chữ C** tại `(115, 32)` và `(128, 18)` để dây nằm gọn dưới đáy nắp, tránh bị kẹt bởi 8 trụ chống võng.
   - Tùy chọn dán 8 miếng xốp EVA mỏng `0.2–0.5 mm` lên đỉnh 8 trụ chống võng, úp `BottomCover` lọt lòng vào `TopShell` và vặn 8 vít M3 đầu bằng từ dưới lên.

---

## 6. Bảng biến Parametric trong SolidCraft (V3)

### Biến thân vỏ, phím, loa & khe giá đỡ (V2)
| Biến | Giá trị mặc định | Ý nghĩa |
|---|---|---|
| `L`, `D`, `H`, `wall`, `R_outer` | `506`, `185`, `36`, `2.5`, `6 mm` | Kích thước bao, thành vỏ & bo góc ngoài |
| `front_lip_z`, `front_lip_y_inner` | `26.0 mm`, `-80.5 mm` | Cao độ & mép trong yếm phím trước hạ bậc |
| `cheek_w`, `console_step_y` | `11.0 mm`, `11.0 mm` | Chiều rộng má đàn & ranh giới mặt điều khiển |
| `wk_skirt_bottom_z`, `pcb_front_hole_depth` | `27.5 mm`, `4.5 mm` | Đáy váy waterfall & độ sâu lỗ mồi hàng trước |
| `spk_x`, `spk_y`, `spk_d`, `spk_ring_h`, `spk_ring_wall` | `185`, `52`, `40.4`, `7.0`, `2.2 mm` | Cụm loa stereo & vòng buồng cộng hưởng `Ø40 mm` |
| `grille_w`, `grille_h`, `grille_recess`, `grille_slot_w`, `grille_slot_pitch` | `64`, `32`, `0.6`, `2.0`, `4.0 mm` | Hốc lưới loa stadium & 13 khe thoát âm |
| `felt_groove_w`, `felt_groove_d` | `3.0 mm`, `1.5 mm` | Rãnh dán nỉ đỏ sau đuôi phím |
| `wk_w`, `wk_gap`, `wk_pitch`, `wk_len` | `21`, `1`, `22`, `85 mm` | Thông số phím trắng |
| `bk_w`, `bk_len`, `bk_rise` | `12`, `52`, `3.5 mm` | Thông số phím đen |
| `rod_d`, `rod_hole_d`, `rod_y`, `rod_z` | `3.0`, `3.2`, `11`, `29 mm` | Thanh trục xoay & tâm lỗ trục |
| `pcb_z`, `sw_h`, `sw_gap`, `pin_d` | `20`, `5`, `0.3`, `4.5 mm` | Cao độ Keyboard PCB, tactile switch & chốt nhấn |
| `lcd_w`, `lcd_h`, `lcd_x`, `lcd_y`, `lcd_z` | `51`, `38.5`, `-60`, `48`, `30 mm` | Màn hình TFT LCD ILI9341 2.4" |
| `btn_d`, `btn_pitch`, `btn_pcb_z` | `12.8`, `18`, `27 mm` | 5 nút nhấn `12×12 mm` |
| `usbc_w`, `usbc_h`, `jack_d` | `9.5`, `3.8`, `6.5 mm` | Cổng USB-C & jack 3.5 mm mặt sau |
| `cover_t`, `cover_gap` | `2.5 mm`, `0.25 mm` | Độ dày & khe hở nắp đáy `BottomCover` |
| `stand_w`, `stand_t`, `stand_depth`, `stand_tilt_deg`, `stand_y_top`, `stand_wall`, `stand_back_lip_h`, `stand_notch_w`, `stand_notch_d` | `220`, `12`, `13 mm`, `10°`, `82`, `2.2`, `0`, `60`, `3.5 mm` | Khe giá đỡ điện thoại / iPad âm vỏ kín nước |

### Biến mới V3 — Gá PCB, Chống võng & Hệ thống LED dẫn hướng
| Biến | Giá trị mặc định | Ý nghĩa |
|---|---|---|
| `pcb_t` | `1.6 mm` | Độ dày chuẩn FR4 của Keyboard PCB và Main MCU PCB |
| `kb_pcb_w`, `kb_pcb_h`, `kb_pcb_y_center` | `484.0`, `112.0`, `-33.5 mm` | Đường bao Keyboard PCB (mặt trên `Z = 20.0`, mặt dưới `Z = 18.4 mm`) |
| `kb_support_clearance` | `0.2 mm` | Khe hở dọc giữa đỉnh 8 trụ chống võng `BottomCover` (`Z = 18.2`) và đáy Keyboard PCB (`Z = 18.4`) |
| `mcu_pcb_w`, `mcu_pcb_h` | `70.0 mm`, `50.0 mm` | Đường bao Main MCU PCB tại tâm `(+175, +55)`, mặt trên `Z = 9.1 mm` |
| `snap_clip_t`, `snap_overhang` | `1.6 mm`, `1.0 mm` | Độ dày thân & độ vươn móc của các ngàm snap-fit giữ PCB |
| `enable_key_led` | `1` (`True`) | Bật/tắt tổng hệ thống LED dẫn hướng (trong SolidCraft, bật/tắt bằng suppress thư mục `KeyLED_InKey` / `KeyLED_GuideBar`) |
| `led_mode` | `"in_key"` | Chế độ LED hỗ trợ: `"in_key"` (mặc định), `"guide_bar"`, hoặc `"both"` |
| `wk_led_y`, `bk_led_y` | `-53.5 mm`, `-20.0 mm` | Tọa độ Y của 22 LED phím trắng và 15 LED phím đen trên Keyboard PCB |
| `wk_diff_w`, `wk_diff_l`, `wk_diff_r` | `6.0`, `12.0`, `1.5 mm` | Kích thước & bán kính bo cửa sổ khuếch tán phím trắng |
| `bk_diff_w`, `bk_diff_l`, `bk_diff_r` | `4.0`, `14.0`, `1.2 mm` | Kích thước & bán kính bo thanh khuếch tán phím đen |
| `diff_fit_gap` | `0.15 mm` | Khe hở ép khít theo bán kính cho 37 thanh khuếch tán |
| `diff_bottom_z` | `25.5 mm` | Cao độ đáy đuôi ống dẫn sáng (hở `1.50 mm` trên đỉnh `KeyLedBaffle`) |
| `baffle_h`, `baffle_wall` | `4.0 mm`, `1.2 mm` | Chiều cao (`Z = 20..24 mm`) & độ dày thành 37 ống khói cách ly quang học `KeyLedBaffle` |
