# 🚗 Xe Tự Hành Dò Line PID & Tránh Vật Cản (ESP32)

Dự án thiết kế và chế tạo xe tự hành bám vạch đen trên nền trắng, sử dụng vi điều khiển **ESP32 (Dual-Core)**, thuật toán điều khiển **PID**, mạch cầu H **TB6612FNG**, cùng **giao diện Web UI trên điện thoại** giúp hiệu chuẩn cảm biến và tinh chỉnh thông số PID trực tiếp theo thời gian thực.

> **Đề tài:** Thiết kế và chế tạo xe tự hành bám vạch đen và tránh vật cản — Môn *Vi điều khiển và Ứng dụng* (Lớp 20261A, Bộ môn Kỹ thuật Điện – Điện tử, Trường Đại học Mỏ – Địa chất, 2026).

<p align="center">
  <img src="docs/images/robot_real.jpg" alt="Hình ảnh thực tế xe dò line ESP32" width="460"/>
</p>

---

## 📑 Mục lục

1. [Tính năng nổi bật](#-tính-năng-nổi-bật)
2. [Yêu cầu đường đua](#-yêu-cầu-đường-đua)
3. [Danh sách linh kiện (BOM)](#-danh-sách-linh-kiện-bom)
4. [Kiến trúc & Sơ đồ mạch](#-kiến-trúc--sơ-đồ-mạch)
5. [Bảng sơ đồ nối chân (Pinout)](#-bảng-sơ-đồ-nối-chân-pinout)
6. [Thuật toán điều khiển](#-thuật-toán-điều-khiển)
7. [File thiết kế khung xe in 3D (STL)](#-file-thiết-kế-khung-xe-in-3d-stl)
8. [Cấu trúc thư mục](#-cấu-trúc-thư-mục)
9. [Hướng dẫn cài đặt & nạp code](#-hướng-dẫn-cài-đặt--nạp-code)
10. [Hướng dẫn sử dụng & tinh chỉnh PID](#-hướng-dẫn-sử-dụng--tinh-chỉnh-pid)
11. [Nhóm thực hiện & Giấy phép](#-nhóm-thực-hiện--giấy-phép)

---

## ✨ Tính năng nổi bật

- **Bám vạch đen mượt mà bằng PID (500 Hz trên Core 1):** Chuẩn hóa tín hiệu cảm biến hồng ngoại (0–1000) kết hợp tính trọng tâm (Weighted Average) và tự động giảm tốc khi vào cua gấp.
- **Tự động hiệu chuẩn cảm biến (Auto-Calibrate):** Quét tự động ngưỡng Min (nền trắng) / Max (vạch đen) trong 2 giây và lưu thẳng vào bộ nhớ Flash (`Preferences`).
- **Xử lý vạch ngang & quay đầu 180°:** Tự động đếm vạch Start/Stop, quay đầu 180° tại vạch đích đầu tiên (vạch 2) và dừng hẳn khi về vạch xuất phát (vạch 3).
- **Tinh chỉnh không dây qua Web UI (Core 0):** ESP32 tự phát WiFi Access Point (`XeDoLine_PID`), cho phép dùng điện thoại theo dõi trạng thái 8 mắt cảm biến, sai số `error`, tốc độ 2 bánh và chỉnh `Kp / Ki / Kd / Base / Max` trực tiếp không cần nạp lại code.
- **Hỗ trợ mở rộng tránh vật cản:** Phần cứng tích hợp sẵn cảm biến tiệm cận hồng ngoại **E18-D80NK** (3–80 cm) ở đầu xe.

---

## 🏁 Yêu cầu đường đua

- **Kích thước sân:** `1.2 × 3 m`
- **Đường chạy:** Vạch đen rộng `3 cm` trên nền trắng (gồm đoạn thẳng, góc vuông, đường cong và vạch ngang hai đầu).
- **Vật cản tiêu chuẩn:** `D × R × C = 20 × 5 × 20 cm`.

<p align="center">
  <img src="docs/images/track_map.png" alt="Sơ đồ đường đua" width="320"/>
</p>

---

## 🛠️ Danh sách linh kiện (BOM)

| STT | Linh kiện | Thông số / Ghi chú | SL |
| :-: | --- | --- | :-: |
| 1 | **Vi điều khiển ESP32 DevKit** + Board mở rộng | 30/38 pin, 2 nhân (Core 0: WiFi/Web, Core 1: PID) | 1 |
| 2 | **Driver động cơ TB6612FNG** | Cầu H kép, PWM 20 kHz, hiệu suất cao hơn L298N | 1 |
| 3 | **Thanh cảm biến dò line 8 mắt hồng ngoại** | Loại tương tự QTR-8RC / TCRT5000 (dùng 6 mắt giữa ADC1) | 1 |
| 4 | **Cảm biến tiệm cận E18-D80NK** *(tùy chọn tránh vật cản)* | Khoảng cách phát hiện 3–80 cm, ngõ ra NPN | 1 |
| 5 | **Động cơ DC giảm tốc + Bánh xe** | Kèm gá động cơ và bánh tự lựa phía trước | 2 |
| 6 | **Pin LiPo 2S (7.4V)** + Công tắc nguồn | Cấp nguồn động lực trực tiếp cho `VM` của TB6612FNG | 1 |
| 7 | **Mạch hạ áp Buck LM2596** | Hạ áp từ 7.4V xuống **5.0V ổn áp** nuôi ESP32 & cảm biến | 1 |
| 8 | **Khung xe in 3D**, dây bus, ốc vít | Thiết kế gọn nhẹ, cân đối trọng tâm | 1 |

---

## 🔌 Kiến trúc & Sơ đồ mạch

### 1. Sơ đồ khối tổng thể hệ thống
![Sơ đồ khối tổng thể hệ thống](docs/images/block_diagram.png)

### 2. Sơ đồ nguyên lý toàn mạch
![Sơ đồ nguyên lý toàn mạch](docs/images/schematic.jpg)

### 3. Bản vẽ bố trí & đấu nối trên khung xe
![Bản vẽ bố trí và đấu nối chân](docs/images/wiring_layout.png)

---

## 📌 Bảng sơ đồ nối chân (Pinout)

### 1. Thanh cảm biến dò line (Từ trái sang phải: `D1 → D8`)

| Cảm biến | Chân ESP32 | Chế độ đọc | Trọng số (`sensor_distance`) | Ghi chú |
| :-: | :-: | :-: | :-: | --- |
| **D1** | `GPIO 25` | Digital | `-2800` | Có thể ngắt bỏ để tăng ổn định |
| **D2** | `GPIO 39 (VN)` | Analog (ADC1) | `-2000` | Cảm biến chính |
| **D3** | `GPIO 36 (VP)` | Analog (ADC1) | `-1200` | Cảm biến chính |
| **D4** | `GPIO 34` | Analog (ADC1) | `-400` | Cảm biến giữa trái |
| **D5** | `GPIO 35` | Analog (ADC1) | `+400` | Cảm biến giữa phải |
| **D6** | `GPIO 32` | Analog (ADC1) | `+1200` | Cảm biến chính |
| **D7** | `GPIO 33` | Analog (ADC1) | `+2000` | Cảm biến chính |
| **D8** | `GPIO 26` | Digital | `+2800` | Có thể ngắt bỏ để tăng ổn định |

> **Lưu ý:** Dùng các chân thuộc **ADC1** (`32, 33, 34, 35, 36, 39`) vì **ADC2 không hoạt động song song với WiFi** trên ESP32.

### 2. Driver động cơ TB6612FNG (PWM 20 kHz, độ phân giải 8-bit)

| Chân TB6612FNG | Chân ESP32 | Chức năng |
| :-: | :-: | --- |
| `AIN1` | `GPIO 16` | Chiều quay động cơ Trái (Motor A) |
| `AIN2` | `GPIO 17` | Chiều quay động cơ Trái (Motor A) |
| `PWMA` | `GPIO 5` | Tốc độ PWM động cơ Trái (Kênh LEDC 0) |
| `BIN1` | `GPIO 22` | Chiều quay động cơ Phải (Motor B) |
| `BIN2` | `GPIO 21` | Chiều quay động cơ Phải (Motor B) |
| `PWMB` | `GPIO 19` | Tốc độ PWM động cơ Phải (Kênh LEDC 1) |
| `STBY` | `GPIO 18` | Kích hoạt mạch cầu H (`HIGH` = hoạt động) |
| `VM` | Pin LiPo `7.4V` | Nguồn động lực cho 2 động cơ |
| `VCC` | `3.3V` | Nguồn logic từ ESP32 |
| `GND` | `GND chung` | Nối chung mass toàn mạch |

### 3. Cảm biến phát hiện vật cản *(tùy chọn)*

- **Phương án 1 — Cảm biến tiệm cận E18-D80NK** (như trên bản vẽ bố trí):

| Dây cảm biến | Kết nối | Ghi chú |
| :-: | :-: | --- |
| Dây Nâu (`VCC`) | `+5V` (từ LM2596) | Nguồn nuôi cảm biến |
| Dây Xanh (`GND`) | `GND chung` | Nối mass |
| Dây Đen (`OUT`) | `GPIO 27` | Cấu hình `INPUT_PULLUP`, mức `LOW` khi có vật cản |

- **Phương án 2 — Cảm biến siêu âm HC-SR04 qua mạch chuyển mức logic TXS0108E** (như trên sơ đồ nguyên lý):
  - `TRIG` → `GPIO 27`
  - `ECHO` → qua kênh `B1 → A1` của **TXS0108E** (chuyển 5V xuống 3.3V) → `GPIO 13`
  - `VCC` → `+5V`, `GND` → `GND chung`

---

## 🧠 Thuật toán điều khiển

### Nguyên lý cảm biến & tính sai số trọng tâm
- Nền trắng phản xạ mạnh tia hồng ngoại → giá trị ADC nhỏ; vạch đen hấp thụ tia → giá trị ADC lớn.
- Sau khi hiệu chuẩn, mỗi mắt được chuẩn hóa về thang `0..1000`. Sai số vị trí `error` được tính theo công thức trọng tâm:

$$\text{error} = \frac{\sum_{i=0}^{7} \text{valNorm}_i \times \text{distance}_i}{\sum_{i=0}^{7} \text{valNorm}_i}$$

- Từ `error`, bộ điều khiển PID tính lượng bù tốc độ cho hai bánh:
  - `spd_L = cur_base - pid`
  - `spd_R = cur_base + pid`
  - Khi cua gấp (`|error|` hoặc `|delta_error|` lớn), `cur_base` tự động giảm xuống để xe không bị văng khỏi line.

<p align="center">
  <img src="docs/images/sensor_principle.png" alt="Nguyên lý bố trí cảm biến" width="700"/>
</p>

### Lưu đồ thuật giải tổng thể
<p align="center">
  <img src="docs/images/flowchart.png" alt="Lưu đồ thuật giải hoạt động của xe dò line" width="560"/>
</p>

---

## 🖨️ File thiết kế khung xe in 3D (STL)

Toàn bộ các chi tiết vỏ và khung xe in 3D được lưu trong thư mục [`hardware/cad/`](hardware/cad/) (bấm trực tiếp vào từng file trên GitHub để xem mô hình 3D):

| File STL | Mô tả chi tiết |
| --- | --- |
| [`Tang1_KhungDuoi.stl`](hardware/cad/Tang1_KhungDuoi.stl) | Khung tầng 1 (tầng dưới) — gắn động cơ, hộp pin và thanh cảm biến dò line |
| [`Tang2_KhungTren.stl`](hardware/cad/Tang2_KhungTren.stl) | Khung tầng 2 (tầng trên) — lắp ESP32, driver TB6612FNG và mạch hạ áp LM2596 |
| [`TruNoi_M3x40.stl`](hardware/cad/TruNoi_M3x40.stl) | Trụ nối giữa tầng 1 và tầng 2 (dùng ốc M3×40) |
| [`NapPin_DuoiGam.stl`](hardware/cad/NapPin_DuoiGam.stl) | Nắp giữ pin LiPo 2S dưới gầm xe |
| [`ChanTruot_MuiXe.stl`](hardware/cad/ChanTruot_MuiXe.stl) | Chân trượt mũi xe phía trước |
| [`NapCheDay_MuiXe.stl`](hardware/cad/NapCheDay_MuiXe.stl) | Nắp che dây dẫn ở mũi xe |
| [`GiaCamBien_Phi18.stl`](hardware/cad/GiaCamBien_Phi18.stl) | Gá cảm biến tiệm cận **E18-D80NK** (đường kính Ø18 mm) |
| [`GiaCamBien_HCSR04.stl`](hardware/cad/GiaCamBien_HCSR04.stl) | Gá cảm biến siêu âm **HC-SR04** *(tùy chọn thay thế)* |

> **Gợi ý thông số in 3D:** Vật liệu **PLA** hoặc **PETG**, chiều cao lớp `0.2 mm`, độ đặc (infill) `20–30%`.

---

## 📂 Cấu trúc thư mục

```text
line-car/
├── docs/
│   └── images/               # Hình ảnh thực tế, sơ đồ khối, sơ đồ mạch & lưu đồ
├── hardware/
│   └── cad/                  # 8 file thiết kế khung vỏ xe in 3D (.stl)
├── src/
│   ├── main.cpp              # Chương trình chính (PID, hiệu chuẩn, đếm vạch, Web Server)
│   └── web_ui.h              # Giao diện HTML/JS/CSS nhúng trong PROGMEM
├── platformio.ini            # Cấu hình PlatformIO (esp32dev, Arduino, 115200 baud)
├── LICENSE                   # Giấy phép mã nguồn mở MIT
└── README.md                 # Tài liệu hướng dẫn này
```

---

## 💻 Hướng dẫn cài đặt & nạp code

Dự án được xây dựng bằng **PlatformIO** trên **VS Code**.

### Bước 1: Cài đặt môi trường
1. Cài đặt [Visual Studio Code](https://code.visualstudio.com/).
2. Trong VS Code, mở mục **Extensions** (`Ctrl + Shift + X`), tìm và cài đặt **PlatformIO IDE**.
3. Cài đặt driver USB-to-Serial cho ESP32 (thường là **CP2102** hoặc **CH340** tùy board).

### Bước 2: Tải mã nguồn
```bash
git clone https://github.com/nguyenchu484-dot/line-car.git
cd line-car
```
*(Hoặc bấm nút **Code → Download ZIP** ở góc trên trang GitHub rồi giải nén.)*

### Bước 3: Biên dịch và nạp vào ESP32
1. Mở thư mục `line-car` trong VS Code.
2. Cắm cáp USB nối ESP32 với máy tính.
3. Bấm biểu tượng mũi tên **Upload (`→`)** ở thanh công cụ phía dưới VS Code để biên dịch và nạp code.
4. *(Tùy chọn)* Mở **Serial Monitor** ở tốc độ **`115200 baud`** để xem log debug.

---

## 📱 Hướng dẫn sử dụng & tinh chỉnh PID

### Cách 1: Điều khiển qua điện thoại (Khuyên dùng)
1. Bật công tắc nguồn xe. ESP32 sẽ tự phát một mạng WiFi:
   - **Tên WiFi (SSID):** `XeDoLine_PID`
   - **Mật khẩu:** `12345678`
2. Dùng điện thoại kết nối vào WiFi trên (nếu máy báo *Không có Internet*, chọn **Giữ kết nối**).
3. Mở trình duyệt web và truy cập địa chỉ: **`http://192.168.4.1`**
4. Quy trình chạy thử nhanh:
   - **Bước 1 — Hiệu chuẩn (Calibrate):** Đặt xe nằm ngay trên vạch đen, bấm nút **Calibrate**. Xe sẽ tự động tiến/lùi trong 2 giây để quét giá trị trắng/đen và tự lưu vào Flash.
   - **Bước 2 — Tinh chỉnh PID:** Bắt đầu với `Kp = 180`, `Kd = 0`, `Ki = 0`, `Base = 160..200`. Tăng dần `Kp` cho đến khi xe bám line nhạy, sau đó tăng `Kd` để triệt tiêu dao động lắc ngang.
   - **Bước 3 — Lưu thông số:** Bấm **Save** để ghi các thông số PID vào Flash (tắt nguồn bật lại không bị mất).
   - **Bước 4 — Chạy / Dừng:** Bấm **Start** / **Stop**, hoặc bật **Đếm vạch** khi chạy đường đua có vạch quay đầu và vạch đích.

### Cách 2: Điều khiển nhanh qua Serial Monitor (`115200 baud`)
- Gửi ký tự `c` → Bắt đầu chạy (`START`).
- Gửi ký tự `s` → Dừng khẩn cấp (`STOP`).

---

## 👥 Nhóm thực hiện & Giấy phép

**Giảng viên hướng dẫn:** ThS. Nguyễn Tiến Sỹ  
**Đơn vị:** Bộ môn Kỹ thuật Điện – Điện tử, Trường Đại học Mỏ – Địa chất (Lớp `20261A`)

<p align="center">
  <img src="docs/images/team.jpg" alt="Nhóm thực hiện dự án xe dò line ESP32" width="540"/>
</p>

| STT | Họ và Tên | MSSV | Phân công công việc |
| :-: | --- | :-: | --- |
| 1 | **Nguyễn Hữu Đức** *(Trưởng nhóm)* | `2421060006` | Lập kế hoạch & phân công, thiết kế sơ đồ khối/nguyên lý, lập trình điều khiển trung tâm, hàn lắp & kiểm tra phần cứng |
| 2 | **Doãn Đình Dương** | `2421060333` | Thiết kế & bố trí linh kiện, tính toán nguồn, gia công khung cơ khí, thiết kế sơ đồ, hàn lắp & kiểm tra phần cứng |
| 3 | **Nguyễn Văn Dũng** | `2421060211` | Tổng hợp tài liệu & báo cáo, gia công cơ khí, hàn lắp & kiểm tra phần cứng |
| 4 | **Vũ Minh Duy** | `2421060549` | Chuẩn bị linh kiện, hỗ trợ lắp ráp cơ khí, làm sa bàn đường đua thử nghiệm, hàn lắp & kiểm tra phần cứng |

Dự án được phát hành theo giấy phép [MIT License](LICENSE) — mọi người có thể tự do tải về, học tập, tùy biến và chia sẻ lại.
