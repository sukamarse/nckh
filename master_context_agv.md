# TÀI LIỆU KIẾN TRÚC HỆ THỐNG ROBOT AGV (MASTER CONTEXT)
*Lưu ý cho AI: Đọc kỹ tài liệu này trước khi tạo code hoặc hướng dẫn thực thi.*

## 1. TỔNG QUAN DỰ ÁN
Dự án chế tạo Robot Tự hành (AGV) dò line và điều hướng qua thẻ RFID tại giao lộ. 
- **Core Framework:** ROS 2 Humble trên Ubuntu 22.04 LTS.
- **Tính năng:** Bám line thẳng (PID), nhận diện giao lộ (RFID) để chuyển hướng theo lộ trình cấu hình trước, theo dõi realtime qua Web Dashboard.

## 2. KIẾN TRÚC PHẦN CỨNG (Phân lớp Rõ ràng)

### 2.1. Cụm Trung Tâm (Cấu trúc "Sandwich")
Cụm điều khiển chính được xếp chồng lên nhau thành 3 lớp gọn gàng:
- **Tầng dưới cùng:** Mạch **UPS HAT (Pogo Pin)** chứa 2 pin 18650. Nuôi điện 5V siêu sạch cho toàn bộ cụm trung tâm qua chân Pogo, giải phóng Header.
- **Tầng giữa:** **Raspberry Pi 4 (4GB)**. Bộ não chạy ROS 2.
- **Tầng trên cùng:** **Waveshare Motor Driver HAT**. Giao tiếp với Pi qua chuẩn **I2C**. Có chip PCA9685 tạo xung PWM phần cứng, điều khiển mạch cầu H (TB6612FNG) ra động cơ.

### 2.2. Trạm Cảm Biến & Động Cơ Ngoại Vi
- **Module Dò line TCRT5000 (5 mắt, Digital Output):** Mỗi mắt có comparator LM393 + biến trở chỉnh ngưỡng. Output dạng HIGH/LOW, nối trực tiếp vào 5 chân GPIO của Pi 4 (GPIO 17, 27, 22, 23, 24).
- **Cảm biến RFID RDM6300:** Đọc thẻ 125kHz, gửi mã thẻ lên Pi qua UART.
- **Cụm 4 Động cơ vàng TT:** Nối thẳng vào các cổng Motor của Waveshare Motor HAT.

### 2.3. Kiến trúc Nguồn Điện Cách Ly (Dual Power)
- **Nguồn Logic (5V):** Do UPS HAT (2 cell 18650) lo liệu. Nuôi Pi 4, Motor HAT logic, cảm biến.
- **Nguồn Động Lực (7.4V):** Khay 2 pin 18650 nối tiếp -> Mạch BMS 2S -> Công tắc -> Cấp thẳng vào chân **VIN** của Waveshare Motor HAT để kéo động cơ.
*(Mass GND của hai hệ thống này tự động được hợp nhất trên board mạch của Motor HAT).*

## 3. GIAO THỨC KẾT NỐI (WIRING & PROTOCOL)

1. **Pi 4 <-> Waveshare Motor HAT:** Giao tiếp nội bộ qua I2C (SDA, SCL trên GPIO Header).
2. **Pi 4 <-> TCRT5000 (5 mắt):** Đọc trực tiếp 5 chân Digital Output qua GPIO (GPIO 17, 27, 22, 23, 24). Không cần giao thức, đọc mức logic HIGH/LOW.
3. **Pi 4 <-> RDM6300:** Giao tiếp qua UART3 (Chân GPIO 5-RX3 trên Pi nối vào TX của RFID). Baudrate: 9600.

## 4. KIẾN TRÚC PHẦN MỀM (ROS 2 NODES)

Hệ thống gồm 1 Package (`agv_robot`) chứa 4 Node độc lập viết bằng Python.

| Node Name | Chức năng | Topics Publish | Topics Subscribe |
| :--- | :--- | :--- | :--- |
| `rfid_node` | Lắng nghe UART3, đọc thẻ RFID, xử lý Debounce (2s). | `/rfid_tag` (String) | - |
| `motor_control` | Gửi lệnh I2C xuống PCA9685 trên HAT để quay motor. | - | `/cmd_pwm` (JSON) |
| `logic_core` | Đọc GPIO cảm biến line -> Chạy PID -> Sinh lệnh motor. Nhận RFID -> Đổi trạng thái -> Sinh lệnh rẽ. | `/cmd_pwm`, `/robot_state` | `/rfid_tag` |
| `web_bridge` | Client Socket.IO, bắn `/robot_state` lên Web Server. | - | `/robot_state` |

*Ghi chú cho Code Generation:*
- Node `logic_core` đọc trực tiếp 5 GPIO (dùng thư viện `gpiod` hoặc `RPi.GPIO`), tính weighted position từ 5 giá trị binary để chạy PID. Ví dụ: `00100` → vị trí 0 (giữa), `01100` → lệch trái nhẹ, `11000` → lệch trái nhiều.
- Dashboard dùng Node.js/Express + Socket.IO chạy dưới dạng background service trên Pi. Giao diện dùng HTML/JS thuần (Canvas).

## 5. DANH SÁCH VẬT TƯ (BOM) CHỐT HẠ
1. Raspberry Pi 4 Model B (4GB) x1
2. UPS HAT (Dạng Pogo Pin gắn dưới Pi) x1
3. Waveshare Motor Driver HAT (I2C) x1
4. Module RFID RDM6300 + Thẻ Tag 125kHz x1 bộ
5. Module Dò line TCRT5000 5 mắt (Digital Output) x1
6. Khung xe 4WD Smart Car + 4 Động cơ TT x1
7. Pin 18650 x4 viên (Loại dòng xả cao)
8. Đế pin 2S (Khay 2 viên) x1
9. Mạch BMS 2S x1
10. Phụ kiện: Trụ đồng M2.5/M3, Dây Jumper (Cái-Cái), Băng dính đen, Công tắc.

## 6. QUY TRÌNH THỰC THI (CHO SINH VIÊN)
- **Bước 1:** Lắp ráp cơ khí, setup khay pin 2S (Cơ bắp) và UPS HAT (Não bộ). Gắn các module thành dạng Sandwich.
- **Bước 2:** Cài Ubuntu 22.04 LTS, cấu hình Netplan (WiFi), SSH. Kích hoạt I2C, UART3 trong `/boot/firmware/config.txt`. Cài ROS 2 Humble.
- **Bước 3:** Lập trình ROS 2 (Viết từng Node theo kiến trúc Mục 4). Test lệnh I2C quay bánh xe. Test đọc GPIO cảm biến line.
- **Bước 4:** Lập trình Web Dashboard.
- **Bước 5:** Ra sa bàn, tinh chỉnh thông số Kp, Ki, Kd (PID) và thời gian chuyển hướng tại ngã tư. Dán RFID thực tế và nạp mã thẻ vào Route Table. Quay video báo cáo.
