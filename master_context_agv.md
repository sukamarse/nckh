# TÀI LIỆU KIẾN TRÚC HỆ THỐNG ROBOT AGV (MASTER CONTEXT)
*Lưu ý cho AI: Đọc kỹ tài liệu này trước khi tạo code hoặc hướng dẫn thực thi.*

## 1. TỔNG QUAN DỰ ÁN
Dự án chế tạo Robot Tự hành (AGV) dò line và điều hướng qua thẻ RFID tại giao lộ. 
- **Core Framework:** ROS 2 Humble trên Ubuntu 22.04 LTS (Raspberry Pi 4).
- **Tính năng:** 
  - Bám line (PID), nhận diện giao lộ/thẻ (RFID) để chuyển hướng hoặc dừng theo lộ trình cấu hình trước.
  - Quản lý lộ trình qua Web Dashboard, gán tên và hành động cho từng thẻ.
  - Hỗ trợ chạy 2 chế độ: Auto (bám line) và Manual (điều khiển qua web).
  - Web Server nhúng trực tiếp trong ROS 2 node, tối ưu luồng và không cần Node.js.

## 2. KIẾN TRÚC PHẦN CỨNG (Phân lớp Rõ ràng)

### 2.1. Cụm Trung Tâm (Cấu trúc "Sandwich")
Cụm điều khiển chính được xếp chồng lên nhau thành 3 lớp gọn gàng:
- **Tầng dưới cùng:** Mạch **UPS HAT (Pogo Pin)** chứa 2 pin 18650. Nuôi điện 5V siêu sạch cho toàn bộ cụm trung tâm qua chân Pogo, giải phóng Header.
- **Tầng giữa:** **Raspberry Pi 4 (4GB)**. Bộ não chạy ROS 2.
- **Tầng trên cùng:** **Waveshare Motor Driver HAT**. Giao tiếp với Pi qua chuẩn **I2C**. Có chip PCA9685 tạo xung PWM phần cứng, điều khiển mạch cầu H (TB6612FNG) ra động cơ.

### 2.2. Trạm Cảm Biến & Động Cơ Ngoại Vi
- **Module Dò line TCRT5000 (5 mắt, Digital Output):** Output dạng HIGH/LOW, nối trực tiếp vào 5 chân GPIO của Pi 4.
- **Cảm biến RFID RC522 (MFRC522):** Đọc thẻ MIFARE 13.56MHz qua chuẩn **SPI**. Antenna đặt phía sau cảm biến line ~1cm.
- **Cụm 4 Động cơ vàng TT:** Nối thẳng vào các cổng Motor của Waveshare Motor HAT.

### 2.3. Kiến trúc Nguồn Điện Cách Ly (Dual Power)
- **Nguồn Logic (5V):** Do UPS HAT (2 cell 18650) lo liệu.
- **Nguồn Động Lực (14.8V):** Khay 4 pin 18650 nối tiếp (trước đây là 2 pin) -> Mạch BMS 4S -> Công tắc -> Cấp thẳng vào chân **VIN** của Waveshare Motor HAT. Việc nâng cấp lên 4 pin giúp cung cấp dòng xả đủ lớn cho 4 động cơ mà không làm sụt áp nguồn logic.

## 3. GIAO THỨC KẾT NỐI & NETWORK

### 3.1. Wiring & Protocol
1. **Pi 4 <-> Waveshare Motor HAT:** Giao tiếp nội bộ qua I2C (SDA, SCL trên GPIO Header).
2. **Pi 4 <-> TCRT5000 (5 mắt):** Đọc GPIO (17, 27, 22, 23, 24).
3. **Pi 4 <-> RC522 (RFID):** Giao tiếp SPI (SPI0: MOSI, MISO, SCLK, CE0). Polling nền tần số cao (5ms) và boost clock SPI (4MHz).

### 3.2. Mạng & Web (AP+STA Mode)
- Pi 4 vừa kết nối WiFi cục bộ (STA qua `wlan0`), vừa phát WiFi hotspot (AP qua `uap0`).
- Tên WiFi phát: `AGV-Robot`, pass: `12345678`.
- Địa chỉ Dashboard: `http://192.168.4.1:8080` (khi nối vào hotspot) hoặc `http://192.168.111.58:8080` (khi dùng chung mạng).

## 4. KIẾN TRÚC PHẦN MỀM (ROS 2 NODES)

Hệ thống đóng gói trong package `agv_robot` gồm 4 Node độc lập (Python) + 1 module thư viện.

| Node Name | Chức năng | Topics Publish | Topics Subscribe |
| :--- | :--- | :--- | :--- |
| `rfid_node` | Polling nền đọc thẻ RC522 qua SPI, debounce 1 thẻ/lần. | `/rfid_tag` (String) | - |
| `motor_control` | Gửi lệnh I2C xuống PCA9685 trên HAT để quay motor. | - | `/cmd_pwm` (String JSON) |
| `logic_core` | Core bám line (PID), nhận RFID thực thi rẽ/dừng, xử lý timeout line-lost. | `/cmd_pwm`, `/robot_state` | `/rfid_tag`, `/route_table`, `/robot_cmd` |
| `web_bridge` | Nhúng `ThreadingHTTPServer` phục vụ Dashboard HTML/JS, quản lý API, đọc/ghi route + graph. | `/route_table`, `/robot_cmd` | `/robot_state` |

| Module (Thư viện) | Chức năng |
| :--- | :--- |
| `graph_manager.py` | Quản lý đồ thị điều hướng (CRUD node/edge), thuật toán **Dijkstra** tìm đường ngắn nhất, tự động sinh route table từ path. |

*Ghi chú Cốt lõi cho AI:*
- **Logic RFID Mới nhất:** Tag RFID không cần chờ sensor báo ngã tư. Khi quét được tag CÓ TRONG route table → **Thực thi hành động ngay lập tức** (rẽ/quay đầu/dừng) + Set cooldown 3 giây cho rẽ, 1 giây cho dừng (để xe đi qua hẳn thẻ rồi mới nhận lệnh mới).
- **BRAKING Phase (Triệt quán tính):** Khi rẽ, xe sẽ vào state `BRAKING` (dừng hẳn motor trong 300ms) để triệt tiêu quán tính chạy thẳng trước khi chuyển sang `TURNING` (xoay trái/phải/quay đầu). Điều này giúp tránh bị over-shoot.
- **Tốc độ Auto:** `_auto_speed_factor = 0.5` → Auto chạy ở **50% tốc độ Manual** cho êm hơn. `base_speed` = 40, `turn_speed` = 45, `turn_duration` = 0.8s.
- **Dijkstra Pathfinding:** Web Dashboard có trang **Bản đồ** cho phép xây đồ thị, nối edge, chạy Dijkstra tìm đường ngắn nhất, và tự động áp dụng route table.
- File lưu trữ: `agv_routes.json` (route + names), `agv_graph.json` (đồ thị nodes + edges).
- Debug Node: Nếu crash syntax, kiểm tra log `journalctl -u agv_robot.service`.

## 5. QUY TRÌNH DEPLOY TỪ CODE LÊN PI (SCRIPTS)
Mã nguồn nằm ở Window. Để nạp sang Pi:
1. Nén folder `agv_robot` -> `agv_robot.tar.gz`.
2. Chạy paramiko script `deploy_rc522.py` (upload file, colcon build, restart service).
