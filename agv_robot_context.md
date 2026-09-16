# TÓM TẮT NGỮ CẢNH DỰ ÁN (CONTEXT CHO AI)

Dự án: **Hệ thống điều khiển Robot AGV Dò Line & RFID (ROS 2 Humble)**
Phiên bản: Proto Phase (Python)

## 1. Kiến trúc Hệ thống (Hardware & OS)
- **Board điều khiển:** Raspberry Pi 4 (4GB RAM)
- **OS:** Ubuntu Server 22.04.5 LTS (64-bit)
- **Framework:** ROS 2 Humble (Python `rclpy`)
- **Tài khoản SSH:** `nckh` (Thư mục gốc: `/home/nckh/agv_ws`)
- **Phần cứng kết nối:**
  - **Waveshare Motor Driver HAT (PCA9685 + TB6612FNG):** Giao tiếp qua I2C (Bus 1, Địa chỉ `0x40`). Thư viện điều khiển: `smbus2`.
  - **Cảm biến dò line (5 mắt TCRT5000 Digital):** Nối trực tiếp vào GPIO Pi. Cổng: `[17, 27, 22, 23, 24]` (Trái qua phải). Thư viện điều khiển: `gpiod` (v1 API).
  - **Module đọc RFID (RDM6300 125kHz):** Nối vào Serial UART chân GPIO 14 (TX), 15 (RX). Cổng `/dev/serial0` ở tốc độ 9600 baud. Thư viện điều khiển: `pyserial`. (Đã disable linux serial console trong `cmdline.txt`).

## 2. Cấu trúc Code (ROS 2 Package: `agv_robot`)
Package gồm 4 Node chính chạy song song và giao tiếp qua ROS 2 Topics:

1. **`motor_control` (`motor_control_node.py`):**
   - Đăng ký nhận topic `/cmd_pwm` (String dạng JSON: `{"left": int, "right": int}`).
   - Ghi lệnh qua I2C xuống Motor HAT. Có cơ chế an toàn: tự dừng sau 500ms nếu mất tín hiệu.
   - Hỗ trợ đổi chiều motor qua tham số `swap_motors`, `invert_left`, `invert_right`.

2. **`logic_core` (`logic_core_node.py`):**
   - Đọc 5 cảm biến line 50 lần/s. Chạy thuật toán PID (`kp`, `ki`, `kd`) tính toán sai số.
   - Đăng ký topic `/rfid_tag` và `/robot_cmd`.
   - Quản lý trạng thái State Machine: `IDLE` -> `FOLLOWING_LINE` -> `TURNING` (khi quét được thẻ ngã tư) -> `STOPPED`.

3. **`rfid_node` (`rfid_node.py`):**
   - Đọc UART quét buffer của module RDM6300.
   - Khi quét được thẻ (STX + 10 Hex + Checksum + ETX), publish mã thẻ lên topic `/rfid_tag`. Có cooldown chống quét lặp.

4. **`web_bridge` (`web_bridge_node.py`):**
   - Host một Web Dashboard trực tiếp trên port 8080.
   - Cung cấp giao diện Mobile-first:
     - Nút Manual / Auto (dò line).
     - Bàn phím điều hướng D-pad (điều khiển xe thủ công).
     - Thanh chỉnh tốc độ (Speed Slider).
     - Hiển thị realtime 5 cảm biến line, ID thẻ RFID, và trạng thái xe.
   - Bắn lệnh qua topic `/robot_cmd` và `/cmd_pwm`.

## 3. Cấu hình & Tham số (agv_params.yaml)
Nằm tại `config/agv_params.yaml`. Chứa toàn bộ hằng số như PID gains (`kp`, `ki`, `kd`), `base_speed`, `turn_duration`, mảng `gpio_pins`, `i2c_addr`. Không cần sửa code để tuning robot, chỉ cần đổi tham số trong này và build lại.

## 4. Trạng thái Triển khai (Deployment)
- **Tự động chạy (Auto-start):** Đã cấu hình chạy ngầm bằng `systemd`. Tên service: `agv_robot.service`.
- **Hành vi:** Ngay khi cấp nguồn, Pi boot xong là Web server ở port 8080 tự động bật, robot nằm chờ ở trạng thái `IDLE`.
- **Lệnh hữu ích trên Pi:**
  - Build code: `cd ~/agv_ws && colcon build --packages-select agv_robot`
  - Khởi động lại service tự động: `sudo systemctl restart agv_robot.service`
  - Xem log hoạt động realtime: `journalctl -u agv_robot -f`

## 5. Danh sách thư viện Python yêu cầu
- `rclpy`, `std_msgs` (từ ROS 2)
- `python3-libgpiod` (Cài bằng apt)
- `smbus2` (Cài bằng pip)
- `pyserial` (Cài bằng apt `python3-serial`)
