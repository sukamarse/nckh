# AGV Robot - Project Context

Đây là tài liệu tóm tắt kiến trúc và các lưu ý quan trọng của dự án AGV Robot. AI Agent trong phiên làm việc mới vui lòng đọc kỹ để tiếp tục phát triển mà không lặp lại lỗi.

## 1. Hardware & Môi trường
- **Board:** Raspberry Pi 4 (Ubuntu Server 22.04 LTS). IP tĩnh: `192.168.111.58`.
- **Motor Driver:** Waveshare Motor Driver HAT (I2C: PCA9685 + TB6612FNG).
- **Cảm biến dò line:** 5 mắt hồng ngoại TCRT5000 (Digital, khoảng cách giữa các mắt khá xa ~ 2cm).
- **RFID Module:** RDM6300 125kHz (Giao tiếp UART qua `/dev/serial0`).
- **Framework:** ROS 2 Humble (Python). Package: `agv_robot`.

## 2. Kiến trúc ROS 2 (Nodes & Topics)
Hệ thống gồm 4 nodes chính chạy song song:
1. `motor_control_node`: Lắng nghe `/cmd_pwm`, điều khiển I2C Motor HAT. Tự động ngắt motor nếu mất tín hiệu (timeout 200ms).
2. `rfid_node`: Lắng nghe UART, parse giao thức RDM6300, debounce và publish lên `/rfid_tag`. Xử lý lỗi ngoại lệ không crash nếu rớt kết nối serial.
3. `web_bridge_node`: Server HTTP (cổng 8080). Cung cấp Web Dashboard, lắng nghe `/robot_state` và publish lệnh điều khiển tay xuống `/cmd_pwm` hoặc chuyển mode qua `/robot_cmd`.
4. `logic_core_node`: Não bộ của robot. Chạy vòng lặp 50Hz, đọc GPIO, chạy thuật toán PID bám line, và xử lý State Machine (IDLE, MANUAL, FOLLOWING_LINE, AT_INTERSECTION, TURNING). Publish lệnh động cơ xuống `/cmd_pwm` và trạng thái xuống `/robot_state`.

## 3. Thiết kế tính năng RFID Routing (Ghi nhớ cho AI)
Tính năng điều hướng ngã tư bằng RFID hoạt động theo luồng sau:
- **Cấu hình (`agv_params.yaml`)**: Sử dụng 2 mảng song song `rfid_tags` và `rfid_actions` (ví dụ: tag `0A1B2C3D` -> action `left`).
- **Xử lý ngã tư**:
  1. `logic_core` nhận thấy ngã tư (có >= 4 cảm biến chạm line). Chuyển state sang `AT_INTERSECTION`.
  2. Xe BẮT BUỘC phải tiếp tục chạy PID nắn dòng (với tốc độ chậm ~30%) để không bị trôi ra khỏi line trong lúc chờ quét thẻ.
  3. `rfid_node` quét được thẻ -> báo cho `logic_core` -> Tra bảng route table -> Thực thi `turn(direction)`.
  4. Nếu quá `intersection_timeout` (vd: 0.8s) mà không thấy thẻ -> Tự động đi thẳng (trở lại `FOLLOWING_LINE`).

## 4. Những bài học & Lỗi phần cứng (CRITICAL)
Tác vụ AI tương lai KHÔNG ĐƯỢC MẮC LẠI các lỗi sau:
- **Lỗi khựng xe (Jerky movement):** Vì 5 cảm biến cách nhau tận 2cm, khi line lọt vào giữa 2 cảm biến, mảng đọc sẽ là `[0,0,0,0,0]`. KHÔNG ĐƯỢC kích hoạt "Line lost pivot" ngay lập tức, mà phải có **Grace Period (khoảng 250ms)** trả về vị trí PID cũ để xe lướt qua khoảng hở.
- **PID Tuning cho Digital Sensor:** Kd phải cực nhỏ (≤5). Việc lấy đạo hàm trên cảm biến digital (rời rạc) gây ra nhiễu tín hiệu cực mạnh làm xe bẻ lái ngược chiều nếu Kd lớn. (Hiện tại Kp=50, Kd=3).
- **Lỗi /dev/serial0 Permission:** User `nckh` phải được add vào group `dialout`. Trong file service `agv_robot.service` phải có `SupplementaryGroups=dialout`. Node RFID cũng đã được viết thêm cơ chế tự động retry (không crash) nếu mất quyền đọc serial.
- **ROS 2 Timer:** Lệnh `self.create_timer()` là timer lặp lại mãi mãi. Để dùng one-shot timer, bắt buộc phải gọi `timer.cancel()` ngay trong hàm callback. 

## 5. Lệnh Deploy
Deploy script nằm ở `scratch/deploy_fix.py`.
Flow: Nén package `agv_robot` -> sftp lên Pi -> extract -> `colcon build` -> `systemctl restart agv_robot`.
