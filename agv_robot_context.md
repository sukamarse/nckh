# AGV Robot - Codebase Context Summary
*Lưu ý cho AI: Đọc file này để hiểu nhanh cấu trúc và logic của package `agv_robot` mà không cần đọc toàn bộ mã nguồn.*

## 1. Thông tin chung
- **Hệ điều hành / Framework**: Ubuntu 22.04 LTS / ROS 2 Humble.
- **Ngôn ngữ**: Python 3 (`rclpy`).
- **Phần cứng**: Raspberry Pi 4, Waveshare Motor Driver HAT (I2C), TCRT5000 5-channel line sensor (Digital GPIO), RDM6300 RFID reader (UART).

## 2. Cấu trúc Package (`agv_robot/`)
Package tuân theo chuẩn ROS 2 Python package:
```text
agv_robot/
├── package.xml                 # Khai báo dependencies (rclpy, std_msgs)
├── setup.py                    # Build script, entry points, data files (launch, config)
├── setup.cfg                   # Cấu hình thư mục cài đặt script ($base/lib)
├── config/
│   └── agv_params.yaml         # File chứa toàn bộ parameters (PID, GPIO, UART, I2C...)
├── launch/
│   └── agv_launch.py           # Launch file khởi chạy 3 node cùng lúc
└── agv_robot/                  # Chứa logic code chính
    ├── lib/
    │   ├── pca9685.py          # Driver I2C cấp thấp cho chip PCA9685
    │   └── motor_hat.py        # Wrapper điều khiển động cơ Waveshare (dùng pca9685.py)
    ├── motor_control_node.py   # Node: Nhận lệnh /cmd_pwm -> điều khiển I2C Motor HAT
    ├── logic_core_node.py      # Node: Não bộ (Đọc GPIO line -> PID -> /cmd_pwm)
    └── rfid_node.py            # Node: Đọc UART RDM6300 -> parse -> /rfid_tag
```

## 3. Chi tiết các Node & Topics
### 3.1. `motor_control_node` (Motor Control)
- **Subscribe**: `/cmd_pwm` (`std_msgs/String` - JSON format: `{"left": int, "right": int}`, giá trị từ -100 đến 100).
- **Logic**: Nhận JSON, parse tốc độ left/right, gọi thư viện `MotorHAT` để gửi lệnh I2C (Bus 1, Addr 0x40). Có cơ chế an toàn: nếu không nhận message trong 500ms -> tự động dừng động cơ.

### 3.2. `logic_core_node` (Brain / Line Follower)
- **Subscribe**: `/rfid_tag` (`std_msgs/String`).
- **Publish**:
  - `/cmd_pwm` (Lệnh điều khiển motor).
  - `/robot_state` (JSON: Trạng thái FSM, giá trị cảm biến, PID, vị trí).
- **Logic**:
  - Dùng `gpiod` đọc 5 chân digital của cảm biến vạch (TCRT5000).
  - Tính vị trí trung bình có trọng số (weighted position) từ 5 mắt.
  - Sử dụng PID Controller (Kp, Ki, Kd từ YAML) tính sai số và xuất giá trị bù cho động cơ.
  - Vận hành bằng FSM (Finite State Machine) gồm các state: `IDLE`, `FOLLOWING_LINE`, `AT_INTERSECTION`, `TURNING`, `STOPPED`.
  - Khi gặp giao lộ (4+ sensor kích hoạt), chuyển sang `AT_INTERSECTION`, đợi đọc thẻ RFID để quyết định hướng đi.

### 3.3. `rfid_node` (RFID Reader)
- **Publish**: `/rfid_tag` (`std_msgs/String`).
- **Logic**: Mở cổng serial (`/dev/ttyAMA2`, 9600 baud), liên tục (100Hz) đọc và phân tích gói tin 125kHz từ RDM6300 (format STX + Data + Checksum + ETX). Validate checksum và publish mã thẻ (Hex 8 ký tự). Có cơ chế debounce (tránh publish liên tục cùng 1 thẻ trong 2 giây).

## 4. Tham số cấu hình chính (`config/agv_params.yaml`)
Toàn bộ hành vi của robot được chỉnh qua file này mà không cần sửa code:
- **PID**: `kp` (30.0), `ki` (0.0), `kd` (10.0), `base_speed` (40).
- **GPIO Pins**: `[17, 27, 22, 23, 24]` (TCRT5000 từ trái sang phải), Chip: `gpiochip0`.
- **I2C**: Bus 1, Addr 0x40 (64), PWM Freq 1000Hz.
- **UART**: `/dev/ttyAMA2`, 9600 baud, Debounce 2.0s.

## 5. Quy trình Build & Run
1. `colcon build --packages-select agv_robot`
2. `source install/setup.bash`
3. `ros2 launch agv_robot agv_launch.py`
