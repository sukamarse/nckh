#!/usr/bin/env python3
"""
AGV Robot Autonomous Main Controller (Calibrated Logic)
- Quy ước chuẩn với phần cứng thực tế:
    + ĐÈN SÁNG (ACTIVE): Nền sàn bình thường (0)
    + ĐÈN TẮT (INACTIVE): Đè lên vạch đen băng dính (1)
- Khi ở trên nền sàn chưa thấy vạch: Xe vẫn chạy tiến êm để tìm vạch
- Khi mắt giữa (S3) bắt được vạch đen: Xe bám line PID cực mượt
- Đọc RFID tại ngã tư để điều hướng rẽ
"""

import sys
import os
import time
import threading

sys.path.insert(0, '/home/nckh/agv_robot')
from agv_robot.lib.motor_hat import MotorHAT

# ── THÔNG SỐ CẤU HÌNH XE ──
BASE_SPEED = 55          # Tốc độ tiến bám line
SEARCH_SPEED = 45        # Tốc độ bò chậm tìm vạch khi chưa vào line
TURN_SPEED = 50          # Tốc độ khi quay rẽ tại ngã tư
TURN_DURATION = 0.85     # Thời gian quay 90 độ (giây)

# Hệ số PID bám line
KP = 26.0
KI = 0.0
KD = 10.0

PINS = [17, 27, 22, 23, 24]  # S1, S2, S3, S4, S5
WEIGHTS = [-2.0, -1.0, 0.0, 1.0, 2.0]

SERIAL_PORT = "/dev/ttyAMA3"
BAUDRATE = 9600

ROUTE_TABLE = {
    # Điền mã thẻ RFID thực tế khi dán sa bàn
}


class RDM6300Parser:
    STX = 0x02
    ETX = 0x03
    PACKET_LEN = 14

    def __init__(self):
        self._buf = bytearray()

    def feed(self, data: bytes) -> list:
        self._buf.extend(data)
        tags = []
        while True:
            start = self._buf.find(bytes([self.STX]))
            if start < 0:
                self._buf.clear()
                break
            if start > 0:
                self._buf = self._buf[start:]
            if len(self._buf) < self.PACKET_LEN:
                break
            if self._buf[self.PACKET_LEN - 1] != self.ETX:
                self._buf = self._buf[1:]
                continue

            packet_str = self._buf[1:13].decode('ascii', errors='ignore')
            self._buf = self._buf[self.PACKET_LEN:]
            tag = self._validate(packet_str)
            if tag:
                tags.append(tag)
        return tags

    @staticmethod
    def _validate(packet: str):
        if len(packet) != 12:
            return None
        try:
            raw_bytes = bytes.fromhex(packet[:10])
            expected_xor = 0
            for b in raw_bytes:
                expected_xor ^= b
            actual_xor = int(packet[10:12], 16)
            if expected_xor != actual_xor:
                return None
            return packet[2:10].upper()
        except ValueError:
            return None


class AGVController:
    def __init__(self):
        print("[AGV] Đang khởi động hệ thống AGV tự hành...", flush=True)
        self.hat = MotorHAT(bus=1, addr=0x40, pwm_freq=1000)
        print("[AGV] 1. Motor HAT sẵn sàng.", flush=True)

        import gpiod
        self.gpio_req = gpiod.request_lines(
            "/dev/gpiochip0",
            consumer="agv_main",
            config={tuple(PINS): gpiod.LineSettings(direction=gpiod.line.Direction.INPUT)}
        )
        print(f"[AGV] 2. Line Sensor sẵn sàng trên chân {PINS}.", flush=True)

        self.last_rfid_tag = ""
        self.last_rfid_time = 0.0
        self.rfid_running = True
        self.rfid_thread = threading.Thread(target=self._rfid_worker, daemon=True)
        self.rfid_thread.start()
        print(f"[AGV] 3. RFID Reader sẵn sàng trên {SERIAL_PORT}.", flush=True)

        self.prev_error = 0.0
        self.integral = 0.0
        self.last_time = time.monotonic()
        self.state = "FOLLOWING"
        self.log_counter = 0

    def _rfid_worker(self):
        import serial
        parser = RDM6300Parser()
        while self.rfid_running:
            try:
                if not os.path.exists(SERIAL_PORT):
                    time.sleep(1.0)
                    continue
                with serial.Serial(SERIAL_PORT, BAUDRATE, timeout=0.1) as ser:
                    while self.rfid_running:
                        n = ser.in_waiting
                        if n > 0:
                            tags = parser.feed(ser.read(n))
                            now = time.time()
                            for tag in tags:
                                if tag != self.last_rfid_tag or (now - self.last_rfid_time) > 2.0:
                                    self.last_rfid_tag = tag
                                    self.last_rfid_time = now
                                    print(f"\n[RFID] >>> QUÉT ĐƯỢC THẺ: {tag} <<<", flush=True)
                                    self._handle_rfid(tag)
                        time.sleep(0.01)
            except Exception:
                time.sleep(1.0)

    def _handle_rfid(self, tag):
        action = ROUTE_TABLE.get(tag, "STRAIGHT")
        print(f"[NAV] Lệnh thẻ {tag}: {action}", flush=True)
        if action == "RIGHT":
            self._turn(1)
        elif action == "LEFT":
            self._turn(-1)
        elif action == "STOP":
            self.hat.stop()
            time.sleep(3.0)
            self.state = "FOLLOWING"

    def _turn(self, direction):
        self.state = "TURNING"
        spd = TURN_SPEED
        if direction < 0:
            self.hat.set_motors(-spd, spd)
        else:
            self.hat.set_motors(spd, -spd)
        time.sleep(TURN_DURATION)
        self.hat.stop()
        self.prev_error = 0.0
        self.state = "FOLLOWING"

    def read_sensors(self):
        """
        Quy chuẩn theo phần cứng thực tế:
        - INACTIVE (Đèn tắt do vạch đen không phản xạ) -> return 1 (Là vạch đen)
        - ACTIVE (Đèn sáng do sàn nhà phản xạ) -> return 0 (Là nền trắng)
        """
        raw_vals = self.gpio_req.get_values()
        res = []
        for v in raw_vals:
            is_black_line = 1 if 'INACTIVE' in str(v) else 0
            res.append(is_black_line)
        return res

    def compute_pid(self, sensors, dt):
        active_count = sum(sensors)
        if active_count == 0:
            return None  # Không có mắt nào đè lên vạch đen (toàn nền trắng)

        weighted_pos = sum(s * w for s, w in zip(sensors, WEIGHTS)) / active_count
        error = 0.0 - weighted_pos

        p = KP * error
        self.integral += error * dt
        self.integral = max(-40.0, min(40.0, self.integral))
        i = KI * self.integral
        derivative = (error - self.prev_error) / dt if dt > 0 else 0.0
        d = KD * derivative
        self.prev_error = error

        return p + i + d

    def run(self):
        print(f"\n[AGV] === XE BẮT ĐẦU VẬN HÀNH (Tốc độ: {BASE_SPEED}) ===", flush=True)
        try:
            while True:
                now = time.monotonic()
                dt = now - self.last_time
                self.last_time = now

                sensors = self.read_sensors()
                self.log_counter += 1

                if self.log_counter % 25 == 0:
                    s_str = "".join(str(x) for x in sensors)
                    print(f"[STATUS] Mắt đen: [{s_str}] | State: {self.state}", flush=True)

                # Kiểm tra ngã tư (có từ 4 mắt trở lên cùng thấy vạch đen)
                if sum(sensors) >= 4 and self.state == "FOLLOWING":
                    print("[AGV] Nhận diện ngã tư!", flush=True)
                    self.state = "INTERSECTION"
                    self.intersection_start = now

                if self.state == "INTERSECTION":
                    # Bò chậm qua ngã tư để quét RFID
                    self.hat.set_motors(int(BASE_SPEED * 0.6), int(BASE_SPEED * 0.6))
                    if now - self.intersection_start > 1.2:
                        self.state = "FOLLOWING"
                    time.sleep(0.02)
                    continue

                if self.state == "TURNING":
                    time.sleep(0.02)
                    continue

                pid_out = self.compute_pid(sensors, dt)

                if pid_out is None:
                    # Chưa thấy vạch đen: Xe chạy tiến chậm để tự tìm vạch
                    self.hat.set_motors(SEARCH_SPEED, SEARCH_SPEED)
                else:
                    # Đang bám vạch: Điều khiển PID bẻ lái
                    left_speed = max(20, min(100, int(BASE_SPEED + pid_out)))
                    right_speed = max(20, min(100, int(BASE_SPEED - pid_out)))
                    self.hat.set_motors(left_speed, right_speed)

                time.sleep(0.02)

        except KeyboardInterrupt:
            pass
        finally:
            self.stop()

    def stop(self):
        print("\n[AGV] Dừng hệ thống...", flush=True)
        self.rfid_running = False
        self.hat.stop()
        self.hat.close()
        self.gpio_req.release()


if __name__ == "__main__":
    time.sleep(2)
    controller = AGVController()
    controller.run()
