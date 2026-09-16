import sys
sys.path.insert(0, '/home/nckh/agv_robot')
from agv_robot.lib.motor_hat import MotorHAT
h = MotorHAT(bus=1, addr=0x40, pwm_freq=1000)
h.stop()
h.close()
print(">>> ĐÃ PHANH KHẨN CẤP! TOÀN BỘ ĐỘNG CƠ ĐÃ DỪNG! <<<")
