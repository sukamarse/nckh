"""Waveshare Motor Driver HAT — High-level motor control.

Channel mapping for Waveshare Motor Driver HAT (PCA9685 + TB6612FNG):
  Motor A (Left pair):  PWM=ch0, IN1=ch1, IN2=ch2
  Motor B (Right pair): PWM=ch5, BIN1=ch3, BIN2=ch4

4WD setup: Left 2 motors wired in parallel to Motor A,
           Right 2 motors wired in parallel to Motor B.
"""

from .pca9685 import PCA9685

# ── Waveshare HAT Channel Map ─────────────────────────────────
_CHANNELS = {
    'A': {'pwm': 0, 'in1': 1, 'in2': 2},   # Left motor pair
    'B': {'pwm': 5, 'in1': 3, 'in2': 4},   # Right motor pair
}


class MotorHAT:
    """High-level interface for Waveshare Motor Driver HAT.

    Controls 2 motor channels (A=left, B=right), each driving
    2 physical motors wired in parallel for 4WD.

    Speed range: -100 (full reverse) to +100 (full forward).
    """

    def __init__(self, bus: int = 1, addr: int = 0x40, pwm_freq: int = 1000,
                 invert_left: bool = False, invert_right: bool = False):
        self._pwm = PCA9685(bus, addr)
        self._pwm.set_pwm_freq(pwm_freq)
        self._invert = {'A': invert_left, 'B': invert_right}

    def set_motor(self, motor: str, speed: int):
        """Set individual motor channel speed.

        Args:
            motor: 'A' (left) or 'B' (right).
            speed: -100 to +100. Positive=forward, negative=reverse.
        """
        ch = _CHANNELS[motor]
        speed = max(-100, min(100, speed))
        if self._invert.get(motor, False):
            speed = -speed

        if speed > 0:
            self._pwm.set_level(ch['in1'], False)
            self._pwm.set_level(ch['in2'], True)
            self._pwm.set_duty_cycle(ch['pwm'], abs(speed))
        elif speed < 0:
            self._pwm.set_level(ch['in1'], True)
            self._pwm.set_level(ch['in2'], False)
            self._pwm.set_duty_cycle(ch['pwm'], abs(speed))
        else:
            self._pwm.set_level(ch['in1'], False)
            self._pwm.set_level(ch['in2'], False)
            self._pwm.set_duty_cycle(ch['pwm'], 0)

    def set_motors(self, left: int, right: int):
        """Set both motor pairs at once."""
        self.set_motor('A', left)
        self.set_motor('B', right)

    def stop(self):
        """Emergency stop — all motors off."""
        self.set_motors(0, 0)

    def close(self):
        """Stop motors and release I2C bus."""
        self.stop()
        self._pwm.close()
