"""PCA9685 16-Channel PWM Driver — Low-level I2C register interface.

Used by Waveshare Motor Driver HAT to generate PWM signals
for TB6612FNG motor driver IC.

Requires: pip install smbus2
"""

import time
import math

try:
    import smbus2
except ImportError:
    smbus2 = None  # Allow import on dev machine for testing

# ── PCA9685 Register Map ──────────────────────────────────────
MODE1       = 0x00
MODE2       = 0x01
PRESCALE    = 0xFE
LED0_ON_L   = 0x06   # Base register, each channel offset +4
ALL_LED_ON_L  = 0xFA
ALL_LED_OFF_L = 0xFC

# MODE1 bits
RESTART = 0x80
SLEEP   = 0x10
ALLCALL = 0x01
AI      = 0x20  # Auto-Increment


class PCA9685:
    """PCA9685 16-channel 12-bit PWM driver over I2C.

    Args:
        bus:     I2C bus number (default 1 on Pi 4).
        address: 7-bit I2C address (default 0x40).
    """

    OSC_CLOCK = 25_000_000  # 25 MHz internal oscillator
    RESOLUTION = 4096       # 12-bit PWM

    def __init__(self, bus: int = 1, address: int = 0x40):
        if smbus2 is None:
            raise RuntimeError('smbus2 not installed: pip install smbus2')
        self._bus = smbus2.SMBus(bus)
        self._addr = address
        self._reset()

    # ── Public API ────────────────────────────────────────────

    def set_pwm_freq(self, freq_hz: float):
        """Set PWM output frequency in Hz.

        Typical values:
          - 50 Hz  for servos
          - 1000 Hz for DC motors
        """
        prescale = int(round(self.OSC_CLOCK / (self.RESOLUTION * freq_hz))) - 1
        prescale = max(3, min(255, prescale))  # Datasheet limits

        old_mode = self._read(MODE1)
        self._write(MODE1, (old_mode & 0x7F) | SLEEP)   # Enter sleep
        self._write(PRESCALE, prescale)                   # Set prescale
        self._write(MODE1, old_mode)                      # Wake up
        time.sleep(0.005)                                 # Oscillator stabilize
        self._write(MODE1, old_mode | RESTART | AI)       # Restart + auto-inc

    def set_pwm(self, channel: int, on: int, off: int):
        """Set raw ON/OFF tick values for a channel (0-15).

        Each tick = 1/4096 of one PWM period.
        """
        reg = LED0_ON_L + 4 * channel
        self._bus.write_i2c_block_data(self._addr, reg, [
            on & 0xFF,  on >> 8,
            off & 0xFF, off >> 8,
        ])

    def set_duty_cycle(self, channel: int, duty: float):
        """Set duty cycle for a channel.

        Args:
            channel: PWM channel 0-15.
            duty:    Duty cycle 0.0 – 100.0.
        """
        duty = max(0.0, min(100.0, duty))
        if duty <= 0.0:
            self.set_pwm(channel, 0, 0)
        elif duty >= 100.0:
            self.set_pwm(channel, 4096, 0)   # Full ON special value
        else:
            off_tick = int(duty * 4095.0 / 100.0)
            self.set_pwm(channel, 0, off_tick)

    def set_level(self, channel: int, high: bool):
        """Set channel full HIGH or full LOW (for direction pins)."""
        if high:
            self.set_pwm(channel, 4096, 0)   # Full ON
        else:
            self.set_pwm(channel, 0, 4096)   # Full OFF

    def stop_all(self):
        """Turn off all 16 channels (clears full-ON, sets full-OFF)."""
        self._bus.write_i2c_block_data(
            self._addr, ALL_LED_ON_L, [0, 0, 0, 0x10]  # full-OFF bit
        )

    def close(self):
        """Stop all outputs and release the I2C bus."""
        self.stop_all()
        self._bus.close()

    # ── Private ───────────────────────────────────────────────

    def _reset(self):
        self._write(MODE1, ALLCALL | AI)  # Enable auto-increment from the start
        self._write(MODE2, 0x04)   # Totem-pole outputs
        time.sleep(0.005)

    def _write(self, reg: int, value: int):
        self._bus.write_byte_data(self._addr, reg, value)

    def _read(self, reg: int) -> int:
        return self._bus.read_byte_data(self._addr, reg)
