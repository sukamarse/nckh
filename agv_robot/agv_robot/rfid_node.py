"""rfid_node — Reads RFID tags from RC522 module via SPI.

RC522 (MFRC522) — 13.56 MHz MIFARE reader:
  Interface: SPI (SPI0, CE0 = GPIO8)
  RST pin:   GPIO 25 (configurable)
  Reads tag UID and publishes as hex string to /rfid_tag.

Requires: pip install mfrc522
  (also needs spidev + RPi.GPIO, usually pre-installed on Pi OS)

SPI must be enabled: sudo raspi-config → Interface → SPI → Enable
  Or: echo "dtparam=spi=on" >> /boot/firmware/config.txt
"""

import time
import threading

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

try:
    from mfrc522 import SimpleMFRC522
    _HAS_MFRC522 = True
except ImportError:
    _HAS_MFRC522 = False

try:
    import RPi.GPIO as GPIO
    _HAS_GPIO = True
except ImportError:
    _HAS_GPIO = False


class RFIDNode(Node):
    """ROS 2 node for RC522 (MFRC522) RFID reader via SPI.

    Uses a dedicated background thread for continuous fast polling.
    When a card is detected, reads its UID and publishes to /rfid_tag.
    Debounce prevents the same tag from being published repeatedly.
    """

    def __init__(self):
        super().__init__('rfid_node')

        # ── Parameters ────────────────────────────────────────
        self.declare_parameter('debounce_sec', 2.0)
        self.declare_parameter('poll_interval_ms', 5)  # ms between polls

        self._debounce = self.get_parameter('debounce_sec').value
        self._poll_interval = self.get_parameter('poll_interval_ms').value / 1000.0

        # ── RC522 Reader ──────────────────────────────────────
        self._reader = None
        self._mfrc = None

        if not _HAS_MFRC522:
            self.get_logger().error(
                'mfrc522 not installed! Run: sudo pip3 install mfrc522'
            )
        else:
            try:
                self._reader = SimpleMFRC522()
                self._mfrc = self._reader.READER
                # Boost SPI speed: default is 1MHz, push to 4MHz
                if hasattr(self._mfrc, 'spi'):
                    try:
                        self._mfrc.spi.max_speed_hz = 4_000_000
                    except Exception:
                        pass
                self.get_logger().info(
                    f'RFID node ready (RC522 SPI, poll={self._poll_interval*1000:.0f}ms)'
                )
            except Exception as e:
                self.get_logger().error(f'RC522 init failed: {e}')

        # ── Debounce ──────────────────────────────────────────
        self._last_tag = ''
        self._last_tag_time = 0.0

        # ── ROS Interfaces ────────────────────────────────────
        self._pub = self.create_publisher(String, '/rfid_tag', 10)

        # ── Background polling thread ─────────────────────────
        self._running = True
        self._poll_thread = threading.Thread(
            target=self._poll_loop, daemon=True, name='rfid_poll'
        )
        self._poll_thread.start()

    def _poll_loop(self):
        """Continuous polling in background thread."""
        if self._mfrc is None:
            return

        no_card_count = 0  # Count consecutive polls with no card

        while self._running:
            try:
                # PICC_REQIDL = only idle cards (not already selected)
                (status, _) = self._mfrc.MFRC522_Request(self._mfrc.PICC_REQIDL)
                if status != self._mfrc.MI_OK:
                    no_card_count += 1
                    # After ~1 second of no card → reset last_tag
                    # so the SAME card can be read again if removed & replaced
                    if no_card_count > 50:  # 50 * 20ms = 1s
                        if self._last_tag:
                            self._last_tag = ''
                            no_card_count = 0
                    time.sleep(0.02)  # 20ms when idle (50Hz) — saves CPU
                    continue

                no_card_count = 0  # Card present

                # Anti-collision → get UID
                (status, uid) = self._mfrc.MFRC522_Anticoll()
                if status != self._mfrc.MI_OK:
                    time.sleep(0.02)
                    continue

                # Halt the card so it doesn't re-trigger immediately
                self._mfrc.MFRC522_SelectTag(uid)
                self._mfrc.MFRC522_StopCrypto1()

                # Convert UID to hex string
                tag_hex = ''.join(f'{b:02X}' for b in uid if b != 0)
                if not tag_hex:
                    time.sleep(0.02)
                    continue

                # Only publish if it's a DIFFERENT tag than last time
                # Same tag won't re-publish until it's removed and placed again
                if tag_hex == self._last_tag:
                    time.sleep(0.1)  # Card still on reader, slow down
                    continue

                self._last_tag = tag_hex
                self._last_tag_time = time.time()

                # Publish
                msg = String()
                msg.data = tag_hex
                self._pub.publish(msg)
                self.get_logger().info(f'RFID tag: {tag_hex}')

                # Wait a bit after successful read
                time.sleep(0.3)

            except Exception as e:
                self.get_logger().warn(f'RC522 error: {e}')
                time.sleep(0.5)

            time.sleep(self._poll_interval)

    def destroy_node(self):
        """Cleanup on shutdown."""
        self._running = False
        if self._poll_thread.is_alive():
            self._poll_thread.join(timeout=1.0)
        if _HAS_GPIO:
            try:
                GPIO.cleanup()
            except Exception:
                pass
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = RFIDNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
