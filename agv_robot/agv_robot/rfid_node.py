"""rfid_node — Reads RFID tags from RDM6300 module via UART.

RDM6300 Protocol (125kHz EM4100 tags):
  Packet: 0x02 | 10 ASCII hex (2 ver + 8 data) | 2 ASCII checksum | 0x03
  Total: 14 bytes per packet.

Publishes tag ID (8 hex chars) to /rfid_tag with debounce.

Requires: pip install pyserial
"""

import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

try:
    import serial
except ImportError:
    serial = None


class RDM6300Parser:
    """Stateful parser for RDM6300 UART data stream.

    Accumulates bytes, extracts valid packets, returns tag IDs.
    """

    STX = 0x02
    ETX = 0x03
    PACKET_LEN = 14   # STX + 12 data + ETX

    def __init__(self):
        self._buf = bytearray()

    def feed(self, data: bytes) -> list:
        """Feed raw bytes, return list of parsed tag IDs.

        Returns:
            List of tag ID strings (8 hex chars, uppercase).
        """
        self._buf.extend(data)
        tags = []

        while True:
            # Find start marker
            start = self._buf.find(bytes([self.STX]))
            if start < 0:
                self._buf.clear()
                break

            # Trim garbage before STX
            if start > 0:
                self._buf = self._buf[start:]

            # Wait for complete packet
            if len(self._buf) < self.PACKET_LEN:
                break

            # Check end marker
            if self._buf[self.PACKET_LEN - 1] != self.ETX:
                # Invalid packet, skip STX
                self._buf = self._buf[1:]
                continue

            # Extract and validate
            packet_str = self._buf[1:13].decode('ascii', errors='ignore')
            self._buf = self._buf[self.PACKET_LEN:]

            tag = self._validate(packet_str)
            if tag:
                tags.append(tag)

        return tags

    @staticmethod
    def _validate(packet: str) -> str | None:
        """Validate checksum and extract tag ID.

        Packet format: VV DDDDDDDD CC  (all ASCII hex)
          VV       = 2 char version
          DDDDDDDD = 8 char tag data
          CC       = 2 char XOR checksum of 5 raw bytes (VV+DD)

        Returns:
            Tag ID string (8 hex chars) or None if invalid.
        """
        if len(packet) != 12:
            return None
        try:
            raw_bytes = bytes.fromhex(packet[:10])  # 5 bytes
            expected_xor = 0
            for b in raw_bytes:
                expected_xor ^= b
            actual_xor = int(packet[10:12], 16)

            if expected_xor != actual_xor:
                return None

            return packet[2:10].upper()
        except ValueError:
            return None


class RFIDNode(Node):
    """ROS 2 node for RDM6300 RFID reader.
    
    Gracefully handles serial port errors — retries every 5 seconds
    instead of crashing, so the rest of the system keeps running.
    """

    def __init__(self):
        super().__init__('rfid_node')

        # ── Parameters ────────────────────────────────────────
        self.declare_parameter('serial_port', '/dev/ttyAMA2')
        self.declare_parameter('baudrate', 9600)
        self.declare_parameter('debounce_sec', 2.0)

        self._port = self.get_parameter('serial_port').value
        self._baud = self.get_parameter('baudrate').value
        self._debounce = self.get_parameter('debounce_sec').value

        # ── Serial (with retry) ───────────────────────────────
        if serial is None:
            raise RuntimeError('pyserial not installed: pip install pyserial')

        self._serial = None
        self._parser = RDM6300Parser()
        self._last_retry = 0.0
        self._connect_serial()

        # ── Debounce ──────────────────────────────────────────
        self._last_tag = ''
        self._last_tag_time = 0.0

        # ── ROS Interfaces ────────────────────────────────────
        self._pub = self.create_publisher(String, '/rfid_tag', 10)
        self.create_timer(0.01, self._poll_serial)  # 100 Hz polling

    def _connect_serial(self):
        """Try to open serial port. Log warning on failure instead of crashing."""
        try:
            self._serial = serial.Serial(self._port, self._baud, timeout=0.1)
            self.get_logger().info(f'RFID node ready ({self._port} @ {self._baud}baud)')
        except (serial.SerialException, OSError) as e:
            self._serial = None
            self.get_logger().warn(
                f'RFID serial port not available ({self._port}): {e}. '
                f'Will retry every 5s...'
            )

    def _poll_serial(self):
        """Poll serial port for new RFID data."""
        # If serial is not connected, retry periodically
        if self._serial is None:
            now = time.time()
            if now - self._last_retry > 5.0:
                self._last_retry = now
                self._connect_serial()
            return

        try:
            waiting = self._serial.in_waiting
            if waiting <= 0:
                return

            raw = self._serial.read(waiting)
            tags = self._parser.feed(raw)

            now = time.time()
            for tag in tags:
                # Debounce: ignore same tag within debounce window
                if tag == self._last_tag and (now - self._last_tag_time) < self._debounce:
                    continue

                self._last_tag = tag
                self._last_tag_time = now

                msg = String()
                msg.data = tag
                self._pub.publish(msg)
                self.get_logger().info(f'RFID tag: {tag}')

        except (serial.SerialException, OSError) as e:
            self.get_logger().warn(f'RFID serial error: {e}. Will retry...')
            try:
                self._serial.close()
            except Exception:
                pass
            self._serial = None

    def destroy_node(self):
        if self._serial:
            self._serial.close()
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
