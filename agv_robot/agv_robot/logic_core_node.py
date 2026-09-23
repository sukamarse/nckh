"""logic_core_node — Main brain: GPIO line sensors → PID → motor commands.

Reads 5 digital GPIO pins from TCRT5000 line sensor module.
Calculates weighted position, runs PID, publishes /cmd_pwm.
Subscribes to /rfid_tag for intersection handling.
Publishes /robot_state for monitoring.

Requires: apt install python3-gpiod  (gpiod v1.x on Ubuntu 22.04)
"""

import json
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

try:
    import gpiod
except ImportError:
    gpiod = None


# ─────────────────────────────────────────────────────────────
#  PID Controller
# ─────────────────────────────────────────────────────────────

class PIDController:
    """Discrete PID controller with anti-windup."""

    def __init__(self, kp: float, ki: float, kd: float):
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self._integral = 0.0
        self._prev_error = 0.0

    def compute(self, error: float, dt: float) -> float:
        """Compute PID output.

        Args:
            error: Current error (setpoint - measurement).
            dt:    Time step in seconds.

        Returns:
            Control output (unbounded, caller should clamp).
        """
        if dt <= 0:
            return 0.0

        # Proportional
        p = self.kp * error

        # Integral with anti-windup clamp
        self._integral += error * dt
        self._integral = max(-100.0, min(100.0, self._integral))
        i = self.ki * self._integral

        # Derivative with Low-Pass Filter to prevent discrete sensor jump spikes
        raw_derivative = (error - self._prev_error) / dt
        if not hasattr(self, '_filtered_derivative'):
            self._filtered_derivative = 0.0
            
        # EMA filter on derivative (alpha = 0.25)
        self._filtered_derivative = 0.25 * raw_derivative + 0.75 * self._filtered_derivative
        d = self.kd * self._filtered_derivative
        
        self._prev_error = error

        return p + i + d

    def reset(self):
        """Reset integral and derivative state."""
        self._integral = 0.0
        self._prev_error = 0.0
        self._filtered_derivative = 0.0


# ─────────────────────────────────────────────────────────────
#  Line Sensor Reader (GPIO)
# ─────────────────────────────────────────────────────────────

class LineSensor:
    """Reads N digital GPIO pins for line detection.

    Uses libgpiod v1 API (python3-gpiod from apt on Ubuntu 22.04).
    """

    def __init__(self, chip_name: str, pins: list, invert: bool = True):
        """
        Args:
            chip_name: GPIO chip, e.g. 'gpiochip0' (Pi 4, Ubuntu 22.04)
            pins:      List of GPIO pin numbers [leftmost, ..., rightmost]
            invert:    If True, invert readings (TCRT5000: LOW = line detected)
        """
        if gpiod is None:
            raise RuntimeError('gpiod not installed: apt install python3-gpiod')

        self._invert = invert
        self._chip = gpiod.Chip(chip_name)
        self._lines = self._chip.get_lines(pins)
        self._lines.request(consumer='agv_line_sensor', type=gpiod.LINE_REQ_DIR_IN)

    def read(self) -> list:
        """Read all sensor pins.

        Returns:
            List of int (0 or 1). 1 = line detected, 0 = no line.
        """
        raw = list(self._lines.get_values())
        if self._invert:
            return [1 - v for v in raw]
        return raw

    def close(self):
        """Release GPIO resources."""
        self._lines.release()
        self._chip.close()


# ─────────────────────────────────────────────────────────────
#  Logic Core Node
# ─────────────────────────────────────────────────────────────

class LogicCoreNode(Node):
    """Main control node: line following + intersection handling."""

    # FSM States
    IDLE            = 'IDLE'
    FOLLOWING_LINE  = 'FOLLOWING_LINE'
    AT_INTERSECTION = 'AT_INTERSECTION'
    BRAKING         = 'BRAKING'
    TURNING         = 'TURNING'
    STOPPED         = 'STOPPED'
    MANUAL          = 'MANUAL'

    def __init__(self):
        super().__init__('logic_core')

        # ── Parameters ────────────────────────────────────────
        self.declare_parameter('kp', 30.0)
        self.declare_parameter('ki', 0.0)
        self.declare_parameter('kd', 10.0)
        self.declare_parameter('base_speed', 40)
        self.declare_parameter('gpio_pins', [17, 27, 22, 23, 24])
        self.declare_parameter('gpio_chip', 'gpiochip0')
        self.declare_parameter('invert_sensors', True)
        self.declare_parameter('sensor_weights', [-2.0, -1.0, 0.0, 1.0, 2.0])
        self.declare_parameter('loop_rate', 50.0)
        self.declare_parameter('turn_speed', 45)
        self.declare_parameter('turn_duration', 0.8)

        # Read params
        kp           = self.get_parameter('kp').value
        ki           = self.get_parameter('ki').value
        kd           = self.get_parameter('kd').value
        self._base_speed   = self.get_parameter('base_speed').value
        gpio_pins    = self.get_parameter('gpio_pins').value
        gpio_chip    = self.get_parameter('gpio_chip').value
        invert       = self.get_parameter('invert_sensors').value
        self._weights      = self.get_parameter('sensor_weights').value
        loop_rate    = self.get_parameter('loop_rate').value
        self._turn_speed   = self.get_parameter('turn_speed').value
        self._turn_duration = self.get_parameter('turn_duration').value

        # RFID Route Table
        self.declare_parameter('rfid_tags', ['DUMMY'])
        self.declare_parameter('rfid_actions', ['straight'])
        self.declare_parameter('intersection_timeout', 0.8)
        self.declare_parameter('grace_period', 0.25)

        tags = self.get_parameter('rfid_tags').value
        actions = self.get_parameter('rfid_actions').value
        self._intersection_timeout = self.get_parameter('intersection_timeout').value
        self._grace_period = self.get_parameter('grace_period').value

        # Build route table dictionary (fallback from YAML)
        self._route_table = {}
        for t, a in zip(tags, actions):
            if t != 'DUMMY':
                self._route_table[t] = a
        self.get_logger().info(f'Route table (YAML): {self._route_table}')

        # ── PID ────────────────────────────────────────────────
        self._pid = PIDController(kp, ki, kd)

        # ── Line Sensor ────────────────────────────────────────
        self._sensor = LineSensor(gpio_chip, gpio_pins, invert)

        # ── State Machine ──────────────────────────────────────
        self._state = self.IDLE
        self._last_rfid_tag = ''
        self._last_rfid_time = 0.0
        self._rfid_pending = False
        self._rfid_cooldown = 0.0   # Ignore RFID for N seconds after action
        self._brake_start = 0.0     # Timestamp when braking started
        self._turn_start = 0.0
        self._turn_dir = 0       # -1=left, +1=right
        self._lost_line_time = 0.0  # Track when line was lost
        self._intersection_time = 0.0
        self._intersection_cooldown = 0.0  # Prevent re-trigger after leaving intersection
        self._last_position = 0.0  # Track last known line position for recovery
        self._auto_speed_factor = 1.0  # Use full base_speed configured in yaml

        # ── Publishers ─────────────────────────────────────────
        self._pub_cmd   = self.create_publisher(String, '/cmd_pwm', 10)
        self._pub_state = self.create_publisher(String, '/robot_state', 10)

        # ── Subscribers ────────────────────────────────────────
        self.create_subscription(String, '/rfid_tag', self._on_rfid, 10)
        self.create_subscription(String, '/robot_cmd', self._on_robot_cmd, 10)
        self.create_subscription(String, '/route_table', self._on_route_table, 10)

        # ── Control Loop ───────────────────────────────────────
        self._last_time = time.monotonic()
        self.create_timer(1.0 / loop_rate, self._control_loop)

        self.get_logger().info(
            f'Logic core ready (PID: {kp}/{ki}/{kd}, '
            f'base_speed={self._base_speed}, rate={loop_rate}Hz, '
            f'GPIO={gpio_pins} on {gpio_chip})'
        )

    # ── Motor Commands ────────────────────────────────────────

    def _cmd(self, left: int, right: int):
        """Publish motor command, clamped to [-100, 100]."""
        left  = max(-100, min(100, left))
        right = max(-100, min(100, right))
        msg = String()
        msg.data = json.dumps({'left': left, 'right': right})
        self._pub_cmd.publish(msg)

    def _publish_state(self, sensors: list, position, pid_out: float, left_pwm: int = 0, right_pwm: int = 0):
        """Publish robot state for dashboard/debugging."""
        msg = String()
        msg.data = json.dumps({
            'state': self._state,
            'sensors': sensors,
            'position': round(position, 3) if position is not None else None,
            'pid_output': round(pid_out, 2),
            'motors': {'left': left_pwm, 'right': right_pwm},
            'base_speed': self._base_speed,
            'last_rfid': self._last_rfid_tag,
            'ts': time.time(),
        })
        self._pub_state.publish(msg)

    # ── Sensor Processing ─────────────────────────────────────

    def _calc_position(self, sensors: list):
        """Weighted average position from binary sensor array with EMA smoothing.

        Returns:
            float in [-2.0, 2.0] if line detected, None otherwise.
        """
        active_sum = sum(sensors)
        if active_sum == 0:
            self._smoothed_pos = None  # Reset smoothing when line lost
            return None  # No line detected

        raw_pos = sum(s * w for s, w in zip(sensors, self._weights)) / active_sum
        
        # Smooth position to prevent jerking between widely spaced sensors
        if getattr(self, '_smoothed_pos', None) is None:
            self._smoothed_pos = raw_pos
        else:
            self._smoothed_pos = 0.6 * raw_pos + 0.4 * self._smoothed_pos
            
        return self._smoothed_pos

    def _is_intersection(self, sensors: list) -> bool:
        """Detect intersection: 4+ sensors active = crossing."""
        return sum(sensors) >= 4

    # ── Control Loop ──────────────────────────────────────────

    def _control_loop(self):
        """Main loop running at loop_rate Hz."""
        now = time.monotonic()
        dt = now - self._last_time
        self._last_time = now

        # ── MANUAL: web_bridge controls motors, do nothing ────
        if self._state == self.MANUAL:
            return

        sensors = self._sensor.read()

        # ── IDLE / STOPPED: publish state only, no motor cmd ──
        if self._state in (self.IDLE, self.STOPPED):
            self._publish_state(sensors, 0.0, 0.0)
            return

        # ── BRAKING: stop briefly to kill momentum before turn ──
        if self._state == self.BRAKING:
            elapsed = now - self._brake_start
            self._cmd(0, 0)  # Hold motors stopped
            if elapsed >= 0.3:  # 300ms brake
                # Braking done → start actual turn
                self._state = self.TURNING
                self._turn_start = time.monotonic()
                self.get_logger().info(f'Brake done → TURNING {"left" if self._turn_dir < 0 else "right"}')
            self._publish_state(sensors, 0.0, 0.0)
            return

        # ── TURNING: blind turn for fixed duration ────────────
        if self._state == self.TURNING:
            elapsed = now - self._turn_start
            if elapsed < self._turn_duration:
                spd = self._turn_speed
                if self._turn_dir < 0:   # Turn left
                    self._cmd(-spd, spd)
                else:                     # Turn right
                    self._cmd(spd, -spd)
            else:
                # Done turning → resume following
                self._state = self.FOLLOWING_LINE
                self._pid.reset()
                self.get_logger().info('Turn complete → FOLLOWING_LINE')
            self._publish_state(sensors, 0.0, 0.0)
            return

        # ── AT_INTERSECTION: PID chậm + chờ RFID ─────────────
        if self._state == self.AT_INTERSECTION:
            elapsed = now - self._intersection_time

            # Check pending RFID tag (quét trước khi vào intersection)
            if getattr(self, '_rfid_pending', False) and self._last_rfid_tag:
                self.get_logger().info(f'Using pending RFID tag: {self._last_rfid_tag}')
                self._rfid_pending = False
                self._execute_route(self._last_rfid_tag)
                return

            # Timeout: tự đi thẳng nếu không quét được thẻ RFID
            if elapsed > self._intersection_timeout:
                self.get_logger().info('Intersection timeout → go straight')
                self._state = self.FOLLOWING_LINE
                self._pid.reset()
                self._intersection_cooldown = now
                self._publish_state(sensors, 0.0, 0.0)
                return

            # Tiếp tục bám line bằng PID nhưng tốc độ chậm (~30%)
            position = self._calc_position(sensors)
            if position is not None:
                slow_speed = int(self._base_speed * 0.3)
                error = position
                pid_output = self._pid.compute(error, dt)
                left = int(slow_speed + pid_output)
                right = int(slow_speed - pid_output)
                self._cmd(left, right)
                self._last_position = position
            else:
                # Mất line ở ngã tư → creep forward chậm
                self._cmd(int(self._base_speed * 0.2), int(self._base_speed * 0.2))

            self._publish_state(sensors, position if position is not None else 0.0, 0.0)
            return

        # ── FOLLOWING_LINE: PID control ───────────────────────
        if self._state == self.FOLLOWING_LINE:
            # Check for intersection (with cooldown to prevent re-trigger)
            if self._is_intersection(sensors) and (now - self._intersection_cooldown > 1.0):
                self.get_logger().info('Intersection detected → AT_INTERSECTION')
                self._state = self.AT_INTERSECTION
                self._intersection_time = now
                
                # Check if we have a pending RFID tag (scanned before intersection detected)
                if getattr(self, '_rfid_pending', False) and self._last_rfid_tag:
                    self.get_logger().info(f'Using pending RFID tag: {self._last_rfid_tag}')
                    self._rfid_pending = False
                    self._execute_route(self._last_rfid_tag)
                    return
                
                self._publish_state(sensors, 0.0, 0.0)
                return

            position = self._calc_position(sensors)

            if position is None:
                # Line lost — Grace Period trước khi pivot search
                if self._lost_line_time == 0.0:
                    self._lost_line_time = now

                grace_elapsed = now - self._lost_line_time

                if grace_elapsed < self._grace_period:
                    # GRACE PERIOD: giữ PID output cũ, dùng last_position
                    error = self._last_position
                    pid_output = self._pid.compute(error, dt)
                    left = int(self._base_speed + pid_output)
                    right = int(self._base_speed - pid_output)
                    self._cmd(left, right)
                    self._publish_state(sensors, self._last_position, pid_output)
                    return
                else:
                    # Hết grace period → pivot search
                    if grace_elapsed < self._grace_period + 0.05:
                        self.get_logger().warn('Line lost! Grace expired → Pivot searching...')
                    search_speed = int(self._base_speed * 0.85)
                    if self._last_position >= 0:
                        self._cmd(search_speed, -search_speed)
                    else:
                        self._cmd(-search_speed, search_speed)
                    self._publish_state(sensors, 0.0, 0.0)
                    return
            else:
                self._lost_line_time = 0.0  # Reset lost timer
                self._last_position = position  # Remember direction

            # ── Dynamic Speed: smooth linear slowdown on curves ──
            # Smooth curve: speed = base * factor * max(0.2, 1.0 - 0.4 * |pos|)
            abs_pos = abs(position)
            speed_factor = max(0.2, 1.0 - 0.4 * abs_pos)
            effective_speed = int(self._base_speed * self._auto_speed_factor * speed_factor)

            # PID
            error = position   # Positive position (line right) → steer right
            pid_output = self._pid.compute(error, dt)

            left  = int(effective_speed + pid_output)
            right = int(effective_speed - pid_output)

            self._cmd(left, right)
            self._publish_state(sensors, position, pid_output, left, right)

    # ── RFID Handler ──────────────────────────────────────────

    def _on_rfid(self, msg: String):
        """Handle RFID tag — execute route action immediately."""
        tag = msg.data
        self._last_rfid_tag = tag
        self._last_rfid_time = time.monotonic()
        now = time.monotonic()
        self.get_logger().info(f'RFID tag: {tag} (state={self._state})')

        # Cooldown: ignore RFID for a few seconds after executing an action
        if now < self._rfid_cooldown:
            self.get_logger().info(f'RFID cooldown active, ignoring tag')
            return

        # Execute in any auto state: FOLLOWING_LINE or AT_INTERSECTION
        if self._state in (self.FOLLOWING_LINE, self.AT_INTERSECTION):
            action = self._route_table.get(tag)
            if action is not None:
                # Tag has assigned action → execute immediately
                self.get_logger().info(f'RFID EXECUTE NOW: {tag} → {action}')
                # Set cooldown: 3s for turns, 1s for stop
                if action in ('left', 'right', 'uturn'):
                    self._rfid_cooldown = now + 3.0
                elif action == 'stop':
                    self._rfid_cooldown = now + 1.0
                self._execute_route(tag)
            else:
                # Tag not in route table → ignore (keep following line)
                self.get_logger().info(f'Tag {tag} not in route table, ignoring')
        else:
            # MANUAL, STOPPED, TURNING etc → just buffer
            self._rfid_pending = True

    def _execute_route(self, tag: str):
        action = self._route_table.get(tag, 'straight')
        self.get_logger().info(
            f'EXECUTE: tag={tag}, action={action}, '
            f'route_table={self._route_table}'
        )

        if action == 'left':
            self._intersection_cooldown = time.monotonic()
            self.turn(-1)
        elif action == 'right':
            self._intersection_cooldown = time.monotonic()
            self.turn(1)
        elif action == 'uturn':
            self._intersection_cooldown = time.monotonic()
            self.turn(-1)  # U-turn sử dụng turn trái
        elif action == 'stop':
            self.stop()
        else:  # 'straight' hoặc tag không có trong bảng
            self._state = self.FOLLOWING_LINE
            self._pid.reset()
            self._intersection_cooldown = time.monotonic()

    def _on_route_table(self, msg: String):
        """Update route table from web bridge."""
        try:
            new_table = json.loads(msg.data)
            if isinstance(new_table, dict):
                self._route_table = new_table
                self.get_logger().info(f'Route table updated: {self._route_table}')
        except (json.JSONDecodeError, TypeError) as e:
            self.get_logger().warn(f'Invalid route_table payload: {e}')

    # ── Public Control API ────────────────────────────────────

    def start(self):
        """Start line following."""
        self._state = self.FOLLOWING_LINE
        self._pid.reset()
        self._lost_line_time = 0.0
        self.get_logger().info('▶ Started line following')

    def stop(self):
        """Stop robot."""
        self._state = self.STOPPED
        self._cmd(0, 0)
        self.get_logger().info('■ Stopped')

    def turn(self, direction: int):
        """Initiate a turn. direction: -1=left, +1=right.
        Goes through BRAKING → TURNING to kill momentum first."""
        self._state = self.BRAKING
        self._turn_dir = direction
        self._brake_start = time.monotonic()
        self._cmd(0, 0)  # Stop motors immediately
        self.get_logger().info(f'⏸ Braking before {"left" if direction < 0 else "right"} turn')

    # ── Web Command Handler ───────────────────────────────────

    def _on_robot_cmd(self, msg: String):
        """Handle commands from web bridge: start, stop, manual, left, right."""
        cmd = msg.data.strip().lower()
        self.get_logger().info(f'RECEIVED robot_cmd: {cmd}')
        
        try:
            if cmd == 'start':
                self._state = self.FOLLOWING_LINE
                self._pid.reset()
                self._lost_line_time = 0.0
                self._intersection_cooldown = 0.0
                self.get_logger().info('Mode → AUTO (FOLLOWING_LINE)')
            elif cmd == 'stop':
                self._state = self.STOPPED
                self._cmd(0, 0)
                self.get_logger().info('Mode → STOPPED')
            elif cmd == 'manual':
                self._state = self.MANUAL
                self._cmd(0, 0)
                self.get_logger().info('Mode → MANUAL (web control)')
            elif cmd == 'left':
                self.turn(-1)
            elif cmd == 'right':
                self.turn(1)
            else:
                self.get_logger().warn(f'Unknown robot_cmd: {cmd}')
        except Exception as e:
            self.get_logger().error(f'Error processing robot_cmd: {e}')

    # ── Cleanup ───────────────────────────────────────────────

    def destroy_node(self):
        self._cmd(0, 0)
        self._sensor.close()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = LogicCoreNode()
    # Don't auto-start — let web_bridge or /robot_cmd control start/stop
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
