import math
import rclpy
from rclpy.node import Node
from rcl_interfaces.msg import SetParametersResult
from geometry_msgs.msg import Twist
from sensor_msgs.msg import Image


class PidLineFollower(Node):
    def __init__(self):
        super().__init__('pid_line_follower')

        self.declare_parameter('kp', 1.80)
        self.declare_parameter('ki', 0.00)
        self.declare_parameter('kd', 0.35)
        self.declare_parameter('base_speed', 1.00)
        self.declare_parameter('min_speed', 0.25)
        self.declare_parameter('speed_drop_gain', 0.45)
        self.declare_parameter('max_angular', 7.00)
        self.declare_parameter('ir_threshold', 120.0)
        self.declare_parameter('control_rate', 60.0)

        self._load_params()
        self.add_on_set_parameters_callback(self._on_param_change)

        self.weights = [4.0, 3.0, 2.0, 1.0, 0.0, -1.0, -2.0, -3.0, -4.0]
        self.ir_values = [255.0] * 9
        self.sensor_ready = [False] * 9

        self.prev_error = 0.0
        self.last_valid_error = 0.0
        self.integral = 0.0
        self.integral_limit = 5.0
        self.lost_counter = 0
        self.last_mode = 'BLK'
        self.transition_hold = 0

        self.ir_subs = []
        for idx in range(9):
            topic = f'/ir_{idx}/image_raw'
            sub = self.create_subscription(
                Image,
                topic,
                lambda msg, i=idx: self._ir_callback(msg, i),
                10
            )
            self.ir_subs.append(sub)

        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)

        self.dt = 1.0 / self.control_rate
        self.timer = self.create_timer(self.dt, self._control_loop)
        self.log_counter = 0

        self.get_logger().info('Node PID Line Follower (Smooth Transition + Exponential Braking) aktif.')

    def _load_params(self):
        self.kp = self.get_parameter('kp').value
        self.ki = self.get_parameter('ki').value
        self.kd = self.get_parameter('kd').value
        self.base_speed = self.get_parameter('base_speed').value
        self.min_speed = self.get_parameter('min_speed').value
        self.speed_drop_gain = self.get_parameter('speed_drop_gain').value
        self.max_angular = self.get_parameter('max_angular').value
        self.ir_threshold = self.get_parameter('ir_threshold').value
        self.control_rate = self.get_parameter('control_rate').value

    def _on_param_change(self, params):
        for p in params:
            if hasattr(self, p.name):
                setattr(self, p.name, p.value)
                self.get_logger().info(f'Parameter diperbarui: {p.name} = {p.value}')
        return SetParametersResult(successful=True)

    def _ir_callback(self, msg: Image, idx: int):
        if len(msg.data) > 0:
            self.ir_values[idx] = sum(msg.data) / len(msg.data)
            self.sensor_ready[idx] = True

    def _control_loop(self):
        if not all(self.sensor_ready):
            return

        dark_bits = [1 if val < self.ir_threshold else 0 for val in self.ir_values]
        dark_count = sum(dark_bits)
        cmd = Twist()

        if self.transition_hold > 0:
            self.transition_hold -= 1
            mode = 'TRN'
            bits = dark_bits
            error = 0.0
            cmd.linear.x = float(self.base_speed * 0.70)
            cmd.angular.z = 0.0
            self._publish_and_log(cmd, mode, bits, error)
            return

        if dark_count == 9:
            mode = 'CRS'
            bits = dark_bits
            error = 0.0
            self.lost_counter = 0
            cmd.linear.x = float(self.base_speed * 0.75)
            cmd.angular.z = 0.0

        elif 6 <= dark_count <= 8:
            if self.last_mode == 'BLK' and abs(self.last_valid_error) < 1.5:
                self.transition_hold = int(0.07 * self.control_rate)
            self.last_mode = 'WHT'
            mode = 'WHT'
            bits = [1 - b for b in dark_bits]
            active_count = sum(bits)
            error = sum(b * w for b, w in zip(bits, self.weights)) / active_count
            self.last_valid_error = error
            self.lost_counter = 0
            cmd.linear.x, cmd.angular.z = self._compute_pid(error)

        elif 1 <= dark_count <= 5:
            is_edge_block = (dark_count >= 4) and (dark_bits[0] == 1 or dark_bits[8] == 1)
            if self.last_mode == 'WHT' and is_edge_block:
                self.transition_hold = int(0.07 * self.control_rate)
                mode = 'TRN'
                bits = dark_bits
                error = 0.0
                cmd.linear.x = float(self.base_speed * 0.70)
                cmd.angular.z = 0.0
            else:
                self.last_mode = 'BLK'
                mode = 'BLK'
                bits = dark_bits
                error = sum(b * w for b, w in zip(bits, self.weights)) / dark_count
                self.last_valid_error = error
                self.lost_counter = 0
                cmd.linear.x, cmd.angular.z = self._compute_pid(error)

        else:
            bits = dark_bits
            self.lost_counter += 1
            # 0.25 detik pada 0.70 m/s = ~17.5 cm (cukup melompati celah 11 cm tanpa bablas di tikungan)
            gap_limit = int(0.25 * self.control_rate)

            if abs(self.last_valid_error) < 2.2 and self.lost_counter <= gap_limit:
                mode = 'GAP'
                error = 0.0
                self.prev_error = 0.0
                cmd.linear.x = float(self.base_speed * 0.70)
                cmd.angular.z = 0.0
            else:
                mode = 'REC'
                error = self.last_valid_error
                self.prev_error = error
                turn_dir = 1.0 if self.last_valid_error >= 0.0 else -1.0
                cmd.linear.x = float(self.min_speed * 0.45)
                cmd.angular.z = float(turn_dir * self.max_angular * 0.65)

        self._publish_and_log(cmd, mode, bits, error)

    def _publish_and_log(self, cmd, mode, bits, error):
        self.cmd_pub.publish(cmd)
        self.log_counter += 1
        if self.log_counter >= 25:
            self.log_counter = 0
            bit_str = ''.join(str(b) for b in bits)
            self.get_logger().info(
                f'[{mode}] IR:[{bit_str}] | err:{error:+.2f} | v:{cmd.linear.x:.2f} | w:{cmd.angular.z:+.2f}'
            )

    def _compute_pid(self, error: float):
        self.integral = max(
            -self.integral_limit,
            min(self.integral_limit, self.integral + error * self.dt)
        )
        derivative = (error - self.prev_error) / self.dt
        self.prev_error = error

        angular_z = (self.kp * error) + (self.ki * self.integral) + (self.kd * derivative)
        angular_z = max(-self.max_angular, min(self.max_angular, angular_z))

        linear_x = self.min_speed + (self.base_speed - self.min_speed) * math.exp(
            -self.speed_drop_gain * (error ** 2)
        )
        return float(linear_x), float(angular_z)

    def stop_robot(self):
        if rclpy.ok():
            self.cmd_pub.publish(Twist())


def main(args=None):
    rclpy.init(args=args)
    node = PidLineFollower()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop_robot()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
