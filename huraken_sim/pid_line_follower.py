import rclpy
from rclpy.node import Node
from rcl_interfaces.msg import SetParametersResult
from geometry_msgs.msg import Twist
from sensor_msgs.msg import Image


class PidLineFollower(Node):
    def __init__(self):
        super().__init__('pid_line_follower')

        # Deklarasi parameter default
        self.declare_parameter('kp', 0.85)
        self.declare_parameter('ki', 0.00)
        self.declare_parameter('kd', 0.15)
        self.declare_parameter('base_speed', 0.25)
        self.declare_parameter('min_speed', 0.10)
        self.declare_parameter('speed_drop_gain', 0.04)
        self.declare_parameter('max_angular', 2.50)
        self.declare_parameter('ir_threshold', 120.0)
        self.declare_parameter('control_rate', 50.0)

        self._load_params()
        self.add_on_set_parameters_callback(self._on_param_change)

        # Bobot sensor dari kiri (ir_0) ke kanan (ir_8)
        # Positif = garis di kiri (butuh angular.z positif / belok kiri)
        self.weights = [4.0, 3.0, 2.0, 1.0, 0.0, -1.0, -2.0, -3.0, -4.0]
        self.ir_values = [255.0] * 9
        self.sensor_ready = [False] * 9

        # State PID
        self.prev_error = 0.0
        self.last_valid_error = 0.0
        self.integral = 0.0
        self.integral_limit = 5.0

        # Subscriber untuk 9 sensor IR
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

        # Publisher kecepatan robot
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)

        # Timer loop kontrol PID
        self.dt = 1.0 / self.control_rate
        self.timer = self.create_timer(self.dt, self._control_loop)
        self.log_counter = 0

        self.get_logger().info('Node PID Line Follower (9-IR) aktif. Menunggu data sensor...')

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
            # Rata-rata intensitas piksel grayscale L8 (0=hitam, 255=putih)
            self.ir_values[idx] = sum(msg.data) / len(msg.data)
            self.sensor_ready[idx] = True

    def _control_loop(self):
        if not all(self.sensor_ready):
            return

        # Konversi ke biner: 1 jika mendeteksi garis hitam, 0 jika lantai putih
        bits = [1 if val < self.ir_threshold else 0 for val in self.ir_values]
        active_count = sum(bits)

        cmd = Twist()

        if active_count > 0:
            # Hitung error posisi garis menggunakan weighted average
            error = sum(b * w for b, w in zip(bits, self.weights)) / active_count
            self.last_valid_error = error

            # Komponen PID
            self.integral = max(
                -self.integral_limit,
                min(self.integral_limit, self.integral + error * self.dt)
            )
            derivative = (error - self.prev_error) / self.dt
            self.prev_error = error

            angular_z = (self.kp * error) + (self.ki * self.integral) + (self.kd * derivative)
            angular_z = max(-self.max_angular, min(self.max_angular, angular_z))

            # Perlambat sedikit saat error besar agar stabil di tikungan
            linear_x = max(self.min_speed, self.base_speed - self.speed_drop_gain * abs(error))

            cmd.linear.x = float(linear_x)
            cmd.angular.z = float(angular_z)
        else:
            # Recovery jika garis sempat hilang: putar ke arah terakhir garis terdeteksi
            cmd.linear.x = float(self.min_speed * 0.5)
            turn_dir = 1.0 if self.last_valid_error >= 0.0 else -1.0
            cmd.angular.z = float(turn_dir * self.max_angular * 0.6)
            error = self.last_valid_error

        self.cmd_pub.publish(cmd)

        # Log status setiap 0.5 detik (25 iterasi pada 50 Hz)
        self.log_counter += 1
        if self.log_counter >= 25:
            self.log_counter = 0
            bit_str = ''.join(str(b) for b in bits)
            self.get_logger().info(
                f'IR:[{bit_str}] | err:{error:+.2f} | v:{cmd.linear.x:.2f} | w:{cmd.angular.z:+.2f}'
            )

    def stop_robot(self):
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
        rclpy.shutdown()


if __name__ == '__main__':
    main()
