import math
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import NavSatFix, Imu, LaserScan


class SensorMonitor(Node):
    def __init__(self):
        super().__init__('sensor_monitor')
        self.create_subscription(NavSatFix, '/navsat', self.gps_cb, qos_profile_sensor_data)
        self.create_subscription(Imu, '/imu', self.imu_cb, qos_profile_sensor_data)
        self.scan_topics = [
            '/us_frente_centro', '/us_frente_esq', '/us_frente_dir',
            '/us_lado_esq', '/us_lado_dir'
        ]
        for topic in self.scan_topics:
            self.create_subscription(LaserScan, topic, self.make_scan_cb(topic), qos_profile_sensor_data)
        self.get_logger().info('Monitorando GPS, IMU e cinco LaserScan. Nenhum comando de movimento sera enviado.')

    def gps_cb(self, msg):
        self.get_logger().info(
            f'GPS lat={msg.latitude:.8f}, lon={msg.longitude:.8f}, alt={msg.altitude:.2f}, status={msg.status.status}'
        )

    def imu_cb(self, msg):
        q = msg.orientation
        yaw = math.atan2(2.0 * (q.w*q.z + q.x*q.y), 1.0 - 2.0 * (q.y*q.y + q.z*q.z))
        self.get_logger().info(
            f'IMU yaw={yaw:.3f} rad ({math.degrees(yaw):.1f} graus), gyro_z={msg.angular_velocity.z:.3f} rad/s'
        )

    def make_scan_cb(self, topic):
        def callback(msg):
            valid = [r for r in msg.ranges if math.isfinite(r) and msg.range_min <= r <= msg.range_max]
            nearest = min(valid) if valid else float('inf')
            value = f'{nearest:.2f} m' if math.isfinite(nearest) else 'sem retorno valido'
            self.get_logger().info(f'{topic}: menor distancia = {value}')
        return callback


def main(args=None):
    rclpy.init(args=args)
    node = SensorMonitor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
