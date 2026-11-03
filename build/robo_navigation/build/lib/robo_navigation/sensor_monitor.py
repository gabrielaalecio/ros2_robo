import math

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import NavSatFix, Imu


class SensorMonitor(Node):
    def __init__(self):
        super().__init__('sensor_monitor')

        self.declare_parameter('gps_topic', '/navsat')
        self.declare_parameter('imu_topic', '/imu')

        gps_topic = self.get_parameter('gps_topic').value
        imu_topic = self.get_parameter('imu_topic').value

        self.gps_subscription = self.create_subscription(
            NavSatFix,
            gps_topic,
            self.gps_callback,
            qos_profile_sensor_data
        )
        self.imu_subscription = self.create_subscription(
            Imu,
            imu_topic,
            self.imu_callback,
            qos_profile_sensor_data
        )

        self.latest_gps = None
        self.latest_imu = None

        self.get_logger().info('Monitoramento iniciado: GPS + IMU (sem odometria).')
        self.get_logger().info(f'GPS: {gps_topic} | IMU: {imu_topic}')

    def gps_callback(self, msg: NavSatFix):
        self.latest_gps = msg
        self.get_logger().info(
            'GPS | lat={:.8f}, lon={:.8f}, alt={:.3f} m | status={}'.format(
                msg.latitude, msg.longitude, msg.altitude, msg.status.status
            )
        )

    def imu_callback(self, msg: Imu):
        self.latest_imu = msg

        q = msg.orientation
        # Yaw em radianos, calculado a partir do quaternion.
        sin_yaw = 2.0 * (q.w * q.z + q.x * q.y)
        cos_yaw = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        yaw = math.atan2(sin_yaw, cos_yaw)
        yaw_deg = math.degrees(yaw)

        self.get_logger().info(
            'IMU | yaw={:.4f} rad ({:.2f} graus) | '
            'gyro_z={:.4f} rad/s | accel_x={:.3f}, accel_y={:.3f}, accel_z={:.3f} m/s²'.format(
                yaw, yaw_deg,
                msg.angular_velocity.z,
                msg.linear_acceleration.x,
                msg.linear_acceleration.y,
                msg.linear_acceleration.z
            )
        )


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
