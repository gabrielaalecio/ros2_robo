import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


# Topicos que precisam cruzar a fronteira ROS 2 <-> Gazebo (gz-transport).
# Sem esta ponte o comando de velocidade nunca chega ao plugin Ackermann
# e os sensores nunca chegam ao no de navegacao.
#   ']' = ROS -> Gazebo (comando de velocidade)
#   '[' = Gazebo -> ROS (sensores)
# A IMU nao e mais usada (use_imu: false): o rumo vem do GPS.
# Se voltar a usa-la, adicione '/imu@sensor_msgs/msg/Imu[gz.msgs.IMU'.
BRIDGE_TOPICS = [
    '/model/robo/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist',
    '/navsat@sensor_msgs/msg/NavSatFix[gz.msgs.NavSat',
    '/us_frente_centro@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
    '/us_frente_esq@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
    '/us_frente_dir@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
    '/us_lado_esq@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
    '/us_lado_dir@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
]


def generate_launch_description():
    config = os.path.join(
        get_package_share_directory('robo_navigation'),
        'config',
        'navigation_params.yaml'
    )

    bridge_arg = DeclareLaunchArgument(
        'bridge',
        default_value='true',
        description=(
            'Sobe o ros_gz_bridge para cmd_vel, GPS e LiDARs. '
            'Use bridge:=false se a ponte ja for lancada em outro launch.'
        ),
    )

    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='ros_gz_bridge',
        output='screen',
        arguments=BRIDGE_TOPICS,
        condition=IfCondition(LaunchConfiguration('bridge')),
    )

    navigation = Node(
        package='robo_navigation',
        executable='navigation_node',
        name='navigation_node',
        output='screen',
        parameters=[config],
    )

    return LaunchDescription([
        bridge_arg,
        bridge,
        navigation,
    ])
