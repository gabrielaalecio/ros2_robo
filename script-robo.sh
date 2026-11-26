cd ~/ros2_ws
source /opt/ros/humble/setup.bash
colcon build --packages-select robo_navigation --symlink-install


source /opt/ros/humble/setup.bash
source ~/ros2_ws/install/setup.bash
ros2 launch robo_navigation navigation.launch.py
