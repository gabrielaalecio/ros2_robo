from setuptools import setup
from glob import glob
import os

package_name = 'robo_navigation'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='robo_navigation',
    maintainer_email='usuario@example.com',
    description='Navegacao por GPS, IMU, trajetoria e obstaculos.',
    license='MIT',
    entry_points={
        'console_scripts': [
            'sensor_monitor = robo_navigation.sensor_monitor:main',
            'navigation_node = robo_navigation.navigation_node:main',
        ],
    },
)
