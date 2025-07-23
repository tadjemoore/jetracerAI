from setuptools import setup
from glob import glob
import os

package_name = 'jetbot_sensors'

setup(
    name=package_name,
    version='0.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='root',
    maintainer_email='N1338495@my.ntu.ac.uk',
    description='TODO: Package description',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'imu_sensor_node = jetbot_sensors.imu_sensor_node:main',
            'battery_monitor_node = jetbot_sensors.battery_monitor_node:main',
            'wheel_encoder_node = jetbot_sensors.wheel_encoder_node:main',
            'oled_display_node = jetbot_sensors.oled_display_node:main',
            'csi_camera_node = jetbot_sensors.csi_camera_node:main',
            'lidar_node = jetbot_sensors.lidar_node:main',
        ],
    },
)
