from setuptools import setup
import os
from glob import glob

package_name = 'my_robot_system'

setup(
    name=package_name,
    version='0.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'models'), glob('models/*.engine')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='root',
    maintainer_email='root@todo.todo',
    description='TODO: Package description',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'camera_node = my_robot_system.camera_node:main',
            'ml_fusion_node_new = my_robot_system.ml_fusion_node_new:main',
            'lidar_camera_projection = my_robot_system.lidar_camera_projection:main',
            'serial_node = my_robot_system.serial_node:main',
            'ml_node_new = my_robot_system.ml_node_new:main',
            'get_intrinsic_camera_calibration = my_robot_system.get_intrinsic_camera_calibration:main',
            'yaw_calib = my_robot_system.yaw_calib:main',
            'recognition_node = my_robot_system.recognition_node:main',
            'pose_map = my_robot_system.pose_map:main',
            'ros_api = my_robot_system.ros_api:main',
            'thermo_rgb_fusion_node = my_robot_system.thermo_rgb_fusion_node:main',



        ],
    },
)