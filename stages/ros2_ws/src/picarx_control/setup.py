from setuptools import find_packages, setup

package_name = 'picarx_control'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='arvydas',
    maintainer_email='arvydas@todo.todo',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'fusion_node = picarx_control.fusion_node:main',
            'hardware_bridge_node = picarx_control.hardware_bridge_node:main',
            'camera_pt_node = picarx_control.camera_pt_node:main',
            'imu_node = picarx_control.imu_node:main',
            'cmd_vel_bridge_node = picarx_control.cmd_vel_bridge_node:main',
            'wheel_odometry_node = picarx_control.wheel_odometry_node:main',
            'base_node = picarx_control.base_node:main',
            'lidar_odom_node = picarx_control.lidar_odom_node:main',
            'explorer_node = picarx_control.explorer_node:main',
            'app_server_node = picarx_control.app_server_node:main',
        ],
    },
)
