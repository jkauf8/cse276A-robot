from setuptools import find_packages, setup

package_name = 'robot_control'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', ['launch/robot_teleop_launch.py']),
        ('share/' + package_name + '/config', ['config/waypoints.txt', 'config/hw2_waypoints.txt',
                                               'config/localization_full.yaml', 'config/apriltag_hw2.yaml',
                                               'config/slam_full.yaml', 'config/apriltag_hw3.yaml',
                                               'config/hw3_square.txt', 'config/hw3_octagon.txt',
                                               'config/hw4_world.yaml', 'config/hw4_fast.txt', 'config/hw4_safe.txt',
                                               'config/hw4_localization.yaml', 'config/apriltag_hw4.yaml',
                                               'config/hw5_world.yaml', 'config/hw5_sweep.txt',
                                               'config/hw5_localization.yaml']),
        ('share/' + package_name + '/launch', ['launch/tag_detection_launch.py', 'launch/localization_launch.py',
                                               'launch/slam_launch.py', 'launch/hw4_launch.py',
                                               'launch/hw5_launch.py']),
    ],
    install_requires=[
        'setuptools',
        'pyserial>=3.5',
        'pynput>=1.7.0',
        'numpy>=1.20.0',
    ],
    zip_safe=True,
    maintainer='root',
    maintainer_email='chl235@ucsd.edu',
    description='Robot motor controller with keyboard input for ROS2',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'motor_control = robot_control.motor_control:main',
            'keyboard_control = robot_control.keyboard_control:main',
            'velocity_control = robot_control.velocity_control:main',
            'localization_control = robot_control.localization_control:main',
            'slam_control = robot_control.slam_control:main',
            'hw4_control = robot_control.hw4_control:main',
            'hw5_control = robot_control.hw5_control:main',
        ],
    },
)