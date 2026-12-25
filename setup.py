from glob import glob

from setuptools import find_packages, setup

package_name = 'neoracer_ros2_driver'

setup(
    name=package_name,
    version='0.9.3',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        # *.local.yaml: per-car files from before the car profile, which
        # `racecar profile migrate` moves out; the driver never reads them here.
        (
            'share/' + package_name + '/config',
            [f for f in glob('config/*.yaml') if not f.endswith('.local.yaml')],
        ),
        # The Lichtblick layout ships with the configs; a user imports it by hand.
        ('share/' + package_name + '/config', glob('config/*.json')),
        # Nav2 behavior trees.
        ('share/' + package_name + '/config', glob('config/*.xml')),
        ('share/' + package_name + '/urdf', glob('urdf/*.xacro')),
        # Weights are gitignored; this ships whatever a given car has dropped in.
        ('share/' + package_name + '/models', glob('models/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='chrisclai',
    maintainer_email='chrisclai02@gmail.com',
    description=(
        'Backend ROS2 driver for neoracer v1 with OSRbot software '
        'stack support, in collaboration with Seeed Studio'
    ),
    license='GPL-3.0-only',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'controller = neoracer_ros2_driver.controller:main',
            'camera = neoracer_ros2_driver.camera:main',
            'inference_node = neoracer_ros2_driver.inference_node:main',
            'gamepad_node = neoracer_ros2_driver.gamepad_node:main',
            'mux_node = neoracer_ros2_driver.mux_node:main',
            'nav_bridge_node = neoracer_ros2_driver.nav_bridge_node:main',
            'nav_server_node = neoracer_ros2_driver.nav_server_node:main',
            'throttle_node = neoracer_ros2_driver.throttle_node:main',
            'led_matrix = neoracer_ros2_driver.led_matrix_node:main',
            'autonomy_node = neoracer_ros2_driver.autonomy_node:main',
        ],
    },
)
