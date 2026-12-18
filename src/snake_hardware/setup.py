from setuptools import setup

package_name = 'snake_hardware'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    entry_points={
        'console_scripts': [
            'can2ethernet_node = snake_hardware.can2ethernet_node:main',
            'imu_state_node = snake_hardware.imu_state_node:main',
            'camera_stream_node = snake_hardware.camera_stream_node:main',
        ],
    },
)
