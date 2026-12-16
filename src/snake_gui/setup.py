from setuptools import find_packages, setup

package_name = 'snake_gui'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        (
            'share/ament_index/resource_index/packages',
            ['resource/' + package_name],
        ),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='developer',
    maintainer_email='developer@example.com',
    description='Integrated GUI console for Decommissioning Robocon',
    license='MIT',
    entry_points={
        'console_scripts': [
            'gui_node = snake_gui.main_window:main',
        ],
    },
)