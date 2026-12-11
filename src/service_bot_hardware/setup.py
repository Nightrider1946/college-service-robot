from setuptools import setup

package_name = 'service_bot_hardware'

setup(
    name=package_name,
    version='0.0.1',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='narendra',
    maintainer_email='narendra@todo.todo',
    description='ESP32 serial bridge with wheel odometry for the service bot',
    license='TODO',
    entry_points={
        'console_scripts': [
            'odom_bridge = service_bot_hardware.odom_bridge:main',
        ],
    },
)
