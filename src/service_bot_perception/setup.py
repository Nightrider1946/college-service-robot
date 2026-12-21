from glob import glob

from setuptools import find_packages, setup

package_name = 'service_bot_perception'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml', 'README.md']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.xml')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
        ('share/' + package_name + '/behavior_trees', glob('behavior_trees/*.xml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='narendra',
    maintainer_email='andhalenarendra2@gmail.com',
    description='Phone camera and person following for the service bot',
    license='MIT',
    extras_require={'test': ['pytest']},
    entry_points={
        'console_scripts': [
            'phone_camera = service_bot_perception.phone_camera:main',
            'person_follower = service_bot_perception.person_follower:main',
        ],
    },
)
