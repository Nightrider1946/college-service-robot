from setuptools import find_packages, setup

package_name = 'service_bot_navigation'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', ['config/locations_example.yaml',
            'config/save_real_map2_locations.sh']),
        ('share/' + package_name + '/web', ['web/index.html']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='narendra',
    maintainer_email='andhalenarendra2@gmail.com',
    description='Named locations for the service bot (record + go to with Nav2)',
    license='TODO: License declaration',
    extras_require={'test': ['pytest']},
    entry_points={
        'console_scripts': [
            'save_location = service_bot_navigation.save_location:main',
            'go_to = service_bot_navigation.go_to:main',
            'web_control = service_bot_navigation.web_control:main',
        ],
    },
)
