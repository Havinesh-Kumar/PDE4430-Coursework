from setuptools import find_packages, setup

package_name = 'bay_bot_control'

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
    maintainer='havinesh',
    maintainer_email='m.havineshkumar@gmail.com',
    description='Keyboard teleoperation and safety layer for the bay robot',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'bay_teleop = bay_bot_control.bay_teleop:main',
            'bay_autonomy = bay_bot_control.bay_autonomy:main',
            'cmd_vel_relay = bay_bot_control.cmd_vel_relay:main',
            'bay_deliver = bay_bot_control.bay_deliver:main',
        ],
    },
)
