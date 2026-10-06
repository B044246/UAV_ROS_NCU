from setuptools import find_packages, setup

package_name = 'drone_mission_planner'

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
    maintainer='root',
    maintainer_email='borg0424@gmail.com',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },  
    entry_points={
        'console_scripts': [
            'mission_planner = drone_mission_planner.mission_planner:main',
            'motor_bridge = drone_mission_planner.motor_bridge:main',
            'telemetry_dashboard = drone_mission_planner.telemetry_dashboard:main',
            'teleop_keyboard = drone_mission_planner.teleop_keyboard:main'
        ],
    },
)
