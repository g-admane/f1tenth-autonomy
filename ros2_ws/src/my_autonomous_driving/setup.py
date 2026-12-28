from setuptools import find_packages, setup
import os
from glob import glob

package_name = 'my_autonomous_driving'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/config', ['config/nurburgring.rviz']),
        # --- EXPLICIT FILE COPIES (No globs for these) ---
        # Copy the CSV to install/config/
        ('share/' + package_name + '/config', ['config/Nuerburgring_raceline.csv']),
        # Copy the map files to install/config/maps/
        ('share/' + package_name + '/config/maps', [
            'config/maps/Nuerburgring_map.png',
            'config/maps/Nuerburgring_map.yaml'
        ]),
        # --- LAUNCH FILES (Glob is fine here) ---
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='your_name',
    maintainer_email='your_email@example.com',
    description='Autonomous driving simulation',
    license='GPL-3.0-only',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'simulator_node = my_autonomous_driving.simulator_node:main',
            'controller_node = my_autonomous_driving.controller_node:main',
        ],
    },
)
