from glob import glob
import os

from setuptools import find_packages, setup

package_name = 'my_racing_controller'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*')),
        (os.path.join('share', package_name, 'maps'), glob('maps/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Gaurav',
    maintainer_email='92022020+g-admane@users.noreply.github.com',
    description='Pure Pursuit and LiDAR safety for F1TENTH on the Nürburgring map',
    license='GPL-3.0-only',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'pure_pursuit_node = my_racing_controller.pure_pursuit_node:main',
            'safety_node = my_racing_controller.safety_node:main',
            'localization_error_node = my_racing_controller.localization_error_node:main',
        ],
    },
)
