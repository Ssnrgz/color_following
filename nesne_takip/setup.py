from setuptools import find_packages, setup
import os
from glob import glob

package_name = 'nesne_takip'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),

        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),

        (os.path.join('share', package_name, 'worlds'), glob('worlds/*.world')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Şevval Eymen Nergiz',
    maintainer_email='svvlnrgz@gmail.com',
    description='HSV color target tracking with LiDAR stop distance for TurtleBot3 in Gazebo (ROS 2 Humble)',
    license='All rights reserved',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
              
            'control = nesne_takip.control:main',
            'tespit_ayar = nesne_takip.tespit_ayar:main',
        ],
    },
)
