from glob import glob
import os

from setuptools import find_packages, setup

package_name = 'nesne_takip'

setup(
    name=package_name,
    version='1.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        (os.path.join('share', package_name, 'worlds'), glob('worlds/*.world')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Ssnrgz',
    maintainer_email='svvlnrgz@gmail.com',
    description='HSV colour-target tracking with LiDAR stop distance for TurtleBot3 (ROS 2).',
    license='Proprietary',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'control = nesne_takip.kontrol:main',
            'tespit_ayar = nesne_takip.tespit_ayar:main',
        ],
    },
)
