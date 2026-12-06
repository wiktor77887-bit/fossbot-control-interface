import os

from setuptools import find_packages, setup
from glob import glob

package_name = 'fossbot_control_interface'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Wojciech Frontczak, Wiktor Cemel',
    maintainer_email='161883043+WojciechFrontczak@users.noreply.github.com, wiktor77887@gmail.com',
    description='Interface for controlling the FOSSBot mobile robot: click teleoperation, gesture control and a live dashboard.',
    license='MIT',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'click_teleop = fossbot_control_interface.click_teleop:main'
        ],
    },
)
