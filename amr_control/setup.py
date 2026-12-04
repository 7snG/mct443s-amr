import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'amr_control'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Hassan Gamal Elhag',
    maintainer_email='todo@example.com',
    description='Lane following and obstacle avoidance controller for the MCT443s AMR project',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'controller_node = amr_control.controller_node:main',
            'run_monitor = amr_control.run_monitor_node:main',
        ],
    },
)
