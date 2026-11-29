from setuptools import find_packages, setup

package_name = 'amr_perception'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Hassan Gamal Elhag',
    maintainer_email='todo@example.com',
    description='Lane detection for the MCT443s AMR project',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'lane_node = amr_perception.lane_node:main',
            'obstacle_node = amr_perception.obstacle_node:main',
        ],
    },
)
