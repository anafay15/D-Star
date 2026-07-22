import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'dstar_nav'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='your_name',
    maintainer_email='you@example.com',
    description='Incremental D* Lite global planner and pure-pursuit tracker for a TurtleBot in Gazebo',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'dstar_planner = dstar_nav.dstar_lite_planner:main',
            'dstar_tracker = dstar_nav.tracker:main',
        ],
    },
)
