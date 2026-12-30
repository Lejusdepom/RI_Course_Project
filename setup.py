from glob import glob
import os

from setuptools import find_packages, setup


package_name = 'ri_course_project'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        (
            'share/ament_index/resource_index/packages',
            ['resource/' + package_name],
        ),
        ('share/' + package_name, ['package.xml']),
        (
            os.path.join('share', package_name, 'launch'),
            glob('launch/*.launch.py'),
        ),
        (
            os.path.join('share', package_name, 'worlds'),
            glob('worlds/*.sdf'),
        ),
        (
            os.path.join('share', package_name, 'config'),
            glob('config/*'),
        ),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Jules',
    maintainer_email='jules@todo.todo',
    description='RI Course Project: multi-robot simulation for collaborative SLAM',
    license='MIT',
    entry_points={
        'console_scripts': [
            'circle_driver = ri_course_project.circle_driver:main',
            'frontier_explorer = ri_course_project.frontier_explorer:main',
            'fleet_coordinator = ri_course_project.fleet_coordinator:main',
            'bot_comm = ri_course_project.bot_comm:main',
            'odom_to_tf = ri_course_project.odom_to_tf:main',
            'planar_simulator = ri_course_project.planar_simulator:main',
            'planar_viewer = ri_course_project.planar_viewer:main',
        ],
    },
)