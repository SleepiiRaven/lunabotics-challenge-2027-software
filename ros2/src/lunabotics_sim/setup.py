import os
from glob import glob

from setuptools import find_packages, setup


package_name = 'lunabotics_sim'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'),
            glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'model'),
            glob('model/*')),
        (os.path.join('share', package_name, 'worlds'),
            glob('worlds/*.sdf')),
        (os.path.join('share', package_name, 'worlds', 'textures'),
            glob('worlds/textures/*')),
        (os.path.join('share', package_name, 'parameters'),
            glob('parameters/*.yaml')),
        (os.path.join('share', package_name, 'config'),
            glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='emma',
    maintainer_email='emma@todo.todo',
    description='Gazebo simulation for the Lunabotics robot',
    license='TODO: License declaration',
    entry_points={
        'console_scripts': [
            'course_localizer = lunabotics_sim.course_localizer:main',
            'course_mission = lunabotics_sim.course_mission:main',
        ],
    },
)
