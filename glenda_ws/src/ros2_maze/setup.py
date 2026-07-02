from setuptools import find_packages, setup
import os
from glob import glob

package_name = 'ros2_maze'

setup(
    name=package_name,
    version='0.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        (os.path.join('share', package_name, 'worlds'), glob('worlds/*.world')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='glenda',
    maintainer_email='glenda@todo.todo',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'maze_algo = ros2_maze.maze_algo:main',
            'spawn_unstick = ros2_maze.spawn_unstick:main',
            'teleop_key = ros2_maze.teleop_key:main',
            'tremaux_solver = ros2_maze.tremaux_solver:main',
            'tb3_auto_spawner = ros2_maze.tb3_auto_spawner:main',
        ],
    },
)
