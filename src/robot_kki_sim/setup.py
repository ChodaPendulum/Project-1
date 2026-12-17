import os
from glob import glob
from setuptools import setup

pkg = 'robot_kki_sim'
setup(
    name=pkg, version='0.2.0', packages=[pkg],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + pkg]),
        ('share/' + pkg, ['package.xml']),
        (os.path.join('share', pkg, 'launch'), glob('launch/*.py')),
        (os.path.join('share', pkg, 'worlds'), glob('worlds/*.sdf')),
        (os.path.join('share', pkg, 'config'), glob('config/*.yaml')),
        (os.path.join('share', pkg, 'rviz'), glob('rviz/*.rviz')),
    ],
    install_requires=['setuptools'], zip_safe=True,
    entry_points={'console_scripts': [
        'mission_node = robot_kki_sim.mission_node:main',
        'vision_node = robot_kki_sim.vision_node:main',
        'viz_node = robot_kki_sim.viz_node:main',
        'generate_world = robot_kki_sim.world_gen:main',
    ]},
)
