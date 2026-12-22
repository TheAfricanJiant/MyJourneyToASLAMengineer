from glob import glob

from setuptools import setup

name = 'my_robot'

setup(
    name=name,
    version='0.14.0',
    packages=[name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + name]),
        ('share/' + name, ['package.xml']),
        ('share/' + name + '/urdf', glob('urdf/*')),
        ('share/' + name + '/worlds', glob('worlds/*')),
        ('share/' + name + '/launch', glob('launch/*')),
        ('share/' + name + '/config', glob('config/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    entry_points={'console_scripts': [
        'noisy_sensors = my_robot.noisy_sensors:main',
        'my_filter = my_robot.my_filter:main',
        'mapper = my_robot.mapper:main',
        'three_maps = my_robot.three_maps:main',
        'calibrate = my_robot.calibrate:main',
        'course_graphs = my_robot.course_graphs:main',
        'close_loop = my_robot.close_loop:main',
        'run_slam = my_robot.run_slam:main',
        'slam_node = my_robot.slam_node:main',
        'carmen_to_bag = my_robot.carmen_to_bag:main',
        'building = my_robot.building:main',
        'toolbox_logger = my_robot.toolbox_logger:main',
        'drive_path = my_robot.drive_path:main',
    ]},
)
