from glob import glob

from setuptools import setup

name = 'my_robot'

setup(
    name=name,
    version='0.12.0',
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
        'drive_path = my_robot.drive_path:main',
    ]},
)
