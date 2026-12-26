from glob import glob

from setuptools import setup

name = 'my_robot'

setup(
    name=name,
    version='0.2.0',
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
        'noisy_odometry = my_robot.noisy_odometry:main',
        'door_sensor = my_robot.door_sensor:main',
        'corridor_filter = my_robot.corridor_filter:main',
        'drive_corridor = my_robot.drive_corridor:main',
        'banana = my_robot.banana:main',
    ]},
)
