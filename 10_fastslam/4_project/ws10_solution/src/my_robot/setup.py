from glob import glob

from setuptools import setup

name = 'my_robot'

setup(
    name=name,
    version='0.10.0',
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
        'landmark_sensor = my_robot.landmark_sensor:main',
        'localizer = my_robot.localizer:main',
        'drive_path = my_robot.drive_path:main',
        'slam = my_robot.slam:main',
        'course_data = my_robot.course_data:main',
        'unscented_demo = my_robot.unscented_demo:main',
        'compare = my_robot.compare:main',
        'family = my_robot.family:main',
        'versus = my_robot.versus:main',
    ]},
)
