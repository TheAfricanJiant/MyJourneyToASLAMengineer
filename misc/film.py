"""Shared parts of the step films (film01.py, film02.py, ...).

A film: Gazebo with an extra camera, a bag recorded while the robot drives,
then the bag played through my own node, one frame per camera picture,
compressed into a small GIF with ffmpeg. No window opens.
"""
import os
import re
import signal
import subprocess
import time

import numpy as np
from ament_index_python.packages import get_package_share_directory

# Gazebo needs the screen to render the camera; my nodes must not open their live window
DISPLAY = os.environ.pop('DISPLAY', ':0')
REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


SENSORS = '''
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">
      <render_engine>ogre2</render_engine></plugin>'''


def camera(pose, fov, width, height):
    """SDF for a fixed camera that sends 10 pictures a second on film/image."""
    return f'''
    <model name="film_camera"><static>true</static><pose>{pose}</pose>
      <link name="link"><sensor name="camera" type="camera"><topic>film/image</topic>
        <update_rate>10</update_rate><camera><horizontal_fov>{fov}</horizontal_fov>
        <image><width>{width}</width><height>{height}</height></image></camera></sensor></link></model>
  </world>'''


def record(folder, world, cam, topics, drive):
    """Start Gazebo with the camera, record the topics while `drive` runs."""
    text = open(os.path.join(get_package_share_directory('my_robot'), 'worlds', world)).read()
    world_file = os.path.join(folder, 'film.sdf')
    if 'gz-sim-sensors-system' not in text:  # the camera needs it, once
        cam = SENSORS + cam
    open(world_file, 'w').write(re.sub(r'\s*</world>', cam, text))

    quiet = dict(start_new_session=True, env=dict(os.environ, DISPLAY=DISPLAY),
                 stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    jobs = [subprocess.Popen(['ros2', 'launch', 'my_robot', 'sim.launch.py', 'gui:=false',
                              f'world:={world_file}'], **quiet),
            subprocess.Popen(['ros2', 'run', 'ros_gz_bridge', 'parameter_bridge',
                              '/film/image@sensor_msgs/msg/Image[gz.msgs.Image'], **quiet)]
    try:
        time.sleep(12)  # Gazebo starts
        jobs.append(subprocess.Popen(['ros2', 'bag', 'record', '-s', 'mcap',
                                      '-o', os.path.join(folder, 'bag')] + topics, **quiet))
        time.sleep(3)
        subprocess.run(['ros2', 'run', 'my_robot', drive], check=True, timeout=240)
        time.sleep(2)   # two more seconds at the end
    finally:
        for job in reversed(jobs):
            os.killpg(job.pid, signal.SIGINT)
            job.wait(timeout=20)


def play(folder):
    """Every message of the bag, in time order, as (topic, message)."""
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message

    bag = rosbag2_py.SequentialReader()
    bag.open(rosbag2_py.StorageOptions(uri=os.path.join(folder, 'bag'), storage_id='mcap'),
             rosbag2_py.ConverterOptions('', ''))
    types = {t.name: get_message(t.type) for t in bag.get_all_topics_and_types()}
    while bag.has_next():
        topic, data, _ = bag.read_next()
        yield topic, deserialize_message(data, types[topic])


def picture(msg):
    """A camera message as an image array."""
    return np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.width, 3)


def figure_pixels(canvas):
    canvas.draw()
    return np.asarray(canvas.buffer_rgba())[:, :, :3]


def compress(frames_file, size, out, width=900):
    """10 pictures a second of sim time, played twice as fast, one shared palette."""
    subprocess.run(['ffmpeg', '-y', '-loglevel', 'error', '-f', 'rawvideo', '-pix_fmt', 'rgb24',
                    '-s', f'{size[0]}x{size[1]}', '-r', '20', '-i', frames_file, '-vf',
                    f'fps=12,scale={width}:-1:flags=lanczos,split[a][b];'
                    '[a]palettegen=max_colors=96:stats_mode=diff[p];'
                    '[b][p]paletteuse=dither=bayer:bayer_scale=4:diff_mode=rectangle',
                    out], check=True)
    print(f'Saved {out} ({os.path.getsize(out) / 1e6:.1f} MB)')
