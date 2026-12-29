"""Shared parts of the step films (film01.py, film02.py, ...).

A film: Gazebo with an extra camera, a bag recorded while the robot drives,
then the bag played through my own node, one frame per camera picture,
compressed into a small GIF with ffmpeg. No window opens.
"""
import os
import re
import shutil
import signal
import subprocess
import tempfile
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


# Cameras straight down. A view: x, y of the middle, half the width seen, height, picture size
PILLAR_VIEW = (4.0, 2.4, 6.2, 9.0, 480, 416)   # the 8 m x 5 m lap of steps 03 to 07
HOUSE_VIEW = (3.45, 1.95, 6.6, 20.0, 480, 376)  # the house of steps 08 to 14 (high: walls barely lean)
W, H = PILLAR_VIEW[4:]


def top_camera(view=PILLAR_VIEW):
    x, y, half, z, w, h = view
    return camera(f'{x} {y} {z} 0 1.5708 1.5708', 2 * np.arctan(half / z), w, h)


def top_view(ax, view=PILLAR_VIEW):
    """Make a plot cover exactly the ground the top camera sees, with no ticks."""
    x, y, half, _, w, h = view
    ax.set(xlim=(x - half, x + half), ylim=(y - half * h / w, y + half * h / w),
           xticks=[], yticks=[], xlabel='', ylabel='')
    ax.set_aspect('auto')


def record(folder, world, cam, topics, drive, args=(), launch='sim.launch.py'):
    """Start Gazebo with the camera, record the topics while `drive` runs."""
    text = open(os.path.join(get_package_share_directory('my_robot'), 'worlds', world)).read()
    world_file = os.path.join(folder, 'film.sdf')
    if 'gz-sim-sensors-system' not in text:  # the camera needs it, once
        cam = SENSORS + cam
    open(world_file, 'w').write(re.sub(r'\s*</world>', cam, text))

    quiet = dict(start_new_session=True, env=dict(os.environ, DISPLAY=DISPLAY),
                 stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    jobs = [subprocess.Popen(['ros2', 'launch', 'my_robot', launch, 'gui:=false',
                              f'world:={world_file}', *args], **quiet),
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


def run(world, cam, topics, drive, make_frames, out, args=(), launch='sim.launch.py'):
    """Record, make the frames, compress. With FILM_BAG=<folder> the recording is kept
    there, and reused next time: only the drawing runs again."""
    keep = os.environ.get('FILM_BAG')
    folder = keep or tempfile.mkdtemp()
    try:
        if not os.path.isdir(os.path.join(folder, 'bag')):
            os.makedirs(folder, exist_ok=True)
            record(folder, world, cam, topics, drive, args, launch)
        size = make_frames(folder)
        compress(os.path.join(folder, 'frames.rgb'), size, out)
    finally:
        if keep:
            os.remove(os.path.join(folder, 'frames.rgb'))
        else:
            shutil.rmtree(folder)
