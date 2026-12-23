"""Film step 01: the robot in Gazebo next to the live plot, as one small GIF.

    cd 01_homogeneous_coordinates/4_project/ws01_solution
    source /opt/ros/jazzy/setup.bash && source install/setup.bash
    python3 ../../../misc/film01.py

No window opens. It records a bag while the robot drives the square, then plays
the bag through my pose tracker, so every wheel message is used.
Writes 01_homogeneous_coordinates/4_project/images/square.gif.
"""
import os
import re
import shutil
import signal
import subprocess
import tempfile
import time

import numpy as np
import rclpy
import rosbag2_py
from ament_index_python.packages import get_package_share_directory
from matplotlib.backends.backend_agg import FigureCanvasAgg
from matplotlib.figure import Figure
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

DISPLAY = os.environ.pop('DISPLAY', ':0')  # Gazebo gets it; the tracker must not open a window
import my_robot.pose_tracker as tracker  # noqa: E402

OUT = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '01_homogeneous_coordinates',
                                   '4_project', 'images', 'square.gif'))
TOPICS = ['/film/image', '/joint_states', '/ground_truth']
# A camera above and behind the square, looking at it
CAMERA = '''
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">
      <render_engine>ogre2</render_engine></plugin>
    <model name="film_camera"><static>true</static><pose>1.0 -1.7 2.3 0 0.82 1.5708</pose>
      <link name="link"><sensor name="camera" type="camera"><topic>film/image</topic>
        <update_rate>10</update_rate><camera><horizontal_fov>1.05</horizontal_fov>
        <image><width>640</width><height>480</height></image></camera></sensor></link></model>
  </world>'''


def record(folder):
    """Drive the square in Gazebo and record the camera, wheels and true pose."""
    share = get_package_share_directory('my_robot')
    world = open(os.path.join(share, 'worlds', 'red_box.sdf')).read()
    world_file = os.path.join(folder, 'film.sdf')
    open(world_file, 'w').write(re.sub(r'\s*</world>', CAMERA, world))

    env = dict(os.environ, DISPLAY=DISPLAY)  # Gazebo renders the camera with the screen's GPU
    quiet = dict(start_new_session=True, env=env,
                 stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    jobs = [subprocess.Popen(['ros2', 'launch', 'my_robot', 'sim.launch.py', 'gui:=false',
                              f'world:={world_file}'], **quiet),
            subprocess.Popen(['ros2', 'run', 'ros_gz_bridge', 'parameter_bridge',
                              '/film/image@sensor_msgs/msg/Image[gz.msgs.Image'], **quiet)]
    try:
        time.sleep(12)  # Gazebo starts
        jobs.append(subprocess.Popen(['ros2', 'bag', 'record', '-s', 'mcap',
                                      '-o', os.path.join(folder, 'bag')] + TOPICS, **quiet))
        time.sleep(3)
        subprocess.run(['ros2', 'run', 'my_robot', 'drive_square'], check=True)
        time.sleep(2)   # two more seconds at the end
    finally:
        for job in reversed(jobs):
            os.killpg(job.pid, signal.SIGINT)
            job.wait(timeout=20)


def make_frames(folder):
    """Play the bag through my tracker. Each camera picture plus the plot is one frame."""
    rclpy.init()
    track = tracker.PoseTracker()
    fig = Figure(figsize=(6.4, 4.8), dpi=100)
    canvas = FigureCanvasAgg(fig)
    lines = tracker.make_plot(fig.add_subplot())
    fig.tight_layout()

    bag = rosbag2_py.SequentialReader()
    bag.open(rosbag2_py.StorageOptions(uri=os.path.join(folder, 'bag'), storage_id='mcap'),
             rosbag2_py.ConverterOptions('', ''))
    types = {t.name: get_message(t.type) for t in bag.get_all_topics_and_types()}
    count, size = 0, None
    with open(os.path.join(folder, 'frames.rgb'), 'wb') as frames:
        while bag.has_next():
            topic, data, _ = bag.read_next()
            msg = deserialize_message(data, types[topic])
            if topic == '/joint_states':
                track.on_wheels(msg)
            elif topic == '/ground_truth':
                track.on_truth(msg)
            elif track.true_path:
                picture = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.width, 3)
                tracker.show_paths(lines, track.my_path, track.true_path)
                canvas.draw()
                plot = np.asarray(canvas.buffer_rgba())[:msg.height, :, :3]
                frame = np.hstack([picture, plot])
                frames.write(frame.tobytes())
                size, count = (frame.shape[1], frame.shape[0]), count + 1
    mine = tracker.t2v(track.T)[:2]
    print(f'{count} frames. End: mine {np.round(mine, 3)}, true {np.round(track.true_pose[:2], 3)}')
    rclpy.shutdown()
    return size


def compress(folder, size):
    """10 pictures a second of sim time, played twice as fast, 900 px wide, one palette."""
    subprocess.run(['ffmpeg', '-y', '-loglevel', 'error', '-f', 'rawvideo', '-pix_fmt', 'rgb24',
                    '-s', f'{size[0]}x{size[1]}', '-r', '20',
                    '-i', os.path.join(folder, 'frames.rgb'), '-vf',
                    'fps=12,scale=900:-1:flags=lanczos,split[a][b];'
                    '[a]palettegen=max_colors=96:stats_mode=diff[p];'
                    '[b][p]paletteuse=dither=bayer:bayer_scale=4:diff_mode=rectangle',
                    OUT], check=True)


def main():
    folder = tempfile.mkdtemp()
    try:
        record(folder)
        compress(folder, make_frames(folder))
    finally:
        shutil.rmtree(folder)
    print(f'Saved {OUT} ({os.path.getsize(OUT) / 1e6:.1f} MB)')


if __name__ == '__main__':
    main()
