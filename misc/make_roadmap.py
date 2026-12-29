"""Draws roadmap.png:  python3 misc/make_roadmap.py   (DONE: the steps with a green tick)"""
import math
import os

from PIL import Image, ImageDraw, ImageFont

DONE = {1, 2, 3}
ROWS = [  # title, colour, [(step, text, star)]
    ('Foundations', '#2a64ad', [(1, 'Homogeneous\ncoordinates', 0), (2, 'Bayes filter', 0)]),
    ('Kalman filters', '#0f7a6e', [(3, 'Kalman filter\n& EKF', 0), (4, 'EKF SLAM', 0), (5, 'Unscented KF', 0),
                                   (6, 'Information\nfilter', 0), (7, 'ROS 2: mine vs\nrobot_localization', 1)]),
    ('Maps & particles', '#9a5a00', [(8, 'Grid maps', 0), (9, 'Particle filter\nmine vs AMCL', 1), (10, 'FastSLAM', 0)]),
    ('Graph SLAM', '#8a3b7c', [(11, 'Least squares', 0), (12, 'Graph SLAM', 0), (13, 'My own SLAM\nvs slam_toolbox', 1),
                               (14, 'My SLAM on a\nknown project', 1)]),
    ('Engineer', '#3f5266', [(15, 'C++ ROS 2 node', 0), (16, 'Nav2: the map\ngets a job', 1)]),
    ('3D & cameras', '#b23b2e', [(17, '3D lidar:\nKISS-ICP', 0), (18, 'Factor graphs:\nGTSAM + IMU', 0), (19, 'Camera SLAM:\nORB-SLAM3', 0)]),
    ('Physical AI', '#2e7d32', [(20, 'Learned SLAM', 1), (21, 'Gaussian\nsplatting SLAM', 0), (22, 'Maps that\nunderstand', 1),
                                (23, 'Robots that act:\nLeRobot', 0)]),
]
X0, W, H, GAP, ROW = 72, 395, 195, 61, 364
F = '/usr/share/fonts/truetype/ubuntu/'
big, mid, txt = ImageFont.truetype(F + 'Ubuntu-B.ttf', 40), ImageFont.truetype(F + 'Ubuntu-M.ttf', 38), ImageFont.truetype(F + 'Ubuntu-R.ttf', 35)
img = Image.new('RGB', (2400, 115 + ROW * len(ROWS) - 60), 'white')
d = ImageDraw.Draw(img)
GREY = '#646d7e'


def arrow(x, y):
    d.polygon([(x, y - 16), (x + 32, y), (x, y + 16)], fill=GREY)


for r, (title, colour, boxes) in enumerate(ROWS):
    top = 115 + r * ROW
    d.text((X0, top - 65), title, font=big, fill=colour)
    for k, (n, text, star) in enumerate(boxes):
        x = X0 + k * (W + GAP)
        d.rounded_rectangle([x, top, x + W, top + H], 22, outline=colour, width=5, fill=colour if star else 'white')
        ink = 'white' if star else colour
        d.text((x + 29, top + 25), f'{n:02d}', font=mid, fill=ink)
        if star:  # the font has no star sign, so draw one
            cx, cy = x + 29 + d.textlength(f'{n:02d}', font=mid) + 30, top + 45
            d.polygon([(cx + (18 if i % 2 == 0 else 7.5) * math.sin(i * math.pi / 5),
                        cy - (18 if i % 2 == 0 else 7.5) * math.cos(i * math.pi / 5)) for i in range(10)], fill='white')
        d.multiline_text((x + 29, top + 78), text, font=txt, fill='white' if star else '#222222', spacing=10)
        if n in DONE:
            cx, cy = x + W - 40, top + 40
            d.ellipse([cx - 21, cy - 21, cx + 21, cy + 21], fill='#1f8f4e')
            d.line([(cx - 10, cy + 1), (cx - 3, cy + 9), (cx + 11, cy - 8)], fill='white', width=5)
        if k:
            d.line([(x - GAP + 6, top + H // 2), (x - 30, top + H // 2)], fill=GREY, width=5)
            arrow(x - 32, top + H // 2)
    if r + 1 < len(ROWS):  # down to the next row
        x = X0 + (len(boxes) - 1) * (W + GAP) + W // 2
        y, y2 = top + H + 40, top + ROW + H // 2
        d.line([(x, top + H + 4), (x, y), (32, y), (32, y2), (40, y2)], fill=GREY, width=5, joint='curve')
        arrow(38, y2)
img.save(os.path.join(os.path.dirname(__file__), '..', 'roadmap.png'), optimize=True)
