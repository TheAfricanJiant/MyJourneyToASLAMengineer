# My Journey to SLAM Engineer

From Kalman filters to my own SLAM system on ROS 2.

**Done: 3 of 14** · **Now: 04 · EKF SLAM** · [My projects ↓](#my-projects)

![Roadmap](roadmap.png)

## Steps- FInish this in 30 Days ( 22 December - 22 Jan) 2 videos on youtube in a Wk

Open a step and tick its list from top to bottom. 👉 now, ⬜ to do, ✅ done. A step goes on GitHub when it is done.
                                   

| | Step | Goal |
|---|---|---|
| ✅ | [01 · Homogeneous coordinates](01_homogeneous_coordinates/README.md) | Write any robot pose as a matrix, and move between frames by multiplying. ## 22 Dec |
| ✅ | [02 · Bayes filter](02_bayes_filter/README.md) | Understand predict and correct: the idea behind every filter in this course. ## 22 Dec|                    
| ✅ | [03 · Kalman filter & EKF](03_kalman_filter_ekf/README.md) | Build a real Kalman filter, then see it work on Gazebo data. ## 23 Dec|                        
| 👉 | 04 · EKF SLAM | Estimate the robot and the map at the same time.##  Dec |                                                        
| ⬜ | 05 · Unscented Kalman filter | Handle nonlinear models without Jacobians. ## 17 Dec|                                           
| ⬜ | 06 · Information filter | See the Kalman filter from its other side, and compare the whole family. ## 18 Dec|            
| ⬜ | 07 · ⭐ ROS 2: my filter vs robot_localization | Put my filter in a ROS 2 node and measure it against the standard package. ## 18 Dec | 
| ⬜ | 08 · Grid maps | Turn laser scans into a map.## 19 Dec |                                                                          
| ⬜ | 09 · ⭐ Particle filter | Localize on a map, even when the start is unknown. ## 19 Dec |                                    
| ⬜ | 10 · FastSLAM | Do SLAM with particles, each carrying its own map. ## 20 Dec |                                                     
| ⬜ | 11 · Least squares | Find the best answer from many noisy measurements.    ## 20 Dec |                                        
| ⬜ | 12 · Graph SLAM | Build the method modern SLAM systems use. ## 20 Dec|                                                          
| ⬜ | 13 · ⭐ Capstone: my own SLAM | Join every step into one ROS 2 SLAM system.   ## 21 Dec|                                    
| ⬜ | 14 · ⭐ My SLAM on a known project | Run my SLAM on real data from a well-known building. ## 21 Dec |

### After the course

Everything here also runs in Gazebo or on public data. My real robot gets its own repo.

| | Step | Goal |
|---|---|---|
| ⬜ | 15 · C++ ROS 2 node | Rewrite my ICP in C++, the language robotics jobs ask for. |
| ⬜ | 16 · ⭐ Nav2: the map gets a job | My robot drives itself to a goal, on my own map. |
| ⬜ | 17 · 3D lidar: KISS-ICP | Go from a flat world to 3D, with a famous, simple lidar odometry. |
| ⬜ | 18 · Factor graphs: GTSAM + IMU | Do step 12 again the professional way, and add the IMU properly. |
| ⬜ | 19 · Camera SLAM: ORB-SLAM3 | SLAM with a camera instead of a lidar: the classic method. |
| ⬜ | 20 · ⭐ Learned SLAM: DROID-SLAM and MASt3R-SLAM | Physical AI: neural networks replace the hand-made parts of SLAM. |
| ⬜ | 21 · Gaussian splatting SLAM | Maps that look like photos, not grey cells. |
| ⬜ | 22 · ⭐ Maps that understand: semantic SLAM | Ask my map in words: "Where is the water tank?" |
| ⬜ | 23 · Robots that act: LeRobot | A robot that learns a skill from examples, instead of me writing the rules. |

## One robot that grows

I use ROS 2 and Gazebo from step 01. I add a part only when a step needs it.

| Step | Added to the robot |
|---|---|
| 01 | Wheels only |
| 02 | Noisy odometry, and a distance sensor that looks to the side |
| 03 | Landmark sensor |
| 07 | IMU. Also the TurtleBot3, a well-known robot |
| 08 | Lidar |
| 13 | The Leo Rover, a real rover with four wheels |
| 17 | 3D lidar |
| 19 | Camera |

More robots to try: [cool robots](hardware/cool_robots.md).

## Inside every step

| Folder | What goes there |
|---|---|
| `1_study/` | Slides, exercise sheet, papers |
| `2_solutions/` | Photos of my handwritten work |
| `3_code/` | Code exercises, mostly Octave from the course |
| `4_project/` | What I build, with results |

A step only has the folders it needs. Each project has two ROS 2 workspaces: `wsNN_solution/` is the finished version, and `wsNN/` is the one I build. `wsNN/` stays off GitHub, so if you clone this, you write the code yourself. Real robots are in [hardware](hardware/README.md).

## My projects

### 01 · Where is my robot?

![My robot drives a square; my matrices follow it live](01_homogeneous_coordinates/4_project/images/square.gif)

My robot drives a 1 m square in Gazebo. My own 3×3 matrices from lecture 2 turn its wheel movements into a pose, drawn live on the right. After the square, mine is at (−0.01, 0.01) and the truth at (−0.02, 0.02): 1 cm apart.

[Step](01_homogeneous_coordinates/README.md) · [Solutions](01_homogeneous_coordinates/2_solutions/solutions01.md) · [Project guide](01_homogeneous_coordinates/4_project/project01.md) · [Code](01_homogeneous_coordinates/4_project/ws01_solution/src/my_robot)

### 02 · Which door is this?

![My robot drives the corridor; its belief is drawn right under it](02_bayes_filter/4_project/images/corridor.gif)

My robot drives down a corridor with three doors. It only has noisy wheels and a door sensor that is often wrong. My Bayes filter starts with "I could be anywhere" (blue, flat), and every door makes the belief sharper, until one peak sits on the robot (red). At the end: best guess 9.40 m, true 9.50 m.

[Step](02_bayes_filter/README.md) · [Solutions](02_bayes_filter/2_solutions/solutions02.md) · [Project guide](02_bayes_filter/4_project/project02.md) · [Code](02_bayes_filter/4_project/ws02_solution/src/my_robot)

### 03 · Where am I among the pillars?

![Left: Gazebo from above. Right: what my EKF thinks, live](03_kalman_filter_ekf/4_project/images/pillars.gif)

First the plain Kalman filter, from the Gaussians up: it follows a straight drive (9 cm off) but breaks in a circle (2.7 m off). Then the EKF, the same filter with `g` and `G` swapped in. In Gazebo my robot only has noisy wheels and a range-and-bearing sensor for eight pillars. Odometry alone is 1.38 m off on average, my EKF 0.21 m, and the truth sits inside its 95% ellipse 96% of the time.

[Step](03_kalman_filter_ekf/README.md) · [Solutions](03_kalman_filter_ekf/2_solutions/solutions03.md) · [Project guide](03_kalman_filter_ekf/4_project/project03.md) · [Code](03_kalman_filter_ekf/4_project/ws03_solution/src/my_robot)

## About

By [Tambu Precious](https://www.linkedin.com/in/tambu-precious-29bb67217), with support from the [Hardware Innovation Community Buea](https://hwivc.org).

Course: [Robot Mapping, Cyrill Stachniss](http://ais.informatik.uni-freiburg.de/teaching/ws13/mapping/) · [Videos](https://youtube.com/playlist?list=PLgnQpQtFTOGQrZ4O5QzbIHgl3b1JHimN_) · Book: *Probabilistic Robotics*.

The course PDFs (`1_study/`) stay on my computer. Get them from the course page.
