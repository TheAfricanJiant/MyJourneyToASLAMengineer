# My Journey to SLAM Engineer

From Kalman filters to my own SLAM system on ROS 2.

**Now: [03 · Kalman filter & EKF](03_kalman_filter_ekf/README.md)**

| Step | Help | Project |
|---|---|---|
| 01 ✅ | [Solutions](01_homogeneous_coordinates/2_solutions/solutions01.md) | [Guide](01_homogeneous_coordinates/4_project/project01.md) |
| 02 ✅ | [Solutions](02_bayes_filter/2_solutions/solutions02.md) | [Guide](02_bayes_filter/4_project/project02.md) |
| 03 | [Solutions](03_kalman_filter_ekf/2_solutions/solutions03.md) | [Guide](03_kalman_filter_ekf/4_project/project03.md) |
| 04 | [Solutions](04_ekf_slam/2_solutions/solutions04.md) | [Guide](04_ekf_slam/4_project/project04.md) |
| 05 | [Solutions](05_unscented_kf/2_solutions/solutions05.md) | [Guide](05_unscented_kf/4_project/project05.md) |
| 06 | [Solutions](06_information_filter/2_solutions/solutions06.md) | [Guide](06_information_filter/4_project/project06.md) |
| 07 | [Solutions](07_ros2_my_filter_vs_robot_localization/2_solutions/solutions07.md) | [Guide](07_ros2_my_filter_vs_robot_localization/4_project/project07.md) |
| 08 | [Solutions](08_grid_maps/2_solutions/solutions08.md) | [Guide](08_grid_maps/4_project/project08.md) |
| 09 | [Solutions](09_particle_filter/2_solutions/solutions09.md) | [Guide](09_particle_filter/4_project/project09.md) |
| 10 | [Solutions](10_fastslam/2_solutions/solutions10.md) | [Guide](10_fastslam/4_project/project10.md) |
| 11 | [Solutions](11_least_squares/2_solutions/solutions11.md) | [Guide](11_least_squares/4_project/project11.md) |
| 12 | [Solutions](12_graph_slam/2_solutions/solutions12.md) | [Guide](12_graph_slam/4_project/project12.md) |
| 13 | [Solutions](13_capstone_my_slam/2_solutions/solutions13.md) | [Guide](13_capstone_my_slam/4_project/project13.md) |
| 14 |  | [Guide](14_capstone_my_slam/4_project/project14.md) |

![Roadmap](roadmap.png)

## Steps- FInish this in 30 Days ( 22 December - 22 Jan) 2 videos on youtube in a Wk

Open a step and tick its list from top to bottom. 👉 now, ⬜ to do, ✅ done.
                                   

| | Step | Goal |
|---|---|---|
| ✅ | [01 · Homogeneous coordinates](01_homogeneous_coordinates/README.md) | Write any robot pose as a matrix, and move between frames by multiplying. ## 22 Dec |
| ✅ | [02 · Bayes filter](02_bayes_filter/README.md) | Understand predict and correct: the idea behind every filter in this course. ## 22 Dec|                    
| 👉 | [03 · Kalman filter & EKF](03_kalman_filter_ekf/README.md) | Build a real Kalman filter, then see it work on Gazebo data. ## 23 Dec|                        
| ⬜ | [04 · EKF SLAM](04_ekf_slam/README.md) | Estimate the robot and the map at the same time.##  Dec |                                                        
| ⬜ | [05 · Unscented Kalman filter](05_unscented_kf/README.md) | Handle nonlinear models without Jacobians. ## 17 Dec|                                           
| ⬜ | [06 · Information filter](06_information_filter/README.md) | See the Kalman filter from its other side, and compare the whole family. ## 18 Dec|            
| ⬜ | [07 · ⭐ ROS 2: my filter vs robot_localization](07_ros2_my_filter_vs_robot_localization/README.md) | Put my filter in a ROS 2 node and measure it against the standard package. ## 18 Dec | 
| ⬜ | [08 · Grid maps](08_grid_maps/README.md) | Turn laser scans into a map.## 19 Dec |                                                                          
| ⬜ | [09 · ⭐ Particle filter](09_particle_filter/README.md) | Localize on a map, even when the start is unknown. ## 19 Dec |                                    
| ⬜ | [10 · FastSLAM](10_fastslam/README.md) | Do SLAM with particles, each carrying its own map. ## 20 Dec |                                                     
| ⬜ | [11 · Least squares](11_least_squares/README.md) | Find the best answer from many noisy measurements.    ## 20 Dec |                                        
| ⬜ | [12 · Graph SLAM](12_graph_slam/README.md) | Build the method modern SLAM systems use. ## 20 Dec|                                                          
| ⬜ | [13 · ⭐ Capstone: my own SLAM](13_capstone_my_slam/README.md) | Join every step into one ROS 2 SLAM system.   ## 21 Dec|                                    
| ⬜ | [14 · ⭐ My SLAM on a known project](14_capstone_my_slam/README.md) | Run my SLAM on real data from a well-known building. ## 21 Dec |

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

More robots to try: [cool robots](hardware/cool_robots.md).

## Inside every step

| Folder | What goes there |
|---|---|
| `1_study/` | Slides, exercise sheet, papers |
| `2_solutions/` | Photos of my handwritten work |
| `3_code/` | Code exercises, mostly Octave from the course |
| `4_project/` | What I build, with results |

A step only has the folders it needs. Each project has two ROS 2 workspaces: `wsNN_solution/` is the finished version, and `wsNN/` is the one I build. Real robots are in [hardware](hardware/README.md).

## About

By [Tambu Precious](https://www.linkedin.com/in/tambu-precious-29bb67217), with support from the [Hardware Innovation Community Buea](https://hwivc.org).

Course: [Robot Mapping, Cyrill Stachniss](http://ais.informatik.uni-freiburg.de/teaching/ws13/mapping/) · [Videos](https://youtube.com/playlist?list=PLgnQpQtFTOGQrZ4O5QzbIHgl3b1JHimN_) · Book: *Probabilistic Robotics*.

The course PDFs (`1_study/`) stay on my computer. Get them from the course page.
