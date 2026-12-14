# AutoDRIVE F1TENTH — Track 2 Autonomous Racing

![ROS2](https://img.shields.io/badge/ROS2-Humble-blue)
![Ubuntu](https://img.shields.io/badge/Ubuntu-22.04-orange)
![Python](https://img.shields.io/badge/Python-3.10-blue)
![Laps](https://img.shields.io/badge/Laps-10%2F10-brightgreen)
![Collisions](https://img.shields.io/badge/Collisions-0-brightgreen)

## 1. Project Overview

This project presents an autonomous F1TENTH racing system
developed for AutoDRIVE Simulator Track 2 using ROS2 Humble.

The main objective is to complete ten consecutive laps
without collisions, shortcuts, manual driving intervention,
or vehicle resets, while minimizing the total race time.

The final system combines:

- Dijkstra global path planning
- Waypoint generation and smoothing
- Racing line optimization
- Multi-scale curvature optimization
- Pure Pursuit lateral control
- PID longitudinal speed control
- Adaptive steering near the S-curve
- IPS and IMU localization
- Predictive pose compensation
- TF timeout protection
- Automatic lap counting
- ROS2 data recording and performance analysis

## 2. Video Demonstration

[![Final Race Video](https://img.youtube.com/vi/svZbIdHow0g/hqdefault.jpg)](https://youtu.be/svZbIdHow0g)

[Watch the full autonomous racing demonstration on YouTube](https://youtu.be/svZbIdHow0g)

## 3. Final Achievements

| Objective | Target | Final Result | Status |
|---|---|---|---|
| Autonomous driving | Fully autonomous | V10 Adaptive Steering | Achieved |
| Continuous laps | 10 | 10/10 | Achieved |
| Collision-free driving | Zero collisions | 0 collisions | Achieved |
| Track completion | Complete track | 10 full laps | Achieved |
| Vehicle reset | No reset during race | 0 | Achieved |
| Race time improvement | Faster than V5 | 26.36% reduction | Achieved |
| S-curve optimization | Curvature below steering limit | 1.400 m^-1 | Achieved |
| Lap counting | Automatic | 10 detected laps | Achieved |
| ROS2 data recording | Rosbag dataset | 86,667 messages | Achieved |
| Video demonstration | Full race video | YouTube | Achieved |

Collision-free completion is based on the operator's
observation of the final race.

## 4. Final Performance

| Metric | Result |
|---|---:|
| Final version | V10 Adaptive Steering |
| Completed laps | 10/10 |
| Total collisions | 0 |
| Total race time | 852.801 s |
| Average lap time | 85.280 s |
| Best lap | 83.500 s |
| Best lap number | 8 |
| Total estimated distance | 391.385 m |
| Average vehicle speed | 0.459 m/s |
| Average vehicle speed | 1.652 km/h |
| Target speed | 0.400 m/s |
| Recorded TF timeout events | 0 |

### Individual Lap Results

| Lap | Time (s) | Distance (m) | Average Speed (m/s) | Cumulative Time (s) |
|---:|---:|---:|---:|---:|
| 1 | 84.600 | 38.196 | 0.451 | 84.600 |
| 2 | 86.100 | 38.811 | 0.451 | 170.700 |
| 3 | 85.900 | 38.605 | 0.449 | 256.600 |
| 4 | 86.311 | 38.829 | 0.450 | 342.911 |
| 5 | 84.890 | 38.945 | 0.459 | 427.801 |
| 6 | 85.109 | 38.926 | 0.457 | 512.910 |
| 7 | 84.591 | 39.189 | 0.463 | 597.501 |
| 8 | 83.500 | 39.827 | 0.477 | 681.001 |
| 9 | 87.201 | 39.802 | 0.456 | 768.202 |
| 10 | 84.599 | 40.256 | 0.476 | 852.801 |
| Total | 852.801 | 391.385 | 0.459 | 852.801 |

Distances and average speeds are estimated using
recorded IPS positions and timestamps.

The total distance is calculated before rounding the
individual lap distances.

### Lap Time

![Lap Time](images/lap_time_chart.png)

### Average Vehicle Speed

![Average Speed](images/average_speed_chart.png)

### Cumulative Race Time

![Cumulative Time](images/cumulative_time_chart.png)

## 5. Performance Improvement

| Metric | V5 | V10 Adaptive |
|---|---:|---:|
| Completed laps | 10 | 10 |
| Collisions | 0 | 0 |
| Total time | 1158.000 s | 852.801 s |
| Average lap time | 115.800 s | 85.280 s |
| Best lap | 106.000 s | 83.500 s |

The final system reduced the total race time by
305.199 seconds, equivalent to a 26.36% improvement.

## 6. System Architecture

```mermaid
flowchart TD
    A[AutoDRIVE Simulator] --> B[ROS2 Bridge]
    B --> C[IPS Position]
    B --> D[IMU Orientation]
    B --> E[LiDAR and Encoders]
    C --> F[TF Broadcaster]
    D --> F
    F --> G[Predictive Pose Estimation]
    M[Occupancy Grid Map] --> N[Global Path Planning]
    N --> O[Waypoint Smoothing]
    O --> P[Racing Line Optimization]
    P --> Q[V10 Waypoints]
    Q --> H[Pure Pursuit Controller]
    G --> H
    G --> I[Speed PID Controller]
    H --> J[Adaptive Steering]
    J --> K[Steering Command]
    I --> L[Throttle Command]
    K --> B
    L --> B
    B --> R[ROS2 Rosbag]
    H --> S[Race Log]
    S --> T[Lap Counter GUI]
```

## 7. Global Path Planning

The initial path was generated using Dijkstra-based
planning on an occupancy grid map.

A virtual wall was introduced during offline planning
to obtain a route around the complete circuit rather
than a direct shortcut between the start and goal.

The generated path was subsequently smoothed and
converted into racing waypoints.

The final race uses precomputed waypoints, so online
global planning is not required during the race.

![Initial Path](images/trajectory_overlay.png)

## 8. Racing Line Optimization

Multiple racing line versions were evaluated to improve
cornering performance and reduce excessive curvature.

The final V10 racing line uses constrained multi-scale
curvature optimization.

| Parameter | V5 | V10 |
|---|---:|---:|
| Maximum S-curve curvature, step 3 | 2.353 | 1.400 |
| Minimum centerline clearance (m) | 0.430 | 0.441 |
| Optimized segment length (m) | 11.622 | 11.668 |
| Number of input waypoints | 360 | 360 |

Curvature is expressed in inverse meters.

Maximum waypoint displacement: 0.048 m.

Minimum clearance describes the sampled path centerline,
not the clearance of the entire vehicle footprint.

### Final Optimized Racing Line

![V10 Racing Line](images/racing_line_v10_check.png)

## 9. Vehicle Control

### Lateral Control

Pure Pursuit calculates the steering angle required
to follow a target point ahead of the vehicle.

### Longitudinal Control

A PID-based speed controller combines estimated
vehicle speed, feedforward throttle, and output limits.

### Adaptive Steering

The final controller increases the minimum lookahead
distance and steering rate limit near the S-curve.

| Parameter | Normal Region | S-Curve Region |
|---|---:|---:|
| Minimum lookahead | 1.30 m | 1.45 m |
| Steering rate limit | 2.0 | 3.0 |
| Target speed | 0.40 m/s | 0.40 m/s |

The adaptive parameters are introduced progressively
to avoid abrupt changes.

### Predictive Localization

IPS and IMU measurements provide position and
orientation information through ROS2 TF.

Pose prediction compensates for delayed measurements.
A TF timeout mechanism stops the controller output
when localization becomes excessively stale.

## 10. Software Requirements

- Ubuntu 22.04
- ROS2 Humble
- Python 3
- colcon
- rosdep
- AutoDRIVE Track 2 Simulator
- Compatible AutoDRIVE ROS2 F1TENTH Bridge
- Vulkan-compatible graphics driver

AutoDRIVE Simulator and Bridge are external dependencies.

The exact Track 2 simulator build and locally modified
headless Bridge must be obtained separately.

## 11. Installation

### Install ROS2 Humble

Follow the official instructions:

https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html

Install additional dependencies:

```bash
sudo apt update

sudo apt install -y \
  git \
  python3-colcon-common-extensions \
  python3-rosdep \
  python3-numpy \
  python3-scipy \
  python3-matplotlib \
  python3-yaml \
  python3-pil \
  python3-tk \
  ros-humble-tf2-ros \
  ros-humble-tf2-geometry-msgs \
  ros-humble-nav2-map-server \
  ros-humble-rviz2 \
  ros-humble-rosbag2-storage-default-plugins
```

### AutoDRIVE Simulator and Bridge

Official resources:

- https://autodrive-ecosystem.github.io/
- https://github.com/Tinker-Twins/AutoDRIVE

The original experiment used these locations:

```text
~/AutoDrive-Track2-new/
~/autodrive_bridge_ws/
```

The Bridge must provide the autodrive_f1tenth ROS2 package
and simulator_bringup_headless.launch.py.

A generic AutoDRIVE release may require additional
configuration to match this experiment.

### Build the Project

From the cloned repository directory:

```bash
source /opt/ros/humble/setup.bash

rosdep update
rosdep install --from-paths src --ignore-src -r -y

chmod +x scripts/*.sh

./scripts/build_workspace.sh
```

## 12. Running the Autonomous Vehicle

Open separate terminals in the repository directory.

Use the same ROS_DOMAIN_ID for every ROS2 process.

### Preparation

Stop any previous race processes.

```bash
./scripts/reset_race.sh
```

### Terminal 1 — Simulator

```bash
./scripts/start_simulator.sh
```

### Terminal 2 — ROS2 Bridge

```bash
./scripts/start_bridge.sh
```

Connect the simulator to the Bridge.

### Terminal 3 — TF Broadcaster

```bash
./scripts/start_tf.sh
```

### Terminal 4 — Rosbag Recording

```bash
./scripts/start_rosbag.sh
```

### Terminal 5 — Lap Counter

```bash
./scripts/start_lap_counter.sh
```

Confirm that the lap counter displays zero completed laps.

### Terminal 6 — Autonomous Controller

```bash
./scripts/start_controller.sh
```

The controller loads:

- waypoints/pid_track2_v10.yaml
- waypoints/racing_line_v10_constant.csv

### Terminal 7 — Monitoring

Keep additional monitoring workloads disabled during
the race to reduce unnecessary computational overhead.

### Finishing the Race

After completing ten laps:

1. Pause the simulator.
2. Stop the controller.
3. Stop Rosbag recording using Ctrl+C.
4. Allow Rosbag metadata to finish writing.
5. Save the video and race results.

The controller does not automatically stop at lap ten.

## 13. ROS2 Rosbag Dataset

[Download the final race dataset from Google Drive](https://drive.google.com/drive/folders/1SPQYlh93QRt-l4ILrSOpJsbKz_FlvP1I?usp=sharing)

| Metric | Value |
|---|---:|
| Storage | SQLite3 |
| Size | 38.2 MiB |
| Duration | 866.475 s |
| Total messages | 86,667 |
| Recorded topics | 10 |

### Recorded Topics

All topics except TF use the prefix
/autodrive/f1tenth_1/.

| Topic | Messages |
|---|---:|
| imu | 3452 |
| ips | 3456 |
| left_encoder | 3462 |
| right_encoder | 3461 |
| lidar | 3370 |
| steering | 3459 |
| steering_command | 8566 |
| throttle | 3462 |
| throttle_command | 8564 |
| /tf | 45415 |

Camera topics were excluded from the final recording.

### Inspect and Replay the Dataset

Extract the downloaded archive first.

```bash
source /opt/ros/humble/setup.bash

ros2 bag info /path/to/bag

ros2 bag play /path/to/bag --storage sqlite3
```

Replay the recorded data separately from the live
simulator and controller.

## 14. Performance Analysis

The analysis scripts calculate traveled distance
from consecutive IPS samples.

Average speed is calculated by dividing the estimated
distance by the recorded lap duration.

```text
Average speed = Total distance / Total race time
              = 391.385 / 852.801
              = 0.459 m/s
```

The complete experimental results are available in:

- results/lap_times.csv
- results/race_statistics.csv
- results/race_summary.txt
- results/pid_race.log

To regenerate the performance charts:

```bash
python3 tools/plot_results.py
```

## 15. Limitations

- Results represent one successful final simulation run.
- IPS sampling intervals increased during later laps.
- Maximum IPS sample gap reached 1.334 seconds.
- IPS-based distance and speed are estimates.
- Adaptive steering currently depends on Track 2
  waypoint indices.
- A different track requires retuning and validation.
- Simulator and Bridge compatibility must be verified.
- Clean-machine reproduction has not yet been validated.

## 16. Repository Structure

```text
.
├── src/
│   ├── f1tenth_global_planner/
│   └── f1tenth_pid_controller/
├── maps/
├── waypoints/
├── tools/
│   ├── analyze_race.py
│   ├── plot_results.py
│   ├── lap_counter.py
│   └── waypoint_optimization/
├── scripts/
├── docs/
├── results/
└── images/
```

## 17. References and Acknowledgments

This project builds upon the original F1TENTH controller
and global planning implementation.

Original repository:
https://github.com/shirleyesquibel53/f1tenth_pid_controller

Original base commit:
bded8404fed17c967b66739d0549b7c544f60804

AutoDRIVE Ecosystem:
https://autodrive-ecosystem.github.io/

ROS2 Humble:
https://docs.ros.org/en/humble/

The original software authors retain their respective
copyrights. Third-party license and redistribution
permissions must be respected.

