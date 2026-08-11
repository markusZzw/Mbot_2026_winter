# Autonomous Forklift mBot

An autonomous mobile robot project built for ROB 550. The platform extends the differential-drive mBot with a custom forklift mechanism and combines embedded motor control, ROS 2 communication, mapping, localization, path planning, and autonomous navigation.

![Autonomous forklift mBot design](images/forklift_design.png)

## Project Structure

```text
Mbot_2026_winter/
├── mbot_firmware_ros/        Raspberry Pi Pico firmware and micro-ROS interface
│   ├── src/                  Motor control, odometry, and ROS communication
│   ├── mbot/                 Hardware drivers and robot configuration
│   └── comms/                USB and micro-ROS transport
└── mbot_ros_labs/            ROS 2 workspace source packages
    ├── mbot_slam/            Mapping, particle-filter localization, and SLAM
    ├── mbot_nav/             A* planning, path following, and exploration
    └── mbot_rosbags/         Recorded sensor data for offline testing
```

## System Overview

The Pico firmware closes the low-level motor-control loop, estimates wheel odometry, and exchanges commands and sensor data with ROS 2 through micro-ROS. The ROS 2 packages use lidar and odometry to build occupancy-grid maps, localize the robot, plan collision-free paths, and drive the forklift platform to a selected goal.

| Component | Responsibilities | Documentation |
| --- | --- | --- |
| Firmware | PID and feedforward motor control, sensors, odometry, micro-ROS | [mbot_firmware_ros](mbot_firmware_ros/README.md) |
| SLAM | Occupancy-grid mapping, particle-filter localization, simultaneous localization and mapping | [mbot_slam](mbot_ros_labs/mbot_slam/README.md) |
| Navigation | A* path planning, motion control, and autonomous frontier exploration | [mbot_nav](mbot_ros_labs/mbot_nav/README.md) |
| ROS bags | Recorded datasets for repeatable offline testing | [mbot_rosbags](mbot_ros_labs/mbot_rosbags/README.md) |

## Software Stack

- Ubuntu 24.04 and ROS 2 Jazzy
- Raspberry Pi 5 high-level computer
- Raspberry Pi Pico RP2040 real-time controller
- micro-ROS communication between the Pico and ROS 2
- 2D lidar, wheel encoders, and IMU sensing

See each component README for build, launch, and testing instructions.
