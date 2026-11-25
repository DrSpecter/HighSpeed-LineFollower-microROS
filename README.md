# High-Speed Autonomous PID Line Follower
### ESP32 | micro-ROS | ROS 2 | Embedded Control

A three-member academic robotics project focused on autonomous
line following using an ESP32-based embedded controller, PID
control, differential-drive motors and ROS 2 telemetry.

The robot is designed to track a marked path on straight, curved
and inclined sections.

## Project Overview

The embedded controller reads a five-channel digital IR sensor
array, estimates line position and calculates a PID steering
correction. The correction is applied through differential motor
commands.

An MPU6050 provides pitch information for incline-aware speed
management. micro-ROS communicates telemetry and control settings
between the ESP32 and a ROS 2 host.

## System Architecture

Five IR Sensors
        |
        v
ESP32 - Line Position Estimation
        |
        v
PID Controller
        |
        v
Steering and Speed Scheduling
        |
        v
TB6612FNG Motor Driver
        |
        v
Left and Right N20 Motors

MPU6050 ----------------> ESP32

ESP32 -- Wi-Fi / UDP / micro-ROS --> ROS 2 Humble
                                         |
                                         v
                                  Python Dashboard

## Main Features

- Normalized line-position error.
- PID steering with time-based derivative.
- Low-pass filtering of derivative response.
- Integral limiting for anti-windup.
- Differential-drive motor control.
- Motor dead-zone compensation.
- 20 kHz motor PWM.
- Acceleration limiting and speed scheduling.
- Corner anticipation and steering boost.
- MPU6050 pitch measurement and zero calibration.
- micro-ROS communication over Wi-Fi UDP.
- Live sensor, motor, PID and IMU telemetry.
- Remote PID gain adjustment.
- Remote robot enable/disable interface.

## Technology Stack

| Category | Technology |
|---|---|
| Embedded controller | ESP32 |
| Firmware | Arduino C++ |
| ROS communication | micro-ROS |
| Robotics middleware | ROS 2 Humble |
| Dashboard | Python, rclpy |
| Motor driver | TB6612FNG |
| Drive motors | N20 geared DC motors |
| Line sensing | Five-channel digital IR array |
| Motion sensing | MPU6050 |
| Control algorithm | PID |
| Communication | Wi-Fi UDP |

## ROS 2 Interfaces

### Published topics

| Topic | Data |
|---|---|
| `/telemetry/motor_pwm` | Left/right motor commands |
| `/telemetry/line_sensors` | Five sensor readings |
| `/telemetry/pid` | PID terms and steering correction |
| `/telemetry/pid_gains` | Current PID gains |
| `/telemetry/line_position` | Estimated line position |
| `/telemetry/imu_pitch` | Pitch measurement |
| `/telemetry/imu_cal` | IMU calibration status |

### Subscribed topics

| Topic | Purpose |
|---|---|
| `/pid/set_gains` | Update Kp, Ki and Kd |
| `/robot/enable` | Enable or disable robot control |

## Repository Structure

```text
High_Speed_Line_Follower_microROS/
├── firmware/
│   ├── line_follower_microros.ino
│   └── secrets.example.h
├── dashboard/
│   └── lf_dashboard.py
├── docs/
│   ├── PROJECT_SCOPE.md
│   └── VALIDATION.md
├── .gitignore
└── README.md
Setup
1. Firmware configuration
Copy the example credentials file:
cp firmware/secrets.example.h firmware/secrets.h

Edit firmware/secrets.h with your own Wi-Fi credentials.

The real credentials file is excluded from Git.

Install the compatible ESP32 Arduino core and micro_ros_arduino
library before building and uploading the firmware.
2. Start the micro-ROS agent
On the ROS 2 Humble computer:
source /opt/ros/humble/setup.bash

ros2 run micro_ros_agent micro_ros_agent udp4 --port 8888

3. Start the dashboard
In another terminal:
source /opt/ros/humble/setup.bash

python3 dashboard/lf_dashboard.py

The ESP32 and ROS 2 host must be able to communicate over the
configured network.
Team and Attribution
This is a collaborative academic project.

The original project report identifies the following team members:
- Prasanna Narayan V
- Vura Tej Praneeth
- B. Eekshith Reddy
The repository preserves the team-project context and does not
claim that the entire implementation was developed individually.
Current Validation Status
The source files have been inspected and the Python dashboard
has passed syntax validation.

The academic Phase I report describes the design, prototype,
methodology and experimental plan. It explicitly does not claim
final track-performance results.

No numerical speed, accuracy or reliability benchmark is claimed
in this repository.

See docs/VALIDATION.md for the verification boundary.
Safety
- Verify motor direction and driver wiring before running.
- Secure the robot before testing with wheels elevated.
- Inspect the battery, wiring and motor supply.
- The firmware's current REQUIRE_ROS_ENABLE setting is 0,
  meaning autonomous operation can start at power-on.
- Review the enable/stop behavior and use a safe test setup
  before physical operation.
Ownership and Sharing
This is a collaborative academic project. Source attribution,
contributor credit and team arrangements should be respected.

No third-party ownership or license is claimed by this repository.
A license should only be added after the team has established
the appropriate rights to distribute the code.

## Demonstration Video

[Watch / download the physical robot demonstration](https://github.com/DrSpecter/HighSpeed-LineFollower-microROS/releases/download/demo-2026-11-25/ClimbX-Demo-1080p60.mp4)

Full-resolution recording: 1920x1080, 60 fps.

## Physical Demonstration

[Watch the ClimbX physical robot demonstration](https://github.com/DrSpecter/HighSpeed-LineFollower-microROS/releases/download/demo-2026-11-25/Climbx.Video.mp4)
