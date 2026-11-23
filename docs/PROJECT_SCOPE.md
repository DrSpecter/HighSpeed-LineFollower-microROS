Project Scope
Objective
Develop an ESP32-based autonomous line follower using sensor
feedback, PID steering, differential motor control and ROS
telemetry.
Implemented in the preserved source
- Five digital IR sensor inputs.
- Normalized line-position calculation.
- PID control with filtered derivative.
- Integral limiting.
- Differential-drive output.
- Motor PWM and dead-zone handling.
- Acceleration and turn-speed scheduling.
- MPU6050 pitch measurement and calibration.
- micro-ROS Wi-Fi UDP transport.
- ROS telemetry publishers and control subscriptions.
- Python ROS 2 monitoring dashboard.
Hardware described in the academic report
- ESP32-WROOM-32E
- TB6612FNG
- Two N20 geared motors
- Reflectance sensor array
- GY-87 / MPU6050
- 2S LiPo battery
- Regulated motor and logic supplies
- 3D-printed chassis
Items requiring confirmation
The report describes QTR-5RC/QTR-8RC hardware, while the firmware
header identifies five digital TCRT5000 sensors.

The exact sensor module used in the final prototype must be
confirmed before publishing a definitive hardware specification.

The report also describes a two-layer PCB design. Its fabrication
and final integration status must be confirmed separately.
Excluded from this repository
- Original report and presentation files.
- Raw demonstration videos.
- Local Wi-Fi credentials.
- Temporary and backup files.
- Unverified performance data.
Attribution
This is a three-member academic project. The original report
identifies Prasanna Narayan V, Vura Tej Praneeth and
B. Eekshith Reddy as team members.
