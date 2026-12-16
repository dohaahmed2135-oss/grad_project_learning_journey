
# ROS 2

## Overview
Development of the robot's software, simulation, control, localization, and autonomous navigation using ROS 2.

## Current Progress

| Component | Status |
|---|---|
| Differential-drive robot (URDF/Xacro) | Completed |
| Gazebo simulation | Completed |
| ROS 2 Control | Completed |
| Keyboard teleoperation | Completed |
| Sensor integration | Completed |
| EKF sensor fusion | Planned |
| SLAM | Planned |
| Nav2 | Planned |
| Delivery state machine | Planned |

## Implementation and Evidence

### Differential-Drive Robot

**Description:** Created a differential-drive robot and simulated it in Gazebo.

**Implementation:**
- Robot description using URDF/Xacro.
- Gazebo simulation.
- ROS 2 Control configuration.
- Differential-drive controller.
- Keyboard teleoperation.

**Evidence:**

**Gazebo Simulation**

![Robot in Gazebo](<./Evidence/Screenshot 2026-12-08 193756.png>)

**Keyboard Teleoperation**

![Robot Teleoperation](<./Evidence/ezgif-74e767974417ee1a.gif>)

**Sensors added in an inital testing world**

![robot in gazebo world](<./Evidence/Screenshot 2026-12-16 141854.png>)

## Upcoming Work

- [ ] Configure wheel odometry.
- [ ] Implement EKF sensor fusion.
- [ ] Perform SLAM and generate a map.
- [ ] Configure Nav2.
- [ ] Implement delivery state machine.
- [ ] Integrate the final RoboRoute robot model.

## Learning Resources

- [ROS 2 Documentation](https://docs.ros.org/)
- [ROS 2 Control Documentation](https://control.ros.org/)
- [Gazebo Documentation](https://gazebosim.org/docs/)
- [Nav2 Documentation](https://docs.nav2.org/)
