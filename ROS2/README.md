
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
| EKF sensor fusion | Completed |
| SLAM | Completed |
| Nav2 | Completed |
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

**Sensors added in an initial testing world**

![robot in gazebo world](<./Evidence/Screenshot 2026-12-16 141854.png>)

### Hospital World
**Description:** Simplified hospital / campus interior — rooms, corridors, open lobby —
used for SLAM mapping and Nav2 navigation tests.

**Source:** [Dataset of Gazebo Worlds, Models and Maps](https://github.com/mlherd/Dataset-of-Gazebo-Worlds-Models-and-Maps)

The world was adapted for this project:
- Simplified to a compact floor plan (`hospital_lite.sdf`) for faster simulation.
- Robot spawn pose set in the lobby area facing a corridor.
- Models folder is on this google drive link due to size https://drive.google.com/drive/folders/1tllZByBRc46beZsab55510CTNm2-NTUM?usp=sharing

![Hospital world in Gazebo](<./Evidence/Screenshot 2026-12-19 154225.png>)

### SLAM

Map of the hospital world built with SLAM Toolbox in online async mode, saved with `nav2_map_server map_saver_cli`.

![SLAM map](<./Evidence/Screenshot 2026-12-20 195744.png>)

### Nav2

Nav2 with AMCL localization and MPPI controller — goals from RViz or `NavigateToPose`.

![Gazebo and RViz running NAV2 side by side](<./Evidence/Screenshot 2026-12-22 190301.png>)

## Upcoming Work

- [ ] Implement delivery state machine.
- [ ] Integrate the final RoboRoute robot model.

## Learning Resources

- [ROS 2 Documentation](https://docs.ros.org/)
- [ROS 2 Control Documentation](https://control.ros.org/)
- [Gazebo Documentation](https://gazebosim.org/docs/)
- [Nav2 Documentation](https://docs.nav2.org/)
- [Gazebo world dataset used](https://github.com/mlherd/Dataset-of-Gazebo-Worlds-Models-and-Maps)