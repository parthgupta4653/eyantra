# e-Yantra Logistics Co-bot

A ROS 2-based warehouse automation project developed by a four-member team for the e-Yantra Robotics Competition 2024–25.

The project combines object detection, robotic arm manipulation and autonomous mobile robot navigation to perform warehouse logistics operations in a simulated environment.

Our team advanced to the semifinals of the competition.

## Implementation

### Box Detection

- ArUco marker detection using OpenCV and RGB-D camera data.
- Estimation of box position and orientation using depth information and camera parameters.
- Coordinate transformations between the camera and robot base frames using ROS 2 TF.

### UR5 Arm Manipulation

- Joint-space motion planning using MoveIt 2.
- Cartesian motion control using MoveIt Servo.
- Joint-state monitoring and feedback.
- Magnetic gripper attachment and detachment.
- Integration of detected box poses into pick-and-place operations.

### Mobile Robot Navigation

- Autonomous waypoint navigation using Nav2.
- Rack docking using odometry and ultrasonic sensor feedback.
- Linear and angular velocity control.
- Payload pickup and drop-off using ROS 2 services.

## Team Contributions

- **Parth Gupta:** UR5 arm manipulation, motion planning, Cartesian servo control, gripper operations and partial contribution to mobile robot navigation.
- **Divyaansh Dave:** Camera processing, ArUco marker detection and box pose estimation.
- **Ameya Bhagwat:** eBot mobile robot navigation, docking and control.
- **Hetarth Bhatt:** Senior advisor and development of the mathematical framework.

## Project Structure

```text
eyantra/
├── ur5_control/
│   ├── task1c.py
│   ├── task2a.py
│   ├── arm.py
│   └── ser.py
├── perception/
│   ├── task1b.py
│   └── task1b_boiler_plate.py
├── navigation/
│   ├── ebot_nav2_cmd_task2b.py
│   └── ebot_docking_service_task2b.py
├── LICENSE
└── README.md
```

## Repository Branches

- `main` — Selected scripts developed or modified by our team during the competition.
- `original` — Original competition-provided packages and simulation infrastructure.
- `full-solution` — Complete team implementation, including the supporting ROS 2 packages.

The main branch contains selected implementation files for reference and is not a standalone executable ROS 2 workspace.

## Technologies Used

- Python
- ROS 2
- MoveIt 2 and MoveIt Servo
- Nav2
- OpenCV and NumPy
- Gazebo
- ROS 2 TF

## Acknowledgements

The robot descriptions, simulation environments, supporting ROS 2 packages, plugins and initial code templates were provided by the e-Yantra Robotics Competition organizers.

Our team developed the perception, manipulation, navigation and docking logic using the provided infrastructure. The repository contains collaborative team work, with individual contributions outlined above.
