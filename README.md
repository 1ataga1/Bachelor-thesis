# IMPLEMENTATION OF A DUAL-MANIPULATOR PICK-AND-PLACE APPLICATION IN ROS 2 - MOVEIT 2

ROS 2 + MoveIt 2 package for planning and executing a **dual-robot pick-and-place** sequence using two UR manipulators and Robotiq grippers. This project was developed for a Bachelor's thesis in Computer Engineering at the University of Bologna. The degree was taught in Italian, so all the comments in and the log are in Italian. 

## Repository Contents

This package contains:

- MoveIt configurations (`config/`)
- Launch files (`launch/`)
- C++ source code of the main node (`src/pick_and_place.cpp`)
- Robot descriptions (`urdf/`)
- Meshes (`meshes/`)

---

## Requirements

- Linux (Ubuntu 22.04 recommended)
- ROS 2 (Humble recommended)
- MoveIt 2
- `colcon`
- `rosdep`

> Note: ROS/MoveIt dependencies are external to the repository and must be installed on your system.

---

## Execution

Launch the complete demo (MoveIt + RViz + pick-and-place node):

```bash
ros2 launch tesi_fin demo.launch.py
```

The main node is registered as an `rclcpp_components` components:

- plugin: `DualRobotPickAndPlaceNode`
component executable: `dual_robot_pick_and_place_node`

---

## Implemented Sequence

The main logic executes as a **sequential dual-robot**:

1. Scene and MoveGroup initialization
2. Both robots move to home position + grippers open
3. Robot 1: pick -> transport -> place
4. Robot 2: pick from the intermediate area -> final place
5. Return to safe/home poses
   
The sequence utilizes named poses defined in the SRDF/MoveIt config.

---

## Author

Agata Mazzani
