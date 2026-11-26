# Ackerman Robot

A ROS2-based Ackerman steering robot implementation for simulation, perception, and navigation.

---

## Overview

This project implements an Ackerman steering model used in autonomous vehicles, enabling realistic car-like motion control and navigation. It integrates perception and control to simulate a complete robotics pipeline.

---

## Demo

<!-- VIDEO: replace this line by dragging your .mp4 into the GitHub editor -->

---

## Objective

Design and implement a complete ROS 2 perception-to-action pipeline. The system reconstructs a partially defined simulation architecture, applies computer vision to identify a target, and controls an Ackerman-steered robot to navigate toward it autonomously.

---

## Features

* Ackerman steering kinematics
* ROS2-based modular architecture
* Perception-to-control pipeline
* Simulation-ready setup
* Target detection using computer vision

---

## System Pipeline

1. **Perception**

   * Capture sensor/camera data
   * Detect and localize the target using computer vision

2. **Planning**

   * Compute path or direction toward the target

3. **Control**

   * Generate steering and velocity commands
   * Apply Ackerman kinematics for motion

---

## Project Structure

```
Ackerman_robot/
 ├── src/
    ├── my_robot_description/
      ├── launch/
        display.launch.xml
      ├── urdf/
          my_robot.urdf.xacro
          common_properties.xacro
          ackermann_base.xacro
          ackermann_gazebo.xacro
    ├── my_robot_bringup/
      ├── launch/
          gazebo.launch.py
      ├── config/
          bridge.yaml
      ├── worlds/
          shapes.sdf
      ├── vision_node/
          vision_node.py
          control_node.py
 ├── docs/
    ├── images/
```

---

## Visuals

<p align="center">
  <img src="docs/images/gazebo-world.png" width="900" alt="Ackerman robot in the Gazebo world">
</p>
<p align="center"><em>Gazebo world with the Ackerman robot, target box, and decoy shapes</em></p>

<p align="center">
  <img src="docs/images/robot-model.png" width="900" alt="Robot model in RViz with joint state publisher">
</p>
<p align="center"><em>Robot model and TF frames in RViz with the joint state publisher</em></p>

<p align="center">
  <img src="docs/images/rviz-camera.png" width="900" alt="RViz with camera image panel">
</p>
<p align="center"><em>RViz showing the robot model and the camera image topic</em></p>

<p align="center">
  <img src="docs/images/vision-detection.png" width="900" alt="Target detection with red mask">
</p>
<p align="center"><em>Vision node detecting the red target box (camera feed and red mask)</em></p>

<p align="center">
  <img src="docs/images/robot-reaching-target.png" width="900" alt="Robot reaching the target">
</p>
<p align="center"><em>Target centered in the camera feed and the control node reporting TARGET REACHED</em></p>

---

## How to Run

### 1. Launch Simulation

```bash
cd ~/Ackerman_robot
source install/setup.bash
ros2 launch my_robot_bringup gazebo.launch.py
```

### 2. Start Vision Node

```bash
ros2 run vision_node vision_node
```

### 3. Start Control Node

```bash
ros2 run vision_node control_node
```

---

## Future Improvements

* Path planning algorithms (A*, RRT)
* SLAM integration
* Real-world deployment on hardware
* Sensor fusion (LiDAR + Camera)

---

## Applications

* Autonomous vehicles
* Mobile robotics research
* Simulation-based testing
* Robotics education and prototyping
