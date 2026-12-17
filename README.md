# college-service-robot
Autonomous indoor service robot under development using ROS 2 and NVIDIA Isaac Sim for simulation, perception, and navigation.


Status:  Under Development

# Overview

The Autonomous Campus Delivery Robot is a mobile robotics platform designed to automate short-distance delivery tasks inside educational and institutional environments.

The system is being developed with a focus on autonomous navigation, perception, localization, obstacle avoidance, and delivery-task execution.

The robot is intended to operate within environments such as:

College buildings
Academic blocks
Laboratories
Hostels
Offices
Indoor corridors

The current development phase focuses on building and validating the robot in ROS 2 and Gazebo simulation before transitioning toward physical hardware implementation.

 # Objectives
Develop a mobile robot capable of autonomous indoor navigation.

Build a realistic simulation environment representing a college campus/building.

Implement robot localization and mapping.

Enable autonomous path planning and obstacle avoidance.

Integrate LiDAR and RGB-D/depth perception.

Develop a modular ROS 2 software architecture.

Validate navigation and robot behavior in Gazebo before hardware deployment.

Create a platform that can later be extended for autonomous delivery applications.

# Named locations

Save places like office, library or gate on the map and send the robot to them (one or a route) with Nav2. See [src/service_bot_navigation/README.md](src/service_bot_navigation/README.md).

<img width="595" height="485" alt="image" src="https://github.com/user-attachments/assets/5f9618b5-817f-4dd5-aeaa-b67ee08b09a5" /> <img width="787" height="737" alt="image" src="https://github.com/user-attachments/assets/06b8ff01-3afc-4223-a131-ac9fbfa2fd8d" />


