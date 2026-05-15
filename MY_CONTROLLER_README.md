# TurtleBot3 Siegwart Controller

This repository contains my ROS package tb3_controller, developed for the lab "From Jupyter Notebook to ROS".

The controller:
- subscribes to /odom to read TurtleBot3 position and orientation
- computes polar errors rho, alpha, and beta
- applies the Siegwart kinematic controller
- publishes velocity commands to /cmd_vel
- runs in TurtleBot3 Gazebo empty world

Package location:

turtlebot3_ws/src/tb3_controller

Basic run command inside the course Docker/ROS environment:

source /opt/ros/noetic/setup.bash
source /turtlebot3_ws/devel/setup.bash
export TURTLEBOT3_MODEL=burger
rosrun tb3_controller controller.py