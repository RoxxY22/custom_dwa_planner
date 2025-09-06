Custom DWA Local Planner (ROS 2 Humble, TurtleBot3)

This package implements a Dynamic Window Approach (DWA) local planner from scratch for TurtleBot3 in Gazebo.
The planner samples velocity commands (v, w) within acceleration and velocity constraints, simulates short trajectories, evaluates them by goal distance, obstacle clearance, velocity preference, and smoothness, then publishes the best command to /cmd_vel.
Candidate and best trajectories are published as RViz markers for visualization.

Prerequisites

Ubuntu 22.04 with ROS 2 Humble

Gazebo (ros-humble-gazebo-ros-pkgs)

TurtleBot3 simulation (ros-humble-turtlebot3*)

RViz2

Install if missing:

sudo apt install ros-humble-turtlebot3* ros-humble-gazebo-ros-pkgs rviz2

Build
cd ~/dwb_ws
colcon build
source install/setup.bash

Run
Full system (Gazebo + planner + RViz)
export TURTLEBOT3_MODEL=burger
ros2 launch custom_dwa_planner sim_and_planner.launch.py

Planner only (if Gazebo already running)
ros2 launch custom_dwa_planner planner_only.launch.py

Send a Goal

In another terminal:

ros2 topic pub /goal_pose geometry_msgs/PoseStamped "
header: {frame_id: 'odom'}
pose:
  position: {x: 2.0, y: 0.0, z: 0.0}
  orientation: {w: 1.0}
" -1

RViz Visualization

Candidate trajectories: thin grey lines

Best trajectory: thick blue line

LaserScan obstacles: red points

Frames (odom, base_link) visible under TF

RViz auto-loads rviz/dwa_view.rviz. If not, manually add displays:

/dwa_trajs (MarkerArray)

/scan (LaserScan)

/odom (Odometry/Path)

TF

Expected Behavior

Robot navigates to the goal while avoiding obstacles

Slows down as it approaches the goal and stops within tolerance