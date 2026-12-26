# Dobot Magician Colour Sorting

Camera-guided pick-and-place with a fixed-base Dobot Magician
and suction cup, using ROS 2 Humble on Ubuntu 22.04.

[Physical sorting demo](https://drive.google.com/file/d/16tG1lzbkVDhuNqJ34NClqqMd8j3yHvTb/view)

This repository starts with the project documentation.
The exact code revision used in the demo is not yet verified.
Historical bench coordinates are not included.

## Historical source reference

`reference/simple_color_sort_v4.py` shows the fixed-station colour sorting
logic. It is not confirmed to be the exact revision in the physical demo.
The lab camera address and historical waypoint were removed, and the
script's entry point is disabled. Do not use this copy to drive the robot.
Station coordinates, progress files, and credentials are not included.

## Build the ROS 2 workspace

Tested on Ubuntu 22.04 with ROS 2 Humble. With colcon and rosdep installed,
run from the repository root:

    source /opt/ros/humble/setup.bash
    rosdep check --from-paths src --ignore-src --rosdistro humble
    colcon build --symlink-install --executor sequential

In a fresh terminal, source Humble and install/local_setup.bash, then
check that ros2 pkg prefix dobot_bringup resolves inside this workspace.

Status: all 13 ROS packages built on the lab laptop. The physical sorting
entry point and current-bench setup are not yet verified in this checkout.
The historical V4 reference is not executable.
