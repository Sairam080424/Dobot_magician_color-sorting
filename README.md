# Dobot Magician Colour Sorting
<img width="1920" height="1080" alt="image" src="https://github.com/user-attachments/assets/7a37614d-429d-4ac8-bc00-b85c4bf64d7b" />


A camera-guided robotic pick-and-place system developed using the **Dobot Magician robotic arm, ROS 2 Humble, OpenCV, and a suction-based end effector**.

The project focuses on detecting coloured objects through a camera and performing robotic manipulation for colour-based sorting.

The development includes computer vision, robot communication, ROS 2 integration, motion control, and physical hardware testing.

The primary objective is to develop a reliable vision-based automation system that combines perception, planning, and robotic execution.

---

## 1. Physical Demonstration

**Physical Colour Sorting Demo**

[▶ Watch the Physical Sorting Demonstration](https://drive.google.com/file/d/16tG1lzbkVDhuNqJ34NClqqMd8j3yHvTb/view)

The demonstration showcases the Dobot Magician performing colour-based pick-and-place operations.

---

## 2. Project Overview

The system combines computer vision and robotic manipulation to perform automated colour sorting.

### Main capabilities

- Camera-based colour detection.
- Detection of red, blue, green, and yellow objects.
- Image processing using OpenCV.
- ROS 2-based robotic control infrastructure.
- Robotic pick-and-place using a suction cup.
- Integration with the physical Dobot Magician.

### Supported colours

| Colour | Detection |
|---|---|
| Red | Implemented |
| Blue | Implemented |
| Green | Implemented |
| Yellow | Implemented |

The four-colour detection implementation was developed and tested separately as a vision component. Its exact integration revision in the physical demonstration has not been established.

---

## 3. Hardware Architecture

| Component | Description |
|---|---|
| Robotic Arm | Dobot Magician |
| End Effector | Suction Cup |
| Vision System | Camera |
| Robot Communication | USB Serial |
| Computing Platform | Ubuntu 22.04 laptop |
| Operating System | Ubuntu 22.04 |
| Middleware | ROS 2 Humble |

### Hardware setup

The system uses a fixed-base Dobot Magician configuration with a suction-based picking mechanism.

The camera provides visual information for identifying coloured objects.

The robot performs pick-and-place operations using its motion-control infrastructure.

---

## 4. Software Architecture

### Technology stack

| Technology | Purpose |
|---|---|
| Python | Application development |
| ROS 2 Humble | Robot communication and software integration |
| OpenCV | Image processing and colour detection |
| MoveIt 2 | Motion planning infrastructure |
| USB Serial | Physical robot communication |
| Ubuntu 22.04 | Development environment |

### High-level system workflow

```text
             CAMERA
                |
                v
        IMAGE ACQUISITION
                |
                v
        OPENCV PROCESSING
                |
                v
        COLOUR DETECTION
                |
                v
       OBJECT IDENTIFICATION
                |
                v
        ROBOT CONTROL LOGIC
                |
                v
        DOBOT MOTION CONTROL
                |
                v
         SUCTION ACTIVATION
                |
                v
          OBJECT PICKUP
                |
                v
         SORTING LOCATION
                |
                v
          OBJECT RELEASE
```

This represents the functional workflow, not a verified ROS node-and-topic graph.

---

## 5. ROS 2 Workspace

The project was developed using ROS 2 Humble.

**Workspace:**

`~/moveit_ws`

### Package structure

The workspace contains 13 ROS 2 packages:

| Package | Responsibility |
|---|---|
| `ball_color_detector` | Colour detection |
| `dobot_bringup` | Robot system initialization |
| `dobot_controller` | Robot control |
| `dobot_demos` | Demonstration applications |
| `dobot_description` | Robot description |
| `dobot_driver` | Hardware communication |
| `dobot_end_effector` | End-effector control |
| `dobot_kinematics` | Robot kinematics |
| `dobot_motion` | Motion execution |
| `dobot_moveit_config` | MoveIt configuration |
| `dobot_msgs` | ROS message and service interfaces |
| `dobot_state_updater` | Robot state updates |

**Note:** These are workspace package responsibilities, not a claim that every package participates in the physical sorting execution.

---

## 6. Computer Vision

The project includes camera-based colour detection using OpenCV.

### Detection pipeline

1. Acquire the camera image.
2. Process the image using OpenCV.
3. Identify coloured regions.
4. Detect object locations in image coordinates.
5. Identify the corresponding colour category.

### Colour classification

The detector was expanded to recognize four colour categories:

- Red
- Blue
- Green
- Yellow

The vision development included testing multiple objects of different colours within the camera frame.

**Implementation note:** The exact final camera-to-robot coordinate transformation and its integration with the physical sorting code have not yet been verified.

---

## 7. Robot Motion and Manipulation

The Dobot Magician uses a suction-based end effector for object manipulation.

The manipulation process consists of:

1. Moving towards the pickup position.
2. Approaching the object.
3. Activating the suction mechanism.
4. Lifting the object.
5. Moving towards the designated placement position.
6. Releasing the object.

The workspace includes dedicated robot control, motion, kinematics, and end-effector packages.

MoveIt configuration and launch files were also developed within the workspace.

---

## 8. MoveIt Configuration

The project workspace includes the following MoveIt-related configurations:

```text
dobot_moveit_config/
│
├── launch/
│   ├── dobot_moveit.launch.py
│   └── moveit.launch.py
│
├── config/
│   ├── dobot.srdf
│   ├── kinematics.yaml
│   ├── joint_limits.yaml
│   └── moveit_controllers.yaml
```

These files support the robot description, kinematics configuration, joint limits, controller configuration, and motion-planning setup.

---

## 9. Build Instructions

### Prerequisites

- Ubuntu 22.04
- ROS 2 Humble
- Python 3
- Colcon
- Rosdep

### Step 1: Source ROS 2

```bash
source /opt/ros/humble/setup.bash
```

### Step 2: Navigate to the repository root

```bash
cd ~/moveit_ws
```

### Step 3: Resolve dependencies

```bash
rosdep check --from-paths src --ignore-src --rosdistro humble
```

### Step 4: Build the workspace

```bash
colcon build --symlink-install --executor sequential
```

### Step 5: Source the workspace

Open a new terminal:

```bash
source /opt/ros/humble/setup.bash
source ~/moveit_ws/install/local_setup.bash
```

### Step 6: Verify package availability

```bash
ros2 pkg prefix dobot_bringup
```

The package should resolve from the current workspace installation.

---

## 10. Development and Testing

The development process involved:

- ROS 2 workspace configuration.
- Dobot package integration.
- Computer vision development.
- Multiple iterations of colour-sorting scripts.
- Robot communication investigation.
- Pick-and-place application development.
- MoveIt configuration.
- Physical hardware testing.

### Historical implementation files

The workspace contains several iterations of the colour-sorting implementation:

```text
simple_color_sort.py
simple_color_sort_v2.py
simple_color_sort_v3.py
simple_color_sort_v4.py
simple_color_sort_v5.py
simple_color_sort_v6.py
simple_color_sort_v7.py

color_sort.py
corner_sort_rgb.py
teach_positions.py
positions.json
simple_stations.json
```

These files represent development iterations and experimental implementations.

They should not be treated as interchangeable or as the confirmed final physical demonstration code.

---

## 11. Build and Verification Status

| Component | Status |
|---|---|
| ROS 2 Humble environment | Available |
| 13 ROS 2 packages | Successfully built |
| Colour detection | Developed |
| Four-colour classification | Developed |
| MoveIt configuration | Present |
| Dobot hardware communication | Investigated |
| Physical sorting demonstration | Available |
| Exact demonstration code revision | Not verified |
| Current bench calibration | Requires verification |
| Complete reproducible execution instructions | Pending |

### Important development note

The historical source file:

`reference/simple_color_sort_v4.py`

contains an earlier fixed-station colour-sorting implementation.

It is retained as a historical reference only.

Its original lab camera address and historical waypoints were removed, and its script entry point is disabled.

**It must not be used to operate the physical robot.**

The current bench configuration and exact code revision used for the physical demonstration have not yet been established.

---

## 12. Future Improvements

- Finalize camera-to-robot coordinate calibration.
- Consolidate experimental scripts into a verified implementation.
- Improve object localization and detection reliability.
- Integrate the final vision pipeline with robot motion execution.
- Document verified ROS 2 topics, services, and actions.
- Add repeatability and sorting accuracy measurements.
- Provide reproducible hardware execution instructions.

---

## 13. Project Information

**Project:** Dobot Magician Colour Sorting  
**Domain:** Robotics and Automation  
**Focus Areas:** Computer Vision, ROS 2, Robotic Manipulation, Motion Planning  
**Platform:** Dobot Magician  
**Software:** ROS 2 Humble, OpenCV, Python  
**Operating System:** Ubuntu 22.04  

---
