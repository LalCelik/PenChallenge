
# Pen Challenge

This project integrates computer vision with a PincherX robotic arm to detect, localize, and grasp a pen using an Intel RealSense RGB-D camera.

## Demo

https://github.com/user-attachments/assets/867f1ba4-b7dc-4416-a111-d071e33c578b

## Overview

This project uses a Intel RealSense camera to detect a pen through color-based segmentation and contour detection. The center of the pen is identified by fitting an ellipse around the detected contour. Using depth measurements and camera intrinsics, the pixel coordinates are converted into 3D coordinates.

The camera is calibrated relative to the robot's base frame, allowing the PincherX to locate and grasp the pen.

## Hardware

| Component | Purpose |
|---|---|
| Interbotix PincherX-100 Robotic Arm | Robotic manipulation |
| Intel RealSense RGB-D Camera | Color and depth measurements |
| Robotic Gripper | Grasping the pen |

## Computer Vision

The pen detection pipeline consists of the following steps:

1. Align the depth and RGB images.
2. Remove the background using a depth threshold.
3. Apply image blurring to reduce noise.
4. Convert the RGB image to HSV color space and apply color-based masking.
5. Identify the largest contour and calculate its convex hull.
6. Fit an ellipse to determine the center of the pen.
7. Calculate the median depth around the detected center.
8. Convert the pixel coordinates into 3D camera coordinates using camera intrinsics.

## Camera Calibration

The arm moves through a set of predefined positions while the camera collects corresponding 3D measurements.

Using these measurements, a rotation matrix and translation vector are estimated to transform coordinates from the camera frame to the robot's base frame.

## Robot Control

Once the camera is calibrated, the robot:

1. Moves to its initial position and opens the gripper.
2. Detects the location of the pen.
3. Transforms the pen coordinates into the robot's base frame.
4. Moves the end effector to the target position.
5. Closes the gripper to grasp the pen.

## Repository Structure

| File | Description |
|---|---|
| `image.py` | Image processing, pen detection, and 3D localization |
| `robot.py` | Camera calibration, robotic arm control, and grasping |
| `main.py` | RGB and depth image alignment and visualization |

## Requirements

- Python 3
- ROS 2
- Interbotix XS Modules
- Intel RealSense SDK (pyrealsense2)
- OpenCV
- NumPy
- SciPy

## Running the Project

Clone the repository:

```bash
git clone https://github.com/LalCelik/PenChallenge.git
cd PenChallenge
```

### Camera and Pen Detection

To run the computer vision pipeline independently:

```bash
python3 image.py
```

### Robot Control

With the Interbotix ROS 2 environment configured, run:

```bash
python3 robot.py
```

The following commands are available:

| Command | Function |
|---|---|
| `c` | Calibrate the camera relative to the robot |
| `g` | Detect and grasp the pen |
| `q` | Quit the program |

Calibration must be performed before grasping the pen.
