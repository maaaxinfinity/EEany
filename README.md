# Visual Servoing Control Project for ROS 2

This project implements a complete visual servoing system to control a 2-axis gimbal (pan-tilt) to track a visual target.

## Project Structure

The repository is organized into two main parts: the main ROS 2 application and a collection of hardware testing scripts.

-   `ROS2/`: Contains the main application, structured as a ROS 2 workspace.
    -   `src/`:
        -   `carm/`: A Python package for visual perception and control decision. It detects a rectangular target, calculates the required camera motion using IBVS (Image-Based Visual Servoing), and publishes velocity commands.
        -   `motor/`: A C++ package that subscribes to the velocity commands and controls the Haitai gimbal motors.
        -   `imu/`: A Python package for reading a Wit-Motion IMU and publishing its data. It also includes a node for basic dead-reckoning.
-   `hardware_testing/`: Contains standalone scripts and libraries for testing hardware components outside of the ROS 2 environment. This includes drivers and examples for Haitai motors, Unitree motors, and various IMUs. See the `README.md` inside this directory for more details.
-   `.gitignore`: Standard gitignore for ROS 2, C++, and Python projects.
-   `LICENSE`: The project license.

## System Architecture

1.  **Vision Node (`carm`)**: The `visual_servoing_node` captures images from a camera, detects a black rectangular target, and computes the required gimbal velocities (`/cmd_vel`) to center the target in the image frame.
2.  **Motor Control Node (`motor`)**: The `motor_controller` node subscribes to `/cmd_vel` and translates these velocities into low-level commands for the Haitai motors, driving the physical gimbal.
3.  **IMU Node (`imu`)**: The `imu_publisher` and `pose_publisher` nodes run independently to provide orientation and pose estimation, which can be used for future enhancements like stabilization.

## How to Build and Run

### Prerequisites

-   ROS 2 (Humble or newer recommended)
-   OpenCV
-   colcon

### Build

To build the main ROS 2 application, navigate to the `ROS2/` directory and run colcon:

```bash
cd ROS2/
colcon build
```

### Run

1.  Source the workspace:
    ```bash
    cd ROS2/
    source install/setup.bash
    ```

2.  Launch the nodes. You will typically need three terminals.

    *Terminal 1: Run the motor controller*
    ```bash
    ros2 run motor motor_controller
    ```

    *Terminal 2: Run the IMU publisher*
    ```bash
    ros2 run imu imu_publisher
    ```

    *Terminal 3: Run the visual servoing node*
    ```bash
    ros2 run carm main
    ```

Make sure the camera, motors, and IMU are connected to the correct ports as defined in the source code or ROS parameters.
