# Pacman Autonomous Robot Car (Run on Raspberry Pi)
This project is an autonomous robot navigation system designed for a caltech project course to provide a comprehensive and modular framework for controlling and navigating robots in various environments. The system consists of multiple nodes, each responsible for a specific task, such as odometry, autodrive, driver, planner, and localization. The project aims to provide a robust and scalable solution for autonomous robot navigation, allowing developers to easily integrate and customize the system to suit their specific needs.

**Authors**: James Scott & Kenadi Waymire

## Features
* **Modular architecture**: The system is designed as a collection of independent nodes, each with its own specific function, allowing for easy customization and extension.
* **Odometry node**: Provides accurate estimation of the robot's pose and velocity based on wheel motions and gyroscope data.
* **Autodrive node**: Enables the robot to drive to a target pose while avoiding obstacles using a combination of linear and angular velocity control.
* **Driver node**: Sends commands to the motor driver to control the robot's movement.
* **Planner node**: Plans a path for the robot to follow to achieve a goal using motion planning and control algorithms.
* **Localization node**: Determines the robot's pose and orientation using various sensors, such as lidar and odometry.

## Tech Stack
* **ROS2 (Robot Operating System)**: The system is built on top of ROS2, providing a robust and scalable framework for robot development.
* **Python**: The primary programming language used for the project.
* **rclpy**: A Python library for ROS2, providing a convenient and efficient way to interact with the ROS2 ecosystem.
* **math** and **numpy**: Libraries used for mathematical operations and numerical computations.
* **sensor_msgs**, **nav_msgs**, and **geometry_msgs**: ROS2 message types used for sensor data, navigation, and geometry-related tasks.
* **smbus**: A library used for I2C communication with the motor driver.
* **tf2_ros**: A library used for transforming and managing coordinate frames.

## Installation
To install the Arbiter project, follow these steps:
1. **Prerequisites**: Ensure you have ROS2 installed on your system.
2. **Clone the repository**: Clone the Arbiter repository using `git clone https://github.com/jascott4427/arbiter.git`.
3. **Install dependencies**: Install the required dependencies using `pip install -r requirements.txt`.
4. **Build the project**: Build the project using `colcon build --symlink-install`.

## Usage
To use the Arbiter project, follow these steps:
1. **Launch the system**: Launch the system using `ros2 launch arbiter robot.launch.py`.
2. **Configure the system**: Configure the system by modifying the `config.yaml` file.
3. **Run the nodes**: Run the individual nodes using `ros2 run arbiter <node_name>`.

## Project Structure
```markdown
arbiter/
├── arbiter/
│   ├── __init__.py
│   ├── autodrive.py
│   ├── driver.py
│   ├── localize.py
│   ├── odometry.py
│   └── planner.py
├── launch/
│   └── robot.launch.py
├── setup.py
└── README.md
```
