# Intelligent Guide Robot

An autonomous mobile robot designed to guide users through indoor environments using LiDAR-based perception, real-time mapping, localization and autonomous navigation.

Developed as part of an engineering robotics project at **EMINES – School of Industrial Management, Mohammed VI Polytechnic University (UM6P), Morocco**.

## 1. Project Objectives

The project aims to develop an intelligent robotic platform capable of:

- Mapping unknown indoor environments using SLAM.
- Localizing itself within a previously generated map.
- Planning and executing autonomous trajectories.
- Detecting and avoiding obstacles.
- Guiding users toward predefined destinations.
- Returning autonomously to a charging station.
- Interacting with users through a human-machine interface.

## 2. Technologies

| Technology | Application |
|---|---|
| ROS 2 Humble | Robotic software architecture |
| Ubuntu 22.04 LTS | ROS 2 runtime environment |
| Docker | Containerized development and deployment |
| Python | Hardware integration and data processing |
| C++ | LiDAR driver |
| Arduino | Motor control and encoder acquisition |
| Gazebo | Robot simulation |
| RViz2 | Robot visualization and diagnostics |
| SLAM Toolbox | Mapping |
| Navigation2 | Planned autonomous navigation |
| SolidWorks | Mechanical design |
| URDF | Robot description |

## 3. Hardware Architecture

The robot is based on a differential-drive mobile platform.

Main components:

- Two DC geared motors with incremental encoders.
- Arduino Mega 2560.
- Motor drivers.
- LD06 2D LiDAR.
- Passive caster wheel.
- Onboard computer.
- Mechanical chassis.
- Inertial measurement unit (IMU), intended for sensor fusion.

## 4. Software Architecture

The system uses a modular ROS 2 architecture that separates hardware communication, perception, odometry, mapping and navigation.

```text
                ROS 2 Humble
                      |
          +-----------+-----------+
          |                       |
     Arduino Bridge           LD06 Driver
          |                       |
    Motor Control               /scan
    Encoder Data                  |
          |                Scan Synchronization
        /odom                     |
          |                  /scan_sync
          |                       |
          +-----------+-----------+
                      |
                 SLAM Toolbox
                      |
                    /map
                      |
               Navigation2
                  (Planned)
```

### Main ROS 2 Topics

| Topic | Description |
|---|---|
| `/cmd_vel` | Linear and angular velocity commands |
| `/odom` | Encoder-based odometry |
| `/scan` | Raw LiDAR measurements |
| `/scan_sync` | TF-synchronized LiDAR measurements |
| `/joint_states` | Wheel joint positions |
| `/robot_description` | Robot description |
| `/tf` | Dynamic coordinate transformations |
| `/tf_static` | Static coordinate transformations |
| `/map` | SLAM occupancy grid |

### Coordinate Transformations

```text
map
 └── odom
      └── base_link
           ├── Left_Wheel_Link
           ├── Right_Wheel_Link
           ├── Caster_Fork_Link
           │    └── Caster_Wheel_Link
           └── Lidar_Link
                └── laser_link
```

## 5. Repository Structure

```text
Intelligent-Guide-Robot/
├── config/
│   ├── slam_clean.yaml
│   └── slam_real.yaml
├── hardware/
│   ├── serial_bridge.py
│   └── scan_sync.py
├── launch/
│   └── real_robot.launch.py
├── lidar_driver/
├── src/
│   ├── URDF_Robot_Guide/
│   │   ├── meshes/
│   │   ├── urdf/
│   │   ├── config/
│   │   └── launch/
│   └── two_wheeled_robot-main/
├── Dockerfile
├── compose.yaml
├── .gitignore
└── README.md
```

## 6. Robot Kinematics

The robot uses a differential-drive kinematic model.

The linear and angular velocities are calculated from the angular velocities of the left and right wheels:

```text
v = r(ωR + ωL)/2

ω = r(ωR - ωL)/L
```

Where:

- `r`: wheel radius.
- `L`: distance between the drive wheels.
- `ωR`: right wheel angular velocity.
- `ωL`: left wheel angular velocity.

Encoder measurements are used to estimate the position and orientation of the robot and publish its odometry through ROS 2.

## 7. Simulation

Gazebo and RViz are used to model and test the robot before physical deployment.

The simulation environment supports:

- Differential-drive motion.
- Robot geometry visualization.
- Virtual sensor integration.
- Teleoperation.
- Navigation algorithm development.

The robot geometry is based on a CAD model exported from SolidWorks and integrated through URDF and STL meshes.

## 8. Real Robot Deployment

The physical robot communicates with ROS 2 through serial interfaces.

### Hardware Interfaces

| Device | Serial Port | Baud Rate |
|---|---|---:|
| Arduino Mega | `/dev/ttyACM0` | 57600 |
| LD06 LiDAR | `/dev/ttyUSB0` | 230400 |

Serial device names may vary depending on the host computer.

### Clone the Repository

```bash
git clone https://github.com/AimMou2203/Intelligent-Guide-Robot.git

cd Intelligent-Guide-Robot
```

### Launch the Real Robot

The following commands assume that the ROS 2 Humble Docker container and the required workspaces have already been configured.

Start the existing container:

```bash
docker start real_robot
```

Launch the complete robotic system:

```bash
docker exec -it real_robot bash -c '
source /opt/ros/humble/setup.bash
source /root/lidar_ws/install/setup.bash
source /root/robot_ws/install/setup.bash

ros2 launch /root/robot_ws/launch/real_robot.launch.py
'
```

The unified launch file starts:

- Arduino serial bridge.
- LD06 LiDAR driver.
- Robot State Publisher.
- LiDAR static transformation.
- Scan synchronization.
- SLAM Toolbox.
- RViz2.

### Teleoperation

Open a separate terminal:

```bash
docker exec -it real_robot bash -c '
source /opt/ros/humble/setup.bash

ros2 run teleop_twist_keyboard teleop_twist_keyboard \
--ros-args -p speed:=0.10 -p turn:=0.15
'
```

| Key | Action |
|---|---|
| `i` | Move forward |
| `j` | Rotate left |
| `l` | Rotate right |
| `,` | Move backward |
| `k` | Stop |
| `Ctrl+C` | Exit teleoperation |

Operate the robot in a clear environment with an accessible emergency stop.

## 9. Mapping and Visualization

SLAM Toolbox generates a 2D occupancy grid using synchronized LiDAR measurements and encoder-based odometry.

Recommended RViz configuration:

| Parameter | Value |
|---|---|
| Fixed Frame | `map` |
| RobotModel | `/robot_description` |
| LaserScan | `/scan_sync` |
| Map | `/map` |
| Views | `TopDownOrtho` |

A dedicated synchronization node buffers LiDAR measurements until the required odometry transformations become available.

Further testing is required to validate scan alignment and mapping accuracy during robot motion.

## 10. Project Status

- [x] Mechanical design and robot description.
- [x] Gazebo simulation.
- [x] Arduino motor control.
- [x] Encoder data acquisition.
- [x] ROS 2 hardware communication.
- [x] Encoder-based odometry.
- [x] LD06 LiDAR integration.
- [x] Real robot visualization in RViz.
- [x] Keyboard teleoperation.
- [x] Unified real robot launch file.
- [x] Initial SLAM integration.
- [ ] Complete mapping accuracy validation.
- [ ] Fully reproducible Docker deployment.
- [ ] IMU and encoder fusion using EKF.
- [ ] Map-based localization using AMCL.
- [ ] Autonomous navigation using Navigation2.
- [ ] Autonomous charging station docking.
- [ ] Human-machine interface integration.
- [ ] Final system validation.

## 11. Future Development

The next development stages focus on improving localization accuracy, implementing autonomous navigation, integrating sensor fusion and developing an autonomous docking mechanism.

The final objective is a reliable indoor guide robot capable of operating autonomously in structured environments.

## 12. References

- [ROS 2 Humble Documentation](https://docs.ros.org/en/humble/)
- [Navigation2 Documentation](https://docs.nav2.org/)
- [SLAM Toolbox](https://github.com/SteveMacenski/slam_toolbox)
- [LDLiDAR ROS 2 Driver](https://github.com/ldrobotSensorTeam/ldlidar_stl_ros2)
- [Gazebo](https://gazebosim.org/)
- [Docker Documentation](https://docs.docker.com/)

## 13. Contributors

Developed by the Intelligent Guide Robot project team at EMINES – UM6P.

## 14. License

Third-party components retain their respective licenses. A project-level license has not yet been specified.

---

**EMINES – School of Industrial Management | UM6P | Academic Year 2026–2027**
