# How to Run the NXP Cup India 2026 Project

## 1. Prerequisites

- Ubuntu Linux
- ROS 2
- Gazebo Simulator
- CogniPilot workspace
- Python 3
- Colcon build tools
- Required Python and ROS 2 dependencies

Follow the original NXP documentation for environment setup:

https://github.com/NXP-Robotics/NXP_CUP_INDIA_2026

## 2. Project Setup

Set up the original CogniPilot workspace and copy the
modified source package into:

~/cognipilot/cranium/src/

Preserve the original package directory structure.

Copy run_server.py into:

~/cognipilot/cranium/

Ensure the trained model (best.pt) is available at
the location expected by the object recognition code.

## 3. Build the Workspace

Open a terminal and execute:

```bash
cd ~/cognipilot/cranium
colcon build
source install/setup.bash
```

## 4. Launch Gazebo Simulation

Terminal 1:

```bash
source ~/cognipilot/cranium/install/setup.bash
ros2 launch b3rb_gz_bringup sil.launch.py world:=Raceway_1
```

Wait for the simulation to load.

## 5. Start Edge Vector Processing

Terminal 2:

```bash
source ~/cognipilot/cranium/install/setup.bash
ros2 run b3rb_ros_line_follower vectors
```

## 6. Start Object Detection

Terminal 3:

```bash
source ~/cognipilot/cranium/install/setup.bash
ros2 run b3rb_ros_line_follower detect
```

## 7. Start QR Code Detection

Terminal 4:

```bash
source ~/cognipilot/cranium/install/setup.bash
ros2 run b3rb_ros_line_follower qr_detect
```

## 8. Start the Custom Testing Server

Terminal 5:

```bash
cd ~/cognipilot/cranium
source install/setup.bash
python3 run_server.py
```

## 9. Start Autonomous Navigation

Terminal 6:

```bash
source ~/cognipilot/cranium/install/setup.bash
ros2 run b3rb_ros_line_follower runner
```

## 10. Debugging Commands

List active ROS 2 nodes:

```bash
ros2 node list
```

List available topics:

```bash
ros2 topic list
```

List package executables:

```bash
ros2 pkg executables b3rb_ros_line_follower
```

Rebuild the modified package after code changes:

```bash
cd ~/cognipilot/cranium
colcon build --packages-select b3rb_ros_line_follower
source install/setup.bash
```

## Important Notes

- Keep the required terminals running simultaneously.
- Source the workspace in every new terminal.
- Check model paths and server configuration before execution.
- Install the dependencies required by the source code.
- The commands are based on the original development
  terminal history. A fresh installation and the exact
  startup order still require verification.

## Acknowledgements

This project is based on the official NXP Robotics
NXP Cup India 2026 repository and is shared for
educational and reference purposes.
