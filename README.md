# Uango ROS 2 Gazebo Simulation  

### Environment Dependence

We need ROS 2 and Gazebo interface packages:

```
sudo apt install ros-jazzy-gazebo-ros-pkgs ros-jazzy-gazebo-ros2-control ros-jazzy-ros2-controllers ros-jazzy-xacro
```

### Install the Package Simulator

```
cd ~/ros2_ws/src/
git clone -b ros2 https://github.com/exoskeleton-iaslab/uango_simulator.git
cd ~/ros2_ws/
colcon build
source install/setup.bash
```

> Note: The RealSense D435 Gazebo plugin is built as part of this package (librealsense_gazebo_plugin.so).
> Requires `uango_ros_py` package as an external dependency in your workspace.

### Launch the Simulation

Launch the exoskeleton model:

```
ros2 launch exoskeleton world.launch.py
```

Add `paused:=true` to start paused, or `gui:=false` for headless mode.

### Configuration

Launch the `rqt_gui` for control and tuning:

```
ros2 launch exoskeleton rqt.launch.py
```

Upper half for publish joint command.
Lower half for reconfigure joint controller PID parameters.
(Default is {p: 100, i: 0.01, d: 10} configured in `config/control.yaml`)

### ROS 2 Topics

Totally seven links:

`waist_link` `LU_link` `RU_link` `LD_link` `RD_link` `LF_link` `RF_link`

Totally six joints:

 `LU_joint` `RU_joint` `LD_joint` `RD_joint` `LF_joint` `RF_joint`

*L for left, R for right, U for up, D for down, F for foot.*

*e.g. LU_link = left up link (left thigh)*

Joint position controller:

```
/exoskeleton/LU_position_controller/commands
```

### Gazebo Tips  
Press `space` to pause the simulation, `Ctrl+R` to reset world.
