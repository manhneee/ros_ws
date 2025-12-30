# ROS_FKY

ROS2 burger robot simulation project with navigation, localization, and path planning capabilities.

## Prerequisites

- Ubuntu with ROS2 installed
- WSL (Windows Subsystem for Linux)
- TurtleBot3 packages installed
- Gazebo simulator

## Running the Simulation

To run the complete simulation, open **3 separate WSL terminal windows** and execute the commands in order:

### Terminal 1: Launch Gazebo Simulation

Start the Gazebo simulator with the TurtleBot3 Burger model:

```bash
killall -9 gz ruby gzserver gzclient 2>/dev/null; sleep 2; export TURTLEBOT3_MODEL=burger && ros2 launch turtlebot3_gazebo turtlebot3_world.launch.py
```

**Wait for Gazebo to fully load** before proceeding.

### Terminal 2: Launch Cartographer for SLAM

Start the Cartographer SLAM node for mapping and localization:

```bash
cd ~/ros2_ws
source install/setup.bash
ros2 launch turtlebot3_cartographer cartographer.launch.py use_sim_time:=True
```

**Wait for Cartographer to initialize** before proceeding.

### Terminal 3: Launch Navigation2

Start the Navigation2 stack for path planning and navigation:

```bash
cd ~/ros2_ws
source install/setup.bash
ros2 launch turtlebot3_navigation2 navigation2.launch.py use_sim_time:=True
```

Once Navigation2 is running, you can send goal positions using RViz or command line tools.

## Notes

- Execute the commands in the specified order.
- Ensure each terminal has fully initialized before moving to the next step.
- You can interact with the robot and set navigation goals using RViz.
- To stop the simulation, press `Ctrl+C` in each terminal window.