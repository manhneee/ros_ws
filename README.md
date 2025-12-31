# TurtleBot3 Simulation & Exploration

Lightweight ROS2 workspace for running a TurtleBot3 Burger simulation with SLAM (Cartographer), Navigation2, and a simple reactive explorer node.

**What this repo contains**
- Project code and nodes for a reactive frontier-based explorer.
- Launches and examples that use TurtleBot3, Gazebo, Cartographer, and Navigation2.

**Prerequisites**
- Ubuntu (or WSL with GUI) with a compatible ROS2 distribution installed.
- TurtleBot3 packages and Gazebo simulator available in your ROS environment.

**Build the workspace (first time / after changes)**

Before running any nodes you should build and source the workspace so Python packages and entry points are installed:

```bash
cd ~/ros2_ws
colcon build
source install/setup.bash
```

If you only change a single package and want a faster build, run:

```bash
colcon build --packages-select my_package
source install/setup.bash
```

**Quick start (3 terminals)**

1) Launch Gazebo with the Burger model (Terminal 1):

```bash
cd ~/ros2_ws
source install/setup.bash
ros2 launch turtlebot3_gazebo turtlebot3_world.launch.py
```

2) Launch Cartographer for SLAM (Terminal 2):

```bash
cd ~/ros2_ws
source install/setup.bash
ros2 launch turtlebot3_cartographer cartographer.launch.py use_sim_time:=True
```

3) Run the reactive explorer node (after building and sourcing):

```bash
cd ~/ros2_ws
colcon build --packages-select my_package
source install/setup.bash
ros2 run my_package explore
```

Notes:
- Start each component in order and wait for initialization before starting the next.
- Use RViz to visualize the map, robot pose.

**How the robot knows where it went**
- The explorer subscribes to `/odom` for the robot pose and to `/map` (OccupancyGrid) for the explored map. To record a full path, the node can append poses from the `/odom` callback into a list or publish a `nav_msgs/Path` message.

**Troubleshooting**
- If `ModuleNotFoundError: No module named 'my_package'` appears when running `ros2 run my_package explore`, ensure the package has an `__init__.py`, rebuild with `colcon build`, and `source install/setup.bash` before running.

**Further work**
- Add `nav_msgs/Path` publishing, more detailed state logging, or persistent map storage if needed.

---
Updated README — see workspace root [README.md](README.md)