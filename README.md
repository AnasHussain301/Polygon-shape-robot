# catkin_ws

This workspace contains the `planar_arm_control` ROS Noetic package in `src/planar_arm_control`.

## Build and test

```bash
cd ~/catkin_ws
source /opt/ros/noetic/setup.bash
catkin_make
source devel/setup.bash
```

## Launch the planar drawing demo

```bash
roslaunch planar_arm_control planar_drawer.launch
```

## Offline validation

```bash
cd ~/catkin_ws/src/planar_arm_control
python3 scripts/test_simulation.py
python3 scripts/plot_results.py
```

## Docker

Build and run the ROS Noetic container:

```bash
cd ~/catkin_ws
./run_docker.sh
```

If you need the package README, open `src/planar_arm_control/README.md`.
