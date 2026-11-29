# Motion Model Visualizer

A simple 2D viewer for the motion model assignment (ROS 2 Humble, Ubuntu 22.04).

You write the motion model. Your node calculates the car's `x`, `y` and `theta`
and publishes them. The viewer just draws what you send: a point, an arrow for
the heading, and the path so far.

## The message

Topic: `/vehicle_pose`, type `viz_interfaces/msg/VehiclePose`

```text
float64 x       # meters
float64 y       # meters
float64 theta   # radians, measured from the x axis (0 = facing right)
```

## Setup

Download this repository (green **Code** button, then **Download ZIP**), unzip
it, and open a terminal inside the unzipped folder (the one that contains
`src/`). Then:

```bash
source /opt/ros/humble/setup.bash
sudo apt install python3-matplotlib
colcon build --symlink-install
source install/setup.bash
```

## Run

Start the viewer:

```bash
ros2 launch pose_viewer viewer.launch.py
```

To check that it works, open a second terminal in the same folder and run a
demo that drives in a circle:

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 run pose_viewer demo_publisher
```

Press `c` in the viewer window to clear the path.

## Publishing your own pose

```python
from viz_interfaces.msg import VehiclePose

publisher = node.create_publisher(VehiclePose, "/vehicle_pose", 10)

message = VehiclePose()
message.x, message.y, message.theta = x, y, theta   # theta in radians
publisher.publish(message)
```

## Settings

Colors, window size and path length can be changed in
`src/pose_viewer/config/viewer.yaml`.
