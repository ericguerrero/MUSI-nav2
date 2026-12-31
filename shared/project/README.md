# Project kit

| File | What it is |
|---|---|
| `geometry.py` | The three scenarios as numbers and functions |
| `worlds/dock_<width>.sdf` | Docking worlds: bay width in centimetres, 36 to 60 |
| `worlds/open_floor.sdf` | Empty floor, for the lap and for following (the leader is virtual) |
| `worlds/room.sdf` | Practice room of 6.5 by 4.5 m: space for the lap, a docking bay of 0.45 m, furniture |
| `worlds/room_changed.sdf` | The same room with two things that are not in the map |
| `maps/room.*` | Saved map of the practice room, made with the simulated robot |
| `draw_geometry.py` | Shows a task on the map, and turns clicks into numbers |
| `viewer-layout.json` | Layout for Lichtblick with map and task geometry |
| `slow_robot.py` | Adds delay and lag to the simulated robot |
| `localise.yaml` | Settings of the localisation in a saved map |
| `project_node.py` | Control node skeleton with the ROSbot topics and a CSV log |
| `metrics.py` | Numbers of one delivery lap from the log: max and RMS cross-track error, RMS heading error, length, time |

## Run in simulation

Copy this folder to `shared/project/` in your MUSI-nav2 checkout. Then, in the container
(one terminal each):

    ros2 launch /ros2_ws/src/rosbot_simulation.launch.py \
        world:=/shared/project/worlds/open_floor.sdf x:=0.0 y:=0.0

    ros2 run ros_gz_bridge parameter_bridge \
        "/world/empty/dynamic_pose/info@tf2_msgs/msg/TFMessage[ignition.msgs.Pose_V"

    python3 /shared/project/project_node.py --ros-args \
        -p use_sim_time:=true -p pose:=gazebo -p out:=/shared/project/run.csv

For docking, use `dock_45.sdf` (or another width) with `x:=-0.575 y:=-0.9 yaw:=1.5708`.

The second command brings the true pose from Gazebo to ROS 2. It exists only in simulation.

Restart the simulation before each measured run.

## Use the pose in a map

The real robot has no true pose. Its odometry starts at zero where the robot was switched on, and it
drifts. The localisation compares the lidar with a saved map and corrects the odometry. Practise it in
simulation first:

    ros2 launch /ros2_ws/src/rosbot_simulation.launch.py \
        world:=/shared/project/worlds/room.sdf x:=0.0 y:=0.0

    ros2 run slam_toolbox localization_slam_toolbox_node --ros-args \
        --params-file /shared/project/localise.yaml -p use_sim_time:=true \
        -p map_file_name:=/shared/project/maps/room -p map_start_pose:="[0.0, 0.0, 0.0]"

    python3 /shared/project/project_node.py --ros-args \
        -p use_sim_time:=true -p pose:=map -p out:=/shared/project/run.csv

On the real robot the lecturer starts the localisation. Run only the node, with `pose:=map` and
without `use_sim_time`.

- **Start pose.** `map_start_pose` is the pose of the robot in the map when you start the localisation.
  Put the robot on a taped mark that you know. The localisation corrects an error of a few centimetres.
  With a large error it can settle in a wrong place without any warning: check the pose with a tape.
- **Order.** Start the localisation before the node.
- **Task frame.** `geometry.py` gives each task in its own frame. `origin` says where that frame lies in
  the map. Docking in the practice room: `-p origin:="[4.3, 1.25, 0.0]"`, and start the robot at
  `x:=3.725 y:=0.35 yaw:=1.5708`, with the same numbers in `map_start_pose`.
- **Lost pose.** Without a recent pose the node sends zero speed and prints a warning.

## Draw a task on the map

With the localisation running:

    python3 /shared/project/draw_geometry.py --ros-args -p task:=dock -p origin:="[4.3, 1.25, 0.0]"
    python3 /shared/project/draw_geometry.py --ros-args -p task:=dock -p draw:=origin

The first command shows the docking walls on the topic `/project/geometry`. The second one waits for two
clicks: the task origin, and a point on its x axis. It prints the `origin` for the node. `draw:=path` and
`draw:=box` print a path or a box for `geometry.py`.

In RViz set the fixed frame to `map`, add the topics `/map` and `/project/geometry`, and click with
"Publish Point". In Lichtblick import `viewer-layout.json` and use "Click to publish". The viewer of the real
robot is read-only and sends no clicks. A click is exact to about 5 cm: measure the bay with a tape.

## Make the simulated robot slower

Gazebo answers in about 0.05 s. The real robot has Wi-Fi and motors in between. Measure its delay, then
rehearse with it:

    python3 /shared/project/slow_robot.py --ros-args -p use_sim_time:=true -p delay:=0.1 -p lag:=0.0
    python3 /shared/project/project_node.py --ros-args -r /cmd_vel:=/cmd_vel_late \
        -p use_sim_time:=true -p pose:=gazebo

## What the node does with the pose

A pose that arrives is already some hundredths of a second old. The node moves it forward to the current
time with the measured speed (`predict`). The log has the pose that your controller received.
