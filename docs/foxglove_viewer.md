# Foxglove viewer for a simulation

Shows a running simulation in a browser: robot model, TF frames, laser scan and
odometry. It is an alternative to the Gazebo window, for a computer where that
window does not open, and it is read-only: the browser cannot move the robot.

The viewer is [Lichtblick](https://github.com/lichtblick-suite/lichtblick), the
open fork of Foxglove. It reads ROS 2 topics through `foxglove_bridge`.

Lab 1 does not need it. The result of `drive_test.py` is the table it prints.

## 1. Build the bridge image (once)

The course image has no `foxglove_bridge`. This adds it in a second image and
leaves `nav2_student:humble` untouched:

```bash
docker build -t nav2_student:humble-viewer - <<'EOF'
FROM nav2_student:humble
USER root
RUN apt-get update && apt-get install -y --no-install-recommends \
    ros-humble-foxglove-bridge && rm -rf /var/lib/apt/lists/*
USER student
EOF
```

## 2. Start the simulation

As in the lab: `./run.sh`, then in a container terminal the two `export` lines
and a launch file, for example:

```bash
docker exec -it nav2_workspace bash
export ROS_LOCALHOST_ONLY=1
export ROS_DOMAIN_ID=42
ros2 launch /ros2_ws/src/simulation.launch.py world:=turtlebot3_house x:=-2.0 y:=-2.5 rviz:=false headless:=true
```

A world with walls gives the laser scan something to show. In an empty world
the 3D panel holds only the robot.

## 3. Start the bridge

On the host, with `nav2_workspace` running:

```bash
ID=$(docker inspect nav2_workspace --format '{{.Id}}')
docker rm -f musi_lab_bridge 2> /dev/null
docker run -d --name musi_lab_bridge --network host \
    --user "$(id -u):$(id -g)" -e HOME=/tmp \
    -e ROS_DOMAIN_ID=42 -e ROS_LOCALHOST_ONLY=1 \
    -v "/var/lib/docker/containers/${ID}/mounts/shm:/dev/shm" \
    nav2_student:humble-viewer bash -c "source /opt/ros/humble/setup.bash && \
    ros2 run foxglove_bridge foxglove_bridge --ros-args \
    -p address:=127.0.0.1 -p port:=8765 \
    -p capabilities:='[connectionGraph,assets]' \
    -p send_buffer_limit:=100000000"
```

`ROS_DOMAIN_ID` and `ROS_LOCALHOST_ONLY` must match the simulation terminal.

The `/dev/shm` mount is what makes data arrive. Fast DDS sends messages between
processes on one computer through shared memory, and each container has its own
`/dev/shm`. Without the mount the bridge lists every topic and receives no
message on any of them.

Check it:

```bash
docker logs musi_lab_bridge 2>&1 | grep -c 'Advertising new channel'
```

A bridge that sees no simulation prints 2 (`/rosout` and `/parameter_events`).
A TurtleBot3 simulation gives 14; the count grows when another simulation is
started, because the log keeps earlier lines.

## 4. Start the viewer

```bash
docker run -d --name musi_lichtblick -p 127.0.0.1:8088:8080 \
    ghcr.io/lichtblick-suite/lichtblick:latest
```

Open:

```
http://localhost:8088/?ds=foxglove-websocket&ds.url=ws://localhost:8765
```

In the 3D panel set the display frame to `odom`, and switch on the robot model
(`/robot_description`), `/tf` and `/scan`. Then run `drive_test.py` in a second
container terminal and watch the robot move.

## 5. Stop

```bash
docker rm -f musi_lab_bridge musi_lichtblick
```

## Limits

- The bridge is tied to one instance of `nav2_workspace`. After `./stop.sh` and
  `./run.sh`, start the bridge again (step 3).
- Run one bridge at a time: port 8765 is fixed in the commands above.
- Verified on 2026-11-26 on Linux with Docker Engine, with the TurtleBot3
  simulation: 14 topics advertised and messages received through the bridge.
- Not verified: the ROSbot 2R and Ackermann simulations; Docker Desktop and
  WSL, where `/var/lib/docker` is inside a virtual machine and the `/dev/shm`
  mount may not resolve; the build command of step 1, which is copied from the
  history of an existing image and was not run again.

The instructor tooling in `tools/viewer/` is a different setup: an isolated
ROSbot 2R simulation with SLAM and Nav2, and a bridge for the real robot.
