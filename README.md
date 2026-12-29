# Vision-guided drone

A ROS 2 node that will detect a marker, track it and land on it. PX4 v1.17 runs its real flight code in Gazebo Harmonic, with ROS 2 Jazzy, all inside Docker.

**Status:** the drone finds the marker, holds over it, and lands on it (10 of 10 test landings within 3 cm of the centre). Landing on a moving target is next.

## Requirements

- Docker with Compose (tested on an Apple silicon Mac with about 4 GB of memory given to Docker)
- About 10 GB of free disk space for the image

## Setup

From the project folder:

```bash
docker compose build     # slow the first time: compiles PX4 from source
docker compose up -d     # start the container in the background
```

## Run

Use three terminals. In each one, open a shell in the container:

```bash
docker compose exec sim bash
```

**Terminal 1: simulator**

```bash
start-sim.sh
```

Wait for `home set`. You are now at PX4's `pxh>` prompt.

**Terminal 2: bridge between PX4 and ROS 2**

```bash
MicroXRCEAgent udp4 -p 8888
```

**Terminal 3: the node**

```bash
cd /ws
colcon build --symlink-install
source install/setup.bash
ros2 run vision_landing landing_node
```

The node arms the drone, climbs to 5 m, flies 5 m north, lands, and exits (about 35 s). Each run starts from wherever the last one landed, so you can run it again straight away.

Change the mission with parameters:

```bash
ros2 run vision_landing landing_node --ros-args -p takeoff_altitude:=3.0 -p goto_north:=2.0 -p goto_east:=-4.0
```

| Parameter                 | Default  | Meaning                                           |
| ------------------------- | -------- | ------------------------------------------------- |
| `takeoff_altitude`        | 5.0      | metres above the start                            |
| `goto_north`, `goto_east` | 5.0, 0.0 | offset from the start, metres                     |
| `goto_yaw_deg`            | 0.0      | turn this much (degrees) at the goto point        |
| `hover_seconds`           | 2.0      | how long to stay at the goto point before landing |

When it sees the drone is on the ground it also disarms it. Without that, PX4's own landing detection can take minutes and then disarm the _next_ flight in the middle of its takeoff.

### Failsafe

If the node dies mid-flight, PX4 notices within about 2 s and flies the drone home and lands it. Try it with `Ctrl+C` while it is in the air.

### Manual flight

Without the node, type at the `pxh>` prompt in terminal 1:

```
commander takeoff
commander land
```

### Unit tests

The mission logic, vision control, filter, detector and frame transforms have tests that need no simulator:

```bash
cd /ws/src/vision_landing && python3 -m pytest test
```

## Camera

The simulated camera is a Gazebo topic. This bridges it into ROS 2 (run it after the simulator is up, in its own terminal):

```bash
ros2 launch vision_landing camera.launch.py
```

| ROS topic             | Type                                                                   |
| --------------------- | ---------------------------------------------------------------------- |
| `/camera/image_raw`   | `sensor_msgs/Image`, 640x480 `rgb8`, frame `camera_link`, reliable     |
| `/camera/camera_info` | `sensor_msgs/CameraInfo`, focal length about 270 px, centre (320, 240) |

The camera makes 20 frames per second of simulated time. Real time depends on simulation speed (about 16 per second at 0.8x). A Python subscriber that decodes every frame keeps up with about 10 per second, so process the newest frame and drop the rest.

To watch the feed, add `view:=true` and open http://localhost:6080/vnc.html. Start only one bridge: each extra one publishes duplicate frames.

The bridge's topic names are in `config/camera_bridge.yaml`; it is set up for the `aruco` world and the `x500_mono_cam_down` drone.

## Marker detection

With the simulator and agent running:

```bash
ros2 launch vision_landing detect.launch.py     # camera bridge + marker_node
```

`marker_node` looks for ArUco `DICT_4X4_50` id 0, 0.5 m wide (the marker in the `aruco` world). It publishes:

| Topic                  | Type           | Meaning                                                         |
| ---------------------- | -------------- | --------------------------------------------------------------- |
| `/marker/pose_camera`  | `PoseStamped`  | marker in the camera frame (x right, y down, z forward), metres |
| `/marker/position_ned` | `PointStamped` | marker in PX4's local NED frame (x north, y east, z down)       |
| `/marker/debug_image`  | `Image`        | annotated frame; only produced while something subscribes       |

Parameters: `marker_size` (0.5), `marker_id` (0), `dictionary` (`DICT_4X4_50`).

Accuracy, measured against Gazebo's own poses (see [tools/](tools/)):

| Camera height | Frames with marker found | Range error (spread)                  | Sideways error (spread) |
| ------------- | ------------------------ | ------------------------------------- | ----------------------- |
| up to 7 m     | about 100%               | 1 cm at 1 m, 6 cm at 5 m, 8 cm at 7 m | about 1 cm              |
| 7 to 8 m      | 93%                      | 12 cm                                 | 1 cm                    |
| 8 to 10 m     | 56%                      | 14 cm                                 | 1 cm                    |

Range is the weak direction: the further away, the fewer pixels the marker covers. At a given height, the world position also inherits PX4's own errors, mainly its heading (a few degrees off Gazebo's) and its height, which drifted by up to 28 cm in 20 s. With Gazebo's true attitude and position the marker lands within about 5 cm of where it really is, through headings from 18 to 178 degrees and tilts up to 23 degrees.

### Checking it against ground truth

```bash
python3 tools/record_marker.py out.csv 120          # in the container, with detection running
gz topic -e -t /world/aruco/dynamic_pose/info > gz.txt   # at the same time (use the system gz)
python3 tools/analyze_marker.py out.csv gz.txt --by-height    # or --decompose for a moving flight
```

`tools/` is not mounted in the container, so copy it in first: `docker compose cp tools sim:/`.

## Landing on the marker

With the simulator, the agent and `ros2 launch vision_landing detect.launch.py` running:

```bash
ros2 run vision_landing landing_node --ros-args -p mode:=land -p use_sim_time:=true -p goto_north:=2 -p goto_east:=1
```

The drone takes off, flies to the goto point, looks for the marker, centres over it, comes down while staying centred, and touches down on it. `mode:=track` holds over the marker for `track_seconds` instead, then lands in place.

Always pass `use_sim_time:=true` in these modes. PX4's timestamps are not simulation time when they reach ROS (the DDS agent shifts them onto the real clock in jumps of seconds), so the node times everything on Gazebo's clock, which `camera.launch.py` bridges on `/clock`.

| Parameter       | Default    | Meaning                                                       |
| --------------- | ---------- | ------------------------------------------------------------- |
| `mode`          | `waypoint` | `waypoint` (fly and land), `track` or `land`                  |
| `track_seconds` | 30         | how long to hold over the marker in track mode                |
| `max_speed_xy`  | 1.5        | horizontal speed limit while steering to the marker, m/s      |
| `descent_speed` | 0.6        | fastest descent over the marker, m/s (slower near the ground) |

How it lands:

| State    | What it does                                                                                     |
| -------- | ------------------------------------------------------------------------------------------------ |
| search   | holds; if no marker for 15 s, climbs 2 m and looks again (up to 9 m), then lands in place        |
| approach | steers towards the marker by velocity, holding altitude                                          |
| descend  | comes down only while centred: within 8% of the height, between 10 and 40 cm                     |
| final    | below 0.8 m the marker overfills the camera, so it goes straight down to the last known position |
| lost     | marker unseen for 1 s: holds; if it's gone for 2 s, climbs back up and searches                  |

Touchdown is when it is still asking to descend but has stopped moving, close to the marker's height. It then disarms.

`/landing/state` publishes the current state.

### Scoring it against ground truth

```bash
python3 tools/eval_landing.py out.csv 600      # while flying; reports when time is up
```

It records where Gazebo says the drone really is, labelled with the controller's state, and reports per run: how well it held in track mode, and how far from the marker centre it touched down.

## Gazebo window

The simulator runs without a window by default, which is faster. To see it, start it like this and open http://localhost:6080/vnc.html:

```bash
GUI=1 start-sim.sh
```

## Stop

- Simulator: type `shutdown` at the `pxh>` prompt
- Agent and node: `Ctrl+C`
- Container, from your computer: `docker compose down`

## Making changes

| You changed                                  | Then                                           |
| -------------------------------------------- | ---------------------------------------------- |
| Python code in `ros2_ws/src`                 | Restart the node                               |
| `setup.py`, `package.xml` or added a package | `colcon build --symlink-install` in `/ws`      |
| Anything in `docker/`                        | `docker compose build && docker compose up -d` |

## Editor imports

ROS packages are installed only in the container, so your editor can't resolve `rclpy` or `px4_msgs`. Copy their Python sources into `.ide/` (git-ignored); `.vscode/settings.json` already points VS Code at it:

```bash
mkdir -p .ide
docker compose exec -T sim bash -c 'tar -chf - --exclude="*.so" --exclude=__pycache__ \
  -C /opt/ros/jazzy/lib/python3.12/site-packages . \
  -C /opt/px4_ws/install/px4_msgs/lib/python3.12/site-packages px4_msgs' | tar -xf - -C .ide
```

These copies are only for the editor. Code still runs in the container.

## Troubleshooting

| Problem                                          | Fix                                                                                                        |
| ------------------------------------------------ | ---------------------------------------------------------------------------------------------------------- |
| `service "sim" is not running`                   | `docker compose up -d`                                                                                     |
| `Timed out waiting for Gazebo world`             | Run `GZ_VERBOSE=3 start-sim.sh` and read the output above the error                                        |
| Node stays on `Waiting for PX4 position...`      | Check that both the simulator and the agent are running                                                    |
| `Mission failed: could not arm in offboard mode` | Start the simulator first and wait for `home set`, then the agent, then the node                           |
| Simulation feels very slow                       | Check the real-time factor: `gz topic -e -t /stats -n 1` (look at `real_time_factor`; it should be near 1) |

`start-sim.sh` shrinks the simulated camera to 640x480 at 20 Hz. The stock 1280x960 at 30 Hz slows the simulation to about 0.07x real time without a GPU. Override with `CAM_WIDTH`, `CAM_HEIGHT` and `CAM_RATE`.

`start-sim.sh` also turns off PX4's requirement for a ground station before arming. This is for the simulator only.

## Layout

```
compose.yaml            container definition
docker/                 image and startup scripts
ros2_ws/src/            ROS 2 packages
  vision_landing/       mission node, marker detection, frame transforms
tools/                  scripts for checking detection against Gazebo's ground truth
```
