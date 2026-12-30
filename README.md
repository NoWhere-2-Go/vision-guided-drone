# Vision-guided drone

ROS 2 nodes that detect a marker, track it and land on it, including on a moving target. PX4 v1.17 runs its real flight code in Gazebo Harmonic, with ROS 2 Jazzy, all inside Docker.

**Status:** the drone finds the marker and lands on it, fixed or moving. Landing on a pad moving at 0.5 m/s: 10 of 10 test landings within 4 cm of the centre. Results are in [Moving target](#moving-target).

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

Use two terminals. In each one, open a shell in the container:

```bash
docker compose exec sim bash
```

**Terminal 1: simulator**

```bash
start-sim.sh
```

Wait for `home set`. You are now at PX4's `pxh>` prompt.

**Terminal 2: everything else**

```bash
cd /ws
colcon build --symlink-install     # once, and after changing setup.py, package.xml, launch or config files
source install/setup.bash
ros2 launch vision_landing landing.launch.py
```

This starts the PX4-ROS bridge (`MicroXRCEAgent`), the camera bridge, `marker_node` and `landing_node`. The drone takes off, flies 2 m north and 1 m east, finds the marker, and lands on it. The launch ends when the drone is down. Run it again to fly again from wherever it landed.

Settings are in [config/landing.yaml](ros2_ws/src/vision_landing/config/landing.yaml). The mission ones can also be given on the command line:

```bash
ros2 launch vision_landing landing.launch.py mode:=track goto_north:=3 goto_east:=-1 goto_yaw_deg:=45
ros2 launch vision_landing landing.launch.py params_file:=/ws/my_landing.yaml   # your own copy
```

Add `agent:=false` if a `MicroXRCEAgent` is already running.

## Running the pieces separately

Instead of `landing.launch.py`, each part can be run in its own terminal. That's how the sections below use them.

**PX4-ROS bridge**

```bash
MicroXRCEAgent udp4 -p 8888
```

**The mission node, without vision**

```bash
cd /ws && source install/setup.bash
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

The mission logic, vision control (including moving targets), filter, detector, frame transforms and the parameter file have tests that need no simulator:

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

`ros2 launch vision_landing landing.launch.py` does all of this (see [Run](#run)). By hand, with the simulator, the agent and `ros2 launch vision_landing detect.launch.py` running:

```bash
ros2 run vision_landing landing_node --ros-args -p mode:=land -p use_sim_time:=true -p goto_north:=2 -p goto_east:=1
```

The drone takes off, flies to the goto point, looks for the marker, centres over it, comes down while staying centred, and touches down on it. `mode:=track` holds over the marker for `track_seconds` instead, then lands in place.

Always pass `use_sim_time:=true` in these modes (`landing.yaml` does). PX4's timestamps are not simulation time when they reach ROS (the DDS agent shifts them onto the real clock in jumps of seconds), so the node times everything on Gazebo's clock, which `camera.launch.py` bridges on `/clock`.

Every setting is a parameter: [config/landing.yaml](ros2_ws/src/vision_landing/config/landing.yaml) lists them all with their defaults. A few you are likely to change:

| Parameter            | Default    | Meaning                                                                        |
| -------------------- | ---------- | ------------------------------------------------------------------------------ |
| `mode`               | `waypoint` | `waypoint` (fly and land), `track` or `land` (`landing.yaml` sets `land`)      |
| `track_seconds`      | 30         | how long to hold over the marker in track mode                                 |
| `max_speed_xy`       | 1.5        | speed limit relative to the marker while steering to it, m/s                   |
| `descent_speed`      | 0.6        | fastest descent over the marker, m/s (slower near the ground)                  |
| `feed_forward`       | true       | move with the marker at its estimated velocity, as well as steering towards it |
| `filter.still_speed` | 0.2        | estimated marker speeds below this count as standing still, m/s                |

How it lands:

| State    | What it does                                                                                                                       |
| -------- | ---------------------------------------------------------------------------------------------------------------------------------- |
| search   | holds; if no marker for 15 s, climbs 2 m and looks again (up to 9 m), then lands in place                                          |
| approach | steers towards the marker by velocity, holding altitude                                                                            |
| descend  | comes down only while centred: within 8% of the height, between 10 and 40 cm                                                       |
| final    | below 0.8 m it commits: keeps coming down even after the camera loses the marker (about 0.4 m), steering to its predicted position |
| lost     | marker unseen for 1 s: keeps following its predicted position; if it's gone for 2 s more, climbs back up and searches              |

Touchdown is when it is still asking to descend but has come down less than 10 cm in the last second, close to the marker's height. It then disarms. This is judged from its positions: PX4's vertical speed estimate can take seconds to settle on the ground, and on a moving pad those seconds matter. If the final descent goes 4 s without a sighting and still isn't down, it hands over to PX4's land mode.

`/landing/state` publishes the current state.

### Scoring it against ground truth

```bash
python3 /tools/eval_landing.py out.csv 600      # while flying; reports when time is up
python3 /tools/plot_landing.py out.csv out.png  # paths from above, distance and height over time
```

It records where Gazebo says the drone really is, labelled with the controller's state, and reports per run: how well it held in track mode, how close it stayed while coming down, and how far from the marker centre it touched down. It follows the moving pad when there is one.

### Repeated runs

```bash
bash /tools/run_landings.sh 10                     # 10 landings on the fixed marker
SPEED=0.5 bash /tools/run_landings.sh 10           # on the moving pad (next section)
SPEED=0.5 TURN=6 bash /tools/run_landings.sh 5     # on the pad turning at 6 deg/s
```

Each run starts a fresh simulator, agent and detection (so stop yours first), flies to a random start point at a random heading, lands, and is scored. It takes about 1.5 minutes a run and prints the report at the end. Recordings and logs go to `/tmp/landings` (set `OUT` to change it; `SEED` repeats a set of start points).

## Moving target

[tools/moving_target.py](tools/moving_target.py) swaps the fixed marker for a 1.5 m pad with the marker on top and drives it around. With the simulator running:

```bash
python3 /tools/moving_target.py spawn                    # pad 3 m east of the drone (--north, --east to move it)
python3 /tools/moving_target.py drive --speed 0.5 --heading 90 --start-on search
```

`drive` moves the pad at `--speed` m/s on a compass `--heading`, turning at `--turn-rate` deg/s if given. `--start-on search` waits until the drone starts searching. The pad stops on `Ctrl+C`, or with `--stop-on done --stop-after 4`. Then land on it as usual, with `landing.launch.py` or `landing_node`. The fixed marker comes back when the simulator restarts.

How the drone keeps up:

- **Filter:** a constant-velocity Kalman filter ([estimator.py](ros2_ws/src/vision_landing/vision_landing/estimator.py)) estimates the marker's position and velocity. Each detection is timed by its camera image, so the filter allows for the camera and processing delay.
- **Feed-forward:** the drone flies at the marker's velocity plus a correction towards it. Without the velocity term it would trail a 0.5 m/s marker by about 0.6 m. That is outside the tolerance for coming down, so it would hardly descend.
- **Prediction:** when detections stop (a dropout, or the last 0.4 m where the camera is too close), it steers to where the filter predicts the marker is, for up to 3 s.
- **Still markers:** estimated speeds under 0.2 m/s count as zero. Small velocity errors would otherwise be extrapolated during the blind last part of a landing and carry the drone off a fixed marker.

### Results

Measured against Gazebo's true positions with `run_landings.sh`. Each run had a fresh simulator, and the pad set off in a random direction when the drone started searching.

| Target                | Runs | Within 20 cm | Touchdown distance from centre |
| --------------------- | ---- | ------------ | ------------------------------ |
| fixed                 | 10   | 10           | 0.1 to 3.3 cm                  |
| 0.5 m/s straight      | 10   | 10           | 0.8 to 3.8 cm                  |
| 1.0 m/s straight      | 5    | 5            | 0.8 to 3.8 cm                  |
| 1.5 m/s straight      | 5    | 5            | 0.7 to 3.1 cm                  |
| 0.5 m/s, turning 6°/s | 4    | 4            | 6.5 to 8.6 cm                  |

The fixed, 1.0 and 1.5 m/s rows ran on code from before the last touchdown fix. On a turning target the drone sits about 8 cm outside the turn, because the filter assumes straight-line motion.

![A landing on the pad moving at 0.5 m/s](docs/landing_moving.png)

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

| Problem                                                       | Fix                                                                                                                                                  |
| ------------------------------------------------------------- | ---------------------------------------------------------------------------------------------------------------------------------------------------- |
| `service "sim" is not running`                                | `docker compose up -d`                                                                                                                               |
| `Timed out waiting for Gazebo world`                          | Run `GZ_VERBOSE=3 start-sim.sh` and read the output above the error                                                                                  |
| Node stays on `Waiting for PX4 position...`                   | Check that both the simulator and the agent are running                                                                                              |
| `Mission failed: could not arm in offboard mode`              | Start the simulator first and wait for `home set`, then the agent, then the node                                                                     |
| Simulation feels very slow                                    | Check the real-time factor: `gz topic -e -t /stats -n 1` (look at `real_time_factor`; it should be near 1)                                           |
| PX4 says `Preflight Fail: Battery unhealthy`, `Arming denied` | PX4's simulated battery stopped publishing. It happened in 2 of about 70 runs, along with other PX4 background tasks stalling. Restart the simulator |

`start-sim.sh` shrinks the simulated camera to 640x480 at 20 Hz. The stock 1280x960 at 30 Hz slows the simulation to about 0.07x real time without a GPU. Override with `CAM_WIDTH`, `CAM_HEIGHT` and `CAM_RATE`.

`start-sim.sh` also turns off PX4's requirement for a ground station before arming. This is for the simulator only.

## Layout

```
compose.yaml            container definition
docker/                 image and startup scripts
ros2_ws/src/            ROS 2 packages
  vision_landing/       mission node, marker detection, filter, frame transforms
    config/             landing.yaml (all settings), camera_bridge.yaml
    launch/             landing.launch.py (everything), detect.launch.py, camera.launch.py
tools/                  simulator-side tools: the moving pad, repeated runs, scoring against
                        Gazebo's ground truth, plots and the demo recording
docs/                   plot used in this README
```
