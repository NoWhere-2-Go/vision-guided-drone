# Vision-guided drone

A ROS 2 node that will detect a marker, track it and land on it. PX4 v1.17 runs its real flight code in Gazebo Harmonic, with ROS 2 Jazzy, all inside Docker.

**Status:** the node reads the drone's altitude from PX4. Vision and landing are not built yet; see [PLAN.md](PLAN.md).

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

It prints the altitude once a second.

## Try a flight

At the `pxh>` prompt in terminal 1:

```
commander takeoff
commander land
```

The altitude in terminal 3 rises and falls with the drone.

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

| You changed | Then |
|---|---|
| Python code in `ros2_ws/src` | Restart the node |
| `setup.py`, `package.xml` or added a package | `colcon build --symlink-install` in `/ws` |
| Anything in `docker/` | `docker compose build && docker compose up -d` |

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

| Problem | Fix |
|---|---|
| `service "sim" is not running` | `docker compose up -d` |
| `Timed out waiting for Gazebo world` | Run `GZ_VERBOSE=3 start-sim.sh` and read the output above the error |
| Node stays on `Waiting for PX4 position...` | Check that both the simulator and the agent are running |

`start-sim.sh` also turns off PX4's requirement for a ground station before arming. This is for the simulator only.

## Layout

```
compose.yaml            container definition
docker/                 image and startup scripts
ros2_ws/src/            ROS 2 packages
  vision_landing/       the landing node
PLAN.md                 checkpoints
```
