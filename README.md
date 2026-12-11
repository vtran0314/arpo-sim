# arpo-sim

A Dockerised ROS 2 Lyrical Luth + Gazebo Jetty environment for swarm drone simulation using [FastSwarmSim](https://github.com/shupx/FastSwarmSim). The simulation is modelled inside Gillette Stadium with a ground-based lidar and RGB camera sensor station.

| Component | Version |
|---|---|
| Base image | `osrf/ros:lyrical-desktop` (Ubuntu 26.04) |
| ROS 2 | Lyrical Luth |
| Gazebo | Jetty (via `ros-lyrical-ros-gz`) |

---

## Prerequisites

| Requirement | Notes |
|---|---|
| Docker + Docker Compose | v2.x recommended |
| NVIDIA GPU + drivers | Linux only — the container uses the NVIDIA runtime for Gazebo rendering |
| X11 display server | Linux: native. Windows: WSL2 + WSLg (see `docker-installation-guide-windows.docx`). macOS: XQuartz |

---

## First-time setup

The first `docker compose up` automatically clones FastSwarmSim, installs all ROS dependencies via `rosdep`, and builds the full workspace with `colcon`. **This takes several minutes.**

The container's `.bashrc` automatically sources ROS and the workspace on every new shell — no manual sourcing needed. However, if you rebuild packages with `colcon build` inside an existing shell session, re-source to pick up the changes:

```bash
source ~/ws/install/setup.bash
```

---

## Linux

### 1. Allow GUI passthrough

```bash
xhost +local:docker
```

> **Note:** This grants X11 access to the local Docker user. Your host user must be in the `docker` group. Check with:
> ```bash
> groups $USER
> ```
> If `docker` is not listed, add yourself and re-login:
> ```bash
> sudo usermod -aG docker $USER
> ```

### 2. Build and start the container

First run — build the image before starting:

```bash
docker compose build
docker compose up -d
```

Subsequent starts (image already built):

```bash
docker compose up -d
```

### 3. Launch the simulation

Open a shell into the container:

```bash
docker compose exec sim bash
```

Start Gazebo, the ROS 2 bridges, FastSwarmSim, pathing nodes, and keyboard control with a single command:

```bash
ros2 launch uav_swarm auto_drone.launch.py num_uavs:=1
```

Replace `num_uavs:=1` with however many drones you want. Drones spawn 3 m apart along the X axis. A keyboard control window opens automatically in a separate `xterm`.

| Key | Action |
|---|---|
| `T` | Arm |
| `O` | Switch to OFFBOARD mode |
| `W` / `S` | Pitch forward / back |
| `A` / `D` | Roll left / right |
| `Q` / `E` | Yaw left / right |

---

## Windows (WSL2 + WSLg)

See `docker-installation-guide-windows.docx` for the full setup guide.

Once WSL2 is configured, use the Windows compose file:

```bash
docker compose -f docker-compose-window.yml build
docker compose -f docker-compose-window.yml up -d
docker compose -f docker-compose-window.yml exec sim bash
```

Then follow step 3 above inside the container.

To stop:

```bash
docker compose -f docker-compose-window.yml stop
```

---

## macOS

1. Install [XQuartz](https://www.xquartz.org/), open **Settings > Security**, enable **Allow connections from network clients**, then log out and back in.
2. In Docker Desktop (4.34+), enable host networking under **Settings > Resources > Network**.
3. Allow display access and start the container:

```bash
xhost + 127.0.0.1
docker compose -f docker-compose-mac.yml build
docker compose -f docker-compose-mac.yml up -d
docker compose -f docker-compose-mac.yml exec sim bash
```

Then follow step 3 above inside the container. There is no GPU passthrough on macOS — Gazebo renders in software (`LIBGL_ALWAYS_SOFTWARE=1`) and will be slower than on Linux.

To stop:

```bash
docker compose -f docker-compose-mac.yml stop
```

---

## Stopping the simulation

```bash
docker compose stop
```

> **Important:** Use `stop`, not `down`. `docker compose down` removes the container — the next start re-runs the full setup (clone, rosdep, colcon build) which takes several minutes. `stop` preserves the container so you can resume instantly with `docker compose start`.

---

## Available sensors

Both sensors spawn automatically at the ground station alongside the simulation.

| Sensor | ROS 2 topic | Message type | Notes |
|---|---|---|---|
| 3D LiDAR | `/lidar/scan/points` | `sensor_msgs/msg/PointCloud2` | 16-channel, 10 Hz, FOV 0°–30° vertical |
| RGB Camera | `/camera/image` | `sensor_msgs/msg/Image` | 1280×720, 30 Hz, 60° horizontal FOV |
| Camera info | `/camera/camera_info` | `sensor_msgs/msg/CameraInfo` | Intrinsics for `/camera/image` |

TF frames published: `world → lidar_3d_v2/link/lidar`, `world → ground_camera/link/camera`, `world → map`.

---

## Repository structure

Inside the package folder "src/", arpo, the sensor array package is separated from the Drone packages.
FastSwarmSim is the drone behavior and modeling package. UAV Interface contains the communication data structures that interface between the drones and the controller. UAV Swarm is the package that contains the uav logic.

```
.
├── Dockerfile                               # ROS 2 Lyrical + Gazebo Jetty image
├── docker-compose.yml                       # Linux (NVIDIA GPU)
├── docker-compose-window.yml                # Windows WSL2 + WSLg
├── docker-compose-mac.yml                   # macOS (XQuartz, software rendering)
├── entrypoint.sh                            # First-time setup: clone FSS, rosdep, colcon build
├── docker-installation-guide-windows.docx
└── ws/
    └── src/
        ├── FastSwarmSim/                    # 3rd party — auto-cloned by entrypoint
        ├── uav_interface/                   # C++ service definitions (SetPathMode.srv)
        ├── uav_swarm/                       # Autonomous square-path node + keyboard interface
        └── arpo/ 
            ├── arpo_description/            # Gazebo model SDFs + meshes (drone, stadium, lidar, camera)
            ├── arpo_gazebo/                 # World SDF + Gazebo launch (spawns N drones, lidar, camera)
            ├── arpo_bringup/                # Top-level launch
            ├── arpo_gz_bridge/              # C++ pose bridge + sensor bridge (lidar, camera)
            └── arpo_mission/                # Waypoint/mission control
```
