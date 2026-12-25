# Docker Environment

ROS 2 Jazzy environment with Cyclone DDS for building, running, and testing the VirtualMoCap ROS 2 arena.

## Build

From the repository root:

```bash
docker build -f docker/Dockerfile -t virtualmocap-ros2:jazzy .
```

## Run

### Linux

Use `--network host` so the container can communicate with a local CoppeliaSim ZMQ Remote API server (`localhost:23000`), RViz2, and Raspberry Pi nodes on the same Ethernet LAN:

```bash
docker run -it --rm --network host virtualmocap-ros2:jazzy
```

### Windows (Docker Desktop + WSL 2)

Publish ports `8501` (Streamlit) and `8765` (Foxglove Bridge), name the container for easy CLI access, and connect to CoppeliaSim running natively on Windows via `host.docker.internal`:

```powershell
docker run -it --rm --name virtualmocap -p 8501:8501 -p 8765:8765 --add-host=host.docker.internal:host-gateway virtualmocap-ros2:jazzy
```

Inside the container, pass `host:=host.docker.internal`:

```bash
ros2 launch mocap_bringup sim.launch.py host:=host.docker.internal
```

To open additional ROS 2 CLI terminals from Windows PowerShell (`ros2 topic list`, `ros2 topic echo`, `ros2 lifecycle set`, etc.):

```powershell
docker exec -it virtualmocap /entrypoint.sh bash
```

### Live Inspection with Foxglove Studio

Start the Foxglove Bridge inside the container:

```bash
ros2 launch mocap_bringup foxglove.launch.py
```

Connect Foxglove Studio (Desktop or Web) to `ws://localhost:8765` to inspect 3D markers (`/mocap/markers`, `/mocap/ground_truth/markers`), camera frames (`/tf_static`), debug camera feeds, and `/mocap/metrics` plots.

### Live Inspection with RViz2

On Linux (`--network host` with X11) or Windows with an X Server (e.g., VcXsrv with `-e DISPLAY=host.docker.internal:0.0`) or WSLg (`-v /tmp/.X11-unix:/tmp/.X11-unix -v /mnt/wslg:/mnt/wslg -e DISPLAY=:0`):

```bash
rviz2 -d "$(ros2 pkg prefix mocap_bringup)/share/mocap_bringup/config/arena.rviz"
```

### Launch Digital Twin + Server + Metrics

```bash
ros2 launch mocap_bringup sim.launch.py
```

### Launch Streamlit Operational Panel

```bash
ros2 launch mocap_bringup gui.launch.py
```

Open `http://localhost:8501` in your browser.

### Offline Record and Replay (`rosbag2`)

```bash
ros2 bag record /cam_0/blobs /cam_1/blobs /cam_2/blobs /cam_3/blobs \
  /cam_0/camera_info /cam_1/camera_info /cam_2/camera_info /cam_3/camera_info \
  /mocap/ground_truth/markers /tf_static
```

```bash
ros2 bag play <bag_dir>
```

### Build and Lint Inside Container

```bash
colcon build --symlink-install
colcon test
colcon test-result --verbose
```
