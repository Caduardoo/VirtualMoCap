# VirtualMoCap ROS 2 Workspace (Jazzy)

Modular ROS 2 Jazzy architecture for the VirtualMoCap optical tracking digital twin.

## Packages

- `mocap_interfaces` (`ament_cmake`) — Message and service definitions (`Blob`, `BlobArray`, `ArenaMetrics`, calibration and metrics export services).
- `mocap_coppeliasim` (`ament_python`) — Single synchronous ZMQ Remote API bridge dispatching frames to `N` independent `VirtualCameraNode` lifecycle nodes, plus `/clock` and ground-truth topics.
- `mocap_server` (`ament_python`) — Headless `CalibrationNode`, `TriangulatorNode`, and `MetricsNode` lifecycle nodes.
- `mocap_gui` (`ament_python`) — Decoupled Streamlit operational panel acting purely as a ROS 2 client.
- `mocap_bringup` (`ament_python`) — Launch files (`sim.launch.py`, `gui.launch.py`, `foxglove.launch.py`) and configuration presets (`sim_arena.yaml`, `arena.rviz`).

## Quick Start

### Digital Twin (CoppeliaSim)

```bash
ros2 launch mocap_bringup sim.launch.py n_cameras:=4
```

Headless synthetic mode (no CoppeliaSim required):

```bash
ros2 launch mocap_bringup sim.launch.py n_cameras:=4 synthetic_mode:=true
```

### Operational Panel (Streamlit)

```bash
ros2 launch mocap_bringup gui.launch.py
```

### Live Inspection (Foxglove Bridge / RViz2)

```bash
ros2 launch mocap_bringup foxglove.launch.py
```

```bash
rviz2 -d "$(ros2 pkg prefix mocap_bringup)/share/mocap_bringup/config/arena.rviz"
```

### Camera Dropout Stress-Test

Deactivate or reactivate any individual camera node at runtime:

```bash
ros2 lifecycle set /cam_3 deactivate
ros2 lifecycle set /cam_3 activate
```

### Export Benchmark Metrics

```bash
ros2 service call /mocap/metrics/export mocap_interfaces/srv/ExportMetrics \
  "{output_dir: '/tmp/mocap_metrics', prefix: 'run_4cams'}"
```
