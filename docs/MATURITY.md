# VirtualMoCap ROS 2 Maturity Matrix

This document defines engineering maturity across the ROS 2 VirtualMoCap arena, aligned with [REP-2004: Package Quality Categories](https://www.ros.org/reps/rep-2004.html).

## Maturity Levels

| Level | Meaning |
| :--- | :--- |
| **0 — Not implemented** | No established practice or capability yet. |
| **1 — Basic** | Works for the happy path with manual validation. |
| **2 — Defined** | Behaviour is documented, standardized, and objectively verifiable. |
| **3 — Mature** | Continuously verified through automated tests, benchmarks, and CI. |

## Dimensions

### 1. ROS 2 Integration & Interface Contracts
- **Level 1:** Camera blobs and triangulated 3D markers flow over ROS 2 topics.
- **Level 2:** Topics, `mocap_interfaces` contracts (`BlobArray`, `ArenaMetrics`), `CameraInfo`, `PointCloud2`, `/tf_static`, QoS profiles, and Lifecycle transitions are explicitly defined and identical across simulation and hardware.
- **Level 3:** Interface contracts and lifecycle transitions are verified by automated integration tests.

### 2. Simulation / Hardware Parity
- **Level 1:** Digital twin (CoppeliaSim) and Raspberry Pi nodes run independently.
- **Level 2:** `mocap_server`, `mocap_gui`, and downstream consumers operate identically regardless of whether `sim.launch.py` or `real_server.launch.py` provides camera streams, including individual camera lifecycle deactivation for stress-testing.
- **Level 3:** Replayable `rosbag2` regression datasets validate parity between virtual and physical captures.

### 3. Calibration & Reconstruction Accuracy
- **Level 1:** Extrinsic calibration, bundle adjustment, and reference update run manually.
- **Level 2:** Calibration workflows are exposed via typed ROS 2 services, persisted as YAML, broadcast via `/tf_static`, and evaluated continuously by `MetricsNode` against ground truth.
- **Level 3:** Automated benchmark suites track RMSE, MAE, recall, precision, and camera pose error across camera counts (2–5+).

### 4. Real-Time Performance & Reliability
- **Level 1:** Online triangulation operates at UGV-grade rates in Python.
- **Level 2:** Latency, effective FPS, and jitter are continuously measured under Cyclone DDS with `SensorDataQoS` and hybrid GPIO + Chrony/PTP synchronization.
- **Level 3:** Performance-critical nodes (`TriangulatorNode`, `mocap_camera`) are ported to `rclcpp` (C++) and validated for UAV-grade closed-loop control.

### 5. Testing & Code Quality (REP-2004 [4])
- **Level 1:** Manual execution in CoppeliaSim.
- **Level 2:** Automated unit tests (`pytest`) for core vision and metrics logic, plus `ament_flake8`, `ament_pep257`, and `ament_copyright` across all packages.
- **Level 3:** Full test and lint suite enforced in CI on every pull request.

### 6. Architecture & Reproducibility (REP-2004 [1, 3])
- **Level 1:** Local manual setup.
- **Level 2:** Reproducible Docker image (ROS 2 Jazzy + Cyclone DDS), modular `mocap_bringup` launch files, and strict separation between pure vision (`virtualmocap`), ROS 2 nodes, and decoupled Streamlit UI.
- **Level 3:** Clean-room Docker builds and end-to-end simulation benchmarks verified automatically.
