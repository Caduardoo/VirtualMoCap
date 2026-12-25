# Copyright 2026 Eduardo Carvalho
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

import math
import threading
import time

from builtin_interfaces.msg import Time
from geometry_msgs.msg import Pose
from geometry_msgs.msg import PoseArray
from mocap_coppeliasim.camera_utils import build_pointcloud2_bytes
from mocap_coppeliasim.camera_utils import coppeliasim_matrix_to_pose
from mocap_coppeliasim.camera_utils import pose_to_coppeliasim_matrix
from mocap_coppeliasim.camera_utils import ring_camera_pose
from mocap_coppeliasim.camera_utils import rotation_matrix_to_quaternion
from mocap_coppeliasim.qos import latched_qos
from mocap_coppeliasim.qos import sensor_qos
from mocap_coppeliasim.virtual_camera_node import VirtualCameraNode
import numpy as np
from rcl_interfaces.msg import SetParametersResult
import rclpy
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.lifecycle import Node as LifecycleNode
from rclpy.lifecycle import TransitionCallbackReturn
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import PointCloud2
from sensor_msgs.msg import PointField
from virtualmocap.integration.coppeliasim.camera import CoppeliaSim_Camera


def _make_pointcloud2(points_xyz, stamp, frame_id):
    msg = PointCloud2()
    msg.header.stamp = stamp
    msg.header.frame_id = frame_id
    msg.height = 1
    msg.width = len(points_xyz)
    msg.fields = [
        PointField(name='x', offset=0, datatype=PointField.FLOAT32, count=1),
        PointField(name='y', offset=4, datatype=PointField.FLOAT32, count=1),
        PointField(name='z', offset=8, datatype=PointField.FLOAT32, count=1),
    ]
    msg.is_bigendian = False
    msg.point_step = 12
    msg.row_step = 12 * msg.width
    msg.is_dense = True
    msg.data = build_pointcloud2_bytes(points_xyz)
    return msg


def _sim_time_to_msg(sim_time_s):
    sec = int(sim_time_s)
    nanosec = int(round((sim_time_s - sec) * 1e9))
    if nanosec >= 1_000_000_000:
        sec += 1
        nanosec -= 1_000_000_000
    return Time(sec=sec, nanosec=nanosec)


class CoppeliaSimBridgeNode(LifecycleNode):

    def __init__(self, camera_nodes):
        super().__init__('coppeliasim_bridge')
        self._camera_nodes = camera_nodes

        self.declare_parameter('host', 'localhost')
        self.declare_parameter('port', 23000)
        self.declare_parameter('fps', 30.0)
        self.declare_parameter('world_frame', 'mocap_world')
        self.declare_parameter('marker_names', ['Marker_0', 'Marker_1', 'Marker_2'])
        self.declare_parameter('vision_sensor_prefix', '/Camera_')
        self.declare_parameter('synthetic_mode', False)
        self.declare_parameter('synthetic_pattern', 'orbit')
        self.declare_parameter('scene_mode', 'capture')

        self._client = None
        self._sim = None
        self._marker_handles = []
        self._scene_models = {}
        self._wand_base_z = 0.5
        self._scene_mode = 'capture'
        self._scene_mode_dirty = False
        self._frame_seq = 0
        self._sim_time_s = 0.0
        self._lock = threading.Lock()
        self._step_cb_group = MutuallyExclusiveCallbackGroup()
        self._timer = None

        self._clock_pub = None
        self._gt_markers_pub = None
        self._gt_cameras_pub = None

        self.add_on_set_parameters_callback(self._on_parameters_changed)

    def on_configure(self, state):
        self._clock_pub = self.create_publisher(Clock, '/clock', sensor_qos(depth=1))
        self._gt_markers_pub = self.create_lifecycle_publisher(
            PointCloud2, '/mocap/ground_truth/markers', sensor_qos(depth=5)
        )
        self._gt_cameras_pub = self.create_publisher(
            PoseArray, '/mocap/ground_truth/camera_poses', latched_qos(depth=1)
        )

        synthetic = bool(self.get_parameter('synthetic_mode').value)
        if not synthetic:
            if not self._connect_coppeliasim():
                return TransitionCallbackReturn.FAILURE

        self._publish_ground_truth_cameras()
        return TransitionCallbackReturn.SUCCESS

    def on_activate(self, state):
        ret = super().on_activate(state)
        if ret != TransitionCallbackReturn.SUCCESS:
            return ret

        if self._sim is not None:
            if self._sim.getSimulationState() != self._sim.simulation_stopped:
                self._sim.stopSimulation()
                deadline = time.monotonic() + 3.0
                while (
                    self._sim.getSimulationState() != self._sim.simulation_stopped
                    and time.monotonic() < deadline
                ):
                    time.sleep(0.05)
            self._apply_scene_mode(self._scene_mode)
            self._sim.setStepping(True)
            self._sim.startSimulation()

        self._frame_seq = 0
        self._sim_time_s = 0.0
        fps = max(1.0, float(self.get_parameter('fps').value))
        self._timer = self.create_timer(
            1.0 / fps, self._step_callback, callback_group=self._step_cb_group
        )
        self._publish_ground_truth_cameras()
        self.get_logger().info(f'CoppeliaSim bridge active at {fps:.1f} Hz')
        return TransitionCallbackReturn.SUCCESS

    def on_deactivate(self, state):
        self._stop_timer()
        if self._sim is not None:
            try:
                self._sim.stopSimulation()
            except Exception as e:
                self.get_logger().warning(f'Failed to stop CoppeliaSim cleanly: {e}')
        return super().on_deactivate(state)

    def on_cleanup(self, state):
        self._stop_timer()
        self._sim = None
        self._client = None
        self._marker_handles = []
        self._destroy_publishers()
        return TransitionCallbackReturn.SUCCESS

    def on_shutdown(self, state):
        self._stop_timer()
        if self._sim is not None:
            try:
                self._sim.stopSimulation()
            except Exception:
                pass
        self._destroy_publishers()
        return TransitionCallbackReturn.SUCCESS

    def _connect_coppeliasim(self):
        try:
            from coppeliasim_zmqremoteapi_client import RemoteAPIClient
        except ImportError as e:
            self.get_logger().error(f'coppeliasim_zmqremoteapi_client unavailable: {e}')
            return False

        host = str(self.get_parameter('host').value)
        port = int(self.get_parameter('port').value)
        prefix = str(self.get_parameter('vision_sensor_prefix').value)
        marker_names = list(self.get_parameter('marker_names').value)

        try:
            self._client = RemoteAPIClient(host=host, port=port)
            self._sim = self._client.require('sim')
        except Exception as e:
            self.get_logger().error(f'Failed to connect to CoppeliaSim at {host}:{port}: {e}')
            return False

        for node in self._camera_nodes:
            sensor_path = f'{prefix}{node.camera_id}'
            try:
                handle = self._sim.getObject(sensor_path)
            except Exception:
                handle = self._create_vision_sensor(
                    node.camera_model, f'{prefix.lstrip("/")}{node.camera_id}'
                )
            node.camera_model.vision_sensor_handle = handle
            try:
                raw_mat = self._sim.getObjectMatrix(handle, -1)
                pose = coppeliasim_matrix_to_pose(raw_mat)
                node.camera_model.update_extrinsic(np.linalg.inv(pose))
            except Exception as e:
                self.get_logger().warning(f'Could not sync camera {node.camera_id} pose: {e}')

        self._marker_handles = []
        for name in marker_names:
            path = name if name.startswith('/') else f'/{name}'
            try:
                self._marker_handles.append(self._sim.getObject(path))
            except Exception:
                self.get_logger().warning(f'Ground-truth marker "{path}" not found in scene')

        self._prepare_legacy_scene()
        self._scene_mode = str(self.get_parameter('scene_mode').value)
        return True

    def _prepare_legacy_scene(self):
        try:
            capture_h = self._sim.getObject('/Capture')
            self._sim.setBoolProperty(capture_h, 'scriptDisabled', True)
        except Exception:
            pass

        self._scene_models = {}
        for mode, path in (
            ('capture', '/Quadcopter'),
            ('calibration', '/CalibrationWand'),
            ('reference', '/ReferenceWand'),
        ):
            try:
                handle = self._sim.getObject(path)
                self._scene_models[mode] = handle
                if mode == 'calibration':
                    prop = self._sim.getModelProperty(handle)
                    self._sim.setModelProperty(
                        handle, prop | self._sim.modelproperty_scripts_inactive
                    )
                    self._wand_base_z = float(self._sim.getObjectPosition(handle, -1)[2])
            except Exception:
                continue

    def _apply_scene_mode(self, mode):
        if self._sim is None or not self._scene_models:
            return
        for key, handle in self._scene_models.items():
            try:
                prop = self._sim.getModelProperty(handle)
                if key == mode:
                    prop &= ~self._sim.modelproperty_not_visible
                else:
                    prop |= self._sim.modelproperty_not_visible
                self._sim.setModelProperty(handle, prop)
            except Exception:
                continue
        self._scene_mode_dirty = False

    def _on_parameters_changed(self, params):
        for param in params:
            if param.name == 'scene_mode':
                self._scene_mode = str(param.value)
                self._scene_mode_dirty = True
        return SetParametersResult(successful=True)

    def _create_vision_sensor(self, camera, alias=None):
        options = 2 + 4
        int_params = [int(camera.resolution[0]), int(camera.resolution[1]), 0, 0]
        float_params = [
            0.01,
            10.0,
            float(camera.fov_radians),
            0.1,
            0.0,
            0.0,
            0.0,
            0.0,
            0.0,
            0.0,
            0.0,
        ]
        handle = self._sim.createVisionSensor(options, int_params, float_params)
        if alias:
            self._sim.setObjectAlias(handle, alias)
        self._sim.setObjectMatrix(handle, -1, pose_to_coppeliasim_matrix(camera.pose))
        return handle

    def _step_callback(self):
        if not self._lock.acquire(blocking=False):
            return
        try:
            if self._sim is not None:
                self._step_coppeliasim()
            else:
                self._step_synthetic()
        finally:
            self._lock.release()

    def _step_coppeliasim(self):
        if self._scene_mode_dirty:
            self._apply_scene_mode(self._scene_mode)

        if self._scene_mode == 'calibration' and 'calibration' in self._scene_models:
            wand_h = self._scene_models['calibration']
            t = self._sim_time_s
            x = 0.6 * math.cos(0.9 * t)
            y = 0.6 * math.sin(0.9 * t)
            z = self._wand_base_z + 0.3 * math.sin(0.7 * t)
            self._sim.setObjectPosition(wand_h, -1, [x, y, z])
            self._sim.setObjectOrientation(
                wand_h, -1, [0.3 * math.sin(0.5 * t), 0.3 * math.cos(0.4 * t), 0.5 * t]
            )

        self._sim.step()
        sim_time_s = float(self._sim.getSimulationTime())
        self._sim_time_s = sim_time_s
        self._clock_pub.publish(Clock(clock=_sim_time_to_msg(sim_time_s)))
        stamp = self.get_clock().now().to_msg()

        gt_points = []
        for handle in self._marker_handles:
            pos = self._sim.getObjectPosition(handle, -1)
            gt_points.append([float(pos[0]), float(pos[1]), float(pos[2])])

        world_frame = str(self.get_parameter('world_frame').value)
        self._gt_markers_pub.publish(_make_pointcloud2(gt_points, stamp, world_frame))

        seq = self._frame_seq
        for cam_node in self._camera_nodes:
            if not cam_node.is_active:
                continue
            image = cam_node.camera_model.get_image(self._sim.getVisionSensorImg)
            cam_node.process_image(image, seq, stamp)

        self._frame_seq += 1

    def _step_synthetic(self):
        fps = max(1.0, float(self.get_parameter('fps').value))
        self._sim_time_s += 1.0 / fps
        stamp = self.get_clock().now().to_msg()
        self._clock_pub.publish(Clock(clock=stamp))

        t = self._sim_time_s
        pattern = str(self.get_parameter('synthetic_pattern').value)
        if pattern == 'wand':
            center = np.array(
                [0.4 * math.sin(t), 0.4 * math.cos(0.7 * t), 0.8 + 0.2 * math.sin(t)]
            )
            direction = np.array([math.cos(0.5 * t), math.sin(0.5 * t), 0.2])
            direction /= np.linalg.norm(direction)
            gt_points = np.array(
                [center, center + 0.05 * direction, center + 0.15 * direction],
                dtype=np.float64,
            )
        elif pattern == 'reference':
            gt_points = np.array(
                [[0.0, 0.0, 0.0], [0.075, 0.0, 0.0], [0.0, 0.15, 0.0]],
                dtype=np.float64,
            )
        else:
            gt_points = np.array(
                [
                    [0.5 * math.cos(t), 0.5 * math.sin(t), 0.6],
                    [0.3 * math.cos(-1.3 * t), 0.4 * math.sin(-1.3 * t), 0.9],
                    [0.2 * math.sin(0.8 * t), 0.2 * math.cos(0.8 * t), 0.4],
                ],
                dtype=np.float64,
            )

        world_frame = str(self.get_parameter('world_frame').value)
        self._gt_markers_pub.publish(_make_pointcloud2(gt_points, stamp, world_frame))

        seq = self._frame_seq
        for cam_node in self._camera_nodes:
            if not cam_node.is_active:
                continue
            cam_node.process_synthetic_points(gt_points, seq, stamp)

        self._frame_seq += 1

    def _publish_ground_truth_cameras(self):
        if self._gt_cameras_pub is None:
            return
        msg = PoseArray()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = str(self.get_parameter('world_frame').value)
        for cam_node in self._camera_nodes:
            pose_mat = cam_node.camera_model.pose
            pose = Pose()
            pose.position.x = float(pose_mat[0, 3])
            pose.position.y = float(pose_mat[1, 3])
            pose.position.z = float(pose_mat[2, 3])
            qx, qy, qz, qw = rotation_matrix_to_quaternion(pose_mat[:3, :3])
            pose.orientation.x = qx
            pose.orientation.y = qy
            pose.orientation.z = qz
            pose.orientation.w = qw
            msg.poses.append(pose)
        self._gt_cameras_pub.publish(msg)

    def _stop_timer(self):
        if self._timer is not None:
            self._timer.cancel()
            self.destroy_timer(self._timer)
            self._timer = None

    def _destroy_publishers(self):
        for attr in ('_clock_pub', '_gt_markers_pub', '_gt_cameras_pub'):
            pub = getattr(self, attr)
            if pub is not None:
                self.destroy_publisher(pub)
                setattr(self, attr, None)


def _build_camera_nodes(n_cameras, resolution, fov_degrees, distortion_model, dist_coeffs, snr_db):
    nodes = []
    for cam_id in range(n_cameras):
        pose = ring_camera_pose(cam_id, n_cameras)
        camera = CoppeliaSim_Camera(
            resolution=tuple(resolution),
            fov_degrees=fov_degrees,
            pose=pose,
            distortion_model=distortion_model if distortion_model != 'none' else None,
            distortion_coefficients=np.asarray(dist_coeffs, dtype=np.float64),
            snr_dB=np.inf if snr_db <= 0.0 else snr_db,
        )
        nodes.append(VirtualCameraNode(cam_id, camera))
    return nodes


def main(args=None):
    rclpy.init(args=args)
    bootstrap = rclpy.create_node('coppeliasim_bridge_bootstrap')
    bootstrap.declare_parameter('n_cameras', 4)
    bootstrap.declare_parameter('resolution', [1080, 1080])
    bootstrap.declare_parameter('fov_degrees', 60.0)
    bootstrap.declare_parameter('distortion_model', 'none')
    bootstrap.declare_parameter('distortion_coefficients', [0.0, 0.0, 0.0, 0.0])
    bootstrap.declare_parameter('snr_db', 0.0)
    bootstrap.declare_parameter('auto_configure', False)
    bootstrap.declare_parameter('auto_activate', False)

    n_cameras = int(bootstrap.get_parameter('n_cameras').value)
    resolution = list(bootstrap.get_parameter('resolution').value)
    fov_degrees = float(bootstrap.get_parameter('fov_degrees').value)
    distortion_model = str(bootstrap.get_parameter('distortion_model').value)
    dist_coeffs = list(bootstrap.get_parameter('distortion_coefficients').value)
    snr_db = float(bootstrap.get_parameter('snr_db').value)
    auto_configure = bool(bootstrap.get_parameter('auto_configure').value)
    auto_activate = bool(bootstrap.get_parameter('auto_activate').value)
    bootstrap.destroy_node()

    camera_nodes = _build_camera_nodes(
        n_cameras, resolution, fov_degrees, distortion_model, dist_coeffs, snr_db
    )
    bridge_node = CoppeliaSimBridgeNode(camera_nodes)

    executor = MultiThreadedExecutor(num_threads=max(4, n_cameras + 2))
    executor.add_node(bridge_node)
    for node in camera_nodes:
        executor.add_node(node)

    if auto_configure or auto_activate:
        for node in (*camera_nodes, bridge_node):
            if node.trigger_configure() == TransitionCallbackReturn.SUCCESS and auto_activate:
                node.trigger_activate()

    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        bridge_node.destroy_node()
        for node in camera_nodes:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
