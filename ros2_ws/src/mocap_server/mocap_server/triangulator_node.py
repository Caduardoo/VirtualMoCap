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

import threading
import time

from mocap_interfaces.msg import BlobArray
from mocap_server.calibration_io import camera_from_camera_info
from mocap_server.calibration_io import transform_to_pose_matrix
from mocap_server.pointcloud_utils import create_pointcloud2
from mocap_server.qos import latched_qos
from mocap_server.qos import sensor_qos
import numpy as np
from rcl_interfaces.msg import SetParametersResult
import rclpy
from rclpy.lifecycle import Node as LifecycleNode
from rclpy.lifecycle import TransitionCallbackReturn
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo
from sensor_msgs.msg import PointCloud2
from tf2_ros import Buffer
from tf2_ros import TransformListener
from virtualmocap.vision.multiple_view import MultipleView
from virtualmocap.vision.triangulator import Triangulator


class TriangulatorNode(LifecycleNode):

    def __init__(self):
        super().__init__('triangulator_node')
        self.declare_parameter('camera_ids', [0, 1, 2, 3])
        self.declare_parameter('world_frame', 'mocap_world')
        self.declare_parameter('expected_markers', 0)
        self.declare_parameter('max_head', 2)
        self.declare_parameter('max_hold', 4)
        self.declare_parameter('reprojection_tol', 2.0)
        self.declare_parameter('collinearity_tol', 0.005)
        self.declare_parameter('min_views', 2)
        self.declare_parameter('camera_timeout_s', 1.0)
        self.declare_parameter('max_queue_size', 30)

        self._lock = threading.Lock()
        self._active = False
        self._camera_ids = []
        self._cameras = {}
        self._ordered_ids = []
        self._last_seen = {}
        self._multiple_view = None
        self._triangulator = None

        self._tf_buffer = None
        self._tf_listener = None
        self._tf_timer = None
        self._subs = []
        self._markers_pub = None

        self._expected_markers = 0
        self._max_head = 2
        self._max_hold = 4
        self._reprojection_tol = 2.0
        self._collinearity_tol = 0.005
        self._min_views = 2
        self._camera_timeout_s = 1.0
        self._max_queue_size = 30

        self.add_on_set_parameters_callback(self._on_parameters_changed)

    def on_configure(self, state):
        self._sync_parameters()
        self._camera_ids = [int(i) for i in self.get_parameter('camera_ids').value]
        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)
        self._markers_pub = self.create_lifecycle_publisher(
            PointCloud2, '/mocap/markers', sensor_qos(depth=5)
        )

        for cam_id in self._camera_ids:
            self._subs.append(
                self.create_subscription(
                    CameraInfo,
                    f'/cam_{cam_id}/camera_info',
                    lambda msg, cid=cam_id: self._camera_info_cb(msg, cid),
                    latched_qos(depth=1),
                )
            )
            self._subs.append(
                self.create_subscription(
                    BlobArray,
                    f'/cam_{cam_id}/blobs',
                    lambda msg, cid=cam_id: self._blob_cb(msg, cid),
                    sensor_qos(depth=5),
                )
            )

        self._tf_timer = self.create_timer(1.0, self._refresh_extrinsics_from_tf)
        return TransitionCallbackReturn.SUCCESS

    def on_activate(self, state):
        ret = super().on_activate(state)
        if ret != TransitionCallbackReturn.SUCCESS:
            return ret
        self._refresh_extrinsics_from_tf()
        with self._lock:
            if self._triangulator is not None:
                self._triangulator.reset()
            self._active = True
        return TransitionCallbackReturn.SUCCESS

    def on_deactivate(self, state):
        with self._lock:
            self._active = False
        return super().on_deactivate(state)

    def on_cleanup(self, state):
        with self._lock:
            self._active = False
        self._destroy_ros_entities()
        return TransitionCallbackReturn.SUCCESS

    def on_shutdown(self, state):
        with self._lock:
            self._active = False
        self._destroy_ros_entities()
        return TransitionCallbackReturn.SUCCESS

    def _camera_info_cb(self, msg, cam_id):
        with self._lock:
            existing_ext = (
                self._cameras[cam_id].extrinsic_matrix if cam_id in self._cameras else None
            )
            self._cameras[cam_id] = camera_from_camera_info(msg, extrinsic_matrix=existing_ext)
            self._rebuild_pipeline()
        self._refresh_extrinsics_from_tf()

    def _refresh_extrinsics_from_tf(self):
        if self._tf_buffer is None:
            return
        world_frame = str(self.get_parameter('world_frame').value)
        updated = False
        with self._lock:
            for cam_id, cam in self._cameras.items():
                child_frame = f'cam_{cam_id}_optical_frame'
                try:
                    tf_msg = self._tf_buffer.lookup_transform(world_frame, child_frame, Time())
                except Exception:
                    continue
                pose = transform_to_pose_matrix(tf_msg.transform)
                new_ext = np.linalg.inv(pose)
                if not np.allclose(cam.extrinsic_matrix, new_ext, atol=1e-6):
                    cam.update_extrinsic(new_ext)
                    updated = True
            if updated:
                self._rebuild_pipeline()

    def _rebuild_pipeline(self):
        self._ordered_ids = sorted(self._cameras.keys())
        if len(self._ordered_ids) < 2:
            self._multiple_view = None
            self._triangulator = None
            return
        models = [self._cameras[cid] for cid in self._ordered_ids]
        self._multiple_view = MultipleView(models)
        self._triangulator = Triangulator(
            self._multiple_view,
            log_blobs=False,
            max_queue_size=self._max_queue_size,
        )

    def _blob_cb(self, msg, cam_id):
        now_mono = time.monotonic()
        with self._lock:
            if not self._active or self._triangulator is None or cam_id not in self._cameras:
                return

            self._last_seen[cam_id] = now_mono
            active_count = sum(
                1 for ts in self._last_seen.values() if (now_mono - ts) <= self._camera_timeout_s
            )
            if active_count < 2:
                return

            cam_idx = self._ordered_ids.index(cam_id)
            if msg.blobs:
                raw = np.array([[b.x_px, b.y_px] for b in msg.blobs], dtype=np.float32)
                undistorted = self._cameras[cam_id].undistort_points(raw)
            else:
                undistorted = np.empty((0, 2), dtype=np.float32)

            frame_seq = int(msg.frame_seq)
            if self._expected_markers > 0:
                if len(undistorted) != self._expected_markers:
                    return
                triangulated = self._triangulator.stereo_triangulation_pipeline(
                    cam_idx, frame_seq, undistorted
                )
            else:
                effective_hold = min(self._max_hold, active_count)
                effective_head = min(self._max_head, active_count)
                effective_min_views = min(self._min_views, active_count)
                triangulated = self._triangulator.multivision_triangulation_pipeline(
                    reference=cam_idx,
                    frame_idx=frame_seq,
                    blobs_reference=undistorted,
                    max_head=effective_head,
                    max_hold=effective_hold,
                    reprojection_tol=self._reprojection_tol,
                    collinearity_tol=self._collinearity_tol,
                    min_views=effective_min_views,
                )

            if triangulated is None or np.isnan(triangulated).any():
                return

            points_xyz = triangulated.T.tolist()
            world_frame = str(self.get_parameter('world_frame').value)
            cloud_msg = create_pointcloud2(points_xyz, msg.header.stamp, world_frame)
            self._markers_pub.publish(cloud_msg)

    def _sync_parameters(self):
        self._expected_markers = int(self.get_parameter('expected_markers').value)
        self._max_head = max(1, int(self.get_parameter('max_head').value))
        self._max_hold = max(2, int(self.get_parameter('max_hold').value))
        self._reprojection_tol = float(self.get_parameter('reprojection_tol').value)
        self._collinearity_tol = float(self.get_parameter('collinearity_tol').value)
        self._min_views = max(2, int(self.get_parameter('min_views').value))
        self._camera_timeout_s = max(0.1, float(self.get_parameter('camera_timeout_s').value))
        self._max_queue_size = max(2, int(self.get_parameter('max_queue_size').value))

    def _on_parameters_changed(self, params):
        for param in params:
            if param.name == 'expected_markers':
                self._expected_markers = max(0, int(param.value))
            elif param.name == 'max_head':
                self._max_head = max(1, int(param.value))
            elif param.name == 'max_hold':
                self._max_hold = max(2, int(param.value))
            elif param.name == 'reprojection_tol':
                self._reprojection_tol = float(param.value)
            elif param.name == 'collinearity_tol':
                self._collinearity_tol = float(param.value)
            elif param.name == 'min_views':
                self._min_views = max(2, int(param.value))
            elif param.name == 'camera_timeout_s':
                self._camera_timeout_s = max(0.1, float(param.value))
            elif param.name == 'max_queue_size':
                self._max_queue_size = max(2, int(param.value))
                if self._triangulator is not None:
                    self._triangulator.max_queue_size = self._max_queue_size
        return SetParametersResult(successful=True)

    def _destroy_ros_entities(self):
        if self._tf_timer is not None:
            self._tf_timer.cancel()
            self.destroy_timer(self._tf_timer)
            self._tf_timer = None
        for sub in self._subs:
            self.destroy_subscription(sub)
        self._subs.clear()
        if self._markers_pub is not None:
            self.destroy_publisher(self._markers_pub)
            self._markers_pub = None


def main(args=None):
    rclpy.init(args=args)
    node = TriangulatorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
