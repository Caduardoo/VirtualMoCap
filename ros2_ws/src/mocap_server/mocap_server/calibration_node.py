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
from mocap_interfaces.srv import CalibrationFile
from mocap_interfaces.srv import CollectCalibration
from mocap_interfaces.srv import RunBundleAdjustment
from mocap_interfaces.srv import RunExtrinsicCalibration
from mocap_interfaces.srv import UpdateReference
from mocap_server.calibration_io import camera_from_camera_info
from mocap_server.calibration_io import load_calibration_yaml
from mocap_server.calibration_io import pose_matrix_to_transform_stamped
from mocap_server.calibration_io import save_calibration_yaml
from mocap_server.qos import latched_qos
from mocap_server.qos import sensor_qos
import numpy as np
import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.lifecycle import Node as LifecycleNode
from rclpy.lifecycle import TransitionCallbackReturn
from sensor_msgs.msg import CameraInfo
from tf2_msgs.msg import TFMessage
from virtualmocap.vision.multiple_view import MultipleView
from virtualmocap.vision.triangulator import Triangulator


class CalibrationNode(LifecycleNode):

    def __init__(self):
        super().__init__('calibration_node')
        self.declare_parameter('camera_ids', [0, 1, 2, 3])
        self.declare_parameter('world_frame', 'mocap_world')
        self.declare_parameter('calibration_file', '')

        self._cb_group = ReentrantCallbackGroup()
        self._lock = threading.Lock()
        self._camera_ids = []
        self._cameras = {}
        self._multiple_view = None
        self._triangulator = None
        self._collected_blobs = None
        self._collecting = False
        self._expected_markers = 3

        self._tf_pub = None
        self._subs = []
        self._calib_services = []

    def on_configure(self, state):
        self._camera_ids = [int(i) for i in self.get_parameter('camera_ids').value]
        self._tf_pub = self.create_publisher(TFMessage, '/tf_static', latched_qos(depth=1))

        for cam_id in self._camera_ids:
            self._subs.append(
                self.create_subscription(
                    CameraInfo,
                    f'/cam_{cam_id}/camera_info',
                    lambda msg, cid=cam_id: self._camera_info_cb(msg, cid),
                    latched_qos(depth=1),
                    callback_group=self._cb_group,
                )
            )
            self._subs.append(
                self.create_subscription(
                    BlobArray,
                    f'/cam_{cam_id}/blobs',
                    lambda msg, cid=cam_id: self._blob_cb(msg, cid),
                    sensor_qos(depth=10),
                    callback_group=self._cb_group,
                )
            )

        self._calib_services = [
            self.create_service(
                CollectCalibration,
                '/mocap/calibration/collect_wand',
                self._collect_cb,
                callback_group=self._cb_group,
            ),
            self.create_service(
                RunExtrinsicCalibration,
                '/mocap/calibration/run_extrinsic',
                self._run_extrinsic_cb,
                callback_group=self._cb_group,
            ),
            self.create_service(
                RunBundleAdjustment,
                '/mocap/calibration/run_bundle_adjustment',
                self._run_ba_cb,
                callback_group=self._cb_group,
            ),
            self.create_service(
                UpdateReference,
                '/mocap/calibration/update_reference',
                self._update_ref_cb,
                callback_group=self._cb_group,
            ),
            self.create_service(
                CalibrationFile,
                '/mocap/calibration/save',
                self._save_cb,
                callback_group=self._cb_group,
            ),
            self.create_service(
                CalibrationFile,
                '/mocap/calibration/load',
                self._load_cb,
                callback_group=self._cb_group,
            ),
        ]

        calib_file = str(self.get_parameter('calibration_file').value)
        if calib_file:
            try:
                _, loaded = load_calibration_yaml(calib_file)
                with self._lock:
                    self._cameras.update(loaded)
                    self._rebuild_multiple_view()
                self._broadcast_camera_tfs()
                self.get_logger().info(f'Loaded initial calibration from {calib_file}')
            except Exception as e:
                self.get_logger().warning(f'Could not load initial calibration: {e}')

        return TransitionCallbackReturn.SUCCESS

    def on_activate(self, state):
        ret = super().on_activate(state)
        if ret != TransitionCallbackReturn.SUCCESS:
            return ret
        self._broadcast_camera_tfs()
        return TransitionCallbackReturn.SUCCESS

    def on_deactivate(self, state):
        with self._lock:
            self._collecting = False
        return super().on_deactivate(state)

    def on_cleanup(self, state):
        self._destroy_ros_entities()
        return TransitionCallbackReturn.SUCCESS

    def on_shutdown(self, state):
        self._destroy_ros_entities()
        return TransitionCallbackReturn.SUCCESS

    def _camera_info_cb(self, msg, cam_id):
        with self._lock:
            existing_ext = (
                self._cameras[cam_id].extrinsic_matrix if cam_id in self._cameras else None
            )
            self._cameras[cam_id] = camera_from_camera_info(msg, extrinsic_matrix=existing_ext)
            if len(self._cameras) >= 2 and self._multiple_view is None:
                self._rebuild_multiple_view()

    def _blob_cb(self, msg, cam_id):
        with self._lock:
            if not self._collecting or self._triangulator is None:
                return
            if cam_id not in self._cameras:
                return
            if self._expected_markers > 0 and len(msg.blobs) != self._expected_markers:
                return
            if not msg.blobs:
                return

            ordered_ids = sorted(self._cameras.keys())
            if cam_id not in ordered_ids:
                return
            cam_idx = ordered_ids.index(cam_id)
            raw = np.array([[b.x_px, b.y_px] for b in msg.blobs], dtype=np.float32)
            undistorted = self._cameras[cam_id].undistort_points(raw)
            self._triangulator.save(cam_idx, int(msg.frame_seq), undistorted)

    def _collect_cb(self, request, response):
        with self._lock:
            if len(self._cameras) < 2:
                response.success = False
                response.frames_collected = 0
                response.message = 'Need CameraInfo from at least 2 cameras'
                return response
            self._rebuild_multiple_view()
            self._triangulator = Triangulator(self._multiple_view)
            self._expected_markers = int(request.expected_markers)
            self._collecting = True

        time.sleep(max(0.1, float(request.duration_s)))

        with self._lock:
            self._collecting = False
            try:
                self._collected_blobs = self._triangulator.full_vision()
                n_frames = len(self._collected_blobs[0]) if self._collected_blobs else 0
            except Exception as e:
                self._collected_blobs = None
                response.success = False
                response.frames_collected = 0
                response.message = f'No synchronized frames across all cameras: {e}'
                return response

        response.success = n_frames > 0
        response.frames_collected = int(n_frames)
        response.message = f'Collected {n_frames} synchronized frames'
        return response

    def _run_extrinsic_cb(self, request, response):
        with self._lock:
            if self._multiple_view is None or not self._collected_blobs:
                response.success = False
                response.cameras_calibrated = 0
                response.message = 'Collect wand frames before running extrinsic calibration'
                return response

            ab = float(request.ab_distance_m)
            bc = float(request.bc_distance_m)
            wand_distances = np.array([ab, bc, ab + bc], dtype=np.float64)
            ok = bool(self._multiple_view.calibrate(self._collected_blobs, wand_distances))

        if ok:
            self._broadcast_camera_tfs()
        response.success = ok
        response.cameras_calibrated = len(self._cameras) if ok else 0
        response.message = (
            'Extrinsic calibration succeeded' if ok else 'Extrinsic calibration failed'
        )
        return response

    def _run_ba_cb(self, request, response):
        with self._lock:
            if self._multiple_view is None or not self._collected_blobs:
                response.success = False
                response.message = 'Run extrinsic calibration before bundle adjustment'
                return response

            ab = float(request.ab_distance_m)
            bc = float(request.bc_distance_m)
            wand_distances = np.array([ab, bc, ab + bc], dtype=np.float64)
            try:
                self._multiple_view.bundle_adjustment(
                    self._collected_blobs, wand_distances, int(request.n_observations)
                )
            except Exception as e:
                response.success = False
                response.message = f'Bundle adjustment failed: {e}'
                return response

        self._broadcast_camera_tfs()
        response.success = True
        response.message = 'Bundle adjustment succeeded'
        return response

    def _update_ref_cb(self, request, response):
        with self._lock:
            if self._multiple_view is None or not self._collected_blobs:
                response.success = False
                response.message = 'Collect reference frames before updating world reference'
                return response

            ordered_ids = sorted(self._cameras.keys())
            try:
                idx_a = ordered_ids.index(int(request.camera_a))
                idx_b = ordered_ids.index(int(request.camera_b))
            except ValueError:
                response.success = False
                response.message = 'Requested camera pair not found in active cameras'
                return response

            ref_blobs = [self._collected_blobs[idx_a], self._collected_blobs[idx_b]]
            ref_distances = np.array(
                [float(request.ox_distance_m), float(request.oy_distance_m)], dtype=np.float64
            )
            try:
                self._multiple_view.update_reference(ref_blobs, ref_distances, (idx_a, idx_b))
            except Exception as e:
                response.success = False
                response.message = f'Reference update failed: {e}'
                return response

        self._broadcast_camera_tfs()
        response.success = True
        response.message = 'World reference frame updated'
        return response

    def _save_cb(self, request, response):
        with self._lock:
            if not self._cameras:
                response.success = False
                response.message = 'No camera models available to save'
                return response
            world_frame = str(self.get_parameter('world_frame').value)
            try:
                save_calibration_yaml(request.file_path, self._cameras, world_frame=world_frame)
            except Exception as e:
                response.success = False
                response.message = f'Failed to save calibration: {e}'
                return response
        response.success = True
        response.message = f'Calibration saved to {request.file_path}'
        return response

    def _load_cb(self, request, response):
        try:
            _, loaded = load_calibration_yaml(request.file_path)
        except Exception as e:
            response.success = False
            response.message = f'Failed to load calibration: {e}'
            return response

        with self._lock:
            self._cameras.update(loaded)
            self._rebuild_multiple_view()

        self._broadcast_camera_tfs()
        response.success = True
        response.message = f'Loaded calibration for {len(loaded)} cameras'
        return response

    def _rebuild_multiple_view(self):
        ordered_models = [self._cameras[cid] for cid in sorted(self._cameras.keys())]
        if len(ordered_models) >= 2:
            self._multiple_view = MultipleView(ordered_models)

    def _broadcast_camera_tfs(self):
        if self._tf_pub is None:
            return
        world_frame = str(self.get_parameter('world_frame').value)
        stamp = self.get_clock().now().to_msg()
        transforms = []
        with self._lock:
            for cam_id, cam in sorted(self._cameras.items()):
                transforms.append(
                    pose_matrix_to_transform_stamped(
                        cam.pose, world_frame, f'cam_{cam_id}_optical_frame', stamp
                    )
                )
        if transforms:
            self._tf_pub.publish(TFMessage(transforms=transforms))

    def _destroy_ros_entities(self):
        if self._tf_pub is not None:
            self.destroy_publisher(self._tf_pub)
            self._tf_pub = None
        for sub in self._subs:
            self.destroy_subscription(sub)
        self._subs.clear()
        for srv in self._calib_services:
            self.destroy_service(srv)
        self._calib_services.clear()


def main(args=None):
    rclpy.init(args=args)
    node = CalibrationNode()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
