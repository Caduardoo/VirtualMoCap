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

from collections import deque
import threading

from lifecycle_msgs.srv import ChangeState
from lifecycle_msgs.srv import GetState
from mocap_interfaces.msg import ArenaMetrics
from mocap_interfaces.srv import CalibrationFile
from mocap_interfaces.srv import CollectCalibration
from mocap_interfaces.srv import ExportMetrics
from mocap_interfaces.srv import RunBundleAdjustment
from mocap_interfaces.srv import RunExtrinsicCalibration
from mocap_interfaces.srv import UpdateReference
from mocap_server.pointcloud_utils import read_pointcloud2
from mocap_server.qos import sensor_qos
from rcl_interfaces.msg import Parameter
from rcl_interfaces.msg import ParameterType
from rcl_interfaces.msg import ParameterValue
from rcl_interfaces.srv import SetParameters
import rclpy
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import CompressedImage
from sensor_msgs.msg import PointCloud2


VALID_TRANSITIONS = {
    'unconfigured': ('configure',),
    'inactive': ('activate', 'cleanup'),
    'active': ('deactivate',),
}


class MocapGuiClient(Node):

    def __init__(self, camera_ids=None):
        super().__init__('mocap_gui_client')
        self._lock = threading.Lock()
        self.camera_ids = list(camera_ids) if camera_ids is not None else [0, 1, 2, 3, 4]
        self._latest_markers = []
        self._latest_gt = []
        self._latest_metrics = None
        self._metrics_history = deque(maxlen=300)
        self._debug_images = {}

        self.create_subscription(PointCloud2, '/mocap/markers', self._markers_cb, sensor_qos(5))
        self.create_subscription(
            PointCloud2, '/mocap/ground_truth/markers', self._gt_cb, sensor_qos(5)
        )
        self.create_subscription(ArenaMetrics, '/mocap/metrics', self._metrics_cb, sensor_qos(10))
        for cid in self.camera_ids:
            self.create_subscription(
                CompressedImage,
                f'/cam_{cid}/debug/image/compressed',
                lambda msg, cam_id=cid: self._debug_cb(msg, cam_id),
                sensor_qos(1),
            )

    def _markers_cb(self, msg):
        pts, _ = read_pointcloud2(msg)
        with self._lock:
            self._latest_markers = pts

    def _gt_cb(self, msg):
        pts, _ = read_pointcloud2(msg)
        with self._lock:
            self._latest_gt = pts

    def _metrics_cb(self, msg):
        entry = {
            'active_cameras': int(msg.active_cameras),
            'detected_markers': int(msg.detected_markers),
            'ground_truth_markers': int(msg.ground_truth_markers),
            'matched_markers': int(msg.matched_markers),
            'rmse_mm': float(msg.rmse_m) * 1000.0,
            'mae_mm': float(msg.mae_m) * 1000.0,
            'max_error_mm': float(msg.max_error_m) * 1000.0,
            'detection_rate': float(msg.detection_rate) * 100.0,
            'precision': float(msg.precision) * 100.0,
            'latency_ms': float(msg.end_to_end_latency_ms),
            'fps': float(msg.effective_fps),
            'jitter_ms': float(msg.jitter_ms),
            'cam_trans_mm': float(msg.mean_camera_translation_error_m) * 1000.0,
            'cam_rot_deg': float(msg.mean_camera_rotation_error_deg),
        }
        with self._lock:
            self._latest_metrics = entry
            self._metrics_history.append(entry)

    def _debug_cb(self, msg, cam_id):
        with self._lock:
            self._debug_images[cam_id] = bytes(msg.data)

    def snapshot(self):
        with self._lock:
            return {
                'markers': list(self._latest_markers),
                'ground_truth': list(self._latest_gt),
                'metrics': dict(self._latest_metrics) if self._latest_metrics else None,
                'history': list(self._metrics_history),
                'debug_images': dict(self._debug_images),
            }

    def call_service(self, srv_type, srv_name, request, timeout_s=5.0):
        client = self.create_client(srv_type, srv_name)
        try:
            if not client.wait_for_service(timeout_sec=min(2.0, timeout_s)):
                return None, f'Service {srv_name} unavailable'
            future = client.call_async(request)
            event = threading.Event()
            future.add_done_callback(lambda _f: event.set())
            if not event.wait(timeout=timeout_s):
                return None, f'Service {srv_name} timed out'
            return future.result(), ''
        finally:
            self.destroy_client(client)

    def get_lifecycle_state(self, node_name):
        res, err = self.call_service(GetState, f'/{node_name}/get_state', GetState.Request(), 2.0)
        if err or res is None:
            return 'offline'
        return res.current_state.label

    def change_lifecycle_state(self, node_name, action):
        state = self.get_lifecycle_state(node_name)
        if action not in VALID_TRANSITIONS.get(state, ()):
            return False, f'Cannot {action} node in state "{state}"'
        req = ChangeState.Request()
        req.transition.label = action
        res, err = self.call_service(ChangeState, f'/{node_name}/change_state', req, 5.0)
        if err or res is None:
            return False, err or 'Transition failed'
        return bool(res.success), 'OK' if res.success else 'Transition rejected'

    def set_remote_parameter(self, node_name, param_name, value):
        val = ParameterValue()
        if isinstance(value, bool):
            val.type = ParameterType.PARAMETER_BOOL
            val.bool_value = value
        elif isinstance(value, int):
            val.type = ParameterType.PARAMETER_INTEGER
            val.integer_value = value
        elif isinstance(value, float):
            val.type = ParameterType.PARAMETER_DOUBLE
            val.double_value = value
        else:
            val.type = ParameterType.PARAMETER_STRING
            val.string_value = str(value)

        req = SetParameters.Request()
        req.parameters = [Parameter(name=param_name, value=val)]
        res, err = self.call_service(SetParameters, f'/{node_name}/set_parameters', req, 3.0)
        if err or res is None or not res.results:
            return False, err or 'Parameter update failed'
        return bool(res.results[0].successful), res.results[0].reason

    def collect_wand(self, duration_s, expected_markers=3):
        req = CollectCalibration.Request(
            duration_s=float(duration_s), expected_markers=int(expected_markers)
        )
        return self.call_service(
            CollectCalibration,
            '/mocap/calibration/collect_wand',
            req,
            timeout_s=float(duration_s) + 10.0,
        )

    def run_extrinsic(self, ab_m, bc_m):
        req = RunExtrinsicCalibration.Request(ab_distance_m=float(ab_m), bc_distance_m=float(bc_m))
        return self.call_service(
            RunExtrinsicCalibration, '/mocap/calibration/run_extrinsic', req, timeout_s=30.0
        )

    def run_bundle_adjustment(self, n_obs, ab_m, bc_m):
        req = RunBundleAdjustment.Request(
            n_observations=int(n_obs), ab_distance_m=float(ab_m), bc_distance_m=float(bc_m)
        )
        return self.call_service(
            RunBundleAdjustment, '/mocap/calibration/run_bundle_adjustment', req, timeout_s=60.0
        )

    def update_reference(self, ox_m, oy_m, cam_a, cam_b):
        req = UpdateReference.Request(
            ox_distance_m=float(ox_m),
            oy_distance_m=float(oy_m),
            camera_a=int(cam_a),
            camera_b=int(cam_b),
        )
        return self.call_service(
            UpdateReference, '/mocap/calibration/update_reference', req, timeout_s=15.0
        )

    def calibration_file(self, action, file_path):
        srv = '/mocap/calibration/save' if action == 'save' else '/mocap/calibration/load'
        return self.call_service(
            CalibrationFile, srv, CalibrationFile.Request(file_path=file_path), timeout_s=10.0
        )

    def export_metrics(self, output_dir, prefix):
        req = ExportMetrics.Request(output_dir=output_dir, prefix=prefix)
        return self.call_service(ExportMetrics, '/mocap/metrics/export', req, timeout_s=10.0)


class RosClientRuntime:

    def __init__(self, camera_ids=None):
        if not rclpy.ok():
            rclpy.init()
        self.node = MocapGuiClient(camera_ids=camera_ids)
        self._executor = MultiThreadedExecutor(num_threads=4)
        self._executor.add_node(self.node)
        self._thread = threading.Thread(target=self._executor.spin, daemon=True)
        self._thread.start()
