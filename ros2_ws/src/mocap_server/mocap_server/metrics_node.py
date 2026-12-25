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

from geometry_msgs.msg import PoseArray
from mocap_interfaces.msg import ArenaMetrics
from mocap_interfaces.msg import BlobArray
from mocap_interfaces.srv import ExportMetrics
from mocap_server.metrics_core import compute_camera_pose_errors
from mocap_server.metrics_core import compute_frame_metrics
from mocap_server.metrics_core import MetricsRecorder
from mocap_server.metrics_core import RollingPerformanceTracker
from mocap_server.pointcloud_utils import read_pointcloud2
from mocap_server.qos import latched_qos
from mocap_server.qos import sensor_qos
import rclpy
from rclpy.lifecycle import Node as LifecycleNode
from rclpy.lifecycle import TransitionCallbackReturn
from rclpy.time import Time
from sensor_msgs.msg import PointCloud2
from tf2_ros import Buffer
from tf2_ros import TransformListener


def _stamp_to_sec(stamp):
    return float(stamp.sec) + float(stamp.nanosec) * 1e-9


class MetricsNode(LifecycleNode):

    def __init__(self):
        super().__init__('metrics_node')
        self.declare_parameter('camera_ids', [0, 1, 2, 3])
        self.declare_parameter('world_frame', 'mocap_world')
        self.declare_parameter('max_match_distance_m', 0.5)
        self.declare_parameter('camera_timeout_s', 1.0)
        self.declare_parameter('window_size', 100)
        self.declare_parameter('max_recorded_samples', 10000)

        self._lock = threading.Lock()
        self._active = False
        self._camera_ids = []
        self._last_cam_seen = {}
        self._latest_gt_markers = []
        self._latest_gt_cameras = []
        self._tracker = RollingPerformanceTracker(window_size=100)
        self._recorder = MetricsRecorder()

        self._tf_buffer = None
        self._tf_listener = None
        self._subs = []
        self._metrics_pub = None
        self._export_srv = None

    def on_configure(self, state):
        self._camera_ids = [int(i) for i in self.get_parameter('camera_ids').value]
        window_size = max(5, int(self.get_parameter('window_size').value))
        max_samples = int(self.get_parameter('max_recorded_samples').value)
        self._tracker = RollingPerformanceTracker(window_size=window_size)
        self._recorder = MetricsRecorder(max_rows=max_samples)

        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)

        self._metrics_pub = self.create_lifecycle_publisher(
            ArenaMetrics, '/mocap/metrics', sensor_qos(depth=10)
        )
        self._subs.append(
            self.create_subscription(
                PointCloud2, '/mocap/markers', self._markers_cb, sensor_qos(depth=5)
            )
        )
        self._subs.append(
            self.create_subscription(
                PointCloud2,
                '/mocap/ground_truth/markers',
                self._gt_markers_cb,
                sensor_qos(depth=5),
            )
        )
        self._subs.append(
            self.create_subscription(
                PoseArray,
                '/mocap/ground_truth/camera_poses',
                self._gt_cameras_cb,
                latched_qos(depth=1),
            )
        )
        for cam_id in self._camera_ids:
            self._subs.append(
                self.create_subscription(
                    BlobArray,
                    f'/cam_{cam_id}/blobs',
                    lambda _msg, cid=cam_id: self._cam_heartbeat_cb(cid),
                    sensor_qos(depth=1),
                )
            )

        self._export_srv = self.create_service(
            ExportMetrics, '/mocap/metrics/export', self._export_cb
        )
        return TransitionCallbackReturn.SUCCESS

    def on_activate(self, state):
        ret = super().on_activate(state)
        if ret != TransitionCallbackReturn.SUCCESS:
            return ret
        with self._lock:
            self._tracker.reset()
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

    def _cam_heartbeat_cb(self, cam_id):
        with self._lock:
            self._last_cam_seen[cam_id] = time.monotonic()

    def _gt_markers_cb(self, msg):
        points, _ = read_pointcloud2(msg)
        with self._lock:
            self._latest_gt_markers = points

    def _gt_cameras_cb(self, msg):
        poses = []
        for pose in msg.poses:
            pos = (pose.position.x, pose.position.y, pose.position.z)
            quat = (pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w)
            poses.append((pos, quat))
        with self._lock:
            self._latest_gt_cameras = poses

    def _markers_cb(self, msg):
        detected, reproj_vals = read_pointcloud2(msg)
        now_ros = self.get_clock().now().nanoseconds * 1e-9
        stamp_s = _stamp_to_sec(msg.header.stamp)
        now_mono = time.monotonic()
        timeout_s = float(self.get_parameter('camera_timeout_s').value)
        max_dist = float(self.get_parameter('max_match_distance_m').value)

        with self._lock:
            if not self._active:
                return
            active_cams = sum(
                1 for ts in self._last_cam_seen.values() if (now_mono - ts) <= timeout_s
            )
            gt_markers = list(self._latest_gt_markers)
            gt_cameras = list(self._latest_gt_cameras)
            latency_ms, fps, jitter_ms = self._tracker.update(now_ros, stamp_s)

        frame_stats = compute_frame_metrics(detected, gt_markers, max_match_distance_m=max_dist)
        cam_trans_err, cam_rot_err = self._compute_camera_errors(gt_cameras)
        mean_reproj = (
            sum(reproj_vals) / len(reproj_vals) if reproj_vals else float('nan')
        )

        out = ArenaMetrics()
        out.header.stamp = msg.header.stamp
        out.header.frame_id = str(self.get_parameter('world_frame').value)
        out.active_cameras = int(active_cams)
        out.detected_markers = int(frame_stats['detected_markers'])
        out.ground_truth_markers = int(frame_stats['ground_truth_markers'])
        out.matched_markers = int(frame_stats['matched_markers'])
        out.rmse_m = float(frame_stats['rmse_m'])
        out.mae_m = float(frame_stats['mae_m'])
        out.max_error_m = float(frame_stats['max_error_m'])
        out.detection_rate = float(frame_stats['detection_rate'])
        out.precision = float(frame_stats['precision'])
        out.end_to_end_latency_ms = float(latency_ms)
        out.effective_fps = float(fps)
        out.jitter_ms = float(jitter_ms)
        out.mean_reprojection_error_px = float(mean_reproj)
        out.mean_camera_translation_error_m = float(cam_trans_err)
        out.mean_camera_rotation_error_deg = float(cam_rot_err)
        self._metrics_pub.publish(out)

        with self._lock:
            self._recorder.append(
                {
                    'stamp_s': stamp_s,
                    'active_cameras': out.active_cameras,
                    'detected_markers': out.detected_markers,
                    'ground_truth_markers': out.ground_truth_markers,
                    'matched_markers': out.matched_markers,
                    'rmse_m': out.rmse_m,
                    'mae_m': out.mae_m,
                    'max_error_m': out.max_error_m,
                    'detection_rate': out.detection_rate,
                    'precision': out.precision,
                    'end_to_end_latency_ms': out.end_to_end_latency_ms,
                    'effective_fps': out.effective_fps,
                    'jitter_ms': out.jitter_ms,
                    'mean_reprojection_error_px': out.mean_reprojection_error_px,
                    'mean_camera_translation_error_m': out.mean_camera_translation_error_m,
                    'mean_camera_rotation_error_deg': out.mean_camera_rotation_error_deg,
                }
            )

    def _compute_camera_errors(self, gt_cameras):
        if not gt_cameras or self._tf_buffer is None:
            return float('nan'), float('nan')
        world_frame = str(self.get_parameter('world_frame').value)
        est_poses = []
        for cam_id in sorted(self._camera_ids):
            try:
                tf_msg = self._tf_buffer.lookup_transform(
                    world_frame, f'cam_{cam_id}_optical_frame', Time()
                )
            except Exception:
                return float('nan'), float('nan')
            t = tf_msg.transform.translation
            r = tf_msg.transform.rotation
            est_poses.append(((t.x, t.y, t.z), (r.x, r.y, r.z, r.w)))
        return compute_camera_pose_errors(est_poses, gt_cameras)

    def _export_cb(self, request, response):
        output_dir = request.output_dir or '/tmp/mocap_metrics'
        prefix = request.prefix or 'arena_metrics'
        with self._lock:
            try:
                csv_path, json_path = self._recorder.export(output_dir, prefix=prefix)
            except Exception as e:
                response.success = False
                response.csv_path = ''
                response.json_path = ''
                response.message = f'Failed to export metrics: {e}'
                return response
        response.success = True
        response.csv_path = csv_path
        response.json_path = json_path
        response.message = 'Metrics exported successfully'
        return response

    def _destroy_ros_entities(self):
        for sub in self._subs:
            self.destroy_subscription(sub)
        self._subs.clear()
        if self._metrics_pub is not None:
            self.destroy_publisher(self._metrics_pub)
            self._metrics_pub = None
        if self._export_srv is not None:
            self.destroy_service(self._export_srv)
            self._export_srv = None


def main(args=None):
    rclpy.init(args=args)
    node = MetricsNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
