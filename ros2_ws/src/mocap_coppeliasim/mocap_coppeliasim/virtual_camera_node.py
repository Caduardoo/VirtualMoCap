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

import cv2
from mocap_coppeliasim.camera_utils import project_world_points
from mocap_coppeliasim.qos import latched_qos
from mocap_coppeliasim.qos import sensor_qos
from mocap_interfaces.msg import Blob
from mocap_interfaces.msg import BlobArray
import numpy as np
from rcl_interfaces.msg import SetParametersResult
from rclpy.lifecycle import Node as LifecycleNode
from rclpy.lifecycle import TransitionCallbackReturn
from sensor_msgs.msg import CameraInfo
from sensor_msgs.msg import CompressedImage
from virtualmocap.vision.blob_detection import detect_blobs


class VirtualCameraNode(LifecycleNode):

    def __init__(self, camera_id, camera_model):
        super().__init__(f'cam_{camera_id}')
        self.camera_id = camera_id
        self.camera_model = camera_model
        self.frame_id = f'cam_{camera_id}_optical_frame'

        self.declare_parameter('cutoff', 0)
        self.declare_parameter('threshold', 127)
        self.declare_parameter('min_area', 2.0)
        self.declare_parameter('max_area', 1000.0)
        self.declare_parameter('publish_debug_image', False)
        self.declare_parameter('debug_fps_divider', 3)
        self.declare_parameter('jpeg_quality', 70)

        self._active = False
        self._frame_count = 0
        self._blob_pub = None
        self._info_pub = None
        self._debug_pub = None

        self._cutoff = 0
        self._threshold = 127
        self._min_area = 2.0
        self._max_area = 1000.0
        self._publish_debug = False
        self._debug_divider = 3
        self._jpeg_quality = 70

        self.add_on_set_parameters_callback(self._on_parameters_changed)

    @property
    def is_active(self):
        return self._active

    def on_configure(self, state):
        self._sync_parameters()
        ns = f'/cam_{self.camera_id}'
        self._blob_pub = self.create_lifecycle_publisher(
            BlobArray, f'{ns}/blobs', sensor_qos(depth=5)
        )
        self._info_pub = self.create_publisher(
            CameraInfo, f'{ns}/camera_info', latched_qos(depth=1)
        )
        self._debug_pub = self.create_lifecycle_publisher(
            CompressedImage, f'{ns}/debug/image/compressed', sensor_qos(depth=1)
        )
        self._publish_camera_info()
        return TransitionCallbackReturn.SUCCESS

    def on_activate(self, state):
        ret = super().on_activate(state)
        if ret != TransitionCallbackReturn.SUCCESS:
            return ret
        self._active = True
        self._publish_camera_info()
        self.get_logger().info(f'Virtual camera {self.camera_id} activated')
        return TransitionCallbackReturn.SUCCESS

    def on_deactivate(self, state):
        self._active = False
        self.get_logger().info(f'Virtual camera {self.camera_id} deactivated')
        return super().on_deactivate(state)

    def on_cleanup(self, state):
        self._active = False
        self._destroy_publishers()
        return TransitionCallbackReturn.SUCCESS

    def on_shutdown(self, state):
        self._active = False
        self._destroy_publishers()
        return TransitionCallbackReturn.SUCCESS

    def process_image(self, image_gray, frame_seq, stamp):
        if not self._active or self._blob_pub is None:
            return

        frame = image_gray
        if self._cutoff > 0:
            frame = cv2.subtract(frame, self._cutoff)
            scale = 255.0 / max(1, 255 - self._cutoff)
            frame = cv2.convertScaleAbs(frame, alpha=scale, beta=0.0)

        blobs = detect_blobs(frame, area=True, thresh=self._threshold)
        filtered = self._filter_blobs(blobs)
        self._publish_blobs(filtered, frame_seq, stamp)

        self._frame_count += 1
        if self._publish_debug and (self._frame_count % max(1, self._debug_divider) == 0):
            self._publish_debug_frame(frame, filtered, stamp)

    def process_synthetic_points(self, points_xyz, frame_seq, stamp):
        if not self._active or self._blob_pub is None:
            return

        blobs = project_world_points(points_xyz, self.camera_model)
        self._publish_blobs(blobs, frame_seq, stamp)

        self._frame_count += 1
        if self._publish_debug and (self._frame_count % max(1, self._debug_divider) == 0):
            w, h = self.camera_model.resolution
            canvas = np.zeros((h, w), dtype=np.uint8)
            for b in blobs:
                cv2.circle(canvas, (int(b[0]), int(b[1])), 6, 255, -1)
            self._publish_debug_frame(canvas, blobs, stamp)

    def _filter_blobs(self, blobs):
        if blobs is None or blobs.size == 0:
            return np.empty((0, 3), dtype=np.float32)
        areas = blobs[:, 2]
        mask = (areas >= self._min_area) & (areas <= self._max_area)
        return blobs[mask]

    def _publish_blobs(self, blobs, frame_seq, stamp):
        msg = BlobArray()
        msg.header.stamp = stamp
        msg.header.frame_id = self.frame_id
        msg.frame_seq = int(frame_seq)

        for row in blobs:
            blob = Blob()
            blob.x_px = float(row[0])
            blob.y_px = float(row[1])
            blob.area = float(row[2])
            msg.blobs.append(blob)

        self._blob_pub.publish(msg)

    def _publish_debug_frame(self, frame_gray, blobs, stamp):
        if self._debug_pub is None:
            return
        vis = cv2.cvtColor(frame_gray, cv2.COLOR_GRAY2BGR)
        for row in blobs:
            cv2.circle(vis, (int(row[0]), int(row[1])), 6, (0, 0, 255), 2)

        ok, encoded = cv2.imencode(
            '.jpg', vis, [int(cv2.IMWRITE_JPEG_QUALITY), self._jpeg_quality]
        )
        if not ok:
            return

        msg = CompressedImage()
        msg.header.stamp = stamp
        msg.header.frame_id = self.frame_id
        msg.format = 'jpeg'
        msg.data = encoded.tobytes()
        self._debug_pub.publish(msg)

    def _publish_camera_info(self):
        if self._info_pub is None:
            return
        cam = self.camera_model
        info = CameraInfo()
        info.header.stamp = self.get_clock().now().to_msg()
        info.header.frame_id = self.frame_id
        info.width = int(cam.resolution[0])
        info.height = int(cam.resolution[1])
        info.distortion_model = (
            'equidistant' if cam.distortion_model == 'fisheye' else 'plumb_bob'
        )
        info.d = [float(v) for v in np.asarray(cam.distortion_coefficients).ravel()]
        info.k = [float(v) for v in np.asarray(cam.intrinsic_matrix).ravel()]
        info.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
        p_mat = np.hstack((cam.intrinsic_matrix, np.zeros((3, 1))))
        info.p = [float(v) for v in p_mat.ravel()]
        self._info_pub.publish(info)

    def _sync_parameters(self):
        self._cutoff = int(self.get_parameter('cutoff').value)
        self._threshold = int(self.get_parameter('threshold').value)
        self._min_area = float(self.get_parameter('min_area').value)
        self._max_area = float(self.get_parameter('max_area').value)
        self._publish_debug = bool(self.get_parameter('publish_debug_image').value)
        self._debug_divider = int(self.get_parameter('debug_fps_divider').value)
        self._jpeg_quality = int(self.get_parameter('jpeg_quality').value)

    def _on_parameters_changed(self, params):
        for param in params:
            if param.name == 'cutoff':
                self._cutoff = int(param.value)
            elif param.name == 'threshold':
                self._threshold = int(param.value)
            elif param.name == 'min_area':
                self._min_area = float(param.value)
            elif param.name == 'max_area':
                self._max_area = float(param.value)
            elif param.name == 'publish_debug_image':
                self._publish_debug = bool(param.value)
            elif param.name == 'debug_fps_divider':
                self._debug_divider = max(1, int(param.value))
            elif param.name == 'jpeg_quality':
                self._jpeg_quality = int(np.clip(param.value, 10, 100))
        return SetParametersResult(successful=True)

    def _destroy_publishers(self):
        for attr in ('_blob_pub', '_info_pub', '_debug_pub'):
            pub = getattr(self, attr)
            if pub is not None:
                self.destroy_publisher(pub)
                setattr(self, attr, None)
