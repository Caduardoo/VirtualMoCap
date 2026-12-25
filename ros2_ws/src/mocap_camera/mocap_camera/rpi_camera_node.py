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

import queue
import threading

import cv2
from mocap_interfaces.msg import Blob
from mocap_interfaces.msg import BlobArray
import numpy as np
from rcl_interfaces.msg import SetParametersResult
import rclpy
from rclpy.lifecycle import Node as LifecycleNode
from rclpy.lifecycle import TransitionCallbackReturn
from rclpy.qos import DurabilityPolicy
from rclpy.qos import HistoryPolicy
from rclpy.qos import QoSProfile
from rclpy.qos import ReliabilityPolicy
from sensor_msgs.msg import CameraInfo
from sensor_msgs.msg import CompressedImage
from virtualmocap.vision.blob_detection import detect_blobs
import yaml


def _sensor_qos(depth=5):
    return QoSProfile(
        reliability=ReliabilityPolicy.BEST_EFFORT,
        durability=DurabilityPolicy.VOLATILE,
        history=HistoryPolicy.KEEP_LAST,
        depth=depth,
    )


def _latched_qos(depth=1):
    return QoSProfile(
        reliability=ReliabilityPolicy.RELIABLE,
        durability=DurabilityPolicy.TRANSIENT_LOCAL,
        history=HistoryPolicy.KEEP_LAST,
        depth=depth,
    )


class RpiCameraNode(LifecycleNode):

    def __init__(self, camera_id=0):
        super().__init__(f'cam_{camera_id}')
        self.declare_parameter('camera_id', camera_id)
        self.declare_parameter('resolution', [960, 720])
        self.declare_parameter('fps', 30)
        self.declare_parameter('analogue_gain', 4.0)
        self.declare_parameter('trigger_pin', 17)
        self.declare_parameter('clock_pin', 18)
        self.declare_parameter('duty_cycle', 500000)
        self.declare_parameter('generate_clock', False)
        self.declare_parameter('use_hardware_trigger', True)
        self.declare_parameter('camera_config_file', '')
        self.declare_parameter('cutoff', 100)
        self.declare_parameter('threshold', 127)
        self.declare_parameter('min_area', 3.0)
        self.declare_parameter('max_area', 1000.0)
        self.declare_parameter('publish_debug_image', False)
        self.declare_parameter('debug_fps_divider', 5)
        self.declare_parameter('jpeg_quality', 65)

        self._camera_id = camera_id
        self._frame_id = f'cam_{camera_id}_optical_frame'
        self._resolution = (960, 720)
        self._fps = 30
        self._picam2 = None
        self._pi = None
        self._gpio_cb = None
        self._frame_queue = queue.Queue(maxsize=4)
        self._seq_lock = threading.Lock()
        self._shot_counter = 0
        self._frame_count = 0
        self._stop_event = threading.Event()
        self._worker = None
        self._poll_timer = None

        self._blob_pub = None
        self._info_pub = None
        self._debug_pub = None

        self._cutoff = 100
        self._threshold = 127
        self._min_area = 3.0
        self._max_area = 1000.0
        self._publish_debug = False
        self._debug_divider = 5
        self._jpeg_quality = 65

        self.add_on_set_parameters_callback(self._on_parameters_changed)

    def on_configure(self, state):
        self._sync_parameters()
        self._camera_id = int(self.get_parameter('camera_id').value)
        self._frame_id = f'cam_{self._camera_id}_optical_frame'
        res = list(self.get_parameter('resolution').value)
        self._resolution = (int(res[0]), int(res[1]))
        self._fps = max(1, int(self.get_parameter('fps').value))

        if not self._init_hardware():
            return TransitionCallbackReturn.FAILURE

        ns = f'/cam_{self._camera_id}'
        self._blob_pub = self.create_lifecycle_publisher(
            BlobArray, f'{ns}/blobs', _sensor_qos(depth=5)
        )
        self._info_pub = self.create_publisher(
            CameraInfo, f'{ns}/camera_info', _latched_qos(depth=1)
        )
        self._debug_pub = self.create_lifecycle_publisher(
            CompressedImage, f'{ns}/debug/image/compressed', _sensor_qos(depth=1)
        )
        self._publish_camera_info()
        return TransitionCallbackReturn.SUCCESS

    def on_activate(self, state):
        ret = super().on_activate(state)
        if ret != TransitionCallbackReturn.SUCCESS:
            return ret

        with self._seq_lock:
            self._shot_counter = 0
        self._drain_queue()
        self._stop_event.clear()
        self._worker = threading.Thread(target=self._process_loop, daemon=True)
        self._worker.start()

        if bool(self.get_parameter('use_hardware_trigger').value):
            if self._pi is not None and bool(self.get_parameter('generate_clock').value):
                clock_pin = int(self.get_parameter('clock_pin').value)
                duty = int(self.get_parameter('duty_cycle').value)
                self._pi.hardware_PWM(clock_pin, self._fps, duty)
        else:
            self._poll_timer = self.create_timer(1.0 / self._fps, self._software_capture_cb)

        self._publish_camera_info()
        self.get_logger().info(f'Raspberry Pi camera {self._camera_id} activated')
        return TransitionCallbackReturn.SUCCESS

    def on_deactivate(self, state):
        self._stop_capture()
        return super().on_deactivate(state)

    def on_cleanup(self, state):
        self._stop_capture()
        self._release_hardware()
        self._destroy_publishers()
        return TransitionCallbackReturn.SUCCESS

    def on_shutdown(self, state):
        self._stop_capture()
        self._release_hardware()
        self._destroy_publishers()
        return TransitionCallbackReturn.SUCCESS

    def _init_hardware(self):
        try:
            from picamera2 import Picamera2
        except ImportError as e:
            self.get_logger().error(f'picamera2 not available: {e}')
            return False

        try:
            self._picam2 = Picamera2()
            cfg = self._picam2.create_video_configuration(
                main={'size': self._resolution, 'format': 'YUV420'}
            )
            self._picam2.configure(cfg)
            self._picam2.start()
            gain = float(self.get_parameter('analogue_gain').value)
            self._picam2.set_controls(
                {'AeEnable': False, 'AwbEnable': False, 'AnalogueGain': gain}
            )
        except Exception as e:
            self.get_logger().error(f'Failed to initialize Picamera2: {e}')
            return False

        if bool(self.get_parameter('use_hardware_trigger').value):
            try:
                import pigpio

                self._pi = pigpio.pi()
                if not self._pi.connected:
                    raise ConnectionError('pigpiod daemon is not running')
                trigger_pin = int(self.get_parameter('trigger_pin').value)
                clock_pin = int(self.get_parameter('clock_pin').value)
                self._pi.set_mode(trigger_pin, pigpio.INPUT)
                self._pi.set_pull_up_down(trigger_pin, pigpio.PUD_UP)
                self._pi.set_glitch_filter(trigger_pin, 10000)
                self._pi.set_mode(clock_pin, pigpio.OUTPUT)
                self._gpio_cb = self._pi.callback(
                    trigger_pin, pigpio.FALLING_EDGE, self._gpio_capture_cb
                )
            except Exception as e:
                self.get_logger().error(f'Failed to initialize pigpio trigger: {e}')
                self._release_hardware()
                return False

        return True

    def _gpio_capture_cb(self, _gpio, _level, _tick):
        self._enqueue_frame()

    def _software_capture_cb(self):
        self._enqueue_frame()

    def _enqueue_frame(self):
        if self._stop_event.is_set() or self._picam2 is None:
            return
        with self._seq_lock:
            seq = self._shot_counter
            self._shot_counter += 1
        stamp = self.get_clock().now().to_msg()
        frame = self._picam2.capture_array()[: self._resolution[1], : self._resolution[0]]
        try:
            self._frame_queue.put_nowait((seq, stamp, frame))
        except queue.Full:
            try:
                self._frame_queue.get_nowait()
                self._frame_queue.put_nowait((seq, stamp, frame))
            except queue.Empty:
                pass

    def _process_loop(self):
        while not self._stop_event.is_set() and rclpy.ok():
            try:
                seq, stamp, frame = self._frame_queue.get(timeout=0.2)
            except queue.Empty:
                continue

            proc = cv2.subtract(frame, self._cutoff)
            scale = 255.0 / max(1, 255 - self._cutoff)
            proc = cv2.convertScaleAbs(proc, alpha=scale, beta=0.0)
            proc = cv2.GaussianBlur(proc, (3, 3), 0)
            proc = cv2.equalizeHist(proc)

            blobs = detect_blobs(proc, area=True, thresh=self._threshold)
            if blobs is not None and blobs.size > 0:
                areas = blobs[:, 2]
                blobs = blobs[(areas >= self._min_area) & (areas <= self._max_area)]
            else:
                blobs = np.empty((0, 3), dtype=np.float32)

            msg = BlobArray()
            msg.header.stamp = stamp
            msg.header.frame_id = self._frame_id
            msg.frame_seq = int(seq)
            for row in blobs:
                b = Blob()
                b.x_px = float(row[0])
                b.y_px = float(row[1])
                b.area = float(row[2])
                msg.blobs.append(b)
            self._blob_pub.publish(msg)

            self._frame_count += 1
            if self._publish_debug and (self._frame_count % max(1, self._debug_divider) == 0):
                self._publish_debug_frame(proc, blobs, stamp)

    def _publish_debug_frame(self, frame_gray, blobs, stamp):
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
        msg.header.frame_id = self._frame_id
        msg.format = 'jpeg'
        msg.data = encoded.tobytes()
        self._debug_pub.publish(msg)

    def _publish_camera_info(self):
        if self._info_pub is None:
            return
        info = CameraInfo()
        info.header.stamp = self.get_clock().now().to_msg()
        info.header.frame_id = self._frame_id
        info.width = int(self._resolution[0])
        info.height = int(self._resolution[1])
        info.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]

        cfg_path = str(self.get_parameter('camera_config_file').value)
        if cfg_path:
            try:
                with open(cfg_path, 'r', encoding='utf-8') as f:
                    data = yaml.safe_load(f)
                clients = data.get('clients', [])
                if 0 <= self._camera_id < len(clients):
                    entry = clients[self._camera_id]
                    k_mat = np.asarray(entry['intrinsic_matrix'], dtype=np.float64)
                    info.width = int(entry['resolution'][0])
                    info.height = int(entry['resolution'][1])
                    is_fisheye = entry.get('distortion_model') == 'fisheye'
                    info.distortion_model = 'equidistant' if is_fisheye else 'plumb_bob'
                    info.d = [float(v) for v in entry.get('distortion_coefficients', [])]
                    info.k = [float(v) for v in k_mat.ravel()]
                    info.p = [float(v) for v in np.hstack((k_mat, np.zeros((3, 1)))).ravel()]
            except Exception as e:
                self.get_logger().warning(f'Could not load intrinsics from {cfg_path}: {e}')

        self._info_pub.publish(info)

    def _stop_capture(self):
        self._stop_event.set()
        if self._poll_timer is not None:
            self._poll_timer.cancel()
            self.destroy_timer(self._poll_timer)
            self._poll_timer = None
        if self._pi is not None and self._pi.connected:
            clock_pin = int(self.get_parameter('clock_pin').value)
            self._pi.hardware_PWM(clock_pin, 0, 0)
        if self._worker is not None:
            self._worker.join(timeout=1.0)
            self._worker = None
        self._drain_queue()

    def _drain_queue(self):
        while True:
            try:
                self._frame_queue.get_nowait()
            except queue.Empty:
                break

    def _release_hardware(self):
        if self._gpio_cb is not None:
            self._gpio_cb.cancel()
            self._gpio_cb = None
        if self._pi is not None:
            if self._pi.connected:
                self._pi.stop()
            self._pi = None
        if self._picam2 is not None:
            self._picam2.stop()
            self._picam2 = None

    def _sync_parameters(self):
        self._cutoff = int(self.get_parameter('cutoff').value)
        self._threshold = int(self.get_parameter('threshold').value)
        self._min_area = float(self.get_parameter('min_area').value)
        self._max_area = float(self.get_parameter('max_area').value)
        self._publish_debug = bool(self.get_parameter('publish_debug_image').value)
        self._debug_divider = max(1, int(self.get_parameter('debug_fps_divider').value))
        self._jpeg_quality = int(np.clip(self.get_parameter('jpeg_quality').value, 10, 100))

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


def main(args=None):
    rclpy.init(args=args)
    bootstrap = rclpy.create_node('rpi_camera_bootstrap')
    bootstrap.declare_parameter('camera_id', 0)
    cam_id = int(bootstrap.get_parameter('camera_id').value)
    bootstrap.destroy_node()

    node = RpiCameraNode(camera_id=cam_id)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
