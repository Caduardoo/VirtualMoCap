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
import os

import yaml


def rotation_matrix_to_quaternion(rot):
    trace = rot[0][0] + rot[1][1] + rot[2][2]
    if trace > 0.0:
        s = 0.5 / math.sqrt(trace + 1.0)
        w = 0.25 / s
        x = (rot[2][1] - rot[1][2]) * s
        y = (rot[0][2] - rot[2][0]) * s
        z = (rot[1][0] - rot[0][1]) * s
    elif rot[0][0] > rot[1][1] and rot[0][0] > rot[2][2]:
        s = 2.0 * math.sqrt(1.0 + rot[0][0] - rot[1][1] - rot[2][2])
        w = (rot[2][1] - rot[1][2]) / s
        x = 0.25 * s
        y = (rot[0][1] + rot[1][0]) / s
        z = (rot[0][2] + rot[2][0]) / s
    elif rot[1][1] > rot[2][2]:
        s = 2.0 * math.sqrt(1.0 + rot[1][1] - rot[0][0] - rot[2][2])
        w = (rot[0][2] - rot[2][0]) / s
        x = (rot[0][1] + rot[1][0]) / s
        y = 0.25 * s
        z = (rot[1][2] + rot[2][1]) / s
    else:
        s = 2.0 * math.sqrt(1.0 + rot[2][2] - rot[0][0] - rot[1][1])
        w = (rot[1][0] - rot[0][1]) / s
        x = (rot[0][2] + rot[2][0]) / s
        y = (rot[1][2] + rot[2][1]) / s
        z = 0.25 * s
    return float(x), float(y), float(z), float(w)


def quaternion_to_rotation_matrix(x, y, z, w):
    norm = math.sqrt(x * x + y * y + z * z + w * w)
    if norm == 0.0:
        return [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]
    x, y, z, w = x / norm, y / norm, z / norm, w / norm
    return [
        [1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - z * w), 2.0 * (x * z + y * w)],
        [2.0 * (x * y + z * w), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - x * w)],
        [2.0 * (x * z - y * w), 2.0 * (y * z + x * w), 1.0 - 2.0 * (x * x + y * y)],
    ]


def transform_to_pose_matrix(transform):
    import numpy as np

    rot = quaternion_to_rotation_matrix(
        transform.rotation.x,
        transform.rotation.y,
        transform.rotation.z,
        transform.rotation.w,
    )
    pose = np.eye(4, dtype=np.float64)
    pose[:3, :3] = np.asarray(rot, dtype=np.float64)
    pose[0, 3] = transform.translation.x
    pose[1, 3] = transform.translation.y
    pose[2, 3] = transform.translation.z
    return pose


def pose_matrix_to_transform_stamped(pose, parent_frame, child_frame, stamp):
    from geometry_msgs.msg import TransformStamped

    tf_msg = TransformStamped()
    tf_msg.header.stamp = stamp
    tf_msg.header.frame_id = parent_frame
    tf_msg.child_frame_id = child_frame
    tf_msg.transform.translation.x = float(pose[0, 3])
    tf_msg.transform.translation.y = float(pose[1, 3])
    tf_msg.transform.translation.z = float(pose[2, 3])
    qx, qy, qz, qw = rotation_matrix_to_quaternion(pose[:3, :3].tolist())
    tf_msg.transform.rotation.x = qx
    tf_msg.transform.rotation.y = qy
    tf_msg.transform.rotation.z = qz
    tf_msg.transform.rotation.w = qw
    return tf_msg


def camera_from_camera_info(info_msg, extrinsic_matrix=None):
    import numpy as np
    from virtualmocap.vision.camera import Camera

    intrinsic = np.asarray(info_msg.k, dtype=np.float64).reshape(3, 3)
    dist_coeffs = np.asarray(info_msg.d, dtype=np.float64)
    if dist_coeffs.size == 0:
        dist_coeffs = np.zeros(4, dtype=np.float64)

    model_str = info_msg.distortion_model.lower()
    if model_str in ('equidistant', 'fisheye'):
        dist_model = 'fisheye'
    elif np.any(dist_coeffs != 0.0):
        dist_model = 'rational'
    else:
        dist_model = None

    ext = np.eye(4, dtype=np.float64) if extrinsic_matrix is None else extrinsic_matrix
    return Camera(
        resolution=(int(info_msg.width), int(info_msg.height)),
        intrinsic_matrix=intrinsic,
        extrinsic_matrix=ext,
        distortion_model=dist_model,
        distortion_coefficients=dist_coeffs,
    )


def save_calibration_yaml(file_path, cameras_by_id, world_frame='mocap_world'):
    parent = os.path.dirname(file_path)
    if parent:
        os.makedirs(parent, exist_ok=True)

    payload = {'world_frame': world_frame, 'cameras': {}}
    for cam_id in sorted(cameras_by_id.keys()):
        cam = cameras_by_id[cam_id]
        payload['cameras'][int(cam_id)] = {
            'resolution': [int(cam.resolution[0]), int(cam.resolution[1])],
            'intrinsic_matrix': cam.intrinsic_matrix.tolist(),
            'extrinsic_matrix': cam.extrinsic_matrix.tolist(),
            'pose': cam.pose.tolist(),
            'distortion_model': cam.distortion_model,
            'distortion_coefficients': cam.distortion_coefficients.tolist(),
        }

    with open(file_path, 'w', encoding='utf-8') as f:
        yaml.safe_dump(payload, f, sort_keys=False)


def load_calibration_yaml(file_path):
    import numpy as np
    from virtualmocap.vision.camera import Camera

    with open(file_path, 'r', encoding='utf-8') as f:
        data = yaml.safe_load(f)

    world_frame = data.get('world_frame', 'mocap_world')
    cameras = {}
    for raw_id, entry in data.get('cameras', {}).items():
        cam_id = int(raw_id)
        cameras[cam_id] = Camera(
            resolution=tuple(entry['resolution']),
            intrinsic_matrix=np.asarray(entry['intrinsic_matrix'], dtype=np.float64),
            extrinsic_matrix=np.asarray(entry['extrinsic_matrix'], dtype=np.float64),
            distortion_model=entry.get('distortion_model'),
            distortion_coefficients=np.asarray(
                entry.get('distortion_coefficients', [0.0, 0.0, 0.0, 0.0]), dtype=np.float64
            ),
        )
    return world_frame, cameras
