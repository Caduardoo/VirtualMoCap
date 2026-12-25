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
import struct

import cv2
import numpy as np


BASE_CAMERA_MATRIX = np.array(
    [
        [-0.707106781, 0.5, -0.5, 2.5],
        [0.707106781, 0.5, -0.5, 2.5],
        [0.0, -0.707106781, -0.707106781, 2.5],
    ],
    dtype=np.float64,
)


def ring_camera_pose(camera_id, n_cameras):
    angle_rad = math.radians((360.0 / n_cameras) * camera_id)
    cos_a = math.cos(angle_rad)
    sin_a = math.sin(angle_rad)
    rot_z = np.array(
        [
            [cos_a, -sin_a, 0.0],
            [sin_a, cos_a, 0.0],
            [0.0, 0.0, 1.0],
        ],
        dtype=np.float64,
    )
    return np.vstack((rot_z @ BASE_CAMERA_MATRIX, np.array([0.0, 0.0, 0.0, 1.0])))


def pose_to_coppeliasim_matrix(pose):
    # CoppeliaSim vision sensors invert X and Y axes relative to optical frames.
    mat = np.copy(pose[:3, :4])
    mat[:, :2] *= -1.0
    return mat.ravel().tolist()


def coppeliasim_matrix_to_pose(matrix_12):
    mat = np.asarray(matrix_12, dtype=np.float64).reshape(3, 4)
    mat[:, :2] *= -1.0
    return np.vstack((mat, np.array([0.0, 0.0, 0.0, 1.0])))


def rotation_matrix_to_quaternion(rot):
    trace = rot[0, 0] + rot[1, 1] + rot[2, 2]
    if trace > 0.0:
        s = 0.5 / math.sqrt(trace + 1.0)
        w = 0.25 / s
        x = (rot[2, 1] - rot[1, 2]) * s
        y = (rot[0, 2] - rot[2, 0]) * s
        z = (rot[1, 0] - rot[0, 1]) * s
    elif rot[0, 0] > rot[1, 1] and rot[0, 0] > rot[2, 2]:
        s = 2.0 * math.sqrt(1.0 + rot[0, 0] - rot[1, 1] - rot[2, 2])
        w = (rot[2, 1] - rot[1, 2]) / s
        x = 0.25 * s
        y = (rot[0, 1] + rot[1, 0]) / s
        z = (rot[0, 2] + rot[2, 0]) / s
    elif rot[1, 1] > rot[2, 2]:
        s = 2.0 * math.sqrt(1.0 + rot[1, 1] - rot[0, 0] - rot[2, 2])
        w = (rot[0, 2] - rot[2, 0]) / s
        x = (rot[0, 1] + rot[1, 0]) / s
        y = 0.25 * s
        z = (rot[1, 2] + rot[2, 1]) / s
    else:
        s = 2.0 * math.sqrt(1.0 + rot[2, 2] - rot[0, 0] - rot[1, 1])
        w = (rot[1, 0] - rot[0, 1]) / s
        x = (rot[0, 2] + rot[2, 0]) / s
        y = (rot[1, 2] + rot[2, 1]) / s
        z = 0.25 * s
    return float(x), float(y), float(z), float(w)


def build_pointcloud2_bytes(points_xyz):
    if points_xyz is None or len(points_xyz) == 0:
        return b''
    pts = np.asarray(points_xyz, dtype=np.float32).reshape(-1, 3)
    buf = bytearray(len(pts) * 12)
    for idx, (x, y, z) in enumerate(pts):
        struct.pack_into('<fff', buf, idx * 12, float(x), float(y), float(z))
    return bytes(buf)


def project_world_points(points_xyz, camera):
    if points_xyz is None or len(points_xyz) == 0:
        return np.empty((0, 3), dtype=np.float32)

    pts = np.asarray(points_xyz, dtype=np.float64).reshape(-1, 3)
    pts_h = np.hstack((pts, np.ones((len(pts), 1), dtype=np.float64)))
    cam_pts = (camera.extrinsic_matrix @ pts_h.T).T
    visible = cam_pts[:, 2] > 1e-3
    if not np.any(visible):
        return np.empty((0, 3), dtype=np.float32)

    cam_pts = cam_pts[visible, :3]
    if camera.distortion_model == 'fisheye':
        rvec = np.zeros(3, dtype=np.float64)
        tvec = np.zeros(3, dtype=np.float64)
        uv, _ = cv2.fisheye.projectPoints(
            cam_pts.reshape(-1, 1, 3),
            rvec,
            tvec,
            camera.intrinsic_matrix,
            camera.distortion_coefficients,
        )
        uv = uv.reshape(-1, 2)
    elif camera.distortion_model == 'rational':
        rvec = np.zeros(3, dtype=np.float64)
        tvec = np.zeros(3, dtype=np.float64)
        uv, _ = cv2.projectPoints(
            cam_pts.reshape(-1, 1, 3),
            rvec,
            tvec,
            camera.intrinsic_matrix,
            camera.distortion_coefficients,
        )
        uv = uv.reshape(-1, 2)
    else:
        proj = (camera.intrinsic_matrix @ cam_pts.T).T
        uv = proj[:, :2] / proj[:, 2:3]

    w, h = camera.resolution
    in_bounds = (uv[:, 0] >= 0.0) & (uv[:, 0] < w) & (uv[:, 1] >= 0.0) & (uv[:, 1] < h)
    uv = uv[in_bounds]
    if len(uv) == 0:
        return np.empty((0, 3), dtype=np.float32)

    areas = np.full((len(uv), 1), 16.0, dtype=np.float32)
    return np.hstack((uv.astype(np.float32), areas))
