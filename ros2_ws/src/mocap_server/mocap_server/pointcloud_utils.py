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

import struct


def pack_xyz_cloud(points_xyz, reprojection_errors=None, num_views=None):
    n_pts = len(points_xyz)
    if n_pts == 0:
        return b'', 20 if (reprojection_errors is not None or num_views is not None) else 12

    has_extras = reprojection_errors is not None or num_views is not None
    step = 20 if has_extras else 12
    buf = bytearray(n_pts * step)

    for idx, pt in enumerate(points_xyz):
        if has_extras:
            reproj = float(reprojection_errors[idx]) if reprojection_errors is not None else 0.0
            views = float(num_views[idx]) if num_views is not None else 0.0
            struct.pack_into(
                '<fffff', buf, idx * step, float(pt[0]), float(pt[1]), float(pt[2]), reproj, views
            )
        else:
            struct.pack_into('<fff', buf, idx * step, float(pt[0]), float(pt[1]), float(pt[2]))
    return bytes(buf), step


def unpack_xyz_cloud(data, point_step, count, offsets=(0, 4, 8), reproj_offset=None):
    points = []
    reproj_values = []
    ox, oy, oz = offsets
    for idx in range(count):
        base = idx * point_step
        x = struct.unpack_from('<f', data, base + ox)[0]
        y = struct.unpack_from('<f', data, base + oy)[0]
        z = struct.unpack_from('<f', data, base + oz)[0]
        points.append((x, y, z))
        if reproj_offset is not None:
            reproj_values.append(struct.unpack_from('<f', data, base + reproj_offset)[0])
    return points, reproj_values


def create_pointcloud2(points_xyz, stamp, frame_id, reprojection_errors=None, num_views=None):
    from sensor_msgs.msg import PointCloud2
    from sensor_msgs.msg import PointField

    data, step = pack_xyz_cloud(points_xyz, reprojection_errors, num_views)
    fields = [
        PointField(name='x', offset=0, datatype=PointField.FLOAT32, count=1),
        PointField(name='y', offset=4, datatype=PointField.FLOAT32, count=1),
        PointField(name='z', offset=8, datatype=PointField.FLOAT32, count=1),
    ]
    if step == 20:
        fields.append(
            PointField(name='reprojection_error', offset=12, datatype=PointField.FLOAT32, count=1)
        )
        fields.append(
            PointField(name='num_views', offset=16, datatype=PointField.FLOAT32, count=1)
        )

    msg = PointCloud2()
    msg.header.stamp = stamp
    msg.header.frame_id = frame_id
    msg.height = 1
    msg.width = len(points_xyz)
    msg.fields = fields
    msg.is_bigendian = False
    msg.point_step = step
    msg.row_step = step * msg.width
    msg.is_dense = True
    msg.data = data
    return msg


def read_pointcloud2(msg):
    field_offsets = {field.name: field.offset for field in msg.fields}
    if not all(axis in field_offsets for axis in ('x', 'y', 'z')):
        return [], []
    count = int(msg.width) * int(msg.height)
    if count == 0:
        return [], []
    offsets = (field_offsets['x'], field_offsets['y'], field_offsets['z'])
    reproj_offset = field_offsets.get('reprojection_error')
    return unpack_xyz_cloud(bytes(msg.data), int(msg.point_step), count, offsets, reproj_offset)
