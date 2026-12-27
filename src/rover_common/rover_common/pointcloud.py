"""Fast numpy <-> sensor_msgs/PointCloud2 conversion for XYZ float32 clouds."""
import numpy as np
from sensor_msgs.msg import PointCloud2, PointField

_XYZ_FIELDS = [
    PointField(name='x', offset=0, datatype=PointField.FLOAT32, count=1),
    PointField(name='y', offset=4, datatype=PointField.FLOAT32, count=1),
    PointField(name='z', offset=8, datatype=PointField.FLOAT32, count=1),
]


def xyz_to_cloud(points, header):
    """Pack an (N, 3) array into an unorganized PointCloud2 (x, y, z float32)."""
    pts = np.ascontiguousarray(np.asarray(points, dtype=np.float32).reshape(-1, 3))
    msg = PointCloud2()
    msg.header = header
    msg.height = 1
    msg.width = pts.shape[0]
    msg.fields = list(_XYZ_FIELDS)
    msg.is_bigendian = False
    msg.point_step = 12
    msg.row_step = 12 * pts.shape[0]
    msg.is_dense = True
    msg.data = pts.tobytes()
    return msg


def cloud_to_xyz(msg):
    """Extract an (N, 3) float64 array of finite x, y, z from a PointCloud2."""
    offsets = {f.name: f.offset for f in msg.fields}
    for name in ('x', 'y', 'z'):
        if name not in offsets:
            raise ValueError('PointCloud2 has no %r field' % name)
    n = msg.width * msg.height
    if n == 0:
        return np.zeros((0, 3))
    dtype = np.dtype({
        'names': ['x', 'y', 'z'],
        'formats': ['<f4', '<f4', '<f4'] if not msg.is_bigendian else ['>f4'] * 3,
        'offsets': [offsets['x'], offsets['y'], offsets['z']],
        'itemsize': msg.point_step,
    })
    raw = np.frombuffer(bytes(msg.data), dtype=dtype, count=n)
    pts = np.stack([raw['x'], raw['y'], raw['z']], axis=1).astype(np.float64)
    return pts[np.all(np.isfinite(pts), axis=1)]


def xyzrgb_to_cloud(points, rgb, header):
    """(N,3) points + (N,3) uint8 RGB -> PointCloud2 with the packed 'rgb' field RViz expects."""
    pts = np.asarray(points, dtype=np.float32).reshape(-1, 3)
    c = np.asarray(rgb, dtype=np.uint32).reshape(-1, 3)
    data = np.zeros(len(pts), dtype=[('x', '<f4'), ('y', '<f4'), ('z', '<f4'), ('rgb', '<u4')])
    data['x'], data['y'], data['z'] = pts[:, 0], pts[:, 1], pts[:, 2]
    data['rgb'] = (c[:, 0] << 16) | (c[:, 1] << 8) | c[:, 2]
    msg = PointCloud2()
    msg.header = header
    msg.height, msg.width = 1, len(pts)
    msg.fields = list(_XYZ_FIELDS) + [PointField(name='rgb', offset=12, datatype=PointField.FLOAT32, count=1)]
    msg.is_bigendian = False
    msg.point_step, msg.row_step = 16, 16 * len(pts)
    msg.is_dense = True
    msg.data = data.tobytes()
    return msg
