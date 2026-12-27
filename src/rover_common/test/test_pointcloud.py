import numpy as np
from rover_common.pointcloud import cloud_to_xyz, xyz_to_cloud
from std_msgs.msg import Header


def test_roundtrip():
    pts = np.random.RandomState(0).rand(50, 3)
    out = cloud_to_xyz(xyz_to_cloud(pts, Header(frame_id='x')))
    assert np.allclose(out, pts.astype(np.float32))


def test_empty():
    assert cloud_to_xyz(xyz_to_cloud(np.zeros((0, 3)), Header())).shape == (0, 3)


def test_xyzrgb_layout():
    from rover_common.pointcloud import xyzrgb_to_cloud
    m = xyzrgb_to_cloud([[1.0, 2.0, 3.0]], [[255, 128, 1]], Header())
    assert m.point_step == 16 and [f.name for f in m.fields] == ['x', 'y', 'z', 'rgb']
    assert int(np.frombuffer(bytes(m.data), '<u4')[3]) == (255 << 16) | (128 << 8) | 1
    assert np.allclose(cloud_to_xyz(m), [[1.0, 2.0, 3.0]])
