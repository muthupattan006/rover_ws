"""Tests against the real CAD export; skipped if it is not on this machine."""
import os
import xml.etree.ElementTree as ET

import numpy as np
import pytest
from rover_common import cad_urdf as cu

CAD = os.path.expanduser('~/rover_ws/remote/rover_bot')
URDF = os.path.join(CAD, 'urdf', 'rover_bot.urdf')
needs_cad = pytest.mark.skipif(not os.path.isfile(URDF), reason='CAD export not present')


def test_rotation_between_and_rpy_roundtrip():
    a = np.array([0.0, 0.0, 1.0])
    b = np.array([0.1, -0.2, 0.97]); b /= np.linalg.norm(b)
    R = cu.rotation_between(a, b)
    assert np.allclose(R @ a, b)
    from rover_common.transforms import rpy_to_matrix
    assert np.allclose(rpy_to_matrix(*cu.matrix_to_rpy(R)), R, atol=1e-9)


def test_stl_reader_rejects_empty(tmp_path):
    p = tmp_path / 'e.STL'
    p.write_bytes(b'\0' * 84)
    with pytest.raises(ValueError):
        cu.read_stl_vertices(str(p))


@pytest.fixture(scope='module')
def patched():
    text = open(URDF).read()
    return cu.patch_for_gazebo(text, CAD, suspension='bogie')


@needs_cad
def test_single_root_and_footprint(patched):
    root = ET.fromstring(patched[0].encode())
    links = {l.get('name') for l in root.findall('link')}
    children = {j.find('child').get('link') for j in root.findall('joint')}
    assert links - children == {'base_footprint'}


@needs_cad
def test_all_wheels_have_forward_positive_axis(patched):
    root = ET.fromstring(patched[0].encode())
    T = cu.link_transforms(root)
    for j in root.findall('joint'):
        if j.get('type') == 'continuous':
            axis = cu._vec(j.find('axis').get('xyz'))
            assert (T[j.find('child').get('link')][:3, :3] @ axis)[1] > 0.9


@needs_cad
def test_inertials_sane_and_total_mass_under_limit(patched):
    root = ET.fromstring(patched[0].encode())
    masses = [float(l.find('inertial/mass').get('value')) for l in root.findall('link')
              if l.find('inertial') is not None]
    assert all(0 < m < 10 for m in masses)
    assert sum(masses) < 80.0


@needs_cad
def test_collisions_are_primitives_only(patched):
    root = ET.fromstring(patched[0].encode())
    for l in root.findall('link'):
        for c in l.findall('collision'):
            assert c.find('geometry/mesh') is None


@needs_cad
def test_drive_plugin_pairs_front_to_rear(patched):
    _, info = patched
    assert len(info['pairs']) == 3
    assert 0.0 < info['spawn_z'] < 0.1     # root = base_footprint (on the ground) since 2026-12-21


@needs_cad
def test_suspension_locked_has_fixed_joints():
    text, _ = cu.patch_for_gazebo(open(URDF).read(), CAD, suspension='locked')
    root = ET.fromstring(text.encode())
    assert not [j for j in root.findall('joint') if j.get('type') == 'revolute']


@needs_cad
def test_bogie_mode_frees_only_bogies(patched):
    _, info = patched
    assert sorted(info['free_joints']) == ['bogie_left_joint', 'bogie_right_joint']


@needs_cad
def test_full_mode_frees_rockers_too():
    _, info = cu.patch_for_gazebo(open(URDF).read(), CAD, suspension='full')
    assert len(info['free_joints']) == 4


@needs_cad
def test_sensors_added(patched):
    root = ET.fromstring(patched[0].encode())
    names = {l.get('name') for l in root.findall('link')}
    assert {'camera_link', 'camera_optical_frame'} <= names
    types = {s.get('type') for s in root.iter('sensor')}
    assert types == {'depth', 'ray'}


@needs_cad
def test_new_camera_below_lidar_looking_down(patched):
    root = ET.fromstring(patched[0].encode())
    names = {l.get('name') for l in root.findall('link')}
    assert 'pycam' not in names and 'camera_clamp_link' in names
    T = cu.link_transforms(root)
    assert T['camera_link'][2, 3] < T['lidar'][2, 3] - 0.05           # below the LiDAR
    view = T['camera_optical_frame'][:3, :3] @ np.array([0.0, 0.0, 1.0])   # optical axis
    assert view[0] > 0.8 and view[2] < -0.2                           # forward and down


@needs_cad
def test_viewer_camera_swap():
    text = cu.to_file_uris(open(URDF).read(), CAD)
    root = ET.fromstring(cu.apply_camera_mount(text).encode())
    links = {l.get('name') for l in root.findall('link')}
    joints = [j.find('child').get('link') for j in root.findall('joint')]
    assert 'pycam' not in links and {'camera_link', 'camera_optical_frame'} <= links
    assert len(joints) == len(set(joints))


@needs_cad
def test_sand_adds_wheel_slip_for_every_wheel():
    text, info = cu.patch_for_gazebo(open(URDF).read(), CAD, wheel_slip={'longitudinal': 0.2, 'lateral': 0.2})
    root = ET.fromstring(text.encode())
    plug = [p for p in root.iter('plugin') if p.get('filename') == 'libWheelSlipPlugin.so']
    assert len(plug) == 1 and len(plug[0].findall('wheel')) == 6


POST_MOUNT = {'mount_style': 'post', 'xyz': [0.35, 0.0, 0.19], 'rpy': [0.0, 0.45, 0.0],
              'body_size': [0.025, 0.09, 0.025], 'post': {'shelf_top_z': 0.0125, 'width': 0.02}}


@needs_cad
def test_post_mount_replaces_lidar():
    text = open(URDF).read()
    urdf, info = cu.patch_for_gazebo(text, CAD, sensors={'lidar': False, 'remove_lidar_part': True,
                                                         'camera_mount': POST_MOUNT})
    root = ET.fromstring(urdf.encode())
    names = {l.get('name') for l in root.findall('link')}
    assert 'lidar' not in names and 'pycam' not in names
    assert {'camera_link', 'camera_clamp_link', 'camera_optical_frame'} <= names
    assert {s.get('type') for s in root.iter('sensor')} == {'depth'}
    T = cu.link_transforms(root)
    lens_above_ground = T['camera_link'][2, 3] - T['base_footprint'][2, 3]
    assert 0.5 < lens_above_ground < 0.6
    view = T['camera_optical_frame'][:3, :3] @ np.array([0.0, 0.0, 1.0])
    assert view[0] > 0.8 and view[2] < -0.3


@needs_cad
def test_viewer_post_mount_without_lidar():
    text = cu.to_file_uris(open(URDF).read(), CAD)
    root = ET.fromstring(cu.apply_camera_mount(text, POST_MOUNT, remove_lidar=True).encode())
    links = {l.get('name') for l in root.findall('link')}
    assert 'lidar' not in links and 'camera_link' in links


@needs_cad
def test_ar0144_stereo_pair():
    mount = dict(cu.CAMERA_MOUNT, stereo_baseline=0.052, body_size=[0.01772, 0.066, 0.030])
    sensors = {'camera_model': 'stereo', 'stereo_baseline': 0.052, 'camera_hfov': 1.1345, 'camera_width': 1280,
               'camera_height': 720, 'camera_rate': 30.0, 'image_noise': 0.0, 'lidar': False,
               'camera_mount': mount}
    urdf, _ = cu.patch_for_gazebo(open(URDF).read(), CAD, suspension='bogie', sensors=sensors)
    root = ET.fromstring(urdf.encode())
    sens = {s.get('name'): s for s in root.iter('sensor')}
    assert set(sens) == {'stereo'} and sens['stereo'].get('type') == 'multicamera'
    cams = {c.get('name'): c for c in sens['stereo'].iter('camera')}
    assert set(cams) == {'left', 'right'}
    for side, y in (('left', 0.026), ('right', -0.026)):
        c = cams[side]
        assert np.allclose([float(v) for v in c.find('pose').text.split()], [0, y, 0, 0, 0, 0])
        assert float(c.find('horizontal_fov').text) == 1.1345
        assert (c.find('image/width').text, c.find('image/height').text) == ('1280', '720')
        assert c.find('noise') is None                     # noise comes from the camera model node
    assert float(sens['stereo'].find('update_rate').text) == 30.0
    T = cu.link_transforms(root)
    d = T['camera_left_optical_frame'][:3, 3] - T['camera_right_optical_frame'][:3, 3]
    assert abs(np.linalg.norm(d) - 0.052) < 1e-9
    assert np.allclose(T['camera_left_optical_frame'][:3, :3], T['camera_right_optical_frame'][:3, :3])
    urdf_gt, _ = cu.patch_for_gazebo(open(URDF).read(), CAD, suspension='bogie',
                                     sensors=dict(sensors, stereo_gt_depth=True))
    names = {s.get('name') for s in ET.fromstring(urdf_gt.encode()).iter('sensor')}
    assert names == {'stereo', 'stereo_ground_truth'}


@needs_cad
def test_gemini_e_depth_and_color_sensors():
    mount = dict(cu.CAMERA_MOUNT, body_size=[0.0251, 0.0898, 0.0251])
    sensors = {'camera_model': 'gemini_e', 'camera_hfov': 1.3788, 'camera_width': 640, 'camera_height': 480,
               'camera_rate': 30.0, 'camera_near': 0.05, 'camera_far': 8.0, 'color_hfov': 1.4713,
               'color_width': 1280, 'color_height': 720, 'color_rate': 30.0, 'lidar': False,
               'camera_mount': mount}
    urdf, _ = cu.patch_for_gazebo(open(URDF).read(), CAD, suspension='bogie', sensors=sensors)
    root = ET.fromstring(urdf.encode())
    sens = {s.get('name'): s for s in root.iter('sensor')}
    assert set(sens) == {'gemini_depth', 'gemini_color'}
    d, c = sens['gemini_depth'], sens['gemini_color']
    assert d.get('type') == 'depth' and c.get('type') == 'camera'
    assert (d.find('camera/image/width').text, d.find('camera/image/height').text) == ('640', '480')
    assert (c.find('camera/image/width').text, c.find('camera/image/height').text) == ('1280', '720')
    assert float(d.find('camera/horizontal_fov').text) == 1.3788
    assert float(c.find('camera/horizontal_fov').text) == 1.4713
    remaps = {r.text for r in root.iter('remapping')}
    assert 'camera_depth/depth/image_raw:=camera/ideal/depth/image_raw' in remaps   # ideal -> depth model
    assert 'camera_color/image_raw:=camera/color/image_raw' in remaps
    for s in (d, c):
        assert s.find('plugin/frame_name').text == 'camera_optical_frame'
