"""Prepare the SolidWorks-exported URDF (rover_bot) for viewing and for Gazebo Classic.

Pure Python (numpy + xml.etree), unit-testable, never modifies files on disk: every function
takes the URDF text and returns new text. The CAD export has known defects
(documentation/KNOWN_ISSUES.md); only the minimum needed to use it is changed:

view:    mesh paths -> file://, optional substitute mesh for an empty wheel1.STL
gazebo:  + wheel spin axes made consistent (forward = positive for all wheels),
         + invalid inertials replaced, + primitive collisions (the CAD meshes are far too heavy
           and unstable as collision shapes), + suspension joints freed (CAD limits are 0..0)
           or fixed, + a base_footprint frame, + friction, + diff-drive / joint-state plugins.
"""
import copy
import math
import os
import struct
import xml.etree.ElementTree as ET

import numpy as np

from rover_common.transforms import make_homogeneous, rpy_to_matrix

PKG_PREFIX = 'package://rover_bot/'
BROKEN_STL_BYTES = 200


# --------------------------------------------------------------------------- geometry helpers
def read_stl_vertices(path):
    """All triangle vertices (N, 3) of a BINARY STL. Raises ValueError if empty/truncated."""
    with open(path, 'rb') as f:
        data = f.read()
    if len(data) < 84:
        raise ValueError('empty or truncated STL: %s (%d bytes)' % (path, len(data)))
    n = struct.unpack('<I', data[80:84])[0]
    if n == 0 or len(data) < 84 + 50 * n:
        raise ValueError('malformed STL: %s' % path)
    arr = np.frombuffer(data, dtype=np.uint8, count=n * 50, offset=84).reshape(n, 50)
    return arr[:, 12:48].copy().view('<f4').reshape(-1, 3).astype(float)


def rotation_between(a, b):
    """Smallest rotation matrix taking unit vector a to unit vector b (Rodrigues)."""
    v = np.cross(a, b)
    c = float(np.dot(a, b))
    if np.linalg.norm(v) < 1e-12:
        return np.eye(3) if c > 0 else np.diag([1.0, -1.0, -1.0])
    vx = np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]])
    return np.eye(3) + vx + vx @ vx * (1.0 / (1.0 + c))


def matrix_to_rpy(r):
    """URDF fixed-axis rpy of rotation matrix r (R = Rz(yaw) Ry(pitch) Rx(roll))."""
    pitch = -math.asin(max(-1.0, min(1.0, r[2, 0])))
    return (math.atan2(r[2, 1], r[2, 2]), pitch, math.atan2(r[1, 0], r[0, 0]))


def _vec(text, default=(0.0, 0.0, 0.0)):
    return np.array([float(v) for v in text.split()]) if text else np.array(default, float)


def _origin(elem):
    o = elem.find('origin') if elem is not None else None
    if o is None:
        return np.zeros(3), np.zeros(3)
    return _vec(o.get('xyz')), _vec(o.get('rpy'))


def link_transforms(root):
    """4x4 pose of every link in the root link frame (joint angles = 0)."""
    by_child = {j.find('child').get('link'): j for j in root.findall('joint')}
    cache = {}

    def get(name):
        if name not in cache:
            if name not in by_child:
                cache[name] = np.eye(4)
            else:
                j = by_child[name]
                xyz, rpy = _origin(j)
                cache[name] = get(j.find('parent').get('link')) @ make_homogeneous(
                    rpy_to_matrix(*rpy), xyz)
        return cache[name]
    for link in root.findall('link'):
        get(link.get('name'))
    return cache


def _parse(text):
    return ET.fromstring(text.encode('utf-8'))


def _serialize(root):
    return ET.tostring(root, encoding='unicode')


def _mesh_path(visual):
    mesh = visual.find('geometry/mesh')
    name = mesh.get('filename')
    return name[len('file://'):] if name.startswith('file://') else name


def to_file_uris(urdf_text, cad_dir):
    """package://<any CAD package>/... -> file:///abs/cad_dir/... (no ROS package needed)."""
    import re
    return re.sub(r'package://[^/"]+/', 'file://%s/' % os.path.expanduser(cad_dir).rstrip('/'), urdf_text)


# --------------------------------------------------------------------------- wheel1 substitute
def _joint_axis(root, link):
    for j in root.findall('joint'):
        if j.find('child').get('link') == link:
            a = _vec(j.find('axis').get('xyz'))
            return a / np.linalg.norm(a)
    raise ValueError('no joint for link %s' % link)


def _substitute_wheel1(root, sub):
    """Draw wheel1 with mesh `sub`, tilted so it spins about wheel1's own joint axis
    (every CAD wheel mesh is built around its own joint axis, 1-2 deg apart)."""
    rpy = matrix_to_rpy(rotation_between(_joint_axis(root, sub), _joint_axis(root, 'wheel1')))
    for link in root.findall('link'):
        if link.get('name') == 'wheel1':
            visual = link.find('visual')
            visual.find('origin').set('rpy', '%.6f %.6f %.6f' % rpy)
            mesh = visual.find('geometry/mesh')
            mesh.set('filename', mesh.get('filename').replace('/meshes/wheel1.STL',
                                                              '/meshes/%s.STL' % sub))


def apply_wheel1_substitute(urdf_text, cad_dir, mode='auto'):
    """mode: 'auto' (only if wheel1.STL is empty), 'none', or 'wheel2'..'wheel6'.
    Returns (urdf_text, note or None). `urdf_text` must already use file:// paths."""
    cad_dir = os.path.expanduser(cad_dir)
    wheel1 = os.path.join(cad_dir, 'meshes', 'wheel1.STL')
    if mode == 'auto' and 'wheel1' not in urdf_text:     # only the old rover_bot export has wheel1
        return urdf_text, None
    if mode == 'auto':
        broken = (not os.path.isfile(wheel1)) or os.path.getsize(wheel1) < BROKEN_STL_BYTES
        mode = 'wheel2' if broken else 'none'
    if mode in ('', 'none'):
        return urdf_text, None
    root = _parse(urdf_text)
    _substitute_wheel1(root, mode)
    return _serialize(root), 'wheel1 drawn with %s.STL, tilted to the wheel1 axis (viewing workaround)' % mode


# --------------------------------------------------------------------------- gazebo
def _fmt(v):
    return ' '.join('%.6g' % x for x in v)


def _inertial_xml(mass, ixx, iyy, izz, com=(0, 0, 0)):
    return ET.fromstring(
        '<inertial><origin xyz="%s" rpy="0 0 0"/><mass value="%.6g"/>'
        '<inertia ixx="%.6g" ixy="0" ixz="0" iyy="%.6g" iyz="0" izz="%.6g"/></inertial>'
        % (_fmt(com), mass, ixx, iyy, izz))


def _replace_inertial(link, new):
    old = link.find('inertial')
    idx = list(link).index(old) if old is not None else 0
    if old is not None:
        link.remove(old)
    link.insert(idx, new)


def _mass(link):
    m = link.find('inertial/mass')
    return float(m.get('value')) if m is not None else 0.0


# Default camera mount; launch files pass the values from rover_config sensor_extrinsics.yaml.
CAMERA_MOUNT = {'xyz': [0.405, 0.0, -0.040], 'rpy': [0.0, 0.35, 0.0], 'body_size': [0.025, 0.090, 0.025],
                'clamp': {'shelf_underside_z': 0.007, 'flange_x': 0.360,
                          'flange_size': [0.050, 0.080, 0.004], 'thickness': 0.004}}


def _box_visual(xyz, rpy, size, rgba, name):
    return ('<visual><origin xyz="%s" rpy="%s"/><geometry><box size="%s"/></geometry>'
            '<material name="%s"><color rgba="%s"/></material></visual>'
            % (_fmt(xyz), _fmt(rpy), _fmt(size), name, _fmt(rgba)))


def _remove_cad_camera(root):
    """Drop the CAD 'pycam' link and joint (replaced by the new camera on its clamp)."""
    for tag, name in (('joint', 'pycam_joint'), ('link', 'pycam')):
        for e in root.findall(tag):
            if e.get('name') == name:
                root.remove(e)


def _remove_cad_lidar(root):
    """Drop the CAD 'lidar' part (the camera takes its place on the front shelf)."""
    for tag, name in (('joint', 'lidar_joint'), ('link', 'lidar')):
        for e in root.findall(tag):
            if e.get('name') == name or (tag == 'joint' and e.find('child') is not None
                                         and e.find('child').get('link') == 'lidar'):
                root.remove(e)


def _post_xml(xyz, R, m):
    """Vertical post from the top of the front shelf up to the underside of the camera body."""
    post = m['post']
    depth, _, height = m['body_size']
    bottom = xyz + R @ np.array([-depth / 2.0, 0.0, -height / 2.0])   # under the camera body
    z0, z1 = float(post['shelf_top_z']), float(bottom[2])
    w = float(post.get('width', 0.02))
    gray = [0.2, 0.2, 0.22, 1.0]
    base = ([float(bottom[0]), float(xyz[1]), z0 + 0.002], [0.05, 0.05, 0.004])
    col = ([float(bottom[0]), float(xyz[1]), (z0 + z1) / 2.0], [w, w, max(z1 - z0, 0.002)])
    return [_box_visual(base[0], (0, 0, 0), base[1], gray, 'clamp_grey'),
            _box_visual(col[0], (0, 0, 0), col[1], gray, 'clamp_grey')]


def _add_camera_mount(root, root_link, mount):
    """Camera holder + camera body + camera_link / camera_optical_frame.

    mount_style 'clamp': L-clamp hanging under the front shelf (2026-11-27 proposal).
    mount_style 'post':  post standing on the front shelf where the LiDAR was (2026-11-30).
    """
    m = dict(CAMERA_MOUNT, **(mount or {}))
    if m.get('mount_style', 'clamp') == 'bracket':
        # camera bolted to a vertical plate on a chassis face (chassis_frame7: back of the actuator tower)
        xyz, rpy = np.array(m['xyz'], float), np.array(m['rpy'], float)
        R = rpy_to_matrix(*rpy)
        depth, width, height = m['body_size']
        b = m.get('bracket', {})
        face_x, t = float(b.get('face_x', xyz[0])), float(b.get('thickness', 0.004))
        back = xyz + R @ np.array([-depth, 0.0, 0.0])
        gray = [0.2, 0.2, 0.22, 1.0]
        plate_x = face_x - np.sign(face_x - back[0]) * t / 2.0 if face_x != back[0] else face_x
        parts = [_box_visual([plate_x, xyz[1], back[2]], (0, 0, 0), [t, width, height + 0.03], gray, 'clamp_grey'),
                 _box_visual([(plate_x + back[0]) / 2.0, xyz[1], back[2] - height / 2.0], (0, 0, 0),
                             [max(abs(plate_x - back[0]), t), width * 0.6, t], gray, 'clamp_grey')]
        root.append(ET.fromstring(
            '<link name="camera_clamp_link"><inertial><origin xyz="%s"/><mass value="0.05"/>'
            '<inertia ixx="1e-4" ixy="0" ixz="0" iyy="1e-4" iyz="0" izz="1e-4"/></inertial>%s</link>'
            % (_fmt(back), ''.join(parts))))
        root.append(ET.fromstring(
            '<joint name="camera_clamp_joint" type="fixed"><parent link="%s"/><child link="camera_clamp_link"/>'
            '<origin xyz="0 0 0" rpy="0 0 0"/></joint>' % root_link))
        _add_camera_body(root, root_link, xyz, rpy, m['body_size'], m.get('stereo_baseline'))
        return
    if m.get('mount_style', 'clamp') == 'post':
        xyz, rpy = np.array(m['xyz'], float), np.array(m['rpy'], float)
        parts = _post_xml(xyz, rpy_to_matrix(*rpy), m)
        root.append(ET.fromstring(
            '<link name="camera_clamp_link"><inertial><origin xyz="%s"/><mass value="0.05"/>'
            '<inertia ixx="1e-4" ixy="0" ixz="0" iyy="1e-4" iyz="0" izz="1e-4"/></inertial>%s</link>'
            % (_fmt(xyz), ''.join(parts))))
        root.append(ET.fromstring(
            '<joint name="camera_clamp_joint" type="fixed"><parent link="%s"/><child link="camera_clamp_link"/>'
            '<origin xyz="0 0 0" rpy="0 0 0"/></joint>' % root_link))
        _add_camera_body(root, root_link, xyz, rpy, m['body_size'], m.get('stereo_baseline'))
        return
    xyz, rpy = np.array(m['xyz'], float), np.array(m['rpy'], float)
    clamp = dict(CAMERA_MOUNT['clamp'], **m.get('clamp', {}))
    depth, width, height = m['body_size']
    t = clamp['thickness']
    R = rpy_to_matrix(*rpy)
    fx, shelf = clamp['flange_x'], clamp['shelf_underside_z']
    back = xyz + R @ np.array([-depth, 0.0, 0.0])                 # centre of the camera back face
    plate_c = xyz + R @ np.array([-depth - t / 2.0, 0.0, 0.0])    # tilted back plate
    leg_x = float(plate_c[0] - t)                                 # vertical drop leg behind it
    leg_bottom = float(back[2])
    leg_h = shelf - t - leg_bottom
    flange = (np.array([fx, xyz[1], shelf - t / 2.0]), clamp['flange_size'])
    leg = (np.array([leg_x, xyz[1], leg_bottom + leg_h / 2.0]), [t, 0.06, leg_h])
    gray = [0.2, 0.2, 0.22, 1.0]
    clamp_xml = ['<link name="camera_clamp_link">',
                 '<inertial><origin xyz="%s"/><mass value="0.05"/><inertia ixx="1e-4" ixy="0" ixz="0" '
                 'iyy="1e-4" iyz="0" izz="1e-4"/></inertial>' % _fmt(flange[0])]
    clamp_xml += [_box_visual(flange[0], (0, 0, 0), flange[1], gray, 'clamp_grey'),
                  _box_visual(leg[0], (0, 0, 0), leg[1], gray, 'clamp_grey'),
                  _box_visual(plate_c, rpy, [t, 0.07, height], gray, 'clamp_grey')]
    # short bridge joining the leg to the tilted plate
    bridge_c = (leg[0][0] + plate_c[0]) / 2.0
    clamp_xml.append(_box_visual([bridge_c, xyz[1], back[2]], (0, 0, 0),
                                 [abs(plate_c[0] - leg_x) + t, 0.06, t], gray, 'clamp_grey'))
    clamp_xml.append('</link>')
    root.append(ET.fromstring(''.join(clamp_xml)))
    root.append(ET.fromstring(
        '<joint name="camera_clamp_joint" type="fixed"><parent link="%s"/><child link="camera_clamp_link"/>'
        '<origin xyz="0 0 0" rpy="0 0 0"/></joint>' % root_link))
    _add_camera_body(root, root_link, xyz, rpy, m['body_size'], m.get('stereo_baseline'))


def _add_camera_body(root, root_link, xyz, rpy, body_size, baseline=None):
    """camera_link (+ camera_optical_frame); with `baseline`, also camera_left/right_optical_frame
    (left lens at y = +baseline/2, right at -baseline/2 in camera_link; x forward)."""
    depth, width, height = body_size
    cam = ('<link name="camera_link"><inertial><origin xyz="%s"/><mass value="0.08"/><inertia ixx="1e-4" '
           'ixy="0" ixz="0" iyy="1e-4" iyz="0" izz="1e-4"/></inertial>%s%s</link>'
           % (_fmt([-depth / 2.0, 0, 0]),
              _box_visual([-depth / 2.0, 0, 0], (0, 0, 0), [depth, width, height], [0.75, 0.1, 0.1, 1.0], 'cam_red'),
              ''.join(_box_visual([0.0005, y, 0], (0, 0, 0), [0.001, 0.010, 0.010], [0.0, 0.0, 0.0, 1.0], 'lens_black')
                      for y in ((baseline / 2.0, -baseline / 2.0) if baseline else (0.025, -0.025)))))
    root.append(ET.fromstring(cam))
    root.append(ET.fromstring(
        '<joint name="camera_joint" type="fixed"><parent link="%s"/><child link="camera_link"/>'
        '<origin xyz="%s" rpy="%s"/></joint>' % (root_link, _fmt(xyz), _fmt(rpy))))
    root.append(ET.fromstring('<link name="camera_optical_frame"/>'))
    root.append(ET.fromstring(
        '<joint name="camera_optical_joint" type="fixed"><parent link="camera_link"/>'
        '<child link="camera_optical_frame"/><origin xyz="0 0 0" rpy="-1.5707963 0 -1.5707963"/></joint>'))
    if baseline:
        for side, y in (('left', baseline / 2.0), ('right', -baseline / 2.0)):
            root.append(ET.fromstring('<link name="camera_%s_optical_frame"/>' % side))
            root.append(ET.fromstring(
                '<joint name="camera_%s_optical_joint" type="fixed"><parent link="camera_link"/>'
                '<child link="camera_%s_optical_frame"/><origin xyz="0 %g 0" rpy="-1.5707963 0 -1.5707963"/>'
                '</joint>' % (side, side, y)))


def apply_camera_mount(urdf_text, mount=None, remove_lidar=False):
    """Remove pycam and add the camera holder + camera to a (file://-ised) CAD URDF; used by the viewer."""
    root = _parse(urdf_text)
    _remove_cad_camera(root)
    if remove_lidar:
        _remove_cad_lidar(root)
    children = {j.find('child').get('link') for j in root.findall('joint')}
    root_link = [l.get('name') for l in root.findall('link') if l.get('name') not in children
                 and l.get('name') != 'base_footprint'][0]
    _add_camera_mount(root, root_link, mount)
    return _serialize(root)


SENSOR_DEFAULTS = {'camera': True, 'camera_model': 'depth', 'stereo_baseline': 0.06, 'image_noise': 0.007,
                   'stereo_gt_depth': False,
                   'color_hfov': 1.4713, 'color_width': 1280, 'color_height': 720, 'color_rate': 30.0,
                   'camera_mount': None, 'camera_hfov': 1.50, 'camera_width': 424,
                   'camera_height': 240, 'camera_rate': 10.0, 'camera_near': 0.2, 'camera_far': 6.0,
                   'lidar': True, 'remove_lidar_part': False, 'lidar_rate': 7.0, 'lidar_samples': 360, 'lidar_range': 12.0}


def _sensor_xml(root, links, joints, root_link, T, s):
    """Simulated sensors: stereo-like depth camera at the CAD 'pycam' mount, 2D LiDAR on 'lidar'."""
    out = []
    if s['camera'] and s['camera_model'] == 'stereo':
        # Two synchronised colour cameras (left, right) in ONE multicamera sensor = rendered at the same
        # instant (like the real camera's same-frame output), lenses +-baseline/2 along camera_link y,
        # parallel optical axes, same FOV/resolution. Gazebo gives no depth: depth is computed from
        # the two images by stereo matching. Gazebo output is IDEAL and goes to camera/ideal/...; the
        # sim camera model (rover_simulation/stereo_camera_model) turns it into the published camera
        # stream (noise, exposure, distortion, correct frame ids and stereo calibration).
        b = s['stereo_baseline']
        cams = ''.join(
            '<camera name="%s"><pose>0 %g 0 0 0 0</pose><horizontal_fov>%g</horizontal_fov>'
            '<image><width>%d</width><height>%d</height><format>R8G8B8</format></image>'
            '<clip><near>0.05</near><far>50</far></clip>%s</camera>'
            % (side, y, s['camera_hfov'], s['camera_width'], s['camera_height'],
               '<noise><type>gaussian</type><mean>0</mean><stddev>%g</stddev></noise>' % s['image_noise']
               if s['image_noise'] > 0 else '')
            for side, y in (('left', b / 2.0), ('right', -b / 2.0)))
        remap = ''.join('<remapping>camera/%s/%s:=camera/ideal/%s/%s</remapping>' % (c, t, c, t)
                        for c in ('left', 'right') for t in ('image_raw', 'camera_info'))
        out.append(
            '<gazebo reference="camera_link"><sensor name="stereo" type="multicamera"><always_on>true</always_on>'
            '<update_rate>%g</update_rate><visualize>false</visualize>%s'
            '<plugin name="stereo_plugin" filename="libgazebo_ros_camera.so"><ros>%s</ros>'
            '<camera_name>camera</camera_name>'
            '<frame_name>camera_left_optical_frame</frame_name><hack_baseline>%g</hack_baseline>'
            '</plugin></sensor></gazebo>' % (s['camera_rate'], cams, remap, b))
        if s['stereo_gt_depth']:
            # TEST ONLY: perfect depth seen from the LEFT lens (same FOV/size) to score stereo depth
            # against. Never used by the rover's software.
            gt_remap = ''.join('<remapping>%s:=%s</remapping>' % r for r in (
                ('camera_gt/image_raw', 'camera/ground_truth/color/image_raw'),
                ('camera_gt/camera_info', 'camera/ground_truth/color/camera_info'),
                ('camera_gt/depth/image_raw', 'camera/ground_truth/depth/image_raw'),
                ('camera_gt/depth/camera_info', 'camera/ground_truth/depth/camera_info'),
                ('camera_gt/points', 'camera/ground_truth/points')))
            out.append(
                '<gazebo reference="camera_link"><sensor name="stereo_ground_truth" type="depth">'
                '<always_on>true</always_on><update_rate>%g</update_rate><visualize>false</visualize>'
                '<pose>0 %g 0 0 0 0</pose><camera><horizontal_fov>%g</horizontal_fov>'
                '<image><width>%d</width><height>%d</height><format>R8G8B8</format></image>'
                '<clip><near>0.05</near><far>50</far></clip></camera>'
                '<plugin name="stereo_gt_plugin" filename="libgazebo_ros_camera.so"><ros>%s</ros>'
                '<camera_name>camera_gt</camera_name><frame_name>camera_left_optical_frame</frame_name>'
                '<min_depth>0.05</min_depth><max_depth>50</max_depth></plugin></sensor></gazebo>'
                % (s['camera_rate'], b / 2.0, s['camera_hfov'], s['camera_width'], s['camera_height'], gt_remap))
    elif s['camera'] and s['camera_model'] == 'rgbd':
        # RGB-D (Aurora930 Pro): one Gazebo depth sensor = colour + depth with the same optics, frame
        # and timestamp. Gazebo output is IDEAL; the spec range/noise/dropout are applied downstream by
        # rover_simulation/aurora_depth_model (so the ideal stream stays available for comparison).
        remap = ''.join('<remapping>%s:=%s</remapping>' % r for r in (
            ('camera/image_raw', 'camera/color/image_raw'), ('camera/camera_info', 'camera/color/camera_info'),
            ('camera/depth/image_raw', 'camera/ideal/depth/image_raw'),
            ('camera/depth/camera_info', 'camera/ideal/depth/camera_info'),
            ('camera/points', 'camera/ideal/points')))
        out.append(
            '<gazebo reference="camera_link"><sensor name="rgbd" type="depth"><always_on>true</always_on>'
            '<update_rate>%g</update_rate><visualize>false</visualize><camera><horizontal_fov>%g</horizontal_fov>'
            '<image><width>%d</width><height>%d</height><format>R8G8B8</format></image>'
            '<clip><near>%g</near><far>%g</far></clip></camera>'
            '<plugin name="rgbd_plugin" filename="libgazebo_ros_camera.so"><ros>%s</ros><camera_name>camera</camera_name>'
            '<frame_name>camera_optical_frame</frame_name><min_depth>%g</min_depth><max_depth>%g</max_depth>'
            '</plugin></sensor></gazebo>' % (s['camera_rate'], s['camera_hfov'], s['camera_width'], s['camera_height'],
                                              s['camera_near'], s['camera_far'], remap,
                                              s['camera_near'], s['camera_far']))
    elif s['camera'] and s['camera_model'] == 'gemini_e':
        # Orbbec Gemini E (active stereo IR RGB-D): the depth and colour cameras have DIFFERENT optics
        # (depth H79 4:3, colour H84.3 16:9), so two Gazebo sensors. Depth sensor -> IDEAL depth on
        # camera/ideal/depth/... (rover_simulation depth model applies the datasheet range/precision);
        # its rendered RGB is NOT the colour camera and goes to camera/ideal/depth_view (debug only).
        # Colour camera -> camera/color/... Both at camera_optical_frame: the real colour<->depth
        # offset is not published; the device calibration provides it on the robot.
        remap = ''.join('<remapping>%s:=%s</remapping>' % r for r in (
            ('camera_depth/image_raw', 'camera/ideal/depth_view/image_raw'),
            ('camera_depth/camera_info', 'camera/ideal/depth_view/camera_info'),
            ('camera_depth/depth/image_raw', 'camera/ideal/depth/image_raw'),
            ('camera_depth/depth/camera_info', 'camera/ideal/depth/camera_info'),
            ('camera_depth/points', 'camera/ideal/points')))
        out.append(
            '<gazebo reference="camera_link"><sensor name="gemini_depth" type="depth"><always_on>true</always_on>'
            '<update_rate>%g</update_rate><visualize>false</visualize><camera><horizontal_fov>%g</horizontal_fov>'
            '<image><width>%d</width><height>%d</height><format>R8G8B8</format></image>'
            '<clip><near>%g</near><far>%g</far></clip></camera>'
            '<plugin name="gemini_depth_plugin" filename="libgazebo_ros_camera.so"><ros>%s</ros>'
            '<camera_name>camera_depth</camera_name><frame_name>camera_optical_frame</frame_name>'
            '<min_depth>%g</min_depth><max_depth>%g</max_depth></plugin></sensor></gazebo>'
            % (s['camera_rate'], s['camera_hfov'], s['camera_width'], s['camera_height'],
               s['camera_near'], s['camera_far'], remap, s['camera_near'], s['camera_far']))
        cremap = ''.join('<remapping>%s:=%s</remapping>' % r for r in (
            ('camera_color/image_raw', 'camera/color/image_raw'),
            ('camera_color/camera_info', 'camera/color/camera_info')))
        out.append(
            '<gazebo reference="camera_link"><sensor name="gemini_color" type="camera"><always_on>true</always_on>'
            '<update_rate>%g</update_rate><visualize>false</visualize><camera><horizontal_fov>%g</horizontal_fov>'
            '<image><width>%d</width><height>%d</height><format>R8G8B8</format></image>'
            '<clip><near>0.05</near><far>50</far></clip></camera>'
            '<plugin name="gemini_color_plugin" filename="libgazebo_ros_camera.so"><ros>%s</ros>'
            '<camera_name>camera_color</camera_name><frame_name>camera_optical_frame</frame_name>'
            '</plugin></sensor></gazebo>'
            % (s['color_rate'], s['color_hfov'], s['color_width'], s['color_height'], cremap))
    elif s['camera']:
        out.append(
            '<gazebo reference="camera_link"><sensor name="stereo_depth" type="depth"><always_on>true</always_on>'
            '<update_rate>%g</update_rate><visualize>false</visualize><camera><horizontal_fov>%g</horizontal_fov>'
            '<image><width>%d</width><height>%d</height><format>R8G8B8</format></image>'
            '<clip><near>%g</near><far>%g</far></clip></camera>'
            '<plugin name="stereo_depth_plugin" filename="libgazebo_ros_camera.so"><camera_name>camera</camera_name>'
            '<frame_name>camera_optical_frame</frame_name><min_depth>%g</min_depth><max_depth>%g</max_depth>'
            '</plugin></sensor></gazebo>' % (s['camera_rate'], s['camera_hfov'], s['camera_width'],
                                              s['camera_height'], s['camera_near'], s['camera_far'],
                                              s['camera_near'], s['camera_far']))
    if s['lidar'] and 'lidar' in links:
        out.append(
            '<gazebo reference="lidar"><sensor name="rplidar" type="ray"><always_on>true</always_on>'
            '<update_rate>%g</update_rate><visualize>false</visualize><ray><scan><horizontal>'
            '<samples>%d</samples><resolution>1</resolution><min_angle>-3.14159</min_angle>'
            '<max_angle>3.14159</max_angle></horizontal></scan><range><min>0.15</min><max>%g</max>'
            '<resolution>0.01</resolution></range><noise><type>gaussian</type><mean>0</mean>'
            '<stddev>0.01</stddev></noise></ray><plugin name="rplidar_plugin" filename="libgazebo_ros_ray_sensor.so">'
            '<ros><remapping>~/out:=scan_raw</remapping></ros><output_type>sensor_msgs/LaserScan</output_type>'
            '<frame_name>lidar</frame_name></plugin></sensor></gazebo>'
            % (s['lidar_rate'], s['lidar_samples'], s['lidar_range']))
    return out


# MPU6050-class IMU noise (datasheet typicals: gyro 0.005 deg/s/sqrt(Hz), accel 400 ug/sqrt(Hz)) at
# 50 Hz. Bias = residual AFTER a start-up calibration: an ASSUMPTION (raw MPU6050 offsets are far larger).
IMU_DEFAULTS = {'rate': 50.0, 'gyro_std': 6.2e-4, 'gyro_bias_std': 1.7e-3,
                'accel_std': 0.028, 'accel_bias_std': 0.05}


def _imu_xml(root, root_link, imu):
    """imu_link (fixed to the chassis) + Gazebo IMU sensor publishing /imu/data."""
    c = dict(IMU_DEFAULTS, **imu)
    xyz, rpy = c.get('xyz', [0, 0, 0]), c.get('rpy', [0, 0, 0])
    root.append(ET.fromstring('<link name="imu_link"><inertial><origin xyz="0 0 0"/><mass value="0.01"/>'
                              '<inertia ixx="1e-6" ixy="0" ixz="0" iyy="1e-6" iyz="0" izz="1e-6"/></inertial></link>'))
    root.append(ET.fromstring('<joint name="imu_joint" type="fixed"><parent link="%s"/><child link="imu_link"/>'
                              '<origin xyz="%s" rpy="%s"/></joint>' % (root_link, _fmt(xyz), _fmt(rpy))))
    def axis(std, bias):
        return ('<noise type="gaussian"><mean>0</mean><stddev>%g</stddev><bias_mean>0</bias_mean>'
                '<bias_stddev>%g</bias_stddev></noise>' % (std, bias))
    ang = ''.join('<%s>%s</%s>' % (a, axis(c['gyro_std'], c['gyro_bias_std']), a) for a in 'xyz')
    lin = ''.join('<%s>%s</%s>' % (a, axis(c['accel_std'], c['accel_bias_std']), a) for a in 'xyz')
    # the IMU link is lumped into the chassis by Gazebo; the sensor pose keeps its mounting offset
    return ('<gazebo reference="imu_link"><sensor name="mpu6050" type="imu"><always_on>true</always_on>'
            '<update_rate>%g</update_rate><imu><angular_velocity>%s</angular_velocity>'
            '<linear_acceleration>%s</linear_acceleration></imu>'
            '<plugin name="imu_plugin" filename="libgazebo_ros_imu_sensor.so"><ros><remapping>~/out:=imu/data_raw</remapping>'
            '</ros><frame_name>imu_link</frame_name><initial_orientation_as_reference>false</initial_orientation_as_reference>'
            '</plugin></sensor></gazebo>' % (c['rate'], ang, lin))


def _mechanism_xml(joints, mech):
    """ros2_control block: arm position (stands in for the linear actuator), drums one velocity."""
    out = ['<ros2_control name="mechanism" type="system"><hardware>'
           '<plugin>gazebo_ros2_control/GazeboSystem</plugin></hardware>']
    arm = mech.get('arm_joint')
    if arm:
        lim = joints[arm].find('limit')
        lo, hi = float(lim.get('lower')), float(lim.get('upper'))
        dyn = joints[arm].find('dynamics')
        if dyn is None:
            dyn = ET.SubElement(joints[arm], 'dynamics')
        dyn.set('damping', '5')
        out.append('<joint name="%s"><command_interface name="position"><param name="min">%g</param>'
                   '<param name="max">%g</param></command_interface><state_interface name="position">'
                   '<param name="initial_value">%g</param></state_interface></joint>'
                   % (arm, lo, hi, float(mech.get('arm_up', hi))))
    for d in mech.get('drum_joints', []):
        out.append('<joint name="%s"><command_interface name="velocity"/><state_interface name="position"/>'
                   '<state_interface name="velocity"/></joint>' % d)
    out.append('</ros2_control>')
    plug = ('<gazebo><plugin filename="libgazebo_ros2_control.so" name="gazebo_ros2_control">'
            '<parameters>%s</parameters></plugin></gazebo>' % mech['controllers_yaml'])
    return [''.join(out), plug]


def patch_for_gazebo(urdf_text, cad_dir, suspension='bogie', wheel1_substitute='auto',
                     mu=1.0, mu_lateral=0.35, tread_width=0.10, max_wheel_torque=25.0,
                     max_wheel_accel=4.0, odom_source=1, update_rate=50, sensors=None,
                     wheel_slip=None, publish_odom_tf=True, imu=None, ground_truth=False,
                     forward_yaw=0.0, mechanism=None, nav_base_height=None):
    """Return (urdf_text_for_gazebo, info). `urdf_text` is the original CAD URDF text.

    info: spawn_z (root height above ground for -z), wheel_joints, pairs, notes (list of str).
    forward_yaw: heading of the rover's FRONT (base_footprint x) in the CAD root frame. chassis_frame7:
      pi (the CAD +x end carries the mud drums; the camera end is the driving front).
    nav_base_height: None = camera/IMU extrinsics are in the CAD root frame (old rover_bot). A number h =
      they are in the robot's base_link as rover_description defines it (x = rover front, origin h above
      base_footprint); they are converted here to the CAD root frame they are attached to.
    mechanism: None, or {'arm_joint', 'drum_joints', 'controllers_yaml'}: those joints stay movable and
      are driven through gazebo_ros2_control (arm: position, drums: velocity); other non-wheel joints
      (actuator, differential bar) are fixed.
    """
    if suspension not in ('bogie', 'full', 'locked'):
        raise ValueError("suspension must be 'bogie', 'full' or 'locked'")
    notes = []
    s_cfg = dict(SENSOR_DEFAULTS, **(sensors or {}))
    text = to_file_uris(urdf_text, cad_dir)
    text, note = apply_wheel1_substitute(text, cad_dir, wheel1_substitute)
    if note:
        notes.append(note)
    root = _parse(text)
    _remove_cad_camera(root)
    notes.append('CAD pycam link removed (replaced by the camera on its own mount)')
    if not s_cfg['lidar'] and s_cfg['remove_lidar_part']:
        _remove_cad_lidar(root)
        notes.append('CAD lidar part removed (no LiDAR; camera on the front shelf)')
    links = {l.get('name'): l for l in root.findall('link')}
    joints = {j.get('name'): j for j in root.findall('joint')}
    child_joints = {j.find('child').get('link') for j in joints.values()}
    root_link = [n for n in links if n not in child_joints][0]
    T = link_transforms(root)

    # ---- wheels: spin axes, collision cylinders, friction ------------------------------------
    fwd = np.array([math.cos(forward_yaw), math.sin(forward_yaw), 0.0])   # rover front, CAD root frame
    lft = np.array([-math.sin(forward_yaw), math.cos(forward_yaw), 0.0])  # rover left
    cont = [j for j in joints.values() if j.get('type') == 'continuous']
    wheel_joints = [j for j in cont if 'wheel' in j.find('child').get('link')] or cont
    if len(wheel_joints) != 6:
        raise ValueError('expected 6 continuous wheel joints, found %d' % len(wheel_joints))
    wheels = []
    for j in wheel_joints:
        name = j.find('child').get('link')
        link = links[name]
        axis = _vec(j.find('axis').get('xyz'))
        axis /= np.linalg.norm(axis)
        R, centre = T[name][:3, :3], T[name][:3, 3]
        if (R @ axis) @ lft < 0:                 # make 'forward' = positive rotation for every wheel
            axis = -axis
            j.find('axis').set('xyz', _fmt(axis))
            notes.append('%s axis flipped so forward is positive' % j.get('name'))
        visual = link.find('visual')
        v = read_stl_vertices(_mesh_path(visual))
        vxyz, vrpy = _origin(visual)
        v = v @ rpy_to_matrix(*vrpy).T + vxyz
        mean = v.mean(axis=0)
        radius = float(np.max(np.linalg.norm(v - np.outer(v @ axis, axis), axis=1)))
        wheels.append({'joint': j.get('name'), 'link': name, 'axis': axis, 'R': R,
                       'centre': centre, 'radius': radius, 'mean': mean, 'elem': link})

    for link in links.values():                  # all mesh collisions out
        for c in link.findall('collision'):
            link.remove(c)

    gazebo_xml = []
    for w in wheels:
        r_col = rotation_between(np.array([0.0, 0.0, 1.0]), w['axis'])
        col = ET.fromstring(
            '<collision><origin xyz="%s" rpy="%s"/><geometry><cylinder radius="%.5f" length="%.5f"/>'
            '</geometry></collision>' % (_fmt(w['mean']), _fmt(matrix_to_rpy(r_col)),
                                         w['radius'], tread_width))
        link = w['elem']
        link.insert(list(link).index(link.find('visual')) + 1, col)
        # rolling direction = axis x up (in root frame) -> collision frame
        d_root = np.cross(w['R'] @ w['axis'], [0.0, 0.0, 1.0])     # = rover forward (any CAD yaw)
        d_col = r_col.T @ (w['R'].T @ (d_root / np.linalg.norm(d_root)))
        gazebo_xml.append(
            '<gazebo reference="%s"><mu1>%g</mu1><mu2>%g</mu2><fdir1>%s</fdir1><kp>500000</kp>'
            '<kd>100</kd><minDepth>0.001</minDepth><maxVel>0.5</maxVel></gazebo>'
            % (w['link'], mu, mu_lateral, _fmt(d_col)))

    # chassis collision: box around its mesh
    vis = links[root_link].find('visual')
    cv = read_stl_vertices(_mesh_path(vis))
    lo, hi = cv.min(axis=0), cv.max(axis=0)
    if s_cfg['lidar'] and 'lidar' in links:      # keep the LiDAR outside the chassis collision box
        lz = T['lidar'][2, 3]
        if lo[2] < lz < hi[2]:
            hi[2] = lz - 0.03
            notes.append('chassis collision box top lowered to %.3f m (below the LiDAR scan plane)' % hi[2])
    box = ET.fromstring('<collision><origin xyz="%s" rpy="0 0 0"/><geometry><box size="%s"/></geometry>'
                        '</collision>' % (_fmt((lo + hi) / 2.0), _fmt(hi - lo)))
    links[root_link].insert(list(links[root_link]).index(vis) + 1, box)

    # ---- inertials: replace invalid CAD values (wheel1 22.7 kg, pycam 55 kg) -------------------
    good = [w for w in wheels if _mass(w['elem']) < 5.0]
    template = min(good, key=lambda w: w['elem'].find('inertial/mass').get('value'))['elem']
    for w in wheels:
        if _mass(w['elem']) >= 5.0:
            _replace_inertial(w['elem'], copy.deepcopy(template.find('inertial')))
            notes.append('%s inertial replaced by a copy of %s (CAD value was invalid)'
                         % (w['link'], template.get('name')))
    for name, link in links.items():     # bogus CAD masses only (old export: pycam 55 kg); not a 12 kg chassis
        if name not in [w['link'] for w in wheels] and (_mass(link) >= 30.0 or (name == 'pycam' and _mass(link) >= 10.0)):
            cad_mass = _mass(link)
            _replace_inertial(link, _inertial_xml(0.1, 1e-4, 1e-4, 1e-4))
            notes.append('%s inertial replaced by 0.1 kg (CAD value %.0f kg was invalid)'
                         % (name, cad_mass))

    # ---- suspension --------------------------------------------------------------------------
    free_joints = []
    mech = dict(mechanism or {})
    mech_joints = ([mech['arm_joint']] if mech.get('arm_joint') else []) + list(mech.get('drum_joints', []))
    wheel_names = {w['joint'] for w in wheels}
    for j in joints.values():
        name = j.get('name')
        if name in wheel_names or name in mech_joints or j.get('type') == 'fixed':
            continue
        if j.get('type') in ('prismatic', 'continuous') or name.startswith(('actuator', 'front_arm', 'drum')):
            j.set('type', 'fixed')               # mechanism parts not simulated: frozen in the CAD pose
            for tag in ('axis', 'limit', 'dynamics'):
                e = j.find(tag)
                if e is not None:
                    j.remove(e)
            continue
        if j.get('type') != 'revolute':
            continue
        keep_fixed = (name in ('differential_rod_joint', 'diff_bar_joint') or suspension == 'locked' or
                      (suspension == 'bogie' and not name.startswith('bogie')))
        if keep_fixed:
            j.set('type', 'fixed')
            for tag in ('axis', 'limit', 'dynamics'):
                e = j.find(tag)
                if e is not None:
                    j.remove(e)
        else:                                    # CAD limits are 0..0 (exporter default)
            lim = j.find('limit')
            lim.set('lower', '-0.6')
            lim.set('upper', '0.6')
            lim.set('effort', '200')
            lim.set('velocity', '3')
            dyn = j.find('dynamics')
            if dyn is None:
                dyn = ET.SubElement(j, 'dynamics')
            dyn.set('damping', '10')
            dyn.set('friction', '1')
            free_joints.append(j.get('name'))
    notes.append({'bogie': 'bogie joints freed (+/-0.6 rad, damped), rockers fixed',
                  'full': 'rocker + bogie joints freed (needs a differential bar, otherwise the '
                          'body pitches freely)',
                  'locked': 'all suspension joints fixed'}[suspension])

    # ---- base_footprint ------------------------------------------------------------------------
    z_ground = min(w['centre'][2] - w['radius'] for w in wheels)
    centre = np.mean([w['centre'] for w in wheels], axis=0)
    p = np.array([centre[0], centre[1], z_ground])            # footprint origin in the CAD root frame
    Rz = np.array([fwd, lft, [0.0, 0.0, 1.0]])               # CAD root -> footprint axes
    root.insert(0, ET.fromstring('<link name="base_footprint"/>'))
    root.append(ET.fromstring(
        '<joint name="base_footprint_joint" type="fixed"><parent link="base_footprint"/>'
        '<child link="%s"/><origin xyz="%s" rpy="0 0 %s"/></joint>'
        % (root_link, _fmt(Rz @ (-p)), _fmt([-forward_yaw]))))
    if forward_yaw:
        notes.append('base_footprint x = CAD %+.0f deg (rover front = camera end)' % math.degrees(forward_yaw))

    # ---- plugins -----------------------------------------------------------------------------------
    side = lambda w: 'left' if w['centre'] @ lft > centre @ lft else 'right'   # noqa: E731
    left = sorted([w for w in wheels if side(w) == 'left'], key=lambda w: -(w['centre'] @ fwd))
    right = sorted([w for w in wheels if side(w) == 'right'], key=lambda w: -(w['centre'] @ fwd))
    if len(left) != 3 or len(right) != 3:
        raise ValueError('need 3 wheels per side, got %d left / %d right' % (len(left), len(right)))
    pairs = list(zip(left, right))
    drive = ['<plugin name="rover_diff_drive" filename="libgazebo_ros_diff_drive.so">',
             '<ros><namespace>/</namespace></ros>', '<update_rate>%d</update_rate>' % update_rate,
             '<num_wheel_pairs>3</num_wheel_pairs>']
    for l, r in pairs:
        drive += ['<left_joint>%s</left_joint>' % l['joint'], '<right_joint>%s</right_joint>' % r['joint']]
    drive += ['<wheel_separation>%.4f</wheel_separation>' % abs((l['centre'] - r['centre']) @ lft)
              for l, r in pairs]
    drive += ['<wheel_diameter>%.4f</wheel_diameter>' % (l['radius'] + r['radius']) for l, r in pairs]
    drive += ['<max_wheel_torque>%g</max_wheel_torque>' % max_wheel_torque,
              '<max_wheel_acceleration>%g</max_wheel_acceleration>' % max_wheel_accel,
              '<command_topic>cmd_vel</command_topic>', '<odometry_topic>odom</odometry_topic>',
              '<odometry_frame>odom</odometry_frame>', '<robot_base_frame>base_footprint</robot_base_frame>',
              '<odometry_source>%d</odometry_source>' % odom_source, '<publish_odom>true</publish_odom>',
              '<publish_odom_tf>%s</publish_odom_tf>' % ('true' if publish_odom_tf else 'false'), '<publish_wheel_tf>false</publish_wheel_tf>',
              '</plugin>']
    js = ['<plugin name="rover_joint_states" filename="libgazebo_ros_joint_state_publisher.so">',
          '<ros><namespace>/</namespace></ros>', '<update_rate>30</update_rate>']
    js += ['<joint_name>%s</joint_name>' % n for n in [w['joint'] for w in wheels] + free_joints + mech_joints]
    js += ['</plugin>']
    gazebo_xml.append('<gazebo>%s%s</gazebo>' % (''.join(drive), ''.join(js)))
    if mech_joints:
        gazebo_xml += _mechanism_xml(joints, mech)
        notes.append('mechanism: %s (position) and %s (one velocity command) via gazebo_ros2_control'
                     % (mech.get('arm_joint'), ', '.join(mech.get('drum_joints', []))))
    if nav_base_height is not None:
        Rf = rpy_to_matrix(0.0, 0.0, forward_yaw)          # footprint axes in the CAD root frame

        def to_root(xyz, rpy):
            x = p + Rf @ (np.array(xyz, float) + [0.0, 0.0, float(nav_base_height)])
            return [float(v) for v in x], [float(v) for v in matrix_to_rpy(Rf @ rpy_to_matrix(*rpy))]
        if s_cfg.get('camera_mount'):
            cm = dict(s_cfg['camera_mount'])
            cm['xyz'], cm['rpy'] = to_root(cm['xyz'], cm['rpy'])
            if 'bracket' in cm:
                face = to_root([cm['bracket']['face_x'], 0.0, 0.0], [0.0, 0.0, 0.0])[0][0]
                cm['bracket'] = dict(cm['bracket'], face_x=face)
            s_cfg['camera_mount'] = cm
        if imu is not None:
            imu = dict(imu)
            imu['xyz'], imu['rpy'] = to_root(imu['xyz'], imu['rpy'])
    if s_cfg['camera']:
        _add_camera_mount(root, root_link, s_cfg['camera_mount'])
    if wheel_slip:      # loose-sand approximation: Gazebo's WheelSlip model (not granular soil)
        total = sum(_mass(l) for l in root.findall('link'))
        per_wheel = total * 9.81 / len(wheels)
        parts = ['<plugin name="sand_wheel_slip" filename="libWheelSlipPlugin.so">']
        for w in wheels:
            parts.append('<wheel link_name="%s"><slip_compliance_lateral>%g</slip_compliance_lateral>'
                         '<slip_compliance_longitudinal>%g</slip_compliance_longitudinal>'
                         '<wheel_normal_force>%.1f</wheel_normal_force><wheel_radius>%.4f</wheel_radius></wheel>'
                         % (w['link'], wheel_slip.get('lateral', 0.1), wheel_slip.get('longitudinal', 0.1),
                            per_wheel, w['radius']))
        gazebo_xml.append('<gazebo>%s</plugin></gazebo>' % ''.join(parts))
        notes.append('sand: wheel slip compliance %.2f (long) / %.2f (lat), %.0f N per wheel'
                     % (wheel_slip.get('longitudinal', 0.1), wheel_slip.get('lateral', 0.1), per_wheel))
    gazebo_xml += _sensor_xml(root, links, joints, root_link, T, s_cfg)
    if imu is not None:
        gazebo_xml.append(_imu_xml(root, root_link, imu))
        notes.append('IMU (MPU6050-class noise) on imu_link -> /imu/data_raw (bias removed by gyro_bias_tracker)')
    if ground_truth:      # SCORING ONLY: true chassis pose in the world (= arena) frame
        gazebo_xml.append(
            '<gazebo><plugin name="ground_truth" filename="libgazebo_ros_p3d.so"><ros><remapping>odom:=ground_truth/odom'
            '</remapping></ros><body_name>%s</body_name><frame_name>world</frame_name><update_rate>20</update_rate>'
            '</plugin></gazebo>' % 'base_footprint')      # URDF root: Gazebo lumps the chassis into it
        notes.append('ground truth (scoring only) on /ground_truth/odom (base_footprint)')
    for g in gazebo_xml:
        root.append(ET.fromstring(g))

    info = {'spawn_z': 0.03, 'wheel_joints': [w['joint'] for w in wheels],
            'pairs': [(l['joint'], r['joint']) for l, r in pairs], 'free_joints': free_joints,
            'notes': notes}
    return _serialize(root), info
