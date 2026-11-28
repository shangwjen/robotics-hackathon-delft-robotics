#!/usr/bin/env python3
"""Offline tests for cam2robot + o3r (numpy only, no robot, no camera).

    python3 test_cam2robot.py            # or: pytest test_cam2robot.py
"""
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import cam2robot as c2r  # noqa: E402
import o3r  # noqa: E402
import wrist  # noqa: E402

RNG = np.random.default_rng(42)


def rand_R():
    return c2r.so3_exp(RNG.normal(size=3) * 1.5)


def rand_T(scale=300.0):
    return c2r.to_T(rand_R(), RNG.normal(size=3) * scale)


def noisy(T, mm=0.3, deg=0.1):
    return c2r.to_T(c2r.so3_exp(RNG.normal(size=3) * math.radians(deg)) @ T[:3, :3], T[:3, 3] + RNG.normal(size=3) * mm)


def err(T1, T2):
    return float(np.linalg.norm(T1[:3, 3] - T2[:3, 3])), c2r.angle_between(T1[:3, :3], T2[:3, :3])


def gui_zyz(a, b, c):   # copy of robot_gui.zyz_matrix: our convention must match the panel's
    a, b, c = (math.radians(v) for v in (a, b, c))
    ca, sa, cb, sb, cc, sc = math.cos(a), math.sin(a), math.cos(b), math.sin(b), math.cos(c), math.sin(c)
    return np.array([[ca * cb * cc - sa * sc, -ca * cb * sc - sa * cc, ca * sb],
                     [sa * cb * cc + ca * sc, -sa * cb * sc + ca * cc, sa * sb],
                     [-sb * cc, sb * sc, cb]])


# ------------------------------------------------------------------------------ fake robot
class FakeRobot:
    """Enough of m1013_api to run plans: same workspace box and step cap as the panel."""

    def __init__(self, posx=(550, 0, 750, 0, 180, 0), target='real', max_step=150.0):
        self.posx, self.target, self.max_step = [float(v) for v in posx], target, max_step
        self.moves, self.vac = [], False
        self.ws = ([-1100, -1100, 100], [1100, 1100, 1300])

    def status(self):
        return {'state_name': 'STANDBY', 'posx': list(self.posx), 'connected': True, 'data_age': 0.1}

    def position(self):
        return list(self.posx)

    def is_ready(self):
        return True

    def limits(self):
        return {'target': self.target, self.target: {'max_step_mm': self.max_step}}

    def movel(self, pose, vel=30, acc=60):
        d = math.dist(pose[:3], self.posx[:3])
        assert d <= self.max_step + 1e-6, f'step {d:.1f} mm > cap'
        assert all(l <= v <= h for v, l, h in zip(pose[:3], *self.ws)), 'outside box'
        self.moves.append((list(pose), vel))
        self.posx = list(pose)

    def vacuum(self, on):
        self.vac = bool(on)

    def movej(self, joints, vel=10, acc=20):
        self.moves.append((['J'] + list(joints), vel))
        self.jnt = [float(j) for j in joints]
        if list(joints) == [0, 0, 90, 0, 90, 0]:       # rough M1013 home: flange pointing down
            self.posx = [600.0, 34.5, 800.0, 0.0, 180.0, 0.0]   # (fake FK; only needs to be in the box)
        elif list(joints) == [0, 0, 90, 0, 0, 0]:      # flange pointing forward (horizontal)
            self.posx = [700.0, 34.5, 800.0, 0.0, 90.0, 90.0]


# ------------------------------------------------------------------------------ tests
def test_zyz_matches_panel_and_roundtrips():
    for _ in range(200):
        a, b, c = RNG.uniform(-180, 180), RNG.uniform(1, 179), RNG.uniform(-180, 180)
        R = c2r.zyz_to_R(a, b, c)
        assert np.allclose(R, gui_zyz(a, b, c))
        assert np.allclose(c2r.zyz_to_R(*c2r.R_to_zyz(R)), R, atol=1e-9)
    for b in (0.0, 180.0):   # gimbal lock: only the rotation must survive
        R = c2r.zyz_to_R(37, b, -12)
        assert np.allclose(c2r.zyz_to_R(*c2r.R_to_zyz(R)), R, atol=1e-9)
    # tool pointing down: flange z axis = -Z base, cup 150 mm below the flange
    assert np.allclose(c2r.cup_point([550, -350, 530, 0, 180, 0]), [550, -350, 380])


def test_quat_rvec_pose():
    for _ in range(100):
        R = rand_R()
        assert np.allclose(c2r.quat_to_R(c2r.R_to_quat(R)), R, atol=1e-9)
        assert np.allclose(c2r.rvec_to_R(c2r.R_to_rvec(R)), R, atol=1e-9)
    R180 = c2r.rot_x(180)
    assert np.allclose(c2r.rvec_to_R(c2r.R_to_rvec(R180)), R180, atol=1e-6)
    T = c2r.pose([0.1, 0.2, 0.3], quat=[0, 0, 0, 1])
    assert np.allclose(T[:3, 3], [100, 200, 300])
    assert np.allclose(c2r.inv_T(T) @ T, np.eye(4))


def _hand_eye_case(mount):
    X = rand_T(80)                         # unknown: T_flange_cam or T_base_cam
    K = rand_T(400)                        # the fixed thing: T_base_target / T_flange_target
    F, C = [], []
    for _ in range(12):
        f = c2r.to_T(rand_R(), [RNG.uniform(300, 700), RNG.uniform(-400, 400), RNG.uniform(400, 900)])
        if mount == 'eye_in_hand':        # F X C = K  ->  C = inv(X) inv(F) K
            c = c2r.inv_T(X) @ c2r.inv_T(f) @ K
        else:                              # inv(F) X C = K  ->  C = inv(X) F K
            c = c2r.inv_T(X) @ f @ K
        F.append(c2r.T_to_posx(f))
        C.append(noisy(c))
    cal = c2r.calibrate_hand_eye(F, C, mount)
    e_mm, e_deg = err(cal.T, X)
    assert e_mm < 2.0 and e_deg < 0.3, (mount, e_mm, e_deg)
    assert cal.residual_mm < 3.0


def test_hand_eye_both_mounts():
    _hand_eye_case('eye_in_hand')
    _hand_eye_case('fixed')


def test_point_calibration_both_mounts(tmp='/tmp/c2r_calib.json'):
    X = rand_T(500)
    base = np.column_stack([RNG.uniform(300, 800, 8), RNG.uniform(-600, 0, 8), RNG.uniform(300, 420, 8)])
    cam = (c2r.inv_T(X)[:3, :3] @ base.T).T + c2r.inv_T(X)[:3, 3] + RNG.normal(size=(8, 3)) * 1.0
    cal = c2r.calibrate_points(cam / 1000, base, 'fixed', unit='m')
    assert err(cal.T, X)[0] < 3 and cal.residual_mm < 3
    cal.save(tmp)
    assert np.allclose(c2r.Calibration.load(tmp).T, cal.T)
    # eye in hand: one fixed point seen from 6 flange poses
    Xh, pt = rand_T(60), np.array([600.0, -300.0, 380.0])
    F, cams = [], []
    for _ in range(6):
        f = c2r.to_T(c2r.zyz_to_R(RNG.uniform(-60, 60), 180 + RNG.uniform(-25, 25), RNG.uniform(-30, 30)),
                     [RNG.uniform(450, 750), RNG.uniform(-450, -150), RNG.uniform(650, 850)])
        q = c2r.inv_T(f @ Xh) @ np.append(pt, 1)
        F.append(c2r.T_to_posx(f))
        cams.append(q[:3] + RNG.normal(size=3) * 0.5)
    cal = c2r.calibrate_points(cams, [pt] * 6, 'eye_in_hand', flange_posx=F)
    assert max(c2r.point_errors(cal, cams, [pt] * 6, F)) < 3


def test_cam_to_base_eye_in_hand():
    X = rand_T(60)
    f = [500, -200, 700, 10, 170, -20]
    obj = c2r.to_T(c2r.rot_z(30), [520, -260, 380])
    cam_obj = c2r.inv_T(c2r.posx_to_T(f) @ X) @ obj
    assert np.allclose(c2r.cam_to_base(cam_obj, c2r.Calibration('eye_in_hand', X), f), obj, atol=1e-6)


def _picker(**over):
    cfg = c2r.PickConfig(**over)
    cal = c2r.Calibration.manual('fixed', T=np.eye(4))     # camera frame == base frame for planning tests
    rob = FakeRobot()
    return c2r.Picker(cfg, cal, robot=rob, log=lambda *a: None), rob


def test_plan_nominal_and_execute_with_step_cap():
    pk, rob = _picker()
    obj = c2r.to_T(c2r.rot_z(100), [600, -300, 385])        # camera says 5 mm high: uses table height
    plan = pk.plan(base_T_obj=obj)
    touch = [s for s in plan.steps if s.name == 'Touch brick'][0]
    assert np.allclose(touch.posx[:3], [600, -300, 300 + 80 + 150])
    assert abs(plan.tool_yaw_deg - (-80)) < 1e-6            # 100 deg brick -> -80 (180 symmetry, nearest to 0)
    pk.execute(plan)
    assert rob.vac is False and len(rob.moves) > 10          # long moves were split into <= 150 mm
    assert np.allclose(rob.posx[:3], [550, 350, 300 + 80 + 20 + 100 + 150])


def _refused(pk, obj, word):
    try:
        pk.plan(base_T_obj=obj)
    except c2r.Unsafe as e:
        assert word in e.reason, e.reason
        return
    raise AssertionError(f'expected refusal containing {word!r}')


def test_plan_refusals():
    pk, rob = _picker()
    _refused(pk, c2r.to_T(c2r.rot_x(30), [600, -300, 380]), 'tilted')
    _refused(pk, c2r.to_T(None, [600, -300, 460]), 'check the calibration')
    _refused(pk, c2r.to_T(None, [100, 300, 380]), 'pick region')
    pk2, _ = _picker(pick_xy_mm=[1050, -350], pick_region_mm=100)
    _refused(pk2, c2r.to_T(None, [1100, -350, 380]), 'reach')
    pk3, _ = _picker(z_source='camera')
    _refused(pk3, c2r.to_T(None, [600, -300, 300]), 'into the table')
    try:
        pk.plan(c2r.to_T(None, [np.nan, 0, 0]))
        raise AssertionError('NaN accepted')
    except c2r.Unsafe:
        pass
    assert rob.moves == []                                   # nothing ever moved


def test_step_by_step_go_pick_drop():
    pk, rob = _picker()
    pk.go_to_brick(base_T_obj=c2r.to_T(None, [600, -300, 380]))
    assert np.allclose(rob.posx[:3], [600, -300, 380 + 100 + 150]) and rob.vac is False   # hovering
    try:
        pk.drop()
        raise AssertionError('drop without pick')
    except c2r.Unsafe:
        pass
    rob.posx[0] += 30                                       # someone jogged it: pick must refuse
    try:
        pk.pick()
        raise AssertionError('picked after a jog')
    except c2r.Unsafe as e:
        assert 'moved since' in e.reason
    rob.posx[0] -= 30
    pk.pick()
    assert rob.vac is True and abs(rob.posx[2] - 750) < 1e-6
    pk.drop()
    assert rob.vac is False and np.allclose(rob.posx[:2], [550, 350])


def test_start_from_upright_pose_goes_to_ready_first():
    pk, rob = _picker()
    rob.posx = [0.0, 34.5, 1452.5, 0.0, 0.0, 0.0]           # all joints 0: arm straight up, above the box
    plan = pk.plan(base_T_obj=c2r.to_T(None, [550, -350, 380]))
    assert plan.steps[0].kind == 'joints' and plan.warnings
    pk.go_to_brick(base_T_obj=c2r.to_T(None, [550, -350, 380]))
    assert rob.moves[0][0][0] == 'J'
    assert np.allclose(rob.posx[:3], [550, -350, 630])


def test_tool_down_reported_as_b_minus_180_needs_no_ready_move():
    pk, rob = _picker()
    rob.posx = [549.5, -351.1, 631.0, 171.7, -180.0, 171.5]   # how the controller reports the hover pose
    plan = pk.plan(base_T_obj=c2r.to_T(None, [550, -350, 380]))
    assert plan.steps[0].kind == 'move' and not plan.warnings


# ---- the real two-cup bracket: cups point sideways from the flange (flange axis horizontal)
BRACKET_TCP = [0.0, -95.0, 60.0] + c2r.R_to_zyz(c2r.rot_x(90))   # TCP z = flange -Y, cup line = flange X


def _bracket_picker():
    pk, rob = _picker(tcp_mm=BRACKET_TCP, ready_joints_deg=[0, 0, 90, 0, 0, 0])
    return pk, rob


def test_bracket_plan_puts_cup_midpoint_on_brick_with_cup_line_along_long_side():
    pk, rob = _bracket_picker()
    rob.posx = pk.flange_for([550, 0, 700], 0)              # start: cups down, somewhere above
    obj = c2r.to_T(c2r.rot_z(35), [560, -340, 380])        # brick long side at 35 deg
    plan = pk.plan(base_T_obj=obj)
    touch = [s for s in plan.steps if s.name == 'Touch brick'][0]
    T = pk.tcp_of(touch.posx)
    assert np.allclose(T[:3, 3], [560, -340, 380], atol=1e-6)
    assert T[2, 2] < -0.9999                                # cups face straight down
    cup_line = math.degrees(math.atan2(T[1, 0], T[0, 0]))
    assert min(abs(c2r.wrap180(cup_line - 35)), abs(c2r.wrap180(cup_line - 215))) < 1e-6
    assert abs(touch.posx[4] - 90) < 30                     # flange roughly horizontal, as in the photos
    pk.execute(plan)                                         # every flange step <= 150 mm (FakeRobot asserts)
    assert np.allclose(pk.tcp_of(rob.posx)[:3, 3], [550, 350, 300 + 80 + 20 + 100], atol=1e-6)


def test_bracket_ready_pose_must_point_cups_down():
    pk, rob = _picker(tcp_mm=BRACKET_TCP)                   # ready = home [0,0,90,0,90,0]: flange down
    rob.posx = [0.0, 34.5, 1452.5, 0.0, 0.0, 0.0]
    try:
        pk.go_to_brick(base_T_obj=c2r.to_T(None, [550, -350, 380]))
        raise AssertionError('went on with the cups pointing sideways')
    except c2r.Unsafe as e:
        assert 'ready_joints_deg' in e.reason, e.reason
    assert all(m[0][0] == 'J' for m in rob.moves)           # only the joint move happened


def test_tcp_pivot_and_flat_teaching():
    X = c2r.as_T(BRACKET_TCP)
    q = np.array([600.0, -200.0, 320.0])
    F = []
    for _ in range(5):                                       # same point touched from 5 wrist angles
        R = c2r.tcp_down_R(RNG.uniform(-90, 90)) @ c2r.so3_exp(RNG.normal(size=3) * 0.4)
        Ttcp = c2r.to_T(R, q)
        F.append(c2r.T_to_posx(noisy(Ttcp @ c2r.inv_T(X), mm=0.3, deg=0.05)))
    p, q_est, rms = c2r.calibrate_tcp_pivot(F)
    assert np.linalg.norm(np.array(p) - X[:3, 3]) < 2 and np.linalg.norm(np.array(q_est) - q) < 2 and rms < 2
    flat = c2r.T_to_posx(c2r.to_T(c2r.tcp_down_R(0), [500, 0, 380]) @ c2r.inv_T(X))
    tcp = c2r.tcp_from_flat(flat, p, cup_line_yaw_deg=0)
    assert c2r.angle_between(c2r.as_T(tcp)[:3, :3], X[:3, :3]) < 1e-6


# ---- wrist camera (eye-in-hand)
X_WRIST = c2r.to_T(c2r.rot_y(-90), [70.0, 0.0, 50.0])     # camera 70 mm off-axis, looking along flange +Z


def _wrist_setup(calib_T=X_WRIST, brick=(575.0, -330.0, 25.0), fov=o3r.FOV['O3R225']):
    cfg = c2r.PickConfig(brick_length_mm=200, brick_width_mm=100)
    rob = FakeRobot(posx=(0.0, 34.5, 1452.5, 0.0, 0.0, 0.0))          # starts upright, like the sim
    grab = wrist.sim_grabber(rob, X_WRIST, brick[:2], brick[2], fov=fov)
    wp = wrist.WristPicker(cfg, c2r.Calibration('eye_in_hand', calib_T), grab, robot=rob, log=lambda *a: None)
    return wp, rob, grab


def _hover_error(wp, rob, brick):
    T = wp.tcp_of(rob.posx)
    e = math.dist(T[:2, 3], brick[:2])
    yaw = math.degrees(math.atan2(T[1, 0], T[0, 0]))
    ey = min(abs(c2r.wrap180(yaw - brick[2])), abs(c2r.wrap180(yaw - brick[2] - 180)))
    return e, ey, T[2, 3]


def test_wrist_find_and_hover_both_cameras():
    for fov in o3r.FOV.values():
        brick = (575.0, -330.0, 25.0)
        wp, rob, _ = _wrist_setup(brick=brick, fov=fov)
        wp.find_and_hover()
        e, ey, z = _hover_error(wp, rob, brick)
        assert e < 5 and ey < 3 and abs(z - (380 + 100)) < 1e-6, (fov, e, ey, z)
        assert rob.vac is False


def test_wrist_auto_calibration_then_pick():
    brick = (550.0, -350.0, 0.0)
    wp, rob, grab = _wrist_setup(calib_T=c2r.to_T(None, [0, 0, 1]), brick=brick)   # calibration unknown yet
    cal, rec = wrist.calibrate_wrist(wp, grab, [550.0, -350.0, 380.0], log=lambda *a: None)
    e_mm, e_deg = err(cal.T, X_WRIST)
    assert e_mm < 10 and e_deg < 2 and cal.residual_mm < 5, (e_mm, e_deg, cal)
    brick2 = (590.0, -310.0, -40.0)                          # a new brick somewhere else
    grab2 = wrist.sim_grabber(rob, X_WRIST, brick2[:2], brick2[2])
    wp2 = wrist.WristPicker(wp.cfg, cal, grab2, robot=rob, log=lambda *a: None)
    wp2.find_and_hover()
    e, ey, _ = _hover_error(wp2, rob, brick2)
    assert e < 8 and ey < 3, (e, ey)
    wp2.pick()
    wp2.drop()
    assert rob.vac is False


def test_wrist_calibration_skips_an_unreachable_pose():
    brick = (550.0, -350.0, 0.0)
    wp, rob, grab = _wrist_setup(calib_T=c2r.to_T(None, [0, 0, 1]), brick=brick)
    real_movel, calls = rob.movel, [0]

    def movel(pose, vel=30, acc=60):                       # the 3rd target is "not reachable": robot stays
        calls[0] += 1
        if 0 < len([m for m in rob.moves if m[0][0] != 'J']) and abs(pose[2] - 780) < 1e-6 and calls[0] < 99:
            calls[0] = 99
            return
        real_movel(pose, vel, acc)
    rob.movel = movel
    wp._wait_arrived = lambda read, want, tol, timeout, unit: (_ for _ in ()).throw(c2r.Unsafe(['did not arrive'])) \
        if math.dist(read(), want) > tol else None
    cal, rec = wrist.calibrate_wrist(wp, grab, [550.0, -350.0, 380.0], log=lambda *a: None)
    assert len(rec.cam_pts) >= 5 and err(cal.T, X_WRIST)[0] < 10


def test_wrist_bad_calibration_is_refused():
    wp, rob, _ = _wrist_setup(calib_T=c2r.to_T(c2r.rot_x(8) @ c2r.rot_y(-90), [70.0, 0.0, 50.0]))
    try:
        wp.find_and_hover()
        raise AssertionError('moved to the brick with an 8 deg calibration error')
    except (c2r.Unsafe, o3r.NotFound) as e:
        pass
    assert rob.vac is False


def test_dry_run_moves_nothing():
    pk, rob = _picker(dry_run=True)
    pk.pick_and_drop(base_T_obj=c2r.to_T(None, [550, -350, 380]))
    assert rob.moves == []


# ------------------------------------------------------------------------------ O3R synthetic cloud
def tof_cloud(T_base_cam, brick_xy, brick_yaw, size=(200.0, 100.0, 80.0), table_z=300.0, noise=2.0,
              w=224, h=172, fov=(60.0, 45.0)):
    """Ray-cast an O3R225-like cloud (metres, camera frame) of a table with one brick.
    Camera looks along its own +X (ifm style: x forward, y left, z up)."""
    u = np.tan(np.radians(np.linspace(-fov[0] / 2, fov[0] / 2, w)))
    v = np.tan(np.radians(np.linspace(-fov[1] / 2, fov[1] / 2, h)))
    U, V = np.meshgrid(u, v)
    d_cam = np.stack([np.ones_like(U), -U, -V], -1).reshape(-1, 3)
    d = d_cam @ T_base_cam[:3, :3].T
    o = T_base_cam[:3, 3]
    t = np.full(len(d), np.inf)
    with np.errstate(divide='ignore', invalid='ignore'):
        tt = (table_z - o[2]) / d[:, 2]
    t = np.where(tt > 0, tt, t)
    # brick as an oriented box: slab test in the brick frame
    Rb = c2r.rot_z(brick_yaw)
    ob = Rb.T @ (o - np.array([brick_xy[0], brick_xy[1], table_z]))
    db = d @ Rb
    lo = np.array([-size[0] / 2, -size[1] / 2, 0.0])
    hi = np.array([size[0] / 2, size[1] / 2, size[2]])
    with np.errstate(divide='ignore', invalid='ignore'):
        t1, t2 = (lo - ob) / db, (hi - ob) / db
    tn = np.nanmax(np.minimum(t1, t2), axis=1)
    tf = np.nanmin(np.maximum(t1, t2), axis=1)
    hit = (tn <= tf) & (tn > 0)
    t = np.where(hit & (tn < t), tn, t)
    P = o + d * t[:, None]
    P += RNG.normal(size=P.shape) * noise
    P[~np.isfinite(t)] = 0
    cam = (c2r.inv_T(T_base_cam)[:3, :3] @ P.T).T + c2r.inv_T(T_base_cam)[:3, 3]
    cam[~np.isfinite(t)] = 0
    conf = np.where(np.isfinite(t), 0, 1)
    return (cam / 1000.0).reshape(h, w, 3), conf.reshape(h, w)


def test_o3r_calibrate_then_find_brick():
    cfg = c2r.PickConfig(brick_length_mm=200, brick_width_mm=100)
    # fixed O3R 1 m above the table, 300 mm to the side, pitched down 60 deg, looking at the pick area
    T_bc = c2r.to_T(c2r.rot_z(90) @ c2r.rot_y(60), [550, -650, 1300])
    spots = [(470, -430, 0), (630, -430, 30), (630, -270, 60), (470, -270, 90), (550, -350, 120), (550, -230, 45)]
    cams, bases = [], []
    for x, y, yaw in spots:
        xyz, conf = tof_cloud(T_bc, (x, y), yaw)
        det = o3r.find_brick_cam(xyz, cfg, confidence=conf)
        cams.append(det.point)
        bases.append([x, y, 380.0])                  # brick top centre, known (robot placed it / touched it)
    cal = c2r.calibrate_points(cams, bases, 'fixed')
    e_mm, e_deg = err(cal.T, T_bc)
    assert e_mm < 15 and e_deg < 2, (e_mm, e_deg, cal)
    # new brick, found directly in base frame, then planned
    xyz, conf = tof_cloud(T_bc, (580, -320), 20)
    det = o3r.find_brick(xyz, cfg, cal, confidence=conf)
    p = det.point
    assert math.dist(p[:2], (580, -320)) < 8 and abs(p[2] - 380) < 8, det
    yaw = math.degrees(math.atan2(det.T[1, 0], det.T[0, 0]))
    assert min(abs(c2r.wrap180(yaw - 20)), abs(c2r.wrap180(yaw - 200))) < 3, yaw
    pk = c2r.Picker(cfg, cal, robot=FakeRobot(), log=lambda *a: None)
    plan = pk.plan(base_T_obj=det.base_T_obj)
    assert abs(plan.tool_yaw_deg - 20) < 3
    # nothing there -> NotFound, not a wild guess
    xyz, conf = tof_cloud(T_bc, (2000, 2000), 0)
    try:
        o3r.find_brick(xyz, cfg, cal, confidence=conf)
        raise AssertionError('found a brick that is not there')
    except o3r.NotFound:
        pass


if __name__ == '__main__':
    fails = 0
    for name, fn in list(globals().items()):
        if name.startswith('test_') and callable(fn):
            try:
                fn()
                print(f'ok    {name}')
            except Exception as e:  # noqa: BLE001
                fails += 1
                print(f'FAIL  {name}: {type(e).__name__}: {e}')
    print('all passed' if not fails else f'{fails} failed')
    sys.exit(1 if fails else 0)
