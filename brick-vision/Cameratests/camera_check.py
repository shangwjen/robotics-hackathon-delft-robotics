#!/usr/bin/env python3
"""Camera-only checks for the O3R: no robot, no control panel. Prints PASS / WARN / FAIL per
check and exits 1 if anything FAILED.

    python3 camera_check.py --selftest                       # no camera at all: simulated O3R frames
    python3 camera_check.py --ip 192.168.0.69 --port port2   # network + camera + frames + brick
    python3 camera_check.py --ip ... --save frames.npz       # ... and keep the frames
    python3 camera_check.py --replay frames.npz              # detection on saved frames, offline
    python3 camera_check.py --replay ../data/captures        # or brick-vision capture files
    python3 camera_check.py --ip ... --network-only          # only: can we reach the VPU?

Checks, in order (each one only if the previous ones allow it):
  network     ping-free TCP connects to the VPU (port 80 = configuration, 50010+ = data ports)
  ifm3dpy     the camera library is installed
  device      the VPU answers; the head on --port exists and is in RUN state
  frames      N frames arrive in time; frame rate; share of valid pixels; distance range
  table       a table plane is seen (the dominant plane), and how flat / noisy it is
  brick       a brick is found on it: size vs --brick L,W,H, height above the table, tilt
  repeat      the brick position and yaw over all frames: spread must be small (camera noise)
With --calib calib.json (fixed camera) the brick is also reported in robot coordinates and the
table is checked for level / height (a calibration check). Place ONE brick in view before running.
"""
import argparse
import math
import os
import socket
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
# the vision plugin (cam2robot, o3r): $C2R_PLUGIN_DIR, else "VIsion Plugin" at the repo root
for _d in (os.environ.get('C2R_PLUGIN_DIR', ''), os.path.join(HERE, '..', '..', 'VIsion Plugin'), HERE):
    if _d and os.path.isfile(os.path.join(_d, 'cam2robot.py')):
        sys.path.insert(0, os.path.abspath(_d))
        break
import cam2robot as c2r  # noqa: E402
import o3r  # noqa: E402

PCIC_BASE = 50010           # O3R data port of VPU port0; port N -> 50010 + N
RESULTS = []


def report(status, name, msg):
    RESULTS.append((status, name, msg))
    print(f'{status:<5} {name:<8} {msg}', flush=True)
    return status != 'FAIL'


def tcp_open(ip, port, timeout=2.0):
    t0 = time.time()
    try:
        with socket.create_connection((ip, port), timeout=timeout):
            return True, (time.time() - t0) * 1000
    except OSError as e:
        return False, str(e)


# ------------------------------------------------------------------------------------------ checks
def check_network(ip, port_name):
    ok80, info80 = tcp_open(ip, 80)
    if not ok80:
        report('FAIL', 'network', f'{ip}:80 not reachable ({info80}). Check the cable, that this computer '
                                  f'has an address in the VPU subnet (e.g. 192.168.0.x), and the VPU is powered')
        return False
    report('PASS', 'network', f'{ip}:80 reachable in {info80:.0f} ms')
    try:
        pcic = PCIC_BASE + int(port_name.replace('port', ''))
    except ValueError:
        return True
    okd, infod = tcp_open(ip, pcic)
    report('PASS' if okd else 'WARN', 'network',
           f'data port {pcic} ({port_name}) ' + (f'reachable in {infod:.0f} ms' if okd else f'not reachable ({infod})'))
    return True


def check_device(ip, port_name):
    try:
        import ifm3dpy  # noqa: F401
        from ifm3dpy.device import O3R
    except ImportError:
        report('FAIL', 'ifm3dpy', 'not installed: pip install ifm3dpy (on the machine that talks to the VPU)')
        return False
    report('PASS', 'ifm3dpy', f'version {getattr(ifm3dpy, "__version__", "?")}')
    try:
        dev = O3R(ip)
        conf = dev.get()
    except Exception as e:  # noqa: BLE001
        report('FAIL', 'device', f'VPU at {ip} did not answer: {e}')
        return False
    ports = conf.get('ports', {})
    if port_name not in ports:
        report('FAIL', 'device', f'no head on {port_name}; heads on: {sorted(ports)}')
        return False
    p = ports[port_name]
    state = p.get('state', '?')
    head = (p.get('info') or {}).get('device') or (p.get('info') or {}).get('features') or ''
    report('PASS' if state == 'RUN' else 'FAIL', 'device',
           f'{port_name} state {state} {head}'.strip() + ('' if state == 'RUN' else
           ': set it to RUN (ifm Vision Assistant, or dev.set({"ports": {"%s": {"state": "RUN"}}}))' % port_name))
    return state == 'RUN'


def grab_frames(ip, port_name, n, timeout_ms):
    frames, times = [], []
    for i in range(n):
        t0 = time.time()
        try:
            frames.append(o3r.grab_cloud(ip, port_name, timeout_ms))
        except Exception as e:  # noqa: BLE001
            report('FAIL', 'frames', f'frame {i + 1}/{n}: {e}')
            break
        times.append(time.time() - t0)
    if frames:
        report('PASS' if len(frames) == n else 'FAIL', 'frames',
               f'{len(frames)}/{n} frames, {np.mean(times) * 1000:.0f} ms each (incl. connect)')
    return frames


def check_frame_quality(frames, min_valid=0.5, *, emit=report):
    ok = True
    for i, (xyz, conf) in enumerate(frames):
        P = o3r.clean_cloud(xyz, conf)
        total = int(np.asarray(xyz).reshape(-1, 3).shape[0])
        share = len(P) / max(1, total)
        d = np.linalg.norm(P, axis=1) if len(P) else np.array([0.0])
        st = 'PASS' if share >= min_valid else ('WARN' if share >= 0.2 else 'FAIL')
        ok &= st != 'FAIL'
        if i == 0 or st != 'PASS':
            emit(st, 'frames', f'frame {i + 1}: {share * 100:.0f} % valid pixels ({len(P)}/{total}), '
                                 f'distance {d.min():.0f}..{d.max():.0f} mm' +
                   ('' if st == 'PASS' else '; too few valid pixels: too far / too close / dark or shiny surface?'))
    return ok


def check_table_and_brick(frames, cfg, calib=None, *, emit=report, on_detection=None, expect_empty=False):
    dets = []
    absent_count = 0
    for i, (xyz, conf) in enumerate(frames):
        P = o3r.clean_cloud(xyz, conf)
        if i == 0:
            try:
                c0, nrm, inl = o3r.ransac_plane(P)
                rms = o3r.fit_plane(P[inl])[2]
                emit('PASS' if rms < 6 else 'WARN', 'table',
                       f'{inl.mean() * 100:.0f} % of points on the main plane, {np.linalg.norm(c0):.0f} mm away, '
                       f'noise {rms:.1f} mm rms')
            except o3r.NotFound as e:
                emit('FAIL', 'table', str(e))
                return []
        try:
            det = o3r.find_brick_cam(xyz, cfg, confidence=conf)
        except o3r.NotFound as e:
            absent = str(e).startswith(('no brick:', 'points above the table, but no blob big enough'))
            if expect_empty and absent:
                absent_count += 1
            else:
                emit('FAIL', 'brick', f'frame {i + 1}: {e}')
            continue
        dets.append(det)
        if on_detection:
            on_detection(i, det)
        if expect_empty:
            emit('FAIL', 'brick', f'frame {i + 1}: found a brick on the empty table')
        elif i == 0:
            L, W, H = cfg.brick_length_mm, cfg.brick_width_mm, cfg.brick_height_mm
            size_ok = abs(det.size_mm[0] - L) < 30 and abs(det.size_mm[1] - W) < 30
            h_ok = abs(det.height_mm - H) < 20
            tx, ty = det.T_table[0, 3], det.T_table[1, 3]
            yaw = math.degrees(math.atan2(det.T_table[1, 0], det.T_table[0, 0])) % 180
            emit('PASS' if size_ok and h_ok and det.tilt_deg < 5 else 'WARN', 'brick',
                   f'on the table at x={tx:.0f} y={ty:.0f} mm, long side at {yaw:.0f} deg; '
                   f'{det.size_mm[0]:.0f} x {det.size_mm[1]:.0f} mm (expect {L:g} x {W:g}), {det.height_mm:.0f} mm '
                   f'above the table (expect {H:g}), tilt {det.tilt_deg:.1f} deg, {det.n_points} points, '
                   f'{det.n_candidates} blob(s)')
            if det.n_candidates > 1:
                emit('WARN', 'brick', f'{det.n_candidates} brick-height blobs in view; the largest is used')
            if calib is not None and calib.mount == 'fixed':
                try:
                    b = o3r.find_brick(xyz, cfg, calib, confidence=conf)
                    emit('PASS', 'calib', f'brick in robot coordinates {[round(v, 1) for v in b.point]} mm; '
                                            f'table {b.table_tilt_deg:.1f} deg / {b.table_dz_mm:+.1f} mm off')
                except o3r.NotFound as e:
                    emit('FAIL', 'calib', str(e))
    if expect_empty and absent_count == len(frames):
        emit('PASS', 'brick', f'no brick detections in {absent_count} frames')
    if len(dets) >= 2 and not expect_empty:
        pts = np.array([d.point for d in dets])
        spread = float(np.max(np.linalg.norm(pts - pts.mean(0), axis=1)))
        yaws = np.array([math.degrees(math.atan2(d.T[1, 0], d.T[0, 0])) for d in dets])
        yspread = float(np.max(np.abs(((yaws - yaws[0] + 90) % 180) - 90)))
        st = 'PASS' if spread < 3 and yspread < 2 else ('WARN' if spread < 8 and yspread < 5 else 'FAIL')
        emit(st, 'repeat', f'over {len(dets)} frames the brick moved up to {spread:.1f} mm and {yspread:.1f} deg '
                             '(camera noise; should be a few mm)')
    return dets


# ------------------------------------------------------------------------------------------ main
def load_frames(path):
    """Frames from a --save file, a brick-vision capture .npz (keys xyz, confidence), or a
    folder of brick-vision captures (all *.npz in it, sorted)."""
    files = sorted(os.path.join(path, f) for f in os.listdir(path) if f.endswith('.npz')) \
        if os.path.isdir(path) else [path]
    frames = []
    for f in files:
        d = np.load(f)
        if 'n' in d:
            frames += [(d[f'xyz{i}'], d[f'conf{i}']) for i in range(int(d['n']))]
        elif 'xyz' in d:
            frames.append((np.squeeze(d['xyz']), np.squeeze(d['confidence']) if 'confidence' in d else None))
    return frames


def selftest_frames(n, cfg, fov):
    T = c2r.to_T(c2r.rot_z(90) @ c2r.rot_y(70), [550.0, -500.0, 1150.0])
    return [o3r.synthetic_cloud(T, cfg.pick_xy_mm, 20.0, size=(cfg.brick_length_mm, cfg.brick_width_mm,
                                cfg.brick_height_mm), table_z=cfg.pick_surface_z_mm, fov=fov, seed=i)
            for i in range(n)]


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--ip', default=os.environ.get('IFM3D_IP', '192.168.0.69'),
                    help='VPU address (default $IFM3D_IP, like brick-vision)')
    ap.add_argument('--port', default='port2', help='VPU port of the 3D head (port2 / port3 ...)')
    ap.add_argument('--frames', type=int, default=10)
    ap.add_argument('--timeout-ms', type=int, default=3000)
    ap.add_argument('--brick', default='200,100,80', help='brick length,width,height mm')
    ap.add_argument('--calib', help='calib.json of a FIXED camera: also check it')
    ap.add_argument('--save', help='write the frames to this .npz for --replay')
    ap.add_argument('--replay', help='run on frames saved with --save (no camera needed)')
    ap.add_argument('--selftest', action='store_true', help='simulated frames, no camera needed')
    ap.add_argument('--camera', default='O3R225', choices=sorted(o3r.FOV), help='for --selftest')
    ap.add_argument('--network-only', action='store_true')
    a = ap.parse_args(argv)
    RESULTS.clear()

    L, W, H = (float(v) for v in a.brick.split(','))
    cfg = c2r.PickConfig(brick_length_mm=L, brick_width_mm=W, brick_height_mm=H)
    calib = c2r.Calibration.load(a.calib) if a.calib else None

    if a.selftest:
        frames = selftest_frames(a.frames, cfg, o3r.FOV[a.camera])
        report('PASS', 'source', f'{len(frames)} simulated {a.camera} frames')
    elif a.replay:
        frames = load_frames(a.replay)
        report('PASS', 'source', f'{len(frames)} frames from {a.replay}')
    else:
        if not check_network(a.ip, a.port) or a.network_only:
            return finish()
        if not check_device(a.ip, a.port):
            return finish()
        frames = grab_frames(a.ip, a.port, a.frames, a.timeout_ms)
        if a.save and frames:
            np.savez_compressed(a.save, n=len(frames), **{f'xyz{i}': f[0] for i, f in enumerate(frames)},
                                **{f'conf{i}': f[1] for i, f in enumerate(frames)})
            report('PASS', 'save', f'{len(frames)} frames written to {a.save}')
    if frames and check_frame_quality(frames):
        check_table_and_brick(frames, cfg, calib)
    return finish()


def finish():
    n_fail = sum(1 for s, _, _ in RESULTS if s == 'FAIL')
    n_warn = sum(1 for s, _, _ in RESULTS if s == 'WARN')
    print(f'\n{"FAILED" if n_fail else "OK"}: {n_fail} failed, {n_warn} warnings, '
          f'{len(RESULTS) - n_fail - n_warn} passed')
    return 1 if n_fail else 0


if __name__ == '__main__':
    sys.exit(main())
