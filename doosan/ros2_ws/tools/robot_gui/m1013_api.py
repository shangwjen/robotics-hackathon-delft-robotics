#!/usr/bin/env python3
"""M1013 function API: drive the Doosan M1013 (simulator or real robot) from Python with
plain function calls. The safety guards are the same as the control panel's.

    import m1013_api as robot

    robot.connect('sim')                       # or robot.connect('real', '192.168.137.100')
    robot.reset()                              # clear a protective stop / recovery, servo on
    robot.move_by(dz=-20)                      # 20 mm down (base frame), waits until finished
    robot.movel([550, -350, 600, 0, 180, 0])   # absolute flange pose, mm / deg
    robot.movej([0, 0, 90, 0, 90, 0])          # joint angles, deg
    robot.jog_for('Z', +1, seconds=0.5)        # jog, then stop by itself
    robot.vacuum(True)
    print(robot.status()['state_name'], robot.position())
    robot.reconnect()
    robot.disconnect()

Every function waits for the result and returns a dict (status, activities, log lines). If
something goes wrong it raises an error, and you can catch it:

    Blocked        a safety guard refused it, and NOTHING MOVED (e.reason says why)
    Failed         the controller refused it or it failed
    Timeout        no answer, or the move did not finish in time
    M1013Error     base class of all of the above

Two ways to reach the robot (pick one; the default is the panel):

    robot.use_panel('http://localhost:8080')   # default: talks to the running control panel
                                               # (./run.sh gui). Works from any Python, also on
                                               # the Mac outside Docker. No ROS needed.
    robot.use_local(ws_min=[-1100, -1100, 450])  # in this process, without the panel: needs the
                                               # ROS 2 + Doosan environment (inside the container,
                                               # e.g. ./run.sh shell). Options as robot_gui.py
                                               # --help, with _ instead of -.

Don't run the panel and use_local() at the same time: they would each start their own driver.
"""
import atexit
import json
import os
import sys
import threading
import time
import urllib.error
import urllib.request

AXES = ['J1', 'J2', 'J3', 'J4', 'J5', 'J6', 'X', 'Y', 'Z', 'RX', 'RY', 'RZ']
HOME = [0.0, 0.0, 90.0, 0.0, 90.0, 0.0]


# ------------------------------------------------------------------------------------
# Errors
# ------------------------------------------------------------------------------------
class M1013Error(RuntimeError):
    """Base class. .code (HTTP-style), .reason (text), .result (full answer dict)."""

    def __init__(self, code, result):
        self.code, self.result = code, result or {}
        self.reason = self.result.get('reason') or self.result.get('error') or str(result)
        super().__init__(f'{self.result.get("command", "command")}: {self.reason}')


class Blocked(M1013Error):
    """A safety guard refused the command. Nothing moved."""


class Failed(M1013Error):
    """The controller refused the command, or it failed."""


class Timeout(M1013Error):
    """No answer in time, or a move did not finish in time."""


class BadInput(M1013Error):
    """Wrong arguments."""


def _raise_for(code, result):
    if code == 200:
        return result
    cls = {409: Blocked, 504: Timeout, 202: Timeout, 400: BadInput, 404: BadInput}.get(code, Failed)
    if code == 202 and not result.get('reason'):
        result = dict(result, reason='still running after the wait time (check status())')
    raise cls(code, result)


# ------------------------------------------------------------------------------------
# Backends
# ------------------------------------------------------------------------------------
class _Panel:
    """Talks to the running control panel's REST API."""

    def __init__(self, url, token, timeout):
        self.url = url.rstrip('/') + '/api/v1'
        self.token, self.timeout = token, timeout

    def _req(self, method, path, body=None):
        headers = {'Content-Type': 'application/json'}
        if self.token:
            headers['Authorization'] = 'Bearer ' + self.token
        data = json.dumps(body).encode() if body is not None else None
        req = urllib.request.Request(self.url + path, data=data, headers=headers, method=method)
        try:
            with urllib.request.urlopen(req, timeout=self.timeout) as r:
                return r.status, json.loads(r.read() or b'null')
        except urllib.error.HTTPError as e:
            try:
                return e.code, json.loads(e.read() or b'{}')
            except ValueError:
                return e.code, {'error': f'HTTP {e.code}'}
        except (urllib.error.URLError, OSError) as e:
            raise Failed(0, {'error': f'cannot reach the control panel at {self.url} ({e}). '
                                      'Is ./run.sh gui running?'}) from None

    def run(self, name, body):
        return self._req('POST', '/' + name, body)

    def get(self, what):
        code, d = self._req('GET', '/' + what)
        if code != 200:
            raise Failed(code, d if isinstance(d, dict) else {'error': str(d)})
        return d

    def close(self, stop_driver=False):
        pass


class _Local:
    """Runs the panel's robot logic in this process (no web server)."""

    def __init__(self, options):
        here = os.path.dirname(os.path.abspath(__file__))
        if here not in sys.path:
            sys.path.insert(0, here)
        import rclpy
        from rclpy.executors import MultiThreadedExecutor
        from rclpy.signals import SignalHandlerOptions
        import robot_gui as g
        self.g = g
        args = g.build_parser().parse_args([])
        for k, v in options.items():
            if not hasattr(args, k):
                raise TypeError(f'unknown option {k!r} (see robot_gui.py --help, use _ for -)')
            setattr(args, k, v)
        if not rclpy.ok():
            rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
        self.hub = g.Hub(args.log_dir)
        self.robot = g.Robot(self.hub, args)
        self.executor = MultiThreadedExecutor(num_threads=6)
        self.executor.add_node(self.robot)
        threading.Thread(target=self.executor.spin, daemon=True).start()
        self.api = g.Commands(self.robot, self.hub)
        self.hub.log('api', 'INFO', f'm1013_api local mode started (log file {self.hub.path})')

    def run(self, name, body):
        return self.api.run(name, body)

    def get(self, what):
        path, _, query = what.partition('?')
        n = int(query.split('=')[1]) if query.startswith('n=') else 200
        if path == 'status':
            return self.robot.public_state()
        if path == 'limits':
            return self.api.limits_public()
        if path == 'log':
            with self.hub.lock:
                return list(self.hub.lines)[-n:]
        if path == 'activities':
            return [self.api.act_public(a) for a in list(self.robot.acts.values())[-n:]]
        raise BadInput(404, {'error': f'unknown read {what!r}'})

    def close(self, stop_driver=True):
        try:
            self.robot.stop_jog('m1013_api closing', quiet=True)
        except Exception:
            pass
        if stop_driver:
            self.robot.stop_driver()      # only the driver this process started
        try:
            self.executor.shutdown(timeout_sec=1.0)
            self.robot.destroy_node()
        except Exception:
            pass


_backend = None
_quiet = False


def use_panel(url=None, token=None, timeout=200):
    """Talk to the running control panel (default). url defaults to $PANEL_URL or
    http://localhost:8080, token to $PANEL_API_TOKEN."""
    global _backend
    close()
    _backend = _Panel(url or os.environ.get('PANEL_URL', 'http://localhost:8080'),
                      os.environ.get('PANEL_API_TOKEN', '') if token is None else token, timeout)
    return _backend


def use_local(**options):
    """Run the robot logic in this process (inside the ROS container, panel not running).
    Options are robot_gui.py's, e.g. ws_min=[-1100, -1100, 450], real_max_step=100."""
    global _backend
    close()
    _backend = _Local(options)
    return _backend


def close(stop_driver=True):
    """Local mode: stop any jog and the driver this process started. Called at exit too."""
    global _backend
    if _backend is not None:
        _backend.close(stop_driver)
        _backend = None


atexit.register(close)


def quiet(on=True):
    """Don't print a one-line result for each command."""
    global _quiet
    _quiet = on


def _b():
    return _backend or use_panel()


def _call(name, **body):
    code, result = _b().run(name, body)
    if not isinstance(result, dict):
        result = {'error': str(result)}
    result.setdefault('command', name)
    if not _quiet:
        acts = result.get('activities') or []
        last = acts[-1] if acts else {}
        status = 'ok' if code == 200 else {409: 'BLOCKED', 504: 'TIMEOUT', 202: 'STILL RUNNING'}.get(code, 'FAILED')
        why = last.get('detail') if code == 200 else (result.get('reason') or last.get('detail'))
        print(f'[m1013] {name}: {status}' + (f' ({why})' if why else ''), flush=True)
    return _raise_for(code, result)


def _axis(axis):
    if isinstance(axis, str):
        a = axis.upper()
        if a not in AXES:
            raise BadInput(400, {'error': f'axis must be one of {AXES} or 0-11', 'command': 'jog'})
        return AXES.index(a)
    return int(axis)


# ------------------------------------------------------------------------------------
# Reading
# ------------------------------------------------------------------------------------
def status():
    """Connection, target ('sim'/'real'), state_name (STANDBY, SAFE_STOP, ...), locked,
    mode_name, joints (deg), posx (mm/deg), vacuum, data_age, limits, safety."""
    return _b().get('status')


def limits():
    """All speed and safety limits (workspace box, joint limits, step caps)."""
    return _b().get('limits')


def log(n=50):
    """The last n log lines (dicts with t, src, lvl, msg)."""
    return _b().get(f'log?n={int(n)}')


def joints():
    """Current joint angles in degrees, or None."""
    return status()['joints']


def position():
    """Current flange pose [x, y, z mm, a, b, c deg] in the base frame, or None."""
    return status()['posx']


def state():
    """Robot state name, e.g. 'STANDBY', 'MOVING', 'SAFE_STOP', 'SAFE_OFF', 'RECOVERY'."""
    return status()['state_name']


def is_connected():
    return bool(status()['connected'])


def is_ready():
    """True when connected, in STANDBY and position data is fresh (motion allowed)."""
    s = status()
    return bool(s['connected'] and s['state_name'] == 'STANDBY' and s['data_age'] is not None
                and s['data_age'] <= s.get('stale_after', 3))


def wait_until_ready(timeout=10.0):
    """Wait until is_ready(); raise Timeout if not within timeout seconds."""
    t0 = time.time()
    while time.time() - t0 < timeout:
        if is_ready():
            return True
        time.sleep(0.2)
    s = status()
    raise Timeout(504, {'command': 'wait_until_ready',
                        'reason': f'not ready after {timeout:g} s (state {s["state_name"]}, '
                                  f'connected {s["connected"]})'})


# ------------------------------------------------------------------------------------
# Connection
# ------------------------------------------------------------------------------------
def test(target='sim', host='192.168.137.100'):
    """Check the controller is reachable (does not start the driver)."""
    return _call('test', target=target, host=host)


def connect(target='sim', host='192.168.137.100', rviz=False):
    """Start the driver and connect. target 'sim' or 'real'. Connecting to the other target
    switches (stops the running driver first)."""
    return _call('connect', target=target, host=host, rviz=bool(rviz))


def reconnect(target=None, host=None):
    """Reset first if the robot is stopped, restart the driver, connect again (last target/IP
    unless given)."""
    body = {k: v for k, v in (('target', target), ('host', host)) if v}
    return _call('reconnect', **body)


def disconnect(force=False):
    """Stop the driver. Refused (Blocked) during a protective stop unless force=True,
    because the controller would be left in RECOVERY."""
    return _call('disconnect', force=bool(force))


# ------------------------------------------------------------------------------------
# Safety
# ------------------------------------------------------------------------------------
def reset():
    """Clear a protective stop / recovery mode and servo on, step by step until STANDBY.
    Make sure whatever caused the stop is cleared first."""
    return _call('reset')


def stop():
    """Quick stop of any jog or move."""
    return _call('stop')


def speed(pct):
    """Controller speed override, 1-100 %."""
    return _call('speed', pct=int(pct))


# ------------------------------------------------------------------------------------
# Motion (all checked against the safety limits before anything moves)
# ------------------------------------------------------------------------------------
def movej(joints, vel=10.0, acc=20.0, relative=False):
    """Move to joint angles [J1..J6] in degrees (or by them, relative=True). Waits until done."""
    return _call('movej', joints=[float(v) for v in joints], vel=float(vel), acc=float(acc),
                 relative=bool(relative))


def movel(pose, vel=30.0, acc=60.0, relative=False, tool_frame=False):
    """Straight-line move of the flange to pose [x, y, z mm, a, b, c deg] in the base frame
    (or by it, relative=True; tool_frame=True for a relative move in the tool's frame)."""
    return _call('movel', pose=[float(v) for v in pose], vel=float(vel), acc=float(acc),
                 relative=bool(relative), ref=1 if tool_frame else 0)


def move_by(dx=0.0, dy=0.0, dz=0.0, da=0.0, db=0.0, dc=0.0, vel=30.0, acc=60.0, tool_frame=False):
    """Relative straight-line move, mm / deg (base frame unless tool_frame=True)."""
    return movel([dx, dy, dz, da, db, dc], vel, acc, relative=True, tool_frame=tool_frame)


def home(vel=10.0, joints=HOME):
    """Joint move to the home position (default [0, 0, 90, 0, 90, 0])."""
    return movej(joints, vel=vel, acc=vel * 2)


def jog_for(axis, direction=1, seconds=0.5, pct=5.0, tool_frame=False):
    """Jog one axis for a short time, then stop. axis: 'J1'..'J6', 'X', 'Y', 'Z', 'RX', 'RY', 'RZ'
    (or 0-11). At most 2 s on the real robot. Stops early on leaving the workspace box."""
    return _call('jog_for', axis=_axis(axis), dir=1 if direction > 0 else -1, pct=float(pct),
                 ref=1 if tool_frame else 0, seconds=float(seconds))


# ------------------------------------------------------------------------------------
# Tool
# ------------------------------------------------------------------------------------
def vacuum(on):
    """Suction on (True) or off (False)."""
    return _call('vacuum', on=bool(on))


def vacuum_on():
    return vacuum(True)


def vacuum_off():
    return vacuum(False)


def note(text):
    """Write a note into the panel log."""
    return _call('note', text=str(text))


__all__ = ['M1013Error', 'Blocked', 'Failed', 'Timeout', 'BadInput', 'AXES', 'HOME',
           'use_panel', 'use_local', 'close', 'quiet',
           'status', 'limits', 'log', 'joints', 'position', 'state', 'is_connected', 'is_ready',
           'wait_until_ready', 'test', 'connect', 'reconnect', 'disconnect', 'reset', 'stop', 'speed',
           'movej', 'movel', 'move_by', 'home', 'jog_for', 'vacuum', 'vacuum_on', 'vacuum_off', 'note']


if __name__ == '__main__':
    s = status()
    print(f"connected={s['connected']} target={s['target']} state={s['state_name']} "
          f"joints={s['joints']} posx={s['posx']}")
