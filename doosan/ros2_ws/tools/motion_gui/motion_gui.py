#!/usr/bin/env python3
# [Written by Claude, 2026-11-29]
"""M1013 Motion Panel: run the MoveIt brick pattern (brick_pattern.main) from the browser, with full logs.

    ./run.sh motion-gui                then open http://localhost:8081
    python3 motion_gui.py --help       options (port, log folder, velocity limit)

Needs the robot driver and MoveIt running (sim: ./run.sh brick moveit:=true; real: control panel
Connect, then ros2 launch m1013_brick moveit.launch.py). The panel itself never moves the robot:
every run starts motion_runner.py, which calls brick_pattern.main() with the points from the page.

Logs, live in the page AND saved under ros2_ws/gui_logs/motion/ (on your Mac):
  * session_<time>.log           everything since the panel started
  * run_<time>_<name>.log        one file per run: the job, every line the motion code printed,
                                 MoveIt (move_group) messages, controller alarms, robot state changes,
                                 the exit code and the warnings/errors summary
STOP (or Esc) interrupts the run and sends a quick stop to the controller.

3D view: the live arm (from /dsr01/joint_states, drawn with the M1013's own URDF kinematics, m1013_fk.py),
the tables and safety planes from scene.json, the pattern points, every path MoveIt plans
(/dsr01/display_planned_path) and the flange trail actually driven during a run.
Try it without a robot:  python3 motion_gui.py --demo
"""
import argparse
import ast
import collections
import datetime
import json
import math
import os
import queue
import re
import signal
import subprocess
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import m1013_fk  # noqa: E402  (next to this file)
from connection import Connection, DemoConnection  # noqa: E402
RUNNER = os.path.join(HERE, 'motion_runner.py')
PATTERN_FILE = os.path.normpath(os.path.join(HERE, '..', '..', 'src', 'm1013_brick', 'scripts', 'brick_pattern.py'))
ROS_LOG_LINE = re.compile(r'^\[(DEBUG|INFO|WARN|WARNING|ERROR|FATAL)\]\s*(?:\[[\d.]+\]\s*)?\[([^\]]+)\]:\s?(.*)$')
ROS_LEVEL = {10: 'DEBUG', 20: 'INFO', 30: 'WARN', 40: 'ERROR', 50: 'FATAL'}
ROBOT_STATES = {0: 'INITIALIZING', 1: 'STANDBY', 2: 'MOVING', 3: 'SAFE_OFF', 4: 'TEACHING', 5: 'SAFE_STOP',
                6: 'EMERGENCY_STOP', 7: 'HOMING', 8: 'RECOVERY', 9: 'SAFE_STOP2', 10: 'SAFE_OFF2', 15: 'NOT_READY'}
RUNNER_NODE = 'brick_pattern'      # Robot('brick_pattern') in brick_pattern.main(); its lines come via stdout
DIRECTIONS = ['+x', '-x', '+y', '-y', 'down']
SCENE_FILE = os.path.join(HERE, 'scene.json')
MAX_PLANS = 20


def now():
    return datetime.datetime.now().strftime('%H:%M:%S.%f')[:-3]


# ---------------------------------------------------------------- log hub

class Logs:
    """Every log line: kept in memory for the page, pushed to open pages, written to the session file and,
    while a run is active, to that run's file."""

    def __init__(self, folder):
        self.folder = folder
        os.makedirs(folder, exist_ok=True)
        stamp = datetime.datetime.now().strftime('%Y%m%d_%H%M%S')
        self.session_path = os.path.join(folder, f'session_{stamp}.log')
        self.session = open(self.session_path, 'a', buffering=1)
        self.run_file = None
        self.run_counts = collections.Counter()
        self.run_problems = []
        self.lines = collections.deque(maxlen=5000)
        self.subs = []
        self.lock = threading.Lock()
        self.seq = 0

    def add(self, lvl, src, msg):
        lvl = 'WARN' if lvl == 'WARNING' else lvl
        with self.lock:
            self.seq += 1
            e = {'id': self.seq, 't': now(), 'lvl': lvl, 'src': src, 'msg': msg}
            self.lines.append(e)
            text = f'{e["t"]} {lvl:5s} [{src}] {msg}\n'
            self.session.write(text)
            if self.run_file:
                self.run_file.write(text)
                self.run_counts[lvl] += 1
                if lvl in ('WARN', 'ERROR', 'FATAL') and len(self.run_problems) < 200:
                    self.run_problems.append(text.rstrip())
            for q in list(self.subs):
                try:
                    q.put_nowait(e)
                except queue.Full:
                    pass
        return e

    def start_run(self, name, job):
        stamp = datetime.datetime.now().strftime('%Y%m%d_%H%M%S')
        safe = re.sub(r'[^A-Za-z0-9_-]+', '_', name)[:40] or 'run'
        path = os.path.join(self.folder, f'run_{stamp}_{safe}.log')
        with self.lock:
            self.run_file = open(path, 'a', buffering=1)
            self.run_file.write(f'# M1013 motion panel run "{name}" started {datetime.datetime.now().isoformat()}\n')
            self.run_file.write('# job: ' + json.dumps(job) + '\n')
            self.run_counts = collections.Counter()
            self.run_problems = []
        return path

    def end_run(self, summary):
        with self.lock:
            if not self.run_file:
                return
            f = self.run_file
            f.write('\n# ---------------- summary ----------------\n')
            f.write(f'# {summary}\n')
            f.write(f'# lines: {dict(self.run_counts)}\n')
            if self.run_problems:
                f.write('# warnings and errors:\n')
                for p in self.run_problems:
                    f.write(f'#   {p}\n')
            f.close()
            self.run_file = None

    def subscribe(self):
        q = queue.Queue(maxsize=2000)
        with self.lock:
            self.subs.append(q)
        return q

    def unsubscribe(self, q):
        with self.lock:
            if q in self.subs:
                self.subs.remove(q)


# ---------------------------------------------------------------- defaults from brick_pattern.py

def read_pattern_defaults(path=PATTERN_FILE):
    """PATTERN and the other SETTINGS of brick_pattern.py, read without importing it (no ROS needed)."""
    out = {'pattern': [], 'repeat': 1, 'stop_if_no_contact': False, 'keep_tool_level': False, 'file': path}
    try:
        tree = ast.parse(open(path).read())
    except OSError as e:
        out['error'] = f'cannot read {path}: {e}'
        return out
    env = {}
    for node in tree.body:
        if isinstance(node, ast.Assign) and len(node.targets) == 1 and isinstance(node.targets[0], ast.Name):
            name = node.targets[0].id
            if name in ('DIRECTION', 'MAX_DESCENT_MM', 'PATTERN', 'REPEAT', 'STOP_IF_NO_CONTACT', 'KEEP_TOOL_LEVEL'):
                try:
                    env[name] = eval(compile(ast.Expression(node.value), path, 'eval'), {'__builtins__': {}}, dict(env))
                except Exception as e:   # noqa: BLE001 - report, keep going
                    out['error'] = f'cannot evaluate {name} in brick_pattern.py: {e}'
    out['pattern'] = [[list(map(float, p[0])), p[1], float(p[2])] for p in env.get('PATTERN', [])]
    out['repeat'] = int(env.get('REPEAT', 1))
    out['stop_if_no_contact'] = bool(env.get('STOP_IF_NO_CONTACT', False))
    out['keep_tool_level'] = bool(env.get('KEEP_TOOL_LEVEL', False))
    return out


def check_job(job, max_vel):
    """Returns (clean job, None) or (None, error message)."""
    try:
        pattern, roles = [], []
        for i, p in enumerate(job.get('pattern') or []):
            xyz = [float(v) for v in p[0]]
            if len(xyz) != 3 or not all(math.isfinite(v) for v in xyz):
                return None, f'point {i + 1}: x, y, z must be numbers'
            if p[1] not in DIRECTIONS:
                return None, f'point {i + 1}: direction must be one of {DIRECTIONS}'
            d = float(p[2])
            if not 0 <= d <= 1000:
                return None, f'point {i + 1}: max descent must be 0..1000 mm'
            pattern.append([xyz, p[1], d])
            roles.append(p[3] if len(p) > 3 and p[3] in ('pick', 'place', 'move') else '')
        if not pattern:
            return None, 'add at least one point'
        clean = {'name': str(job.get('name') or 'run')[:40], 'pattern': pattern,
                 'repeat': int(job.get('repeat', 1)),
                 'stop_if_no_contact': bool(job.get('stop_if_no_contact')),
                 'keep_tool_level': bool(job.get('keep_tool_level')), 'config': {}, 'roles': roles}
        if not 1 <= clean['repeat'] <= 100:
            return None, 'repeat must be 1..100'
        vel = job.get('velocity_scaling')
        if vel not in (None, ''):
            vel = float(vel)
            if not 0 < vel <= max_vel:
                return None, f'velocity scaling must be above 0 and at most {max_vel:g}'
            clean['config']['VELOCITY_SCALING'] = vel
        return clean, None
    except (TypeError, ValueError, IndexError) as e:
        return None, f'bad job: {e}'


# ---------------------------------------------------------------- live arm, trail and planned paths

def load_scene():
    try:
        with open(SCENE_FILE) as f:
            return json.load(f)
    except (OSError, ValueError) as e:
        return {'error': f'cannot read {SCENE_FILE}: {e}'}


def _r(v, n=4):
    return [round(x, n) for x in v]


class Live:
    """What the 3D view draws, in metres in base_link: the arm now, the flange trail of the current run and
    the last MAX_PLANS planned paths."""

    def __init__(self, logs):
        self.logs = logs
        self.lock = threading.Lock()
        self.q = None
        self.stamp = None
        self.trail = []
        self.trail_t = 0.0
        self.recording = False
        self.plans = collections.deque(maxlen=MAX_PLANS)
        self.plan_no = 0
        box = load_scene().get('tool_box_mm') or [300.0, 300.0, 100.0]
        self.tool_box_mm = [float(v) for v in box]

    def set_joints(self, q):
        now_t = time.time()
        with self.lock:
            self.q, self.stamp = list(q), now_t
            if self.recording and now_t - self.trail_t >= 0.1:
                pts, _ = m1013_fk.fk(q)
                if not self.trail or math.dist(self.trail[-1], pts[-1]) > 0.002:
                    self.trail.append(_r(pts[-1]))
                    self.trail = self.trail[-3000:]
                self.trail_t = now_t

    def start_run(self):
        with self.lock:
            self.trail, self.recording = [], True

    def end_run(self):
        with self.lock:
            self.recording = False

    def snapshot(self):
        with self.lock:
            q, stamp, trail = self.q, self.stamp, list(self.trail)
        if q is None:
            return {'joints': None, 'trail': trail}
        pts, rot = m1013_fk.fk(q)
        box = m1013_fk.tool_box_corners(pts, rot, self.tool_box_mm)
        return {'joints': [round(math.degrees(v), 1) for v in q], 'points': [_r(p) for p in pts],
                'rot': [_r(row) for row in rot], 'tool_box': [_r(c) for c in box],
                'age': round(time.time() - stamp, 2), 'trail': trail, 'tool_box_mm': self.tool_box_mm,
                'lowest_mm': round(1000 * min(p[2] for p in pts[3:] + box), 1)}

    def add_plan(self, joint_names, waypoints, duration_s, source='MoveIt'):
        """A planned joint trajectory -> flange path, lowest arm/tool point, end pose. Logged and kept for the view."""
        qs = [m1013_fk.joints_from_names(joint_names, w) for w in waypoints]
        qs = [q for q in qs if q is not None]
        if not qs:
            return
        path, lowest, low_where, peak = [], math.inf, '', -math.inf
        for i, q in enumerate(qs):
            pts, rot = m1013_fk.fk(q)
            path.append(_r(pts[-1]))
            peak = max(peak, pts[-1][2])
            box = m1013_fk.tool_box_corners(pts, rot, self.tool_box_mm)
            for name, z in [(f'joint_{k} centre', pts[k][2]) for k in range(3, 7)] + [('tool box', min(c[2] for c in box))]:
                if z < lowest:
                    lowest, low_where = z, f'{name} at waypoint {i + 1}/{len(qs)}'
        end_pts, end_rot = m1013_fk.fk(qs[-1])
        with self.lock:
            self.plan_no += 1
            plan = {'no': self.plan_no, 't': now(), 'source': source, 'waypoints': len(qs),
                    'duration_s': round(duration_s, 2), 'path': path, 'end_points': [_r(p) for p in end_pts],
                    'end_box': [_r(c) for c in m1013_fk.tool_box_corners(end_pts, end_rot, self.tool_box_mm)],
                    'peak_mm': round(peak * 1000, 1), 'lowest_mm': round(lowest * 1000, 1), 'lowest_where': low_where}
            self.plans.append(plan)
        floor = (load_scene().get('planes') or {}).get('floor_z_mm')
        lvl = 'WARN' if floor is not None and lowest * 1000 < floor + 50 else 'INFO'
        self.logs.add(lvl, 'plan', f'Plan #{plan["no"]}: {len(qs)} waypoints, {duration_s:.1f} s, '
                                   f'peak flange z {plan["peak_mm"]:.0f} mm, lowest point z {plan["lowest_mm"]:.0f} mm '
                                   f'({low_where})' + (' - close to the floor!' if lvl == 'WARN' else ''))

    def plans_list(self):
        with self.lock:
            return list(self.plans)


# ---------------------------------------------------------------- the run (subprocess)

class Runner:
    def __init__(self, logs, ros, args, live):
        self.logs, self.ros, self.args, self.live = logs, ros, args, live
        self.proc = None
        self.started = None
        self.name = None
        self.last = None            # {'name', 'code', 'seconds', 'log'}
        self.run_log = None
        self.lock = threading.Lock()

    @property
    def running(self):
        return self.proc is not None and self.proc.poll() is None

    def start(self, job):
        with self.lock:
            if self.running:
                return False, 'a run is already going; press STOP first'
            self.run_log = self.logs.start_run(job['name'], job)
            job_path = self.run_log[:-4] + '.job.json'
            with open(job_path, 'w') as f:
                json.dump(job, f, indent=1)
            env = dict(os.environ, PYTHONUNBUFFERED='1', RCUTILS_LOGGING_BUFFERED_STREAM='0',
                       RCUTILS_COLORIZED_OUTPUT='0',
                       RCUTILS_CONSOLE_OUTPUT_FORMAT='[{severity}] [{time}] [{name}]: {message}')
            self.proc = subprocess.Popen([sys.executable, '-u', RUNNER, job_path], stdout=subprocess.PIPE,
                                         stderr=subprocess.STDOUT, text=True, bufsize=1, env=env,
                                         start_new_session=True,
                                         # SIGINT may be ignored in a background shell; STOP needs it.
                                         preexec_fn=lambda: signal.signal(signal.SIGINT, signal.SIG_DFL))
            self.started, self.name = time.time(), job['name']
            self.live.start_run()
            self.ros.on_run_start(job)
            if not self.ros.moveit_ready():
                self.logs.add('WARN', 'panel', 'MoveIt does not look ready (no apply_planning_scene service); '
                                               'the run will probably fail. Use Connect, then Start MoveIt.')
            self.logs.add('INFO', 'panel', f'Run "{job["name"]}" started (pid {self.proc.pid}); '
                                           f'log: {os.path.basename(self.run_log)}')
            threading.Thread(target=self._read, args=(self.proc,), daemon=True).start()
            return True, None

    def _read(self, proc):
        in_traceback = False
        for raw in proc.stdout:
            line = raw.rstrip('\n')
            if not line.strip():
                continue
            m = ROS_LOG_LINE.match(line)
            if m:
                in_traceback = False
                self.logs.add(m.group(1), m.group(2), m.group(3))
            elif line.startswith('[runner]'):
                self.logs.add('INFO', 'runner', line[9:])
            elif line.startswith('Traceback') or in_traceback:
                in_traceback = not re.match(r'^\w+(Error|Exception|Interrupt)\b', line)
                self.logs.add('ERROR', 'python', line)
            else:
                self.logs.add('INFO', 'stdout', line)
        code = proc.wait()
        secs = time.time() - self.started
        meaning = {0: 'finished OK', 1: 'a step failed (see the errors above)', 2: 'bad job',
                   3: 'the motion code crashed', 130: 'stopped', -2: 'stopped', -9: 'killed'}.get(code, 'ended')
        lvl = 'INFO' if code == 0 else 'ERROR'
        summary = f'Run "{self.name}" {meaning}: exit code {code} after {secs:.1f} s'
        self.logs.add(lvl, 'panel', summary)
        self.logs.end_run(summary)
        self.live.end_run()
        self.last = {'name': self.name, 'code': code, 'meaning': meaning, 'seconds': round(secs, 1),
                     'log': os.path.basename(self.run_log)}

    def stop(self):
        """Quick stop on the controller first (the trajectory keeps running there otherwise), then end the run."""
        self.ros.quick_stop()
        proc = self.proc
        if proc is None or proc.poll() is not None:
            return
        self.logs.add('WARN', 'panel', 'STOP: interrupting the run (Ctrl+C)')
        try:
            os.killpg(proc.pid, signal.SIGINT)
        except ProcessLookupError:
            return

        def kill_later():
            time.sleep(5)
            if proc.poll() is None:
                self.logs.add('WARN', 'panel', 'Run did not stop after 5 s; killing it')
                try:
                    os.killpg(proc.pid, signal.SIGKILL)
                except ProcessLookupError:
                    pass
        threading.Thread(target=kill_later, daemon=True).start()

    def status(self):
        return {'running': self.running, 'name': self.name if self.running else None,
                'elapsed': round(time.time() - self.started, 1) if self.running else None, 'last': self.last}


# ---------------------------------------------------------------- ROS side (optional)

class NoRos:
    available = False
    error = None

    def quick_stop(self):
        pass

    def on_run_start(self, job):
        pass

    def driver_ready(self):
        return False

    def moveit_ready(self):
        return False

    def robot_state(self, timeout=2.0):
        return None

    def state_name(self, s):
        return ROBOT_STATES.get(s, str(s))

    def robot_state_name(self, timeout=2.0):
        s = self.robot_state(timeout)
        return None if s is None else self.state_name(s)

    def set_robot_control(self, value):
        return False

    def set_vacuum(self, out, on):
        return False

    def status(self):
        return {'ros': False, 'ros_error': self.error}


def start_ros(logs, ns, live):
    """Node that listens to /rosout (MoveIt etc.), controller alarms and polls the robot state and pose.
    Returns NoRos when ROS is not available (the panel still runs, without these)."""
    try:
        import rclpy
        from rclpy.callback_groups import ReentrantCallbackGroup
        from rclpy.executors import MultiThreadedExecutor
        from rclpy.node import Node
        from rcl_interfaces.msg import Log
        from sensor_msgs.msg import JointState
        from dsr_msgs2.msg import RobotError
        from dsr_msgs2.srv import GetCurrentPosx, GetRobotState, MoveStop, SetCtrlBoxDigitalOutput, SetRobotControl
        from moveit_msgs.srv import ApplyPlanningScene
        from std_msgs.msg import Bool
    except ImportError as e:
        r = NoRos()
        r.error = f'ROS not available ({e}); no MoveIt log, robot state or quick stop from the panel'
        logs.add('WARN', 'panel', r.error)
        return r

    class RosSide(Node, NoRos):
        available = True

        def __init__(self):
            super().__init__('m1013_motion_panel')
            cbg = ReentrantCallbackGroup()
            self.st = {'ros': True, 'state': None, 'state_name': None, 'pose': None, 'joints': None, 'data_age': None}
            self.last_data = None
            self.create_subscription(Log, '/rosout', self.on_rosout, 500, callback_group=cbg)
            self.create_subscription(RobotError, f'{ns}/error', self.on_error, 50, callback_group=cbg)
            self.create_subscription(JointState, f'{ns}/joint_states', self.on_joints, 10, callback_group=cbg)
            try:   # every path MoveIt plans (move_group publishes it for RViz)
                from moveit_msgs.msg import DisplayTrajectory
                self.create_subscription(DisplayTrajectory, f'{ns}/display_planned_path', self.on_plan, 20,
                                         callback_group=cbg)
            except ImportError:
                logs.add('WARN', 'panel', 'moveit_msgs not found: planned paths will not be shown')
            self.c_state = self.create_client(GetRobotState, f'{ns}/system/get_robot_state', callback_group=cbg)
            self.c_pose = self.create_client(GetCurrentPosx, f'{ns}/aux_control/get_current_posx', callback_group=cbg)
            self.c_stop = self.create_client(MoveStop, f'{ns}/motion/move_stop', callback_group=cbg)
            self.GetRobotState, self.GetCurrentPosx, self.MoveStop = GetRobotState, GetCurrentPosx, MoveStop
            self.c_control = self.create_client(SetRobotControl, f'{ns}/system/set_robot_control', callback_group=cbg)
            self.c_out = self.create_client(SetCtrlBoxDigitalOutput, f'{ns}/io/set_ctrl_box_digital_output',
                                            callback_group=cbg)
            self.c_scene = self.create_client(ApplyPlanningScene, f'{ns}/apply_planning_scene', callback_group=cbg)
            self.SetRobotControl, self.SetCtrlBoxDigitalOutput = SetRobotControl, SetCtrlBoxDigitalOutput
            # Simulator only: the MuJoCo suction plugin listens here; nothing does on the real robot.
            self.suction_pub = self.create_publisher(Bool, f'{ns}/suction/command', 10)
            self.Bool = Bool
            self.create_timer(1.0, self.poll, callback_group=cbg)

        def on_rosout(self, msg):
            if msg.name in (RUNNER_NODE, self.get_name()) or msg.level < 20:
                return   # the run's own lines arrive through its output already
            # move_group: everything from INFO up (why planning failed); other nodes: warnings and errors.
            if 'move_group' in msg.name or 'moveit' in msg.name or msg.level >= 30:
                logs.add(ROS_LEVEL.get(msg.level, 'INFO'), msg.name, msg.msg)

        def on_error(self, msg):
            text = ' | '.join(s for s in (msg.msg1, msg.msg2, msg.msg3) if s)
            logs.add({1: 'INFO', 2: 'WARN'}.get(msg.level, 'ERROR'), 'controller',
                     f'alarm group {msg.group} code {msg.code}: {text}')

        def on_joints(self, msg):
            q = m1013_fk.joints_from_names(msg.name, msg.position)
            if q is not None:
                self.st['joints'] = [round(math.degrees(v), 1) for v in q]
                self.last_data = time.time()
                live.set_joints(q)

        def on_plan(self, msg):
            for t in msg.trajectory:
                jt = t.joint_trajectory
                if jt.points:
                    d = jt.points[-1].time_from_start
                    live.add_plan(jt.joint_names, [p.positions for p in jt.points], d.sec + d.nanosec * 1e-9)

        def on_run_start(self, job):
            pass

        def _call(self, cli, req, timeout=1.0):
            if not cli.service_is_ready():
                return None
            fut = cli.call_async(req)
            end = time.time() + timeout
            while not fut.done() and time.time() < end:
                time.sleep(0.01)
            return fut.result() if fut.done() else None

        def poll(self):
            r = self._call(self.c_state, self.GetRobotState.Request())
            if r is not None and r.success:
                if r.robot_state != self.st['state']:
                    name = ROBOT_STATES.get(r.robot_state, str(r.robot_state))
                    if self.st['state'] is not None:
                        lvl = 'INFO' if r.robot_state in (1, 2) else 'WARN'
                        logs.add(lvl, 'robot', f'state {self.st["state_name"]} -> {name}')
                    self.st['state'], self.st['state_name'] = r.robot_state, name
            p = self._call(self.c_pose, self.GetCurrentPosx.Request(ref=0))
            if p is not None and p.success:
                self.st['pose'] = [round(v, 1) for v in p.task_pos_info[0].data[:6]]
            self.st['data_age'] = round(time.time() - self.last_data, 1) if self.last_data else None

        def driver_ready(self):
            return self.c_state.service_is_ready()

        def moveit_ready(self):
            return self.c_scene.service_is_ready()

        def robot_state(self, timeout=2.0):
            r = self._call(self.c_state, self.GetRobotState.Request(), timeout=timeout)
            return int(r.robot_state) if r is not None and r.success else None

        def set_robot_control(self, value):
            r = self._call(self.c_control, self.SetRobotControl.Request(robot_control=value), timeout=5.0)
            return r is not None and r.success

        def set_vacuum(self, out, on):
            r = self._call(self.c_out, self.SetCtrlBoxDigitalOutput.Request(index=out, value=1 if on else 0), timeout=5.0)
            self.suction_pub.publish(self.Bool(data=bool(on)))
            return r is not None and r.success

        def quick_stop(self):
            r = self._call(self.c_stop, self.MoveStop.Request(stop_mode=1), timeout=2.0)
            ok = r is not None and getattr(r, 'success', False)
            logs.add('WARN' if ok else 'ERROR', 'panel',
                     'Quick stop sent to the controller' if ok else
                     'Quick stop FAILED (driver not reachable?). Use the pendant emergency stop if the robot moves.')

        def status(self):
            return dict(self.st)

    try:   # keep Ctrl+C for the web server (rclpy would otherwise take it over)
        from rclpy.signals import SignalHandlerOptions
        rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    except ImportError:
        rclpy.init()
    node = RosSide()
    ex = MultiThreadedExecutor(num_threads=4)
    ex.add_node(node)
    threading.Thread(target=ex.spin, daemon=True).start()
    logs.add('INFO', 'panel', f'Listening to /rosout (MoveIt), {ns}/error (alarms) and the robot state')
    return node


class DemoRos(NoRos):
    """--demo: a pretend robot so the panel and 3D view can be tried without ROS. On every run it 'plans'
    a joint-space path to a few poses and drives along it. Nothing real moves."""
    available = False

    def __init__(self, logs, live):
        self.logs, self.live = logs, live
        self.q = [0.0, 0.0, math.radians(90), 0.0, math.radians(90), 0.0]
        self.state = 'STANDBY'
        self.fake = {'driver': False, 'moveit': False, 'vacuum': False}
        live.set_joints(self.q)
        logs.add('WARN', 'panel', 'DEMO mode: no robot, no ROS. Runs below only print what the code would do.')

        def tick():   # like joint_states: keep reporting the pose
            while True:
                live.set_joints(self.q)
                time.sleep(0.2)
        threading.Thread(target=tick, daemon=True).start()

    def on_run_start(self, job):
        threading.Thread(target=self._drive, args=(len(job['pattern']),), daemon=True).start()

    def _drive(self, n):
        goals = [[-1.2, 0.35, 1.75, 0.0, 1.0, 0.0], [2.9, 0.25, 1.9, 0.0, 0.95, 0.0], [3.6, 0.55, 1.5, 0.1, 1.05, 0.0],
                 [-1.6, 0.6, 1.4, 0.0, 1.15, 0.0]]
        for g in goals[:max(1, min(n, len(goals)))]:
            start = list(self.q)
            steps = 30
            way = [[s + (e - s) * (0.5 - 0.5 * math.cos(math.pi * k / steps)) for s, e in zip(start, g)]
                   for k in range(steps + 1)]
            way = [[w[0], w[1] - 0.25 * math.sin(math.pi * k / steps), *w[2:]] for k, w in enumerate(way)]
            self.live.add_plan(m1013_fk.JOINT_NAMES, way, 3.0, source='demo')
            self.state = 'MOVING'
            for w in way:
                self.q = w
                self.live.set_joints(w)
                time.sleep(0.05)
            self.state = 'STANDBY'

    def driver_ready(self):
        return self.fake['driver']

    def moveit_ready(self):
        return self.fake['moveit']

    def robot_state(self, timeout=2.0):
        return 1 if self.fake['driver'] else None

    def status(self):
        pts, _ = m1013_fk.fk(self.q)
        return {'ros': False, 'ros_error': 'demo mode', 'state_name': self.state, 'joints':
                [round(math.degrees(v), 1) for v in self.q], 'pose': [round(v * 1000, 1) for v in pts[-1]] + [0, 0, 0]}


# ---------------------------------------------------------------- web server

def make_handler(logs, runner, ros, args, live, conn):
    page = os.path.join(HERE, 'index.html')

    class H(BaseHTTPRequestHandler):
        def log_message(self, *a):
            pass

        def _send(self, code, body, ctype='application/json', extra=None):
            data = body if isinstance(body, bytes) else (body if isinstance(body, str) else json.dumps(body)).encode()
            self.send_response(code)
            self.send_header('Content-Type', ctype)
            self.send_header('Content-Length', str(len(data)))
            self.send_header('Cache-Control', 'no-store')
            for k, v in (extra or {}).items():
                self.send_header(k, v)
            self.end_headers()
            self.wfile.write(data)

        def do_GET(self):
            path = self.path.split('?')[0]
            if path == '/':
                return self._send(200, open(page, 'rb').read(), 'text/html; charset=utf-8')
            if path == '/api/status':
                return self._send(200, {**runner.status(), **ros.status(), 'conn': conn.status(),
                                        'default_host': args.host, 'max_velocity': args.max_velocity,
                                        'session_log': os.path.basename(logs.session_path)})
            if path == '/api/live':
                return self._send(200, {**live.snapshot(), 'state': ros.status().get('state_name')})
            if path == '/api/plans':
                return self._send(200, live.plans_list())
            if path == '/api/scene':
                return self._send(200, load_scene())
            if path == '/api/defaults':
                return self._send(200, read_pattern_defaults())
            if path == '/api/history':
                return self._send(200, list(logs.lines))
            if path == '/api/logs':
                files = sorted((f for f in os.listdir(logs.folder) if f.endswith('.log')), reverse=True)[:100]
                return self._send(200, files)
            if path.startswith('/vendor/'):   # three.js r160 (MIT), shipped next to this file: works offline
                full = os.path.normpath(os.path.join(HERE, path.lstrip('/')))
                if not full.startswith(os.path.join(HERE, 'vendor')) or not os.path.isfile(full):
                    return self._send(404, {'error': 'not found'})
                return self._send(200, open(full, 'rb').read(), 'text/javascript; charset=utf-8',
                                  {'Cache-Control': 'max-age=86400'})
            if path.startswith('/logs/'):
                name = os.path.basename(path[6:])
                full = os.path.join(logs.folder, name)
                if not name.endswith(('.log', '.json')) or not os.path.isfile(full):
                    return self._send(404, {'error': 'no such log'})
                return self._send(200, open(full, 'rb').read(), 'text/plain; charset=utf-8',
                                  {'Content-Disposition': f'inline; filename="{name}"'})
            if path == '/events':
                q = logs.subscribe()
                self.send_response(200)
                self.send_header('Content-Type', 'text/event-stream')
                self.send_header('Cache-Control', 'no-store')
                self.end_headers()
                try:
                    while True:
                        try:
                            e = q.get(timeout=15)
                            self.wfile.write(f'data: {json.dumps(e)}\n\n'.encode())
                        except queue.Empty:
                            self.wfile.write(b': ping\n\n')
                        self.wfile.flush()
                except (BrokenPipeError, ConnectionResetError, OSError):
                    pass
                finally:
                    logs.unsubscribe(q)
                return
            self._send(404, {'error': 'not found'})

        def do_POST(self):
            n = int(self.headers.get('Content-Length') or 0)
            try:
                body = json.loads(self.rfile.read(n) or b'{}')
            except ValueError:
                return self._send(400, {'error': 'bad JSON'})
            if self.path == '/api/run':
                job, err = check_job(body, args.max_velocity)
                if err:
                    logs.add('ERROR', 'panel', f'Run refused: {err}')
                    return self._send(400, {'error': err})
                ok, err = runner.start(job)
                return self._send(200 if ok else 409, {'ok': ok, 'error': err})
            if self.path.startswith('/api/conn/'):
                act = self.path[len('/api/conn/'):]
                target = 'real' if body.get('target') == 'real' else 'sim'
                host = re.sub(r'[^0-9A-Za-z.\-]', '', str(body.get('host') or args.host))[:64]
                acts = {'test': lambda: conn.test(target, host), 'connect': lambda: conn.connect(target, host),
                        'disconnect': conn.disconnect, 'moveit_start': conn.start_moveit,
                        'moveit_stop': conn.stop_moveit, 'planes_on': lambda: conn.planes(True),
                        'planes_off': lambda: conn.planes(False), 'servo_on': conn.servo_on,
                        'vacuum_on': lambda: conn.vacuum(True), 'vacuum_off': lambda: conn.vacuum(False)}
                if act not in acts:
                    return self._send(404, {'error': 'unknown action'})
                if runner.running and act not in ('test', 'servo_on'):
                    logs.add('WARN', 'panel', f'"{act}" refused while a run is going; press STOP first.')
                    return self._send(409, {'error': 'a run is going'})
                return self._send(200, {'ok': bool(acts[act]())})
            if self.path == '/api/stop':
                runner.stop()
                return self._send(200, {'ok': True})
            if self.path == '/api/note':
                text = str(body.get('text', ''))[:500]
                if text:
                    logs.add('INFO', 'note', text)
                return self._send(200, {'ok': True})
            self._send(404, {'error': 'not found'})

    return H


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--http-port', type=int, default=8081, help='web page port')
    ap.add_argument('--bind', default='0.0.0.0', help='address to listen on (inside the container)')
    ap.add_argument('--ns', default='/dsr01', help='robot namespace')
    ap.add_argument('--max-velocity', type=float, default=0.3,
                    help='highest velocity scaling the page may ask for (default 0.3)')
    ap.add_argument('--log-dir', default=os.path.join(os.path.dirname(os.path.dirname(HERE)), 'gui_logs', 'motion'),
                    help='where logs are saved (ros2_ws/gui_logs/motion on your Mac)')
    ap.add_argument('--no-ros', action='store_true', help='do not start the ROS listener (testing)')
    ap.add_argument('--demo', action='store_true', help='pretend robot for trying the panel (no ROS)')
    ap.add_argument('--host', default='192.168.137.100', help='default real controller IP shown in the page')
    ap.add_argument('--port', type=int, default=12345, help='controller TCP port')
    ap.add_argument('--timeout', type=float, default=5.0, help='seconds to wait for the controller to answer')
    ap.add_argument('--probe-timeout', type=float, default=3.0, help='seconds for the connection test')
    ap.add_argument('--driver-timeout', type=float, default=60.0, help='seconds to wait for the driver to connect')
    ap.add_argument('--suction-output', type=int, default=12, help='control box digital output for the vacuum')
    args = ap.parse_args()

    logs = Logs(args.log_dir)
    logs.add('INFO', 'panel', f'Motion panel started; session log {logs.session_path}')
    live = Live(logs)
    if args.demo:
        ros = DemoRos(logs, live)
    else:
        ros = NoRos() if args.no_ros else start_ros(logs, args.ns, live)
    runner = Runner(logs, ros, args, live)
    planes = lambda: load_scene().get('planes') or {}   # noqa: E731
    conn = (DemoConnection if args.demo else Connection)(logs, ros, args, planes)
    srv = ThreadingHTTPServer((args.bind, args.http_port), make_handler(logs, runner, ros, args, live, conn))
    srv.daemon_threads = True
    print(f'Motion panel: http://localhost:{args.http_port}   logs: {args.log_dir}', flush=True)

    def bye(*_):
        if runner.running:
            runner.stop()
        for p, what in ((conn.moveit, 'MoveIt'), (conn.driver, 'Driver')):   # only what this panel started
            conn._stop_proc(p, what)
        threading.Thread(target=srv.shutdown, daemon=True).start()
    signal.signal(signal.SIGTERM, bye)
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        bye()
    logs.add('INFO', 'panel', 'Motion panel stopped')


if __name__ == '__main__':
    main()
