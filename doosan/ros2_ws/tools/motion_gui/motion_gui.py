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
RUNNER = os.path.join(HERE, 'motion_runner.py')
PATTERN_FILE = os.path.normpath(os.path.join(HERE, '..', '..', 'src', 'm1013_brick', 'scripts', 'brick_pattern.py'))
ROS_LOG_LINE = re.compile(r'^\[(DEBUG|INFO|WARN|WARNING|ERROR|FATAL)\]\s*(?:\[[\d.]+\]\s*)?\[([^\]]+)\]:\s?(.*)$')
ROS_LEVEL = {10: 'DEBUG', 20: 'INFO', 30: 'WARN', 40: 'ERROR', 50: 'FATAL'}
ROBOT_STATES = {0: 'INITIALIZING', 1: 'STANDBY', 2: 'MOVING', 3: 'SAFE_OFF', 4: 'TEACHING', 5: 'SAFE_STOP',
                6: 'EMERGENCY_STOP', 7: 'HOMING', 8: 'RECOVERY', 9: 'SAFE_STOP2', 10: 'SAFE_OFF2', 15: 'NOT_READY'}
RUNNER_NODE = 'brick_pattern'      # Robot('brick_pattern') in brick_pattern.main(); its lines come via stdout
DIRECTIONS = ['+x', '-x', '+y', '-y', 'down']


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
        pattern = []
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
        if not pattern:
            return None, 'add at least one point'
        clean = {'name': str(job.get('name') or 'run')[:40], 'pattern': pattern,
                 'repeat': int(job.get('repeat', 1)),
                 'stop_if_no_contact': bool(job.get('stop_if_no_contact')),
                 'keep_tool_level': bool(job.get('keep_tool_level')), 'config': {}}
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


# ---------------------------------------------------------------- the run (subprocess)

class Runner:
    def __init__(self, logs, ros, args):
        self.logs, self.ros, self.args = logs, ros, args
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

    def status(self):
        return {'ros': False, 'ros_error': self.error}


def start_ros(logs, ns):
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
        from dsr_msgs2.srv import GetCurrentPosx, GetRobotState, MoveStop
    except ImportError as e:
        r = NoRos()
        r.error = f'ROS not available ({e}); no MoveIt log, robot state or quick stop from the panel'
        logs.add('WARN', 'panel', r.error)
        return r

    class RosSide(Node):
        available = True

        def __init__(self):
            super().__init__('m1013_motion_panel')
            cbg = ReentrantCallbackGroup()
            self.st = {'ros': True, 'state': None, 'state_name': None, 'pose': None, 'joints': None, 'data_age': None}
            self.last_data = None
            self.create_subscription(Log, '/rosout', self.on_rosout, 500, callback_group=cbg)
            self.create_subscription(RobotError, f'{ns}/error', self.on_error, 50, callback_group=cbg)
            self.create_subscription(JointState, f'{ns}/joint_states', self.on_joints, 10, callback_group=cbg)
            self.c_state = self.create_client(GetRobotState, f'{ns}/system/get_robot_state', callback_group=cbg)
            self.c_pose = self.create_client(GetCurrentPosx, f'{ns}/aux_control/get_current_posx', callback_group=cbg)
            self.c_stop = self.create_client(MoveStop, f'{ns}/motion/move_stop', callback_group=cbg)
            self.GetRobotState, self.GetCurrentPosx, self.MoveStop = GetRobotState, GetCurrentPosx, MoveStop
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
            pos = dict(zip(msg.name, msg.position))
            j = [pos.get(f'joint_{i}') for i in range(1, 7)]
            if None not in j:
                self.st['joints'] = [round(math.degrees(v), 1) for v in j]
                self.last_data = time.time()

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


# ---------------------------------------------------------------- web server

def make_handler(logs, runner, ros, args):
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
                return self._send(200, {**runner.status(), **ros.status(), 'max_velocity': args.max_velocity,
                                        'session_log': os.path.basename(logs.session_path)})
            if path == '/api/defaults':
                return self._send(200, read_pattern_defaults())
            if path == '/api/history':
                return self._send(200, list(logs.lines))
            if path == '/api/logs':
                files = sorted((f for f in os.listdir(logs.folder) if f.endswith('.log')), reverse=True)[:100]
                return self._send(200, files)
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
    ap.add_argument('--port', type=int, default=8081)
    ap.add_argument('--bind', default='0.0.0.0', help='address to listen on (inside the container)')
    ap.add_argument('--ns', default='/dsr01', help='robot namespace')
    ap.add_argument('--max-velocity', type=float, default=0.3,
                    help='highest velocity scaling the page may ask for (default 0.3)')
    ap.add_argument('--log-dir', default=os.path.join(os.path.dirname(os.path.dirname(HERE)), 'gui_logs', 'motion'),
                    help='where logs are saved (ros2_ws/gui_logs/motion on your Mac)')
    ap.add_argument('--no-ros', action='store_true', help='do not start the ROS listener (testing)')
    args = ap.parse_args()

    logs = Logs(args.log_dir)
    logs.add('INFO', 'panel', f'Motion panel started; session log {logs.session_path}')
    ros = NoRos() if args.no_ros else start_ros(logs, args.ns)
    runner = Runner(logs, ros, args)
    srv = ThreadingHTTPServer((args.bind, args.port), make_handler(logs, runner, ros, args))
    srv.daemon_threads = True
    print(f'Motion panel: http://localhost:{args.port}   logs: {args.log_dir}', flush=True)

    def bye(*_):
        if runner.running:
            runner.stop()
        threading.Thread(target=srv.shutdown, daemon=True).start()
    signal.signal(signal.SIGTERM, bye)
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        bye()
    logs.add('INFO', 'panel', 'Motion panel stopped')


if __name__ == '__main__':
    main()
