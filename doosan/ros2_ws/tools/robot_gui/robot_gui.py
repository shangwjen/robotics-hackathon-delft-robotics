#!/usr/bin/env python3
"""M1013 Control Panel: a live log and simple controls for the Doosan M1013, in your browser.

Works with the simulator (Doosan virtual controller) and the real robot. It talks to the
Doosan ROS 2 driver (dsr_controller2) through its services, the same way Doosan's Python API does.
Separate from the brick pick-and-drop program; it does not change that package.

    ./run.sh gui                      then open http://localhost:8080
    python3 robot_gui.py --help       all options (speed limits, port, suction output, ...)

What it shows in the log, live:
  * every command you press and the controller's answer (ok / FAILED / timeout)
  * connection checks (is the controller reachable on port 12345, how long it took)
  * the driver's own output while it connects (when the GUI starts the driver)
  * all ROS log messages (/rosout) and controller alarms (/dsr01/error)
  * robot state changes (STANDBY, MOVING, SAFE_OFF, ...) and robot mode changes

Safety: speeds are limited on the server side (lower limits for the real robot), jog only
moves while you hold the button and stops by itself if the browser goes quiet, and the
STOP button (or the Esc key) sends a quick stop. Keep the pendant's emergency stop within reach.
"""
import argparse
import collections
import datetime
import json
import math
import os
import queue
import re
import signal
import socket
import subprocess
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rcl_interfaces.msg import Log
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, UInt8MultiArray
from dsr_msgs2.msg import RobotError, RobotDisconnection
from dsr_msgs2.srv import (ChangeOperationSpeed, GetCtrlBoxDigitalOutput, GetCurrentPosx,
                           GetLastAlarm, GetRobotMode, GetRobotState, Jog, MoveJoint, MoveLine,
                           MoveStop, SetCtrlBoxDigitalOutput, SetRobotControl, SetRobotMode)

HERE = os.path.dirname(os.path.abspath(__file__))
ROS_ENV = ('source /opt/ros/jazzy/setup.bash; source /opt/dsr_ws/install/setup.bash; '
           '[ -f /ros2_ws/install/setup.bash ] && source /ros2_ws/install/setup.bash; ')

# Where the simulator's virtual controller is reached: the "emulator" container by name on
# Docker's network (Mac), or 127.0.0.1 when the container shares the laptop's network (Linux).
EMU = os.environ.get('EMULATOR_HOST', 'emulator')
# Everything a driver launch starts (same list as ./run.sh brick), so switching leaves nothing behind.
DRIVER_NODES = 'ros2_control_node|mujoco_bridge|robot_state_publisher|rviz2|spawner|io_suction_bridge|brick_pick_drop'

ROBOT_STATES = {0: 'INITIALIZING', 1: 'STANDBY', 2: 'MOVING', 3: 'SAFE_OFF', 4: 'TEACHING',
                5: 'SAFE_STOP', 6: 'EMERGENCY_STOP', 7: 'HOMING', 8: 'RECOVERY',
                9: 'SAFE_STOP2', 10: 'SAFE_OFF2', 15: 'NOT_READY'}
STATE_HINTS = {
    3: 'Servo is off. Press "Servo on / reset" (or Servo On on the pendant).',
    5: 'Protective stop (e.g. collision). Press "Servo on / reset" to clear it.',
    6: 'Emergency stop is pressed. Release it, then press "Servo on / reset".',
    9: 'Protective stop. Press "Servo on / reset" to clear it.',
    10: 'Servo is off. Press "Servo on / reset".',
}
ROBOT_MODES = {0: 'MANUAL', 1: 'AUTONOMOUS', 2: 'MEASURE'}
ERR_LEVEL = {1: 'INFO', 2: 'WARN', 3: 'ERROR'}
ERR_GROUP = {1: 'SYSTEM', 2: 'MOTION', 3: 'TP', 4: 'INVERTER', 5: 'SAFETY_CONTROLLER'}
ROS_LEVEL = {10: 'DEBUG', 20: 'INFO', 30: 'WARN', 40: 'ERROR', 50: 'FATAL'}
ROS_LOG_LINE = re.compile(r'\[(DEBUG|INFO|WARN|ERROR|FATAL)\] \[[\d.]+\] \[([^\]]+)\]: ')
JOG_AXES = ['J1', 'J2', 'J3', 'J4', 'J5', 'J6', 'X', 'Y', 'Z', 'RX', 'RY', 'RZ']
QUICK_STOP = 1          # DR_QSTOP: stop category 2, no STO
SERVO_ON = 3            # CONTROL_RESET_SAFET_OFF / CONTROL_SERVO_ON
RESET_SAFE_STOP = 2     # CONTROL_RESET_SAFE_STOP


# ----------------------------------------------------------------------------------------
# Log hub: keeps recent lines, writes them to a file, pushes them to every open browser tab.
# ----------------------------------------------------------------------------------------
class Hub:
    def __init__(self, log_dir):
        self.lines = collections.deque(maxlen=3000)
        self.clients = []
        self.lock = threading.Lock()
        os.makedirs(log_dir, exist_ok=True)
        name = datetime.datetime.now().strftime('robot_gui_%Y%m%d_%H%M%S.log')
        self.path = os.path.join(log_dir, name)
        self.file = open(self.path, 'a', buffering=1)

    def log(self, source, level, text):
        now = time.time()
        stamp = datetime.datetime.fromtimestamp(now).strftime('%H:%M:%S.%f')[:-3]
        entry = {'t': stamp, 'src': source, 'lvl': level, 'msg': str(text).rstrip()}
        with self.lock:
            self.lines.append(entry)
            self.file.write(f"{stamp} {level:5} {source:7} {entry['msg']}\n")
            for q in self.clients:
                q.put(('log', entry))
        print(f"{stamp} {level:5} {source:7} {entry['msg']}", flush=True)

    def push(self, kind, data):
        with self.lock:
            for q in self.clients:
                q.put((kind, data))

    def subscribe(self):
        q = queue.Queue()
        with self.lock:
            backlog = list(self.lines)
            self.clients.append(q)
        return q, backlog

    def unsubscribe(self, q):
        with self.lock:
            if q in self.clients:
                self.clients.remove(q)


# ----------------------------------------------------------------------------------------
# ROS side: talks to the Doosan driver.
# ----------------------------------------------------------------------------------------
class Robot(Node):
    def __init__(self, hub, args):
        super().__init__('m1013_control_panel')
        self.hub, self.args = hub, args
        self.ns = '/' + args.ns.strip('/')
        self.cbg = ReentrantCallbackGroup()
        self.clients_ = {}
        self.pending = {}
        self.driver = None             # subprocess we started (or None)
        self.driver_target = None
        self.connecting = False
        self.rosout_seen = False
        self.rosout_names = set()     # loggers whose lines arrive on /rosout
        self.st = {'connected': False, 'target': None, 'target_detail': '', 'state': None,
                   'mode': None, 'joints': None, 'posx': None, 'vacuum': None,
                   'vacuum_cmd': None, 'jogging': None, 'driver_owned': False,
                   'last_data': 0.0}
        self.jog_axis = None
        self.jog_ref = 0
        self.jog_last_keepalive = 0.0
        self.jog_lock = threading.Lock()
        self.act_seq = 0
        self.move_act = None           # the move currently being watched
        self.stale_warned = False

        self.create_subscription(Log, '/rosout', self.on_rosout, 200, callback_group=self.cbg)
        self.create_subscription(JointState, f'{self.ns}/joint_states', self.on_joints, 10,
                                 callback_group=self.cbg)
        self.create_subscription(RobotError, f'{self.ns}/error', self.on_error, 50,
                                 callback_group=self.cbg)
        self.create_subscription(RobotDisconnection, f'{self.ns}/robot_disconnection',
                                 self.on_disconnect, 10, callback_group=self.cbg)
        self.create_subscription(UInt8MultiArray, f'{self.ns}/io/ctrl_box_digital_input_state',
                                 self.on_io, 10, callback_group=self.cbg)
        # Simulator only: the MuJoCo suction plugin listens here (the emulator doesn't report
        # digital outputs back). Nothing listens to it on the real robot.
        self.suction_pub = self.create_publisher(Bool, f'{self.ns}/suction/command', 10)
        self.create_timer(0.5, self.poll, callback_group=self.cbg)
        self.create_timer(0.1, self.jog_watchdog, callback_group=self.cbg)

    # ---------------- helpers ----------------
    def log(self, level, text, src='gui'):
        self.hub.log(src, level, text)

    def cli(self, srv_type, name):
        key = f'{self.ns}/{name}'
        if key not in self.clients_:
            self.clients_[key] = self.create_client(srv_type, key, callback_group=self.cbg)
        return self.clients_[key]

    def driver_ready(self):
        return self.cli(MoveJoint, 'motion/move_joint').service_is_ready()

    def call(self, srv_type, name, timeout=5.0, quiet=False, **fields):
        """Call a driver service and wait for the answer. Returns (ok, response or reason)."""
        c = self.cli(srv_type, name)
        if not c.service_is_ready():
            return False, 'driver not running (service not available)'
        req = srv_type.Request()
        for k, v in fields.items():
            setattr(req, k, v)
        done = threading.Event()
        fut = c.call_async(req)
        fut.add_done_callback(lambda _f: done.set())
        if not done.wait(timeout):
            fut.cancel()
            return False, f'TIMEOUT: no answer from the driver within {timeout:g} s'
        res = fut.result()
        if res is None:
            return False, 'no response'
        ok = bool(getattr(res, 'success', True))
        return ok, res

    # Every button press becomes an "activity" the page shows with a live countdown:
    # waiting -> ok / FAILED / TIMEOUT (and moving -> done / stopped / TIMEOUT for moves).
    def act_begin(self, label, timeout):
        self.act_seq += 1
        a = {'id': self.act_seq, 'label': label, 'status': 'waiting', 't0': time.time(),
             'phase_t0': time.time(), 'timeout': timeout, 'detail': ''}
        self.push_act(a)
        return a

    def act_set(self, a, status, detail='', timeout=None):
        a['status'], a['detail'] = status, detail
        if timeout is not None:
            a['timeout'], a['phase_t0'] = timeout, time.time()
        a['elapsed'] = round(time.time() - a['t0'], 2)
        self.push_act(a)

    def push_act(self, a):
        d = dict(a)
        d['age'] = round(time.time() - a['phase_t0'], 2)   # browser counts on from here
        d['elapsed'] = round(time.time() - a['t0'], 2)
        self.hub.push('act', d)

    def command(self, label, srv_type, name, timeout=None, act=None, **fields):
        timeout = timeout or self.args.timeout
        self.log('CMD', f'> {label}', 'cmd')
        a = act or self.act_begin(label, timeout)
        t0 = time.time()
        ok, res = self.call(srv_type, name, timeout, **fields)
        ms = (time.time() - t0) * 1000
        if ok:
            self.log('OK', f'< {label}: ok ({ms:.0f} ms)', 'cmd')
            self.act_set(a, 'ok', f'controller answered in {ms:.0f} ms')
        else:
            reason = res if isinstance(res, str) else 'controller answered success=false'
            status = 'timeout' if reason.startswith('TIMEOUT') else 'failed'
            self.log('ERROR', f'< {label}: {status.upper()} ({reason})', 'cmd')
            self.act_set(a, status, reason)
            if status == 'timeout':
                self.log('WARN', 'The controller did not answer in time. Check the network cable and that '
                                 'the driver is still connected (see Driver/ROS lines). The command may '
                                 'still run late: press STOP if the robot moves unexpectedly.', 'cmd')
            if not isinstance(res, str):
                self.report_last_alarm()
        return ok, a

    def report_last_alarm(self):
        ok, res = self.call(GetLastAlarm, 'system/get_last_alarm', 2.0)
        if ok and not isinstance(res, str):
            a = res.log_alarm
            if a.index or a.group:
                params = ' '.join(p for p in a.param if p)
                self.log('WARN', f'Last controller alarm: group {ERR_GROUP.get(a.group, a.group)} '
                                 f'code {a.index} {params}'.rstrip(), 'robot')

    def limits(self):
        a = self.args
        if self.st['target'] == 'sim':
            return dict(jv=a.sim_joint_vel, lv=a.sim_linear_vel, jog=a.sim_jog_pct)
        return dict(jv=a.real_joint_vel, lv=a.real_linear_vel, jog=a.real_jog_pct)

    def clamp(self, what, value, top):
        value = abs(float(value))
        if value > top:
            self.log('WARN', f'{what} {value:g} is above the limit; using {top:g}')
            return top
        return max(value, 0.1)

    # ---------------- subscriptions ----------------
    def on_rosout(self, msg):
        if msg.name == self.get_name() or msg.name.endswith('m1013_control_panel'):
            return
        self.rosout_seen = True
        self.rosout_names.add(msg.name)
        lvl = ROS_LEVEL.get(msg.level, 'INFO')
        if lvl == 'DEBUG':
            return
        self.log(lvl, f'[{msg.name}] {msg.msg}', 'ros')

    def on_joints(self, msg):
        pos = dict(zip(msg.name, msg.position))
        j = [pos.get(f'joint_{i}') for i in range(1, 7)]
        if None not in j:
            self.st['joints'] = [round(math.degrees(v), 2) for v in j]
            self.st['last_data'] = time.time()

    def on_error(self, msg):
        lvl = {1: 'INFO', 2: 'WARN', 3: 'ERROR'}.get(msg.level, 'ERROR')
        text = ' | '.join(s for s in (msg.msg1, msg.msg2, msg.msg3) if s)
        self.log(lvl, f'Controller alarm ({ERR_LEVEL.get(msg.level, msg.level)}, '
                      f'{ERR_GROUP.get(msg.group, msg.group)}, code {msg.code}): {text}', 'robot')

    def on_disconnect(self, _msg):
        self.log('ERROR', 'Driver reports the controller DISCONNECTED (network cable, controller '
                          'power or another program took over the connection).', 'robot')

    def on_io(self, msg):
        i = 16 + self.args.suction_output - 1
        if len(msg.data) > i:
            self.st['vacuum'] = bool(msg.data[i])

    # ---------------- polling ----------------
    def poll(self):
        ready = self.driver_ready()
        if ready != self.st['connected']:
            self.st['connected'] = ready
            if ready:
                self.detect_target()
                self.log('OK', f'Driver is up: connected to {self.st["target_detail"]}.')
            elif not self.connecting:
                self.log('WARN', 'Driver went away (its services are no longer available).')
                self.st.update(state=None, mode=None, posx=None)
        if ready:
            self.poll_one('state', GetRobotState, 'system/get_robot_state', {})
            self.poll_one('mode', GetRobotMode, 'system/get_robot_mode', {})
            self.poll_one('posx', GetCurrentPosx, 'aux_control/get_current_posx', {'ref': 0})
            age = time.time() - self.st['last_data'] if self.st['last_data'] else 0
            if age > self.args.stale_after and not self.stale_warned:
                self.stale_warned = True
                self.log('WARN', f'No position data from the driver for {age:.0f} s (connection may be lost).')
            elif age < 1 and self.stale_warned:
                self.stale_warned = False
                self.log('OK', 'Position data is arriving again.')
        self.hub.push('state', self.public_state())

    def poll_one(self, key, srv_type, name, fields):
        if key in self.pending and not self.pending[key].done():
            return
        c = self.cli(srv_type, name)
        if not c.service_is_ready():
            return
        req = srv_type.Request()
        for k, v in fields.items():
            setattr(req, k, v)
        fut = c.call_async(req)
        fut.add_done_callback(lambda f, k=key: self.on_poll(k, f))
        self.pending[key] = fut

    def on_poll(self, key, fut):
        res = fut.result()
        if res is None or not res.success:
            return
        if key == 'state':
            new = int(res.robot_state)
            old = self.st['state']
            if new != old:
                name = ROBOT_STATES.get(new, str(new))
                lvl = 'WARN' if new in STATE_HINTS else 'INFO'
                prev = ROBOT_STATES.get(old, '-') if old is not None else '-'
                self.log(lvl, f'Robot state: {prev} -> {name}', 'robot')
                if new in STATE_HINTS:
                    self.log('WARN', STATE_HINTS[new], 'robot')
            self.st['state'] = new
        elif key == 'mode':
            new = int(res.robot_mode)
            if new != self.st['mode']:
                self.log('INFO', f'Robot mode: {ROBOT_MODES.get(new, new)}', 'robot')
            self.st['mode'] = new
        elif key == 'posx':
            if res.task_pos_info:
                d = list(res.task_pos_info[0].data)[:6]
                if len(d) == 6:
                    self.st['posx'] = [round(v, 1) for v in d]

    def detect_target(self):
        """Find out whether the running driver talks to the emulator or a real controller,
        from the command lines of the ros2 launch processes in this container."""
        cmds = []
        for pid in os.listdir('/proc'):
            if not pid.isdigit():
                continue
            try:
                with open(f'/proc/{pid}/cmdline', 'rb') as f:
                    c = f.read().replace(b'\0', b' ').decode(errors='ignore')
            except OSError:
                continue
            if 'launch' in c and ('dsr_bringup2' in c or 'm1013_brick' in c):
                cmds.append(c)
        host = None
        for c in cmds:
            m = re.search(r'host:=(\S+)', c)
            if m:
                host = m.group(1)
        is_real = any('mode:=real' in c for c in cmds) and not (host in ('emulator', EMU))
        if cmds and not is_real and all(f'host:={EMU}' in c or 'host:=emulator' in c for c in cmds):
            self.st['target'] = 'sim'
            self.st['target_detail'] = 'the SIMULATOR (Doosan virtual controller)'
        elif host:
            self.st['target'] = 'real'
            self.st['target_detail'] = f'the REAL ROBOT controller at {host}'
        else:
            self.st['target'] = 'real'
            self.st['target_detail'] = 'a controller of unknown type (treated as the real robot: low speed limits)'

    def public_state(self):
        s = dict(self.st)
        s['stale_after'] = self.args.stale_after
        s['state_name'] = ROBOT_STATES.get(s['state'], '-') if s['state'] is not None else '-'
        s['mode_name'] = ROBOT_MODES.get(s['mode'], '-') if s['mode'] is not None else '-'
        s['limits'] = self.limits()
        s['driver_running'] = self.driver is not None and self.driver.poll() is None
        s['connecting'] = self.connecting
        s['data_age'] = round(time.time() - s['last_data'], 1) if s['last_data'] else None
        s['suction_output'] = self.args.suction_output
        return s

    # ---------------- connection ----------------
    def probe(self, host, port, timeout=None):
        """Returns (status, detail) with status ok / timeout / failed."""
        timeout = timeout or self.args.probe_timeout
        self.log('INFO', f'Checking the controller at {host}:{port} (timeout {timeout:g} s) ...')
        t0 = time.time()
        try:
            addr = socket.gethostbyname(host)
        except OSError:
            self.log('ERROR', f'Cannot resolve "{host}". For the simulator, start it with '
                              './run.sh brick (or ./run.sh sim) first.')
            return 'failed', f'cannot resolve {host} (simulator not started?)'
        try:
            s = socket.create_connection((addr, port), timeout=timeout)
            s.close()
            ms = (time.time() - t0) * 1000
            self.log('OK', f'Controller port {port} at {addr} is open (answered in {ms:.0f} ms).')
            return 'ok', f'{addr}:{port} answered in {ms:.0f} ms'
        except socket.timeout:
            self.log('ERROR', f'No answer from {addr}:{port} within {timeout:.0f} s.')
            self.log('INFO', 'Check: Ethernet cable plugged into the controller, the Mac\'s Ethernet '
                             'has a fixed IP on the same network (e.g. 192.168.137.50 / 255.255.255.0), '
                             'controller is powered on, and `ping ' + addr + '` works on the Mac.')
            return 'timeout', f'TIMEOUT: no answer from {addr}:{port} within {timeout:g} s'
        except ConnectionRefusedError:
            self.log('ERROR', f'{addr} answered but refused port {port}.')
            self.log('INFO', 'The controller is reachable but not accepting connections yet: wait until '
                             'it has finished booting, check the port, and that no other program is connected.')
            return 'failed', f'{addr} refused port {port}'
        except OSError as e:
            self.log('ERROR', f'Cannot reach {addr}:{port}: {e}')
            return 'failed', f'cannot reach {addr}:{port}: {e}'

    def test_connection(self, target, host):
        host = EMU if target == 'sim' else host
        label = f'Test connection ({"simulator" if target == "sim" else "real robot " + host})'
        self.log('CMD', f'> {label}', 'cmd')
        if self.driver_ready():
            a = self.act_begin(label, self.args.timeout)
            self.detect_target()
            self.log('OK', f'Driver is running and connected to {self.st["target_detail"]}.')
            t0 = time.time()
            ok, res = self.call(GetRobotState, 'system/get_robot_state', self.args.timeout)
            if ok:
                name = ROBOT_STATES.get(res.robot_state, res.robot_state)
                ms = (time.time() - t0) * 1000
                self.log('OK', f'Controller answers in {ms:.0f} ms: robot state {name}.')
                self.act_set(a, 'ok', f'controller answered in {ms:.0f} ms, state {name}')
            else:
                self.log('ERROR', f'Driver is up but the controller did not answer: {res}')
                self.act_set(a, 'timeout' if str(res).startswith('TIMEOUT') else 'failed', str(res))
            return
        a = self.act_begin(label, self.args.probe_timeout)
        self.log('INFO', 'Driver is not running yet (that is fine; Connect starts it).')
        status, detail = self.probe(host, self.args.port)
        self.act_set(a, status, detail)
        if status == 'ok':
            self.log('OK', 'Test passed: press Connect to start the driver.')

    def connect(self, target, host, rviz):
        if self.connecting:
            self.log('WARN', 'Already connecting, please wait.')
            return
        self.connecting = True
        try:
            self._connect(target, host, rviz)
        finally:
            self.connecting = False

    def _connect(self, target, host, rviz):
        host = EMU if target == 'sim' else host
        label = 'simulator' if target == 'sim' else f'real robot at {host}'
        self.log('CMD', f'> Connect to {label}', 'cmd')
        a = self.act_begin(f'Connect to {label}', self.args.probe_timeout)
        if self.driver_ready():
            self.detect_target()
            if self.st['target'] == target:
                self.log('OK', f'A driver is already running (connected to {self.st["target_detail"]}); '
                               'the panel is attached to it.')
                self.act_set(a, 'ok', 'attached to the running driver')
                return
            new = 'the SIMULATOR' if target == 'sim' else f'the REAL ROBOT at {host}'
            self.log('WARN', f'Switching from {self.st["target_detail"]} to {new}: stopping the running driver.')
            self.act_set(a, 'waiting', 'stopping the running driver', timeout=15)
            self.stop_jog('switching target')
            m, self.move_act = self.move_act, None
            if m is not None:
                self.act_set(m, 'stopped', 'switching target')
                self.call(MoveStop, 'motion/move_stop', 3.0, stop_mode=QUICK_STOP)
            self.stop_driver()
            self.kill_all_drivers()
            t0 = time.time()
            while self.driver_ready() and time.time() - t0 < 10:
                time.sleep(0.5)
            if self.driver_ready():
                self.log('ERROR', 'The running driver did not stop within 10 s; not switching. '
                                  'Stop it in its terminal (Ctrl+C) or with ./run.sh stop, then press Connect again.')
                self.act_set(a, 'failed', 'running driver did not stop')
                return
            self.st.update(connected=False, state=None, mode=None, posx=None, joints=None, last_data=0.0)
            self.log('OK', 'Previous driver stopped.')
            self.act_set(a, 'waiting', 'checking the controller', timeout=self.args.probe_timeout)
        status, detail = self.probe(host, self.args.port)
        if status == 'failed' and 'refused' in detail and target == 'real':
            # Some controllers turn away a bare test connection but accept the driver's own
            # login, so try the driver anyway and let its log say what happens.
            self.log('WARN', 'The quick port test was refused; starting the driver anyway, its log will show the real reason.')
            status = 'ok'
        if status != 'ok':
            self.act_set(a, status, detail)
            if target == 'sim':
                self.log('INFO', 'Start the simulator in another terminal with ./run.sh brick '
                                 '(or ./run.sh sim), then press Connect again.')
            return
        mode = 'virtual' if target == 'sim' else 'real'
        gui = 'true' if rviz else 'false'
        if target == 'sim' and os.path.isdir('/ros2_ws/install/m1013_brick'):
            # The brick scene: MuJoCo view with the suction tool (same as ./run.sh brick, without
            # its rebuild and emulator restart).
            launch = f'ros2 launch m1013_brick sim.launch.py host:={host} port:={self.args.port} gui:={gui}'
        else:
            launch = (f'ros2 launch dsr_bringup2 dsr_bringup2_rviz.launch.py mode:={mode} host:={host} '
                      f'port:={self.args.port} model:=m1013 gui:={gui}')
            if target == 'sim':
                self.log('INFO', 'Tip: for the MuJoCo physics view, run ./run.sh brick once (it builds the '
                                 'brick scene); the panel then attaches to it or starts it itself.')
        self.stop_driver()
        self.kill_stray_drivers()
        self.log('INFO', f'Starting the Doosan driver: {launch}')
        self.st['target'] = target
        self.driver = subprocess.Popen(['bash', '-c', ROS_ENV + 'exec ' + launch],
                                       stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                                       start_new_session=True, text=True, bufsize=1)
        self.st['driver_owned'] = True
        threading.Thread(target=self.read_driver, args=(self.driver,), daemon=True).start()
        limit = self.args.driver_timeout
        self.act_set(a, 'waiting', 'starting the driver and connecting to the controller', timeout=limit)
        t0 = time.time()
        while time.time() - t0 < limit:
            if self.driver.poll() is not None:
                self.log('ERROR', f'The driver stopped during connection (exit code {self.driver.returncode}). '
                                  'See the driver lines above for the reason.')
                self.act_set(a, 'failed', f'driver exited with code {self.driver.returncode}')
                self.st['driver_owned'] = False
                return
            if self.driver_ready():
                break
            if int(time.time() - t0) % 5 == 0 and time.time() - t0 > 1:
                self.log('INFO', f'Waiting for the driver ... {time.time() - t0:.0f} s')
            time.sleep(1)
        else:
            self.log('ERROR', f'TIMEOUT: the driver did not come up within {limit:g} s. '
                              'Press Disconnect and check the Driver lines above.')
            self.act_set(a, 'timeout', f'TIMEOUT: driver not ready after {limit:g} s')
            # Don't leave it retrying in the background: repeated failed logins can make the
            # controller refuse further connections.
            self.log('INFO', 'Stopping the driver so it does not keep retrying in the background.')
            self.stop_driver()
            return
        time.sleep(1.0)
        self.detect_target()
        self.st['connected'] = True
        ok, res = self.call(GetRobotState, 'system/get_robot_state', self.args.timeout)
        if ok:
            s = int(res.robot_state)
            self.log('OK', f'Connected to {self.st["target_detail"]}. Robot state: {ROBOT_STATES.get(s, s)}.')
            self.act_set(a, 'ok', f'connected in {time.time() - a["t0"]:.1f} s, state {ROBOT_STATES.get(s, s)}')
            if s in STATE_HINTS:
                self.log('WARN', STATE_HINTS[s], 'robot')
        else:
            self.log('ERROR', f'Driver started but the controller does not answer: {res}')
            self.act_set(a, 'timeout' if str(res).startswith('TIMEOUT') else 'failed', str(res))

    def read_driver(self, proc):
        for line in proc.stdout:
            line = line.rstrip()
            if not line:
                continue
            # ROS log lines also arrive on /rosout; show them once.
            # (Only for loggers seen on /rosout: the Doosan hardware interface logs to the
            # console only, and those lines are the ones that explain connection problems.)
            m = ROS_LOG_LINE.search(line)
            if m and m.group(2) in self.rosout_names:
                continue
            low = line.lower()
            lvl = 'ERROR' if any(w in low for w in ('error', 'fail', 'not found', 'no such file', 'refused', 'timeout')) else 'WARN' if 'warn' in low else 'INFO'
            self.log(lvl, line, 'driver')
        self.log('INFO', f'Driver process ended (exit code {proc.wait()}).', 'driver')

    def disconnect(self):
        self.log('CMD', '> Disconnect', 'cmd')
        self.stop_jog('disconnect')
        if self.driver is None or self.driver.poll() is not None:
            if self.driver_ready():
                self.log('INFO', 'The driver was started outside this panel (./run.sh ...). It keeps '
                                 'running; stop it with Ctrl+C in its terminal or ./run.sh stop.')
            else:
                self.log('INFO', 'Nothing to disconnect.')
            return
        self.log('INFO', 'Stopping the driver this panel started ...')
        self.stop_driver()

    def kill_stray_drivers(self):
        """Stop leftover driver processes (from an earlier failed Connect) in this container
        that are not answering; they keep retrying the controller login."""
        if self.driver_ready():
            return
        r = subprocess.run(['pkill', '-INT', '-f', 'ros2_control_node|dsr_bringup2_rviz'], capture_output=True)
        if r.returncode == 0:
            self.log('INFO', 'Stopped a leftover driver from an earlier attempt.')
            time.sleep(3)
            subprocess.run(['pkill', '-KILL', '-f', 'ros2_control_node|dsr_bringup2_rviz'], capture_output=True)

    def kill_all_drivers(self):
        """Stop every driver launch and its nodes in this container, including ones started
        outside the panel (./run.sh sim / brick / real), like ./run.sh brick does."""
        for pattern in ('ros2 launch', DRIVER_NODES):
            subprocess.run(['pkill', '-INT', '-f', pattern], capture_output=True)
        time.sleep(3)
        for pattern in ('ros2 launch', DRIVER_NODES):
            subprocess.run(['pkill', '-KILL', '-f', pattern], capture_output=True)

    def stop_driver(self):
        p = self.driver
        if p is None or p.poll() is not None:
            return
        for sig, wait in ((signal.SIGINT, 10), (signal.SIGTERM, 5), (signal.SIGKILL, 2)):
            try:
                os.killpg(p.pid, sig)
            except ProcessLookupError:
                break
            try:
                p.wait(wait)
                break
            except subprocess.TimeoutExpired:
                continue
        self.st['driver_owned'] = False
        self.log('OK', 'Driver stopped.')

    # ---------------- robot commands ----------------
    def ensure_mode(self, mode):
        if self.st['mode'] == mode:
            return True
        ok, _ = self.command(f'set robot mode {ROBOT_MODES[mode]}', SetRobotMode,
                             'system/set_robot_mode', robot_mode=mode)
        if ok:
            self.st['mode'] = mode
        return ok

    def movej(self, joints, vel, acc, relative):
        lim = self.limits()
        vel = self.clamp('Joint speed', vel, lim['jv'])
        acc = self.clamp('Joint acceleration', acc, lim['jv'] * 2)
        if not self.ensure_mode(1):
            return
        j = [float(v) for v in joints]
        kind = 'by' if relative else 'to'
        now = self.st['joints']
        target = [a + b for a, b in zip(now, j)] if (relative and now) else (None if relative else j)
        dist = max(abs(v) for v in j) if relative else (max(abs(a - b) for a, b in zip(now, j)) if now else 180)
        ok, a = self.command(f'movej {kind} [{", ".join(f"{v:g}" for v in j)}] deg at {vel:g} deg/s',
                             MoveJoint, 'motion/move_joint', pos=j, vel=vel, acc=acc, time=0.0, radius=0.0,
                             mode=1 if relative else 0, blend_type=0, sync_type=1)
        if ok:
            self.watch_move(a, dist / vel + 2 * vel / acc, target)

    def movel(self, pose, vel, acc, relative, ref):
        lim = self.limits()
        vel = self.clamp('Linear speed', vel, lim['lv'])
        acc = self.clamp('Linear acceleration', acc, lim['lv'] * 2)
        if not self.ensure_mode(1):
            return
        p = [float(v) for v in pose]
        kind = 'by' if relative else 'to'
        frame = 'tool' if ref == 1 else 'base'
        now = self.st['posx']
        if relative:
            dist = math.dist(p[:3], (0, 0, 0))
        else:
            dist = math.dist(p[:3], now[:3]) if now else 1500
        ok, a = self.command(f'movel {kind} [{", ".join(f"{v:g}" for v in p)}] mm/deg ({frame} frame) at {vel:g} mm/s',
                             MoveLine, 'motion/move_line', pos=p, vel=[vel, 30.0], acc=[acc, 60.0], time=0.0,
                             radius=0.0, ref=int(ref), mode=1 if relative else 0, blend_type=0, sync_type=1)
        if ok:
            # rotation-only moves: allow for the 30 deg/s rotation speed too
            rot = max((abs(v) for v in p[3:]), default=0) if relative else 180
            self.watch_move(a, max(dist / vel, min(rot, 180) / 30.0) + 2 * vel / acc, None)

    def watch_move(self, a, estimate, target_joints):
        """After the controller accepts a move, follow it until it finishes, is stopped, or takes
        far longer than it should (TIMEOUT)."""
        limit = round(estimate * 1.5 + self.args.move_margin, 1)
        self.act_set(a, 'moving', f'expected about {estimate:.1f} s', timeout=limit)
        self.move_act = a
        t0, seen_moving = time.time(), False
        while True:
            time.sleep(0.2)
            if self.move_act is not a:            # STOP pressed or a new move replaced this one
                if a['status'] == 'moving':
                    self.act_set(a, 'stopped', 'replaced by a newer command')
                return
            s, el = self.st['state'], time.time() - t0
            if s == 2:
                seen_moving = True
            near = (target_joints is not None and self.st['joints'] is not None and
                    max(abs(x - y) for x, y in zip(self.st['joints'], target_joints)) < 0.5)
            if s == 1 and (seen_moving or near or el > 1.5):
                self.act_set(a, 'ok', f'move finished in {el:.1f} s')
                self.log('OK', f'< move finished in {el:.1f} s', 'cmd')
                break
            if s in STATE_HINTS or not self.st['connected']:
                why = ROBOT_STATES.get(s, 'driver lost') if self.st['connected'] else 'driver disconnected'
                self.act_set(a, 'failed', f'move interrupted: {why}')
                self.log('ERROR', f'< move interrupted after {el:.1f} s: robot state {why}', 'cmd')
                break
            if el > limit:
                self.act_set(a, 'timeout', f'TIMEOUT: still not finished after {limit:g} s '
                                           f'(expected about {estimate:.1f} s)')
                self.log('ERROR', f'< move TIMEOUT: not finished after {limit:g} s (expected about '
                                  f'{estimate:.1f} s). Robot state: {ROBOT_STATES.get(s, s)}. Check the robot; '
                                  'press STOP if it is still moving.', 'cmd')
                break
        if self.move_act is a:
            self.move_act = None

    def stop(self):
        self.stop_jog('STOP pressed', quiet=True)
        m, self.move_act = self.move_act, None
        if m is not None:
            self.act_set(m, 'stopped', 'STOP pressed')
        self.command('STOP (quick stop)', MoveStop, 'motion/move_stop', timeout=3.0, stop_mode=QUICK_STOP)

    def servo_on(self):
        s = self.st['state']
        if s in (5, 9):
            self.command('reset protective stop', SetRobotControl, 'system/set_robot_control',
                         robot_control=RESET_SAFE_STOP)
        else:
            self.command('servo on / reset safe-off', SetRobotControl, 'system/set_robot_control',
                         robot_control=SERVO_ON)

    def vacuum(self, on):
        out = self.args.suction_output
        val = 1 if on else 0
        ok, _ = self.command(f'vacuum {"ON" if on else "OFF"} (control box digital output {out} = {val})',
                             SetCtrlBoxDigitalOutput, 'io/set_ctrl_box_digital_output', index=out, value=val)
        if ok:
            self.st['vacuum_cmd'] = bool(on)
            self.suction_pub.publish(Bool(data=bool(on)))

    def speed_override(self, pct):
        pct = int(max(1, min(100, int(pct))))
        self.command(f'controller speed override {pct}%', ChangeOperationSpeed,
                     'motion/change_operation_speed', speed=pct)

    # ---------------- jog (hold to move) ----------------
    def start_jog(self, axis, direction, pct, ref):
        lim = self.limits()
        pct = self.clamp('Jog speed', pct, lim['jog'])
        with self.jog_lock:
            if self.jog_axis is not None and self.jog_axis != axis:
                self._jog_send(self.jog_axis, 0.0)
            if not self.ensure_mode(0):
                return
            speed = pct if direction > 0 else -pct
            self.log('CMD', f'> jog {JOG_AXES[axis]} {"+" if speed > 0 else "-"} at {pct:g}% '
                            f'({"tool" if ref == 1 else "base"} frame) while held', 'cmd')
            a = self.act_begin(f'jog {JOG_AXES[axis]} {"+" if speed > 0 else "-"} {pct:g}%', self.args.timeout)
            ok, res = self.call(Jog, 'motion/jog', self.args.timeout, jog_axis=axis, move_reference=ref, speed=speed)
            if not ok:
                reason = res if isinstance(res, str) else 'controller answered success=false'
                st = 'timeout' if reason.startswith('TIMEOUT') else 'failed'
                self.log('ERROR', f'< jog: {st.upper()} ({reason})', 'cmd')
                self.act_set(a, st, reason)
                return
            self.act_set(a, 'jogging', 'moving while the button is held', timeout=0)
            self.jog_act = a
            self.jog_axis, self.jog_ref = axis, ref
            self.jog_last_keepalive = time.time()
            self.st['jogging'] = JOG_AXES[axis]

    def keepalive(self):
        self.jog_last_keepalive = time.time()

    def _jog_send(self, axis, speed):
        return self.call(Jog, 'motion/jog', 3.0, jog_axis=axis, move_reference=self.jog_ref, speed=speed)

    def stop_jog(self, why, quiet=False):
        with self.jog_lock:
            if self.jog_axis is None:
                return
            axis = self.jog_axis
            self.jog_axis = None
            self.st['jogging'] = None
            ok, res = self._jog_send(axis, 0.0)
            ja = getattr(self, 'jog_act', None)
            if ja is not None:
                self.act_set(ja, 'ok' if ok else ('timeout' if str(res).startswith('TIMEOUT') else 'failed'),
                             f'stopped ({why})' if ok else f'jog stop FAILED: {res}')
                self.jog_act = None
            if not quiet or not ok:
                self.log('OK' if ok else 'ERROR',
                         f'< jog {JOG_AXES[axis]} stopped ({why})' + ('' if ok else f': FAILED {res}'), 'cmd')

    def jog_watchdog(self):
        if self.jog_axis is not None and time.time() - self.jog_last_keepalive > 0.6:
            threading.Thread(target=self.stop_jog, args=('browser stopped sending "still held"',),
                             daemon=True).start()


# ----------------------------------------------------------------------------------------
# Web server
# ----------------------------------------------------------------------------------------
def make_handler(robot, hub, page):
    actions = {
        'test': lambda b: robot.test_connection(b.get('target', 'sim'), b.get('host', '').strip()),
        'connect': lambda b: robot.connect(b.get('target', 'sim'), b.get('host', '').strip(),
                                           bool(b.get('rviz', False))),
        'disconnect': lambda b: robot.disconnect(),
        'stop': lambda b: robot.stop(),
        'servo_on': lambda b: robot.servo_on(),
        'movej': lambda b: robot.movej(b['joints'], b['vel'], b['acc'], bool(b.get('relative'))),
        'movel': lambda b: robot.movel(b['pose'], b['vel'], b['acc'], bool(b.get('relative')),
                                       int(b.get('ref', 0))),
        'vacuum': lambda b: robot.vacuum(bool(b.get('on'))),
        'speed': lambda b: robot.speed_override(b.get('pct', 100)),
        'jog': lambda b: robot.start_jog(int(b['axis']), int(b['dir']), b['pct'], int(b.get('ref', 0))),
        'jog_keepalive': lambda b: robot.keepalive(),
        'jog_stop': lambda b: robot.stop_jog('button released'),
        'note': lambda b: hub.log('note', 'NOTE', b.get('text', '')),
    }
    slow = {'connect', 'test', 'disconnect', 'movej', 'movel'}          # run in the background, answer at once

    class Handler(BaseHTTPRequestHandler):
        protocol_version = 'HTTP/1.1'

        def log_message(self, *a):
            pass

        def send(self, code, body, ctype='application/json'):
            data = body.encode() if isinstance(body, str) else body
            self.send_response(code)
            self.send_header('Content-Type', ctype)
            self.send_header('Content-Length', str(len(data)))
            self.send_header('Cache-Control', 'no-store')
            self.end_headers()
            self.wfile.write(data)

        def do_GET(self):
            if self.path in ('/', '/index.html'):
                return self.send(200, page, 'text/html; charset=utf-8')
            if self.path == '/log.txt':
                with open(hub.path, 'rb') as f:
                    return self.send(200, f.read(), 'text/plain; charset=utf-8')
            if self.path == '/events':
                return self.events()
            self.send(404, '{"error":"not found"}')

        def events(self):
            self.send_response(200)
            self.send_header('Content-Type', 'text/event-stream')
            self.send_header('Cache-Control', 'no-store')
            self.send_header('Connection', 'keep-alive')
            self.end_headers()
            q, backlog = hub.subscribe()
            try:
                self.wfile.write(f'event: backlog\ndata: {json.dumps(backlog)}\n\n'.encode())
                self.wfile.write(f'event: state\ndata: {json.dumps(robot.public_state())}\n\n'.encode())
                self.wfile.flush()
                while True:
                    try:
                        kind, data = q.get(timeout=10)
                        self.wfile.write(f'event: {kind}\ndata: {json.dumps(data)}\n\n'.encode())
                    except queue.Empty:
                        self.wfile.write(b': ping\n\n')
                    self.wfile.flush()
            except (BrokenPipeError, ConnectionResetError, OSError):
                pass
            finally:
                hub.unsubscribe(q)

        def do_POST(self):
            name = self.path.rstrip('/').split('/')[-1]
            if not self.path.startswith('/api/') or name not in actions:
                return self.send(404, '{"error":"unknown command"}')
            try:
                n = int(self.headers.get('Content-Length', 0))
                body = json.loads(self.rfile.read(n) or b'{}')
            except (ValueError, json.JSONDecodeError):
                return self.send(400, '{"error":"bad request"}')

            def run():
                try:
                    actions[name](body)
                except (KeyError, TypeError, ValueError) as e:
                    hub.log('cmd', 'ERROR', f'< {name}: bad input ({e})')
                except Exception as e:  # keep the panel alive whatever happens
                    hub.log('cmd', 'ERROR', f'< {name}: {type(e).__name__}: {e}')
            if name in slow:
                threading.Thread(target=run, daemon=True).start()
            else:
                run()
            self.send(200, '{"ok":true}')

    return Handler


def main():
    ap = argparse.ArgumentParser(description='M1013 control panel (browser GUI with live log).')
    ap.add_argument('--http-port', type=int, default=8080)
    ap.add_argument('--bind', default='0.0.0.0', help='inside Docker; the Mac only exposes it on 127.0.0.1')
    ap.add_argument('--ns', default='dsr01', help='robot namespace of the Doosan driver')
    ap.add_argument('--host', default='192.168.137.100', help='default real controller IP shown in the page')
    ap.add_argument('--port', type=int, default=12345, help='controller TCP port')
    ap.add_argument('--timeout', type=float, default=5.0, help='seconds to wait for the controller to answer a command')
    ap.add_argument('--probe-timeout', type=float, default=3.0, help='seconds to wait in the connection test')
    ap.add_argument('--driver-timeout', type=float, default=60.0, help='seconds to wait for the driver to connect')
    ap.add_argument('--move-margin', type=float, default=5.0, help='extra seconds before a move counts as timed out')
    ap.add_argument('--stale-after', type=float, default=3.0, help='warn when no position data for this many seconds')
    ap.add_argument('--suction-output', type=int, default=12, help='control box digital output for the vacuum')
    ap.add_argument('--home', default='0,0,90,0,90,0', help='home joint angles in degrees')
    ap.add_argument('--real-joint-vel', type=float, default=20.0, help='max joint speed on the real robot, deg/s')
    ap.add_argument('--real-linear-vel', type=float, default=50.0, help='max linear speed on the real robot, mm/s')
    ap.add_argument('--real-jog-pct', type=float, default=10.0, help='max jog speed on the real robot, percent')
    ap.add_argument('--sim-joint-vel', type=float, default=60.0)
    ap.add_argument('--sim-linear-vel', type=float, default=250.0)
    ap.add_argument('--sim-jog-pct', type=float, default=50.0)
    ap.add_argument('--log-dir', default=os.path.join(os.path.dirname(os.path.dirname(HERE)), 'gui_logs'),
                    help='where session logs are saved (ros2_ws/gui_logs on your Mac)')
    args = ap.parse_args()

    hub = Hub(args.log_dir)
    with open(os.path.join(HERE, 'index.html'), encoding='utf-8') as f:
        page = f.read()
    page = (page.replace('__DEFAULT_HOST__', args.host)
                .replace('__HOME__', json.dumps([float(v) for v in args.home.split(',')]))
                .replace('__SUCTION_OUTPUT__', str(args.suction_output)))

    # Handle Ctrl+C / SIGTERM ourselves so the panel always shuts down cleanly (stops jog, stops
    # the driver it started) instead of rclpy silently invalidating its context.
    from rclpy.signals import SignalHandlerOptions
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)

    def on_term(*_):
        raise KeyboardInterrupt
    signal.signal(signal.SIGTERM, on_term)
    robot = Robot(hub, args)
    executor = MultiThreadedExecutor(num_threads=6)
    executor.add_node(robot)
    threading.Thread(target=executor.spin, daemon=True).start()

    server = ThreadingHTTPServer((args.bind, args.http_port), make_handler(robot, hub, page))
    server.daemon_threads = True
    hub.log('gui', 'OK', f'Control panel running: open http://localhost:{args.http_port} on your Mac '
                         f'(Ctrl+C here to quit). Log file: {hub.path}')
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        hub.log('gui', 'INFO', 'Shutting down the control panel ...')
        try:
            robot.stop_jog('panel closing')
        except Exception:
            pass
        robot.stop_driver()
        server.server_close()
        executor.shutdown(timeout_sec=1.0)
        robot.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
