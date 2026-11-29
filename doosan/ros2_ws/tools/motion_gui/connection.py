# [Written by Claude, 2026-11-29]
"""Connection and robot setup for the motion panel, ported from the control panel (robot_gui.py):
test connection, connect / disconnect the Doosan driver, start / stop MoveIt, safety planes on / off,
servo on / reset, vacuum on / off. Every step and every line the driver and MoveIt print goes to the log.
"""
import os
import re
import signal
import socket
import subprocess
import sys
import threading
import time

HERE = os.path.dirname(os.path.abspath(__file__))
ROS_ENV = ('source /opt/ros/jazzy/setup.bash; source /opt/dsr_ws/install/setup.bash; '
           '[ -f /ros2_ws/install/setup.bash ] && source /ros2_ws/install/setup.bash; ')
ROS_LOG_LINE = re.compile(r'^\[(DEBUG|INFO|WARN|WARNING|ERROR|FATAL)\]\s*(?:\[[\d.]+\]\s*)?\[([^\]]+)\]:\s?(.*)$')
STATE_HINTS = {
    3: 'Servo is off. Press "Servo on / reset" (or Servo On on the pendant).',
    5: 'Protective stop (e.g. collision). Press "Servo on / reset" to clear it.',
    6: 'Emergency stop is pressed. Release it, then press "Servo on / reset".',
    9: 'Protective stop. Press "Servo on / reset" to clear it.',
    10: 'Servo is off. Press "Servo on / reset".',
}
SERVO_ON = 3            # CONTROL_RESET_SAFET_OFF / CONTROL_SERVO_ON
RESET_SAFE_STOP = 2     # CONTROL_RESET_SAFE_STOP


def _level(line):
    low = line.lower()
    if any(w in low for w in ('error', 'fail', 'not found', 'no such file', 'refused', 'timeout', 'abort')):
        return 'ERROR'
    return 'WARN' if 'warn' in low else 'INFO'


class Connection:
    def __init__(self, logs, ros, args, scene_planes):
        self.logs, self.ros, self.args = logs, ros, args
        self.scene_planes = scene_planes          # () -> {'floor_z_mm', 'ceiling_z_mm'}
        self.driver = None
        self.moveit = None
        self.busy = None                          # name of the step running now
        self.target = None
        self.planes_on = False
        self.lock = threading.Lock()

    # ---------------- helpers ----------------
    def log(self, lvl, msg, src='connect'):
        self.logs.add(lvl, src, msg)

    def _run_bg(self, name, fn, *a):
        with self.lock:
            if self.busy:
                self.log('WARN', f'Still busy with "{self.busy}"; try again when it is done.')
                return False
            self.busy = name

        def go():
            try:
                fn(*a)
            except Exception as e:   # noqa: BLE001 - a panel button must never kill the server
                self.log('ERROR', f'{name} failed: {e!r}')
            finally:
                self.busy = None
        threading.Thread(target=go, daemon=True).start()
        return True

    def _spawn(self, cmd, src):
        p = subprocess.Popen(['bash', '-c', ROS_ENV + 'exec ' + cmd], stdout=subprocess.PIPE,
                             stderr=subprocess.STDOUT, text=True, bufsize=1, start_new_session=True,
                             preexec_fn=lambda: signal.signal(signal.SIGINT, signal.SIG_DFL))
        threading.Thread(target=self._read, args=(p, src), daemon=True).start()
        return p

    def _read(self, proc, src):
        for raw in proc.stdout:
            line = raw.rstrip()
            if not line:
                continue
            m = ROS_LOG_LINE.match(line)
            if m:
                self.logs.add(m.group(1), f'{src}:{m.group(2)}', m.group(3))
            else:
                self.logs.add(_level(line), src, line)
        self.log('INFO', f'{src} process ended (exit code {proc.wait()}).', src)

    def _stop_proc(self, proc, what):
        if proc is None or proc.poll() is not None:
            return
        for sig, wait in ((signal.SIGINT, 10), (signal.SIGTERM, 5), (signal.SIGKILL, 2)):
            try:
                os.killpg(proc.pid, sig)
            except ProcessLookupError:
                break
            try:
                proc.wait(wait)
                break
            except subprocess.TimeoutExpired:
                continue
        self.log('INFO', f'{what} stopped.')

    def status(self):
        return {'busy': self.busy, 'driver_ready': self.ros.driver_ready(), 'moveit_ready': self.ros.moveit_ready(),
                'driver_owned': self.driver is not None and self.driver.poll() is None,
                'moveit_owned': self.moveit is not None and self.moveit.poll() is None,
                'target': self.target, 'planes_on': self.planes_on}

    # ---------------- test / connect / disconnect ----------------
    def probe(self, host, port):
        timeout = self.args.probe_timeout
        self.log('INFO', f'Checking the controller at {host}:{port} (timeout {timeout:g} s) ...')
        t0 = time.time()
        try:
            addr = socket.gethostbyname(host)
        except OSError:
            self.log('ERROR', f'Cannot resolve "{host}". For the simulator, start it with ./run.sh brick first.')
            return 'failed'
        try:
            socket.create_connection((addr, port), timeout=timeout).close()
            self.log('OK', f'Controller port {port} at {addr} is open (answered in {(time.time() - t0) * 1000:.0f} ms).')
            return 'ok'
        except socket.timeout:
            self.log('ERROR', f'No answer from {addr}:{port} within {timeout:g} s.')
            self.log('INFO', 'Check: Ethernet cable in the controller, this computer has a fixed IP on the same '
                             f'network (e.g. 192.168.137.50 / 255.255.255.0), controller powered on, ping {addr} works.')
            return 'timeout'
        except ConnectionRefusedError:
            self.log('ERROR', f'{addr} answered but refused port {port} (still booting, or another program is connected).')
            return 'refused'
        except OSError as e:
            self.log('ERROR', f'Cannot reach {addr}:{port}: {e}')
            return 'failed'

    def test(self, target, host):
        return self._run_bg('test connection', self._test, target, host)

    def _test(self, target, host):
        host = 'emulator' if target == 'sim' else host
        self.log('CMD', f'> Test connection ({"simulator" if target == "sim" else "real robot " + host})')
        if self.ros.driver_ready():
            t0 = time.time()
            name = self.ros.robot_state_name(timeout=self.args.timeout)
            if name:
                self.log('OK', f'Driver is running; the controller answers in {(time.time() - t0) * 1000:.0f} ms, '
                               f'robot state {name}.')
            else:
                self.log('ERROR', 'Driver is running but the controller did not answer.')
            self.log('OK' if self.ros.moveit_ready() else 'WARN',
                     'MoveIt is running.' if self.ros.moveit_ready() else 'MoveIt is NOT running: press "Start MoveIt".')
            return
        self.log('INFO', 'Driver is not running yet (fine: Connect starts it).')
        if self.probe(host, self.args.port) == 'ok':
            self.log('OK', 'Test passed: press Connect.')

    def connect(self, target, host):
        return self._run_bg('connect', self._connect, target, host)

    def _connect(self, target, host):
        host = 'emulator' if target == 'sim' else host
        label = 'simulator' if target == 'sim' else f'real robot at {host}'
        self.log('CMD', f'> Connect to {label}')
        if self.ros.driver_ready():
            self.log('OK', 'A driver is already running (control panel or ./run.sh); the motion panel uses it.')
            self.target = target
            return
        status = self.probe(host, self.args.port)
        if status == 'refused' and target == 'real':
            self.log('WARN', 'The quick port test was refused; starting the driver anyway, its log will show why.')
            status = 'ok'
        if status != 'ok':
            if target == 'sim':
                self.log('INFO', 'Start the simulator with ./run.sh brick, then press Connect again.')
            return
        mode = 'virtual' if target == 'sim' else 'real'
        cmd = (f'ros2 launch dsr_bringup2 dsr_bringup2_rviz.launch.py mode:={mode} host:={host} '
               f'port:={self.args.port} model:=m1013 gui:=false')
        self.log('INFO', f'Starting the Doosan driver: {cmd}')
        self.driver, self.target = self._spawn(cmd, 'driver'), target
        t0 = time.time()
        while time.time() - t0 < self.args.driver_timeout:
            if self.driver.poll() is not None:
                self.log('ERROR', f'The driver stopped while connecting (exit code {self.driver.returncode}); '
                                  'see the driver lines above.')
                return
            if self.ros.driver_ready():
                break
            time.sleep(1)
        else:
            self.log('ERROR', f'TIMEOUT: the driver did not come up within {self.args.driver_timeout:g} s; '
                              'stopping it so it does not keep retrying the controller login.')
            self._stop_proc(self.driver, 'Driver')
            return
        time.sleep(1.0)
        state = self.ros.robot_state(timeout=self.args.timeout)
        if state is None:
            self.log('ERROR', 'Driver started but the controller does not answer.')
            return
        self.log('OK', f'Connected to the {label} in {time.time() - t0:.1f} s. Robot state: '
                       f'{self.ros.state_name(state)}. Next: Start MoveIt.')
        if state in STATE_HINTS:
            self.log('WARN', STATE_HINTS[state], 'robot')

    def disconnect(self):
        return self._run_bg('disconnect', self._disconnect)

    def _disconnect(self):
        self.log('CMD', '> Disconnect')
        if self.moveit is not None and self.moveit.poll() is None:
            self._stop_proc(self.moveit, 'MoveIt')
        if self.driver is None or self.driver.poll() is not None:
            if self.ros.driver_ready():
                self.log('INFO', 'The driver was started outside this panel (control panel or ./run.sh); it keeps '
                                 'running. Disconnect it there.')
            else:
                self.log('INFO', 'Nothing to disconnect.')
            return
        self._stop_proc(self.driver, 'Driver')
        self.target = None

    # ---------------- MoveIt and safety planes ----------------
    def start_moveit(self):
        return self._run_bg('start MoveIt', self._start_moveit)

    def _start_moveit(self):
        self.log('CMD', '> Start MoveIt')
        if self.ros.moveit_ready():
            self.log('OK', 'MoveIt is already running.')
            return
        if not self.ros.driver_ready():
            self.log('ERROR', 'Connect the robot first: MoveIt needs the running driver.')
            return
        cmd = 'ros2 launch m1013_brick moveit.launch.py gui:=false'
        self.log('INFO', f'Starting MoveIt: {cmd}')
        self.moveit = self._spawn(cmd, 'moveit')
        t0 = time.time()
        while time.time() - t0 < 90:
            if self.moveit.poll() is not None:
                self.log('ERROR', f'MoveIt stopped while starting (exit code {self.moveit.returncode}); see above.')
                return
            if self.ros.moveit_ready():
                self.planes_on = False
                self.log('OK', f'MoveIt is ready ({time.time() - t0:.0f} s). Safety planes are not loaded yet.')
                return
            time.sleep(1)
        self.log('ERROR', 'TIMEOUT: MoveIt did not come up within 90 s; see the moveit lines above.')

    def stop_moveit(self):
        return self._run_bg('stop MoveIt', self._stop_moveit)

    def _stop_moveit(self):
        self.log('CMD', '> Stop MoveIt')
        if self.moveit is None or self.moveit.poll() is not None:
            self.log('INFO', 'MoveIt was not started by this panel (or already stopped).')
            return
        self._stop_proc(self.moveit, 'MoveIt')
        self.planes_on = False

    def planes(self, on):
        return self._run_bg('safety planes', self._planes, on)

    def _planes(self, on):
        p = self.scene_planes()
        floor, ceiling = p.get('floor_z_mm', 5), p.get('ceiling_z_mm', 1000)
        self.log('CMD', f'> Safety planes {"ON" if on else "OFF"}' + (f' (floor {floor} mm, ceiling {ceiling} mm)' if on else ''))
        if not self.ros.moveit_ready():
            self.log('ERROR', 'MoveIt is not running; start it first.')
            return
        cmd = [sys.executable, '-u', os.path.join(HERE, 'safety_planes.py'), '--floor', str(floor), '--ceiling', str(ceiling)]
        if not on:
            cmd.append('remove')
        r = subprocess.run(cmd, capture_output=True, text=True, timeout=60)
        for line in (r.stdout + r.stderr).splitlines():
            m = ROS_LOG_LINE.match(line)
            self.logs.add(m.group(1) if m else _level(line), 'safety_planes', m.group(3) if m else line)
        if r.returncode == 0:
            self.planes_on = on
            self.log('OK', 'MoveIt now plans around the floor and ceiling.' if on else 'Safety planes removed.')
        else:
            self.log('ERROR', f'safety_planes.py failed (exit code {r.returncode}).')

    # ---------------- robot ----------------
    def servo_on(self):
        return self._run_bg('servo on', self._servo_on)

    def _servo_on(self):
        state = self.ros.robot_state()
        reset = state in (5, 9)
        self.log('CMD', '> ' + ('Reset protective stop' if reset else 'Servo on / reset safe-off'))
        ok = self.ros.set_robot_control(RESET_SAFE_STOP if reset else SERVO_ON)
        self.log('OK' if ok else 'ERROR', 'Controller accepted it.' if ok else 'Controller refused or did not answer.')

    def vacuum(self, on):
        return self._run_bg('vacuum', self._vacuum, on)

    def _vacuum(self, on):
        out = self.args.suction_output
        self.log('CMD', f'> Vacuum {"ON" if on else "OFF"} (control box digital output {out})')
        ok = self.ros.set_vacuum(out, on)
        self.log('OK' if ok else 'ERROR', 'Done.' if ok else 'Controller refused or did not answer.')


class DemoConnection(Connection):
    """--demo: the same buttons, but nothing is started; the steps are only logged."""

    def _test(self, target, host):
        self.log('CMD', f'> Test connection ({target}, demo)')
        self.log('OK', 'Demo: controller port would be checked here; pretending it answered in 3 ms.')

    def _connect(self, target, host):
        self.log('CMD', f'> Connect ({target}, demo)')
        time.sleep(1)
        self.ros.fake['driver'], self.target = True, target
        self.log('OK', 'Demo: connected (no driver started). Robot state: STANDBY. Next: Start MoveIt.')

    def _disconnect(self):
        self.log('CMD', '> Disconnect (demo)')
        self.ros.fake.update(driver=False, moveit=False)
        self.planes_on, self.target = False, None
        self.log('INFO', 'Demo: disconnected.')

    def _start_moveit(self):
        self.log('CMD', '> Start MoveIt (demo)')
        if not self.ros.fake['driver']:
            self.log('ERROR', 'Connect the robot first: MoveIt needs the running driver.')
            return
        time.sleep(1)
        self.ros.fake['moveit'] = True
        self.log('OK', 'Demo: MoveIt is ready. Safety planes are not loaded yet.')

    def _stop_moveit(self):
        self.ros.fake['moveit'], self.planes_on = False, False
        self.log('INFO', 'Demo: MoveIt stopped.')

    def _planes(self, on):
        p = self.scene_planes()
        self.log('CMD', f'> Safety planes {"ON" if on else "OFF"} (demo, floor {p.get("floor_z_mm")} mm, '
                        f'ceiling {p.get("ceiling_z_mm")} mm)')
        self.planes_on = on
        self.log('OK', 'Demo: done.')

    def _servo_on(self):
        self.log('CMD', '> Servo on / reset (demo)')
        self.log('OK', 'Demo: done.')

    def _vacuum(self, on):
        self.log('CMD', f'> Vacuum {"ON" if on else "OFF"} (demo)')
        self.ros.fake['vacuum'] = on
        self.log('OK', 'Demo: done.')
