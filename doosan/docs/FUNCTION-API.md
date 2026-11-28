# M1013 function API (Python)

`ros2_ws/tools/robot_gui/m1013_api.py` gives you every control panel function as a plain Python function. Each call **waits until it is done** (a move waits until the robot has stopped) and **raises an error** if it fails, so a script reads top to bottom:

```python
import m1013_api as robot

robot.connect('sim')                        # or robot.connect('real', '192.168.137.100')
robot.wait_until_ready()
robot.home()
robot.move_by(dz=-50)                       # 50 mm down
robot.vacuum_on()
robot.move_by(dz=50)
robot.movel([550, 350, 600, 0, 180, 0])     # absolute flange pose, mm / deg
robot.vacuum_off()
print(robot.state(), robot.position(), robot.joints())
```

The safety guards are the same as the panel's, because the calls go through the same code:

- Motion only in STANDBY with fresh data.
- Workspace box, joint limits, and a step cap on the real robot.
- Speed limits.
- Auto-stop on lost data.
- Disconnect is refused during a protective stop.

## Errors

```python
try:
    robot.move_by(dz=-400)
except robot.Blocked as e:      # a safety guard said no: NOTHING MOVED
    print('blocked:', e.reason)
except robot.Timeout as e:      # no answer / move did not finish in time
    robot.stop()
except robot.Failed as e:       # controller refused or it failed (e.result['log'] has the details)
    print(e.reason)
```

All of them are subclasses of `robot.M1013Error`. `e.result` holds the full answer: activities, log lines, and robot state.

## Functions

| Function | What it does |
|---|---|
| `connect(target='sim', host='192.168.137.100', rviz=False)` | start the driver and connect. Connecting to the other target **switches** sim/real |
| `reconnect(target=None, host=None)` | Reset first if the robot is stopped, restart the driver, connect again (last target/IP by default) |
| `disconnect(force=False)` | stop the driver. Raises `Blocked` during a protective stop unless `force=True` |
| `test(target, host)` | is the controller reachable |
| `reset()` | clear a protective stop or recovery, servo on, until STANDBY |
| `stop()` | quick stop of any jog or move |
| `movej(joints, vel=10, acc=20, relative=False)` | joint move, degrees |
| `movel(pose, vel=30, acc=60, relative=False, tool_frame=False)` | straight-line move of the flange, [x, y, z mm, a, b, c deg] |
| `move_by(dx=0, dy=0, dz=0, da=0, db=0, dc=0, vel=30, tool_frame=False)` | relative straight-line move |
| `home(vel=10)` | joint move to [0, 0, 90, 0, 90, 0] |
| `jog_for(axis, direction=1, seconds=0.5, pct=5, tool_frame=False)` | jog `'J1'`..`'J6'`, `'X'`, `'Y'`, `'Z'`, `'RX'`, `'RY'`, `'RZ'`, then stop (at most 2 s on the real robot) |
| `vacuum(on)`, `vacuum_on()`, `vacuum_off()` | suction |
| `speed(pct)` | controller speed override 1 to 100 % |
| `note(text)` | write a note into the log |
| `status()` | everything: `connected`, `target`, `state_name`, `locked`, `joints`, `posx`, `vacuum`, `data_age`, ... |
| `state()`, `position()`, `joints()` | short forms of `status()` |
| `is_connected()`, `is_ready()`, `wait_until_ready(timeout=10)` | ready = connected, STANDBY, fresh data |
| `limits()`, `log(n=50)` | the limits in force; recent log lines |
| `quiet()` | stop printing a one-line result per command |

## Two ways to reach the robot

**Through the control panel (default).** Start `./run.sh gui`, then use the functions from any Python, including on the Mac outside Docker. No ROS is needed. You can watch everything your script does live in the panel's log, and STOP / Esc in the browser still works.

```python
robot.use_panel('http://localhost:8080')            # the default; also $PANEL_URL / $PANEL_API_TOKEN
```

To run a script from the Mac, copy `m1013_api.py` next to it, or run it from `ros2_ws/tools/robot_gui/`.

**In-process, without the panel.** Inside the ROS container (`./run.sh shell`), the same functions run the robot logic directly:

```python
import sys; sys.path.insert(0, '/ros2_ws/tools/robot_gui')
import m1013_api as robot
robot.use_local(ws_min=[-1100, -1100, 450])         # any robot_gui.py option, with _ for -
robot.connect('sim')
...
robot.close()                                       # also done at exit: stops a jog and the driver it started
```

Use one or the other. Don't run the panel and `use_local()` at the same time, or each one starts its own driver.

The [REST API](REST-API.md) offers the same functions over HTTP, for programs that aren't written in Python.
