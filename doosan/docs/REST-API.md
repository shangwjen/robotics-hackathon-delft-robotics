# M1013 control panel: REST API

The control panel (`./run.sh gui`) also has a REST API, so other programs (vision, a planner, a script, a notebook) can drive the robot. Every command goes through **the same safety guards as the buttons**. These are checked on the server, so no client can skip them:

- No motion unless the robot is in STANDBY and position data is fresh.
- Workspace box, joint limits, and a step cap on the real robot (150 mm / 90° per move).
- Speed limits: lower on the real robot.
- Jog stops by itself when it leaves the box, when data stops arriving, or on a protective stop.
- Disconnect is refused during a protective stop unless you force it.

Base URL: `http://localhost:8080/api/v1`. `GET /api/v1` lists every endpoint with its body.

## How calls answer

`POST /api/v1/<command>` with a JSON body **waits for the result**. A move waits until the robot has finished. The HTTP code tells you what happened:

| Code | Meaning |
|---|---|
| 200 | ok |
| 409 | **blocked by a safety guard** (see `reason`), and nothing moved |
| 422 | the controller refused or the command failed (see `reason`, `log`) |
| 504 | timeout: no answer, or the move did not finish in time |
| 400 | bad input (missing field, not JSON) |
| 401 | missing or wrong API token |
| 202 | still running (only with `?async=1`, or after `?wait=<s>` ran out) |

Answer body:

```json
{"ok": true, "job": "084e2238c02a", "command": "movel",
 "activities": [{"id": 12, "label": "movel by [0, 0, -20, 0, 0, 0] ...", "status": "ok", "detail": "move finished in 1.6 s"}],
 "log": [ ...log lines this command made... ],
 "state": { ...same as GET /status... },
 "reason": "only when ok is false"}
```

`?async=1` answers at once with `{"job": "...", "poll": "/api/v1/jobs/<job>"}`. Poll that URL until `done` is true.

## Read

| GET | Returns |
|---|---|
| `/api/v1/status` | `connected`, `target` (sim/real), `state_name` (STANDBY, SAFE_STOP, ...), `locked`, `mode_name`, `joints` (deg), `posx` (mm/deg), `vacuum`, `data_age`, `limits`, `safety` |
| `/api/v1/limits` | all speed and safety limits for real and sim |
| `/api/v1/log?n=200` | recent log lines |
| `/api/v1/activities?n=50` | recent commands and their results |
| `/api/v1/jobs/<job>` | result of one command |
| `/api/v1/events` | live stream (Server-Sent Events): `log`, `state`, `act` |

## Commands (POST)

| Command | Body | Notes |
|---|---|---|
| `test` | `{"target": "sim"\|"real", "host": "192.168.137.100"}` | is the controller reachable |
| `connect` | `{"target": "sim"\|"real", "host": "...", "rviz": false}` | starts the driver. Connecting to the other target **switches** sim/real |
| `reconnect` | `{"target", "host", "rviz"}`, all optional | resets first if the robot is stopped, restarts the driver, connects again |
| `disconnect` | `{"force": false}` | refused (409) during a protective stop unless `force: true` |
| `reset` | `{}` | clears a protective stop or recovery, then servo on, until STANDBY |
| `stop` | `{}` | quick stop of any jog or move |
| `movej` | `{"joints": [j1..j6 deg], "vel": 10, "acc": 20, "relative": false}` | waits until finished |
| `movel` | `{"pose": [x, y, z mm, a, b, c deg], "vel": 30, "acc": 60, "relative": false, "ref": 0}` | `ref` 0 = base, 1 = tool (relative moves) |
| `jog_for` | `{"axis": 0, "dir": 1, "pct": 5, "ref": 0, "seconds": 0.5}` | jogs, then stops. Axis 0 to 5 are J1 to J6, 6 to 11 are X, Y, Z, RX, RY, RZ. At most 2 s on the real robot (`--api-max-jog-real`) |
| `jog` / `jog_keepalive` / `jog_stop` | as `jog_for`, without `seconds` | a held jog: send `jog_keepalive` at least every 0.5 s or it stops by itself |
| `vacuum` | `{"on": true}` | suction output |
| `speed` | `{"pct": 50}` | controller speed override 1 to 100 |
| `servo_on` | `{}` | single servo-on step (prefer `reset`) |
| `note` | `{"text": "..."}` | writes a note into the log |

Every REST call is logged in the panel and in `ros2_ws/gui_logs/` with the caller's address, so you can see what a program did.

## Examples

```bash
curl -s localhost:8080/api/v1/status | python3 -m json.tool
curl -s -X POST localhost:8080/api/v1/connect -d '{"target":"sim"}'
curl -s -X POST localhost:8080/api/v1/movel -d '{"pose":[0,0,-20,0,0,0],"vel":30,"acc":60,"relative":true}'
curl -s -X POST localhost:8080/api/v1/jog_for -d '{"axis":8,"dir":1,"pct":5,"seconds":0.5}'
curl -s -X POST localhost:8080/api/v1/reset -d '{}'
curl -s -X POST localhost:8080/api/v1/stop -d '{}'
```

Python (no extra packages): see `ros2_ws/tools/robot_gui/api_client_example.py`.

```python
from api_client_example import Panel
p = Panel('http://localhost:8080')
p.connect('sim')
p.movel([0, 0, -20, 0, 0, 0], relative=True)      # raises PanelError('blocked: ...') if a guard says no
print(p.status()['posx'])
```

## Access from other computers, and the token

By default the panel is reachable **only from this computer**. On the Mac, Docker publishes it on 127.0.0.1. On Linux, `run.sh` binds it to 127.0.0.1. Keep it that way unless another computer really needs it: anyone who can reach the port can move the robot.

To open it to another computer:

1. Set a token: `PANEL_API_TOKEN=<long random text> ./run.sh gui`, or pass `--api-token` after the IP. Then every request needs `Authorization: Bearer <token>`. The browser page needs it once, as `http://<host>:8080/?token=<token>`, and remembers it in a cookie.
2. Publish the port on the network. On the Mac, change `127.0.0.1:8080:8080` to `8080:8080` in `docker-compose.yml`. On Linux, set `GUI_BIND=0.0.0.0` in `run.sh`.

The API sends no CORS headers, so a web page from another site can't drive the robot through your browser.
