#!/usr/bin/env python3
"""Tiny client for the M1013 control panel REST API (standard library only).

    python3 api_client_example.py                     # status + a small safe test in the simulator
    PANEL_URL=http://localhost:8080 PANEL_API_TOKEN=... python3 api_client_example.py

All safety checks happen in the panel. A command a guard refuses raises PanelError with the
reason ("blocked: ..."), and nothing moves.
"""
import json
import os
import urllib.error
import urllib.request


class PanelError(RuntimeError):
    def __init__(self, code, answer):
        self.code, self.answer = code, answer
        super().__init__(f'HTTP {code}: {answer.get("reason") or answer.get("error") or answer}')


class Panel:
    def __init__(self, url=None, token=None, timeout=200):
        self.url = (url or os.environ.get('PANEL_URL', 'http://localhost:8080')).rstrip('/') + '/api/v1'
        self.token = token if token is not None else os.environ.get('PANEL_API_TOKEN', '')
        self.timeout = timeout

    def _req(self, method, path, body=None):
        headers = {'Content-Type': 'application/json'}
        if self.token:
            headers['Authorization'] = 'Bearer ' + self.token
        data = json.dumps(body).encode() if body is not None else None
        req = urllib.request.Request(self.url + path, data=data, headers=headers, method=method)
        try:
            with urllib.request.urlopen(req, timeout=self.timeout) as r:
                return json.loads(r.read() or b'null')
        except urllib.error.HTTPError as e:
            try:
                answer = json.loads(e.read() or b'{}')
            except ValueError:
                answer = {}
            raise PanelError(e.code, answer) from None

    def cmd(self, name, **body):
        return self._req('POST', '/' + name, body)

    # reads
    def status(self):
        return self._req('GET', '/status')

    def limits(self):
        return self._req('GET', '/limits')

    def log(self, n=50):
        return self._req('GET', f'/log?n={n}')

    # commands
    def connect(self, target='sim', host='192.168.137.100'):
        return self.cmd('connect', target=target, host=host)

    def reconnect(self, target=None, host=None):
        return self.cmd('reconnect', **{k: v for k, v in (('target', target), ('host', host)) if v})

    def disconnect(self, force=False):
        return self.cmd('disconnect', force=force)

    def reset(self):
        return self.cmd('reset')

    def stop(self):
        return self.cmd('stop')

    def movej(self, joints, vel=10, acc=20, relative=False):
        return self.cmd('movej', joints=list(joints), vel=vel, acc=acc, relative=relative)

    def movel(self, pose, vel=30, acc=60, relative=False, tool_frame=False):
        return self.cmd('movel', pose=list(pose), vel=vel, acc=acc, relative=relative, ref=1 if tool_frame else 0)

    def jog_for(self, axis, direction, seconds=0.5, pct=5, tool_frame=False):
        """axis: 0-5 = J1..J6, 6-11 = X, Y, Z, RX, RY, RZ."""
        return self.cmd('jog_for', axis=axis, dir=1 if direction > 0 else -1, pct=pct,
                        ref=1 if tool_frame else 0, seconds=seconds)

    def vacuum(self, on):
        return self.cmd('vacuum', on=bool(on))


if __name__ == '__main__':
    p = Panel()
    s = p.status()
    print(f"connected={s['connected']} target={s['target']} state={s['state_name']} locked={s.get('locked')}")
    if s['connected'] and s['target'] == 'sim' and s['state_name'] == 'STANDBY':
        print('Simulator test: up 20 mm and back.')
        p.movel([0, 0, 20, 0, 0, 0], relative=True)
        p.movel([0, 0, -20, 0, 0, 0], relative=True)
        try:
            p.movel([0, 0, -5000, 0, 0, 0], relative=True)     # outside the workspace box on purpose
        except PanelError as e:
            print('Refused as expected:', e)
    else:
        print('Not moving (the example only moves the simulator in STANDBY).')
