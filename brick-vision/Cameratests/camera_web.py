#!/usr/bin/env python3
"""Local web interface for the existing camera checker; no robot commands."""
import ipaddress
import json
import os
from pathlib import Path
import re
import subprocess
import sys
import threading
import time
import uuid
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import urlparse

ROOT = Path(__file__).resolve().parent
JOBS = {}
LOCK = threading.Lock()

class Handler(BaseHTTPRequestHandler):
    def reply(self, status, body, content_type='application/json; charset=utf-8'):
        data = body if isinstance(body, bytes) else json.dumps(body).encode()
        self.send_response(status); self.send_header('Content-Type', content_type)
        self.send_header('Content-Length', str(len(data))); self.send_header('Cache-Control','no-store')
        self.end_headers(); self.wfile.write(data)
    def do_GET(self):
        path = urlparse(self.path).path
        if path == '/': return self.reply(200,(ROOT/'camera_web.html').read_bytes(),'text/html; charset=utf-8')
        if path.startswith('/api/jobs/'):
            with LOCK: job = JOBS.get(path.rsplit('/',1)[-1]); snapshot = dict(job) if job else None
            return self.reply(200,snapshot) if snapshot else self.reply(404,{'error':'Test not found'})
        return self.reply(404,{'error':'Not found'})
    def do_POST(self):
        if self.path != '/api/run': return self.reply(404,{'error':'Not found'})
        if self.headers.get('Origin') not in (None, 'http://127.0.0.1:8765', 'http://localhost:8765'):
            return self.reply(403,{'error':'Only this local page can start a test.'})
        try:
            length=int(self.headers.get('Content-Length',0))
            if length>4096: raise ValueError('Request too large')
            data=json.loads(self.rfile.read(length)); test=data['test']; ip=str(ipaddress.ip_address(data['ip']))
            port=data['port']; frames=int(data['frames']); dimensions=[float(v) for v in data['brick']]
            if test not in ('selftest','network','empty','brick','capture'): raise ValueError('Unknown test')
            if not re.fullmatch(r'port[0-9]{1,2}',port): raise ValueError('Enter a port such as port2')
            if not 1<=frames<=100 or len(dimensions)!=3 or any(not 1<=n<=1000 for n in dimensions): raise ValueError('Invalid frames or brick dimensions')
            if test in ('selftest','network'): frames=3 if test=='selftest' else frames
        except (ValueError,KeyError,TypeError,json.JSONDecodeError): return self.reply(400,{'error':'Check the IP address, port, frame count and brick dimensions.'})
        args=[sys.executable,'-u',str(ROOT/'camera_check.py'),'--ip',ip,'--port',port,'--frames',str(frames),'--brick',','.join(str(n) for n in dimensions)]
        if test=='selftest': args.append('--selftest')
        elif test=='network': args.append('--network-only')
        if test in ('empty','brick','capture'):
            capture_dir=ROOT/'captures'; capture_dir.mkdir(exist_ok=True)
            saved=capture_dir/(time.strftime('%Y%m%d-%H%M%S')+'-'+uuid.uuid4().hex[:6]+'-'+test+'.npz')
            args.extend(['--save',str(saved)])
        else: saved=None
        with LOCK:
            if any(job['running'] for job in JOBS.values()): return self.reply(409,{'error':'A test is already running. Wait for it to finish.'})
            jobid=uuid.uuid4().hex; JOBS[jobid]={'running':True,'output':'','exit_code':None,'saved':str(saved) if saved else None,'test':test}
        def work():
            try:
                proc=subprocess.Popen(args,cwd=str(ROOT),stdout=subprocess.PIPE,stderr=subprocess.STDOUT,text=True,bufsize=1)
                for line in proc.stdout:
                    with LOCK: JOBS[jobid]['output']+=line
                code=proc.wait()
            except Exception as exc:
                with LOCK: JOBS[jobid]['output']+='Unable to start test: '+str(exc)+'\n'
                code=1
            with LOCK: JOBS[jobid]['running']=False; JOBS[jobid]['exit_code']=code
        threading.Thread(target=work,daemon=True).start()
        self.reply(200,{'id':jobid})
    def log_message(self,format,*args): pass

if __name__=='__main__':
    server=ThreadingHTTPServer(('127.0.0.1',8765),Handler)
    print('Camera bench: http://127.0.0.1:8765  (Ctrl-C to stop)',flush=True)
    try: server.serve_forever()
    except KeyboardInterrupt: pass
    finally: server.server_close()
