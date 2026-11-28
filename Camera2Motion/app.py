"""Camera2Motion: stationary inspection and proposed correction; no robot control."""
import base64,json,math,os,threading,time
from pathlib import Path
from http.server import BaseHTTPRequestHandler,ThreadingHTTPServer
from urllib.parse import urlparse
import cv2,numpy as np
from camera import CameraSource
import perception
import geometry

ROOT=Path(__file__).resolve().parent
camera=CameraSource();lock=threading.RLock();state={'capture':None,'detection':None,'correction':None}

def preview(frame,candidates=None):
    arrays=frame['arrays']; a=np.squeeze(arrays['amplitude']).astype(float);good=np.isfinite(a)
    image=np.zeros(a.shape,dtype=np.uint8)
    if np.any(good):
        lo,hi=np.percentile(a[good],(2,98));image[good]=np.clip((a[good]-lo)*255/max(hi-lo,1e-9),0,255).astype(np.uint8)
    image=cv2.cvtColor(image,cv2.COLOR_GRAY2BGR)
    for candidate in candidates or []:
        pts=np.asarray(candidate['outline_px'],np.int32);cv2.polylines(image,[pts],True,(90,220,120),1)
        cv2.putText(image,str(candidate['id']),tuple(pts[0]),cv2.FONT_HERSHEY_SIMPLEX,.4,(100,255,140),1)
    ok,buf=cv2.imencode('.jpg',image)
    if not ok:raise ValueError('Unable to encode preview')
    return 'data:image/jpeg;base64,'+base64.b64encode(buf).decode('ascii')

def frame_info(frame,candidates=None):
    h,w=frame['arrays']['xyz'].shape[:2]
    return {'image':preview(frame,candidates),'width':w,'height':h,'sequence':frame['sequence'],'captured_at':frame['captured_at'],'mode':frame['mode'],'timestamp_note':'Host receipt time, not hardware synchronized; do not use for robot motion.'}

def brick_transform(c):
    x=np.asarray(c['long_axis_camera'],float);z=np.asarray(c['normal_camera'],float)
    z=z/np.linalg.norm(z); x=x-z*np.dot(x,z);x=x/np.linalg.norm(x);y=np.cross(z,x)
    T=np.eye(4);T[:3,:3]=np.column_stack((x,y,z));T[:3,3]=np.asarray(c['center_camera_m'],float)
    return T.tolist()

class Handler(BaseHTTPRequestHandler):
    def send(self,code,data,kind='application/json; charset=utf-8',download=False):
        content=data if isinstance(data,bytes) else json.dumps(data,allow_nan=False).encode()
        self.send_response(code);
        if download:self.send_header('Content-Disposition','attachment; filename="camera2motion-report.json"')
        self.send_header('Content-Type',kind);self.send_header('Content-Length',str(len(content)));self.send_header('Cache-Control','no-store');self.end_headers();self.wfile.write(content)
    def local(self):
        host=self.headers.get('Host','').lower(); origin=self.headers.get('Origin')
        import re
        return bool(re.fullmatch(r'(127\.0\.0\.1|localhost)(:\d+)?',host)) and (not origin or origin.lower()=='http://'+host)
    def do_GET(self):
        path=urlparse(self.path).path
        if path=='/':return self.send(200,(ROOT/'static/index.html').read_bytes(),'text/html; charset=utf-8')
        if path=='/api/status':return self.send(200,camera.status())
        if path=='/api/frame':
            frame=camera.snapshot()
            return self.send(200,frame_info(frame)) if frame else self.send(503,{'error':'No frame available'})
        if path=='/api/report':
            with lock:
                if state['detection'] is None:return self.send(400,{'error':'No detection to export'})
                report={'capture':frame_info(state['capture']) if state['capture'] else None,'detection':state['detection'],'correction':state['correction'],'warning':'Inspection only; no motion, physical clearance, or robot safety validation.'}
                if report['capture']:report['capture'].pop('image',None)
            return self.send(200,report,download=True)
        return self.send(404,{'error':'Not found'})
    def do_POST(self):
        if not self.local():return self.send(403,{'error':'Use the local page'})
        try:
            length=int(self.headers.get('Content-Length','0'))
            if not 0<length<=100000:raise ValueError('Invalid request size')
            data=json.loads(self.rfile.read(length));path=urlparse(self.path).path
            if not isinstance(data,dict):raise ValueError('Expected a JSON object')
            if path=='/api/source':
                with lock:state.update(capture=None,detection=None,correction=None)
                camera.set_source(data.get('mode'),data.get('ip',''),data.get('port','port2'),data.get('replay_path',''))
                return self.send(200,camera.status())
            if path=='/api/capture':
                frame=camera.snapshot()
                if not frame:raise ValueError('No frame available')
                if frame['mode']=='camera' and time.time()-frame['captured_at']>3:raise ValueError('Camera frame is stale')
                with lock:state.update(capture=frame,detection=None,correction=None)
                return self.send(200,frame_info(frame))
            if path=='/api/detect':
                with lock:frame=state['capture']
                if not frame:raise ValueError('Capture a frame first')
                length_mm=float(data.get('length_mm',200));width_mm=float(data.get('width_mm',100))
                if not (20<=width_mm<=length_mm<=1000):raise ValueError('Check measured brick dimensions')
                a=frame['arrays'];detection=perception.analyze(a['xyz'],a['amplitude'],a['confidence'],brick_length_mm=length_mm,brick_width_mm=width_mm)
                with lock:
                    if state['capture'] is not frame:raise ValueError('Capture changed during detection; retry')
                    state.update(detection=detection,correction=None)
                return self.send(200,{**detection,'image':preview(frame,detection['candidates'])})
            if path=='/api/correction':
                with lock:frame=state['capture']; detection=state['detection']
                if not frame or not detection:raise ValueError('Capture and detect first')
                if frame['mode']=='camera' and time.time()-frame['captured_at']>3:raise ValueError('Captured frame is stale; capture again before calculating')
                candidate=next((c for c in detection['candidates'] if str(c['id'])==str(data.get('candidate_id'))),None)
                if not candidate:raise ValueError('Select a detected candidate')
                if candidate.get('warnings'):raise ValueError('Candidate has unresolved quality warnings; correction disabled')
                correction=geometry.compute_correction(camera_T_brick=brick_transform(candidate),flange_T_camera=data['flange_T_camera'],flange_T_tcp=data['flange_T_tcp'],base_T_flange=data['base_T_flange'],brick_T_tcp_target=data['brick_T_tcp_target'],capture_time=frame['captured_at'],pose_time=data['pose_time'],stationary=data['stationary'],camera_frame=data['camera_frame'],calibration_frame=data['calibration_frame'])
                correction['capture_mode']=frame['mode'];correction['warning']='Inspection only. Long-axis direction has a 180-degree ambiguity; normals, calibration, pose/time and stationarity are not independently verified. No collision check or robot command is performed.'
                with lock:
                    if state['capture'] is not frame or state['detection'] is not detection:raise ValueError('Capture or detection changed; retry')
                    state['correction']=correction
                return self.send(200,correction)
            return self.send(404,{'error':'Not found'})
        except (ValueError,KeyError,TypeError,OverflowError,ImportError,OSError) as e:return self.send(400,{'error':str(e)})
    def log_message(self,*args):pass

def main():
    import argparse
    p=argparse.ArgumentParser();p.add_argument('--port',type=int,default=8092);args=p.parse_args()
    server=ThreadingHTTPServer(('127.0.0.1',args.port),Handler)
    print(f'Camera2Motion: http://127.0.0.1:{args.port}',flush=True)
    try:server.serve_forever()
    except KeyboardInterrupt:pass
    finally:server.server_close();camera.stop()
if __name__=='__main__':main()
