"""Camera input, isolated from detection and robot control."""
import threading
import time
from pathlib import Path
import numpy as np

class CameraSource:
    def __init__(self):
        self.lock=threading.RLock(); self.stop_event=threading.Event(); self.thread=None
        self.mode='none'; self.frame=None; self.message='Choose a source'; self.sequence=0; self.generation=0

    def _set_frame(self, arrays, stamp=None):
        snapshot={k:np.array(v,copy=True) for k,v in arrays.items() if v is not None}
        xyz=snapshot.get('xyz'); amp=np.squeeze(snapshot.get('amplitude')); conf=np.squeeze(snapshot.get('confidence'))
        if xyz is None or xyz.ndim!=3 or xyz.shape[-1]!=3 or amp.shape!=xyz.shape[:2] or conf.shape!=xyz.shape[:2]:
            raise ValueError('XYZ, amplitude and confidence shapes must match')
        snapshot['amplitude']=amp; snapshot['confidence']=conf
        with self.lock:
            self.sequence+=1; self.frame={'arrays':snapshot,'sequence':self.sequence,'captured_at':stamp or time.time(),'mode':self.mode,'generation':self.generation}; self.message='Frame available'

    def set_source(self,mode,ip='',port='port2',replay_path=''):
        if mode not in ('synthetic','replay','camera'): raise ValueError('Choose synthetic, replay or camera')
        if mode=='camera':
            import ipaddress,re
            ipaddress.ip_address(ip)
            if not re.fullmatch(r'port[0-5]',port): raise ValueError('Invalid camera port')
        self.stop(); self.stop_event=threading.Event()
        with self.lock:
            self.mode=mode;self.frame=None;self.sequence=0;self.generation+=1;self.message='Starting source'
        if mode=='synthetic':
            from perception import synthetic_frame
            self._set_frame(synthetic_frame());return
        if mode=='replay':
            path=Path(replay_path).expanduser()
            if not path.is_file() or path.suffix.lower()!='.npz': raise ValueError('Choose an existing .npz capture')
            with np.load(path,allow_pickle=False) as z:
                if 'xyz' in z:
                    a={'xyz':z['xyz'],'amplitude':z['amplitude'] if 'amplitude' in z else None,'confidence':z['confidence'] if 'confidence' in z else None}
                elif 'xyz0' in z:
                    a={'xyz':z['xyz0'],'amplitude':z['amplitude0'] if 'amplitude0' in z else None,'confidence':z['conf0'] if 'conf0' in z else None}
                else: raise ValueError('Replay file has no XYZ frame')
                # Older bench captures contain no amplitude; do not invent brightness data.
                if a['amplitude'] is None: raise ValueError('Replay frame has no amplitude image; capture a frame with brick-vision')
                if a['confidence'] is None: raise ValueError('Replay frame has no confidence image')
                self._set_frame(a)
            return
        self.thread=threading.Thread(target=self._live,args=(ip,port,self.stop_event),daemon=True);self.thread.start()

    def _live(self,ip,port,stop_event):
        grabber=None
        try:
            from ifm3dpy.device import O3R
            from ifm3dpy.framegrabber import FrameGrabber,buffer_id
            device=O3R(ip=ip); head=device.port(port)
            grabber=FrameGrabber(cam=device,pcic_port=head.pcic_port)
            grabber.start([buffer_id.XYZ,buffer_id.NORM_AMPLITUDE_IMAGE,buffer_id.CONFIDENCE_IMAGE])
            while not stop_event.is_set():
                ok,frame=grabber.wait_for_frame().wait_for(3000)
                if not ok: raise TimeoutError('No frame received; check camera port and RUN state')
                if stop_event.is_set(): break
                self._set_frame({'xyz':frame.get_buffer(buffer_id.XYZ),'amplitude':frame.get_buffer(buffer_id.NORM_AMPLITUDE_IMAGE),'confidence':frame.get_buffer(buffer_id.CONFIDENCE_IMAGE)})
        except Exception as e:
            with self.lock:self.message='Camera error: '+str(e)
        finally:
            if grabber is not None:
                try:grabber.stop().wait()
                except Exception:pass

    def snapshot(self):
        with self.lock:return None if self.frame is None else {**self.frame,'arrays':{k:v.copy() for k,v in self.frame['arrays'].items()}}

    def status(self):
        with self.lock:
            age=None if self.frame is None else time.time()-self.frame['captured_at']
            return {'mode':self.mode,'connected':self.frame is not None and (self.mode!='camera' or age<3),'message':self.message,'age_seconds':age}

    def stop(self):
        self.stop_event.set()
        if self.thread and self.thread.is_alive():
            self.thread.join(timeout=5)
            if self.thread.is_alive(): raise RuntimeError('Previous camera stream has not stopped; try again')
        self.thread=None
