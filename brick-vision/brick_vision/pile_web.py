"""Local pile inspection from a single O3R 3D frame; never controls a robot."""
import argparse
import base64
from datetime import datetime, timezone
from functools import partial
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import os
from pathlib import Path
import re
import threading
import time
import uuid

import cv2
import numpy as np
from pydantic import BaseModel, Field
from .web_ui import FrameHub, frame_response

class Point(BaseModel):
    x: float = Field(ge=0, le=1000)
    y: float = Field(ge=0, le=1000)
class Outline(BaseModel):
    points: list[Point]
    confidence: float = Field(ge=0, le=1)
    note: str
class Detection(BaseModel):
    bricks: list[Outline]
    obstacles: list[Outline]
    notes: str

PROMPT = ('This is the infrared amplitude image from a 3D camera looking at a pile of paving bricks. '
 'Outline each individually visible brick top face as a polygon, and outline visible obstacles such as buckets separately. '
 'Coordinates are normalized image pixels from 0 to 1000, x left to right and y top to bottom. '
 'Use only visible edges and joints; do not invent hidden bricks. Touching surfaces may be ambiguous: describe uncertainty in note and lower confidence. '
 'Do not assume obstacle-free space from missing or dark data. Return empty lists when uncertain. This is not a robot motion command.')


def check_array(arrays):
    xyz=np.asarray(arrays['xyz']); confidence=np.squeeze(arrays['confidence']); amp=np.squeeze(arrays['amplitude'])
    if xyz.ndim!=3 or xyz.shape[2]!=3 or amp.shape!=xyz.shape[:2] or confidence.shape!=amp.shape:
        raise ValueError('Amplitude, confidence and XYZ pixels are not aligned.')
    valid=np.isfinite(xyz).all(axis=2) & (np.linalg.norm(xyz,axis=2)>0) & ((confidence.astype(np.uint32)&(1 | 16384))==0)
    return xyz,confidence,amp,valid

def amplitude_image(amp,valid):
    mask=valid & np.isfinite(amp); pixels=amp[mask]; out=np.zeros(amp.shape,dtype=np.uint8)
    if pixels.size<10: raise ValueError('Too few valid pixels to analyze this frame.')
    lo,hi=np.percentile(pixels,[2,98]); hi=max(hi,lo+1)
    out[mask]=np.clip((amp[mask]-lo)*255/(hi-lo),0,255).astype(np.uint8)
    return out

def encode(image):
    ok,b=cv2.imencode('.png',image)
    if not ok: raise ValueError('Cannot encode frame.')
    return b.tobytes()

def polygon(outline,w,h):
    pts=np.array([[round(p.x*(w-1)/1000),round(p.y*(h-1)/1000)] for p in outline.points],np.int32)
    if len(pts)<3 or len(pts)>40 or abs(cv2.contourArea(pts))<4:
        raise ValueError('A model outline is incomplete or too small.')
    return pts

def evaluate(data,xyz,valid):
    h,w=valid.shape; result=[]; occupied=np.zeros((h,w),np.uint8)
    for obstacle in data.obstacles:
        cv2.fillPoly(occupied,[polygon(obstacle,w,h)],255)
    for index,brick in enumerate(data.bricks,1):
        pts=polygon(brick,w,h); mask=np.zeros((h,w),np.uint8);cv2.fillPoly(mask,[pts],255)
        # Erode boundaries to reduce mixed-pixel errors. No interpolation or invented depth.
        inner=cv2.erode(mask,np.ones((3,3),np.uint8),iterations=1)>0
        sample=inner & valid; count=int(sample.sum()); support=int(inner.sum())
        center=np.median(xyz[sample],axis=0).astype(float).tolist() if count>=8 and count/max(1,support)>=0.5 else None
        result.append({'id':index,'polygon_px':pts.tolist(),'confidence':brick.confidence,'note':brick.note,
                       'valid_depth_points':count,'depth_support_fraction':round(count/max(1,support),3),
                       'camera_xyz_m':center,'xyz_description':'median of valid interior points, not calibrated brick pose',
                       'status':'unverified_visible_proposal','clearance':'unknown; not checked for tool or robot','_mask':mask})
    # Image-space separation is a visualization heuristic only; depth and tool clearance remain unknown.
    for b in result:
        others=occupied.copy()
        for other in result:
            if other is not b: others=cv2.bitwise_or(others,other['_mask'])
        pts=np.array(b['polygon_px']); x,y,w2,h2=cv2.boundingRect(pts)
        zone=np.zeros((h,w),np.uint8);cv2.rectangle(zone,(max(0,x-3),max(0,y-3)),(min(w-1,x+w2+2),min(h-1,y+h2+2)),255,-1)
        zone[b['_mask']>0]=0
        b['image_clearance_hint']=not bool(np.any((zone>0)&(others>0))) and x>2 and y>2 and x+w2<w-2 and y+h2<h-2
    for b in result: del b['_mask']
    return result

def create_overlays(image,data,bricks):
    original=cv2.cvtColor(image,cv2.COLOR_GRAY2BGR); outlines=original.copy(); h,w=image.shape
    for obstacle in data.obstacles: cv2.polylines(outlines,[polygon(obstacle,w,h)],True,(0,120,255),2)
    for b in bricks:
        pts=np.array(b['polygon_px'],np.int32);cv2.polylines(outlines,[pts],True,(80,230,120),1)
        x,y=pts[0];cv2.putText(outlines,str(b['id']),(int(x),int(y)),cv2.FONT_HERSHEY_SIMPLEX,.4,(0,255,0),1,cv2.LINE_AA)
    # Model outlines and self-reported confidence are not reliable enough to select a pick.
    chosen=None
    selected=outlines.copy()
    if chosen: cv2.polylines(selected,[np.array(chosen['polygon_px'],np.int32)],True,(0,255,255),3)
    return original,outlines,selected,chosen

def request_model(image):
    if not os.environ.get('OPENAI_API_KEY'): raise ValueError('Set OPENAI_API_KEY in the Ubuntu server environment and restart.')
    try:
        from openai import OpenAI
    except ImportError: raise ValueError('Install the OpenAI SDK: pip install -r requirements-pile.txt')
    client=OpenAI(timeout=120,max_retries=0)
    try:
        response=client.responses.parse(model=os.environ.get('OPENAI_VISION_MODEL','gpt-6.2-sol'),input=[{'role':'user','content':[{'type':'input_text','text':PROMPT},{'type':'input_image','image_url':'data:image/png;base64,'+base64.b64encode(encode(image)).decode(),'detail':'high'}]}],text_format=Detection)
    except Exception as exc: raise RuntimeError('OpenAI request failed. Check network, API key, billing, and model access.') from exc
    if response.output_parsed is None: raise ValueError('OpenAI did not return a complete detection.')
    return response.output_parsed

class Handler(BaseHTTPRequestHandler):
    def __init__(self,*args,hub,data_dir,**kw): self.hub=hub;self.data_dir=data_dir;super().__init__(*args,**kw)
    def send_bytes(self,status,data,kind):
        self.send_response(status);self.send_header('Content-Type',kind);self.send_header('Content-Length',str(len(data)));self.send_header('Cache-Control','no-store');self.end_headers();self.wfile.write(data)
    def json(self,status,data): self.send_bytes(status,json.dumps(data,allow_nan=False).encode(),'application/json')
    def do_GET(self):
        if self.path=='/': return self.send_bytes(200,Path(__file__).with_name('pile_web.html').read_bytes(),'text/html; charset=utf-8')
        if self.path=='/api/status': return self.json(200,self.hub.status())
        if re.fullmatch(r'/api/frame\?port=port\d+',self.path):
            port=self.path.split('=')[1]; frame=self.hub.snapshot(port)
            if frame is None: return self.json(503,{'error':'No camera frame yet.'})
            try: return self.json(200,frame_response(port,frame))
            except (ValueError,RuntimeError,TypeError): return self.json(500,{'error':'Cannot display this camera frame.'})
        self.json(404,{'error':'Not found'})
    def do_POST(self):
        if self.path!='/api/analyze': return self.json(404,{'error':'Not found'})
        host=self.headers.get('Host','').lower();origin=self.headers.get('Origin')
        if not re.fullmatch(r'(localhost|127\.0\.0\.1)(:\d+)?',host) or (origin and origin.lower()!=f'http://{host}'):
            return self.json(403,{'error':'Use the local page.'})
        try:
            size=int(self.headers.get('Content-Length','0'))
            if not 0<size<=4096: raise ValueError('Invalid request.')
            payload=json.loads(self.rfile.read(size)); port=payload.get('port','')
            if not re.fullmatch(r'port\d+',port): raise ValueError('Select a 3D camera port.')
            frame=self.hub.snapshot(port)
            if not frame or frame['kind']!='3D': raise ValueError('No 3D camera frame available.')
            if (time.time_ns()-frame['received_ns'])>3e9: raise ValueError('Camera frame is stale; check the connection.')
            xyz,confidence,amp,valid=check_array(frame['arrays']);img=amplitude_image(amp,valid)
            # Snapshot arrays are immutable; the same frame is used for image and coordinates.
            run=self.data_dir/(datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S')+'-'+uuid.uuid4().hex[:8]);run.mkdir(parents=True)
            np.savez_compressed(run/'frame.npz',**frame['arrays']);(run/'01-pile.png').write_bytes(encode(img))
            data=request_model(img);bricks=evaluate(data,xyz,valid);original,overlays,selected,chosen=create_overlays(img,data,bricks)
            (run/'02-bricks.png').write_bytes(encode(overlays));(run/'03-candidate.png').write_bytes(encode(selected))
            result={'schema_version':1,'brick_count':len(bricks),'brick_count_description':'unverified proposed visible brick faces, not a verified total', 'coordinate_frame':'O3R XYZ user frame; depends on VPU extrinsics, not robot base', 'coordinate_units':'metres', 'brick_ids':'numbered within this capture only; not persistent', 'port':port,'sequence':frame['sequence'],'received_at':datetime.fromtimestamp(frame['received_ns']/1e9,timezone.utc).isoformat(),'image_size_px':[img.shape[1],img.shape[0]],'bricks':bricks,'selected_id':chosen['id'] if chosen else None,'notes':data.notes,'obstacles':[x.model_dump() for x in data.obstacles], 'capture_folder':str(run),'warning':'UNVERIFIED model outlines may be wrong. Median interior points are not brick poses. No candidate is selected; physical clearance and robot safety are not checked.'}
            (run/'result.json').write_text(json.dumps(result,indent=2,allow_nan=False))
            result['images']=[base64.b64encode(encode(x)).decode() for x in (original,overlays,selected)]
            self.json(200,result)
        except (ValueError,KeyError,TypeError,json.JSONDecodeError) as e: self.json(400,{'error':str(e)})
        except Exception: self.json(502,{'error':'Analysis failed. Check OpenAI connectivity and server logs; the raw frame may have been saved.'})
    def log_message(self,*args): pass

def main():
    p=argparse.ArgumentParser();p.add_argument('--ip',default=os.environ.get('IFM3D_IP','169.254.139.12'));p.add_argument('--port',type=int,default=8090);p.add_argument('--data-dir',type=Path,default=Path(__file__).resolve().parents[1]/'data'/'pile');args=p.parse_args()
    hub=FrameHub(args.ip,3000);server=ThreadingHTTPServer(('127.0.0.1',args.port),partial(Handler,hub=hub,data_dir=args.data_dir));hub.start()
    print(f'Pile inspector: http://127.0.0.1:{args.port} — VPU {args.ip}',flush=True)
    try: server.serve_forever()
    except KeyboardInterrupt: pass
    finally: server.server_close();hub.stop()
if __name__=='__main__': main()
