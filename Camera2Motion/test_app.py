import json,threading,unittest
from http.server import ThreadingHTTPServer
from urllib.request import Request,urlopen
import app

class WorkflowTest(unittest.TestCase):
 @classmethod
 def setUpClass(cls):
  cls.server=ThreadingHTTPServer(('127.0.0.1',0),app.Handler)
  cls.thread=threading.Thread(target=cls.server.serve_forever,daemon=True);cls.thread.start()
  cls.url=f'http://127.0.0.1:{cls.server.server_port}'
 @classmethod
 def tearDownClass(cls):cls.server.shutdown();cls.server.server_close();cls.thread.join();app.camera.stop()
 def post(self,path,data):
  with urlopen(Request(self.url+path,data=json.dumps(data).encode(),headers={'Content-Type':'application/json'})) as r:return json.load(r)
 def test_synthetic_capture_detect_and_correction(self):
  self.post('/api/source',{'mode':'synthetic'});frame=self.post('/api/capture',{});d=self.post('/api/detect',{'length_mm':200,'width_mm':100})
  self.assertEqual(len(d['candidates']),2)
  eye=[[1,0,0,0],[0,1,0,0],[0,0,1,0],[0,0,0,1]]
  correction=self.post('/api/correction',{'candidate_id':d['candidates'][0]['id'],'flange_T_camera':eye,'flange_T_tcp':eye,'base_T_flange':eye,'brick_T_tcp_target':eye,'pose_time':frame['captured_at'],'stationary':True,'camera_frame':'synthetic','calibration_frame':'synthetic'})
  self.assertEqual(correction['capture_mode'],'synthetic');self.assertEqual(len(correction['tcp_translation_delta_base_m']),3)
  with urlopen(self.url+'/api/report') as r:
   self.assertIn('attachment',r.headers['Content-Disposition']); report=json.load(r)
  self.assertEqual(len(report['detection']['candidates']),2);self.assertNotIn('image',report['capture'])
if __name__=='__main__':unittest.main()
