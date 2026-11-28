import base64, json, tempfile, threading, time, unittest
from functools import partial
from http.server import ThreadingHTTPServer
from pathlib import Path
from unittest.mock import patch
from urllib.request import Request, urlopen
import numpy as np
from brick_vision.pile_web import Detection, Handler, check_array, evaluate, create_overlays

class PileTests(unittest.TestCase):
 def setUp(self):
  self.arrays={'xyz':np.full((32,40,3),[.1,.2,1.0],dtype=np.float32),'amplitude':np.arange(1280,dtype=np.float32).reshape(32,40),'confidence':np.zeros((32,40),dtype=np.uint16),'distance':np.ones((32,40),dtype=np.float32)}
  self.data=Detection.model_validate({'bricks':[{'points':[{'x':100,'y':100},{'x':350,'y':100},{'x':350,'y':400},{'x':100,'y':400}],'confidence':.9,'note':'visible'},{'points':[{'x':600,'y':600},{'x':850,'y':600},{'x':850,'y':900},{'x':600,'y':900}],'confidence':.9,'note':'visible'}],'obstacles':[],'notes':'mock'})
 def test_depth_and_selection(self):
  xyz,_,amp,valid=check_array(self.arrays); result=evaluate(self.data,xyz,valid)
  self.assertEqual(len(result),2);self.assertAlmostEqual(result[0]['camera_xyz_m'][2],1.0)
  _,_,_,chosen=create_overlays(np.zeros(amp.shape,dtype=np.uint8),self.data,result)
  self.assertIsNone(chosen);self.assertEqual(result[0]['clearance'],'unknown; not checked for tool or robot')
 def test_invalid_depth_and_shape(self):
  self.arrays['confidence'][:]=16384;xyz,_,_,valid=check_array(self.arrays);result=evaluate(self.data,xyz,valid)
  self.assertIsNone(result[0]['camera_xyz_m'])
  self.arrays['amplitude']=np.zeros((4,4))
  with self.assertRaises(ValueError): check_array(self.arrays)
 def test_capture_flow(self):
  arrays=self.arrays
  class Hub:
   def snapshot(self,port): return {'kind':'3D','arrays':arrays,'received_ns':time.time_ns(),'sequence':42}
  with tempfile.TemporaryDirectory() as tmp:
   server=ThreadingHTTPServer(('127.0.0.1',0),partial(Handler,hub=Hub(),data_dir=Path(tmp)))
   thread=threading.Thread(target=server.serve_forever,daemon=True);thread.start()
   try:
    with patch('brick_vision.pile_web.request_model',return_value=self.data):
     request=Request(f'http://127.0.0.1:{server.server_port}/api/analyze',data=json.dumps({'port':'port2'}).encode(),headers={'Content-Type':'application/json'},method='POST')
     with urlopen(request) as resp: result=json.load(resp)
    self.assertEqual(result['sequence'],42);self.assertEqual(len(result['images']),3);self.assertIsNone(result['selected_id']);self.assertEqual(result['brick_count'],2);self.assertEqual(result['coordinate_units'],'metres')
    path=Path(result['capture_folder']);self.assertTrue(all((path/f).is_file() for f in ('frame.npz','01-pile.png','02-bricks.png','03-candidate.png','result.json')))
   finally: server.shutdown();server.server_close();thread.join()
if __name__=='__main__':unittest.main()
