"""Browser workflow over HTTP (the same calls the page makes), with simulated and recorded data."""
import json
import os
import shutil
import tempfile
import threading
import unittest
from unittest.mock import patch
import urllib.error
import urllib.request

from helpers import ROOT, SETTINGS
from wba import config, server


class StartupSources(unittest.TestCase):
    @patch('wba.server.camera.O3R2DSource')
    @patch('wba.server.camera.O3RSource')
    def test_compose_camera_settings_reach_both_live_sources(self, depth, rgb):
        env = {'IFM3D_IP': '169.254.139.12', 'WBA_CAMERA_PORT': 'port4', 'WBA_RGB_PORT': 'port2'}
        with patch.dict(os.environ, env):
            app = server.App(config.load_settings(), 'live')

        self.assertEqual(depth.call_args.args[:2], ('169.254.139.12', 'port4'))
        rgb.assert_called_once_with('169.254.139.12', 'port2')
        with self.assertRaisesRegex(ValueError, 'different 2D and 3D ports'):
            app.set_source('live', rgb_port='port4')
        depth.return_value.close.assert_not_called()
        rgb.return_value.close.assert_not_called()

        with patch.dict(os.environ, {**env, 'WBA_CAMERA_PORT': 'port2', 'WBA_RGB_PORT': 'off'}):
            app = server.App(config.load_settings(), 'live')
        self.assertEqual(depth.call_args.args[:2], ('169.254.139.12', 'port2'))
        self.assertIsNone(app.rgb_source)
        rgb.assert_called_once()


class Workflow(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.tmp = tempfile.mkdtemp()
        s = json.loads(json.dumps({k: v for k, v in SETTINGS.items() if not k.startswith('_')}))
        s['calibration_file'] = os.path.join(ROOT, 'config', 'calib_wrist.example.json')
        s['tcp_file'] = os.path.join(ROOT, 'config', 'tcp.example.json')
        s['captures_dir'] = os.path.join(cls.tmp, 'captures')
        s['results_dir'] = os.path.join(cls.tmp, 'results')
        cls.app = server.App(s, 'sim')
        cls.srv = server.make_server(cls.app, '127.0.0.1', 0)
        cls.base = f'http://127.0.0.1:{cls.srv.server_address[1]}'
        threading.Thread(target=cls.srv.serve_forever, daemon=True).start()

    @classmethod
    def tearDownClass(cls):
        cls.srv.shutdown()
        shutil.rmtree(cls.tmp, ignore_errors=True)

    def call(self, path, body=None, raw=False):
        data = None if body is None else json.dumps(body).encode()
        req = urllib.request.Request(self.base + path, data=data, headers={'Content-Type': 'application/json'},
                                     method='GET' if body is None else 'POST')
        try:
            with urllib.request.urlopen(req, timeout=20) as r:
                b = r.read()
                return r.status, (b if raw else json.loads(b))
        except urllib.error.HTTPError as e:
            return e.code, json.loads(e.read())

    def test_0_separate_2d_snapshot(self):
        import time
        class Fake2D:
            port = 'port0'
            def status(self): return {'port': 'port0', 'frames': 1, 'connected': True, 'error': ''}
            def snapshot(self): return {'jpeg': b'fake jpeg', 'timestamp': time.time(), 'count': 1}
            def close(self): pass
        self.app.rgb_source = Fake2D()
        code, image = self.call('/api/live-2d.jpg', raw=True)
        self.assertEqual((code, image), (200, b'fake jpeg'))
        code, cap = self.call('/api/capture', {})
        self.assertEqual(code, 200)
        self.assertIsNotNone(cap['rgb_frame_timestamp'])
        self.assertIsNotNone(cap['rgb_skew_s'])
        code, saved = self.call(f"/api/capture/{cap['id']}/save", {})
        self.assertEqual(code, 200)
        with open(saved['saved_2d'], 'rb') as f: self.assertEqual(f.read(), b'fake jpeg')
        self.app.rgb_source = None

    def test_1_page_and_live(self):
        code, html = self.call('/', raw=True)
        self.assertEqual(code, 200)
        self.assertIn(b'Calculate correction', html)
        code, png = self.call('/api/live.png?view=depth', raw=True)
        self.assertEqual(code, 200)
        self.assertTrue(png.startswith(b'\x89PNG'))

    def test_2_sim_workflow(self):
        self.call('/api/source', {'mode': 'sim'})
        code, cap = self.call('/api/capture', {})
        self.assertEqual(code, 200)
        self.assertEqual(cap['label'], 'SIMULATED')
        self.assertEqual(cap['pose_source'], 'simulated robot pose')
        cid = cap['id']
        code, d = self.call(f'/api/capture/{cid}/detect', {})
        self.assertEqual(code, 200)
        self.assertEqual(d['selected'], 0)
        code, r = self.call(f'/api/capture/{cid}/correct', {})
        self.assertEqual(code, 200)
        self.assertEqual(r['source_label'], 'SIMULATED')
        self.assertFalse(r['motion_command_sent'])
        self.assertIsNone(r['refused'])
        self.assertIn('O3R user frame', r['camera_frame']['name'])
        self.assertEqual(r['units']['length'], 'mm')
        self.assertTrue(any('EXAMPLE' in f for f in r['correction']['flags']))
        # stage picture: stage 2 footprint lands on the detected brick, all in view
        ov = r['correction']['overlay_px']
        self.assertEqual(set(ov), {'now', '1_rotate', '2_rotate_xy'})
        self.assertTrue(ov['2_rotate_xy']['in_view'])
        cu, cv = d['detection']['candidates'][0]['centre_px']
        u2, v2 = ov['2_rotate_xy']['px'][4]
        self.assertLess(((u2 - cu) ** 2 + (v2 - cv) ** 2) ** 0.5, 3.0)
        self.assertEqual(ov['now']['px'][4], ov['1_rotate']['px'][4])   # stage 1 does not move the TCP
        code, raw = self.call(f'/api/capture/{cid}/result.json', raw=True)
        self.assertEqual(code, 200)
        self.assertEqual(json.loads(raw)['capture']['id'], cid)
        self.assertTrue(os.listdir(os.path.join(self.tmp, 'results')))

    def test_3_refused_without_pose(self):
        self.call('/api/source', {'mode': 'sim'})
        _, cap = self.call('/api/capture', {})
        cid = cap['id']
        self.call(f'/api/capture/{cid}/detect', {})
        self.call(f'/api/capture/{cid}/pose', {'flange_posx': None})
        code, r = self.call(f'/api/capture/{cid}/correct', {})
        self.assertEqual(code, 200)
        self.assertIsNone(r['correction'])
        self.assertTrue(any('flange pose' in x for x in r['refused']))
        code, e = self.call(f'/api/capture/{cid}/pose', {'flange_posx': [1, 2, 3]})
        self.assertEqual(code, 400)
        code, _ = self.call(f'/api/capture/{cid}/pose', {'flange_posx': [550, -350, 830, 0, 180, 0]})
        self.assertEqual(code, 200)
        _, r = self.call(f'/api/capture/{cid}/correct', {})
        self.assertIsNone(r['refused'])
        self.assertEqual(r['correction']['inputs']['pose_source'], 'manual test input')

    def test_4_refused_without_calibration(self):
        # recorded frames need a real calibration file (simulated frames fall back to the sim mounting)
        self.call('/api/source', {'mode': 'replay', 'path': os.path.join(ROOT, 'data', 'samples', '01_single_brick.npz')})
        keep = self.app.calib
        self.app.calib, self.app.calib_error = None, 'wrist calibration not found: x'
        try:
            _, cap = self.call('/api/capture', {})
            self.call(f"/api/capture/{cap['id']}/detect", {})
            _, r = self.call(f"/api/capture/{cap['id']}/correct", {})
            self.assertTrue(any('calibration' in x for x in r['refused']))
            self.call('/api/source', {'mode': 'sim'})
            _, cap = self.call('/api/capture', {})
            self.call(f"/api/capture/{cap['id']}/detect", {})
            _, r = self.call(f"/api/capture/{cap['id']}/correct", {})
            self.assertIsNone(r['refused'])
            self.assertEqual(r['correction']['inputs']['calibration']['method'], 'simulator mounting')
        finally:
            self.app.calib, self.app.calib_error = keep, ''

    def test_5_replay_workflow_and_save(self):
        code, st = self.call('/api/source', {'mode': 'replay', 'path': os.path.join(ROOT, 'data', 'samples', '02_two_bricks.npz')})
        self.assertEqual(code, 200)
        _, cap = self.call('/api/capture', {})
        self.assertEqual(cap['label'], 'RECORDED FRAME')
        self.assertEqual(cap['pose_source'], 'pose recorded with the frame file')
        cid = cap['id']
        _, d = self.call(f'/api/capture/{cid}/detect', {})
        self.assertEqual(len(d['detection']['candidates']), 2)
        code, _ = self.call(f'/api/capture/{cid}/select', {'index': 1})
        self.assertEqual(code, 200)
        _, r = self.call(f'/api/capture/{cid}/correct', {})
        self.assertEqual(r['selected_index'], 1)
        self.assertEqual(r['source_label'], 'RECORDED FRAME')
        code, s = self.call(f'/api/capture/{cid}/save', {})
        self.assertTrue(os.path.isfile(s['saved']))
        code, _ = self.call(f'/api/capture/{cid}/select', {'index': 7})
        self.assertEqual(code, 400)

    def test_6_errors(self):
        code, e = self.call('/api/capture/nope/detect', {})
        self.assertEqual(code, 409)
        code, e = self.call('/api/source', {'mode': 'bogus'})
        self.assertEqual(code, 400)
        self.call('/api/source', {'mode': 'sim'})


if __name__ == '__main__':
    unittest.main()
