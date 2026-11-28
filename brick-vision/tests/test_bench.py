"""Exercise the dashboard bench worker without a camera or an HTTP server."""

from pathlib import Path
from tempfile import TemporaryDirectory
from threading import Barrier
import time
import unittest

import numpy as np

from brick_vision.bench import BenchRunner, checker, synthetic_frame


class SharedFrames:
    def __init__(self, xyz, confidence, both_heads=False):
        self.frame = synthetic_frame({
            'xyz': xyz,
            'confidence': confidence,
            'amplitude': np.ones_like(confidence),
            'distance': np.linalg.norm(xyz, axis=-1),
        }, 12)
        self.simultaneous = Barrier(2) if both_heads else None

    def status(self):
        return {'streams': [{'port': port, 'kind': '3D', 'sequence': 11} for port in ('port0', 'port1')]}

    def bench_frames(self, port, count, after_sequence, timeout_s):
        assert port in ('port0', 'port1') and count == 1 and after_sequence == 11
        if self.simultaneous is not None:
            self.simultaneous.wait(timeout=2)
        yield 12, self.frame


def preview(port, frame):
    return {'port': port, 'sequence': frame['sequence'], 'amplitude_image': 'test'}


class BenchTest(unittest.TestCase):
    def setUp(self):
        self.data = TemporaryDirectory()
        self.addCleanup(self.data.cleanup)

    def run_job(self, runner, payload):
        job_id = runner.start(payload)['id']
        deadline = time.monotonic() + 10
        while time.monotonic() < deadline:
            job = runner.job(job_id)
            if job['state'] != 'running':
                return job
            time.sleep(0.02)
        self.fail('Bench test did not finish')

    def sample(self, cfg):
        return checker.selftest_frames(1, cfg, checker.o3r.FOV['O3R225'])[0]

    def test_dual_capture_uses_shared_frames_and_replays_with_overlay(self):
        xyz, confidence = self.sample(checker.c2r.PickConfig(brick_length_mm=200, brick_width_mm=100))
        hub = SharedFrames(xyz, confidence, both_heads=True)
        runner = BenchRunner(hub, self.data.name, preview)
        job = self.run_job(runner, {'test': 'dual', 'port': 'port0', 'second_port': 'port1', 'frames': 1})
        self.assertEqual(job['state'], 'pass', job['log'])
        self.assertEqual([r['port'] for r in job['results']], ['port0', 'port1'])
        self.assertEqual(len(job['captures']), 2)
        self.assertEqual(runner.preview(job['id'], 'port1')['sequence'], 12)
        runner.close()

        # A new worker sees the history, captures and frame preview from the previous run.
        restarted = BenchRunner(None, Path(self.data.name), preview)
        self.assertEqual(restarted.jobs()[0]['id'], job['id'])
        self.assertCountEqual(restarted.captures(), job['captures'])
        saved_preview = restarted.preview(job['id'], 'port1')
        self.assertEqual(np.asarray(saved_preview['detection']['corners_m']).shape, (4, 3))
        replay = self.run_job(restarted, {'test': 'replay', 'capture': job['captures'][0]})
        self.assertEqual(replay['state'], 'pass', replay['log'])
        self.assertEqual(replay['results'][0]['detection'], saved_preview['detection'])
        with self.assertRaises(ValueError):
            restarted.start({'test': 'replay', 'capture': '../' + job['captures'][0]})
        restarted.close()

    def test_empty_table_accepts_absence_after_valid_frame_check(self):
        tiny_brick = checker.c2r.PickConfig(brick_length_mm=1, brick_width_mm=1, brick_height_mm=1)
        runner = BenchRunner(SharedFrames(*self.sample(tiny_brick)), self.data.name, preview)
        job = self.run_job(runner, {'test': 'empty', 'port': 'port0', 'frames': 1, 'save': False})
        self.assertEqual(job['state'], 'pass', job['log'])
        self.assertIsNone(job['results'][0]['detection'])
        self.assertTrue(job['results'][0]['has_preview'])
        runner.close()
