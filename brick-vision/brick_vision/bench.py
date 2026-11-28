"""Run camera bench checks on the same frame stream as the live viewer."""

from concurrent.futures import ThreadPoolExecutor
from copy import deepcopy
from datetime import datetime, timezone
import json
import math
from pathlib import Path
import re
import threading
import time
import uuid
from zipfile import ZipFile

import numpy as np

from Cameratests import camera_check as checker


DEFAULT_FRAMES = {
    'selftest': 10, 'network': 1, 'empty': 10, 'brick': 10, 'range': 10,
    'move': 5, 'rotation': 5, 'edge': 5, 'dual': 30, 'stability': 100, 'replay': 100,
}
MAX_FRAMES = 100
MAX_PIXELS = 160_000
MAX_CAPTURE_BYTES = 256 * 1024 * 1024
HISTORY_LIMIT = 50
PORT_NAME = re.compile(r'port[0-5]')
JOB_ID = re.compile(r'[0-9a-f]{32}')
SUMMARY_FIELDS = ('id', 'state', 'test', 'port', 'second_port', 'note', 'started_at', 'finished_at')


class BenchBusy(RuntimeError):
    """The viewer's bench worker already has a test in progress."""


def timestamp():
    return datetime.now(timezone.utc).isoformat()


def save_json(path, value):
    path.parent.mkdir(parents=True, exist_ok=True)
    staging = path.with_suffix('.tmp')
    try:
        with staging.open('w', encoding='utf-8') as stream:
            json.dump(value, stream, ensure_ascii=False, allow_nan=False)
        staging.replace(path)
    finally:
        staging.unlink(missing_ok=True)


def detection_record(detection):
    length, width = map(float, detection.size_mm)
    table_pose = detection.T_table
    corners = np.array([
        [-length / 2, -width / 2, 0], [length / 2, -width / 2, 0],
        [length / 2, width / 2, 0], [-length / 2, width / 2, 0],
    ])
    pose = detection.T
    return {
        'corners_m': ((corners @ pose[:3, :3].T + pose[:3, 3]) / 1000.0).tolist(),
        'table_x_mm': float(table_pose[0, 3]),
        'table_y_mm': float(table_pose[1, 3]),
        'yaw_deg': math.degrees(math.atan2(table_pose[1, 0], table_pose[0, 0])) % 180,
        'length_mm': length,
        'width_mm': width,
        'height_mm': float(detection.height_mm),
        'tilt_deg': float(detection.tilt_deg),
        'candidate_count': int(detection.n_candidates),
    }


def synthetic_frame(arrays, sequence):
    return {
        'kind': '3D', 'sequence': sequence, 'received_ns': time.time_ns(),
        'fps': None, 'arrays': arrays,
    }


def cloud_arrays(xyz, confidence, amplitude=None, distance=None):
    xyz = np.asarray(xyz)
    if xyz.ndim not in (2, 3) or xyz.shape[-1] != 3 or xyz.dtype.kind not in 'iuf':
        raise ValueError('Capture XYZ must be a numeric H×W×3 or N×3 array')
    if not 0 < xyz.size / 3 <= MAX_PIXELS:
        raise ValueError(f'Capture must contain between 1 and {MAX_PIXELS:,} pixels per frame')
    arrays = {'xyz': xyz}
    shape = xyz.shape[:-1]
    if confidence is not None:
        confidence = np.asarray(confidence).reshape(-1)
        if confidence.size != xyz.size // 3 or confidence.dtype.kind not in 'biu':
            raise ValueError('Capture confidence must match the XYZ pixels and contain integer flags')
        arrays['confidence'] = confidence.reshape(shape)
    for name, image in [('amplitude', amplitude), ('distance', distance)]:
        if image is not None:
            image = np.asarray(image)
            if image.size == xyz.size // 3 and image.dtype.kind in 'iuf':
                arrays[name] = image.reshape(shape)
    return arrays


def read_capture(path):
    # Preflight expanded size so a small compressed file cannot allocate unbounded memory.
    with ZipFile(path) as archive:
        if sum(member.file_size for member in archive.infolist()) > MAX_CAPTURE_BYTES:
            raise ValueError('Capture exceeds the maximum expanded size of 256 MiB')
    with np.load(path, allow_pickle=False) as archive:
        if 'n' in archive:
            count = archive['n']
            if count.size != 1 or count.dtype.kind not in 'iu' or not 1 <= count.item() <= MAX_FRAMES:
                raise ValueError(f'Capture must have between 1 and {MAX_FRAMES} frames')
            return [synthetic_frame(cloud_arrays(
                archive[f'xyz{i}'], archive.get(f'conf{i}'),
                archive.get(f'amplitude{i}'), archive.get(f'distance{i}'),
            ), i + 1) for i in range(count.item())]
        if 'xyz' in archive:
            return [synthetic_frame(cloud_arrays(
                archive['xyz'], archive.get('confidence'), archive.get('amplitude'), archive.get('distance'),
            ), 1)]
    raise ValueError('Capture has no XYZ frames')


def save_capture(path, frames):
    path.parent.mkdir(parents=True, exist_ok=True)
    fields = {}
    for index, frame in enumerate(frames):
        arrays = frame['arrays']
        fields[f'xyz{index}'] = arrays['xyz']
        fields[f'conf{index}'] = arrays['confidence']
        fields[f'amplitude{index}'] = arrays['amplitude']
        fields[f'distance{index}'] = arrays['distance']
    staging = path.with_suffix('.tmp')
    try:
        with staging.open('wb') as stream:
            np.savez_compressed(stream, n=len(frames), **fields)
        staging.replace(path)
    finally:
        staging.unlink(missing_ok=True)


class BenchRunner:
    def __init__(self, hub, data_dir, frame_previewer, *, replay_dirs=()):
        self.hub = hub
        self.data_dir = Path(data_dir)
        self.capture_dir = self.data_dir / 'captures'
        self.replay_dirs = [self.capture_dir, *map(Path, replay_dirs)]
        self.frame_previewer = frame_previewer
        self.lock = threading.Lock()
        self.active = None
        self.worker = None
        self.closed = threading.Event()
        self.recent = self._recent_jobs()

    def _capture_paths(self):
        captures = {}
        for directory in self.replay_dirs:
            for path in directory.glob('*.npz'):
                if not path.is_symlink() and path.is_file():
                    captures.setdefault(path.name, path)
        return captures

    def captures(self):
        return sorted(self._capture_paths(), reverse=True)

    def _config(self, payload):
        if not isinstance(payload, dict):
            raise ValueError('Test settings must be a JSON object')
        test = payload.get('test')
        if not isinstance(test, str) or test not in DEFAULT_FRAMES:
            raise ValueError('Choose a camera bench test')
        frames = payload.get('frames', DEFAULT_FRAMES[test])
        if type(frames) is not int or not 1 <= frames <= MAX_FRAMES:
            raise ValueError(f'Frame count must be an integer from 1 to {MAX_FRAMES}')
        brick = payload.get('brick', [200, 100, 80])
        if not isinstance(brick, list) or len(brick) != 3 or any(
            type(dim) not in (int, float) or not 1 <= dim <= 1000 for dim in brick
        ):
            raise ValueError('Enter three brick dimensions, each between 1 and 1000 mm')
        note = payload.get('note', '')
        if not isinstance(note, str) or len(note) > 200:
            raise ValueError('Test notes must be 200 characters or fewer')
        save = payload.get('save', True)
        if type(save) is not bool:
            raise ValueError('Save must be true or false')

        port = None
        second_port = None
        replay = None
        if test == 'replay':
            selected = payload.get('capture')
            if not isinstance(selected, str) or '/' in selected or '\\' in selected:
                raise ValueError('Choose a saved .npz capture')
            replay = self._capture_paths().get(selected)
            if replay is None:
                raise ValueError('Saved capture was not found')
        elif test != 'selftest':
            port = payload.get('port')
            if not isinstance(port, str) or not PORT_NAME.fullmatch(port):
                raise ValueError('Choose a camera port from port0 to port5')
            if test == 'dual':
                second_port = payload.get('second_port')
                if not isinstance(second_port, str) or not PORT_NAME.fullmatch(second_port) or second_port == port:
                    raise ValueError('Choose two different 3D camera ports')
        return test, frames, brick, note.strip(), save, port, second_port, replay

    def start(self, payload):
        test, frames, brick, note, save, port, second_port, replay = self._config(payload)
        job = {
            'id': uuid.uuid4().hex, 'state': 'running', 'test': test, 'port': port,
            'second_port': second_port, 'frames': frames, 'brick': brick, 'note': note,
            'started_at': timestamp(), 'finished_at': None, 'log': [], 'results': [],
            'captures': [], 'source_capture': replay.name if replay is not None else None,
        }
        with self.lock:
            if self.closed.is_set():
                raise BenchBusy('The camera bench is shutting down')
            if self.active is not None:
                raise BenchBusy('A test is already running. Wait for it to finish.')
            self.active = job
            started = deepcopy(job)
            self.worker = threading.Thread(
                target=self._run, args=(job, save, replay), daemon=True, name='camera-bench',
            )
            try:
                self.worker.start()
            except RuntimeError:
                self.active = None
                self.worker = None
                raise
        return started

    def close(self):
        self.closed.set()
        with self.lock:
            worker = self.worker
        if worker is not None:
            worker.join(timeout=0.5)

    def _history_path(self, job_id):
        return self.data_dir / 'history' / f'{job_id}.json'

    def _preview_path(self, job_id, port):
        return self.data_dir / 'previews' / f'{job_id}-{port}.json'

    def _read_history(self, path):
        try:
            if path.is_symlink():
                return None
            job = json.loads(path.read_text(encoding='utf-8'))
            if not isinstance(job, dict) or not set(SUMMARY_FIELDS).issubset(job):
                return None
            if job['state'] == 'running':
                job['state'] = 'fail'
                job['finished_at'] = datetime.fromtimestamp(path.stat().st_mtime, timezone.utc).isoformat()
                job['log'].append({
                    'level': 'FAIL', 'check': 'run', 'message': 'Service stopped before the test finished',
                    'port': None, 'at': job['finished_at'],
                })
            return job
        except (OSError, ValueError, KeyError, TypeError):
            return None

    def _recent_jobs(self):
        history = self.data_dir / 'history'
        paths = []
        for path in history.glob('*.json'):
            if not JOB_ID.fullmatch(path.stem) or path.is_symlink():
                continue
            try:
                paths.append((path.stat().st_mtime, path))
            except OSError:
                continue
        jobs = (self._read_history(path) for _, path in sorted(paths, reverse=True)[:HISTORY_LIMIT])
        return [job for job in jobs if job is not None]

    def jobs(self):
        with self.lock:
            jobs = ([self.active] if self.active is not None else []) + self.recent
            return [{key: job[key] for key in SUMMARY_FIELDS} for job in jobs[:HISTORY_LIMIT]]

    def job(self, job_id):
        if not JOB_ID.fullmatch(job_id):
            return None
        with self.lock:
            if self.active is not None and self.active['id'] == job_id:
                return deepcopy(self.active)
            for job in self.recent:
                if job['id'] == job_id:
                    return deepcopy(job)
        return self._read_history(self._history_path(job_id))

    def preview(self, job_id, port=None):
        job = self.job(job_id)
        if job is None:
            return None
        for result in job['results']:
            if result['has_preview'] and port in (None, result['port']):
                path = self._preview_path(job_id, result['port'])
                try:
                    return json.loads(path.read_text(encoding='utf-8'))
                except (OSError, ValueError):
                    return None
        return None

    def _emit(self, job, level, check, message, port=None):
        with self.lock:
            job['log'].append({'level': level, 'check': check, 'message': message, 'port': port, 'at': timestamp()})

    def _run(self, job, save, replay):
        test = job['test']
        try:
            save_json(self._history_path(job['id']), job)
        except OSError as error:
            self._emit(job, 'WARN', 'storage', f'Cannot write bench history: {error}')
        try:
            if self.closed.is_set():
                raise RuntimeError('Service stopped before the test finished')
            length, width, height = job['brick']
            cfg = checker.c2r.PickConfig(brick_length_mm=length, brick_width_mm=width, brick_height_mm=height)
            if test == 'network':
                self._network(job)
            elif test == 'selftest':
                frames = [synthetic_frame(cloud_arrays(xyz, conf), sequence) for sequence, (xyz, conf) in enumerate(
                    checker.selftest_frames(job['frames'], cfg, checker.o3r.FOV['O3R225']), start=1,
                )]
                self._emit(job, 'PASS', 'source', f'{len(frames)} simulated O3R225 frames', 'simulation')
                self._analyse(job, 'simulation', frames, cfg)
            elif test == 'replay':
                frames = read_capture(replay)
                self._emit(job, 'PASS', 'source', f'{len(frames)} frames from {replay.name}', 'replay')
                self._analyse(job, 'replay', frames, cfg)
            else:
                self._run_live(job, cfg, save)
        except Exception as error:
            self._emit(job, 'FAIL', 'run', str(error) or type(error).__name__)
        finally:
            self._finish(job)

    def _finish(self, job):
        with self.lock:
            completed = deepcopy(job)
        completed['finished_at'] = timestamp()
        try:
            self._summarize(completed)
            save_json(self._history_path(job['id']), completed)
        except OSError as error:
            completed['log'].pop()
            self._emit(completed, 'WARN', 'storage', f'Cannot write bench history: {error}')
            self._summarize(completed)
        with self.lock:
            self.recent = [completed, *self.recent[:HISTORY_LIMIT - 1]]
            self.active = None

    def _summarize(self, completed):
        levels = [entry['level'] for entry in completed['log']]
        completed['state'] = 'fail' if 'FAIL' in levels else 'warn' if 'WARN' in levels else 'pass'
        summary = f"{levels.count('PASS')} passed, {levels.count('WARN')} warnings, {levels.count('FAIL')} failed"
        self._emit(completed, completed['state'].upper(), 'result', summary)

    def _network(self, job):
        status = self.hub.status()
        port = job['port']
        pcic = next((stream['pcic_port'] for stream in status['streams'] if stream['port'] == port),
                    checker.PCIC_BASE + int(port[4:]))
        for tcp_port in (80, pcic):
            if self.closed.is_set():
                raise RuntimeError('Service stopped before the test finished')
            ok, info = checker.tcp_open(status['ip'], tcp_port)
            message = f'{status["ip"]}:{tcp_port} '
            message += f'reachable in {info:.0f} ms' if ok else f'not reachable ({info})'
            self._emit(job, 'PASS' if ok else 'FAIL', 'network', message, port)

    def _collect(self, job, port, stream):
        if stream is None or stream['kind'] != '3D':
            self._emit(job, 'FAIL', 'device', f'{port} is not reporting a 3D stream', port)
            return []
        count = job['frames']
        self._emit(job, 'INFO', 'frames', f'Waiting for {count} new frames from {port}', port)
        frames = []
        frame_bytes = 0
        try:
            for _, frame in self.hub.bench_frames(port, count, stream['sequence'], timeout_s=5.0):
                if self.closed.is_set():
                    break
                frame_bytes += sum(array.nbytes for array in frame['arrays'].values())
                if frame_bytes > MAX_CAPTURE_BYTES:
                    raise ValueError('Live capture exceeded 256 MiB. Try a lower frame count.')
                frames.append(frame)
                if len(frames) == 1 or len(frames) % 10 == 0:
                    self._emit(job, 'INFO', 'frames', f'Captured {len(frames)}/{count} frames', port)
        except (RuntimeError, TimeoutError, ValueError) as error:
            self._emit(job, 'FAIL', 'frames', str(error), port)
        self._emit(job, 'PASS' if len(frames) == count else 'FAIL', 'frames', f'{len(frames)}/{count} new frames', port)
        return frames

    def _run_live(self, job, cfg, save):
        ports = [port for port in (job['port'], job['second_port']) if port is not None]
        status = self.hub.status()
        streams = {stream['port']: stream for stream in status['streams']}
        if len(ports) == 1:
            samples = [self._collect(job, ports[0], streams.get(ports[0]))]
        else:
            with ThreadPoolExecutor(max_workers=2) as pool:
                tasks = [pool.submit(self._collect, job, port, streams.get(port)) for port in ports]
                samples = [task.result() for task in tasks]
        for port, frames in zip(ports, samples):
            if self.closed.is_set():
                raise RuntimeError('Service stopped before the test finished')
            if frames and save:
                name = f'{job["started_at"][:19].replace(":", "")}-{job["id"][:12]}-{job["test"]}-{port}.npz'
                self._emit(job, 'INFO', 'save', f'Compressing {len(frames)} captured frames', port)
                try:
                    save_capture(self.capture_dir / name, frames)
                    with self.lock:
                        job['captures'].append(name)
                    self._emit(job, 'PASS', 'save', f'Saved {len(frames)} frames to {name}', port)
                except OSError as error:
                    self._emit(job, 'WARN', 'save', str(error), port)
            self._analyse(job, port, frames, cfg)

    def _analyse(self, job, port, frames, cfg):
        result = {'port': port, 'frames': len(frames), 'has_preview': False, 'detection': None}
        if frames:
            self._emit(job, 'INFO', 'analysis', f'Checking {len(frames)} frames', port)
            preferred_frame = frames[0]

            def emit(level, check, message):
                self._emit(job, level, check, message, port)

            def on_detection(index, detection):
                nonlocal preferred_frame
                if result['detection'] is None:
                    preferred_frame = frames[index]
                    result['detection'] = detection_record(detection)

            clouds = [(frame['arrays']['xyz'], frame['arrays'].get('confidence')) for frame in frames]
            if checker.check_frame_quality(clouds, emit=emit):
                checker.check_table_and_brick(
                    clouds, cfg, emit=emit, on_detection=on_detection, expect_empty=(job['test'] == 'empty'),
                )
            try:
                result['has_preview'] = self._save_preview(job['id'], port, preferred_frame, result['detection'])
            except (OSError, ValueError, TypeError, RuntimeError) as error:
                self._emit(job, 'WARN', 'preview', f'Unable to render captured frame: {error}', port)
        with self.lock:
            job['results'].append(result)

    def _save_preview(self, job_id, port, frame, detection):
        arrays = dict(frame['arrays'])
        xyz = arrays['xyz']
        if xyz.ndim != 3 or min(xyz.shape[:2]) < 2:
            return False
        shape = xyz.shape[:2]
        if 'confidence' not in arrays:
            arrays['confidence'] = np.zeros(shape, dtype=np.uint8)
        if 'distance' not in arrays:
            arrays['distance'] = np.linalg.norm(xyz.astype(np.float32, copy=False), axis=-1)
        amplitude_available = 'amplitude' in arrays
        if not amplitude_available:
            arrays['amplitude'] = np.zeros(shape, dtype=np.uint8)
        preview = self.frame_previewer(port, {**frame, 'arrays': arrays})
        if not amplitude_available:
            preview['amplitude_image'] = None
        preview['detection'] = detection
        save_json(self._preview_path(job_id, port), preview)
        return True
