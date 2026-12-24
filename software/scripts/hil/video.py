"""Record the rig camera that sees the devices under test.

A missing camera, busy device or encoder failure is written to the manifest
and never changes a hardware result. Camera identity and per-device
crop/rotation presets live in the host-only C:\\rad-hil\\cameras.json, next to
fixture.json; PR artifacts never choose a camera or a command.

Two ways to record, chosen by the product's preset:

- `views` alone: one camera for the whole run, each device view cropped and
  rotated from it, as recorded.
- `main` (and optionally `controller`): one picture for the whole run, the
  OSSM's rail, with the run's test data written beside it (overlay.py) and a
  photograph of the controller taken whenever the run asks for one. The rig's
  cameras share one USB 2.0 hub and only one can stream, so the picture pauses
  for the few seconds a photograph takes; the run asks only while the
  carriage rests. Waits (flashing, the idle soak) play faster in the result.

The controller's screen is the one thing a picture decides: where
`controller` names the screen, a run in which nothing ever appeared on it
fails. A rig whose screen is out of order waives that with `"required":
false`; the finding is then reported and the run's result stands.
"""
from __future__ import annotations

from datetime import datetime, timezone
import json
from pathlib import Path
import subprocess
import threading
import time
import urllib.request

import overlay
from public import public, public_error

ROTATIONS = {0: '', 90: ',transpose=1', 180: ',hflip,vflip', 270: ',transpose=2'}
CAMERA_SERVICE = 'http://127.0.0.1:8765'
MAX_SECONDS = 1800
HEIGHT = 540
FONT = 'C\\:/Windows/Fonts/consola.ttf'


def utc():
    return datetime.now(timezone.utc).isoformat(timespec='milliseconds')


def box(value, name='crop'):
    x, y, w, h = (float(v) for v in value)
    if not (0 <= x < 1 and 0 <= y < 1 and 0 < w <= 1 - x + 1e-9 and 0 < h <= 1 - y + 1e-9):
        raise ValueError(f'{name} must be a normalized [x, y, width, height] inside the frame')
    return x, y, w, h


def crop_filter(view):
    """Crop and rotate a camera frame to a view, at the camera's own resolution."""
    x, y, w, h = box(view.get('crop', (0, 0, 1, 1)))
    rotate = int(view.get('rotate', 0))
    if rotate not in ROTATIONS:
        raise ValueError('rotate must be 0, 90, 180 or 270')
    return f'crop=trunc(iw*{w}/2)*2:trunc(ih*{h}/2)*2:trunc(iw*{x}):trunc(ih*{y}){ROTATIONS[rotate]}'


def view_filter(view, clock=True):
    text = (f",drawtext=fontfile='{FONT}':text='%{{pts\\:hms}}':x=8:y=8:fontsize=26"
            ':fontcolor=white:box=1:boxcolor=black@0.6:boxborderw=6') if clock and Path('C:/Windows/Fonts/consola.ttf').exists() else ''
    return f'{crop_filter(view)},scale=-2:{HEIGHT}{text}'


def fit_filter(size, colour=overlay.BACKGROUND):
    """Scale into a box of `size`, keeping the shape, and fill the rest."""
    width, height = size
    return (f'scale={width}:{height}:force_original_aspect_ratio=decrease,'
            f'pad={width}:{height}:(ow-iw)/2:(oh-ih)/2:color={colour},setsar=1')


# The controller's screen is judged in blocks, so dust and single hot pixels
# do not count: each block is the mean of its pixels, on a grid of this size.
SCREEN_GRID = (12, 8)
# A block is lit when it is this much brighter than the screen's median block,
# and two photographs differ in a block when it changed by this much once each
# is taken relative to its own median (the camera's exposure drifts).
LIT_LEVEL = 24
CHANGE_LEVEL = 14
MIN_BLOCKS = 3


def screen_blocks(gray, width, height, grid=SCREEN_GRID):
    """Mean brightness of each block of a gray image given as bytes, row by row."""
    columns, rows = grid
    if width < columns or height < rows or len(gray) < width * height:
        return None
    blocks = []
    for row in range(rows):
        top, bottom = row * height // rows, (row + 1) * height // rows
        for column in range(columns):
            left, right = column * width // columns, (column + 1) * width // columns
            total = sum(sum(gray[y * width + left:y * width + right]) for y in range(top, bottom))
            blocks.append(total / ((bottom - top) * (right - left)))
    return blocks


def _median(values):
    ordered = sorted(values)
    return ordered[len(ordered) // 2]


def screen_lit(blocks):
    """How many blocks stand out from the screen's own background."""
    middle = _median(blocks)
    return sum(value - middle > LIT_LEVEL for value in blocks)


def screen_changed(first, second):
    """How many blocks differ between two photographs of the screen."""
    a, b = _median(first), _median(second)
    return sum(abs((x - a) - (y - b)) > CHANGE_LEVEL for x, y in zip(first, second))


def screen_verdict(photographs):
    """Did anything ever appear on the screen? photographs: [dict(key, blocks)].

    A screen that works shows a different page in every mode, so something
    must stand out in a photograph and the photographs of two different pages
    must differ. A dark screen, or a reflection that never changes, is nothing.
    Returns dict(shows, seen, lit, changed); shows is None when fewer than two
    pages were photographed.
    """
    judged = [p for p in photographs if p.get('blocks')]
    pages = {p['key'] for p in judged}
    lit = max((screen_lit(p['blocks']) for p in judged), default=0)
    changed = max((screen_changed(a['blocks'], b['blocks']) for index, a in enumerate(judged)
                   for b in judged[index + 1:] if a['key'] != b['key']), default=0)
    shows = None if len(pages) < 2 else lit >= MIN_BLOCKS and changed >= MIN_BLOCKS
    return dict(shows=shows, seen=len(judged), lit=lit, changed=changed)


def camera_service_up():
    try:
        with urllib.request.urlopen(CAMERA_SERVICE + '/api/status', timeout=2) as response:
            return response.status == 200
    except OSError:
        return False


SWITCH_TIMEOUT_S = 12.0
# A camera's exposure settles over its first frames.
EXPOSURE_S = 1.2
FIRST_FRAME_S = 20.0
COMPOSE_TIMEOUT_S = 420
# The finished video shows the run's result for at least this long.
RESULT_S = 4.0
SCREEN_PIXELS = (96, 64)


class Frames:
    """The newest JPEG frame of one rig camera at a time.

    Reads the bench camera service when it owns the cameras, else DirectShow
    through ffmpeg. A stream that ends (the service restarted, another camera
    was selected) is opened again, so a hiccup costs frames and not the video.
    """

    def __init__(self, ffmpeg, cameras):
        self.ffmpeg, self.cameras = ffmpeg, cameras
        self.wanted = None
        self.source = None
        self.latest = None
        self.lock = threading.Lock()
        self._stop = threading.Event()
        self._thread = None

    def start(self, camera):
        self.wanted = str(camera)
        self._thread = threading.Thread(target=self._run, name='rig-camera', daemon=True)
        self._thread.start()

    def select(self, camera):
        self.wanted = str(camera)

    def close(self):
        self._stop.set()
        if self._thread:
            self._thread.join(timeout=20)

    def frame(self, camera, newer_than=0.0):
        """(time, JPEG) of the newest frame of `camera` taken after `newer_than`, or None."""
        with self.lock:
            latest = self.latest
        if latest and latest[0] == str(camera) and latest[1] > newer_than:
            return latest[1], latest[2]
        return None

    def wait(self, camera, newer_than, timeout):
        deadline = time.monotonic() + timeout
        while True:
            found = self.frame(camera, newer_than)
            if found or time.monotonic() >= deadline or self._stop.is_set():
                return found
            time.sleep(0.05)

    def _run(self):
        while not self._stop.is_set():
            camera = self.wanted
            stream = None
            try:
                service = camera_service_up()
                self.source = 'camera-service' if service else 'dshow'
                stream = self._service(camera) if service else self._dshow(camera)
                for frame in stream:
                    if self._stop.is_set() or self.wanted != camera:
                        break
                    with self.lock:
                        self.latest = (camera, time.monotonic(), frame)
            except (OSError, ValueError, KeyError, subprocess.SubprocessError):
                pass
            finally:
                if stream is not None:
                    stream.close()
            self._stop.wait(0.3)

    @staticmethod
    def _service(camera):
        with urllib.request.urlopen(f'{CAMERA_SERVICE}/camera/{camera}', timeout=10) as response:
            response.read()
        with urllib.request.urlopen(f'{CAMERA_SERVICE}/stream/{camera}.mjpg', timeout=15) as stream:
            while True:
                line = stream.readline(1024)
                if not line:
                    return
                if line[:15].lower() != b'content-length:':
                    continue
                length = int(line[15:])
                if not 0 < length <= 8_000_000:
                    return
                stream.readline(1024)
                frame = stream.read(length)
                if len(frame) != length:
                    return
                yield frame

    def _dshow(self, camera):
        device = self.cameras[camera]['device']
        process = subprocess.Popen(
            [self.ffmpeg, '-hide_banner', '-loglevel', 'error', '-nostdin', '-f', 'dshow', '-rtbufsize', '32M',
             '-video_size', '1280x720', '-framerate', '15', '-vcodec', 'mjpeg', '-i', 'video=' + device,
             '-an', '-c:v', 'copy', '-f', 'image2pipe', '-flush_packets', '1', 'pipe:1'],
            stdout=subprocess.PIPE, stderr=subprocess.DEVNULL)
        try:
            pending = bytearray()
            while True:
                chunk = process.stdout.read1(65536)
                if not chunk:
                    return
                pending.extend(chunk)
                while True:
                    start = pending.find(b'\xff\xd8')
                    end = pending.find(b'\xff\xd9', start + 2) if start >= 0 else -1
                    if start < 0 or end < 0:
                        break
                    frame = bytes(pending[start:end + 2])
                    del pending[:end + 2]
                    yield frame
                if len(pending) > 8_000_000:
                    return
        finally:
            process.kill()
            process.wait(timeout=10)
            process.stdout.close()


class Recorder:
    """The run's video: one camera with a view per device, or the rail with test data beside it."""

    def __init__(self, config_path, product, variants, output):
        self.directory = Path(output) / 'video'
        self.manifest = dict(schema=1, product=product, camera=None, source=None, started_at=None,
                             stopped_at=None, views=[], context=[], events=[], error=None)
        self.process = None
        self.started = None
        self.lock = threading.Lock()
        self.views, self.context = {}, []
        self.variants = list(variants)
        # Set by the run: its step log (runlog.RunLog) and a line naming it, for the overlay.
        self.steps = None
        self.title = ''
        self.main = self.controller_view = self.frames = None
        self.photographs = []
        self._look = threading.Lock()
        self._halt = threading.Event()
        self._pump_thread = None
        self._written = 0
        try:
            config = json.loads(Path(config_path).read_text(encoding='utf-8-sig'))
            if config.get('schema') != 1:
                raise ValueError('unsupported camera configuration schema')
            self.ffmpeg = config['ffmpeg']
            self.cameras = config['cameras']
            preset = config['products'][product]
            self.camera = str(preset['camera'])
            self.views = {variant: preset['views'][variant] for variant in variants
                          if variant in preset.get('views', {})}
            self.context = preset.get('context', [])
            for view in [*self.views.values(), *self.context]:
                view_filter(view)
            if not Path(self.ffmpeg).is_file() or self.camera not in self.cameras:
                raise ValueError('ffmpeg or the product camera is not installed')
            if isinstance(preset.get('main'), dict) and self.variants:
                main = preset['main']
                crop_filter(main)
                if str(main['camera']) not in self.cameras:
                    raise ValueError('the main camera is not installed')
                controller = preset.get('controller')
                if isinstance(controller, dict):
                    crop_filter(controller)
                    if 'screen' in controller:
                        box(controller['screen'], 'screen')
                    if str(controller['camera']) not in self.cameras:
                        raise ValueError('the controller camera is not installed')
                    self.controller_view = controller
                self.main = main
        except (OSError, ValueError, KeyError, TypeError) as error:
            self.views, self.context, self.main, self.controller_view = {}, [], None, None
            self.manifest['error'] = f'camera configuration unavailable: {public_error(error)}'

    def event(self, variant, name):
        if self.started is not None:
            with self.lock:
                self.manifest['events'].append(
                    dict(t=round(time.monotonic() - self.started, 1), variant=variant, event=name))

    def _input(self, camera):
        """Prefer the bench camera service when it owns the cameras; else read DirectShow directly."""
        if camera_service_up():
            with urllib.request.urlopen(f'{CAMERA_SERVICE}/camera/{camera}', timeout=10) as response:
                response.read()
            deadline = time.monotonic() + 15
            while time.monotonic() < deadline:
                with urllib.request.urlopen(CAMERA_SERVICE + '/api/status', timeout=2) as response:
                    status = json.load(response)
                if any(str(c['id']) == camera and c.get('live') for c in status.get('cameras', [])):
                    break
                time.sleep(0.5)
            return 'camera-service', ['-f', 'mpjpeg', '-use_wallclock_as_timestamps', '1',
                                      '-i', f'{CAMERA_SERVICE}/stream/{camera}.mjpg']
        device = self.cameras[camera]['device']
        return 'dshow', ['-f', 'dshow', '-rtbufsize', '64M', '-video_size', '1280x720', '-framerate', '15',
                         '-vcodec', 'mjpeg', '-i', 'video=' + device]

    def _still(self, frame, filters, target, raw=False):
        """Run one JPEG frame through ffmpeg: to a JPEG file, or to gray bytes when raw."""
        output = (['-f', 'rawvideo', '-pix_fmt', 'gray', '-'] if raw else ['-q:v', '3', '-update', '1', '-y', str(target)])
        result = subprocess.run([self.ffmpeg, '-hide_banner', '-loglevel', 'error', '-f', 'image2pipe', '-c:v', 'mjpeg',
                                 '-i', '-', '-vf', filters, '-frames:v', '1', *output],
                                input=frame, timeout=30, check=True, stdout=subprocess.PIPE if raw else subprocess.DEVNULL,
                                stderr=subprocess.DEVNULL)
        return result.stdout if raw else None

    def snapshot(self, when):
        for index, item in enumerate(self.context):
            name = f"{item.get('name', f'context-{index}')}-{when}.jpg"
            try:
                if self.main is not None:
                    # The rail picture is already streaming; a still from another camera would interrupt it.
                    found = self.frames and self.frames.frame(str(item['camera']))
                    if not found:
                        continue
                    self._still(found[1], view_filter(item, clock=False), self.directory / name)
                else:
                    _, source = self._input(str(item['camera']))
                    subprocess.run([self.ffmpeg, '-hide_banner', '-loglevel', 'error', '-nostdin', *source,
                                    '-vf', view_filter(item, clock=False), '-frames:v', '1', '-update', '1', '-y',
                                    str(self.directory / name)], timeout=30, check=True,
                                   stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
                self.manifest['context'].append(dict(label=f"{item.get('label', name)} ({when})", file=name))
            except (OSError, subprocess.SubprocessError, KeyError) as error:
                self.manifest['error'] = f'{name}: {public_error(error)}'

    def start(self):
        if self.main is not None:
            return self._start_rail()
        if not self.views:
            return
        try:
            self.directory.mkdir(parents=True, exist_ok=True)
            self.snapshot('before')
            source, arguments = self._input(self.camera)
            names = list(self.views)
            graph = f"[0:v]fps=10,split={len(names)}" + ''.join(f'[s{i}]' for i in range(len(names)))
            graph += ''.join(f";[s{i}]{view_filter(self.views[v])}[o{i}]" for i, v in enumerate(names))
            command = [self.ffmpeg, '-hide_banner', '-loglevel', 'error', *arguments, '-t', str(MAX_SECONDS),
                       '-filter_complex', graph]
            for i, variant in enumerate(names):
                command += ['-map', f'[o{i}]', '-c:v', 'libx264', '-preset', 'veryfast', '-crf', '26',
                            '-pix_fmt', 'yuv420p', '-g', '50', '-y', str(self.directory / f'{variant}.mkv')]
            with (self.directory / 'ffmpeg.log').open('wb') as log:
                self.process = subprocess.Popen(command, stdin=subprocess.PIPE, stdout=subprocess.DEVNULL,
                                                stderr=log)
            time.sleep(3)
            if self.process.poll() is not None:
                raise RuntimeError(f'camera {self.camera} did not start (see video/ffmpeg.log)')
            self.started = time.monotonic()
            self.manifest.update(camera=dict(id=self.camera), source=source, started_at=utc())
        except (OSError, RuntimeError, subprocess.SubprocessError, KeyError) as error:
            self.manifest['error'] = f'recording did not start: {public_error(error)}'
            self.process = None

    # The rail with test data beside it.
    def _start_rail(self):
        camera = str(self.main['camera'])
        try:
            self.directory.mkdir(parents=True, exist_ok=True)
            self.frames = Frames(self.ffmpeg, self.cameras)
            self.frames.start(camera)
            first = self.frames.wait(camera, 0.0, FIRST_FRAME_S)
            if not first:
                raise RuntimeError(f'camera {camera} did not start')
            command = [self.ffmpeg, '-hide_banner', '-loglevel', 'error', '-f', 'image2pipe', '-framerate',
                       str(overlay.FPS), '-c:v', 'mjpeg', '-i', '-', '-vf',
                       f'{crop_filter(self.main)},{fit_filter(overlay.MAIN)}', '-c:v', 'libx264', '-preset',
                       'veryfast', '-crf', '22', '-pix_fmt', 'yuv420p', '-g', '50', '-y',
                       str(self.directory / 'rail.mkv')]
            with (self.directory / 'ffmpeg.log').open('wb') as log:
                self.process = subprocess.Popen(command, stdin=subprocess.PIPE, stdout=subprocess.DEVNULL,
                                                stderr=log)
            self.started = time.monotonic()
            self._pump_thread = threading.Thread(target=self._pump, args=(first[1],), name='rig-video',
                                                 daemon=True)
            self._pump_thread.start()
            self.manifest.update(camera=dict(id=camera), source=self.frames.source, started_at=utc(), layout='rail')
            self.snapshot('before')
            self.controller('before', 'before the run')
        except (OSError, RuntimeError, subprocess.SubprocessError, KeyError) as error:
            self.manifest['error'] = f'recording did not start: {public_error(error)}'
            self._halt.set()
            if self.frames:
                self.frames.close()
            if self.process:
                self.process.kill()
            self.process = self.started = None

    def _pump(self, frame):
        """Give the encoder the newest rail frame ten times a second: frame k is k/10 s into the run.

        The same frame goes again while the camera is away for a photograph or
        has nothing new, so the video's time is the run's time whatever the
        camera delivers.
        """
        camera = str(self.main['camera'])
        seen = 0.0
        while not self._halt.is_set() and self._written < MAX_SECONDS * overlay.FPS:
            delay = self.started + self._written / overlay.FPS - time.monotonic()
            if delay > 0 and self._halt.wait(delay):
                break
            newer = self.frames.frame(camera, seen)
            if newer:
                seen, frame = newer
            try:
                self.process.stdin.write(frame)
            except (OSError, ValueError):
                self.manifest['error'] = 'the video encoder stopped during the run'
                break
            self._written += 1

    def controller(self, key, label):
        """Photograph the controller for the video while the carriage rests. Never raises.

        The hub carries one camera stream, so the rail picture pauses until the
        rail camera is back. Returns True when a photograph was taken.
        """
        view = self.controller_view
        if view is None or self.started is None or self.frames is None:
            return False
        main, camera = str(self.main['camera']), str(view['camera'])
        with self._look:
            taken = None
            try:
                asked = time.monotonic()
                if camera != main:
                    self.frames.select(camera)
                taken = self.frames.wait(camera, asked, SWITCH_TIMEOUT_S)
                if taken and camera != main:
                    taken = self.frames.wait(camera, taken[0] + EXPOSURE_S, EXPOSURE_S + 3) or taken
            finally:
                if camera != main:
                    self.frames.select(main)
                    self.frames.wait(main, time.monotonic(), SWITCH_TIMEOUT_S)
            if not taken:
                self.event('camera', f'the controller could not be photographed at {label}')
                return False
            name = f'controller-{len(self.photographs):02d}.jpg'
            record = dict(t=round(taken[0] - self.started, 1), key=str(key), label=str(label), file=name, blocks=None)
            try:
                self._still(taken[1], crop_filter(view), self.directory / name)
                if 'screen' in view:
                    width, height = SCREEN_PIXELS
                    gray = self._still(taken[1], f"{crop_filter(dict(crop=view['screen']))},"
                                       f'scale={width}:{height},format=gray', None, raw=True)
                    blocks = screen_blocks(gray, width, height)
                    record['blocks'] = blocks and [round(value, 1) for value in blocks]
            except (OSError, subprocess.SubprocessError, ValueError) as error:
                self.manifest['error'] = f'{name}: {public_error(error)}'
                return False
            self.photographs.append(record)
            self.event('camera', f'controller photographed: {label}')
            return True

    def controller_result(self):
        """(status, detail) for the run's step log, or None when no controller screen is watched.

        failed when nothing ever appeared on the screen, unless the rig waives the check.
        """
        view = self.controller_view
        if view is None or 'screen' not in view or self.started is None:
            return None
        verdict = screen_verdict(self.photographs)
        pages = len({p['key'] for p in self.photographs if p.get('blocks')})
        if verdict['shows'] is None:
            return 'warning', f"not judged: the controller was photographed on {pages} page(s), two are needed"
        if verdict['shows']:
            return 'passed', f"the screen showed its pages in {verdict['seen']} photographs"
        required = view.get('required') is not False
        return ('failed' if required else 'warning',
                f"nothing appeared on the controller screen in {verdict['seen']} photographs of {pages} pages"
                + ('' if required else ' (reported only: this rig waives the check while its screen is out of order)'))

    def _compose(self, duration, final):
        """Write the finished video: the rail, the controller photographs and the test data."""
        snapshot = (self.steps.snapshot() if self.steps is not None
                    else dict(steps=[], samples=[], positions=[], rail_mm=None))
        verdict = screen_verdict(self.photographs) if (self.controller_view or {}).get('screen') else None
        stills = []
        for photograph in self.photographs:
            shows = None
            if verdict is not None and verdict['shows'] is not None and photograph.get('blocks'):
                shows = bool(verdict['shows'] and screen_lit(photograph['blocks']) >= MIN_BLOCKS)
                if not verdict['shows']:
                    shows = False
            stills.append(dict(t=photograph['t'], label=photograph['label'], shows=shows))
        text, parts, warp = overlay.build(snapshot, stills, duration, self.title)
        (self.directory / 'overlay.ass').write_text(text, encoding='utf-8')
        fps, (width, height) = overlay.FPS, overlay.CANVAS
        graph = []
        if len(parts) > 1:
            graph.append(f'[0:v]split={len(parts)}' + ''.join(f'[s{i}]' for i in range(len(parts))))
        for i, (start, end, speed) in enumerate(parts):
            source = f'[s{i}]' if len(parts) > 1 else '[0:v]'
            graph.append(f'{source}trim=start={start}:end={end},setpts=(PTS-STARTPTS)/{speed}[p{i}]')
        graph.append(''.join(f'[p{i}]' for i in range(len(parts))) + f'concat=n={len(parts)}:v=1:a=0,fps={fps}[rail]')
        graph.append(f'color=c={overlay.BACKGROUND}:s={width}x{height}:r={fps}:d={warp.total:.2f}[bg]')
        graph.append('[bg][rail]overlay=0:0[a]')
        inputs = ['-i', 'rail.mkv']
        last = 'a'
        if self.photographs:
            # Each photograph stays until the next one, in the finished video's time.
            lines = ['ffconcat version 1.0']
            times = [warp.out(p['t']) for p in self.photographs] + [warp.total]
            for photograph, start, end in zip(self.photographs, times, times[1:]):
                lines += [f"file '{photograph['file']}'", f'duration {max(end - start, 0.1):.2f}']
            lines.append(f"file '{self.photographs[-1]['file']}'")
            (self.directory / 'stills.txt').write_text('\n'.join(lines) + '\n', encoding='utf-8')
            inputs += ['-f', 'concat', '-safe', '0', '-i', 'stills.txt']
            graph.append(f'[1:v]fps={fps},{fit_filter(overlay.INSET, overlay.PANEL)},'
                         f'setpts=PTS+{times[0]:.2f}/TB[inset]')
            graph.append(f"[a][inset]overlay={overlay.MAIN[0]}:0:eof_action=repeat:enable='gte(t,{times[0]:.2f})'[b]")
            last = 'b'
        graph.append(f'[{last}]ass=overlay.ass[v]')
        with (self.directory / 'compose.log').open('wb') as log:
            subprocess.run([self.ffmpeg, '-hide_banner', '-loglevel', 'error', '-nostdin', *inputs, '-filter_complex',
                            ';'.join(graph), '-map', '[v]', '-t', f'{warp.total:.2f}', '-c:v', 'libx264', '-preset',
                            'veryfast', '-crf', '24', '-pix_fmt', 'yuv420p', '-g', '50', '-movflags', '+faststart',
                            '-y', final.name],
                           cwd=self.directory, timeout=COMPOSE_TIMEOUT_S, check=True, stdout=subprocess.DEVNULL, stderr=log)
        if not final.stat().st_size:
            raise RuntimeError('the composed video is empty')
        for event in self.manifest['events']:
            event['video'] = round(warp.out(event['t']), 1)
        self.manifest.update(duration=round(duration, 1), video_seconds=round(warp.total, 1),
                             segments=[dict(start=a, end=b, speed=speed) for a, b, speed in parts])

    def _stop_rail(self):
        # Leave the run's result on screen for a moment before the picture ends.
        verdict = self.steps.snapshot().get('verdict') if self.steps is not None else None
        if verdict and not self._halt.is_set():
            self._halt.wait(max(0.0, min(RESULT_S, verdict['at'] + RESULT_S - (time.monotonic() - self.started))))
        self._halt.set()
        if self._pump_thread:
            self._pump_thread.join(timeout=15)
        self.snapshot('after')
        if self.frames:
            self.frames.close()
        try:
            self.process.stdin.close()
            self.process.wait(timeout=60)
        except (OSError, subprocess.TimeoutExpired):
            self.process.kill()
            self.process.wait(timeout=10)
        self.manifest['stopped_at'] = utc()
        variant = self.variants[0]
        final, recorded = self.directory / f'{variant}.mp4', self.directory / 'rail.mkv'
        label = self.main.get('label', 'rail')
        try:
            self._compose(self._written / overlay.FPS, final)
            label += ' with test data'
        except (OSError, RuntimeError, ValueError, subprocess.SubprocessError) as error:
            # The plain recording is still evidence.
            self.manifest['error'] = f'the video could not be composed ({type(error).__name__}); the plain recording is kept'
            subprocess.run([self.ffmpeg, '-hide_banner', '-loglevel', 'error', '-nostdin', '-i', str(recorded),
                            '-c', 'copy', '-movflags', '+faststart', '-y', str(final)], timeout=120,
                           stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        if final.is_file() and final.stat().st_size:
            recorded.unlink(missing_ok=True)
            self.manifest['views'].append(dict(variant=variant, label=label, file=final.name,
                                               crop=self.main.get('crop'), rotate=self.main.get('rotate', 0)))
        else:
            self.manifest['error'] = 'the recording could not be finalized'
        verdict = screen_verdict(self.photographs) if (self.controller_view or {}).get('screen') else None
        self.manifest['controller'] = dict(
            label=(self.controller_view or {}).get('label', 'controller'),
            required=(self.controller_view or {}).get('required') is not False, verdict=verdict,
            photographs=[dict(t=p['t'], key=p['key'], label=p['label'], file=p['file'],
                              lit=screen_lit(p['blocks']) if p.get('blocks') else None, blocks=p.get('blocks'))
                         for p in self.photographs]) if self.controller_view else None

    def _publish_encoder_log(self):
        """ffmpeg names a camera it cannot open by its device path; the evidence names it by its number."""
        path = self.directory / 'ffmpeg.log'
        try:
            text = path.read_text(encoding='utf-8', errors='replace')
            for number, camera in self.cameras.items():
                for value in camera.values():
                    if isinstance(value, str) and len(value) > 3:
                        text = text.replace(value, f'camera {number}')
            path.write_text(public(text), encoding='utf-8')
        except (OSError, AttributeError):
            pass  # nothing was recorded, or the file is still held: evidence never decides a run

    def stop(self):
        try:
            if self.main is not None:
                if self.process:
                    self._stop_rail()
            elif self.process:
                try:
                    self.process.stdin.write(b'q')
                    self.process.stdin.close()
                    self.process.wait(timeout=30)
                except (OSError, subprocess.TimeoutExpired):
                    self.process.kill()
                    self.process.wait(timeout=10)
                self.manifest['stopped_at'] = utc()
                for variant, view in self.views.items():
                    recorded = self.directory / f'{variant}.mkv'
                    final = self.directory / f'{variant}.mp4'
                    result = subprocess.run([self.ffmpeg, '-hide_banner', '-loglevel', 'error', '-nostdin', '-i',
                                             str(recorded), '-c', 'copy', '-movflags', '+faststart', '-y', str(final)],
                                            timeout=120, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
                    if result.returncode == 0 and final.stat().st_size:
                        recorded.unlink()
                        self.manifest['views'].append(dict(variant=variant, label=view.get('label', variant),
                                                           file=final.name, crop=view.get('crop'),
                                                           rotate=view.get('rotate', 0)))
                    else:
                        self.manifest['error'] = f'{variant} recording could not be finalized'
            if self.views and self.main is None:
                self.snapshot('after')
        except (OSError, subprocess.SubprocessError) as error:
            self.manifest['error'] = f'recording did not finish: {public_error(error)}'
        finally:
            if self.views or self.main is not None or self.manifest['error']:
                self.directory.mkdir(parents=True, exist_ok=True)
                self._publish_encoder_log()
                (self.directory / 'manifest.json').write_text(public(json.dumps(self.manifest, indent=2)) + '\n',
                                                              encoding='utf-8')
