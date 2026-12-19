"""The step log, the data written on the video and the controller-screen check."""
import json
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import time
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parent))
import overlay  # noqa: E402
from runlog import RunLog  # noqa: E402
import video  # noqa: E402
from video import Recorder, screen_blocks, screen_verdict  # noqa: E402

FFMPEG = shutil.which('ffmpeg')


class Clock:
    def __init__(self, start=100.0):
        self.now = start

    def __call__(self):
        return self.now


def log_at(start=100.0):
    clock = Clock(start)
    return RunLog(clock=clock, wall=lambda: 5000.0 + clock.now), clock


class RunLogTests(unittest.TestCase):
    def test_every_step_keeps_its_own_result_and_times(self):
        log, clock = log_at()
        with log.step('flash', 'Identity check and flash', pace='fast', detail='written and verified'):
            clock.now += 60
        log.begin('boot', 'Boot and homing')
        clock.now += 20
        log.end('boot', 'passed', 'ready 19 s after reset')
        with self.assertRaises(RuntimeError):
            with log.step('soak', 'Idle', settings=dict(speed=5)):
                clock.now += 5
                raise RuntimeError('Wi-Fi lost\nwhile idle')
        log.skip('link', 'Bluetooth link and main menu', 'not run: an earlier step failed')
        steps = log.result()
        self.assertEqual([(s['key'], s['status'], s['started'], s['ended']) for s in steps],
                         [('flash', 'passed', 0.0, 60.0), ('boot', 'passed', 60.0, 80.0),
                          ('soak', 'failed', 80.0, 85.0), ('link', 'skipped', 85.0, 85.0)])
        self.assertEqual(steps[0]['detail'], 'written and verified')
        self.assertEqual(steps[2]['detail'], 'Wi-Fi lost while idle')
        self.assertEqual((steps[0]['pace'], steps[1]['pace'], steps[3]['pace']), ('fast', 'real', 'check'))
        self.assertEqual(steps[2]['settings'], dict(speed=5))

    def test_a_closed_step_keeps_its_result_and_a_running_one_carries_the_failure(self):
        log, clock = log_at()
        log.begin('boot', 'Boot')
        log.end('boot', 'failed', 'no heartbeat')
        log.end('boot', 'passed', 'late')
        log.begin('boot', 'Boot again')
        log.begin('soak', 'Idle')
        self.assertEqual(log.running(), 'soak')
        log.fail_running('the guard stopped the motor')
        log.fail_running('something later')
        log.check('memory', 'Internal RAM', 'passed', 'fine')
        log.check('memory', 'Internal RAM', 'failed', 'twice')
        self.assertEqual([(s['key'], s['status'], s['detail']) for s in log.result()],
                         [('boot', 'failed', 'no heartbeat'), ('soak', 'failed', 'the guard stopped the motor'),
                          ('memory', 'passed', 'fine')])
        self.assertIsNone(log.running())
        with self.assertRaises(ValueError):
            log.end('soak', 'running')
        with self.assertRaises(ValueError):
            log.check('other', 'Other', 'done')

    def test_only_the_values_the_video_shows_are_kept(self):
        log, clock = log_at()
        log.note(ram_free=40000, wifi=True, device_id='AABBCC000001', ip='192.168.1.10', password='secret-value',
                 state=dict(nested='secret-value'))
        clock.now += 5
        log.note(ram_free=40000, wifi=True)       # nothing changed: no new sample
        clock.now += 5
        log.note(ram_free=39000, state='strokeEngine.idle ' + 'x' * 80)
        samples = log.snapshot()['samples']
        self.assertEqual([when for when, _ in samples], [0.0, 10.0])
        self.assertEqual(samples[0][1], dict(ram_free=40000, wifi=True))
        self.assertEqual(samples[1][1]['ram_free'], 39000)
        self.assertLessEqual(len(samples[1][1]['state']), 40)
        self.assertNotIn('secret-value', json.dumps(log.snapshot()))
        self.assertNotIn('AABBCC', json.dumps(log.snapshot()))

    def test_the_guard_trace_becomes_millimetres_from_the_home_stop(self):
        log, clock = log_at()
        stops, per_mm = [-156557, -8347], 819.2
        clock.now += 10
        wall = 5000.0 + clock.now
        log.rail([[wall - 1.0, -8347 - 8192], [wall - 0.5, -8347 - 16384], [wall, 'bad'], ['bad', 1]], stops, per_mm)
        # The guard repeats its last seconds in every status: only what is new is added.
        log.rail([[wall - 0.5, -8347 - 16384], [wall + 0.5, -8347 - 81920]], stops, per_mm)
        log.rail([[wall + 1.0, -90000]], [None, -8347], per_mm)
        snapshot = log.snapshot()
        self.assertEqual(snapshot['positions'], [(9.0, 10.0), (9.5, 20.0), (10.5, 100.0)])
        self.assertEqual(snapshot['rail_mm'], 180.9)

    def test_times_can_be_counted_from_the_first_frame_of_the_recording(self):
        log, clock = log_at()
        log.align(90.0)          # the recording started ten seconds before the log
        log.begin('flash', 'Flash')
        self.assertEqual(log.result()[0]['started'], 10.0)
        log.rail([[5000.0 + 95.0, -8347]], [-156557, -8347], 819.2)
        self.assertEqual(log.snapshot()['positions'], [(5.0, 0.0)])

    def test_the_first_result_of_the_run_stands(self):
        log, clock = log_at()
        self.assertIsNone(log.snapshot()['verdict'])
        clock.now += 7
        log.finish('failed', 'MQTT session lost while playing')
        log.finish('passed')
        self.assertEqual(log.snapshot()['verdict'], dict(at=7.0, status='failed',
                                                         detail='MQTT session lost while playing'))


def step(key, started, ended, status='passed', pace='real', title=None, detail='', settings=None):
    return dict(key=key, title=title or key, status=status, started=started, ended=ended, detail=detail, pace=pace,
                settings=settings)


class OverlayTests(unittest.TestCase):
    def test_waits_are_hurried_and_motion_is_not(self):
        steps = [step('flash', 0, 60, pace='fast'), step('boot', 60, 80), step('soak', 80, 260, pace='fast'),
                 step('link', 260, 266), step('open', 266, 268.5, pace='fast'), step('move', 268.5, 300),
                 step('recovery', 300, None, pace='fast')]
        parts = overlay.segments(steps, 340.04)
        self.assertEqual(parts, [(0.0, 60.0, 8.0), (60.0, 80.0, 1.0), (80.0, 260.0, 8.0), (260.0, 300.0, 1.0),
                                 (300.0, 340.0, 8.0)])
        warp = overlay.Warp(parts)
        self.assertAlmostEqual(warp.total, 7.5 + 20 + 22.5 + 40 + 5)
        self.assertAlmostEqual(warp.out(30), 3.75)
        self.assertAlmostEqual(warp.out(70), 17.5)
        self.assertAlmostEqual(warp.out(280), 70.0)
        self.assertAlmostEqual(warp.out(999), warp.total)
        for moment in (0, 30, 60, 75, 200, 280, 320):
            self.assertAlmostEqual(warp.source(warp.out(moment)), moment)
        self.assertEqual((warp.speed(1), warp.speed(10), warp.speed(warp.total)), (8.0, 1.0, 8.0))

    def test_fast_steps_that_touch_are_one_stretch_and_a_plain_run_is_one_part(self):
        steps = [step('a', 0, 30, pace='fast'), step('b', 30, 70, pace='fast'), step('c', 70, 90)]
        self.assertEqual(overlay.segments(steps, 90), [(0.0, 70.0, 8.0), (70.0, 90.0, 1.0)])
        self.assertEqual(overlay.segments([], 12.34), [(0.0, 12.3, 1.0)])
        self.assertEqual(overlay.segments([], 0), [])
        empty = overlay.Warp([])
        self.assertEqual((empty.total, empty.source(3), empty.speed(3), empty.out(3)), (0.0, 0.0, 1.0, 0.0))

    def snapshot(self, **changes):
        steps = [step('flash', 0, 60, pace='fast', title='Identity check and flash'),
                 step('boot', 60, 78, title='Boot and homing', detail='ready 19 s after reset; homed'),
                 step('stroke-simple', 80, 120, title='Stroke Engine: Simple Stroke',
                      settings=dict(pattern='Simple Stroke', depth=60, stroke=30, sensation=50, speed=5),
                      detail='49 mm of travel'),
                 step('streaming', 120, 140, status='failed', title='Streaming',
                      detail="the guard's encoder saw 2 mm of travel in Streaming; at least 20 mm is required"),
                 dict(step('stop', 140, 140, status='skipped', pace='check', title='Stop and return to the menu')),
                 dict(step('memory', 141, 141, pace='check', title='Internal RAM while a mode runs'))]
        samples = [(62.0, dict(ram_free=41000, ram_largest=28672, ram_min=17860, wifi=True, mqtt=True, ble=False,
                               internet=True, homed=True)),
                   (85.0, dict(ram_free=30000, ram_largest=20480, ram_min=17860, wifi=True, mqtt=True, ble=True,
                               homed=True, state='strokeEngine.idle', speed=5, stroke=30, depth=60, sensation=50,
                               position_mm=41.25))]
        positions = [(60 + i / 10, 8.6 + (i % 50)) for i in range(800)]
        snapshot = dict(now=150.0, steps=steps, samples=samples, positions=positions, rail_mm=180.9,
                        verdict=dict(at=141.0, status='failed', detail='Streaming did not move'))
        snapshot.update(changes)
        return snapshot

    def test_the_overlay_says_what_ran_what_was_sent_and_what_was_measured(self):
        stills = [dict(t=2.0, label='before the run', shows=False), dict(t=81.0, label='Stroke Engine', shows=False)]
        text, parts, warp = overlay.build(self.snapshot(), stills, 150.0, 'ossm 16mb · abcdef1234')
        self.assertTrue(text.startswith('[Script Info]'))
        events = [line for line in text.splitlines() if line.startswith('Dialogue: ')]
        self.assertGreater(len(events), 100)
        for line in events:
            # Layer, start, end, style and a positioned body: every event is well formed.
            self.assertRegex(line, r'^Dialogue: \d,\d:\d\d:\d\d\.\d\d,\d:\d\d:\d\d\.\d\d,T,,0,0,0,,\{\\pos\(\d+,\d+\)')
        for expected in ('STEP 1/4  Identity check and flash', 'STEP 3/4  Stroke Engine: Simple Stroke', 'RUNNING',
                         'PASSED', 'FAILED', 'Sent: pattern Simple Stroke · speed 5 % · stroke 30 % · depth 60 %',
                         'OSSM reports: strokeEngine.idle · speed 5 · stroke 30 · depth 60 · sensation 50',
                         'Internal RAM: free 29.3 KB · largest block 20.0 KB · lowest since boot 17.4 KB',
                         'Wi-Fi on · MQTT on · Bluetooth on', 'homed yes', 'mm from the home stop', '181 mm  far stop',
                         'Controller at T+01:21 · Stroke Engine', 'Screen: NOTHING SHOWN', 'ossm 16mb · abcdef1234',
                         'RESULT', 'Streaming did not move', 'T+00:00 ×8', 'T+01:10',
                         "saw 2 mm of travel in Streaming; at least 20 mm is required"):
            self.assertTrue(expected in text, expected)
        # The position the OSSM last reported is stale by the time a frame shows; the guard's is the one written.
        self.assertFalse('41.2 mm' in text)
        # The list of steps names every result, the skipped ones too.
        final = events[-1]
        for tag in ('PASS', 'FAIL', 'SKIP'):
            self.assertIn(tag, final)
        self.assertEqual(parts, [(0.0, 60.0, 8.0), (60.0, 150.0, 1.0)])
        self.assertAlmostEqual(warp.total, 97.5)

    def test_text_from_the_device_cannot_carry_drawing_commands(self):
        snapshot = self.snapshot()
        snapshot['steps'][1]['detail'] = 'ready {\\p1}m 0 0 l 9 9{\\p0}\\N line'
        snapshot['samples'][1][1]['state'] = '{\\fs200}big'
        text, _, _ = overlay.build(snapshot, [dict(t=1.0, label='{\\c&H0000FF&}x', shows=None)], 150.0, '{\\b1}title')
        for line in text.splitlines():
            if line.startswith('Dialogue: ') and ('ready' in line or 'big' in line or 'title' in line
                                                 or 'Controller:' in line):
                body = line.split(',,', 2)[-1]
                self.assertNotIn('{\\p1}m 0 0 l 9 9', body)
                self.assertNotIn('{\\fs200}', body)
                self.assertNotIn('{\\b1}', body)
                self.assertNotIn('{\\c&H0000FF&}x', body)

    def test_a_run_without_steps_or_a_guard_still_gets_an_overlay(self):
        text, parts, warp = overlay.build(dict(steps=[], samples=[], positions=[], rail_mm=None), [], 12.0)
        self.assertTrue('Preparing the run' in text)
        self.assertTrue('No controller photograph' in text)
        self.assertFalse('far stop' in text)
        self.assertEqual(parts, [(0.0, 12.0, 1.0)])

    def test_stamps(self):
        self.assertEqual(overlay.stamp(0), '0:00:00.00')
        self.assertEqual(overlay.stamp(3725.256), '1:02:05.26')
        self.assertEqual(overlay.clean('a  {b}\\N\nc', 6), 'a (b)…')


def blocks(base=20.0, lit=()):
    """A screen of 12 x 8 blocks: `base` everywhere, brighter where `lit` names (row, column)."""
    values = [float(base)] * (video.SCREEN_GRID[0] * video.SCREEN_GRID[1])
    for row, column in lit:
        values[row * video.SCREEN_GRID[0] + column] = base + 90
    return values


class ScreenTests(unittest.TestCase):
    MENU = [(1, c) for c in range(2, 9)] + [(4, c) for c in range(2, 6)]
    MODE = [(2, c) for c in range(1, 11)] + [(6, c) for c in range(3, 5)]

    def test_blocks_are_the_mean_of_their_pixels(self):
        width, height = 24, 16
        gray = bytearray(width * height)
        for y in range(2):
            for x in range(2):
                gray[y * width + x] = 200         # the first block, all of it
        result = screen_blocks(bytes(gray), width, height)
        self.assertEqual(len(result), 96)
        self.assertEqual(result[0], 200.0)
        self.assertEqual(sum(result[1:]), 0.0)
        self.assertIsNone(screen_blocks(b'', width, height))
        self.assertIsNone(screen_blocks(bytes(10), 4, 4))

    def test_a_dark_screen_shows_nothing(self):
        photographs = [dict(key=key, blocks=blocks(18 + index)) for index, key in
                       enumerate(('before', 'menu', 'strokeEngine', 'simplePenetration', 'streaming'))]
        verdict = screen_verdict(photographs)
        self.assertEqual((verdict['shows'], verdict['seen'], verdict['lit'], verdict['changed']), (False, 5, 0, 0))

    def test_a_screen_that_changes_with_the_page_shows_its_pages(self):
        photographs = [dict(key='menu', blocks=blocks(20, self.MENU)),
                       dict(key='strokeEngine', blocks=blocks(22, self.MODE))]
        verdict = screen_verdict(photographs)
        self.assertTrue(verdict['shows'])
        self.assertGreaterEqual(verdict['lit'], video.MIN_BLOCKS)
        self.assertGreaterEqual(verdict['changed'], video.MIN_BLOCKS)

    def test_a_reflection_that_never_changes_is_not_a_page(self):
        glare = [(0, 0), (0, 1), (1, 0), (1, 1)]
        photographs = [dict(key=key, blocks=blocks(base, glare))
                       for key, base in (('menu', 20), ('strokeEngine', 26), ('streaming', 17))]
        verdict = screen_verdict(photographs)
        self.assertFalse(verdict['shows'])
        self.assertGreaterEqual(verdict['lit'], video.MIN_BLOCKS)   # something is bright
        self.assertEqual(verdict['changed'], 0)                    # and it is the same on every page

    def test_the_room_getting_brighter_is_not_a_page(self):
        photographs = [dict(key='menu', blocks=blocks(15)), dict(key='strokeEngine', blocks=blocks(60))]
        self.assertFalse(screen_verdict(photographs)['shows'])

    def test_one_page_or_no_photograph_is_not_judged(self):
        self.assertIsNone(screen_verdict([])['shows'])
        self.assertIsNone(screen_verdict([dict(key='menu', blocks=blocks(20, self.MENU)),
                                          dict(key='menu', blocks=blocks(20, self.MODE))])['shows'])
        self.assertIsNone(screen_verdict([dict(key='menu', blocks=None), dict(key='x', blocks=None)])['shows'])


def jpeg(colour, size='320x180', box=None):
    """A JPEG frame of one colour, with a white box at (x, y, w, h) when given."""
    filters = f'color=c={colour}:s={size}'
    if box:
        filters += ',drawbox=x={}:y={}:w={}:h={}:color=white:t=fill'.format(*box)
    return subprocess.run([FFMPEG, '-hide_banner', '-loglevel', 'error', '-f', 'lavfi', '-i', filters, '-frames:v', '1',
                           '-f', 'image2pipe', '-c:v', 'mjpeg', '-'], check=True, stdout=subprocess.PIPE).stdout


class FakeFrames:
    """Stands in for the rig's cameras: one frame per camera, newer every time it is asked."""
    pages = {}
    page = 'dark'
    selected = []

    def __init__(self, ffmpeg, cameras):
        self.source = 'camera-service'
        self.wanted = None

    def start(self, camera):
        self.wanted = str(camera)

    def select(self, camera):
        self.wanted = str(camera)
        type(self).selected.append(str(camera))

    def close(self):
        pass

    def frame(self, camera, newer_than=0.0):
        if str(camera) != self.wanted:
            return None
        return time.monotonic(), (self.pages['rail'] if str(camera) == '2' else self.pages[self.page])

    def wait(self, camera, newer_than, timeout):
        return self.frame(camera, newer_than)


@unittest.skipUnless(FFMPEG, 'ffmpeg is not installed')
class RailRecorderTests(unittest.TestCase):
    """The rail recording, end to end with a real ffmpeg and stand-in cameras."""
    # The controller view is the right half of the frame; its screen the top-left of that.
    CONTROLLER = dict(camera='4', crop=[0.5, 0, 0.5, 1], rotate=0, screen=[0.5, 0, 0.25, 0.5], label='OSSM remote')

    @classmethod
    def setUpClass(cls):
        FakeFrames.pages = dict(rail=jpeg('gray'), dark=jpeg('black'),
                                menu=jpeg('black', box=(170, 10, 60, 20)),
                                mode=jpeg('black', box=(180, 50, 50, 30)))

    def record(self, root, controller=None, pages=('menu', 'mode'), fail=None):
        config = dict(schema=1, ffmpeg=FFMPEG, cameras={'2': dict(device='rail'), '4': dict(device='bench')},
                      products=dict(ossm=dict(camera='4', views={'16mb': dict(crop=[0, 0, 1, 1])},
                                              main=dict(camera='2', label='OSSM rail'))))
        if controller:
            config['products']['ossm']['controller'] = controller
        (root / 'cameras.json').write_text(json.dumps(config))
        FakeFrames.selected, FakeFrames.page = [], pages[0]
        with patch.object(video, 'Frames', FakeFrames), patch.object(video, 'EXPOSURE_S', 0.0), \
             patch.object(video, 'RESULT_S', 0.3):
            recorder = Recorder(root / 'cameras.json', 'ossm', ['16mb'], root)
            self.assertIsNone(recorder.manifest['error'])
            recorder.start()
            log = RunLog()
            log.align(recorder.started)
            recorder.steps, recorder.title = log, 'ossm 16mb · abcdef1234'
            recorder.event('16mb', 'flashing')
            with log.step('boot', 'Boot and homing'):
                time.sleep(0.4)
                log.note(ram_free=40000, ram_largest=28000, ram_min=17000, wifi=True, mqtt=True)
                log.rail([[time.time(), -20000]], [-156557, -8347], 819.2)
            for index, page in enumerate(pages[1:]):
                FakeFrames.page = page
                recorder.controller(f'page-{index}', f'Page {index}')
            if fail:
                log.begin('stroke-simple', 'Stroke Engine: Simple Stroke')
                log.fail_running(fail)
            log.finish('failed' if fail else 'passed', fail or '')
            result = recorder.controller_result()
            recorder.stop()
        return recorder, result, json.loads((root / 'video' / 'manifest.json').read_text())

    def test_the_rail_is_recorded_with_its_test_data_and_controller_photographs(self):
        with tempfile.TemporaryDirectory() as temp:
            root = Path(temp)
            recorder, result, manifest = self.record(root, self.CONTROLLER)
            files = sorted(p.name for p in (root / 'video').iterdir())
            self.assertIsNone(manifest['error'])
            self.assertEqual(manifest['layout'], 'rail')
            self.assertEqual(manifest['views'], [dict(variant='16mb', label='OSSM rail with test data', file='16mb.mp4',
                                                      crop=None, rotate=0)])
            self.assertGreater((root / 'video' / '16mb.mp4').stat().st_size, 2000)
            self.assertNotIn('rail.mkv', files)
            self.assertIn('overlay.ass', files)
            probe = subprocess.run([FFMPEG, '-hide_banner', '-i', str(root / 'video' / '16mb.mp4')],
                                   capture_output=True, text=True).stderr
            self.assertIn('1280x720', probe)
            # The video's time is the run's: a second of run is a second of video, however the camera behaves.
            self.assertAlmostEqual(manifest['video_seconds'], manifest['duration'], delta=0.05)
            self.assertGreaterEqual(manifest['duration'], 0.7)
            self.assertEqual(manifest['segments'], [dict(start=0.0, end=manifest['duration'], speed=1.0)])
            self.assertTrue(all('video' in event for event in manifest['events']))
            # The camera left the rail for each photograph and came back.
            self.assertEqual(FakeFrames.selected, ['4', '2'] * 2)
            controller = manifest['controller']
            self.assertEqual([p['key'] for p in controller['photographs']], ['before', 'page-0'])
            self.assertEqual([p['file'] for p in controller['photographs']], ['controller-00.jpg', 'controller-01.jpg'])
            self.assertTrue(all((root / 'video' / p['file']).stat().st_size for p in controller['photographs']))
            self.assertTrue(controller['verdict']['shows'])
            self.assertEqual(result[0], 'passed')
            text = (root / 'video' / 'overlay.ass').read_text(encoding='utf-8')
            for expected in ('Boot and homing', 'RESULT', 'Controller at T+', ' · Page 0', 'Screen shows a page',
                             'Internal RAM: free 39.1 KB'):
                self.assertTrue(expected in text, expected)

    def test_a_dark_controller_fails_the_run_unless_the_rig_waives_its_screen(self):
        with tempfile.TemporaryDirectory() as temp:
            root = Path(temp)
            recorder, result, manifest = self.record(root, self.CONTROLLER, pages=('dark', 'dark', 'dark'))
            self.assertEqual(result[0], 'failed')
            self.assertEqual(result[1], 'nothing appeared on the controller screen in 3 photographs of 3 pages')
            self.assertIs(manifest['controller']['verdict']['shows'], False)
            self.assertTrue(manifest['controller']['required'])
            self.assertTrue('Screen: NOTHING SHOWN' in (root / 'video' / 'overlay.ass').read_text(encoding='utf-8'))
        with tempfile.TemporaryDirectory() as temp:
            recorder, result, manifest = self.record(Path(temp), dict(self.CONTROLLER, required=False),
                                                     pages=('dark', 'dark'))
            self.assertEqual(result[0], 'warning')
            self.assertIn('nothing appeared on the controller screen in 2 photographs of 2 pages (reported only', result[1])
            self.assertFalse(manifest['controller']['required'])

    def test_a_single_photograph_is_not_a_verdict(self):
        with tempfile.TemporaryDirectory() as temp:
            recorder, result, manifest = self.record(Path(temp), dict(self.CONTROLLER, required=True), pages=('dark',))
            self.assertEqual(result[0], 'warning')
            self.assertIn('not judged', result[1])

    def test_a_rig_without_a_controller_view_records_the_rail_alone(self):
        with tempfile.TemporaryDirectory() as temp:
            root = Path(temp)
            recorder, result, manifest = self.record(root, None, fail='MQTT session lost while playing')
            self.assertIsNone(result)
            self.assertIsNone(manifest['controller'])
            self.assertFalse(recorder.controller('menu', 'Main menu'))
            self.assertEqual(FakeFrames.selected, [])
            self.assertGreater((root / 'video' / '16mb.mp4').stat().st_size, 2000)
            text = (root / 'video' / 'overlay.ass').read_text(encoding='utf-8')
            self.assertTrue('MQTT session lost while playing' in text)
            self.assertTrue('FAILED' in text)

    def test_a_video_that_cannot_be_composed_keeps_the_plain_recording(self):
        with tempfile.TemporaryDirectory() as temp:
            root = Path(temp)
            with patch.object(overlay, 'build', side_effect=ValueError('broken overlay')):
                recorder, result, manifest = self.record(root, None)
            self.assertIn('could not be composed', manifest['error'])
            self.assertEqual(manifest['views'][0]['label'], 'OSSM rail')
            self.assertGreater((root / 'video' / '16mb.mp4').stat().st_size, 1000)

    def test_a_camera_that_never_delivers_is_reported_without_raising(self):
        class Blind(FakeFrames):
            def wait(self, camera, newer_than, timeout):
                return None
        with tempfile.TemporaryDirectory() as temp:
            root = Path(temp)
            config = dict(schema=1, ffmpeg=FFMPEG, cameras={'2': dict(device='rail')},
                          products=dict(ossm=dict(camera='2', views={}, main=dict(camera='2'))))
            (root / 'cameras.json').write_text(json.dumps(config))
            with patch.object(video, 'Frames', Blind):
                recorder = Recorder(root / 'cameras.json', 'ossm', ['16mb'], root)
                recorder.start()
                recorder.event('16mb', 'flashing')
                self.assertFalse(recorder.controller('menu', 'Main menu'))
                self.assertIsNone(recorder.controller_result())
                recorder.stop()
            manifest = json.loads((root / 'video' / 'manifest.json').read_text())
            self.assertIn('camera 2 did not start', manifest['error'])
            self.assertEqual(manifest['views'], [])


class PresetTests(unittest.TestCase):
    def config(self, root, **product):
        ffmpeg = root / 'ffmpeg.exe'
        ffmpeg.write_bytes(b'')
        config = dict(schema=1, ffmpeg=str(ffmpeg), cameras={'2': dict(device='rail'), '4': dict(device='bench')},
                      products=dict(ossm=dict(camera='4', views={'16mb': dict(crop=[0, 0, 1, 1])}, **product)))
        (root / 'cameras.json').write_text(json.dumps(config))
        return Recorder(root / 'cameras.json', 'ossm', ['16mb'], root)

    def test_a_product_without_a_main_view_records_as_before(self):
        with tempfile.TemporaryDirectory() as temp:
            recorder = self.config(Path(temp))
            self.assertIsNone(recorder.main)
            self.assertEqual(list(recorder.views), ['16mb'])
            self.assertIsNone(recorder.controller_result())
            self.assertFalse(recorder.controller('menu', 'Main menu'))

    def test_a_bad_main_or_controller_preset_is_a_recording_problem_not_a_crash(self):
        for product in (dict(main=dict(camera='9')), dict(main=dict(camera='2', crop=[0, 0, 2, 1])),
                        dict(main=dict(camera='2'), controller=dict(camera='7')),
                        dict(main=dict(camera='2'), controller=dict(camera='4', screen=[0.9, 0.9, 0.5, 0.5])),
                        dict(main=dict(camera='2'), controller=dict(camera='4', rotate=45))):
            with self.subTest(product=product), tempfile.TemporaryDirectory() as temp:
                recorder = self.config(Path(temp), **product)
                self.assertIn('camera configuration unavailable', recorder.manifest['error'])
                self.assertIsNone(recorder.main)
                recorder.start()
                recorder.stop()


if __name__ == '__main__':
    unittest.main()
