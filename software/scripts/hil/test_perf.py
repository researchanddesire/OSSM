"""Performance evidence is recorded and flagged; it fails a run only where enforced."""
import io
import json
from pathlib import Path
import re
import sys
import time
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parent))
from monitor import FAULT, Monitor  # noqa: E402
import perf  # noqa: E402
from perf import PERF_PREFIX, PerfLog, parse, safe_perf  # noqa: E402
from run import _phase, _serial_step, safe_line  # noqa: E402

REPOSITORY = Path(__file__).resolve().parents[3]
EVIDENCE = REPOSITORY / '.github' / 'scripts' / 'hil_evidence.py'
TASK_TABLE = REPOSITORY / 'software' / 'firmware' / 'src' / 'services' / 'radPerfTasks.h'
KIB = 1024


def record(event, boot_id=7, uptime_ms=5000, **fields):
    return PERF_PREFIX + json.dumps(dict(event=event, schema=1, boot_id=boot_id, uptime_ms=uptime_ms, **fields))


def memory(free=40 * KIB, largest=30 * KIB, low=22 * KIB, total=300 * KIB, ext=None, **rest):
    ext_total, ext_free, ext_min = ext or (0, 0, 0)
    return record('memory', int_total=total, int_free=free, int_largest=largest, int_min=low,
                  ext_total=ext_total, ext_free=ext_free, ext_min=ext_min, **rest)


def frames(mode, intervals, active_ms, gap_max_us=9000, timed=0, draw_us=0, draw_max_us=0, **rest):
    return record('frames', mode=mode, frames=intervals + 1, intervals=intervals, active_ms=active_ms,
                  gap_max_us=gap_max_us, timed=timed, draw_us=draw_us, draw_max_us=draw_max_us, **rest)


def tasks(*rows):
    return record('tasks', tasks=[list(row) for row in rows])


def levels(result, area=None):
    return [flag['level'] for flag in result['flags'] if area is None or flag['area'] == area]


class RecordTests(unittest.TestCase):
    def test_known_records_are_kept_with_only_their_known_fields(self):
        kept = parse(memory(ext=(8 * 1024 * KIB, 6 * 1024 * KIB, 5 * 1024 * KIB), ext_largest=4 * 1024 * KIB,
                            wifi_key='secret'))
        self.assertEqual(kept['ext_largest'], 4 * 1024 * KIB)
        self.assertNotIn('wifi_key', kept)
        self.assertEqual(parse(frames('play', 599, 4990))['mode'], 'play')
        self.assertEqual(parse(tasks(('loopTask', 8192, 2100)))['tasks'], [['loopTask', 8192, 2100]])

    def test_unexpected_shapes_are_refused(self):
        bad = [PERF_PREFIX + 'not json', PERF_PREFIX + '[]',
               record('memory', int_total=1), record('unknown'),
               memory().replace('"schema": 1', '"schema": 2'), memory(free=-1), memory(free=2**41),
               memory(free='40960'), memory(free=True), record('memory', boot_id=2**32),
               frames('play"; DROP', 10, 1000), frames('x' * 33, 10, 1000), frames(7, 10, 1000),
               tasks(('ok', 1, 2), ('bad\\name', 1, 2)), tasks(('short', 1)),
               record('tasks', tasks=[['t', 1, 2]] * (perf.MAX_TASKS + 1)), record('tasks', tasks='loopTask')]
        for line in bad:
            with self.subTest(line=line[:60]):
                self.assertIsNone(parse(line))
                self.assertEqual(safe_perf(line), '[malformed or unexpected performance record redacted]')

    def test_logs_keep_performance_records_and_nothing_else_on_the_line(self):
        line = safe_line('I (12) wifi: password=hunter2 ' + memory(wifi_key='secret'))
        self.assertTrue(line.startswith(PERF_PREFIX))
        self.assertNotIn('hunter2', line)
        self.assertNotIn('secret', line)
        self.assertEqual(safe_line(PERF_PREFIX + '{"event":"memory","password":"x"}'),
                         '[malformed or unexpected performance record redacted]')

    def test_performance_records_never_look_like_health_or_a_fault(self):
        monitor = Monitor(dict(product='dtt'), 0)
        for line in (memory(), frames('play', 599, 4990), tasks(('loopTask', 8192, 2100))):
            self.assertIsNone(FAULT.search(line))
            monitor.feed(line, 1)
        self.assertIsNone(monitor.boot_id)
        self.assertEqual(monitor.heartbeats, 0)


class MemoryTests(unittest.TestCase):
    def test_lows_fragmentation_and_use_are_summarized(self):
        log = PerfLog('ossm')
        log.feed(memory(free=40 * KIB, largest=30 * KIB, low=30 * KIB), 'soak')
        log.feed(memory(free=32 * KIB, largest=16 * KIB, low=22 * KIB, uptime_ms=10000), 'playing')
        log.feed(memory(free=36 * KIB, largest=27 * KIB, low=22 * KIB, uptime_ms=15000), 'playing')
        result = log.result()
        internal = result['memory']['internal']
        self.assertTrue(result['reported'])
        self.assertEqual((internal['free_min'], internal['largest_min'], internal['low_water']),
                         (32 * KIB, 16 * KIB, 22 * KIB))
        self.assertEqual(internal['fragmentation_peak_percent'], 50.0)
        self.assertEqual(internal['used_peak_percent'], 92.7)
        self.assertEqual(result['memory']['phases']['playing'],
                         dict(samples=2, free_min=32 * KIB, largest_min=16 * KIB))
        self.assertEqual([point[0] for point in result['memory']['series']], [5, 10, 15])
        self.assertIsNone(result['memory']['external'])
        self.assertEqual(result['flags'], [])

    def test_ram_near_or_under_a_floor_is_flagged(self):
        for free, largest, low, expected in (
                (14 * KIB, 30 * KIB, 22 * KIB, ['warning']),
                (11 * KIB, 30 * KIB, 22 * KIB, ['red']),
                (40 * KIB, 9 * KIB, 22 * KIB, ['warning', 'warning']),  # near the floor, and fragmented
                (40 * KIB, 6 * KIB, 22 * KIB, ['red', 'warning']),
                (40 * KIB, 30 * KIB, 3 * KIB, ['red']),
                (40 * KIB, 30 * KIB, 5 * KIB - 1, ['warning'])):
            with self.subTest(free=free, largest=largest, low=low):
                log = PerfLog('dtt')
                log.feed(memory(free=free, largest=largest, low=low))
                self.assertEqual(levels(log.result(), 'memory'), expected)

    def test_fragmentation_matters_only_while_the_largest_block_is_small(self):
        roomy = PerfLog('lockbox')
        roomy.feed(memory(free=250 * KIB, largest=100 * KIB, low=200 * KIB))
        self.assertEqual(roomy.result()['flags'], [])
        tight = PerfLog('dtt')
        tight.feed(memory(free=30 * KIB, largest=12 * KIB, low=20 * KIB))
        self.assertEqual([flag['subject'] for flag in tight.result()['flags']], ['internal fragmentation'])

    def test_psram_is_reported_and_its_largest_block_only_when_sent(self):
        log = PerfLog('lockbox')
        mib = 1024 * KIB
        log.feed(memory(total=380 * KIB, free=250 * KIB, largest=200 * KIB, low=240 * KIB,
                        ext=(8 * mib, 6 * mib, 5 * mib), ext_largest=5 * mib))
        log.feed(memory(total=380 * KIB, free=250 * KIB, largest=200 * KIB, low=240 * KIB,
                        ext=(8 * mib, 5 * mib, 300 * KIB), uptime_ms=10000))
        external = log.result()['memory']['external']
        self.assertEqual((external['free_min'], external['largest_min'], external['low_water']),
                         (5 * mib, 5 * mib, 300 * KIB))
        self.assertEqual(levels(log.result(), 'memory'), ['red'])

    def test_a_long_run_keeps_its_whole_series_at_lower_resolution(self):
        log = PerfLog('dtt')
        for index in range(1000):
            log.feed(memory(uptime_ms=5000 * (index + 1)))
        series = log.result()['memory']['series']
        self.assertLessEqual(len(series), perf.SERIES_POINTS)
        self.assertEqual(series[0][0], 5)
        self.assertGreater(series[-1][0], 4500)

    def test_a_new_boot_starts_over_and_damage_is_only_counted(self):
        log = PerfLog('dtt')
        log.feed(memory(free=13 * KIB, boot_id=1))
        log.feed(PERF_PREFIX + '{"event":"mem')
        log.feed('I (1) boot: an ordinary log line')
        log.feed(memory(boot_id=2))
        result = log.result()
        self.assertEqual((result['records'], result['damaged'], result['memory']['samples']), (1, 1, 1))
        self.assertEqual(result['flags'], [])

    def test_a_build_without_telemetry_says_so(self):
        result = PerfLog('radr').result()
        self.assertFalse(result['reported'])
        self.assertIsNone(result['memory'])
        self.assertEqual([(flag['level'], flag['area']) for flag in result['flags']], [('warning', 'telemetry')])
        self.assertEqual(result['unexercised'], [])


class TaskTests(unittest.TestCase):
    def test_the_tightest_stack_ever_seen_is_kept_and_flagged(self):
        log = PerfLog('dtt')
        log.feed(memory())
        log.feed(tasks(('loopTask', 8192, 4000), ('drawPlayMode', 4096, 900), ('wifi', 0, 600),
                       ('ledsTask', 3072, 2036)))
        log.feed(tasks(('loopTask', 8192, 2100), ('drawPlayMode', 4096, 120), ('wifi', 0, 400),
                       ('stateMonitor', 4096, 500)))
        result = log.result()
        rows = {row['name']: row for row in result['tasks']}
        self.assertEqual(result['tasks'][0]['name'], 'drawPlayMode')
        self.assertEqual((rows['loopTask']['unused_min'], rows['loopTask']['used_percent']), (2100, 74.4))
        self.assertEqual((rows['wifi']['stack'], rows['wifi']['used_percent']), (None, None))
        flagged = {flag['subject']: flag['level'] for flag in result['flags']}
        self.assertEqual(flagged, {'drawPlayMode': 'red', 'wifi': 'warning', 'stateMonitor': 'warning'})

    def test_firmware_task_names_are_printable_and_never_read_as_a_fault(self):
        if not TASK_TABLE.is_file():
            self.skipTest('this checkout has no firmware task table')
        names = re.findall(r'\{\s*"([^"]*)"\s*,', TASK_TABLE.read_text(encoding='utf-8'))
        self.assertTrue(names)
        for name in names:
            with self.subTest(name=name):
                self.assertTrue(perf.NAME.fullmatch(name))
                self.assertLessEqual(len(name), 15, 'FreeRTOS keeps 15 characters of a task name')
                self.assertIsNone(FAULT.search(name))
                self.assertNotIn('rst:0x', name.lower())
                self.assertNotIn('esp-rom:', name.lower())


class FrameTests(unittest.TestCase):
    def play(self, loop=599, redraws=499, draw_us=2000, draw_max_us=6000, windows=3):
        log = PerfLog('dtt')
        log.feed(memory())
        for _ in range(windows):
            log.feed(frames('play.loop', loop, 4990, gap_max_us=14000))
            log.feed(frames('play.sensor', 599, 4990))
            log.feed(frames('play', redraws, 4990, timed=redraws + 1, draw_us=(redraws + 1) * draw_us,
                            draw_max_us=draw_max_us))
        return log

    def test_a_play_loop_at_its_rate_passes(self):
        log = self.play()
        log.feed(frames('play.idle', 0, 0))
        result = log.result()
        rows = {row['mode']: row for row in result['frames']}
        loop, redraw, idle = rows['play.loop'], rows['play'], rows['play.idle']
        self.assertEqual((loop['label'], loop['expected_fps'], loop['steady'], loop['verdict']),
                         ('Training play loop', 100, True, 'passed'))
        self.assertEqual((loop['fps_average'], loop['fps_slowest_window'], loop['gap_max_ms']), (120.0, 120.0, 14.0))
        self.assertEqual((redraw['label'], redraw['steady'], redraw['verdict']), ('Training redraw', False, 'passed'))
        self.assertEqual((redraw['fps_average'], redraw['draw_average_ms'], redraw['draw_max_ms']), (100.0, 2.0, 6.0))
        self.assertEqual((idle['fps_average'], idle['expected_fps'], idle['verdict']), (None, None, None))
        self.assertEqual(result['unexercised'], [])
        self.assertEqual(result['flags'], [])

    def test_a_redraw_rate_follows_what_changed_and_is_not_judged(self):
        # Repetition and bounce redraw only when the follower moves a pixel.
        result = self.play(redraws=40).result()
        row = {row['mode']: row for row in result['frames']}['play']
        self.assertEqual((row['fps_average'], row['verdict']), (8.0, 'passed'))
        self.assertEqual(result['flags'], [])
        slow = self.play(redraws=40, draw_us=12000, draw_max_us=15000).result()
        self.assertEqual([(flag['level'], flag['subject']) for flag in slow['flags']], [('red', 'play')])

    def test_a_slow_or_dipping_play_loop_is_flagged(self):
        slow = PerfLog('dtt')
        slow.feed(memory())
        slow.feed(frames('play.loop', 400, 5000))
        self.assertEqual(levels(slow.result(), 'frames'), ['red'])
        self.assertEqual(slow.result()['frames'][0]['verdict'], 'red')
        dipping = PerfLog('dtt')
        dipping.feed(memory())
        dipping.feed(frames('play.loop', 600, 5000))
        dipping.feed(frames('play.loop', 600, 5000))
        dipping.feed(frames('play.loop', 450, 5000))
        result = dipping.result()
        self.assertEqual(levels(result, 'frames'), ['warning'])
        self.assertEqual((result['frames'][0]['fps_slowest_window'], result['frames'][0]['verdict']), (90.0, 'warning'))

    def test_each_product_names_its_critical_pages_and_menus_are_not_judged(self):
        for product, mode, expected, steady in (
                ('ossm', 'strokeEngine.idle', 30, False), ('ossm', 'strokeEngine.pattern', 30, False),
                ('ossm', 'simplePenetration.idle', 30, False), ('ossm', 'streaming.idle', 30, False),
                ('ossm', 'strokeEngine.preflight', None, None), ('ossm', 'menu.idle', None, None),
                ('radr', 'device_draw_control', 30, False), ('radr', 'device_menu', 30, False),
                ('radr', 'main_menu', None, None),
                ('lockbox', 'locking', 30, False), ('lockbox', 'locked.timer', 30, False),
                ('lockbox', 'locked.break', 30, False), ('lockbox', 'init.preflight.wifiConnecti', 10, True),
                ('lockbox', 'init.preflight.wifiSetup', None, None), ('lockbox', 'home.idle', None, None),
                ('dtt', 'play.sensor', 100, True), ('dtt', 'play.idle', None, None)):
            with self.subTest(product=product, mode=mode):
                log = PerfLog(product)
                log.feed(memory())
                log.feed(frames(mode, 100, 5000))
                row = log.result()['frames'][0]
                self.assertEqual((row['expected_fps'], row['steady']), (expected, steady))

    def test_a_steady_loading_animation_is_held_to_its_rate(self):
        log = PerfLog('lockbox')
        log.feed(memory())
        log.feed(frames('update', 74, 5000))
        self.assertEqual(log.result()['flags'], [])
        log.feed(frames('update', 30, 5000))
        log.feed(frames('update', 30, 5000))
        self.assertEqual(levels(log.result(), 'frames'), ['red'])

    def test_a_countdown_that_changes_once_a_second_is_not_a_slow_page(self):
        log = PerfLog('lockbox')
        log.feed(memory())
        for _ in range(4):
            log.feed(frames('locked.timer', 5, 4990, timed=5, draw_us=45000, draw_max_us=9500))
        result = log.result()
        self.assertEqual((result['frames'][0]['verdict'], result['flags']), ('passed', []))

    def test_a_critical_mode_the_rig_never_reached_is_named(self):
        log = PerfLog('ossm')
        log.feed(memory())
        log.feed(frames('menu.idle', 0, 0))
        result = log.result()
        self.assertEqual(result['unexercised'], [dict(label='Motion mode pages', expected_fps=30)])
        self.assertEqual(result['flags'], [])
        log.feed(frames('strokeEngine.idle', 1, 40))  # reached, with too little drawing to judge
        result = log.result()
        self.assertEqual(result['unexercised'], [])
        self.assertEqual(result['flags'], [])
        row = result['frames'][0]
        self.assertEqual((row['mode'], row['fps_average'], row['verdict']), ('strokeEngine.idle', None, 'unjudged'))
        self.assertEqual([item['label'] for item in PerfLog('dtt').result()['unexercised']], [])

    def test_a_page_that_draws_on_change_is_held_to_its_frame_time(self):
        # The OSSM play page redraws when a value changes and about once a second at rest.
        def run(draw_us, draw_max_us):
            log = PerfLog('ossm')
            log.feed(memory())
            for _ in range(4):
                log.feed(frames('strokeEngine.idle', 0, 0, timed=4, draw_us=4 * draw_us, draw_max_us=draw_max_us))
            return log.result()

        fits = run(24000, 30000)
        self.assertEqual((fits['frames'][0]['fps_average'], fits['frames'][0]['draw_average_ms']), (None, 24.0))
        self.assertEqual((fits['unexercised'], fits['flags'], fits['frames'][0]['verdict']), ([], [], 'passed'))
        self.assertEqual(levels(run(24000, 41000), 'frames'), ['warning'])
        slow = run(36000, 41000)
        self.assertEqual(levels(slow, 'frames'), ['red'])
        self.assertIn('takes 36.0 ms on average to draw a frame, longer than the 33.3 ms', slow['flags'][0]['message'])

    def test_every_frame_budget_pattern_compiles_and_names_its_page(self):
        self.assertEqual(set(perf.FRAME_BUDGETS), {'dtt', 'ossm', 'lockbox', 'radr'})
        for budgets in perf.FRAME_BUDGETS.values():
            for label, pattern, fps, steady in budgets:
                self.assertTrue(label)
                re.compile(pattern)
                self.assertGreater(fps, 0)
                self.assertIs(type(steady), bool)


class VerdictTests(unittest.TestCase):
    def over_budget(self, **options):
        log = PerfLog('dtt', **options)
        log.feed(memory(free=6 * KIB, largest=5 * KIB, low=5 * KIB))
        return log

    def test_red_flags_do_not_fail_a_product_that_is_not_enforced(self):
        log = self.over_budget()
        self.assertEqual(perf.ENFORCED, frozenset())
        self.assertIn('red', levels(log.result()))
        self.assertFalse(log.result()['enforced'])
        self.assertIsNone(log.failure())

    def test_red_flags_fail_an_enforced_product_and_warnings_never_do(self):
        log = self.over_budget(enforced=True)
        self.assertIn('performance over budget', log.failure())
        self.assertIn('below the 12.0 KB floor', log.failure())
        warned = PerfLog('dtt', enforced=True)
        warned.feed(memory(free=14 * KIB))
        self.assertEqual(levels(warned.result()), ['warning'])
        self.assertIsNone(warned.failure())

    def test_the_phase_follows_the_soak_and_the_ossm_play_stages(self):
        class Play:
            stage = 'pending'

        monitor = Monitor(dict(product='ossm'), 0)
        self.assertEqual(_phase(monitor), 'startup')
        monitor.soak_started = 12.0
        self.assertEqual(_phase(monitor), 'soak')
        monitor.play = Play()
        self.assertEqual(_phase(monitor), 'soak')
        monitor.play.stage = 'playing'
        self.assertEqual(_phase(monitor), 'playing')

    def test_console_lines_reach_the_performance_log_with_their_phase(self):
        class Port:
            in_waiting = 0

            def __init__(self, data):
                self.data = data

            def read(self, _):
                data, self.data = self.data, b''
                return data

            def write(self, _):
                raise AssertionError('only an OSSM is polled')

        monitor = Monitor(dict(product='dtt'), time.monotonic())
        monitor.perf = PerfLog('dtt')
        log = io.StringIO()
        console = ('I (9) app: token=abc\n' + memory() + '\n' + tasks(('loopTask', 8192, 2100)) + '\n').encode()
        _serial_step(Port(console), monitor, log, None, dict(pending=bytearray(), next_hat_poll=0.0))
        result = monitor.perf.result()
        self.assertEqual(list(result['memory']['phases']), ['startup'])
        self.assertEqual(result['tasks'][0]['name'], 'loopTask')
        self.assertNotIn('token', log.getvalue())
        self.assertEqual(log.getvalue().count(PERF_PREFIX), 2)

    def test_a_fault_in_the_performance_log_never_stops_the_observation(self):
        class Port:
            in_waiting = 0
            data = (memory() + '\n').encode()

            def read(self, _):
                data, self.data = self.data, b''
                return data

        class Broken(PerfLog):
            def feed(self, line, phase='observation'):
                raise KeyError('unexpected')

        monitor = Monitor(dict(product='dtt'), time.monotonic())
        monitor.perf = Broken('dtt')
        _serial_step(Port(), monitor, io.StringIO(), None, dict(pending=bytearray(), next_hat_poll=0.0))
        self.assertEqual(monitor.perf.damaged, 1)


@unittest.skipUnless(EVIDENCE.is_file(), 'this checkout has no evidence comment script')
class CommentTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        sys.path.insert(0, str(EVIDENCE.parent))
        import hil_evidence
        cls.evidence = hil_evidence

    def measured(self):
        log = PerfLog('dtt')
        for index in range(12):
            log.feed(memory(free=(40 - index) * KIB, largest=(30 - 2 * index) * KIB, low=13 * KIB,
                            uptime_ms=5000 * (index + 1)))
        log.feed(frames('play.loop', 599, 4990))
        log.feed(frames('play', 499, 4990, timed=500, draw_us=1000000, draw_max_us=6000))
        log.feed(tasks(('loopTask', 8192, 2100), ('radHil', 5120, 180)))
        return dict(variant='v2', status='passed', performance=log.result())

    def test_the_comment_shows_flags_memory_frames_and_stacks(self):
        text = '\n'.join(self.evidence.performance_section([self.measured()], dict(v2='DTT V2')))
        for expected in ('### Memory, task stacks and frame rate', '**DTT V2** — 🚩 1 red flag, ⚠️ 2 warnings',
                         'these figures do not change the result', '🚩 Task radHil: 96 % of its 5.0 KB stack used',
                         '| Internal RAM (300.0 KB) | 29.0 KB | 8.0 KB | 13.0 KB |', 'Free internal RAM over the run',
                         '| `play.loop` | 600 | 5.0 s | 120.0 fps |', '| ≥ 100 fps ✅ |',
                         '| `play` | 500 | 5.0 s | 100.0 fps |', '| 2.00 ms / 6.00 ms | ≤ 10.0 ms a frame ✅ |',
                         'Not exercised on the rig in this run: Training distance sensor (≥ 100 fps).',
                         'Task stacks (2)'):
            with self.subTest(expected=expected):
                self.assertIn(expected, text)

    def test_the_comment_says_when_nothing_was_measured(self):
        section = self.evidence.performance_section
        old_harness = '\n'.join(section([dict(variant='v1', status='passed')]))
        self.assertIn('does not record performance evidence yet', old_harness)
        old_firmware = '\n'.join(section([dict(variant='v1', performance=PerfLog('dtt').result())]))
        self.assertIn('**v1** — this build prints no performance telemetry', old_firmware)
        self.assertEqual(section([dict(variant='preflight', status='failed', error='no fixture')]), [])
        self.assertEqual(section([]), [])

    def test_unexercised_modes_and_enforcement_are_stated(self):
        log = PerfLog('dtt', enforced=True)
        log.feed(memory())
        text = '\n'.join(self.evidence.performance_section([dict(variant='v2', performance=log.result())]))
        self.assertIn('Red flags fail the run for this product.', text)
        self.assertIn('Not exercised on the rig in this run: Training play loop (≥ 100 fps), '
                      'Training distance sensor (≥ 100 fps), Training redraw (≥ 100 fps).', text)
        self.assertIn('No page was redrawn during the run', text)
        self.assertIn('✅ within budget', text)

    def test_a_page_that_draws_on_change_shows_its_frame_time_verdict(self):
        verdict = self.evidence.frame_verdict
        self.assertEqual(verdict(dict(expected_fps=None)), 'not judged')
        self.assertEqual(verdict(dict(expected_fps=30, steady=False, verdict='unjudged')),
                         '≤ 33.3 ms a frame (drew too little to judge)')
        self.assertEqual(verdict(dict(expected_fps=30, steady=False, verdict='passed')), '≤ 33.3 ms a frame ✅')
        self.assertEqual(verdict(dict(expected_fps=30, steady=False, verdict='red')), '≤ 33.3 ms a frame 🚩')
        self.assertEqual(verdict(dict(expected_fps=100, steady=True, verdict='passed')), '≥ 100 fps ✅')
        self.assertEqual(verdict(dict(expected_fps=100, steady=True, verdict='warning')), '≥ 100 fps ⚠️')
        self.assertEqual(verdict(dict(expected_fps=100, steady=True, verdict='red')), '≥ 100 fps 🚩')

    def test_the_sparkline_spans_low_to_high(self):
        self.assertEqual(self.evidence.sparkline([1, 2, 3, 4, 5, 6, 7, 8]), '▁▂▃▄▅▆▇█')
        self.assertEqual(self.evidence.sparkline([5]), '')
        self.assertEqual(len(self.evidence.sparkline(list(range(400)))), 40)


if __name__ == '__main__':
    unittest.main()
