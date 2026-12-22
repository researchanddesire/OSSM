"""Performance evidence: memory, task stacks and display frame rates.

Rig builds of every product print RAD_PERF records beside RAD_HEALTH (see
services/radPerf.cpp in each firmware). This module keeps their credential-free
fields, sums them up for each device and compares the result with the budgets
below. The budgets live here, on the host: nothing in a pull request or bundle
sets them.

A finding is a warning (close to a budget) or a red flag (over it). Findings
are stored with the device result and shown in the PR comment. They fail a run
only for the products named in ENFORCED, which stays empty until that product's
figures have been measured on the rig.
"""
from __future__ import annotations

import json
import re

PERF_PREFIX = 'RAD_PERF '
KIB = 1024

# Products whose red flags fail the run.
ENFORCED = frozenset()

# Internal RAM floors in bytes: lowest sampled free RAM, lowest sampled largest
# free block, and the firmware's low-water mark since boot. They are the floors
# the OSSM play phase already enforces (ossm_play.py); an MQTT TLS record needs
# one block of about 4.5 KB.
INTERNAL_FLOORS = dict(free=12 * KIB, largest=8 * KIB, low_water=4 * KIB)
# PSRAM floor, as a share of the PSRAM the board has.
EXTERNAL_LOW_WATER_PERCENT = 5
# A warning starts this far above a floor.
WARNING_MARGIN = 1.25
# Fragmentation is the share of free RAM outside the largest free block. It is
# a warning only while that block is small enough to matter.
FRAGMENTATION_PERCENT = 50
FRAGMENTATION_BLOCK = dict(internal=16 * KIB, external=256 * KIB)

# Task stacks: share of the stack ever used, and bytes never used.
STACK_WARNING = dict(percent=85, unused=512)
STACK_RED = dict(percent=95, unused=256)

# Frame-rate budgets by product: (what the page is, pattern matching the whole
# mode name, frames per second, whether it draws steadily). A mode is a state
# name, or the fixed name a draw loop reports. Modes not listed are recorded
# without a verdict: menus and settings draw on change.
#
# Every frame a listed mode draws must fit in one frame period at that rate.
# That is all a page that redraws only when a value changes can be held to. A
# steady mode redraws on a schedule, so its average rate is judged as well.
FRAME_BUDGETS = {
    'dtt': (
        # play/page.cpp paces both loops at 120 Hz; the header countdown changes 100 times a second.
        ('Training play loop', r'play\.loop', 100, True),
        ('Training distance sensor', r'play\.sensor', 100, True),
        # Every picture that reaches the panel while the state machine is in `play`.
        ('Training redraw', r'play', 100, False),
    ),
    'ossm': (
        # play_controls.cpp and pattern_controls.cpp redraw on change and about once a second at rest.
        ('Motion mode pages', r'(strokeEngine|simplePenetration|streaming)\.(idle|pattern)', 30, False),
    ),
    'lockbox': (
        ('Lock animation', r'locking', 30, False),
        # The panel gets only what changed: a countdown is one small picture a second.
        ('Locked countdown', r'locked\.timer|emergency\.blocked', 30, False),
        ('Break countdown', r'locked\.break', 30, False),
        # A floor under the designed cadence, a frame every 67 ms (LKBX.animation.cpp).
        ('Loading animation', r'update|calibrate\.motor|init\.preflight(\.(wifiCheck|wifiConnecti|updateCheck|'
                              r'datetimeSync|mqttConnecti|pairingCheck|syncLockStat))?', 10, True),
    ),
    'radr': (
        # controller.cpp and menus.cpp redraw a control only when its value changes.
        ('Device control pages', r'device_draw_control|simple_penetration_control|streaming_screen|device_menu',
         30, False),
    ),
}
# A mode is judged once it has drawn this much.
JUDGED_ACTIVE_MS = 2000
JUDGED_INTERVALS = 20
# One reporting window counts toward the slowest window once it has this much.
WINDOW_ACTIVE_MS = 1000
WINDOW_INTERVALS = 5
# Frame times are judged once this many frames carry one.
JUDGED_TIMED_FRAMES = 3

SERIES_POINTS = 120
MAX_TASKS = 48
NAME = re.compile(r'[A-Za-z0-9_.:\- ]{1,32}')
MEMORY_FIELDS = ('int_total', 'int_free', 'int_largest', 'int_min', 'ext_total', 'ext_free', 'ext_min')
FRAME_FIELDS = ('frames', 'intervals', 'active_ms', 'gap_max_us', 'timed', 'draw_us', 'draw_max_us')


def _count(value, limit=2**40):
    return type(value) is int and 0 <= value < limit


def parse(line):
    """The known fields of one well-formed RAD_PERF record, or None."""
    if PERF_PREFIX not in line:
        return None
    try:
        data = json.loads(line.split(PERF_PREFIX, 1)[1])
    except ValueError:
        return None
    if not isinstance(data, dict) or data.get('schema') != 1:
        return None
    if not _count(data.get('boot_id'), 2**32) or not _count(data.get('uptime_ms'), 2**64):
        return None
    record = dict(event=data.get('event'), schema=1, boot_id=data['boot_id'], uptime_ms=data['uptime_ms'])
    if record['event'] == 'memory':
        if not all(_count(data.get(key)) for key in MEMORY_FIELDS):
            return None
        record.update({key: data[key] for key in MEMORY_FIELDS})
        if 'ext_largest' in data:
            if not _count(data['ext_largest']):
                return None
            record['ext_largest'] = data['ext_largest']
    elif record['event'] == 'frames':
        mode = data.get('mode')
        if not isinstance(mode, str) or not NAME.fullmatch(mode) or not all(_count(data.get(key)) for key in FRAME_FIELDS):
            return None
        record.update(mode=mode, **{key: data[key] for key in FRAME_FIELDS})
    elif record['event'] == 'tasks':
        tasks = data.get('tasks')
        if not isinstance(tasks, list) or len(tasks) > MAX_TASKS:
            return None
        for task in tasks:
            if (not isinstance(task, list) or len(task) != 3 or not isinstance(task[0], str)
                    or not NAME.fullmatch(task[0]) or not _count(task[1]) or not _count(task[2])):
                return None
        record['tasks'] = [list(task) for task in tasks]
    else:
        return None
    return record


def safe_perf(line):
    """What a log may keep of a RAD_PERF line: its known fields, or nothing."""
    record = parse(line)
    if record is None:
        return '[malformed or unexpected performance record redacted]'
    return PERF_PREFIX + json.dumps(record, separators=(',', ':'))


def _percent(part, whole):
    return round(100.0 * part / whole, 1) if whole else None


def _fragmentation(free, largest):
    return max(0.0, round(100.0 * (1 - largest / free), 1)) if free else 0.0


def _size(count):
    if count >= 1024 * KIB:
        return f'{count / (1024 * KIB):.1f} MB'
    return f'{count / KIB:.1f} KB' if count >= KIB else f'{count} B'


class _Pool:
    """One heap (internal RAM or PSRAM) across every memory record of the run."""

    def __init__(self):
        self.samples = 0
        self.total = self.free_last = self.largest_last = self.low_water = None
        self.free_min = self.largest_min = None
        self.fragmentation_peak = 0.0
        self.fragmentation_sum = 0.0
        self.fragmentation_samples = 0

    def add(self, total, free, low_water, largest=None):
        self.samples += 1
        self.total, self.free_last = total, free
        self.free_min = free if self.free_min is None else min(self.free_min, free)
        self.low_water = low_water if self.low_water is None else min(self.low_water, low_water)
        if largest is not None:
            self.largest_last = largest
            self.largest_min = largest if self.largest_min is None else min(self.largest_min, largest)
            share = _fragmentation(free, largest)
            self.fragmentation_peak = max(self.fragmentation_peak, share)
            self.fragmentation_sum += share
            self.fragmentation_samples += 1

    def result(self):
        mean = (round(self.fragmentation_sum / self.fragmentation_samples, 1)
                if self.fragmentation_samples else None)
        return dict(total=self.total, free_min=self.free_min, free_last=self.free_last,
                    largest_min=self.largest_min, largest_last=self.largest_last, low_water=self.low_water,
                    used_peak_percent=_percent(self.total - self.low_water, self.total),
                    used_last_percent=_percent(self.total - self.free_last, self.total),
                    fragmentation_peak_percent=self.fragmentation_peak if self.fragmentation_samples else None,
                    fragmentation_mean_percent=mean)


class PerfLog:
    """Every RAD_PERF record of one device's run. Damaged records are counted, never fatal."""

    def __init__(self, product, enforced=None):
        self.product = product
        self.enforced = (product in ENFORCED) if enforced is None else enforced
        self.damaged = 0
        self._reset(None)

    def _reset(self, boot_id):
        self.boot_id = boot_id
        self.records = 0
        self.internal, self.external = _Pool(), _Pool()
        self.phases = {}
        self.series = []
        self.series_step = 1
        self.memory_records = 0
        self.tasks = {}
        self.modes = {}

    def feed(self, line, phase='observation'):
        if PERF_PREFIX not in line:
            return
        record = parse(line)
        if record is None:
            self.damaged += 1
            return
        if record['boot_id'] != self.boot_id:
            # Figures from before the observed reset belong to another boot.
            self._reset(record['boot_id'])
        self.records += 1
        if record['event'] == 'memory':
            self._memory(record, phase)
        elif record['event'] == 'frames':
            self._frames(record)
        else:
            for name, stack, unused in record['tasks']:
                task = self.tasks.setdefault(name, dict(name=name, stack=0, unused_min=unused))
                task['stack'] = stack or task['stack']
                task['unused_min'] = min(task['unused_min'], unused)

    def _memory(self, record, phase):
        self.internal.add(record['int_total'], record['int_free'], record['int_min'], record['int_largest'])
        if record['ext_total']:
            self.external.add(record['ext_total'], record['ext_free'], record['ext_min'], record.get('ext_largest'))
        low = self.phases.setdefault(phase, dict(samples=0, free_min=record['int_free'],
                                                 largest_min=record['int_largest']))
        low['samples'] += 1
        low['free_min'] = min(low['free_min'], record['int_free'])
        low['largest_min'] = min(low['largest_min'], record['int_largest'])
        if self.memory_records % self.series_step == 0:
            self.series.append([record['uptime_ms'] // 1000, record['int_free'], record['int_largest'],
                                record['ext_free'] if record['ext_total'] else None])
            if len(self.series) > SERIES_POINTS:
                # Keep the whole run in view: halve the resolution.
                self.series = self.series[::2]
                self.series_step *= 2
        self.memory_records += 1

    def _frames(self, record):
        mode = self.modes.setdefault(record['mode'], dict(
            mode=record['mode'], frames=0, intervals=0, active_ms=0, gap_max_us=0, timed=0, draw_us=0,
            draw_max_us=0, window_fps_min=None))
        for key in ('frames', 'intervals', 'active_ms', 'timed', 'draw_us'):
            mode[key] += record[key]
        for key in ('gap_max_us', 'draw_max_us'):
            mode[key] = max(mode[key], record[key])
        if record['active_ms'] >= WINDOW_ACTIVE_MS and record['intervals'] >= WINDOW_INTERVALS:
            fps = record['intervals'] * 1000.0 / record['active_ms']
            if mode['window_fps_min'] is None or fps < mode['window_fps_min']:
                mode['window_fps_min'] = fps

    def _budget(self, mode):
        for label, pattern, fps, steady in FRAME_BUDGETS.get(self.product, ()):
            if re.fullmatch(pattern, mode):
                return label, fps, steady
        return None, None, None

    def _frame_rows(self):
        rows = []
        for mode in sorted(self.modes.values(), key=lambda item: -item['frames']):
            label, expected, steady = self._budget(mode['mode'])
            judged = mode['active_ms'] >= JUDGED_ACTIVE_MS and mode['intervals'] >= JUDGED_INTERVALS
            rows.append(dict(
                mode=mode['mode'], label=label, steady=steady, verdict=None, frames=mode['frames'],
                active_seconds=round(mode['active_ms'] / 1000.0, 1),
                fps_average=round(mode['intervals'] * 1000.0 / mode['active_ms'], 1) if judged else None,
                fps_slowest_window=None if mode['window_fps_min'] is None else round(mode['window_fps_min'], 1),
                gap_max_ms=round(mode['gap_max_us'] / 1000.0, 1),
                timed_frames=mode['timed'],
                draw_average_ms=round(mode['draw_us'] / mode['timed'] / 1000.0, 2) if mode['timed'] else None,
                draw_max_ms=round(mode['draw_max_us'] / 1000.0, 2) if mode['timed'] else None,
                expected_fps=expected))
        return rows

    def _task_rows(self):
        rows = []
        for task in self.tasks.values():
            stack, unused = task['stack'], task['unused_min']
            used = _percent(stack - unused, stack) if stack and unused <= stack else None
            rows.append(dict(name=task['name'], stack=stack or None, unused_min=unused, used_percent=used))
        return sorted(rows, key=lambda row: (-(row['used_percent'] or 0), row['unused_min']))

    def _flags(self, frames, tasks):
        flags = []

        def flag(level, area, subject, message):
            flags.append(dict(level=level, area=area, subject=subject, message=message))

        if not self.internal.samples:
            flag('warning', 'telemetry', 'RAD_PERF',
                 'This build prints no performance telemetry, so memory, stacks and frame rates were not measured')
            return flags
        pool = self.internal
        for key, value, what in (('free', pool.free_min, 'Free internal RAM fell to'),
                                 ('largest', pool.largest_min, 'The largest free internal block fell to'),
                                 ('low_water', pool.low_water, 'The internal RAM low-water mark is')):
            floor = INTERNAL_FLOORS[key]
            if value < floor:
                flag('red', 'memory', 'internal ' + key, f'{what} {_size(value)}, below the {_size(floor)} floor')
            elif value < floor * WARNING_MARGIN:
                flag('warning', 'memory', 'internal ' + key,
                     f'{what} {_size(value)}, within {round((WARNING_MARGIN - 1) * 100)} % of the {_size(floor)} floor')
        pools = [('internal', 'Internal RAM', pool)]
        if self.external.samples:
            external = self.external
            pools.append(('external', 'PSRAM', external))
            share = 100.0 * external.low_water / external.total
            if share < EXTERNAL_LOW_WATER_PERCENT:
                flag('red', 'memory', 'external low_water',
                     f'The PSRAM low-water mark is {_size(external.low_water)}, under '
                     f'{EXTERNAL_LOW_WATER_PERCENT} % of its {_size(external.total)}')
            elif share < EXTERNAL_LOW_WATER_PERCENT * 2:
                flag('warning', 'memory', 'external low_water',
                     f'The PSRAM low-water mark is {_size(external.low_water)}, under '
                     f'{EXTERNAL_LOW_WATER_PERCENT * 2} % of its {_size(external.total)}')
        for key, name, heap in pools:
            if (heap.largest_min is not None and heap.fragmentation_peak >= FRAGMENTATION_PERCENT
                    and heap.largest_min < FRAGMENTATION_BLOCK[key]):
                flag('warning', 'memory', key + ' fragmentation',
                     f'{name} fragmentation reached {heap.fragmentation_peak:.0f} % with a largest free block '
                     f'of {_size(heap.largest_min)}')
        for task in tasks:
            used, unused = task['used_percent'], task['unused_min']
            detail = (f"{used:.0f} % of its {_size(task['stack'])} stack used, {_size(unused)} never used"
                      if used is not None else f'{_size(unused)} of its stack never used')
            if (used is not None and used >= STACK_RED['percent']) or unused < STACK_RED['unused']:
                flag('red', 'task', task['name'], f"Task {task['name']}: {detail}")
            elif (used is not None and used >= STACK_WARNING['percent']) or unused < STACK_WARNING['unused']:
                flag('warning', 'task', task['name'], f"Task {task['name']}: {detail}")
        for row in frames:
            expected, average, slowest = row['expected_fps'], row['fps_average'], row['fps_slowest_window']
            if expected is None:
                continue
            period = 1000.0 / expected
            raised = len(flags)
            timed = row['timed_frames'] >= JUDGED_TIMED_FRAMES
            if timed:
                if row['draw_average_ms'] > period:
                    flag('red', 'frames', row['mode'],
                         f"{row['mode']} takes {row['draw_average_ms']:.1f} ms on average to draw a frame, "
                         f"longer than the {period:.1f} ms a frame has at {expected} frames per second")
                elif row['draw_max_ms'] > period:
                    flag('warning', 'frames', row['mode'],
                         f"{row['mode']} took {row['draw_max_ms']:.1f} ms to draw its slowest frame, "
                         f"longer than the {period:.1f} ms a frame has at {expected} frames per second")
            rated = row['steady'] and average is not None
            if rated and average < expected:
                flag('red', 'frames', row['mode'],
                     f"{row['mode']} averaged {average:.1f} frames per second; at least {expected} is expected")
            elif rated and (average < expected * 1.1 or (slowest is not None and slowest < expected)):
                worst = average if slowest is None else min(average, slowest)
                flag('warning', 'frames', row['mode'],
                     f"{row['mode']} dipped to {worst:.1f} frames per second; at least {expected} is expected")
            found = {item['level'] for item in flags[raised:]}
            row['verdict'] = ('unjudged' if not (timed or rated) else
                              'red' if 'red' in found else 'warning' if found else 'passed')
        return flags

    def result(self):
        frames, tasks = self._frame_rows(), self._task_rows()
        flags = self._flags(frames, tasks)
        drawn = {row['label'] for row in frames if row['label'] and row['frames']}
        unexercised = [dict(label=label, expected_fps=fps)
                       for label, _, fps, _ in FRAME_BUDGETS.get(self.product, ()) if label not in drawn]
        memory = None
        if self.internal.samples:
            memory = dict(samples=self.internal.samples, internal=self.internal.result(),
                          external=self.external.result() if self.external.samples else None,
                          phases=self.phases, series=self.series)
        return dict(schema=1, reported=bool(self.internal.samples), records=self.records, damaged=self.damaged,
                    enforced=self.enforced, memory=memory, tasks=tasks, frames=frames,
                    unexercised=unexercised if self.internal.samples else [], flags=flags)

    def failure(self, result=None):
        """Why this device fails on performance, or None. Only enforced products can fail."""
        if not self.enforced:
            return None
        red = [flag['message'] for flag in (result or self.result())['flags'] if flag['level'] == 'red']
        return ('performance over budget: ' + '; '.join(red)) if red else None
