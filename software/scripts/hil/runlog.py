"""What a rig run did, step by step, and the values written on its video.

Every stage of a run is a named step with its own result, so the pull request
comment can say what passed and what failed instead of one verdict for the
whole run. The same log keeps what the evidence video shows beside the
picture: the step in progress, internal RAM, the settings the device reports
and, for the OSSM, the carriage position the RS-485 guard measures.

The log records; it never decides. A step's result is given to it by the code
that judged the step. Times are seconds since the log was created, which is
when the recording starts, so a step's times are also its place in the video.
"""
from __future__ import annotations

from contextlib import contextmanager
import threading
import time

from public import public, public_error

# passed and failed are verdicts. warning is reported and does not fail the
# run. skipped was never started, because an earlier step failed.
STATUSES = ('running', 'passed', 'failed', 'warning', 'skipped')
# Values the overlay shows; anything else given to note() is dropped, so a
# log never carries an address, a device ID or a credential.
NOTED = ('ram_free', 'ram_largest', 'ram_min', 'wifi', 'mqtt', 'ble', 'internet', 'homed', 'main_menu',
         'state', 'speed', 'stroke', 'depth', 'sensation', 'pattern', 'position_mm')
MAX_SAMPLES = 20000
MAX_POSITIONS = 120000
DETAIL_CHARS = 300


def _text(value, limit=DETAIL_CHARS):
    # Shown in the pull request comment and written on the video.
    text = public(' '.join(str(value).split()))
    return text if len(text) <= limit else text[:limit - 1] + '…'


class RunLog:
    def __init__(self, clock=time.monotonic, wall=time.time):
        self.clock = clock
        self.origin = clock()
        # The guard stamps its encoder trace with wall time.
        self.wall_origin = wall()
        self.lock = threading.Lock()
        self.steps = []
        self.values = {}
        self.samples = []
        self.positions = []
        self.rail_mm = None
        self.verdict = None

    def align(self, origin):
        """Count from `origin` on this log's clock: the moment the recording's first frame shows."""
        self.wall_origin -= self.origin - origin
        self.origin = origin

    def now(self):
        return round(self.clock() - self.origin, 2)

    def _find(self, key):
        return next((step for step in self.steps if step['key'] == key), None)

    def begin(self, key, title, pace='real', settings=None):
        """Start a step. pace 'fast' marks a wait the video may hurry through."""
        with self.lock:
            if self._find(key) is None:
                self.steps.append(dict(key=key, title=_text(title, 80), status='running', started=self.now(),
                                       ended=None, detail='', pace='fast' if pace == 'fast' else 'real',
                                       settings=dict(settings) if settings else None))

    def end(self, key, status, detail=''):
        """Close a running step; a step that is already closed keeps its result."""
        if status not in STATUSES[1:]:
            raise ValueError('a step ends as passed, failed, warning or skipped')
        with self.lock:
            step = self._find(key)
            if step is not None and step['status'] == 'running':
                step.update(status=status, ended=self.now(), detail=_text(detail))

    def check(self, key, title, status, detail=''):
        """A result that has no time of its own, such as a budget judged over several steps."""
        if status not in STATUSES[1:]:
            raise ValueError('a check is passed, failed, warning or skipped')
        with self.lock:
            if self._find(key) is None:
                now = self.now()
                self.steps.append(dict(key=key, title=_text(title, 80), status=status, started=now, ended=now,
                                       detail=_text(detail), pace='check', settings=None))

    def skip(self, key, title, detail=''):
        self.check(key, title, 'skipped', detail)

    @contextmanager
    def step(self, key, title, pace='real', settings=None, detail=None):
        """Run a block as one step: passed when it returns, failed with the error when it raises.

        `detail`, when given, is called after the block for the text of a pass.
        """
        self.begin(key, title, pace, settings)
        try:
            yield
        except BaseException as error:
            self.end(key, 'failed', public_error(error) or type(error).__name__)
            raise
        self.end(key, 'passed', detail() if callable(detail) else (detail or ''))

    def fail_running(self, detail):
        """Close whatever is still running as failed: the run ended inside it."""
        with self.lock:
            for step in self.steps:
                if step['status'] == 'running':
                    step.update(status='failed', ended=self.now(), detail=_text(detail))

    def finish(self, status, detail=''):
        """The run's own result, for the last seconds of the video. The first call stands."""
        with self.lock:
            if self.verdict is None:
                self.verdict = dict(at=self.now(), status='passed' if status == 'passed' else 'failed',
                                    detail=_text(detail))

    def running(self):
        with self.lock:
            return next((step['key'] for step in reversed(self.steps) if step['status'] == 'running'), None)

    def note(self, **values):
        """Record the latest values for the overlay; a sample is kept when one changes."""
        with self.lock:
            changed = False
            for key, value in values.items():
                if key not in NOTED or not isinstance(value, (bool, int, float, str, type(None))):
                    continue
                if isinstance(value, str):
                    value = _text(value, 40)
                if self.values.get(key) != value:
                    self.values[key] = value
                    changed = True
            if changed and len(self.samples) < MAX_SAMPLES:
                self.samples.append((self.now(), dict(self.values)))

    def rail(self, trace, stops, counts_per_mm):
        """Add the guard's encoder trace: [[wall time, counts, ...], ...] between two measured stops.

        Positions are millimetres from the stop with the higher count, the end
        the rig's OSSM homes against, so the carriage rests near zero.
        """
        if not (isinstance(stops, (list, tuple)) and len(stops) == 2
                and all(type(stop) is int for stop in stops)) or counts_per_mm <= 0:
            return
        low, high = sorted(stops)
        with self.lock:
            self.rail_mm = round((high - low) / counts_per_mm, 1)
            last = self.positions[-1][0] if self.positions else None
            for row in trace or ():
                try:
                    when, counts = float(row[0]) - self.wall_origin, row[1]
                except (TypeError, ValueError, IndexError):
                    continue
                if type(counts) is not int or (last is not None and when <= last):
                    continue
                if len(self.positions) >= MAX_POSITIONS:
                    break
                last = round(when, 3)
                self.positions.append((last, round((high - counts) / counts_per_mm, 2)))

    def result(self):
        """The steps as the results file and the pull request comment show them."""
        with self.lock:
            return [dict(step) for step in self.steps]

    def snapshot(self):
        """Everything the video overlay needs, taken at one moment."""
        with self.lock:
            return dict(now=self.now(), steps=[dict(step) for step in self.steps], samples=list(self.samples),
                        positions=list(self.positions), rail_mm=self.rail_mm,
                        verdict=dict(self.verdict) if self.verdict else None)
