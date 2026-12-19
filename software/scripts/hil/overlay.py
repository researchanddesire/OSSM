"""The evidence video's time line and the test data written beside its picture.

Pure text and arithmetic, no camera and no ffmpeg: video.py records, and at
the end of a run asks this module where the video may hurry (waits such as
flashing and the idle soak) and for one ASS subtitle file that draws, at the
right moment of the finished video, the step in progress with its result, the
settings sent, what the device reports, internal RAM, the carriage position
and the list of steps so far.

Layout, on a 1280 x 720 frame:

    +----------------------------+---------------+
    | camera picture   896 x 504 | controller    |
    |                    (clock) | photograph    |
    +----------------------------+ list of steps |
    | step, settings, test data  |               |
    +----------------------------+---------------+

Text is set in a fixed-width face, so a line's width is known: LINE and LIST
are the most characters that fit their panels at the sizes used here.
"""
from __future__ import annotations

from bisect import bisect_right

CANVAS = (1280, 720)
MAIN = (896, 504)
INSET = (384, 240)
FPS = 10
# Waits are shown this many times faster than they happened.
FAST = 8.0
MIN_FAST_S = 4.0
FONT = 'Consolas'
# ffmpeg colours (RRGGBB) for the canvas and the panel beside the picture.
BACKGROUND = '0x15171c'
PANEL = '0x20242b'

# ASS colours are &HBBGGRR&.
WHITE, GREY, DIM = '&HF0F0F0&', '&HA8A8A8&', '&H707070&'
GREEN, RED, AMBER, BLUE = '&H6ADC6A&', '&H5A5AF0&', '&H3CC8F5&', '&HF0B050&'
TAGS = {'passed': ('PASS', GREEN), 'failed': ('FAIL', RED), 'warning': ('WARN', AMBER),
        'skipped': ('SKIP', DIM), 'running': ('RUN ', BLUE)}
WORDS = {'passed': 'PASSED', 'failed': 'FAILED', 'warning': 'REPORTED', 'skipped': 'NOT RUN', 'running': 'RUNNING'}
MAX_LIST = 17
# Characters that fit: the strip under the picture at size 17, a row of the step list at size 15.
LINE = 92
LIST = 36


def segments(steps, duration):
    """Split the recording into (start, end, speed): steps marked fast are hurried through."""
    duration = round(max(duration, 0.0), 1)
    merged = []
    for step in sorted((s for s in steps if s.get('pace') == 'fast'), key=lambda s: s['started']):
        start = round(max(0.0, step['started']), 1)
        end = round(min(duration, duration if step.get('ended') is None else step['ended']), 1)
        if end - start < MIN_FAST_S:
            continue
        if merged and start <= merged[-1][1]:
            merged[-1][1] = max(merged[-1][1], end)
        else:
            merged.append([start, end])
    result, at = [], 0.0
    for start, end in merged:
        if start > at:
            result.append((at, start, 1.0))
        result.append((start, end, FAST))
        at = end
    if duration > at:
        result.append((at, duration, 1.0))
    return result


class Warp:
    """Recording time to video time and back, over segments()."""

    def __init__(self, parts):
        self.parts = list(parts)
        self.starts, at = [], 0.0
        for start, end, speed in self.parts:
            self.starts.append(at)
            at += (end - start) / speed
        self.total = at

    def out(self, when):
        """Where a moment of the recording is in the video."""
        for (start, end, speed), begins in zip(self.parts, self.starts):
            if when < end:
                return begins + max(0.0, when - start) / speed
        return self.total

    def source(self, when):
        """Which moment of the recording a video time shows."""
        index = max(0, min(bisect_right(self.starts, when) - 1, len(self.parts) - 1)) if self.parts else None
        if index is None:
            return 0.0
        start, end, speed = self.parts[index]
        return min(end, start + (when - self.starts[index]) * speed)

    def speed(self, when):
        """The speed-up at a video time."""
        if not self.parts:
            return 1.0
        return self.parts[max(0, min(bisect_right(self.starts, when) - 1, len(self.parts) - 1))][2]


def stamp(seconds):
    centis = max(0, int(round(seconds * 100)))
    return f'{centis // 360000}:{centis // 6000 % 60:02d}:{centis // 100 % 60:02d}.{centis % 100:02d}'


def clean(text, limit=None):
    """Text as ASS shows it literally: no override blocks, no line breaks."""
    text = ' '.join(str(text).split()).replace('\\', '/').replace('{', '(').replace('}', ')')
    return text if limit is None or len(text) <= limit else text[:limit - 1] + '…'


def kilobytes(value):
    return f'{value / 1024:.1f} KB' if type(value) is int else '—'


def on_off(value):
    return 'on' if value is True else 'off' if value is False else '—'


class Script:
    def __init__(self, warp):
        self.warp = warp
        self.events = []

    def text(self, start, end, x, y, body, size=18, colour=WHITE, bold=False, layer=1):
        """Show `body` from `start` to `end` of the recording, top-left corner at (x, y)."""
        self.video(self.warp.out(start), self.warp.out(end), x, y, body, size, colour, bold, layer)

    def video(self, start, end, x, y, body, size=18, colour=WHITE, bold=False, layer=1):
        if end - start < 0.005:
            return
        weight = '\\b1' if bold else ''
        self.events.append(f'Dialogue: {layer},{stamp(start)},{stamp(end)},T,,0,0,0,,'
                           f'{{\\pos({x},{y})\\fs{size}\\c{colour}{weight}}}{body}')

    def box(self, start, end, x, y, width, height, colour, layer=0, alpha='00'):
        if end - start < 0.005:
            return
        self.events.append(f'Dialogue: {layer},{stamp(start)},{stamp(end)},T,,0,0,0,,'
                           f'{{\\pos({x},{y})\\c{colour}\\1a&H{alpha}&\\p1}}m 0 0 l {width} 0 {width} {height} '
                           f'0 {height}{{\\p0}}')

    def render(self):
        head = ('[Script Info]\nScriptType: v4.00+\n'
                f'PlayResX: {CANVAS[0]}\nPlayResY: {CANVAS[1]}\nWrapStyle: 2\nScaledBorderAndShadow: yes\n\n'
                '[V4+ Styles]\nFormat: Name, Fontname, Fontsize, PrimaryColour, SecondaryColour, OutlineColour, '
                'BackColour, Bold, Italic, Underline, StrikeOut, ScaleX, ScaleY, Spacing, Angle, BorderStyle, '
                'Outline, Shadow, Alignment, MarginL, MarginR, MarginV, Encoding\n'
                f'Style: T,{FONT},18,&H00F0F0F0,&H000000FF,&H00000000,&H00000000,0,0,0,0,100,100,0,0,1,0,0,7,0,0,0,1\n\n'
                '[Events]\nFormat: Layer, Start, End, Style, Name, MarginL, MarginR, MarginV, Effect, Text\n')
        return head + '\n'.join(self.events) + '\n'


def _changes(points, duration):
    """Sorted distinct times inside the recording, with its two ends."""
    return sorted({0.0, duration, *(min(max(p, 0.0), duration) for p in points)})


def _settings_line(settings):
    if not settings:
        return ''
    parts = []
    for key in ('pattern', 'speed', 'stroke', 'depth', 'sensation'):
        if key in settings:
            value = settings[key]
            parts.append(f'{key} {clean(value, 24)}' + ('' if key == 'pattern' else ' %'))
    return 'Sent: ' + ' · '.join(parts)


def _position_at(positions, times, when):
    index = bisect_right(times, when) - 1
    return None if index < 0 else positions[index][1]


def build(snapshot, stills, duration, title=''):
    """Return (ASS text, segments, Warp) for a recording of `duration` seconds.

    snapshot: RunLog.snapshot(). stills: [dict(t, label, shows)] controller
    photographs in recording time; shows is True, False or None (not judged).
    """
    steps = snapshot.get('steps') or []
    parts = segments(steps, duration)
    warp = Warp(parts)
    script = Script(warp)
    left, strip = 16, MAIN[1]
    column = MAIN[0] + 12
    timed = [s for s in steps if s.get('pace') != 'check']

    # Panels: under the picture, and beside it below the controller photograph.
    script.box(0, duration, 0, strip, MAIN[0], CANVAS[1] - strip, '&H241E1A&')
    script.box(0, duration, MAIN[0], INSET[1], CANVAS[0] - MAIN[0], CANVAS[1] - INSET[1], '&H2B2420&')
    if title:
        script.text(0, duration, column, CANVAS[1] - 24, clean(title, 44), 14, DIM)

    # The step in progress, its result and the settings it sent; at the end, the run's result.
    verdict = snapshot.get('verdict')
    closing = min(verdict['at'], duration) if verdict else duration
    if verdict:
        failed = verdict['status'] != 'passed'
        script.text(closing, duration, left, strip + 8, 'RESULT', 24, WHITE, True)
        script.text(closing, duration, left + 110, strip + 8, 'FAILED' if failed else 'PASSED', 24,
                    RED if failed else GREEN, True)
        if verdict.get('detail'):
            script.text(closing, duration, left, strip + 44, clean(verdict['detail'], LINE), 17,
                        RED if failed else GREY)
    points = _changes([closing, *(p for s in timed for p in (s['started'], s['ended']) if p is not None)], closing)
    for start, end in zip(points, points[1:]):
        middle = (start + end) / 2
        begun = [s for s in timed if s['started'] <= middle]
        if not begun:
            script.text(start, end, left, strip + 8, 'Preparing the run', 24, GREY, True)
            continue
        current = next((s for s in reversed(begun) if s['ended'] is None or s['ended'] > middle), None)
        shown = current or begun[-1]
        status = 'running' if current is not None else shown['status']
        number = timed.index(shown) + 1
        script.text(start, end, left, strip + 8, f'STEP {number}/{len(timed)}  {clean(shown["title"], 40)}',
                    24, WHITE, True)
        script.text(start, end, MAIN[0] - 150, strip + 10, WORDS[status], 22, TAGS[status][1], True)
        line = _settings_line(shown.get('settings'))
        if status != 'running' and shown.get('detail'):
            line = clean(shown['detail'], LINE)
        if line:
            script.text(start, end, left, strip + 44, line, 17, RED if status == 'failed' else GREY)

    # What the device reports, sample by sample.
    samples = snapshot.get('samples') or []
    for (start, values), following in zip(samples, [*samples[1:], (duration, None)]):
        end = following[0]
        report = [clean(values['state'], 28)] if values.get('state') else []
        report += [f'{key} {values[key]}' for key in ('speed', 'stroke', 'depth', 'sensation')
                   if type(values.get(key)) is int]
        if report:
            script.text(start, end, left, strip + 72, clean('OSSM reports: ' + ' · '.join(report), LINE), 17)
        if any(key in values for key in ('ram_free', 'ram_largest', 'ram_min')):
            script.text(start, end, left, strip + 98,
                        f"Internal RAM: free {kilobytes(values.get('ram_free'))} · largest block "
                        f"{kilobytes(values.get('ram_largest'))} · lowest since boot {kilobytes(values.get('ram_min'))}",
                        17)
        links = [f'{name} {on_off(values.get(key))}' for name, key in
                 (('Wi-Fi', 'wifi'), ('MQTT', 'mqtt'), ('Bluetooth', 'ble'), ('internet', 'internet')) if key in values]
        if 'homed' in values:
            links.append('homed ' + ('yes' if values['homed'] else 'no'))
        if links:
            script.text(start, end, left, strip + 124, ' · '.join(links), 17, GREY)

    # The carriage on the rail, from the guard's encoder, and the run clock.
    positions = snapshot.get('positions') or []
    rail = snapshot.get('rail_mm')
    bar_x, bar_y, bar_w, bar_h = left, strip + 180, MAIN[0] - 2 * left, 14
    if positions and rail:
        times = [p[0] for p in positions]
        script.box(0, duration, bar_x, bar_y, bar_w, bar_h, '&H5A4A40&')
        script.text(0, duration, bar_x, bar_y + bar_h + 2, '0 mm  home stop', 13, DIM)
        script.text(0, duration, bar_x + bar_w - 96, bar_y + bar_h + 2, f'{rail:.0f} mm  far stop', 13, DIM)
        frames = int(warp.total * FPS)
        last = None
        for frame in range(frames + 1):
            now = frame / FPS
            mm = _position_at(positions, times, warp.source(now))
            if mm is None:
                continue
            x = bar_x + round(min(max(mm / rail, 0.0), 1.0) * (bar_w - 6))
            if last is not None and last[1] == x:
                last[2] = now + 1 / FPS
                continue
            if last is not None:
                script.video(last[0], last[2], last[1], bar_y - 5, f'{{\\p1}}m 0 0 l 6 0 6 {bar_h + 10} 0 '
                             f'{bar_h + 10}{{\\p0}}', colour=AMBER, layer=2)
            last = [now, x, now + 1 / FPS]
        if last is not None:
            script.video(last[0], last[2], last[1], bar_y - 5, f'{{\\p1}}m 0 0 l 6 0 6 {bar_h + 10} 0 '
                         f'{bar_h + 10}{{\\p0}}', colour=AMBER, layer=2)
        shown = None
        for tick in range(int(warp.total * 5) + 1):
            now = tick / 5
            mm = _position_at(positions, times, warp.source(now))
            label = None if mm is None else f'Rail, by the guard\'s encoder: {mm:5.1f} mm from the home stop'
            if shown is not None and shown[1] != label:
                if shown[1]:
                    script.video(shown[0], now, left, strip + 150, shown[1], 17)
                shown = None
            if shown is None:
                shown = (now, label)
        if shown is not None and shown[1]:
            script.video(shown[0], warp.total, left, strip + 150, shown[1], 17)
    # The run's clock, on the picture; it runs fast where the video hurries.
    script.box(0, duration, MAIN[0] - 138, 8, 130, 28, '&H000000&', alpha='60')
    for tick in range(int(warp.total * 2) + 1):
        now = tick / 2
        at = int(warp.source(now))
        speed = warp.speed(now)
        hurry = f' ×{speed:.0f}' if speed > 1 else ''
        script.video(now, min(now + 0.5, warp.total), MAIN[0] - 130, 12,
                     f'T+{at // 60:02d}:{at % 60:02d}{hurry}', 18, AMBER if speed > 1 else WHITE, True, 2)

    # The controller photograph's caption.
    for still, following in zip(stills, [*stills[1:], dict(t=duration)]):
        at = int(still['t'])
        script.text(still['t'], following['t'], column, INSET[1] + 6,
                    f"Controller at T+{at // 60:02d}:{at % 60:02d} · {clean(still.get('label', ''), 22)}", 14, GREY)
        verdict = still.get('shows')
        if verdict is not None:
            script.text(still['t'], following['t'], column, INSET[1] + 26,
                        'Screen shows a page' if verdict else 'Screen: NOTHING SHOWN', 15,
                        GREEN if verdict else RED, True)
    if not stills:
        script.text(0, duration, column, 100, 'No controller photograph', 15, DIM)

    # Every step so far, with its result.
    top = INSET[1] + 58
    script.text(0, duration, column, top, 'STEPS', 15, GREY, True)
    points = _changes([p for s in steps for p in (s['started'], s['ended']) if p is not None], duration)
    for start, end in zip(points, points[1:]):
        middle = (start + end) / 2
        rows = []
        for step in steps:
            if step['started'] > middle:
                continue
            status = 'running' if step['ended'] is None or step['ended'] > middle else step['status']
            tag, colour = TAGS[status]
            rows.append(f'{{\\c{colour}}}{tag}{{\\c{WHITE if status != "skipped" else DIM}}} '
                        f'{clean(step["title"], LIST)}')
        rows = rows[-MAX_LIST:]
        if rows:
            script.text(start, end, column, top + 22, '\\N'.join(rows), 15)

    return script.render(), parts, warp
