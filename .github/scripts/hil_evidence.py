#!/usr/bin/env python3
"""Comment on a PR with the Test Rig's hardware result and device video.

The rig records each device it flashes (see scripts/hil/video.py) into the
hardware evidence artifact. This turns every recording into an inline GIF
preview and a web MP4, stores both in the private Supabase Storage bucket
`hil-evidence`, and posts one comment per run attempt, on pass and fail.
Missing video or storage never hides the result: the comment says what is absent.

A run that reports its steps (scripts/hil/runlog.py) gets one row per step:
what ran, whether it passed, what was checked and where it is in the video.
An OSSM run also shows the photographs of its controller's screen. Runs from
a harness that reports neither are shown as before.

The job holds no Supabase credential. It proves which pull request workflow
attempt it is with a GitHub OIDC token, and the dashboard signs uploads and
links for that attempt's own folder only.
"""
from __future__ import annotations

import argparse
import json
import os
import re
import subprocess
import sys
import tempfile
import urllib.error
import urllib.parse
import urllib.request
from pathlib import Path

# The dashboard that signs evidence uploads, in the order tried. Staging serves
# until production has the evidence endpoint; EVIDENCE_ENVIRONMENT pins one.
DASHBOARDS = {
    'production': 'https://dashboard.researchanddesire.com',
    'staging': 'https://staging.researchanddesire.com',
}
EVIDENCE_PATH = '/api/internal/firmware/v1/pr-evidence'
AUDIENCE = 'rad-firmware-hil-evidence'
# The dashboard signs links for 30 days; nothing caches an object for longer.
LINK_SECONDS = 30 * 24 * 3600
PREVIEW_SECONDS = 30
MAX_GIF_BYTES = 9_000_000
# (frames per second, longer side in pixels) tried in turn until the GIF fits.
PREVIEW_SIZES = ((6, 360), (5, 300), (4, 240))
# A video with test data written on it ("rail" layout) is wider, has text to
# read and already hurries through its waits.
RAIL_PREVIEW_SECONDS = 45
RAIL_PREVIEW_SIZES = ((5, 720), (5, 640), (4, 560), (4, 480), (4, 400))
MAX_PHOTOGRAPHS = 8
# What the comment may publish from the rig's evidence: plain files directly in
# results/video, with a known media extension and at most this many bytes.
MEDIA_BYTES = {'.mp4': 1 << 30, '.jpg': 10 << 20, '.jpeg': 10 << 20}
FILE_NAME = re.compile(r'[A-Za-z0-9][A-Za-z0-9._-]{0,95}')
VARIANT = re.compile(r'[A-Za-z0-9][A-Za-z0-9_-]{0,7}')
PRODUCTS = {'lockbox': 'Lockbox', 'dtt': 'DTT', 'ossm': 'OSSM', 'radr': 'RADR'}
ICONS = {'passed': '✅', 'failed': '❌'}
STEP_RESULTS = {'passed': '✅ passed', 'failed': '❌ failed', 'warning': '⚠️ reported', 'skipped': '⏭️ not run',
                'running': '❌ did not finish'}
SETTING_ORDER = ('pattern', 'speed', 'stroke', 'depth', 'sensation')


def request(url, *, method='GET', headers=None, body=None, timeout=120):
    data = body if isinstance(body, (bytes, type(None))) else json.dumps(body).encode()
    req = urllib.request.Request(url, data=data, method=method, headers=headers or {})
    if data is not None and not isinstance(body, bytes):
        req.add_header('Content-Type', 'application/json')
    with urllib.request.urlopen(req, timeout=timeout) as response:
        payload = response.read()
    return json.loads(payload) if payload else {}


class NoRedirect(urllib.request.HTTPRedirectHandler):
    def redirect_request(self, req, fp, code, msg, headers, newurl):
        raise ValueError('unexpected redirect from the dashboard or token issuer')


class Storage:
    """Private evidence storage, signed by the dashboard for this workflow attempt only."""

    def __init__(self, environment=None, opener=None):
        if not os.environ.get('ACTIONS_ID_TOKEN_REQUEST_URL'):
            raise RuntimeError('this job cannot request a GitHub OIDC token (needs id-token: write)')
        self.opener = opener or urllib.request.build_opener(NoRedirect())
        names = [environment] if environment else list(DASHBOARDS)
        self.origin = next((DASHBOARDS[name] for name in names if self._serves(DASHBOARDS[name])), None)
        if not self.origin:
            raise RuntimeError('no dashboard signs evidence uploads yet (' + ', '.join(names) + ')')

    def _serves(self, origin):
        """True when the endpoint is deployed: it refuses a request without an identity."""
        request = urllib.request.Request(origin + EVIDENCE_PATH, data=b'{}', method='POST',
                                         headers={'Content-Type': 'application/json'})
        try:
            with self.opener.open(request, timeout=30):
                return False
        except urllib.error.HTTPError as error:
            try:
                return error.code == 401 and 'error' in json.loads(error.read())
            except ValueError:
                return False
        except (OSError, ValueError):
            return False

    def _identity(self):
        issuer = os.environ['ACTIONS_ID_TOKEN_REQUEST_URL']
        issuer += ('&' if '?' in issuer else '?') + 'audience=' + AUDIENCE
        request = urllib.request.Request(issuer, headers={
            'Authorization': 'Bearer ' + os.environ['ACTIONS_ID_TOKEN_REQUEST_TOKEN']})
        with self.opener.open(request, timeout=15) as response:
            return json.load(response)['value']

    def _sign(self, action, name):
        request = urllib.request.Request(
            self.origin + EVIDENCE_PATH, data=json.dumps({'action': action, 'files': [name]}).encode(),
            method='POST', headers={'Content-Type': 'application/json', 'Authorization': 'Bearer ' + self._identity()})
        with self.opener.open(request, timeout=60) as response:
            return json.load(response)['files'][0]

    def publish(self, name, file, content_type):
        upload = self._sign('upload', name)
        request = urllib.request.Request(upload['uploadUrl'], data=file.read_bytes(), method='PUT',
                                         headers={'Content-Type': content_type,
                                                  'Cache-Control': f'max-age={LINK_SECONDS}'})
        with self.opener.open(request, timeout=300):
            pass
        return self._sign('sign', name)['url']


def evidence_folder(evidence):
    """The run's results/video folder, only when it is a real folder inside the evidence."""
    try:
        root = Path(evidence).resolve(strict=True)
        folder = (root / 'results' / 'video').resolve(strict=True)
    except (OSError, RuntimeError):
        return None
    return folder if folder == root / 'results' / 'video' and folder.is_dir() else None


def recording(directory, name, suffixes):
    """A file the rig recorded: a plain name with an expected media extension, a regular
    file (never a link) directly inside `directory`, and not empty or oversized."""
    if directory is None or not isinstance(name, str) or not FILE_NAME.fullmatch(name):
        return None
    suffix = Path(name).suffix
    if Path(name).name != name or suffix not in suffixes or suffix not in MEDIA_BYTES:
        return None
    path = Path(directory) / name
    try:
        if path.is_symlink() or not path.is_file():
            return None
        if path.resolve(strict=True).parent != Path(directory).resolve(strict=True):
            return None
        size = path.stat().st_size
    except (OSError, RuntimeError):
        return None
    return path if 0 < size <= MEDIA_BYTES[suffix] else None


def unit_name(variant):
    """A rig unit's variant as the comment may show it (r2, v1, 16mb), or '?'."""
    return variant if isinstance(variant, str) and VARIANT.fullmatch(variant) else '?'


def unit_label(variant):
    """The public name of a rig unit, such as "R2 bench unit": never its device ID."""
    name = unit_name(variant)
    return f'{name.upper()} bench unit' if name != '?' else 'Bench unit'


def ffmpeg(*args):
    subprocess.run(['ffmpeg', '-hide_banner', '-loglevel', 'error', '-y', *args], check=True)


def duration(video):
    out = subprocess.run(['ffprobe', '-v', 'error', '-show_entries', 'format=duration', '-of', 'csv=p=0',
                          str(video)], capture_output=True, text=True, check=True).stdout
    return float(out.strip() or 0)


def preview(video, target, length=PREVIEW_SECONDS, sizes=PREVIEW_SIZES):
    """Speed the whole recording up to a short looping GIF, shrinking until it fits."""
    speed = max(1.0, duration(video) / length)
    for fps, size in sizes:
        scale = f"scale='if(gt(iw,ih),{size},-2)':'if(gt(iw,ih),-2,{size})':flags=lanczos"
        ffmpeg('-i', str(video), '-filter_complex',
               f'setpts=PTS/{speed:.3f},fps={fps},{scale},split[a][b];'
               '[a]palettegen=max_colors=96:stats_mode=diff[p];[b][p]paletteuse=dither=bayer:bayer_scale=4',
               '-loop', '0', str(target))
        if target.stat().st_size <= MAX_GIF_BYTES:
            return speed
    raise RuntimeError('preview GIF is too large')


def web_video(video, target, height=540, crf=30):
    ffmpeg('-i', str(video), '-an', '-vf', f'scale=-2:min(ih\\,{height})', '-c:v', 'libx264', '-preset', 'veryfast',
           '-crf', str(crf), '-pix_fmt', 'yuv420p', '-movflags', '+faststart', str(target))


def load(path):
    try:
        return json.loads(path.read_text(encoding='utf-8-sig'))
    except (OSError, ValueError):
        return None


def seconds(value):
    return f'{value:.0f} s' if isinstance(value, (int, float)) else '—'


def cell(value, limit=300):
    """Text from the rig's evidence as part of one table cell or line: no markup, links, mentions or breaks."""
    text = ' '.join(str(value).split())
    if len(text) > limit:
        text = text[:limit - 1] + '…'
    for old, new in (('\\', '\\\\'), ('|', '\\|'), ('&', '&amp;'), ('<', '&lt;'), ('>', '&gt;'), ('"', '&quot;'),
                     ('`', "'"), ('[', '\\['), (']', '\\]'), ('*', '\\*'), ('_', '\\_'), ('@', '@\u200b'),
                     ('://', ':\u200b//')):
        text = text.replace(old, new)
    return text


def clock(value):
    """Seconds as m:ss, or a dash."""
    if not isinstance(value, (int, float)) or isinstance(value, bool) or value < 0:
        return '—'
    return f'{int(value) // 60}:{int(value) % 60:02d}'


def video_time(moment, segments):
    """Where a moment of the recording is in the finished video, which hurries through waits.

    segments: the manifest's [dict(start, end, speed)] in recording time; without them the two are the same.
    """
    if not isinstance(moment, (int, float)) or isinstance(moment, bool):
        return None
    if not isinstance(segments, list) or not segments:
        return moment
    at = 0.0
    for part in segments:
        try:
            start, end, speed = float(part['start']), float(part['end']), float(part['speed'])
        except (KeyError, TypeError, ValueError):
            return None
        if speed <= 0 or end < start:
            return None
        if moment < end:
            return at + max(0.0, moment - start) / speed
        at += (end - start) / speed
    return at


def device_steps(device):
    """The steps a run reported, well formed ones only."""
    steps = device.get('steps') if isinstance(device, dict) else None
    return [step for step in steps if isinstance(step, dict) and isinstance(step.get('title'), str)
            and step.get('status') in STEP_RESULTS] if isinstance(steps, list) else []


def step_detail(step):
    parts = []
    settings = step.get('settings')
    if isinstance(settings, dict):
        sent = [f"{key} {cell(settings[key], 24)}" + ('' if key == 'pattern' else ' %')
                for key in SETTING_ORDER if isinstance(settings.get(key), (int, str)) and settings.get(key) != '']
        if sent:
            parts.append('sent ' + ', '.join(sent))
    if step.get('detail'):
        parts.append(cell(step['detail']))
    return '; '.join(parts) or '—'


def steps_section(device, segments, in_video):
    """One row per step of a device's run: what ran, its result, what was checked and where it is in the video."""
    steps = device_steps(device)
    if not steps:
        return []
    label = unit_label(device.get('variant'))
    counted = [step for step in steps if step['status'] != 'skipped']
    passed = sum(step['status'] == 'passed' for step in steps)
    failed = [step for step in steps if step['status'] in ('failed', 'running')]
    reported = [step for step in steps if step['status'] == 'warning']
    summary = f'{passed} of {len(steps)} steps passed'
    if failed:
        summary += '; failed at **' + cell(failed[0]['title'], 80) + '**'
    if len(steps) - len(counted):
        summary += f'; {len(steps) - len(counted)} not run'
    if reported:
        summary += f'; {len(reported)} reported without failing the run'
    lines = ['', f'### What the {label} did', '', summary + '.', '',
             '| # | Step | Result | What was checked |' + (' In the video |' if in_video else ''),
             '|---|---|---|---|' + ('---|' if in_video else '')]
    for number, step in enumerate(steps, 1):
        row = f"| {number} | {cell(step['title'], 80)} | {STEP_RESULTS[step['status']]} | {step_detail(step)} |"
        if in_video:
            # A check judged over the whole run has no moment of its own.
            moment = None if step.get('pace') == 'check' else video_time(step.get('started'), segments)
            row += f' {clock(moment)} |'
        lines.append(row)
    return lines


def controller_section(devices, controller, photographs):
    """The controller's screen: what the run found, and the photographs it took."""
    if not isinstance(controller, dict):
        return []
    lines = ['', '### Controller screen', '']
    found = next((step for device in devices for step in device_steps(device) if step.get('key') == 'controller'), None)
    if found:
        lines.append(f"{STEP_RESULTS[found['status']].split()[0]} {cell(found.get('detail') or found['title'])}")
    elif not photographs:
        lines.append('The controller was not photographed in this run.')
    images = [f'<img src="{url}" width="200" alt="{cell(label, 60)}" title="{cell(label, 60)}">'
              for label, url in photographs]
    if images:
        lines += ['', ' '.join(images), '',
                  'Photographed while the carriage rested: ' + ', '.join(cell(label, 60) for label, _ in photographs)
                  + '.']
    return lines


def device_detail(device):
    parts = []
    if device.get('error'):
        parts.append(device['error'])
    if device.get('heartbeats') is not None:
        parts.append(f"{device['heartbeats']} heartbeats")
    if device.get('soak_seconds'):
        parts.append(f"{seconds(device['soak_seconds'])} stable")
    return '; '.join(parts) or '—'


FLAG_ICONS = {'red': '🚩', 'warning': '⚠️'}
SPARKS = '▁▂▃▄▅▆▇█'


def size(count):
    if not isinstance(count, (int, float)):
        return '—'
    if count >= 1024 * 1024:
        return f'{count / (1024 * 1024):.1f} MB'
    return f'{count / 1024:.1f} KB' if count >= 1024 else f'{count:.0f} B'


def number(value, unit='', digits=1):
    return f'{value:.{digits}f}{unit}' if isinstance(value, (int, float)) else '—'


def sparkline(values, width=40):
    """One character per sample, lowest value lowest; long runs are thinned to fit."""
    values = [v for v in values if isinstance(v, (int, float))]
    if len(values) < 2:
        return ''
    step = max(1, -(-len(values) // width))
    values = [min(values[i:i + step]) for i in range(0, len(values), step)]
    low, high = min(values), max(values)
    span = (high - low) or 1
    return ''.join(SPARKS[min(len(SPARKS) - 1, int((v - low) / span * (len(SPARKS) - 1) + 0.5))] for v in values)


def memory_rows(memory):
    rows = []
    for name, pool in (('Internal RAM', memory.get('internal')), ('PSRAM', memory.get('external'))):
        if not pool:
            continue
        rows.append(f"| {name} ({size(pool.get('total'))}) | {size(pool.get('free_min'))} "
                    f"| {size(pool.get('largest_min'))} | {size(pool.get('low_water'))} "
                    f"| {number(pool.get('used_peak_percent'), ' %', 0)} "
                    f"| {number(pool.get('fragmentation_peak_percent'), ' %', 0)} |")
    return rows


VERDICT_ICONS = {'passed': '✅', 'warning': '⚠️', 'red': '🚩'}


def frame_verdict(row):
    """What a mode is held to and how it did. A page that draws on change is judged on frame time."""
    expected, verdict = row.get('expected_fps'), row.get('verdict')
    if expected is None:
        return 'not judged'
    basis = f'≥ {expected} fps' if row.get('steady') else f'≤ {1000.0 / expected:.1f} ms a frame'
    if verdict not in VERDICT_ICONS:
        return f'{basis} (drew too little to judge)'
    return f'{basis} {VERDICT_ICONS[verdict]}'


def device_performance(label, performance):
    """The memory, task and frame-rate figures of one device as Markdown lines."""
    if not performance.get('reported'):
        return [f'**{label}** — this build prints no performance telemetry, so nothing was measured.']
    flags = performance.get('flags') or []
    red = sum(f.get('level') == 'red' for f in flags)
    warnings = len(flags) - red
    summary = ', '.join(part for part in (
        f"🚩 {red} red flag{'s' if red != 1 else ''}" if red else '',
        f"⚠️ {warnings} warning{'s' if warnings != 1 else ''}" if warnings else '') if part) or '✅ within budget'
    lines = [f'**{label}** — {summary}']
    if flags:
        lines.append('')
        lines += [f"- {FLAG_ICONS.get(f.get('level'), '⚠️')} {f.get('message', '')}" for f in flags[:20]]
        if len(flags) > 20:
            lines.append(f'- and {len(flags) - 20} more in `results.json`')
    memory = performance.get('memory') or {}
    rows = memory_rows(memory)
    if rows:
        lines += ['', '| Memory | Lowest free | Smallest largest block | Low-water mark | Peak use | Peak fragmentation |',
                  '|---|---|---|---|---|---|', *rows]
        series = memory.get('series') or []
        free = [point[1] for point in series if isinstance(point, list) and len(point) > 1]
        chart = sparkline(free)
        if chart:
            lines += ['', f"Free internal RAM over the run ({len(free)} samples, {size(free[0])} at the start, "
                          f"{size(free[-1])} at the end): `{chart}`"]
    frames = performance.get('frames') or []
    if frames:
        lines += ['', '| Screen mode | Frames | Drawing for | Average | Slowest 5 s | Longest gap | Draw time, average / longest | Expected |',
                  '|---|---|---|---|---|---|---|---|']
        for row in frames[:12]:
            draw = (f"{number(row.get('draw_average_ms'), ' ms', 2)} / {number(row.get('draw_max_ms'), ' ms', 2)}"
                    if row.get('draw_average_ms') is not None else '—')
            lines.append(f"| `{row.get('mode', '?')}` | {row.get('frames', 0)} | {number(row.get('active_seconds'), ' s')} "
                         f"| {number(row.get('fps_average'), ' fps')} | {number(row.get('fps_slowest_window'), ' fps')} "
                         f"| {number(row.get('gap_max_ms'), ' ms')} | {draw} | {frame_verdict(row)} |")
    else:
        lines += ['', 'No page was redrawn during the run, so there is no frame rate to report.']
    missing = performance.get('unexercised') or []
    if missing:
        lines += ['', 'Not exercised on the rig in this run: ' + ', '.join(
            f"{item.get('label', '?')} (≥ {item.get('expected_fps', '?')} fps)" for item in missing) + '.']
    tasks = performance.get('tasks') or []
    if tasks:
        lines += ['', f'<details><summary>Task stacks ({len(tasks)})</summary>', '',
                  '| Task | Stack | Peak use | Never used |', '|---|---|---|---|']
        lines += [f"| `{t.get('name', '?')}` | {size(t.get('stack'))} | {number(t.get('used_percent'), ' %', 0)} "
                  f"| {size(t.get('unused_min'))} |" for t in tasks]
        lines += ['', '</details>']
    return lines


def performance_section(devices, labels=None):
    """Memory, task stacks and frame rates for every device the rig measured."""
    labels = labels or {}
    measured = [d for d in devices if isinstance(d.get('performance'), dict)]
    lines = ['', '### Memory, task stacks and frame rate', '']
    if not measured:
        if not any(d.get('variant') != 'preflight' for d in devices):
            return []
        return lines + ['The harness installed on the rig does not record performance evidence yet, '
                        'so no memory or frame-rate figures were taken in this run.']
    if any(d['performance'].get('enforced') for d in measured):
        lines += ['Red flags fail the run for this product.', '']
    else:
        lines += ['Recorded for review: these figures do not change the result of the run.', '']
    for index, device in enumerate(measured):
        variant = device.get('variant', '?')
        if index:
            lines.append('')
        lines += device_performance(labels.get(variant, variant), device['performance'])
    return lines


def guard_section(guard, media):
    if not guard:
        return []
    lines = ['', '### OSSM RS-485 safety guard', '']
    before, after = guard.get('before') or {}, guard.get('after') or {}
    lines.append(f"- Before flashing: {guard.get('preflight', 'not checked')}")
    lines.append(f"- Motor control during the run: {guard.get('motion', 'latched off')}")
    faults = guard.get('faults') or []
    lines.append(f"- Guard faults during the run: {len(faults)}" + (
        ' — ' + '; '.join(f.get('reason', '?') for f in faults[:5]) if faults else ''))
    contacts = guard.get('contacts') or []
    if contacts:
        lines.append('- Hard-stop contacts: ' + ', '.join(str(c) for c in contacts))
    if after:
        lines.append(f"- After the run: rail {'latched off' if (after.get('rail') or {}).get('critical') else 'enabled'}, "
                     f"guard {'safe' if after.get('safe') else 'NOT safe'}")
    images = [f'<img src="{url}" width="360" alt="{label}">' for label, url in media]
    if images:
        lines += ['', ' '.join(images)]
    return lines


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--evidence', type=Path, required=True)
    parser.add_argument('--pr', required=True)
    parser.add_argument('--hardware-result', required=True)
    args = parser.parse_args()
    repository, run_id = os.environ['GITHUB_REPOSITORY'], os.environ['GITHUB_RUN_ID']
    attempt, sha = os.environ['GITHUB_RUN_ATTEMPT'], os.environ['GITHUB_SHA']
    server = os.environ.get('GITHUB_SERVER_URL', 'https://github.com')
    run_url = f'{server}/{repository}/actions/runs/{run_id}/attempts/{attempt}'

    results = load(args.evidence / 'results' / 'results.json') or {}
    manifest = load(args.evidence / 'results' / 'video' / 'manifest.json') or {}
    guard = load(args.evidence / 'results' / 'rs485-guard.json')
    devices = results.get('devices') or []
    product = manifest.get('product') or next((d.get('product') for d in devices if d.get('product')), '')
    passed = args.hardware_result == 'success' and devices and all(d.get('status') == 'passed' for d in devices)
    headline = 'passed' if passed else 'cancelled' if args.hardware_result == 'cancelled' else 'failed'
    icon = ICONS.get(headline, '⚠️')

    notes, media = [], {}
    storage = None
    rail = manifest.get('layout') == 'rail'
    controller = manifest.get('controller') if isinstance(manifest.get('controller'), dict) else None
    if manifest.get('views') or manifest.get('context') or controller:
        try:
            storage = Storage(os.environ.get('EVIDENCE_ENVIRONMENT') or None)
        except Exception as error:  # noqa: BLE001 - the result comment must still post
            notes.append(f'Video storage unavailable: {error}')
            storage = None
    with tempfile.TemporaryDirectory() as temp:
        temp = Path(temp)
        recordings = evidence_folder(args.evidence)
        for view in manifest.get('views') or []:
            if not storage or not isinstance(view, dict):
                continue
            label = unit_label(view.get('variant'))
            source = recording(recordings, view.get('file'), ('.mp4',))
            if not source:
                notes.append(f'Skipped the {label} video: not a recording in the run\'s evidence folder.')
                continue
            name = source.stem
            try:
                gif, mp4 = temp / f'{name}.gif', temp / f'{name}.mp4'
                if rail:
                    speed = preview(source, gif, RAIL_PREVIEW_SECONDS, RAIL_PREVIEW_SIZES)
                    web_video(source, mp4, 720, 27)
                else:
                    speed = preview(source, gif)
                    web_video(source, mp4)
                media[view.get('variant')] = dict(
                    gif=storage.publish(f'{name}.gif', gif, 'image/gif'),
                    mp4=storage.publish(f'{name}.mp4', mp4, 'video/mp4'),
                    speed=speed, length=duration(source), label=label)
            except Exception as error:  # noqa: BLE001
                notes.append(f'Could not publish the {label} video: {error}')
        context = []
        for item in manifest.get('context') or []:
            if not storage or not isinstance(item, dict):
                continue
            source = recording(recordings, item.get('file'), ('.jpg', '.jpeg'))
            if not source:
                notes.append('Skipped a still: not an image in the run\'s evidence folder.')
            else:
                try:
                    context.append((item.get('label', source.stem),
                                    storage.publish(source.name, source, 'image/jpeg')))
                except Exception as error:  # noqa: BLE001
                    notes.append(f"Could not publish {source.name}: {error}")
        photographs = []
        shots = (controller or {}).get('photographs')
        for item in (shots if isinstance(shots, list) else [])[:MAX_PHOTOGRAPHS]:
            if not storage or not isinstance(item, dict):
                continue
            source = recording(recordings, item.get('file'), ('.jpg', '.jpeg'))
            if not source:
                notes.append('Skipped a controller photograph: not an image in the run\'s evidence folder.')
                continue
            try:
                label = f"{item.get('label', 'controller')} ({clock(video_time(item.get('t'), manifest.get('segments')))})"
                photographs.append((label, storage.publish(source.name, source, 'image/jpeg')))
            except Exception as error:  # noqa: BLE001
                notes.append(f"Could not publish {source.name}: {error}")

    lines = [f'<!-- rad-hil-evidence run={run_id} attempt={attempt} -->',
             f'## {icon} Hardware validation {headline}' + (f' — {PRODUCTS.get(product, product)}' if product else ''),
             '',
             f'Merge commit `{sha[:12]}` on the Test Rig · [workflow run]({run_url})', '']
    if devices:
        lines += ['| Device | Result | Detail | Video |', '|---|---|---|---|']
        for device in devices:
            variant = device.get('variant', '?')
            item = media.get(variant)
            label = unit_label(variant)
            video = f"[MP4, {seconds(item['length'])}]({item['mp4']})" if item else '—'
            status = device.get('status', 'failed')
            # The fixture's device ID stays in the run's artifact, out of the public comment:
            # a unit is named by its variant only.
            lines.append(f"| {label} | {ICONS.get(status, '⚠️')} {status} "
                         f"| {device_detail(device)} | {video} |")
    else:
        lines.append(f'The rig produced no device results (hardware job: {args.hardware_result}).')
    for device in devices:
        lines += steps_section(device, manifest.get('segments'), rail and device.get('variant') in media)
    for variant, item in media.items():
        if rail:
            lines += ['', f"**{item['label']}** — the rail camera with the run's test data beside it: the step, the "
                          'settings sent, what the device reports, internal RAM and the carriage position. Waits '
                          '(flashing, the idle soak, the rests between modes) play 8× faster in the '
                          f"[video]({item['mp4']}); this preview plays the whole video at {item['speed']:.0f}× speed."]
        else:
            lines += ['', f"**{item['label']}** — whole run at {item['speed']:.0f}× speed; the clock in the corner is "
                          'seconds since recording started.']
        lines += ['', f'<img src="{item["gif"]}" alt="{item["label"]} on the rig">']
    lines += controller_section(devices, controller, photographs)
    events = manifest.get('events') or []
    if events:
        lines += ['', '<details><summary>Timeline</summary>', '', '| Video time | Device | Event |', '|---|---|---|']
        for e in events:
            # A composed video hurries through waits; the rig then gives each event its time in the video.
            when = e.get('video', e.get('t', 0))
            when = when if isinstance(when, (int, float)) else 0
            name = e.get('variant') if e.get('variant') == 'camera' else unit_name(e.get('variant'))
            lines.append(f"| {when:.0f} s | {name} | {cell(e.get('event', ''), 200)} |")
        lines += ['', '</details>']
    try:
        lines += performance_section(devices, {variant: item['label'] for variant, item in media.items()})
    except Exception as error:  # noqa: BLE001 - the result comment must still post
        notes.append(f'Could not show the memory and frame-rate figures: {error}')
    lines += guard_section(guard, context)
    if not manifest:
        notes.append('The rig did not record video for this run.')
    elif manifest.get('error'):
        notes.append(f"Recording problem on the rig: {manifest['error']}")
    if notes:
        lines += ['', *[f'> {note}' for note in notes]]
    lines += ['', 'Full logs and the original recordings are in the `hardware-evidence` artifact of the run.']
    body = '\n'.join(lines) + '\n'

    marker = lines[0]
    comments = subprocess.run(['gh', 'api', '--paginate', f'repos/{repository}/issues/{args.pr}/comments',
                               '--jq', f'.[] | select(.body | startswith("{marker}")) | .id'],
                              capture_output=True, text=True, check=True).stdout.split()
    payload = json.dumps({'body': body})
    target = (['--method', 'PATCH', f'repos/{repository}/issues/comments/{comments[0]}'] if comments
              else ['--method', 'POST', f'repos/{repository}/issues/{args.pr}/comments'])
    subprocess.run(['gh', 'api', *target, '--input', '-'], input=payload, text=True, check=True,
                   stdout=subprocess.DEVNULL)
    print(body)
    return 0


if __name__ == '__main__':
    sys.exit(main())
