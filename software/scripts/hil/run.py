"""Installed harness: verify allowlisted devices before writing any flash."""
from __future__ import annotations
import argparse
from concurrent.futures import ThreadPoolExecutor
from contextlib import contextmanager, ExitStack
from datetime import datetime, timezone
import json
import ipaddress
import os
from pathlib import Path
import re
import struct
import subprocess
import sys
import tempfile
import time
import xml.etree.ElementTree as ET

from bundle import validate, partition_rows
from catalog import PRODUCTS, REPOSITORIES, installed_layout_allowed, policy, regions, physical_flash_allowed
from monitor import HAT_PREFIX, Monitor, PREFIX, parse_hat_status
from ossm_guard import COUNTS_PER_MM, GuardWatch
from ossm_play import OssmPlay
from perf import PERF_PREFIX, PerfLog, safe_perf
from public import public, public_error, public_record, public_result
from runlog import RunLog
from video import Recorder


# A pull-request run waits this long for the rig watchdog to free a fixture.
PRIORITY_WAIT_S = 300.0


def _note(path, **data):
    """Best-effort sidecar beside a fixture lock; the OS lock alone decides ownership."""
    try:
        path.write_text(json.dumps(data), encoding='utf-8')
    except OSError:
        pass


def _forget(path):
    try:
        path.unlink()
    except OSError:
        pass


@contextmanager
def rig_lock(path, *, priority=False, owner='manual', wait_s=0.0):
    """Hold one physical fixture for the duration of the block.

    Pull-request runs pass priority=True and take precedence. Finding the
    fixture taken, such a run leaves <lock>.preempt; the rig watchdog then
    terminates the holder named in <lock>.holder unless that holder is itself a
    pull-request run, and the run waits up to wait_s for the lock. Everything
    else fails at once, as before.
    """
    path.parent.mkdir(parents=True, exist_ok=True)
    holder = path.with_name(path.name + '.holder')
    preempt = path.with_name(path.name + '.preempt')
    with path.open('a+b') as stream:
        stream.seek(0)
        if os.fstat(stream.fileno()).st_size == 0:
            stream.write(b'\0'); stream.flush()
        deadline = time.monotonic() + wait_s
        announced = False
        try:
            while True:
                stream.seek(0)
                try:
                    if os.name == 'nt':
                        import msvcrt
                        msvcrt.locking(stream.fileno(), msvcrt.LK_NBLCK, 1)
                    else:
                        import fcntl
                        fcntl.flock(stream, fcntl.LOCK_EX | fcntl.LOCK_NB)
                    break
                except OSError as error:
                    if not priority or time.monotonic() >= deadline:
                        raise RuntimeError('another process owns this physical fixture') from error
                    if not announced:
                        _note(preempt, pid=os.getpid(), owner=owner, since=time.time())
                        announced = True
                    time.sleep(0.5)
        finally:
            if announced:
                _forget(preempt)
        _note(holder, pid=os.getpid(), owner=owner, priority=priority, since=time.time())
        try:
            yield
        finally:
            _forget(holder)
            stream.seek(0)
            if os.name == 'nt':
                msvcrt.locking(stream.fileno(), msvcrt.LK_UNLCK, 1)
            else:
                fcntl.flock(stream, fcntl.LOCK_UN)


def load_fixture(path, repository):
    data = json.loads(path.read_text(encoding='utf-8-sig'))
    if data.get('schema') != 1:
        raise ValueError('unsupported fixture schema')
    product = REPOSITORIES[repository]
    devices = data.get('products', {}).get(product, {})
    expected = set(PRODUCTS[product]['variants'])
    if product == 'ossm':
        if len(devices) != 1 or not set(devices) <= expected:
            raise ValueError('OSSM fixture must name exactly one measured capacity')
    elif set(devices) != expected:
        raise ValueError('fixture does not cover every required variant')
    identities, selectors = set(), set()
    for variant, device in devices.items():
        spec = policy(repository, variant)
        if (not re.fullmatch('[0-9A-F]{12}', device.get('device_id', ''))
                or sum(bool(device.get(k)) for k in ('usb_serial', 'usb_location')) != 1
                or any(type(device.get(k)) is not int for k in ('usb_vid', 'usb_pid'))
                or not physical_flash_allowed(spec, device.get('flash_bytes'), device.get('allow_larger_flash', False))
                or device.get('chip') != spec['chip'] or device.get('product') != product
                or device.get('psram') != spec['psram'] or device.get('enrolled') is not True):
            raise ValueError('unverified or incompatible fixture identity: '+variant)
        selector = (device['usb_vid'], device['usb_pid'], device.get('usb_serial'), device.get('usb_location'))
        if device['device_id'] in identities or selector in selectors:
            raise ValueError('fixture identities must be unique')
        identities.add(device['device_id']); selectors.add(selector)
    return devices


def usb_path(location):
    """Physical hub/port path of a USB location, without the interface suffix.

    Windows reports the same port as '1-4.3.4.2' or '1-4.3.4.2:x.0' depending on
    how the device enumerated at boot. The path identifies the socket; the
    suffix names an interface of whatever is plugged into it.
    """
    return location.split(':', 1)[0] if isinstance(location, str) else location


def find_port(device):
    from serial.tools import list_ports
    matches = [p.device for p in list_ports.comports()
               if p.vid == device['usb_vid'] and p.pid == device['usb_pid']
               and (p.serial_number == device['usb_serial'] if device.get('usb_serial')
                    else usb_path(p.location) is not None
                    and usb_path(p.location) == usb_path(device['usb_location']))]
    if len(matches) != 1:
        raise RuntimeError('expected exactly one USB identity match')
    return matches[0]


def esptool(port, spec, args, log, timeout=90, after='no_reset'):
    command = [sys.executable, '-m', 'esptool', '--chip', spec['chip'], '--port', port,
               '--baud', '460800', '--after', after, *args]
    completed = subprocess.run(command, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                               text=True, encoding='utf-8', errors='replace', timeout=timeout)
    log.write(public(completed.stdout)); log.flush()
    if completed.returncode:
        raise RuntimeError('esptool failed: '+args[0])
    return completed.stdout


def answered_mac(output):
    macs = re.findall(r'MAC:\s*([0-9a-fA-F:]{17})', output)
    return macs[-1].replace(':', '').upper() if macs else None


def park(device, spec, log):
    """Hold an enrolled board in its ROM loader (no pulses, no radio) and check it answered."""
    if answered_mac(esptool(find_port(device), spec, ['read_mac'], log)) != device['device_id']:
        raise RuntimeError('the board on the enrolled port did not answer with its factory MAC')


RADAR = 'researchanddesire/radr'


def enrolled_radar(fixture):
    """The rig's Radar fixture, or None where it is not enrolled."""
    try:
        return next(iter(load_fixture(fixture, RADAR).values()))
    except (KeyError, ValueError, OSError, StopIteration):
        return None


class RadarHold:
    """Keep the rig's Radar in its ROM loader for a whole OSSM run.

    A running Radar connects to a booting OSSM over BLE and asks for a mode,
    which starts a second homing that the RS-485 guard latches on. At the end
    every OSSM is parked in its ROM loader first, so the Radar, reset into its
    application afterwards, has nothing to connect to. If an OSSM cannot be
    parked, the Radar stays held.
    """
    FAILURES = (RuntimeError, OSError, subprocess.SubprocessError)

    def __init__(self, radar, ossm, repository, output, event):
        self.radar, self.ossm, self.repository = radar, ossm, repository
        self.log_path = output/'radar-hold.log'
        self.event = event
        self.attempted = self.done = False
        self.record = dict(enrolled=True, held=False, ossm_parked=False, released=False, errors=[])

    def hold(self):
        self.attempted = True
        with self.log_path.open('a', encoding='utf-8') as log:
            park(self.radar, policy(RADAR, 'r8'), log)
        self.record['held'] = True
        self.event('radr', 'held in its ROM loader so it cannot connect to the OSSM')

    def release(self):
        """Idempotent and never raises, so the rest of the cleanup still runs."""
        if self.done or not self.attempted:
            return
        self.done = True
        with self.log_path.open('a', encoding='utf-8') as log:
            try:
                for variant, device in self.ossm.items():
                    park(device, policy(self.repository, variant), log)
                    self.event(variant, 'parked in its ROM loader before the Radar was released')
                self.record['ossm_parked'] = True
            except self.FAILURES as error:
                self.record['errors'].append(f'OSSM not parked, so the Radar stays held: {public_error(error)}')
                self.event('radr', 'left in its ROM loader: the OSSM could not be parked')
                return
            try:
                esptool(find_port(self.radar), policy(RADAR, 'r8'), ['read_mac'], log, after='hard_reset')
                self.record['released'] = True
                self.event('radr', 'released into its application')
            except self.FAILURES as error:
                self.record['errors'].append(f'Radar not reset into its application: {public_error(error)}')


def probe(port, spec, device, log):
    result = esptool(port, spec, ['flash_id'], log)
    macs = re.findall(r'MAC:\s*([0-9a-fA-F:]{17})', result)
    sizes = re.findall(r'Detected flash size:\s*(\d+)MB', result)
    if not macs or macs[-1].replace(':', '').upper() != device['device_id']:
        raise RuntimeError('factory MAC mismatch; refusing to write')
    if not sizes or int(sizes[-1])*1024*1024 != device['flash_bytes']:
        raise RuntimeError('measured physical flash capacity mismatch')
    with tempfile.TemporaryDirectory(prefix='rad-hil-probe-') as temp:
        temp = Path(temp)
        if spec['psram']:
            path = temp/'efuse.bin'
            esptool(port, spec, ['dump_mem', '0x6000703c', '32', str(path)], log)
            content = path.read_bytes()
            if len(content) != 32:
                raise RuntimeError('invalid eFuse dump')
            repeat, word4, word5 = (struct.unpack_from('<I', content, n)[0] for n in (0, 24, 28))
            capacity = (((word5 >> 19) & 1) << 2) | ((word4 >> 3) & 3)
            power = (repeat >> 8) & 1
            detected = 'r2' if power == 0 and capacity in (1, 2) else 'r8' if power == 1 and capacity == 1 else 'unknown'
            if detected != spec['psram']:
                raise RuntimeError('PSRAM eFuse identity mismatch')
        path = temp/'partitions.bin'
        esptool(port, spec, ['read_flash', '0x8000', '0x1000', str(path)], log)
        # Never overwrite an existing layout implicitly. Enrollment/migration
        # is a separate reviewed operation that preserves persistent storage.
        if not installed_layout_allowed(spec, partition_rows(path.read_bytes()), device.get('allow_larger_flash', False)):
            raise RuntimeError('installed partition layout differs; enrollment/migration required')


def flash(port, spec, device, bundle, log):
    command = [sys.executable, '-I', '-u', str(Path(__file__).with_name('write.py')),
               '--port', port, '--repository', spec['repository'], '--variant', spec['variant'],
               '--device-id', device['device_id'], '--bundle', str(bundle)]
    command += ['--physical-flash-bytes', str(device['flash_bytes'])]
    if device.get('allow_larger_flash') is True:
        command.append('--allow-larger-flash')
    output = b''
    try:
        completed = subprocess.run(command, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, timeout=240)
        output = completed.stdout
    except subprocess.TimeoutExpired as error:
        output = error.stdout or b''
        raise RuntimeError('flashing timed out; no retry is permitted') from error
    finally:
        # Through the filter first: esptool prints the board's factory MAC.
        log.write(public(output.decode('utf-8', 'replace').replace('\r\n', '\n'))); log.flush()
    if completed.returncode:
        raise RuntimeError('verified flash failed; no retry is permitted')


# Ordinary production health lines (always compiled in) and the staging-only
# RAD_HEALTH line. Only these fields, with these shapes, are kept in logs.
PRODUCTION_PREFIXES = ('LKBX_HEALTH ', 'OSSM_HEALTH ', 'DTT_HEALTH ', 'RADR_HEALTH ')
TRACKS = 'staging|main'
HEALTH_FIELDS = {
    PREFIX: (
        {'event': 'boot|heartbeat', 'product': 'lockbox|dtt|ossm|radr',
         'variant': 'r2|r8|v1|v2|4mb|16mb', 'build_sha': '[0-9a-f]{40}',
         'image_sha256': '[0-9a-f]{64}', 'device_id': '[0-9A-F]{12}', 'track': TRACKS},
        {'boot_id', 'uptime_ms', 'schema', 'flash_bytes', 'app_age_ms', 'network_age_ms', 'disconnects',
         'ram_free', 'ram_largest', 'ram_min'},
        {'ready', 'wifi', 'bench_wifi', 'internet', 'network_probe_deferred', 'mqtt', 'ble'}),
    'production': (
        {'event': 'boot|wifi_connected|mqtt_connected|cloud_ok|heartbeat',
         'variant': 'r2|r8|v1|v2|4mb|16mb', 'build_sha': '[0-9a-f]{40}',
         'image_sha256': '[0-9a-f]{64}', 'device_id': '[0-9A-F]{12}', 'track': TRACKS,
         'hat_mode': 'auto|off',
         # The factory device ID from eFuse, or the state of a board without one.
         'factory_id': '[0-9A-F]{4}-[0-9A-F]{4}-[0-9A-F]{4}|none|foreign|unreadable',
         # A broker URL without credentials, as the firmware configures it.
         'broker': r'mqtts?://[a-z0-9.-]+(?::[0-9]{1,5})?'},
        {'boot_id', 'uptime_ms', 'reset_reason', 'menu_age_ms', 'ram_free', 'ram_largest'},
        {'main_menu', 'hat', 'homed'}),
}


# The OSSM's own line when a Bluetooth client's link closes.
BLE_CLOSED = re.compile(r'Client disconnected: \S+, reason: (-?\d{1,5})\b')


def _safe_health(line, prefix, fields):
    patterns, numeric, boolean = fields
    try:
        record = json.loads(line.split(prefix, 1)[1])
        def safe_value(key, value):
            if key in patterns:
                return isinstance(value, str) and re.fullmatch(patterns[key], value)
            if key in numeric:
                return type(value) is int and 0 <= value < 2**64
            if key in boolean:
                return type(value) is bool
            if key == 'ip' and isinstance(value, str):
                ipaddress.IPv4Address(value)
                return True
            return False
        if isinstance(record, dict) and all(safe_value(k, v) for k, v in record.items()):
            return public(prefix+json.dumps(public_record(record), separators=(',', ':')))
    except ValueError:
        pass
    return '[malformed or unexpected health record redacted]'


def safe_line(line):
    # Staging Trainer diagnostics contain only fixed application state names.
    states = {'init', 'init.idle', 'init.preflight', 'pairing', 'play',
              'play.bad_health_check', 'play.begin', 'play.calibration.max',
              'play.calibration.min', 'play.details.segment', 'play.details.session',
              'play.details.toy', 'play.failed', 'play.fetchSettings', 'play.final',
              'play.grade', 'play.idle', 'play.loadSettings', 'play.preflight',
              'play.ready', 'play.threestrikes', 'provisioning', 'provisioning.done',
              'provisioning.error', 'provisioning.update_error',
              'provisioning.wifiSettings', 'update', 'wifiSettings'}
    if line.startswith('RAD_STATE ') and line[10:] in states:
        return line
    if line.startswith(HAT_PREFIX):
        hat = parse_hat_status(line)
        try:
            data = json.loads(line[len(HAT_PREFIX):])
        except ValueError:
            data = None
        mode = data.get('mode') if isinstance(data, dict) else None
        if hat is not None:
            if mode in ('auto', 'off'):
                hat['mode'] = mode
            return HAT_PREFIX+json.dumps(hat, separators=(',', ':'))
        # The OSSM's reply to `hat auto` / `hat off`.
        if isinstance(data, dict) and mode in ('auto', 'off') and data == {'mode': mode, 'applies': 'next_boot'}:
            return HAT_PREFIX+json.dumps(data, separators=(',', ':'))
        return '[malformed or unexpected HAT record redacted]'
    # Retain the structured, credential-free health protocols.
    # Normal firmware logs may contain request bodies, Wi-Fi keys or pairing codes.
    if PERF_PREFIX in line:
        return safe_perf(line)
    if PREFIX in line:
        return _safe_health(line, PREFIX, HEALTH_FIELDS[PREFIX])
    for prefix in PRODUCTION_PREFIXES:
        if prefix in line:
            return _safe_health(line, prefix, HEALTH_FIELDS['production'])
    # Why a Bluetooth link closed: NimBLE's reason number, never the peer's address.
    closed = BLE_CLOSED.search(line)
    if closed:
        return f'[device log redacted: BLE client disconnected, reason {closed[1]}]'
    categories = ['ESP-ROM:', 'rst:0x', 'Guru Meditation', 'panic', 'watchdog', 'Brownout', 'Rebooting']
    hits = [term for term in categories if term.lower() in line.lower()]
    return '[device log redacted'+(': '+', '.join(hits) if hits else '')+']'


def observe(device, port_name, monitor, log, guard=None, play=None, steps=None):
    """Reset the device and read its console until the soak, and an OSSM's play, pass.

    `steps` (runlog.RunLog) is told where the boot ends, the soak runs and the
    OSSM recovers, and gets every heartbeat's figures for the video.
    """
    import serial
    from esptool.reset import HardReset
    port = serial.Serial(port=None, baudrate=115200, timeout=.25, write_timeout=1)
    port.dtr = False; port.rts = False; port.port = port_name
    port.open()
    try:
        port.reset_input_buffer()
        HardReset(port, uses_usb=device['usb_vid'] == 0x303a and device['usb_pid'] == 0x1001)()
        state = dict(pending=bytearray(), next_hat_poll=0.0, steps=steps)
        reset = time.monotonic()
        soak = f'Idle for {Monitor.SOAK_SECONDS // 60} minutes, online'
        while not monitor.passed:
            _serial_step(port, monitor, log, guard, state)
            if steps is not None and monitor.soak_started is not None and not state.get('soaking'):
                state['soaking'] = True
                steps.end('boot', 'passed', _boot_detail(monitor, steps, guard, reset))
                steps.begin('soak', soak, pace='fast')
        if steps is not None:
            steps.end('soak', 'passed', f'{monitor.heartbeats} heartbeats; ready, on Wi-Fi and the internet '
                                        'throughout, no disconnect')
        if play is not None:
            # The OSSM play phase follows the soak on the same console: no reset.
            play.start()
            try:
                while not play.budget.passed:
                    play.check()
                    _serial_step(port, monitor, log, guard, state)
                    if steps is not None and play.budget.stage == 'recovering' and not state.get('recovering'):
                        state['recovering'] = True
                        steps.begin('recovery', 'Back online after Bluetooth closed', pace='fast')
            finally:
                play.close()
            play.check()
            if steps is not None:
                steps.end('recovery', 'passed', 'ready, internet reachable again, Bluetooth link closed')
    finally:
        port.close()


def _phase(monitor):
    """Where the run is when a performance record arrives: startup, soak or a play stage."""
    play = getattr(monitor, 'play', None)
    if play is not None and play.stage != 'pending':
        return play.stage
    return 'startup' if monitor.soak_started is None else 'soak'


def _boot_detail(monitor, steps, guard, reset):
    """What the boot step saw: time to the first ready heartbeat, and an OSSM's homing."""
    parts = [f'ready {monitor.soak_started - reset:.0f} s after reset']
    if monitor.expected.get('product') == 'ossm':
        homed = steps.values.get('homed')
        parts.append('homed' if homed is True else 'not homed' if homed is False else 'homing not reported')
        contacts = (getattr(guard, 'record', None) or {}).get('contacts') or []
        if contacts:
            parts.append('end-stop contacts while homing: ' + ', '.join(str(c)[:20] for c in contacts[:4]))
    return '; '.join(parts)


# Heartbeat figures the video shows beside the picture.
SHOWN_HEALTH = ('ram_free', 'ram_largest', 'ram_min', 'wifi', 'mqtt', 'ble', 'internet', 'homed', 'main_menu')


def _note_health(steps, line):
    """Give the step log the figures of a health heartbeat; anything else in the line is ignored."""
    for prefix in (PREFIX, *PRODUCTION_PREFIXES):
        if prefix in line:
            try:
                record = json.loads(line.split(prefix, 1)[1])
            except ValueError:
                return
            if isinstance(record, dict) and record.get('event') == 'heartbeat':
                steps.note(**{key: record[key] for key in SHOWN_HEALTH
                              if type(record.get(key)) in (bool, int)})
            return


def _serial_step(port, monitor, log, guard, state):
    """Read what the console has, feed whole lines to the monitor, poll the OSSM's HAT."""
    now = time.monotonic()
    monitor.tick(now)
    if guard:
        guard.check()
    if (monitor.expected['product'] == 'ossm' and monitor.boot_id is not None
            and now >= state['next_hat_poll']):
        port.write(b'\nhat\n')
        state['next_hat_poll'] = now + 5
    pending = state['pending']
    pending.extend(port.read(port.in_waiting or 1))
    if len(pending) > 65536:
        raise RuntimeError('serial line exceeded bounded framing')
    while b'\n' in pending:
        raw, _, rest = pending.partition(b'\n'); pending = state['pending'] = bytearray(rest)
        line = raw.decode('utf-8', errors='replace').rstrip('\r')
        now = time.monotonic()
        log.write(f'{now:.3f} {safe_line(line)}\n'); log.flush()
        perf = getattr(monitor, 'perf', None)
        if perf is not None:
            # Before the monitor, so the figures up to a failure are kept.
            try:
                perf.feed(line, _phase(monitor))
            except Exception:  # noqa: BLE001 - evidence only: a fault here never fails a device
                perf.damaged += 1
        monitor.feed(line, now)
        if state.get('steps') is not None:
            _note_health(state['steps'], line)


MEMORY_NAMES = dict(ram_free='free', ram_largest='largest block', ram_min='new low-water mark')


def _memory_check(steps, play):
    """One row for the play phase's RAM budget, which is judged over every mode."""
    budget = play.budget.result()
    low, floors = budget['low'], budget['floors']
    figures = ', '.join(f'{MEMORY_NAMES.get(key, key)} {low[key] / 1024:.1f} KB (floor {floors[key] / 1024:.0f} KB)'
                        for key in floors if low[key] is not None)
    if any(low[key] is not None and low[key] < floors[key] for key in floors):
        steps.check('memory', 'Internal RAM while a mode runs', 'failed', figures)
    elif budget['heartbeats']:
        steps.check('memory', 'Internal RAM while a mode runs', 'passed',
                    f"lowest over {budget['heartbeats']} heartbeats: {figures or 'no figures'}")
    else:
        steps.skip('memory', 'Internal RAM while a mode runs', 'not run: no mode was played')


def _tally(rows):
    """The last line of a passed run's video: how many steps passed."""
    passed = sum(row['status'] == 'passed' for row in rows)
    warned = sum(row['status'] == 'warning' for row in rows)
    return (f'{passed} of {len(rows)} steps passed'
            + (f'; {warned} reported without failing the run' if warned else ''))


def test_device(variant, device, manifest, bundle, output, recorder=None, guard=None):
    monitor = play = perf = None
    result = dict(variant=variant, device_id=device['device_id'], status='failed')
    event = recorder.event if recorder else (lambda *_: None)
    steps = RunLog()
    if getattr(recorder, 'started', None) is not None:
        # Step times are then times in the recording.
        steps.align(recorder.started)
    if recorder is not None and getattr(recorder, 'steps', False) is None:
        recorder.steps = steps
        recorder.title = (f"{str(manifest.get('product', '')).upper()} {variant.upper()} · "
                          f"{str(manifest.get('build_sha', ''))[:10]}").strip()
    try:
        spec = policy(manifest['repository'], variant)
        port = find_port(device)
        with steps.step('flash', 'Identity check and flash', pace='fast',
                        detail='the enrolled board answered; every image written and verified'):
            with (output/(variant+'-flash.log')).open('w', encoding='utf-8') as log:
                event(variant, 'identity check')
                probe(port, spec, device, log)
                event(variant, 'flashing')
                flash(port, spec, device, bundle/variant, log)
        expected = dict(schema=1, product=spec['product'], variant=variant,
                        device_id=device['device_id'], flash_bytes=device['flash_bytes'],
                        build_sha=manifest['build_sha'], track='staging',
                        image_sha256=manifest['variants'][variant]['image_sha256'])
        monitor = Monitor(expected, time.monotonic())
        # Memory, task stacks and frame rates the firmware reports beside its health.
        perf = monitor.perf = PerfLog(spec['product'])
        ossm = spec['product'] == 'ossm'
        if ossm and guard:
            # After the soak: every mode over BLE, with Wi-Fi, MQTT and BLE up.
            play = OssmPlay(dict(device, variant=variant), guard, event, steps=steps,
                            look=getattr(recorder, 'controller', None))
            monitor.play = play.budget
            guard.observer = lambda status: steps.rail(status.get('trace'), status.get('stops'), COUNTS_PER_MM)
        steps.begin('boot', 'Boot and homing' if ossm else 'Boot to ready')
        if guard:
            # The OSSM is still in its loader after flashing. Its boot must be the
            # only homing in the guard's session, so wait for an earlier one to end.
            guard.wait_session_clear()
            event(variant, 'guard homing session clear')
        event(variant, 'reset and observe')
        with (output/(variant+'-serial.log')).open('w', encoding='utf-8') as log:
            observe(device, port, monitor, log, guard, play, steps)
        result = monitor.result(time.monotonic())
    except Exception as error:
        if monitor:
            result = monitor.result(time.monotonic())
        result.update(status='failed', error=public_error(error))
    # The step that was running when the run failed carries the failure.
    steps.fail_running(result.get('error') or 'the run ended here')
    if play is not None:
        result['play'] = play.result()
        _memory_check(steps, play)
        screen = recorder.controller_result() if hasattr(recorder, 'controller_result') else None
        if screen:
            steps.check('controller', 'Controller screen shows its pages', *screen)
            if screen[0] == 'failed' and result['status'] == 'passed':
                result.update(status='failed', error='controller screen: ' + screen[1])
    if perf is not None:
        try:
            performance = perf.result()
            failure = perf.failure(performance)
        except Exception as error:  # noqa: BLE001 - evidence only: a fault here never fails a device
            print(f'{variant}: performance evidence could not be summarized: {error}', flush=True)
        else:
            result['performance'] = performance
            for flag in performance['flags']:
                print(f"{variant}: performance {flag['level']}: {flag['message']}", flush=True)
            if failure and result['status'] == 'passed':
                result.update(status='failed', error=failure)
    result['steps'] = steps.result()
    steps.finish(result['status'], result.get('error') or _tally(result['steps']))
    event(variant, result['status'] + (': ' + result['error'] if result.get('error') else ''))
    result = public_result(result)
    (output/(variant+'-result.json')).write_text(public(json.dumps(result, indent=2))+'\n', encoding='utf-8')
    print(public(f'{variant}: {result["status"]} {result.get("error", "")}'), flush=True)
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ('repository', 'build-sha', 'run-id', 'run-attempt'):
        parser.add_argument('--'+name, required=True)
    for name in ('bundle', 'fixture', 'output', 'lock-directory'):
        parser.add_argument('--'+name, type=Path, required=True)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    results = []
    recorder = guard = None
    radar_record = None
    try:
        manifest = validate(args.bundle, args.repository, args.build_sha, args.run_id, args.run_attempt)
        devices = load_fixture(args.fixture, args.repository)
        product = manifest['product']
        with ExitStack() as stack:
            # Pull-request runs take the fixture from any other holder.
            owner = f'{args.repository} run {args.run_id}-{args.run_attempt}'
            claim = dict(priority=True, owner=owner, wait_s=PRIORITY_WAIT_S)
            stack.enter_context(rig_lock(args.lock_directory/(product+'.lock'), **claim))
            # Cooperate with the existing Lockbox runner during migration.
            if product == 'lockbox' and os.name == 'nt':
                stack.enter_context(rig_lock(Path('C:/lkbx-hil/fixture.lock'), **claim))
            radar = enrolled_radar(args.fixture) if product == 'ossm' else None
            if product == 'ossm' and radar is None:
                radar_record = dict(enrolled=False)
                print('radar: not enrolled on this rig, so it is not held during the OSSM run', flush=True)
            elif radar is not None:
                # The same precedence as the product lock: a PR run takes it from a manual holder.
                stack.enter_context(rig_lock(args.lock_directory/'radr.lock', **claim))
            # Resolve every target before any board is touched.
            ports = [find_port(d) for d in devices.values()]
            if len(set(ports)) != len(ports):
                raise RuntimeError('multiple fixtures resolved to the same port')
            # Evidence video never decides a result; the camera map is host-only.
            recorder = Recorder(args.fixture.with_name('cameras.json'), product, list(devices), args.output)
            recorder.start()
            if radar is not None:
                # Before any OSSM is flashed or reset; released after every OSSM is parked.
                radar_hold = RadarHold(radar, devices, manifest['repository'], args.output, recorder.event)
                radar_record = radar_hold.record
                stack.callback(radar_hold.release)
                try:
                    radar_hold.hold()
                except RadarHold.FAILURES as error:
                    radar_record['errors'].append(public_error(error))
                    raise RuntimeError(f'the rig Radar could not be held in its ROM loader ({public_error(error)}); '
                                       'refusing to run the OSSM beside it') from error
            if product == 'ossm':
                # No OSSM image is written unless the RS-485 guard protects the motor.
                guard = GuardWatch(args.fixture.with_name('rs485-guard')/'status.json', args.output,
                                   args.lock_directory/'ossm-guard.request', owner)

                def hold_in_loader():
                    # A guard recovery hands the motor back: no OSSM may be sending pulses.
                    for variant, device in devices.items():
                        with (args.output/(variant+'-hold.log')).open('w', encoding='utf-8') as log:
                            esptool(find_port(device), policy(manifest['repository'], variant), ['read_mac'], log)
                guard.require(quiet=hold_in_loader)
            with ThreadPoolExecutor(max_workers=len(devices)) as pool:
                futures = [pool.submit(test_device, v, d, manifest, args.bundle, args.output, recorder, guard)
                           for v, d in devices.items()]
                results = [f.result() for f in futures]
    except Exception as error:
        results = [dict(variant='preflight', status='failed', error=public_error(error))]
    finally:
        if guard:
            guard.close()
        if recorder:
            recorder.stop()
    if radar_record is not None:
        print('radar: ' + public(json.dumps(radar_record)), flush=True)
    report = dict(schema=2, repository=args.repository, build_sha=args.build_sha,
                  run_id=args.run_id, run_attempt=args.run_attempt,
                  completed_at=datetime.now(timezone.utc).isoformat(), devices=results)
    if radar_record is not None:
        report['radar'] = radar_record
    (args.output/'results.json').write_text(public(json.dumps(report, indent=2))+'\n', encoding='utf-8')
    failures = sum(r['status'] != 'passed' for r in results)
    suite = ET.Element('testsuite', name='Hardware validation', tests=str(len(results)), failures=str(failures))
    for result in results:
        case = ET.SubElement(suite, 'testcase', name=result['variant'], classname=args.repository)
        if result['status'] != 'passed':
            ET.SubElement(case, 'failure', message=public(result.get('error', 'incomplete hardware evidence')))
    ET.ElementTree(suite).write(args.output/'junit.xml', encoding='utf-8', xml_declaration=True)
    return 1 if failures or not results else 0


if __name__ == '__main__':
    raise SystemExit(main())
