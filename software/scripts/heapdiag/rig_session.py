"""Heap diagnostics session on the Test Rig's OSSM (a manual, preemptible bench session).

Writes a `staging-heapdiag` build to the enrolled OSSM, boots it under the RS-485
guard and walks it through the states that matter for internal RAM, asking the
firmware for block maps, task stacks and heap traces at each checkpoint
(software/firmware/src/services/heapDiag.cpp). At the end it writes the restore
image (normally the current staging build) and parks the OSSM in its ROM loader.

The OSSM holds its MQTT session only for play: the client starts when a play
mode opens and stops 45 s after the last one closed.

Checkpoints, in order:
  boot           the trace from setup() runs on to the end (rolling windows); a map,
                 then task lists every few seconds until initNimbleTask has ended
  wifi-up        Wi-Fi joined
  homed          homed on the main menu, idle, no MQTT session
  idle           a minute later: pairing-status rounds and staging probes have run
  play           two minutes of Stroke Engine over BLE from this PC (bonded),
                 with heapreset before; the MQTT session must come up during it
  after-play     the lowest-point snapshots, session still held
  mqtt-closed    the session ended by itself after play
  ble-cycles     N connect/read/disconnect rounds without motion, traced
  wifi-rejoin    `wifileave`, then Wi-Fi back by itself
  final          heapmin, heapmap, heaptasks

Only diagnostic lines are kept (RAD_H*, RAD_WIFI, backtraces), plus RAD_HEALTH
and OSSM_HEALTH heartbeats reduced to their numbers and flags, and the
firmware's own MQTT, memory and probe log lines (states and RAM numbers only).
Nothing else the console prints is stored: device logs may hold request bodies
or credentials.

Run it from the desktop session (Bluetooth needs it) with the installed harness:

    C:\\rad-hil\\venv\\Scripts\\python.exe rig_session.py --fixture C:\\rad-hil\\fixture.json ^
        --lock-directory C:\\rad-hil\\locks --diag C:\\rb\\heapdiag\\diag --restore C:\\rb\\heapdiag\\staging ^
        --output C:\\rb\\heapdiag\\out

--diag and --restore are folders holding bootloader.bin, partitions.bin,
boot_app0.bin and firmware.bin for the enrolled OSSM variant. The session holds
ossm.lock and radr.lock like any manual session: a pull-request or release run
takes them, and this script stops by itself as soon as one asks (<lock>.preempt).
"""
from __future__ import annotations

import argparse
import asyncio
from contextlib import ExitStack
import ipaddress
import json
from pathlib import Path
import queue
import re
import sys
import threading
import time

OSSM = 'researchanddesire/OSSM'
OWNER = 'manual heap diagnostics'
KEEP = re.compile(r'^(RAD_H[A-Z]* |RAD_HEAP |RAD_WIFI |Backtrace:)')
# "[ 18422][W][mqtt.cpp:336] mqttStateChanged(): [MQTT] Play began: ..." and its
# like: when the broker session starts and stops, and what internal RAM was at
# that moment.
KEEP_LOG = re.compile(r'\[ *\d+\]\[[EWIDV]\]\[[^\]]{1,40}\] [\w:~]{1,60}\(\): \[(MQTT|MEM|radHil)\] [ -~]{0,200}')
HEALTH_NUMBERS = ('boot_id', 'uptime_ms', 'disconnects', 'app_age_ms', 'network_age_ms', 'menu_age_ms',
                  'ram_free', 'ram_largest', 'ram_min')
HEALTH_FLAGS = ('ready', 'wifi', 'bench_wifi', 'internet', 'network_probe_deferred', 'mqtt', 'ble',
                'main_menu', 'hat', 'homed')
BOOT_TIMEOUT_S = 60.0
NETWORK_TIMEOUT_S = 120.0
HOMED_TIMEOUT_S = 180.0
IDLE_S = 60.0
# The firmware keeps the session 45 s after play; the stop follows at once.
MQTT_CLOSE_TIMEOUT_S = 90.0
COMMAND_TIMEOUT_S = 40.0


class Preempted(RuntimeError):
    pass


def reduced_health(prefix, line):
    """A heartbeat with only its numbers and flags (no identity, address or hashes), else None."""
    try:
        record = json.loads(line.split(prefix, 1)[1])
    except (ValueError, IndexError):
        return None
    if not isinstance(record, dict):
        return None
    kept = {k: record[k] for k in HEALTH_NUMBERS if type(record.get(k)) is int}
    kept.update({k: record[k] for k in HEALTH_FLAGS if type(record.get(k)) is bool})
    if isinstance(record.get('event'), str) and re.fullmatch('[a-z_]{1,24}', record['event']):
        kept['event'] = record['event']
    try:
        ipaddress.IPv4Address(record.get('ip'))
        kept['ip_valid'] = True
    except (ValueError, TypeError):
        kept['ip_valid'] = False
    return kept


class Session:
    """The OSSM's USB console, the guard and the preemption files, polled from one place."""

    def __init__(self, port, log, guard, locks, fault, on_fault):
        self.port, self.log, self.guard, self.locks = port, log, guard, locks
        self.fault, self.on_fault = fault, on_fault
        self.lines = queue.Queue()
        self.health = {}
        self.ossm_health = {}
        self.budget = None
        self.budget_error = None
        self.dropped = 0
        self.tasks_building, self.tasks_done = set(), set()
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._read, name='ossm-console', daemon=True)
        self._thread.start()

    def _read(self):
        pending = b''
        while not self._stop.is_set():
            try:
                chunk = self.port.read(512)
            except Exception:  # noqa: BLE001 - the port closed under us
                return
            if not chunk:
                continue
            pending += chunk
            if len(pending) > 65536:
                pending = b''
            while b'\n' in pending:
                raw, pending = pending.split(b'\n', 1)
                self.lines.put(raw.decode('utf-8', 'replace').rstrip('\r'))

    def close(self):
        self._stop.set()
        self._thread.join(timeout=2)

    def write(self, text):
        self.log.write(f'{time.monotonic():.3f} {text}\n')
        self.log.flush()

    def mark(self, label):
        self.write('RAD_HMARK ' + label)
        print(f'checkpoint: {label}', flush=True)

    def send(self, command):
        self.port.write(b'\n' + command.encode('ascii') + b'\n')
        self.port.flush()
        self.write('# sent ' + command)

    def _checks(self):
        self.guard.check()
        for name in ('ossm.lock.preempt', 'radr.lock.preempt'):
            if (self.locks / name).exists():
                raise Preempted('a pull-request or release run asked for the rig; stopping')

    def step(self, timeout=0.25):
        self._checks()
        try:
            line = self.lines.get(timeout=timeout)
        except queue.Empty:
            return None
        if self.fault.search(line):
            self.write('[fault reported by the OSSM: ' + ', '.join(sorted(set(
                m.group(0).lower() for m in self.fault.finditer(line)))) + ']')
            self.on_fault()
            raise RuntimeError('the OSSM reported a crash, watchdog, brownout or restart; parked it')
        if 'RAD_HEALTH ' in line:
            record = reduced_health('RAD_HEALTH ', line)
            if record is not None:
                self.write('RAD_HEALTH ' + json.dumps(record, separators=(',', ':')))
                if record.get('event') == 'heartbeat':
                    self.health = record
                    self._feed_budget(line)
            return line
        if 'OSSM_HEALTH ' in line:
            record = reduced_health('OSSM_HEALTH ', line)
            if record is not None:
                self.write('OSSM_HEALTH ' + json.dumps(record, separators=(',', ':')))
                self.ossm_health = record
            return line
        match = KEEP.search(line) or KEEP_LOG.search(line)
        if match and match.re is KEEP_LOG:
            self.write(match.group(0))
        elif match:
            kept = line[match.start():]
            self.write(kept)
            if kept.startswith('RAD_HTASK '):
                if kept.startswith('RAD_HTASK end') or kept.startswith('RAD_HTASK none'):
                    self.tasks_done, self.tasks_building = self.tasks_building, set()
                else:
                    self.tasks_building.add(kept.split()[1])
        else:
            self.dropped += 1
        return line

    def _feed_budget(self, line):
        if self.budget is None:
            return
        try:
            record = json.loads(line.split('RAD_HEALTH ', 1)[1])
            if self.budget.active:
                self.budget.heartbeat(record, self.health.get('ip_valid', False), time.monotonic())
            elif not self.budget.passed:
                self.budget.idle_heartbeat(record)
        except Exception as error:  # noqa: BLE001 - recorded, never fatal: this session measures
            self.budget_error = self.budget_error or str(error)

    def saw_task(self, name):
        """Whether the last complete heaptasks list named this task."""
        return name in self.tasks_done

    def wait_line(self, pattern, timeout):
        pattern = re.compile(pattern)
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            line = self.step()
            if line is not None and pattern.search(line):
                return line
        raise RuntimeError(f'no console line matching {pattern.pattern!r} within {timeout:.0f} s')

    def wait_until(self, condition, timeout, what):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            self.step()
            if condition():
                return
        raise RuntimeError(f'{what} did not happen within {timeout:.0f} s')

    def idle(self, seconds):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            self.step()

    def command(self, command, done, timeout=COMMAND_TIMEOUT_S):
        self.send(command)
        return self.wait_line(done, timeout)

    def checkpoint(self, label):
        """The trace window so far (the trace goes on), a block map and the task list."""
        self.mark(label)
        self.command('heaptrace dump', r'RAD_HTRACEINFO end')
        self.command('heapmap', r'RAD_HSNAP now (end|none)')
        self.command('heaptasks', r'RAD_HTASK (end|none)')

    def trace_stop_and_dump(self):
        self.send('heaptrace stop')
        self.command('heapdiag', r'RAD_HDIAG status')
        self.command('heaptrace dump', r'RAD_HTRACEINFO end')


def check_images(folder, spec, bundle):
    names = ('bootloader.bin', 'partitions.bin', 'boot_app0.bin', 'firmware.bin')
    missing = [n for n in names if not (folder / n).is_file()]
    if missing:
        raise RuntimeError(f'{folder} lacks {", ".join(missing)}')
    bundle.validate_partitions((folder / 'partitions.bin').read_bytes(), spec)
    return bundle.image_digest((folder / 'firmware.bin').read_bytes())


async def ble_cycles(address, count, session_step):
    """Connect, read the state, disconnect: no command is written, so nothing moves.

    A round that fails (Windows sometimes aborts the first read after a
    reconnect) is recorded and the next one goes on."""
    from bleak import BleakClient, BleakScanner
    from ossm_play import CONNECT_TIMEOUT_S, STATE
    done, errors = 0, []
    for _ in range(count):
        try:
            found = await BleakScanner.find_device_by_address(address, timeout=CONNECT_TIMEOUT_S)
            if found is None:
                raise RuntimeError(f'the OSSM is not advertising at {address}')
            async with BleakClient(found, timeout=CONNECT_TIMEOUT_S) as client:
                await asyncio.sleep(2.0)
                await client.read_gatt_char(STATE)
                await asyncio.sleep(2.0)
            done += 1
        except Exception as error:  # noqa: BLE001 - counted; the rounds measure memory, not the link
            errors.append(f'{type(error).__name__}: {error}'[:160])
        await asyncio.sleep(3.0)
        session_step()
    return done, errors


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--fixture', type=Path, required=True)
    parser.add_argument('--lock-directory', type=Path, required=True)
    parser.add_argument('--harness', type=Path, default=Path(r'C:\rad-hil\harness'))
    parser.add_argument('--diag', type=Path, required=True, help='folder with the staging-heapdiag images')
    parser.add_argument('--restore', type=Path, required=True, help='folder with the images to leave installed')
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--cycles', type=int, default=10)
    parser.add_argument('--no-play', action='store_true', help='skip the Stroke Engine phase')
    args = parser.parse_args()
    sys.path.insert(0, str(args.harness))
    import bundle
    import serial
    from esptool.reset import HardReset
    from monitor import FAULT
    from ossm_guard import GuardWatch
    from ossm_play import OssmPlay, PlayBudget, ble_address
    from run import RadarHold, enrolled_radar, find_port, flash, load_fixture, park, policy, probe, rig_lock

    devices = load_fixture(args.fixture, OSSM)
    (variant, device), = devices.items()
    spec = policy(OSSM, variant)
    diag_image = check_images(args.diag, spec, bundle)
    restore_image = check_images(args.restore, spec, bundle)
    address = ble_address(device['device_id'])
    args.output.mkdir(parents=True, exist_ok=True)
    summary = dict(variant=variant, diag_image=diag_image, restore_image=restore_image, steps=[], error=None)

    def event(name, text):
        print(f'{name}: {text}', flush=True)
        summary['steps'].append(f'{name}: {text}')

    def park_ossm():
        with (args.output / 'ossm-park.log').open('a', encoding='utf-8') as log:
            park(device, spec, log)

    def write_images(folder, label):
        with (args.output / f'flash-{label}.log').open('a', encoding='utf-8') as log:
            port_name = find_port(device)
            probe(port_name, spec, device, log)
            flash(port_name, spec, device, folder, log)
        event(variant, f'{label} image written (OSSM left in its loader)')

    def restore():
        try:
            write_images(args.restore, 'restore')
        except Exception as error:  # noqa: BLE001 - reported; the OSSM is parked either way
            summary['restore_error'] = str(error)
            event(variant, f'restore image NOT written: {error}')

    try:
        with ExitStack() as stack:
            stack.enter_context(rig_lock(args.lock_directory / 'ossm.lock', owner=OWNER))
            radar = enrolled_radar(args.fixture)
            if radar is not None:
                stack.enter_context(rig_lock(args.lock_directory / 'radr.lock', owner=OWNER))
            guard = GuardWatch(args.fixture.with_name('rs485-guard') / 'status.json', args.output,
                               args.lock_directory / 'ossm-guard.request', OWNER)
            stack.callback(guard.close)
            if radar is not None:
                hold = RadarHold(radar, devices, OSSM, args.output, event)
                stack.callback(hold.release)  # parks the OSSM, then releases the Radar
                hold.hold()
            else:
                stack.callback(park_ossm)
            park_ossm()
            # Runs before the Radar is released: the OSSM ends in its loader with the restore image.
            stack.callback(restore)
            guard.require(quiet=park_ossm)
            write_images(args.diag, 'diag')
            guard.check()
            guard.wait_session_clear()
            event(variant, 'RS-485 guard ready; homing session clear')

            port = serial.Serial(port=None, baudrate=115200, timeout=.25, write_timeout=1)
            port.dtr = False; port.rts = False; port.port = find_port(device)
            port.open()
            stack.callback(port.close)
            with (args.output / 'heapdiag-serial.log').open('w', encoding='utf-8') as log:
                session = Session(port, log, guard, args.lock_directory, FAULT, park_ossm)
                try:
                    run_scenarios(args, session, HardReset, device, address, guard, event, OssmPlay, PlayBudget,
                                  ble_cycles, summary)
                finally:
                    summary['console_lines_not_kept'] = session.dropped
                    session.close()
            port.close()  # esptool needs the port to park the OSSM
            park_ossm()
            event(variant, 'parked in its ROM loader')
    except Preempted as error:
        summary['error'] = str(error)
        event(variant, str(error))
    except Exception as error:  # noqa: BLE001 - written to the summary, then re-raised
        summary['error'] = f'{type(error).__name__}: {error}'
        raise
    finally:
        (args.output / 'session.json').write_text(json.dumps(summary, indent=2) + '\n', encoding='utf-8')
    return 0 if not summary['error'] else 1


def run_scenarios(args, session, HardReset, device, address, guard, event, OssmPlay, PlayBudget, ble_cycles_fn,
                  summary):
    variant = summary['variant']
    HardReset(session.port, uses_usb=device['usb_vid'] == 0x303a and device['usb_pid'] == 0x1001)()
    event(variant, 'reset; homing under the guard')
    session.mark('boot')
    session.wait_line(r'RAD_HDIAG start', BOOT_TIMEOUT_S)
    # The trace from setup() runs on to the end of the session (no 90 s stop).
    session.send('heaptrace start')
    session.command('heapdiag', r'RAD_HDIAG status')
    session.checkpoint('boot')
    # initNimbleTask lives for the first seconds only: its stack is the boot low
    # point's biggest block, and it leaves the hole MQTT later lands in.
    seen_init = False
    deadline = time.monotonic() + 30
    while time.monotonic() < deadline:
        session.command('heaptasks', r'RAD_HTASK (end|none)')
        seen_now = session.saw_task('initNimbleTask')
        if seen_init and not seen_now:
            break
        seen_init = seen_init or seen_now
        session.idle(1.5)

    session.wait_until(lambda: session.health.get('wifi') is True, NETWORK_TIMEOUT_S, 'Wi-Fi')
    session.checkpoint('wifi-up')

    session.wait_until(lambda: session.ossm_health.get('homed') is True
                       and session.ossm_health.get('main_menu') is True, HOMED_TIMEOUT_S, 'homed main menu')
    session.idle(10)
    session.checkpoint('homed')
    session.idle(IDLE_S)
    summary['mqtt_in_menu'] = session.health.get('mqtt')
    summary['internet_in_menu'] = session.health.get('internet')
    session.checkpoint('idle')

    if not args.no_play:
        session.mark('play')
        session.command('heapreset', r'RAD_HDIAG reset')
        # Measured, not judged: no floor stops the session (the PR run judges).
        budget = PlayBudget(free_floor=0, largest_floor=0, min_floor=0)
        session.budget = budget
        play = OssmPlay(dict(device, variant=variant), guard, event, budget)
        play.start()
        playing_since = mqtt_after = None
        try:
            while budget.stage not in ('recovering', 'passed') and play.error is None:
                session.step()
                if budget.stage == 'playing':
                    playing_since = playing_since or time.monotonic()
                    if mqtt_after is None and session.health.get('mqtt') is True:
                        mqtt_after = round(time.monotonic() - playing_since, 1)
                if play._thread is not None and not play._thread.is_alive():
                    break
        finally:
            play.close()
        summary['play'] = play.result()
        # To the first heartbeat that shows it (one every 5 s); the kept
        # "MQTT connected" line has the OSSM's own time.
        summary['mqtt_seen_s_into_play'] = mqtt_after
        summary['play_budget_note'] = session.budget_error
        session.budget = None
        event(variant, 'play: ' + (play.error or 'stopped and disconnected'))
        session.idle(10)
        session.mark('play-lowest')
        session.command('heapmin', r'RAD_HSNAP minlargest (end|none)')
        session.checkpoint('after-play')
        closing = time.monotonic()
        try:
            session.wait_until(lambda: session.health.get('mqtt') is False, MQTT_CLOSE_TIMEOUT_S,
                               'the MQTT session ending after play')
            summary['mqtt_closed_s_after_checkpoint'] = round(time.monotonic() - closing, 1)
        except RuntimeError as error:
            summary['mqtt_closed_s_after_checkpoint'] = None
            event(variant, str(error))
        session.idle(10)
        session.checkpoint('mqtt-closed')

    session.mark('ble-cycles')
    done, errors = asyncio.run(ble_cycles_fn(address, args.cycles, lambda: session.idle(0.5)))
    summary['ble_cycles'] = dict(done=done, errors=errors)
    event(variant, f'{done} of {args.cycles} Bluetooth connect/disconnect rounds')
    session.idle(5)
    session.checkpoint('after-ble-cycles')

    session.mark('wifi-rejoin')
    session.command('wifileave', r'RAD_WIFI leave')
    session.wait_until(lambda: session.health.get('wifi') is False, 30, 'Wi-Fi drop after wifileave')
    session.wait_until(lambda: session.health.get('wifi') is True, 2 * NETWORK_TIMEOUT_S, 'Wi-Fi back after wifileave')
    session.idle(15)
    session.checkpoint('after-wifi-rejoin')

    session.mark('final')
    session.trace_stop_and_dump()
    session.command('heapmin', r'RAD_HSNAP minlargest (end|none)')
    session.command('heapdiag', r'RAD_HDIAG status')


if __name__ == '__main__':
    raise SystemExit(main())
