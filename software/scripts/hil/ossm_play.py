"""OSSM play phase: a scripted run of every mode, driven over BLE as the R+D app does.

After the idle soak passes, the run connects to the OSSM over BLE, checks that
the board answering is the enrolled one (the Wi-Fi MAC its pairing
characteristic reports is the factory MAC), and plays the fixed SEQUENCE
below: Stroke Engine with three patterns and settings, then Simple
Penetration, then Streaming, opening each mode from the menu and returning to
it. Every part is a named step with its own result (runlog.RunLog), so the
pull request says which one failed.

Every RAD_HEALTH heartbeat while a mode runs must show the bench Wi-Fi, the
OSSM's own MQTT session and the BLE link up, and internal RAM inside the
budget below. The run then sets the speed to zero, returns to the menu and
disconnects, and the OSSM must show the internet reachable again (its staging
probe pauses while a BLE central is connected or a mode runs).

The RS-485 guard keeps watching. Its encoder, not the OSSM's report, confirms
that the carriage moved in every step and stayed clear of the measured stops.
A mode is opened only after the carriage has rested for longer than the
guard's idle limit, so the guard's homing session is closed and even an OSSM
that wrongly homed again would stay inside the guard's two contacts. Speeds,
windows and budget are fixed here; nothing in a pull request or bundle sets
them.
"""
from __future__ import annotations

import asyncio
from collections import namedtuple
import json
import threading
import time

from monitor import EvidenceError
from ossm_guard import COUNTS_PER_MM, SESSION_IDLE_S, STILL_COUNTS, read_status
from runlog import RunLog

SERVICE = '522b443a-4f53-534d-0001-420badbabe69'
# RAD BLE Protocol Info: readable without pairing, names the security mode.
PROTOCOL_INFO = '522b443a-4f53-534d-0002-420badbabe69'
PAIRING = '522b443a-4f53-534d-0010-420badbabe69'
COMMAND = '522b443a-4f53-534d-1000-420badbabe69'
SPEED_KNOB_AS_LIMIT = '522b443a-4f53-534d-1010-420badbabe69'
STATE = '522b443a-4f53-534d-2000-420badbabe69'

CONNECT_TIMEOUT_S = 45.0
# About 1 connection in 30 from the rig PC drops 0.3 s after it opens, with any
# firmware (rad-app#3533). The run connects this many times in all, but only
# until the identity is confirmed: no command has been sent by then.
LINK_ATTEMPTS = 3
LINK_RETRY_S = 2.0
# Windows can report the closed link a moment after the read it failed.
LINK_CLOSED_WAIT_S = 1.0
START_TIMEOUT_S = 30.0
STOP_TIMEOUT_S = 20.0
# The probe runs every 30 s once the menu is idle and no central is connected,
# and waits out a pairing status round, so give it a few chances.
RECOVERY_TIMEOUT_S = 150.0
HEARTBEAT_S = 5.0

# One part of the run: a mode with the settings an app would send, how long it
# plays and the least travel the guard's encoder must see once it has settled.
# Speed is a percentage of the 1000 mm/s top speed. In Stroke Engine it is the
# peak of a stroke (5 peaks at about 50 mm/s) and the carriage plays between
# depth - stroke and depth, in percent of the measured stroke. Simple
# Penetration strokes from the homed rest position out to `stroke`. Streaming
# follows STREAM inside the same window as Stroke Engine, and speed only caps it.
Move = namedtuple('Move', 'key title mode pattern speed stroke depth sensation seconds min_travel_mm')
MODES = {'strokeEngine': 'Stroke Engine', 'simplePenetration': 'Simple Penetration', 'streaming': 'Streaming'}
SEQUENCE = (
    # The first move is the one the RAM budget below was measured with.
    Move('stroke-simple', 'Stroke Engine: Simple Stroke', 'strokeEngine', 0, 5, 30, 60, 50, 40.0, 20.0),
    # Deeper lengthens its strokes over five strokes; Stop'n'Go pauses about 2 s between series.
    Move('stroke-deeper', 'Stroke Engine: Deeper', 'strokeEngine', 4, 8, 40, 70, 20, 25.0, 10.0),
    Move('stroke-stopngo', "Stroke Engine: Stop'n'Go", 'strokeEngine', 5, 8, 25, 50, 20, 25.0, 10.0),
    Move('simple-penetration', 'Simple Penetration', 'simplePenetration', None, 5, 30, None, None, 25.0, 20.0),
    Move('streaming', 'Streaming', 'streaming', None, 20, 50, 60, 50, 24.0, 20.0),
)
# Streaming: (position in percent of the window, milliseconds to reach it), as
# an app sends them, repeated for the length of the move. The first point is
# reached slowly from wherever the carriage rests.
STREAM_APPROACH_MS = 2000
STREAM = ((0, 1000), (100, 1000), (0, 1000), (100, 1000), (25, 500), (75, 500), (25, 500), (75, 500))
# The start of a move is the way to its window, not its strokes.
SETTLE_S = 5.0
# The OSSM must report a setting within this long of being sent it.
CONFIRM_TIMEOUT_S = 5.0
# Between modes the carriage rests this long, so the guard has closed its
# session (SESSION_IDLE_S without motion) before another mode is opened.
REST_SECONDS = SESSION_IDLE_S + 1.0
# Stopped means still for this long: returning to the menu while the motor
# still turns makes the firmware drop its home position.
STILL_SECONDS = 1.5
# How often the session looks at the guard, and at the OSSM's state while a move plays.
POLL_S = 0.5
STATE_S = 2.0
# A heartbeat every 5 s while a mode runs; allow a few to land outside.
MIN_PLAY_HEARTBEATS = int(sum(move.seconds for move in SEQUENCE) / HEARTBEAT_S) - 6

# The carriage must stay this far from both measured stops while playing. After
# homing it rests about 8.6 mm from the home-end stop (the firmware keeps a 6 mm
# keepout), so the floor never asks for more room than it had at rest; the
# tolerance covers encoder jitter. Simple Penetration returns to that rest
# position on every stroke.
STOP_MARGIN_MM = 10.0
STOP_TOLERANCE_MM = 1.0

# Internal RAM budget while playing (bytes). ram_free and ram_largest are
# sampled at every heartbeat; ram_min is the firmware's low-water mark since
# boot, so a dip between two heartbeats (a TLS record, a BLE burst) still
# counts, and only a new low set while playing is judged. Measured on the rig
# OSSM (16 MB, staging, MQTT up, unpaired) on 2026-12-03: Stroke Engine takes
# about 9.6 KB, and two minutes of play stayed at 14.6 KB free or more with a
# 10 KB largest block, and at 16.2 KB with a 12 KB block once the staging
# probe stopped opening TLS beside MQTT. An MQTT TLS record needs one block of
# about 4.5 KB. The whole sequence, measured there on 2026-12-18 (three
# Stroke Engine patterns, Simple Penetration, Streaming): 24.2 KB free or more
# with a 14.5 KB largest block, so the same floors hold for every mode.
RAM_FREE_FLOOR = 12 * 1024
RAM_LARGEST_FLOOR = 8 * 1024
RAM_MIN_FLOOR = 4 * 1024

MEMORY_FIELDS = ('ram_free', 'ram_largest', 'ram_min')


def ble_address(device_id):
    """The ESP32's Bluetooth address: its factory (Wi-Fi station) MAC plus two."""
    value = (int(device_id, 16) + 2) % (1 << 48)
    text = f'{value:012X}'
    return ':'.join(text[i:i+2] for i in range(0, 12, 2))


def pairing_mac(value):
    """The factory MAC from the pairing characteristic's `mac;chip;wifi;md5;version`."""
    text = bytes(value).decode('ascii', errors='replace')
    mac = text.split(';', 1)[0].replace(':', '').strip().upper()
    return mac if len(mac) == 12 and all(c in '0123456789ABCDEF' for c in mac) else None


def security_mode(value):
    """'paired' or 'open' from Protocol Info; firmware without the field is open."""
    try:
        info = json.loads(bytes(value).decode('utf-8'))
    except (ValueError, UnicodeDecodeError):
        return 'open'
    return 'paired' if isinstance(info, dict) and info.get('security') == 'paired' else 'open'


PAIRING_NEEDED = ('the OSSM requires Bluetooth pairing and refused this rig PC: pair the PC once from the '
                  'desktop session (ossm_ble_pair.py, README "Bluetooth pairing"); no command was sent')


PAIR_AGAIN = '; if the OSSM no longer knows this rig PC, pair it again (README "Bluetooth pairing")'


class LinkLost(Exception):
    """The BLE link closed before the OSSM's identity was confirmed; no command was sent."""


SETTINGS = ('pattern', 'depth', 'stroke', 'sensation')


def state_summary(value):
    """State name, speed, position and the settings a move sets, from the state characteristic.

    Nothing else is kept: the characteristic also carries a session ID and can carry a pairing code.
    """
    try:
        data = json.loads(bytes(value).decode('utf-8'))
        position = float(data.get('position', 'nan'))
        summary = dict(state=str(data.get('state', ''))[:40], speed=int(data.get('speed', 0)),
                       position_mm=round(position, 1) if position == position else None)
        for key in SETTINGS:
            if key in data:
                summary[key] = int(data[key])
        return summary
    except (ValueError, TypeError, AttributeError):
        return None


class PlayBudget:
    """Checks every RAD_HEALTH heartbeat from the end of the idle soak on.

    Stages: pending (idle soak) -> connecting -> playing -> stopping ->
    recovering -> passed. The BLE session moves it through the first four;
    heartbeats decide recovery. Playing spans every mode of the run; between
    two modes the session calls settle(), and the menu it passes through is
    recorded like the final return to the menu, not judged.
    """
    ORDER = ('pending', 'connecting', 'playing', 'stopping', 'recovering', 'passed')

    def __init__(self, free_floor=RAM_FREE_FLOOR, largest_floor=RAM_LARGEST_FLOOR, min_floor=RAM_MIN_FLOOR,
                 min_heartbeats=MIN_PLAY_HEARTBEATS, recovery_s=RECOVERY_TIMEOUT_S):
        self.floors = dict(ram_free=free_floor, ram_largest=largest_floor, ram_min=min_floor)
        self.min_heartbeats = min_heartbeats
        self.recovery_s = recovery_s
        self.stage = 'pending'
        self.entered = None
        self.heartbeats = 0
        self.settling = False
        # The low-water mark the next judged heartbeat starts from.
        self.baseline = None
        self.idle = dict(ram_free=None, ram_largest=None, ram_min=None)
        self.low = dict(ram_free=None, ram_largest=None, ram_min=None)
        # Returning to the menu (stopping) is recorded, not judged: freeing the
        # motion task and redrawing the menu briefly splits the largest block
        # (8 and 6.4 KB on the rig). The network checks still apply there.
        self.after = dict(ram_free=None, ram_largest=None, ram_min=None)

    @property
    def active(self):
        return self.stage not in ('pending', 'passed')

    @property
    def passed(self):
        return self.stage == 'passed'

    def enter(self, stage, now):
        if self.ORDER.index(stage) != self.ORDER.index(self.stage) + 1:
            raise EvidenceError(f'play phase cannot go from {self.stage} to {stage}')
        if stage == 'recovering' and self.heartbeats < self.min_heartbeats:
            raise EvidenceError(f'only {self.heartbeats} heartbeats while playing; '
                                f'at least {self.min_heartbeats} are required')
        self.stage, self.entered = stage, now

    def settle(self, settling):
        """True from a return to the menu until the next mode is opened."""
        self.settling = bool(settling)

    def tick(self, now):
        if self.stage == 'recovering' and now - self.entered > self.recovery_s:
            raise EvidenceError('the OSSM did not reach the internet again within '
                                f'{self.recovery_s:.0f} s of leaving play')

    @staticmethod
    def _memory(record):
        memory = {key: record.get(key) for key in MEMORY_FIELDS}
        if any(type(value) is not int or value < 0 for value in memory.values()):
            raise EvidenceError('the firmware does not report internal RAM in RAD_HEALTH')
        return memory

    def idle_heartbeat(self, record):
        """A heartbeat of the idle soak: its lows, and the low-water mark play starts from."""
        memory = self._memory(record)
        for key in ('ram_free', 'ram_largest'):
            if self.idle[key] is None or memory[key] < self.idle[key]:
                self.idle[key] = memory[key]
        self.idle['ram_min'] = self.baseline = memory['ram_min']

    def heartbeat(self, record, valid_ip, now):
        memory = self._memory(record)
        if not (record.get('wifi') is True and record.get('bench_wifi') is True and valid_ip):
            raise EvidenceError(f'Wi-Fi lost while {self.stage}')
        if record.get('mqtt') is not True:
            raise EvidenceError(f'MQTT session lost while {self.stage}')
        if self.stage in ('connecting', 'playing', 'stopping'):
            # Connecting includes the BLE link itself: it is part of the budget.
            settled = self.stage == 'stopping' or self.settling
            if self.stage == 'playing':
                if record.get('ble') is not True:
                    raise EvidenceError('BLE link lost while playing')
                if not settled:
                    self.heartbeats += 1
            lows = self.after if settled else self.low
            for key in ('ram_free', 'ram_largest'):
                if lows[key] is None or memory[key] < lows[key]:
                    lows[key] = memory[key]
            # Only a low-water mark set since the idle soak belongs to play, and
            # one set on the way through the menu is not charged to the next mode.
            if self.baseline is None or memory['ram_min'] < self.baseline:
                self.baseline = memory['ram_min']
                if lows['ram_min'] is None or memory['ram_min'] < lows['ram_min']:
                    lows['ram_min'] = memory['ram_min']
            for key, floor in self.floors.items():
                value = self.low[key]
                if not settled and value is not None and value < floor:
                    raise EvidenceError(f'internal RAM over budget while {self.stage}: {key} {value} B, '
                                        f'below the {floor} B floor')
        elif self.stage == 'recovering':
            app_age, network_age = record.get('app_age_ms'), record.get('network_age_ms')
            if (record.get('ready') is True and record.get('ble') is False and record.get('internet') is True
                    and type(app_age) is int and 0 <= app_age <= 20000
                    and type(network_age) is int and 0 <= network_age <= 60000):
                self.stage, self.entered = 'passed', now

    def result(self):
        return dict(stage=self.stage, heartbeats=self.heartbeats, floors=self.floors,
                    idle=self.idle, low=self.low, after=self.after)


class OssmPlay:
    """The BLE side of the play phase, on a thread of its own with its own event loop."""

    def __init__(self, device, guard, event=lambda *_: None, budget=None, steps=None, sequence=SEQUENCE,
                 rest_s=REST_SECONDS, look=None):
        self.device = device
        self.guard = guard
        self.event = event
        self.budget = budget or PlayBudget()
        # The run's step log; a play on its own keeps one so the code is the same.
        self.steps = steps if steps is not None else RunLog()
        self.sequence = tuple(sequence)
        self.rest_s = rest_s
        # look(key, label) photographs the controller while the carriage rests; evidence only.
        self.look = look
        self.address = ble_address(device['device_id'])
        self.error = None
        self.record = dict(address=self.address, security=None, identity=False, lost_links=[], states=[], speed_seen=0,
                           travel_mm=None, rest_margin_mm=None, stop_margin_mm=None, stopped=False, moves=[])
        self._abort = threading.Event()
        self._thread = None
        self._stops = None
        self._low = self._high = None       # every position of the play, in counts
        self._span = None                   # the current move's [low, high] once it has settled
        self._anchor = self._moved = None   # where and when the carriage last moved
        self._contacts = False
        self._last_trace = None

    # Main (serial) thread.
    def start(self):
        self.budget.enter('connecting', time.monotonic())
        self._thread = threading.Thread(target=self._run, name='ossm-play', daemon=True)
        self._thread.start()

    def check(self):
        if self.error:
            raise EvidenceError(self.error)

    def close(self):
        """Stop motion if it still runs, then wait for the link to close. Never raises."""
        self._abort.set()
        if self._thread:
            self._thread.join(timeout=STOP_TIMEOUT_S + 15)

    def result(self):
        return dict(self.record, budget=self.budget.result(), error=self.error)

    # BLE thread.
    def _fail(self, error):
        if not self.error:
            self.error = (str(error) if isinstance(error, EvidenceError)
                          else f'play phase: {type(error).__name__}: {error}')

    def _run(self):
        try:
            asyncio.run(self._session())
        except Exception as error:  # noqa: BLE001 - every failure ends play and fails the run
            self._fail(error)
        # A step the failure cut short carries the failure; the rest never ran.
        self.steps.fail_running(self.error or 'play phase ended')
        if self.error:
            for key, title in self._plan():
                self.steps.skip(key, title, 'not run: an earlier step failed')
        if self.record['stopped'] and not self.error:
            try:
                self.budget.enter('recovering', time.monotonic())
            except EvidenceError as error:
                self.error = str(error)

    def _plan(self):
        """Every step of the play in order, as (key, title)."""
        plan, mode = [('link', 'Bluetooth link and main menu')], None
        for move in self.sequence:
            if move.mode != mode:
                mode = move.mode
                plan.append((f'open-{mode}', f'Menu to {MODES.get(mode, mode)}'))
            plan.append((move.key, move.title))
        plan.append(('stop', 'Stop and return to the menu'))
        return plan

    def _note_state(self, summary):
        if summary is None:
            return
        if summary['state'] and summary['state'] not in self.record['states'] and len(self.record['states']) < 12:
            self.record['states'].append(summary['state'])
        self.record['speed_seen'] = max(self.record['speed_seen'], summary['speed'])
        self.steps.note(**summary)

    def _sample_guard(self):
        try:
            status = read_status(self.guard.path)
        except (OSError, ValueError, KeyError):
            return  # GuardWatch fails the run if the guard stops reporting
        position = (status.get('latest') or {}).get('position')
        stops = status.get('stops') or []
        if len(stops) == 2 and all(type(s) is int for s in stops):
            self._stops = sorted(stops)
        self._contacts = bool(status.get('contacts') or status.get('activeContact'))
        # The guard keeps a few seconds of every encoder sample; the latest
        # reading alone would miss the ends of a stroke.
        positions = []
        for row in status.get('trace') or ():
            try:
                when, counts = float(row[0]), row[1]
            except (TypeError, ValueError, IndexError):
                continue
            if type(counts) is int and (self._last_trace is None or when > self._last_trace):
                self._last_trace = when
                positions.append(counts)
        if type(position) is int:
            positions.append(position)
        if not positions:
            return
        now = time.monotonic()
        for counts in positions:
            if self._anchor is None or abs(counts - self._anchor) > STILL_COUNTS:
                self._anchor, self._moved = counts, now
        low, high = min(positions), max(positions)
        self._low = low if self._low is None else min(self._low, low)
        self._high = high if self._high is None else max(self._high, high)
        if self._span is not None:
            self._span = [low if self._span[0] is None else min(self._span[0], low),
                          high if self._span[1] is None else max(self._span[1], high)]
        if self._stops:
            margin = min(self._low - self._stops[0], self._stops[1] - self._high) / COUNTS_PER_MM
            if self.record['rest_margin_mm'] is None:
                # The first reading is where the carriage rested before play.
                self.record['rest_margin_mm'] = round(margin, 1)
            self.record['travel_mm'] = round((self._high - self._low) / COUNTS_PER_MM, 1)
            self.record['stop_margin_mm'] = round(margin, 1)
            floor = min(STOP_MARGIN_MM, self.record['rest_margin_mm']) - STOP_TOLERANCE_MM
            if margin < floor:
                raise EvidenceError(f'the carriage came within {margin:.1f} mm of a measured stop while playing '
                                    f'(rested {self.record["rest_margin_mm"]:.1f} mm away; floor {floor:.1f} mm)')

    def _still_for(self):
        return 0.0 if self._moved is None else time.monotonic() - self._moved

    def _alive(self):
        if self._abort.is_set():
            raise EvidenceError('play phase stopped early')

    async def _state(self, client):
        summary = state_summary(await client.read_gatt_char(STATE))
        self._note_state(summary)
        return summary

    async def _wait_state(self, client, want, timeout, homing=None):
        """Wait for a state. `homing` names what was opened: homing on the way there fails."""
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            summary = await self._state(client)
            if summary and summary['state'] == want:
                return summary
            if homing and summary and summary['state'].startswith('homing'):
                raise EvidenceError(f'the OSSM lost its home position and homed again before {homing}')
            await asyncio.sleep(POLL_S)
        last = summary['state'] if summary else 'unknown'
        hint = '; is the speed knob at zero?' if 'preflight' in last else ''
        raise EvidenceError(f'the OSSM did not reach {want} within {timeout:.0f} s (it shows {last}){hint}')

    async def _command(self, client, text):
        await client.write_gatt_char(COMMAND, text.encode('ascii'), response=True)

    async def _session(self):
        self.steps.begin('link', 'Bluetooth link and main menu')
        lost = self.record['lost_links']
        while True:
            try:
                await self._link()
                return
            except LinkLost as error:
                lost.append(str(error))
                self.event(self.device.get('variant', 'ossm'),
                           f'BLE link {len(lost)} of {LINK_ATTEMPTS} lost before the identity was confirmed')
                if len(lost) >= LINK_ATTEMPTS:
                    # An OSSM that forgot this PC can also close the link instead of refusing the read.
                    pair = PAIR_AGAIN if self.record['security'] == 'paired' else ''
                    raise EvidenceError(f'the BLE link was lost {len(lost)} times before the identity was confirmed; '
                                        f'no command was sent{pair} ({"; ".join(lost)})') from error
            await asyncio.sleep(LINK_RETRY_S)
            self._alive()

    async def _link(self):
        """One connection, with the whole play on it. LinkLost when it closes before the identity is confirmed."""
        from bleak import BleakClient, BleakScanner
        found = await BleakScanner.find_device_by_address(self.address, timeout=CONNECT_TIMEOUT_S)
        if found is None:
            raise EvidenceError(f'the OSSM is not advertising over BLE at {self.address}')
        client = BleakClient(found, timeout=CONNECT_TIMEOUT_S)
        try:
            await client.connect()
        except asyncio.TimeoutError:
            raise  # never connected: not a link that dropped
        except Exception as error:  # noqa: BLE001 - the link can drop while Windows still lists the services
            raise LinkLost(f'while connecting: {self._reason(error)}') from error
        try:
            identity = await self._identity(client)
            if pairing_mac(identity) != self.device['device_id']:
                raise EvidenceError('the BLE peer did not report the enrolled factory MAC; no command was sent')
            self.record['identity'] = True
            self.event(self.device.get('variant', 'ossm'), 'BLE connected; identity matches')
            try:
                await self._play(client)
            except Exception as error:  # noqa: BLE001 - reported before the stop below runs
                self._fail(error)
                self.steps.fail_running(self.error)
                raise
            finally:
                # Never leave the OSSM moving: speed 0, then the menu, on every path.
                try:
                    await self._command(client, 'set:speed:0')
                    await self._command(client, 'go:menu')
                    await self._wait_state(client, 'menu.idle', STOP_TIMEOUT_S)
                    self.record['stopped'] = True
                except Exception as error:  # noqa: BLE001
                    self._fail(EvidenceError(f'the OSSM did not return to its menu after play: {error}'))
        finally:
            await client.disconnect()
        self.event(self.device.get('variant', 'ossm'), 'BLE disconnected')

    def _reason(self, error):
        """An error for the step's detail, which the pull request shows: never with the OSSM's address."""
        return f'{type(error).__name__}: {error}'.replace(self.address, 'the OSSM')

    async def _identity(self, client):
        """The pairing characteristic, with the security mode noted on the way."""
        opened = time.monotonic()
        try:
            self.record['security'] = security_mode(await client.read_gatt_char(PROTOCOL_INFO))
        except Exception as error:  # noqa: BLE001 - firmware without RAD BLE has no Protocol Info
            await self._require_link(client, opened, error)
            self.record['security'] = 'open'
        try:
            return await client.read_gatt_char(PAIRING)
        except Exception as error:  # noqa: BLE001
            # A paired build refuses an unpaired link (insufficient
            # authentication); Windows encrypts with a stored pairing.
            await self._require_link(client, opened, error)
            if self.record['security'] == 'paired':
                raise EvidenceError(PAIRING_NEEDED) from error
            raise

    async def _require_link(self, client, opened, error):
        """Raise LinkLost when a read failed because the link closed, not because the OSSM refused it."""
        failed = time.monotonic()
        while client.is_connected:
            if time.monotonic() - failed >= LINK_CLOSED_WAIT_S:
                return
            await asyncio.sleep(.1)
        raise LinkLost(f'{failed - opened:.1f} s after connecting: {self._reason(error)}') from error

    async def _photograph(self, key, label):
        """The controller's page for the video; the carriage is at rest, the camera may leave the rail."""
        if self.look is not None:
            await asyncio.get_running_loop().run_in_executor(None, self.look, key, label)

    async def _rest(self, client, seconds, timeout):
        """Wait until the carriage has been still for `seconds` and the guard holds no contact."""
        deadline = time.monotonic() + timeout
        while True:
            self._alive()
            self._sample_guard()
            if self._still_for() >= seconds and not self._contacts:
                return
            if time.monotonic() >= deadline:
                raise EvidenceError(f'the carriage did not come to rest within {timeout:.0f} s'
                                    + (' (the guard still holds an end-stop contact)' if self._contacts else ''))
            await self._state(client)
            await asyncio.sleep(POLL_S)

    async def _stop(self, client):
        """Speed zero, wait for the carriage to stop, then the menu."""
        await self._command(client, 'set:speed:0')
        await self._rest(client, STILL_SECONDS, STOP_TIMEOUT_S)
        self.budget.settle(True)
        await self._command(client, 'go:menu')
        await self._wait_state(client, 'menu.idle', STOP_TIMEOUT_S)

    async def _open(self, client, mode, leaving):
        """Open a mode from the menu, first leaving the one that runs."""
        title = MODES.get(mode, mode)
        detail = (('stopped and back at the menu; ' if leaving else '')
                  + f'rested {self.rest_s:.0f} s; {mode}.idle without homing again')
        with self.steps.step(f'open-{mode}', f'Menu to {title}', pace='fast', detail=detail):
            if leaving:
                await self._stop(client)
            # The guard's session must be closed before a mode is opened.
            await self._rest(client, self.rest_s, self.rest_s + STOP_TIMEOUT_S)
            self.budget.settle(False)
            await self._command(client, f'go:{mode}')
            await self._wait_state(client, f'{mode}.idle', START_TIMEOUT_S, homing=title)
            await self._photograph(mode, title)

    async def _confirm(self, client, move, wanted):
        """The OSSM must report what it was sent, as the app shows it back to the person."""
        deadline = time.monotonic() + CONFIRM_TIMEOUT_S
        while True:
            summary = await self._state(client) or {}
            wrong = [f'{key} {summary.get(key)} after {key} {value} was set'
                     for key, value in wanted.items() if key in summary and summary[key] != value]
            if summary and not wrong:
                return
            if time.monotonic() >= deadline:
                raise EvidenceError(f"the OSSM reports {', '.join(wrong) or 'no state'} in {move.title}")
            await asyncio.sleep(POLL_S)

    async def _move(self, client, move):
        wanted = {key: getattr(move, key) for key in SETTINGS if getattr(move, key) is not None}
        shown = dict(wanted, speed=move.speed)
        if 'pattern' in shown:
            shown['pattern'] = move.title.split(': ', 1)[-1]
        done = {}
        with self.steps.step(move.key, move.title, settings=shown, detail=lambda: done.get('detail', '')):
            for key, value in wanted.items():
                await self._command(client, f'set:{key}:{value}')
            await self._confirm(client, move, wanted)
            await self._command(client, f'set:speed:{move.speed}')
            if self.budget.stage == 'connecting':
                self.budget.enter('playing', time.monotonic())
            self.event(self.device.get('variant', 'ossm'), f'playing {move.title} at speed {move.speed}')
            started = time.monotonic()
            settle = min(SETTLE_S, move.seconds / 3)
            next_state = next_speed = next_guard = 0.0
            speed_seen, self._span = 0, None
            stream = self._stream() if move.mode == 'streaming' else None
            next_point = started
            while time.monotonic() - started < move.seconds:
                self._alive()
                now = time.monotonic()
                if self._span is None and now - started >= settle:
                    self._span = [None, None]
                if stream is not None and now >= next_point:
                    position, duration = next(stream)
                    await self._command(client, f'stream:{position}:{duration}')
                    next_point = max(next_point, now - 0.2) + duration / 1000
                if now >= next_guard:
                    self._sample_guard()
                    next_guard = now + POLL_S
                if now >= next_state:
                    summary = await self._state(client)
                    if summary is None or summary['state'] != f'{move.mode}.idle':
                        raise EvidenceError(f"the OSSM left {MODES.get(move.mode, move.mode)} while playing "
                                            f"({summary and summary['state']})")
                    speed_seen = max(speed_seen, summary['speed'])
                    next_state = now + STATE_S
                if now >= next_speed:
                    # A knob twitch hands speed back to the knob; keep it on BLE.
                    await self._command(client, f'set:speed:{move.speed}')
                    next_speed = now + 5.0
                await asyncio.sleep(min(0.1, POLL_S) if stream is not None else POLL_S)
            self._sample_guard()
            span, self._span = self._span or [None, None], None
            travel = 0.0 if span[0] is None else (span[1] - span[0]) / COUNTS_PER_MM
            window = ''
            if span[0] is not None and self._stops:
                near, far = ((self._stops[1] - span[1]) / COUNTS_PER_MM, (self._stops[1] - span[0]) / COUNTS_PER_MM)
                window = f', between {near:.0f} and {far:.0f} mm from the home stop'
            self.record['moves'].append(dict(key=move.key, travel_mm=round(travel, 1), speed_seen=speed_seen))
            if speed_seen <= 0:
                raise EvidenceError(f'the OSSM never reported a running speed in {move.title}')
            if travel < move.min_travel_mm:
                raise EvidenceError(f"the guard's encoder saw {travel:.0f} mm of travel in {move.title}; "
                                    f'at least {move.min_travel_mm:.0f} mm is required')
            done['detail'] = f'{travel:.0f} mm of travel{window}; the OSSM reported its settings and speed {speed_seen}'

    @staticmethod
    def _stream():
        yield STREAM[0][0], STREAM_APPROACH_MS
        while True:
            yield from STREAM[1:]
            yield STREAM[0]

    async def _play(self, client):
        await self._wait_state(client, 'menu.idle', START_TIMEOUT_S)
        # The knob is the speed limit by default; for this link only (not stored).
        await client.write_gatt_char(SPEED_KNOB_AS_LIMIT, b'false', response=True)
        self._sample_guard()  # where the carriage rests, before it moves
        await self._photograph('menu', 'Main menu')
        lost = self.record['lost_links']
        again = f'; connected on attempt {len(lost) + 1} (link lost {"; ".join(lost)})' if lost else ''
        self.steps.end('link', 'passed', f"identity matches; security {self.record['security']}; menu.idle{again}")
        mode = None
        for move in self.sequence:
            if move.mode != mode:
                await self._open(client, move.mode, leaving=mode is not None)
                mode = move.mode
            await self._move(client, move)
        with self.steps.step('stop', 'Stop and return to the menu', detail='speed 0, carriage at rest, menu.idle'):
            await self._stop(client)
        if (self.record['travel_mm'] or 0) <= 0 and self.sequence:
            raise EvidenceError("the guard's encoder saw no travel while playing")
        self.budget.enter('stopping', time.monotonic())
