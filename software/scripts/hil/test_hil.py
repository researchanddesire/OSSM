import argparse
import asyncio
import hashlib
import io
import itertools
import json
import os
from pathlib import Path
import struct
import subprocess
import sys
import tempfile
import threading
import time
import unittest
from unittest.mock import patch, MagicMock
from write import write_verified

from bundle import validate, package, merge, partition_rows, validate_partitions
from catalog import (PRODUCTS, REPOSITORIES, policy, regions, DTT_V1, OSSM_4MB, OSSM_16MB,
                     installed_layout_allowed, physical_flash_allowed)
from monitor import HAT_PREFIX, Monitor, EvidenceError, PREFIX
import run
from run import RadarHold, find_port, load_fixture, probe, rig_lock, safe_line, test_device, main
from runlog import RunLog
import ossm_play
from ossm_play import OssmPlay, PlayBudget, ble_address, pairing_mac, state_summary

SHA = 'a'*40
MAC = 'AABBCCDDEEFF'


def image(spec):
    data = bytearray(256)
    data[0], data[23] = 0xe9, 1
    data[3] = (2 if spec['flash_bytes'] == 4*1024*1024 else 4) << 4
    struct.pack_into('<H', data, 12, 9 if spec['chip'] == 'esp32s3' else 0)
    return bytes(data)+hashlib.sha256(data).digest()


def make_bundle(root, repository):
    for variant in PRODUCTS[REPOSITORIES[repository]]['variants']:
        spec = policy(repository, variant)
        source = root/'build'/variant
        source.mkdir(parents=True)
        for filename in regions(spec):
            data = b'non-executable fixture'
            if filename in ('firmware.bin', 'bootloader.bin'):
                data = image(spec)
            elif filename == 'partitions.bin':
                data = b''.join(struct.pack('<HBBII16sI', 0x50aa, row[1], row[2], row[3], row[4], row[0].encode(), 0)
                                for row in spec['partitions'])+b'\xff'*32
            (source/filename).write_bytes(data)
        args = argparse.Namespace(repository=repository, variant=variant, build_sha=SHA,
                                  run_id='42', run_attempt='1', output=root/'bundle', build_dir=source)
        package(args)
    merge(args)
    return root/'bundle'


class BundleTests(unittest.TestCase):
    def test_ossm_legacy_layout_is_not_silently_migrated(self):
        data = b''.join(struct.pack('<HBBII16sI', 0x50aa, row[1], row[2], row[3], row[4], row[0].encode(), 0)
                        for row in OSSM_4MB)+b'\xff'*32
        validate_partitions(data, policy('researchanddesire/OSSM', '4mb'))
        with self.assertRaisesRegex(ValueError, 'partition layout differs'):
            validate_partitions(data, policy('researchanddesire/OSSM', '16mb'))

    def test_every_product_variant_packages_and_validates(self):
        for repo in REPOSITORIES:
            with self.subTest(repo=repo), tempfile.TemporaryDirectory() as directory:
                bundle = make_bundle(Path(directory), repo)
                result = validate(bundle, repo, SHA, '42', '1')
                self.assertEqual(set(result['variants']), set(PRODUCTS[REPOSITORIES[repo]]['variants']))

    def test_rejects_wrong_repository_sha_run_and_attempt(self):
        repo = 'researchanddesire/dtt'
        with tempfile.TemporaryDirectory() as directory:
            bundle = make_bundle(Path(directory), repo)
            for identity in [(repo, 'b'*40, '42', '1'), (repo, SHA, '43', '1'),
                             (repo, SHA, '42', '2'), ('researchanddesire/lkbx', SHA, '42', '1')]:
                with self.subTest(identity=identity), self.assertRaises(ValueError):
                    validate(bundle, *identity)

    def test_corruption_wrong_flash_chip_offset_or_missing_variant_fails(self):
        repo = 'researchanddesire/dtt'
        for mutation in ('corrupt', 'flash', 'chip', 'offset', 'missing', 'overflow', 'partition'):
            with self.subTest(mutation=mutation), tempfile.TemporaryDirectory() as directory:
                bundle = make_bundle(Path(directory), repo)
                manifest = json.loads((bundle/'manifest.json').read_text())
                entry = manifest['variants']['v1']
                if mutation == 'missing':
                    del manifest['variants']['v2']
                elif mutation == 'offset':
                    entry['components']['firmware.bin']['offset'] = 0x9000
                else:
                    filename = 'partitions.bin' if mutation == 'partition' else 'firmware.bin'
                    data = bytearray((bundle/'v1'/filename).read_bytes())
                    if mutation == 'flash': data[3] = 0x40
                    elif mutation == 'chip': data[12] = 9
                    elif mutation == 'partition': data[8] ^= 1
                    elif mutation == 'overflow': data = bytearray(0x140001)
                    else: data[100] ^= 1
                    (bundle/'v1'/filename).write_bytes(data)
                    if mutation != 'corrupt':
                        entry['components'][filename].update(size=len(data), sha256=hashlib.sha256(data).hexdigest())
                (bundle/'manifest.json').write_text(json.dumps(manifest))
                with self.assertRaises(ValueError): validate(bundle, repo, SHA, '42', '1')


class MonitorTests(unittest.TestCase):
    def monitor(self, product='dtt'):
        expected = dict(schema=1, product=product, variant='v1' if product == 'dtt' else '4mb',
                        device_id=MAC, flash_bytes=4194304, build_sha=SHA, image_sha256='b'*64,
                        track='staging')
        monitor = Monitor(expected, 0)
        monitor.feed(PREFIX+json.dumps(dict(expected, event='boot', boot_id=1, uptime_ms=10)), .01)
        return monitor

    def heartbeat(self, monitor, now, **changes):
        data = dict(event='heartbeat', boot_id=1, uptime_ms=int(now*1000), ready=True,
                    app_age_ms=50, wifi=True, bench_wifi=True, ip='192.168.1.10',
                    internet=True, network_age_ms=1000, disconnects=0)
        data.update(changes)
        monitor.feed(PREFIX+json.dumps(data), now)

    def test_requires_full_host_and_device_observation(self):
        monitor = self.monitor()
        for now in range(5, 185, 5): self.heartbeat(monitor, now)
        self.assertFalse(monitor.passed)
        self.heartbeat(monitor, 185)
        self.assertTrue(monitor.passed)

    def test_host_time_cannot_replace_device_uptime(self):
        monitor = self.monitor()
        for now in range(5, 190, 5): self.heartbeat(monitor, now, uptime_ms=now*100)
        self.assertFalse(monitor.passed)

    def test_faults_and_network_losses_cannot_restart_window(self):
        failures = [dict(boot_id=2), dict(uptime_ms=1), dict(ready=False), dict(app_age_ms=20001),
                    dict(wifi=False), dict(bench_wifi=False), dict(ip='0.0.0.0'),
                    dict(internet=False), dict(network_age_ms=60001), dict(disconnects=1)]
        for change in failures:
            with self.subTest(change=change):
                monitor = self.monitor(); self.heartbeat(monitor, 5)
                with self.assertRaises(EvidenceError): self.heartbeat(monitor, 10, **change)

    def test_missing_malformed_boot_or_fault_text_fails(self):
        for line in ('RAD_HEALTH {}', 'RAD_HEALTH [1]', 'RAD_HEALTH {', 'Guru Meditation', 'watchdog', 'rst:0x1'):
            with self.subTest(line=line), self.assertRaises(EvidenceError):
                self.monitor().feed(line, 10)
        monitor = self.monitor(); self.heartbeat(monitor, 5)
        with self.assertRaises(EvidenceError): monitor.tick(26)
        with self.assertRaises(EvidenceError): self.monitor().tick(181)

    def test_wrong_running_identity_and_second_boot_fail(self):
        monitor = self.monitor()
        record = dict(monitor.expected, event='boot', boot_id=2, uptime_ms=10)
        with self.assertRaises(EvidenceError): monitor.feed(PREFIX+json.dumps(record), 11)
        fresh = Monitor(monitor.expected, 0)
        record['device_id'] = '112233445566'
        with self.assertRaises(EvidenceError): fresh.feed(PREFIX+json.dumps(record), 1)

    def test_ossm_reports_latched_stop_path_before_startup_deadline(self):
        monitor = self.monitor('ossm')
        status = dict(detected=True, fresh=True, passive=True, guardReady=False,
                      guardArmed=False, guardLatched=True, guardFault=16, outputDisabled=False)
        line = HAT_PREFIX+json.dumps(dict(status, other='secret-value'))
        self.monitor().feed(line, 5)
        with self.assertRaisesRegex(EvidenceError, r'StopPathUnverified.*shared RS-485 bus'):
            monitor.feed(line, 5)
        self.assertEqual(monitor.result(5)['ossm_hat'], status)
        self.assertFalse(monitor.passed)
        self.assertEqual(json.loads(safe_line(line)[len(HAT_PREFIX):]), status)

    def test_unlatched_hat_does_not_override_normal_readiness(self):
        monitor = self.monitor('ossm')
        status = dict(detected=True, fresh=True, passive=True, guardReady=False,
                      guardArmed=False, guardLatched=False, guardFault=0, outputDisabled=True)
        monitor.feed(HAT_PREFIX+json.dumps(status), 2)
        self.assertIsNone(monitor.soak_started)
        self.heartbeat(monitor, 5)
        self.assertEqual(monitor.soak_started, 5)
        self.assertFalse(monitor.passed)


MEMORY = dict(ram_free=40000, ram_largest=20000, ram_min=30000)


class PlayBudgetTests(unittest.TestCase):
    """An OSSM run's play phase: internal RAM while a BLE central drives motion."""
    def monitor(self, **budget):
        expected = dict(schema=1, product='ossm', variant='16mb', device_id=MAC, flash_bytes=16777216,
                        build_sha=SHA, image_sha256='b'*64, track='staging')
        monitor = Monitor(expected, 0)
        monitor.play = PlayBudget(**dict(dict(min_heartbeats=2), **budget))
        monitor.feed(PREFIX+json.dumps(dict(expected, event='boot', boot_id=1, uptime_ms=10)), .01)
        return monitor

    def heartbeat(self, monitor, now, **changes):
        data = dict(event='heartbeat', boot_id=1, uptime_ms=int(now*1000), ready=True,
                    app_age_ms=50, wifi=True, bench_wifi=True, ip='192.168.1.10',
                    internet=True, network_age_ms=1000, disconnects=0, mqtt=True, ble=False, **MEMORY)
        data.update(changes)
        monitor.feed(PREFIX+json.dumps(data), now)

    def soaked(self, **budget):
        monitor = self.monitor(**budget)
        for now in range(5, 190, 5):
            self.heartbeat(monitor, now)
        self.assertTrue(monitor.passed)
        return monitor

    def play(self, monitor, start=190, beats=3, **changes):
        budget = monitor.play
        budget.enter('connecting', start)
        self.heartbeat(monitor, start + 1, ready=False, ble=True)
        budget.enter('playing', start + 2)
        now = start + 2
        for _ in range(beats):
            now += 5
            self.heartbeat(monitor, now, **dict(dict(ready=False, app_age_ms=30000, internet=False,
                                                     network_age_ms=90000, ble=True), **changes))
        budget.enter('stopping', now + 1)
        return now + 1

    def test_play_must_pass_after_the_soak(self):
        monitor = self.soaked()
        self.assertEqual(monitor.result(186)['status'], 'failed')  # soak alone is not enough
        now = self.play(monitor)
        monitor.play.enter('recovering', now)
        self.heartbeat(monitor, now + 5, ble=False, internet=False, network_age_ms=70000)
        self.assertFalse(monitor.play.passed)
        self.heartbeat(monitor, now + 10, ble=False)
        self.assertTrue(monitor.play.passed)
        result = monitor.result(now + 10)
        self.assertEqual(result['status'], 'passed')
        self.assertEqual(monitor.play.result()['low'], dict(ram_free=40000, ram_largest=20000, ram_min=None))
        self.assertEqual(monitor.play.result()['idle'], MEMORY)

    def test_readiness_pauses_but_the_network_and_link_do_not(self):
        for change in (dict(wifi=False), dict(bench_wifi=False), dict(ip='0.0.0.0'), dict(mqtt=False),
                       dict(ble=False), dict(disconnects=1), dict(boot_id=2), dict(ram_free=None)):
            with self.subTest(change=change):
                with self.assertRaises(EvidenceError):
                    self.play(self.soaked(), **change)

    def test_internal_ram_below_the_budget_fails(self):
        for key, value in (('ram_free', ossm_play.RAM_FREE_FLOOR - 1),
                           ('ram_largest', ossm_play.RAM_LARGEST_FLOOR - 1)):
            with self.subTest(key=key), self.assertRaisesRegex(EvidenceError, key + '.*below'):
                self.play(self.soaked(), **{key: value})

    def test_the_return_to_the_menu_is_recorded_not_judged(self):
        monitor = self.soaked()
        now = self.play(monitor)
        self.heartbeat(monitor, now + 1, ble=True, ram_largest=6400, ram_free=9000)
        self.assertEqual(monitor.play.result()['after']['ram_largest'], 6400)
        self.assertEqual(monitor.play.result()['low']['ram_largest'], 20000)
        with self.assertRaisesRegex(EvidenceError, 'MQTT'):
            self.heartbeat(monitor, now + 2, ble=True, mqtt=False)

    def test_only_a_low_water_mark_set_during_play_counts(self):
        # A dip during boot (before the soak's last heartbeat) is not play's.
        monitor = self.monitor()
        for now in range(5, 190, 5):
            self.heartbeat(monitor, now, ram_min=1000)
        self.play(monitor, ram_min=1000)
        self.assertIsNone(monitor.play.low['ram_min'])
        with self.assertRaisesRegex(EvidenceError, 'ram_min'):
            self.play(self.soaked(), ram_min=ossm_play.RAM_MIN_FLOOR - 1)

    def test_the_menu_between_two_modes_is_recorded_not_judged(self):
        monitor = self.soaked()
        budget = monitor.play
        budget.enter('connecting', 190)
        budget.enter('playing', 192)
        playing = dict(ready=False, app_age_ms=30000, internet=False, network_age_ms=90000, ble=True)
        self.heartbeat(monitor, 195, **playing)
        budget.settle(True)
        # Leaving a mode splits the largest block for a moment, as the final return to the menu does.
        self.heartbeat(monitor, 200, **dict(playing, ram_largest=6400, ram_free=9000, ram_min=3000))
        budget.settle(False)
        self.heartbeat(monitor, 205, **dict(playing, ram_min=3000))
        result = budget.result()
        self.assertEqual(result['heartbeats'], 2)
        self.assertEqual(result['after'], dict(ram_free=9000, ram_largest=6400, ram_min=3000))
        self.assertEqual(result['low'], dict(ram_free=40000, ram_largest=20000, ram_min=None))
        # The network and the link are still required on the way through the menu.
        budget.settle(True)
        with self.assertRaisesRegex(EvidenceError, 'BLE link lost'):
            self.heartbeat(monitor, 210, **dict(playing, ble=False))
        # And the next mode is judged again, a new low-water mark included.
        monitor = self.soaked()
        monitor.play.enter('connecting', 190)
        monitor.play.enter('playing', 192)
        monitor.play.settle(True)
        self.heartbeat(monitor, 195, **dict(playing, ram_min=9000))
        monitor.play.settle(False)
        with self.assertRaisesRegex(EvidenceError, 'ram_min 3000 B'):
            self.heartbeat(monitor, 200, **dict(playing, ram_min=3000))

    def test_firmware_without_memory_figures_fails_the_ossm_soak(self):
        monitor = self.monitor()
        record = dict(event='heartbeat', boot_id=1, uptime_ms=5000, ready=True, app_age_ms=50, wifi=True,
                      bench_wifi=True, ip='192.168.1.10', internet=True, network_age_ms=1000, disconnects=0)
        with self.assertRaisesRegex(EvidenceError, 'does not report internal RAM'):
            monitor.feed(PREFIX+json.dumps(record), 5)

    def test_too_few_heartbeats_or_no_recovery_fails(self):
        monitor = self.soaked(min_heartbeats=5)
        now = self.play(monitor, beats=3)
        with self.assertRaisesRegex(EvidenceError, 'only 3 heartbeats'):
            monitor.play.enter('recovering', now)
        monitor = self.soaked()
        now = self.play(monitor)
        monitor.play.enter('recovering', now)
        with self.assertRaisesRegex(EvidenceError, 'did not reach the internet again'):
            monitor.play.tick(now + ossm_play.RECOVERY_TIMEOUT_S + 1)

    def test_stages_only_move_forward(self):
        budget = PlayBudget()
        with self.assertRaises(EvidenceError):
            budget.enter('playing', 1)
        budget.enter('connecting', 1)
        with self.assertRaises(EvidenceError):
            budget.enter('recovering', 2)

    def test_helpers(self):
        self.assertEqual(ble_address('AABBCC000001'), 'AA:BB:CC:00:00:03')
        self.assertEqual(ble_address('AABBCCDDEEFF'), 'AA:BB:CC:DD:EF:01')
        self.assertEqual(pairing_mac(b'aa:bb:cc:00:00:01;ESP32-D0WD-V3;1;abc;1.0.73'), 'AABBCC000001')
        self.assertIsNone(pairing_mac(b'garbage'))
        summary = state_summary(b'{"state":"strokeEngine.idle","speed":5,"position":"41.25",'
                                b'"pairingCode":"secret-value","sessionId":"secret-value"}')
        self.assertEqual(summary, dict(state='strokeEngine.idle', speed=5, position_mm=41.2))
        self.assertIsNone(state_summary(b'{'))
        # The settings a move sets are kept when the OSSM reports them; nothing else is.
        summary = state_summary(b'{"state":"strokeEngine.idle","speed":8,"stroke":40,"sensation":20,"depth":70,'
                                b'"buffer":100,"pattern":4,"position":"-41.25","sessionId":"secret-value"}')
        self.assertEqual(summary, dict(state='strokeEngine.idle', speed=8, position_mm=-41.2, pattern=4, depth=70,
                                       stroke=40, sensation=20))

    def test_play_fields_are_kept_in_logs(self):
        record = dict(event='heartbeat', boot_id=1, uptime_ms=5000, ready=False, app_age_ms=50, wifi=True,
                      bench_wifi=True, ip='192.168.1.10', internet=True, network_age_ms=1000,
                      network_probe_deferred=False, disconnects=0, mqtt=True, ble=True, **MEMORY)
        self.assertEqual(json.loads(safe_line(PREFIX+json.dumps(record))[len(PREFIX):]), dict(record, ip='192.0.2.1'))
        self.assertNotIn('secret-value', safe_line(PREFIX+json.dumps(dict(record, mqtt='secret-value'))))


class FakeBle:
    """Stands in for bleak: an OSSM that follows go:/set:/stream: commands."""
    MODES = ('strokeEngine', 'simplePenetration', 'streaming')

    def __init__(self, mac='aa:bb:cc:00:00:01', preflight=False, found=True, security=None, bonded=True,
                 rehome=None, deaf=(), drops=(), noticed_after=0):
        self.mac, self.preflight, self.found = mac, preflight, found
        self.security, self.bonded = security, bonded
        # rehome: a mode the OSSM homes again before opening. deaf: settings it ignores.
        self.rehome, self.deaf = rehome, deaf
        # drops: where each connection in turn loses its link: 'connect', a characteristic, or None.
        # noticed_after: how often is_connected still says yes once the link is gone.
        self.drops, self.noticed_after = list(drops), noticed_after
        self.connections = 0
        self.writes, self.state, self.speed = [], 'menu.idle', 0
        self.settings = {}
        self.connected = False

    def module(self):
        fake = self
        class Scanner:
            @staticmethod
            async def find_device_by_address(address, timeout):
                fake.address = address
                return object() if fake.found else None
        class Client:
            def __init__(self, device, timeout):
                self.gone, self.stale = False, fake.noticed_after
            async def connect(self):
                fake.connections += 1
                self.drop = fake.drops.pop(0) if fake.drops else None
                if self.drop == 'timeout':
                    raise asyncio.TimeoutError()
                if self.drop == 'connect':
                    raise OSError(f'Device with address {fake.address} was not found')
                fake.connected = True
            async def disconnect(self):
                fake.connected = False
            @property
            def is_connected(self):
                if self.gone and self.stale:
                    self.stale -= 1
                    return True
                return not self.gone
            async def read_gatt_char(self, uuid):
                if self.gone:
                    raise OSError('Not connected')
                if uuid == self.drop:
                    self.gone = True
                    raise OSError('Operation aborted')
                if uuid == ossm_play.PROTOCOL_INFO:
                    info = dict(protocol='rad-ble', version=1)
                    if fake.security:
                        info['security'] = fake.security
                    return json.dumps(info).encode()
                if fake.security == 'paired' and not fake.bonded:
                    raise OSError('Protocol Error 0x05: Insufficient Authentication')
                if uuid == ossm_play.PAIRING:
                    return (fake.mac + ';ESP32;1;md5;1.0').encode()
                return json.dumps(dict(state=fake.state, speed=fake.speed, position='40.00',
                                       sessionId='secret-value', **fake.settings)).encode()
            async def write_gatt_char(self, uuid, data, response):
                text = data.decode()
                fake.writes.append(text if uuid == ossm_play.COMMAND else f'knob-limit:{text}')
                kind, _, rest = text.partition(':')
                if kind == 'go' and rest in fake.MODES:
                    fake.settings = dict(pattern=0, depth=10, stroke=50, sensation=50)
                    fake.state = (f'{rest}.preflight' if fake.preflight
                                  else 'homing.forward' if fake.rehome == rest else f'{rest}.idle')
                elif text == 'go:menu':
                    fake.state, fake.speed = 'menu.idle', 0
                elif kind == 'set':
                    key, _, value = rest.partition(':')
                    if key == 'speed':
                        fake.speed = int(value)
                    elif key not in fake.deaf:
                        fake.settings[key] = int(value)
        module = MagicMock()
        module.BleakScanner, module.BleakClient = Scanner, Client
        return module


Move = ossm_play.Move
# The real sequence's modes and settings, each played for a moment.
SHORT = (Move('stroke-simple', 'Stroke Engine: Simple Stroke', 'strokeEngine', 0, 5, 30, 60, 50, .5, 5.0),
         Move('stroke-deeper', 'Stroke Engine: Deeper', 'strokeEngine', 4, 8, 40, 70, 20, .5, 5.0),
         Move('simple-penetration', 'Simple Penetration', 'simplePenetration', None, 5, 30, None, None, .5, 5.0),
         Move('streaming', 'Streaming', 'streaming', None, 20, 50, 60, 50, .5, 5.0))


class OssmPlayTests(unittest.TestCase):
    def run_play(self, fake, positions=None, sequence=SHORT, look=None):
        """Play against the fake OSSM. The carriage follows `positions` while a speed is set and rests otherwise."""
        positions = iter(positions or [-60000, -70000, -80000] * 200)
        seen = {}
        def status(path):
            if 'at' not in seen or (fake.speed > 0 and fake.state != 'menu.idle'):
                seen['at'] = next(positions)
            return dict(latest=dict(position=seen['at']), stops=[-156557, -8347])
        budget = PlayBudget(min_heartbeats=0)
        guard = MagicMock()
        events = []
        with patch.dict(sys.modules, bleak=fake.module()), patch('ossm_play.read_status', side_effect=status), \
             patch('ossm_play.START_TIMEOUT_S', 1.5), patch('ossm_play.STOP_TIMEOUT_S', 1.5), \
             patch('ossm_play.CONFIRM_TIMEOUT_S', .4), patch('ossm_play.POLL_S', .05), \
             patch('ossm_play.STILL_SECONDS', .1), patch('ossm_play.LINK_RETRY_S', .05):
            play = OssmPlay(dict(OSSM_DEVICE, variant='16mb'), guard, lambda *a: events.append(a),
                            budget=budget, sequence=sequence, rest_s=.15, look=look)
            play.start()
            play._thread.join(timeout=30)
        return play, events

    def results(self, play):
        return {step['key']: step['status'] for step in play.steps.result()}

    def test_plays_every_mode_then_stops_and_disconnects(self):
        fake = FakeBle()
        looks = []
        play, events = self.run_play(fake, look=lambda key, label: looks.append(key))
        self.assertIsNone(play.error)
        self.assertEqual(fake.address, 'AA:BB:CC:00:00:03')
        self.assertEqual(fake.writes[:7], ['knob-limit:false', 'go:strokeEngine', 'set:pattern:0', 'set:depth:60',
                                           'set:stroke:30', 'set:sensation:50', 'set:speed:5'])
        writes = fake.writes
        # Every mode is opened from the menu, in order, and left with the carriage stopped first.
        self.assertEqual([w for w in writes if w.startswith('go:')],
                         ['go:strokeEngine', 'go:menu', 'go:simplePenetration', 'go:menu', 'go:streaming',
                          'go:menu', 'go:menu'])
        for index, write in enumerate(writes):
            if write == 'go:menu':
                self.assertEqual(writes[index - 1], 'set:speed:0')
        # The second pattern is set inside Stroke Engine, without a visit to the menu.
        self.assertLess(writes.index('set:pattern:4'), writes.index('go:menu'))
        self.assertIn('set:stroke:30', writes[writes.index('go:simplePenetration'):writes.index('go:streaming')])
        stream = [w for w in writes if w.startswith('stream:')]
        self.assertEqual(stream[0], f'stream:0:{ossm_play.STREAM_APPROACH_MS}')
        self.assertTrue(set(stream[1:]) <= {f'stream:{p}:{ms}' for p, ms in ossm_play.STREAM})
        self.assertEqual(writes[-2:], ['set:speed:0', 'go:menu'])
        self.assertFalse(fake.connected)
        self.assertEqual(play.budget.stage, 'recovering')
        record = play.result()
        self.assertTrue(record['identity'] and record['stopped'])
        self.assertEqual(record['travel_mm'], round(20000 / ossm_play.COUNTS_PER_MM, 1))
        self.assertEqual([move['key'] for move in record['moves']], [move.key for move in SHORT])
        self.assertNotIn('secret-value', json.dumps(record))
        self.assertNotIn('secret-value', json.dumps(play.steps.snapshot()))
        # One named result per part of the run, all passed, in the order they ran.
        self.assertEqual([step['key'] for step in play.steps.result()],
                         ['link', 'open-strokeEngine', 'stroke-simple', 'stroke-deeper', 'open-simplePenetration',
                          'simple-penetration', 'open-streaming', 'streaming', 'stop'])
        self.assertEqual(set(self.results(play).values()), {'passed'})
        simple = play.steps.result()[2]
        self.assertEqual(simple['settings'], dict(pattern='Simple Stroke', depth=60, stroke=30, sensation=50, speed=5))
        self.assertIn('mm of travel', simple['detail'])
        # The controller is photographed at the menu and once in every mode.
        self.assertEqual(looks, ['menu', 'strokeEngine', 'simplePenetration', 'streaming'])

    def test_the_real_sequence_covers_what_a_run_must_show(self):
        modes = [move.mode for move in ossm_play.SEQUENCE]
        self.assertEqual(sorted(set(modes), key=modes.index), ['strokeEngine', 'simplePenetration', 'streaming'])
        self.assertGreaterEqual(len({move.pattern for move in ossm_play.SEQUENCE if move.mode == 'strokeEngine'}), 3)
        self.assertEqual(len({move.key for move in ossm_play.SEQUENCE}), len(ossm_play.SEQUENCE))
        for move in ossm_play.SEQUENCE:
            # Slow, and a window that stays off both ends of the rail.
            self.assertLessEqual(move.speed, 20)
            self.assertLessEqual(move.stroke, 50)
            if move.depth is not None:
                # Streaming's stroke is a share of its depth; Stroke Engine's is a share of the rail.
                near = (move.depth * (100 - move.stroke) / 100 if move.mode == 'streaming'
                        else move.depth - move.stroke)
                self.assertLessEqual(move.depth, 70)
                self.assertGreaterEqual(near, 20)
        self.assertGreater(ossm_play.REST_SECONDS, ossm_play.SESSION_IDLE_S)
        self.assertGreater(ossm_play.MIN_PLAY_HEARTBEATS, 15)

    def test_another_board_gets_no_command(self):
        fake = FakeBle(mac='11:22:33:44:55:66')
        play, _ = self.run_play(fake)
        self.assertIn('enrolled factory MAC', play.error)
        self.assertEqual(fake.writes, [])
        self.assertEqual(self.results(play)['link'], 'failed')

    def test_a_board_that_stays_in_preflight_is_stopped_and_fails(self):
        fake = FakeBle(preflight=True)
        play, _ = self.run_play(fake)
        self.assertIn('speed knob at zero', play.error)
        self.assertEqual(fake.writes[-2:], ['set:speed:0', 'go:menu'])
        self.assertNotEqual(play.budget.stage, 'recovering')
        # The step that failed is named, and what never ran is marked so.
        results = self.results(play)
        self.assertEqual((results['link'], results['open-strokeEngine']), ('passed', 'failed'))
        self.assertEqual({results[key] for key in ('stroke-simple', 'open-streaming', 'streaming', 'stop')},
                         {'skipped'})

    def test_an_ossm_that_homes_again_between_modes_fails_that_step(self):
        fake = FakeBle(rehome='simplePenetration')
        play, _ = self.run_play(fake)
        self.assertIn('homed again before Simple Penetration', play.error)
        results = self.results(play)
        self.assertEqual((results['stroke-deeper'], results['open-simplePenetration'], results['streaming']),
                         ('passed', 'failed', 'skipped'))
        self.assertEqual(fake.writes[-2:], ['set:speed:0', 'go:menu'])

    def test_a_setting_the_ossm_does_not_take_fails_that_step(self):
        fake = FakeBle(deaf=('pattern',))
        play, _ = self.run_play(fake)
        self.assertIn('pattern 0 after pattern 4 was set', play.error)
        results = self.results(play)
        self.assertEqual((results['stroke-simple'], results['stroke-deeper']), ('passed', 'failed'))
        self.assertNotIn('set:speed:8', fake.writes)

    def test_no_motion_or_a_carriage_near_a_stop_fails(self):
        rest = -8347 - round(8.6 * ossm_play.COUNTS_PER_MM)   # where homing leaves it
        closer = -8347 - round(5.0 * ossm_play.COUNTS_PER_MM)
        for positions, message in (([-60000] * 600, 'mm of travel'),
                                   ([-60000] + [-10000, -60000] * 300, 'measured stop'),
                                   ([rest] + [closer, -60000] * 300, 'measured stop')):
            with self.subTest(message=message, rest=positions[0]):
                fake = FakeBle()
                play, _ = self.run_play(fake, positions)
                self.assertIn(message, play.error)
                self.assertEqual(fake.writes[-2:], ['set:speed:0', 'go:menu'])
                self.assertEqual(self.results(play)['stroke-simple'], 'failed')

    def test_a_mode_that_moves_too_little_fails_only_its_own_step(self):
        # The carriage moves in Stroke Engine and stands still in Simple Penetration.
        fake = FakeBle()
        def positions():
            cycle = itertools.cycle([-60000, -70000, -80000])
            while True:
                yield next(cycle) if fake.state.startswith('strokeEngine') else -60000
        play, _ = self.run_play(fake, positions(), sequence=(SHORT[0], SHORT[2]))
        self.assertIn('travel in Simple Penetration', play.error)
        results = self.results(play)
        self.assertEqual((results['stroke-simple'], results['simple-penetration'], results['stop']),
                         ('passed', 'failed', 'skipped'))

    def test_play_may_start_where_homing_left_the_carriage(self):
        rest = -8347 - round(8.6 * ossm_play.COUNTS_PER_MM)
        fake = FakeBle()
        play, _ = self.run_play(fake, [rest] + [-60000, -70000, -80000] * 200)
        self.assertIsNone(play.error)
        record = play.result()
        self.assertEqual(record['rest_margin_mm'], 8.6)
        self.assertEqual(record['stop_margin_mm'], 8.6)

    def test_a_photograph_that_fails_does_not_fail_the_play(self):
        def look(key, label):
            return False
        play, _ = self.run_play(FakeBle(), look=look)
        self.assertIsNone(play.error)

    def test_a_paired_build_plays_once_this_pc_is_paired(self):
        fake = FakeBle(security='paired')
        play, _ = self.run_play(fake, sequence=SHORT[:1])
        self.assertIsNone(play.error)
        self.assertEqual(play.result()['security'], 'paired')
        self.assertTrue(play.result()['identity'])

    def test_a_paired_build_that_refuses_this_pc_says_so_and_gets_no_command(self):
        fake = FakeBle(security='paired', bonded=False)
        play, _ = self.run_play(fake)
        self.assertEqual(play.error, ossm_play.PAIRING_NEEDED)
        self.assertEqual(fake.writes, [])

    def test_an_open_build_reports_open(self):
        play, _ = self.run_play(FakeBle(security='open'), sequence=SHORT[:1])
        self.assertIsNone(play.error)
        self.assertEqual(play.result()['security'], 'open')

    def test_a_link_lost_before_the_identity_is_connected_again(self):
        for drops, security in ((['connect'], 'open'), ([ossm_play.PROTOCOL_INFO], 'open'),
                                ([ossm_play.PAIRING], 'paired'), ([ossm_play.PROTOCOL_INFO, ossm_play.PAIRING], 'paired')):
            with self.subTest(drops=drops):
                fake = FakeBle(security=security, drops=drops)
                play, events = self.run_play(fake, sequence=SHORT[:1])
                self.assertIsNone(play.error)
                self.assertEqual(fake.connections, len(drops) + 1)
                self.assertFalse(fake.connected)
                record = play.result()
                self.assertEqual((record['security'], record['identity']), (security, True))
                self.assertEqual(len(record['lost_links']), len(drops))
                # The step passes and says how many links it took, without the OSSM's address.
                link = play.steps.result()[0]
                self.assertEqual((link['key'], link['status']), ('link', 'passed'))
                self.assertIn(f'connected on attempt {len(drops) + 1}', link['detail'])
                self.assertNotIn(play.address, link['detail'])
                self.assertEqual(fake.writes[:2], ['knob-limit:false', 'go:strokeEngine'])
                self.assertEqual(len([text for _, text in events if 'lost before the identity' in text]), len(drops))

    def test_a_first_connection_that_holds_reports_no_lost_link(self):
        play, _ = self.run_play(FakeBle(), sequence=SHORT[:1])
        self.assertEqual(play.result()['lost_links'], [])
        self.assertNotIn('attempt', play.steps.result()[0]['detail'])

    def test_a_lost_link_windows_notices_late_is_still_a_lost_link(self):
        fake = FakeBle(security='paired', drops=[ossm_play.PAIRING], noticed_after=3)
        play, _ = self.run_play(fake, sequence=SHORT[:1])
        self.assertIsNone(play.error)
        self.assertEqual(fake.connections, 2)

    def test_an_ossm_that_keeps_losing_the_link_fails_and_gets_no_command(self):
        for security, hint in (('open', False), ('paired', True)):
            with self.subTest(security=security):
                fake = FakeBle(security=security, drops=[ossm_play.PAIRING] * 10)
                play, _ = self.run_play(fake)
                self.assertEqual(fake.connections, ossm_play.LINK_ATTEMPTS)
                self.assertIn(f'lost {ossm_play.LINK_ATTEMPTS} times before the identity', play.error)
                # A paired OSSM that forgot this PC may close the link instead of refusing the read.
                self.assertEqual('pair it again' in play.error, hint)
                self.assertEqual(fake.writes, [])
                self.assertEqual(self.results(play)['link'], 'failed')

    def test_only_a_lost_link_is_tried_again(self):
        # Never connected, refused by a paired build, or lost once the identity was confirmed: one connection.
        for fake, message in ((FakeBle(drops=['timeout']), 'TimeoutError'),
                              (FakeBle(security='paired', bonded=False), ossm_play.PAIRING_NEEDED),
                              (FakeBle(drops=[ossm_play.STATE]), 'Operation aborted')):
            with self.subTest(message=message):
                play, _ = self.run_play(fake)
                self.assertIn(message, play.error)
                self.assertEqual(fake.connections, 1)
                self.assertEqual(play.result()['lost_links'], [])

    def test_a_missing_ossm_fails_without_connecting(self):
        play, _ = self.run_play(FakeBle(found=False))
        self.assertIn('not advertising', play.error)
        self.assertEqual(self.results(play)['link'], 'failed')


class HostTests(unittest.TestCase):
    def test_verified_connection_is_reused_without_loading_a_second_stub(self):
        spec = policy('researchanddesire/dtt', 'v1')
        connected = MagicMock()
        connected.run_stub.return_value = connected
        connected.CHIP_NAME = 'ESP32'
        connected.read_mac.return_value = bytes.fromhex(MAC)
        connected.flash_id.return_value = 22 << 16
        connected.read_flash.return_value = b''.join(
            struct.pack('<HBBII16sI', 0x50aa, row[1], row[2], row[3], row[4], row[0].encode(), 0)
            for row in spec['partitions'])+b'\xff'*32
        with patch('write.esptool.detect_chip', return_value=connected), patch('write.esptool.main') as writer:
            write_verified('COM99', spec, MAC, Path('bundle'))
            self.assertIn('--no-stub', writer.call_args.args[0])
            self.assertIn('--compress', writer.call_args.args[0])
            self.assertEqual(writer.call_args.args[0][writer.call_args.args[0].index('--after')+1], 'no_reset_stub')
            self.assertIs(writer.call_args.kwargs['esp'], connected)
            connected.run_stub.assert_called_once()
            self.assertEqual(connected.WRITE_FLASH_ATTEMPTS, 1)

    def test_nvs_change_after_write_fails_validation(self):
        spec = policy('researchanddesire/dtt', 'v1')
        connected = MagicMock()
        connected.run_stub.return_value = connected
        connected.read_flash.side_effect = [b'preserved identity', b'changed identity']
        with patch('write.esptool.detect_chip', return_value=connected), \
             patch('write.verify_connected'), patch('write.esptool.main'):
            with self.assertRaisesRegex(RuntimeError, 'NVS changed'):
                write_verified('COM99', spec, MAC, Path('bundle'))
        connected._port.close.assert_called_once()

    def test_larger_trainer_requires_explicit_enrollment_exception(self):
        spec = policy('researchanddesire/dtt', 'v1')
        self.assertFalse(physical_flash_allowed(spec, 16777216))
        self.assertTrue(physical_flash_allowed(spec, 16777216, True))
        self.assertFalse(physical_flash_allowed(spec, 8388608, True))
        self.assertFalse(physical_flash_allowed(policy('researchanddesire/OSSM', '4mb'), 16777216, True))

    def test_only_the_16mb_ossm_may_also_serve_the_smaller_lane(self):
        self.assertTrue(physical_flash_allowed(policy('researchanddesire/OSSM', '16mb'), 16777216))
        self.assertTrue(physical_flash_allowed(policy('researchanddesire/OSSM', '16mb'), 16777216, True))
        self.assertFalse(physical_flash_allowed(policy('researchanddesire/OSSM', '16mb'), 16777216, 'yes'))
        self.assertFalse(physical_flash_allowed(policy('researchanddesire/OSSM', '16mb'), 4194304, True))
        self.assertFalse(physical_flash_allowed(policy('researchanddesire/dtt', 'v2'), 16777216, True))
        self.assertFalse(physical_flash_allowed(policy('researchanddesire/lkbx', 'r2'), 16777216, True))
        self.assertFalse(physical_flash_allowed(policy('researchanddesire/radr', 'r8'), 16777216, True))

    def test_dual_lane_ossm_enrolls_as_one_16mb_board(self):
        with tempfile.TemporaryDirectory() as directory:
            fixture = Path(directory)/'fixture.json'
            device = dict(product='ossm', chip='esp32', flash_bytes=16777216, psram=None, enrolled=True,
                          device_id=MAC, usb_vid=4292, usb_pid=60000, usb_location='9-9.3.4.2',
                          allow_larger_flash=True)
            fixture.write_text(json.dumps(dict(schema=1, products=dict(ossm={'16mb': device}))))
            self.assertEqual(list(load_fixture(fixture, 'researchanddesire/OSSM')), ['16mb'])
            # The flag never relabels the board as a 4 MB fixture or adds a second capacity.
            fixture.write_text(json.dumps(dict(schema=1, products=dict(ossm={'4mb': device}))))
            with self.assertRaises(ValueError): load_fixture(fixture, 'researchanddesire/OSSM')
            fixture.write_text(json.dumps(dict(schema=1, products=dict(ossm={'4mb': device, '16mb': device}))))
            with self.assertRaises(ValueError): load_fixture(fixture, 'researchanddesire/OSSM')

    def test_dual_lane_ossm_may_restore_its_layout_after_a_v1_release(self):
        spec = policy('researchanddesire/OSSM', '16mb')
        self.assertTrue(installed_layout_allowed(spec, OSSM_16MB))
        self.assertTrue(installed_layout_allowed(spec, OSSM_4MB, True))
        self.assertFalse(installed_layout_allowed(spec, OSSM_4MB))
        self.assertFalse(installed_layout_allowed(spec, DTT_V1, True))
        self.assertFalse(installed_layout_allowed(policy('researchanddesire/OSSM', '4mb'), OSSM_16MB, True))
        self.assertFalse(installed_layout_allowed(policy('researchanddesire/dtt', 'v2'), DTT_V1, True))
        # Both reviewed OSSM layouts keep NVS in place, so the write's NVS check still holds.
        self.assertEqual([r for r in OSSM_4MB if r[0] == 'nvs'], [r for r in OSSM_16MB if r[0] == 'nvs'])

    def test_write_replaces_the_v1_layout_only_on_the_dual_lane_ossm(self):
        spec = policy('researchanddesire/OSSM', '16mb')
        table = b''.join(struct.pack('<HBBII16sI', 0x50aa, row[1], row[2], row[3], row[4], row[0].encode(), 0)
                         for row in OSSM_4MB)+b'\xff'*32
        def connected_board():
            connected = MagicMock()
            connected.run_stub.return_value = connected
            connected.CHIP_NAME = 'ESP32'
            connected.read_mac.return_value = bytes.fromhex(MAC)
            connected.flash_id.return_value = 24 << 16
            connected.read_flash.side_effect = lambda offset, size: table if offset == 0x8000 else b'nvs'
            return connected
        for allowed in (True, False):
            with self.subTest(allowed=allowed), patch('write.esptool.detect_chip', return_value=connected_board()), \
                 patch('write.esptool.main') as writer:
                if allowed:
                    write_verified('COM99', spec, MAC, Path('bundle'), 16777216, True)
                    offsets = writer.call_args.args[0]
                    self.assertIn('0x8000', offsets)
                else:
                    with self.assertRaisesRegex(RuntimeError, 'installed partitions changed'):
                        write_verified('COM99', spec, MAC, Path('bundle'), 16777216, False)
                    writer.assert_not_called()

    def test_probe_accepts_the_v1_layout_only_on_the_dual_lane_ossm(self):
        spec = policy('researchanddesire/OSSM', '16mb')
        table = b''.join(struct.pack('<HBBII16sI', 0x50aa, row[1], row[2], row[3], row[4], row[0].encode(), 0)
                         for row in OSSM_4MB)+b'\xff'*32
        def esptool(port, spec, args, log, timeout=90):
            if args[0] == 'read_flash':
                Path(args[3]).write_bytes(table)
                return ''
            return 'MAC: aa:bb:cc:dd:ee:ff\nDetected flash size: 16MB\n'
        device = dict(device_id=MAC, flash_bytes=16777216)
        with patch('run.esptool', side_effect=esptool):
            probe('COM99', spec, dict(device, allow_larger_flash=True), None)
            with self.assertRaisesRegex(RuntimeError, 'installed partition layout differs'):
                probe('COM99', spec, device, None)

    def test_production_and_main_track_health_lines_are_kept(self):
        boot = {'event': 'boot', 'boot_id': 7, 'uptime_ms': 812, 'build_sha': 'a'*40, 'track': 'main',
                'variant': '4mb', 'device_id': MAC, 'image_sha256': 'b'*64, 'reset_reason': 1, 'hat_mode': 'off',
                'factory_id': '1234-5678-9ABC'}
        heartbeat = {'event': 'heartbeat', 'boot_id': 7, 'uptime_ms': 5000, 'main_menu': True,
                     'menu_age_ms': 12, 'hat': False, 'homed': True}
        for prefix in ('LKBX_HEALTH ', 'OSSM_HEALTH ', 'DTT_HEALTH ', 'RADR_HEALTH '):
            for record in (boot, heartbeat, {'event': 'wifi_connected', 'boot_id': 7, 'uptime_ms': 9, 'ip': '10.0.0.4'},
                           {'event': 'cloud_ok', 'boot_id': 7, 'uptime_ms': 9},
                           {'event': 'heartbeat', 'boot_id': 7, 'uptime_ms': 9, 'ram_free': 4, 'ram_largest': 2}):
                line = prefix+json.dumps(record)
                # Which board and which address it was stays on the rig.
                public = {key: {'device_id': '[address]', 'factory_id': '[id]', 'ip': '192.0.2.1'}.get(key, value)
                          for key, value in record.items()}
                self.assertEqual(json.loads(safe_line('I (12) x: '+line).split(prefix, 1)[1]), public)
        broker = {'event': 'mqtt_connected', 'boot_id': 7, 'uptime_ms': 9,
                  'broker': 'mqtts://broker.example.com'}
        self.assertIn('broker.example.com', safe_line('OSSM_HEALTH '+json.dumps(broker)))
        for factory_id, kept in (('none',)*2, ('foreign',)*2, ('unreadable',)*2, ('FFFF-FFFF-FFFF', '[id]')):
            line = 'DTT_HEALTH '+json.dumps({**boot, 'factory_id': factory_id})
            self.assertEqual(json.loads(safe_line(line).split('DTT_HEALTH ', 1)[1])['factory_id'], kept)
        for damaged in ('1234-5678-9abc', '123456789ABC', 'none ', ''):
            self.assertIn('redacted', safe_line('DTT_HEALTH '+json.dumps({**boot, 'factory_id': damaged})))
        for unsafe in ({**broker, 'broker': 'mqtts://user:secret-value@host'}, {**boot, 'password': 'secret-value'},
                       {**boot, 'track': 'secret-value'}, {**heartbeat, 'hat': 'secret-value'},
                       {**boot, 'factory_id': 'secret-value'}):
            self.assertNotIn('secret-value', safe_line('OSSM_HEALTH '+json.dumps(unsafe)))
        self.assertNotIn('secret-value', safe_line('OSSM_HEALTH {"event":"boot","note":"secret-value"'))
        staging = {'event': 'boot', 'boot_id': 1, 'uptime_ms': 2, 'track': 'main', 'product': 'ossm'}
        self.assertEqual(json.loads(safe_line(PREFIX+json.dumps(staging))[len(PREFIX):]), staging)

    def test_hat_switch_reply_and_mode_are_kept(self):
        reply = {'mode': 'off', 'applies': 'next_boot'}
        self.assertEqual(json.loads(safe_line(HAT_PREFIX+json.dumps(reply))[len(HAT_PREFIX):]), reply)
        self.assertNotIn('secret-value', safe_line(HAT_PREFIX+json.dumps({**reply, 'x': 'secret-value'})))
        self.assertNotIn('secret-value', safe_line(HAT_PREFIX+json.dumps({'mode': 'secret-value', 'applies': 'next_boot'})))
        status = dict(detected=True, fresh=True, passive=True, guardReady=True, guardArmed=False,
                      guardLatched=False, outputDisabled=True, guardFault=0)
        kept = json.loads(safe_line(HAT_PREFIX+json.dumps({**status, 'mode': 'auto', 'ageMs': 3}))[len(HAT_PREFIX):])
        self.assertEqual(kept, {**status, 'mode': 'auto'})

    def test_swapped_device_cannot_reach_write_flash(self):
        spec = policy('researchanddesire/dtt', 'v1')
        connected = MagicMock()
        connected.run_stub.return_value = connected
        connected.CHIP_NAME = 'ESP32'
        connected.read_mac.return_value = bytes.fromhex('112233445566')
        with patch('write.esptool.detect_chip', return_value=connected), patch('write.esptool.main') as writer:
            with self.assertRaisesRegex(RuntimeError, 'factory MAC changed'):
                write_verified('COM99', spec, MAC, Path('bundle'))
            writer.assert_not_called()
            connected._port.close.assert_called_once()

    def test_a_closed_bluetooth_link_keeps_only_its_reason_number(self):
        line = '\x1b[0;32mI (81234) NIMBLE: Client disconnected: aa:bb:cc:00:00:01, reason: 531\x1b[0m'
        self.assertEqual(safe_line(line), '[device log redacted: BLE client disconnected, reason 531]')
        for other in ('Client disconnected: secret-value', 'Client disconnected: secret-value, reason: secret-value',
                      'reason: 12 secret-value'):
            self.assertEqual(safe_line(other), '[device log redacted]')

    def test_sensitive_unstructured_logs_are_redacted(self):
        self.assertEqual(safe_line('RAD_STATE pairing'), 'RAD_STATE pairing')
        self.assertNotIn('secret-value', safe_line('RAD_STATE secret-value'))
        self.assertNotIn('secret-value', safe_line('password=secret-value'))
        self.assertNotIn('secret-value', safe_line('RAD_HEALTH {"password":"secret-value"}'))
        for key in ('event', 'build_sha', 'uptime_ms', 'ip', 'ready'):
            self.assertNotIn('secret-value', safe_line(PREFIX+json.dumps({key: 'secret-value'})))

    def test_missing_or_wrong_capacity_fixture_fails(self):
        with tempfile.TemporaryDirectory() as directory:
            fixture = Path(directory)/'fixture.json'
            fixture.write_text('{"products": {"dtt": {}}}')
            with self.assertRaises(ValueError): load_fixture(fixture, 'researchanddesire/dtt')

    def test_wrong_capacity_or_duplicate_identity_fails_enrollment(self):
        with tempfile.TemporaryDirectory() as directory:
            fixture = Path(directory)/'fixture.json'
            devices = {}
            for n, variant in enumerate(('v1', 'v2')):
                spec = policy('researchanddesire/dtt', variant)
                devices[variant] = dict(product='dtt', chip='esp32', flash_bytes=spec['flash_bytes'],
                                        psram=None, enrolled=True, device_id=f'AABBCCDDEE{n:02X}',
                                        usb_vid=0x10c4, usb_pid=0xea60, usb_location=f'usb-{n}')
            fixture.write_text(json.dumps(dict(schema=1, products=dict(dtt=devices))))
            self.assertEqual(len(load_fixture(fixture, 'researchanddesire/dtt')), 2)
            devices['v1']['flash_bytes'] = 16777216
            fixture.write_text(json.dumps(dict(schema=1, products=dict(dtt=devices))))
            with self.assertRaises(ValueError): load_fixture(fixture, 'researchanddesire/dtt')
            devices['v1']['flash_bytes'] = 4194304
            devices['v2']['device_id'] = devices['v1']['device_id']
            fixture.write_text(json.dumps(dict(schema=1, products=dict(dtt=devices))))
            with self.assertRaises(ValueError): load_fixture(fixture, 'researchanddesire/dtt')

    def test_flash_interruption_or_serial_failure_is_not_retried(self):
        repo = 'researchanddesire/dtt'
        for stage in ('probe', 'flash', 'observe'):
            with self.subTest(stage=stage), tempfile.TemporaryDirectory() as directory:
                root = Path(directory)
                bundle = make_bundle(root, repo)
                manifest = validate(bundle, repo, SHA, '42', '1')
                with patch('run.find_port', return_value='COM99'), patch('run.probe') as probe, \
                     patch('run.flash') as flash, patch('run.observe') as observe:
                    {'probe': probe, 'flash': flash, 'observe': observe}[stage].side_effect = OSError('interrupted')
                    result = test_device('v1', dict(device_id=MAC, flash_bytes=4194304), manifest, bundle, root)
                    self.assertEqual(result['status'], 'failed')
                    self.assertEqual(result['error'], 'interrupted')
                    self.assertLessEqual(flash.call_count, 1)
                    if stage != 'observe': observe.assert_not_called()
                    self.assertTrue((root/'v1-result.json').exists())

    def test_missing_device_prevents_all_writes_and_produces_junit(self):
        repo = 'researchanddesire/dtt'
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            bundle = make_bundle(root, repo)
            args = ['run.py', '--repository', repo, '--build-sha', SHA, '--run-id', '42', '--run-attempt', '1',
                    '--bundle', str(bundle), '--fixture', str(root/'fixture.json'),
                    '--output', str(root/'output'), '--lock-directory', str(root/'locks')]
            with patch('sys.argv', args), patch('run.load_fixture', return_value={'v1': {}, 'v2': {}}), \
                 patch('run.find_port', side_effect=['COM99', RuntimeError('missing device')]), patch('run.flash') as flash:
                self.assertEqual(main(), 1)
                flash.assert_not_called()
                self.assertIn('failures="1"', (root/'output/junit.xml').read_text())

    def test_usb_location_matches_with_or_without_the_interface_suffix(self):
        def port(device, location, serial_number=None, vid=4292, pid=60000):
            return MagicMock(device=device, location=location, serial_number=serial_number, vid=vid, pid=pid)
        ports = [port('COM6', '9-9.3.4.2:x.0'), port('COM5', '9-9.4:x.0'), port('COM7', '9-9.3.3:x.0'),
                 port('COM4', '9-9.2', '0001'), port('COM10', None, 'D8:3B', 12346, 4097)]
        fixture = lambda **identity: dict(usb_vid=4292, usb_pid=60000, **identity)
        with patch('serial.tools.list_ports.comports', return_value=ports):
            self.assertEqual(find_port(fixture(usb_location='9-9.3.4.2')), 'COM6')
            self.assertEqual(find_port(fixture(usb_location='9-9.3.3:x.0')), 'COM7')
            self.assertEqual(find_port(fixture(usb_serial='0001')), 'COM4')
            # A deeper path is a different socket, and a port without a location never matches.
            with self.assertRaisesRegex(RuntimeError, 'exactly one USB identity'):
                find_port(fixture(usb_location='9-9.3.4'))
            with self.assertRaisesRegex(RuntimeError, 'exactly one USB identity'):
                find_port(dict(usb_vid=12346, usb_pid=4097, usb_location=None))

    def test_os_lock_blocks_another_repository_process(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory)/'shared.lock'
            with rig_lock(path):
                code = 'from pathlib import Path; from run import rig_lock\nwith rig_lock(Path(__import__("sys").argv[1])): pass'
                result = subprocess.run([sys.executable, '-c', code, str(path)], cwd=Path(__file__).parent,
                                        capture_output=True, text=True)
                self.assertNotEqual(result.returncode, 0)
                self.assertIn('another process owns', result.stderr)
            with rig_lock(path): pass

    def test_lock_names_its_holder_and_forgets_it_on_release(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory)/'ossm.lock'
            holder = Path(directory)/'ossm.lock.holder'
            with rig_lock(path, owner='bench session'):
                note = json.loads(holder.read_text())
                self.assertEqual((note['pid'], note['owner'], note['priority']), (os.getpid(), 'bench session', False))
            self.assertFalse(holder.exists())

    def test_pull_request_run_takes_the_fixture_from_a_manual_holder(self):
        # The child stands in for a bench session; this test plays the rig watchdog.
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory)/'ossm.lock'
            # It names its own process: a Windows venv's python.exe only starts the real interpreter.
            code = ('import os, sys, time; from pathlib import Path; from run import rig_lock\n'
                    'with rig_lock(Path(sys.argv[1]), owner="bench session"):\n'
                    '    print("held", os.getpid(), flush=True); time.sleep(60)')
            child = subprocess.Popen([sys.executable, '-c', code, str(path)], cwd=Path(__file__).parent,
                                     stdout=subprocess.PIPE, text=True)
            try:
                word, holder_pid = child.stdout.readline().split()
                self.assertEqual(word, 'held')
                preempt = Path(directory)/'ossm.lock.preempt'
                seen = {}

                def watchdog():
                    for _ in range(100):
                        if preempt.exists():
                            seen['request'] = json.loads(preempt.read_text())
                            seen['holder'] = json.loads((Path(directory)/'ossm.lock.holder').read_text())
                            child.kill()
                            return
                        time.sleep(0.05)
                thread = threading.Thread(target=watchdog); thread.start()
                with rig_lock(path, priority=True, owner='researchanddesire/OSSM run 7-1', wait_s=20):
                    thread.join()
                    self.assertEqual(seen['request']['pid'], os.getpid())
                    self.assertEqual(seen['holder']['pid'], int(holder_pid))
                    self.assertFalse(seen['holder']['priority'])
                    self.assertFalse(preempt.exists())
                    now = json.loads((Path(directory)/'ossm.lock.holder').read_text())
                    self.assertTrue(now['priority'])
            finally:
                child.kill(); child.wait(); child.stdout.close()

    def test_pull_request_run_gives_up_when_the_fixture_is_never_freed(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory)/'ossm.lock'
            with rig_lock(path):
                code = ('import sys; from pathlib import Path; from run import rig_lock\n'
                        'with rig_lock(Path(sys.argv[1]), priority=True, wait_s=1.2): pass')
                result = subprocess.run([sys.executable, '-c', code, str(path)], cwd=Path(__file__).parent,
                                        capture_output=True, text=True)
                self.assertNotEqual(result.returncode, 0)
                self.assertIn('another process owns', result.stderr)
            self.assertFalse((Path(directory)/'ossm.lock.preempt').exists())



RADAR_DEVICE = dict(product='radr', enrolled=True, chip='esp32s3', flash_bytes=16777216, psram='r8',
                    device_id='AABBCC000002', usb_vid=4292, usb_pid=60000, usb_serial='0001')
OSSM_DEVICE = dict(product='ossm', enrolled=True, chip='esp32', flash_bytes=16777216, psram=None,
                   device_id='AABBCC000001', usb_vid=4292, usb_pid=60000, usb_location='9-9.3.4.2')


class RadarIsolationTests(unittest.TestCase):
    """OSSM PR runs keep the rig's Radar in its ROM loader, then park the OSSM before releasing it."""
    def setUp(self):
        self.calls, self.failing, self.macs = [], set(), {}

    def esptool(self, port, spec, args, log, timeout=90, after='no_reset'):
        self.calls.append((port, args[0], after))
        if port in self.failing:
            raise RuntimeError('esptool failed: '+args[0])
        mac = self.macs.get(port, {'COM4': RADAR_DEVICE, 'COM6': OSSM_DEVICE}[port]['device_id'])
        return 'MAC: ' + ':'.join(mac[i:i+2] for i in range(0, 12, 2)).lower() + '\n'

    def port(self, device):
        return 'COM4' if device['product'] == 'radr' else 'COM6'

    def hold(self, directory, events):
        return RadarHold(RADAR_DEVICE, {'16mb': OSSM_DEVICE}, 'researchanddesire/OSSM', Path(directory),
                         lambda variant, name: events.append((variant, name)))

    def test_the_ossm_is_parked_before_the_radar_is_released(self):
        events = []
        with tempfile.TemporaryDirectory() as directory, patch('run.esptool', side_effect=self.esptool), \
             patch('run.find_port', side_effect=self.port):
            hold = self.hold(directory, events)
            hold.hold()
            hold.release()
            hold.release()  # idempotent
            self.assertTrue(Path(directory, 'radar-hold.log').exists())
        self.assertEqual(self.calls, [('COM4', 'read_mac', 'no_reset'), ('COM6', 'read_mac', 'no_reset'),
                                      ('COM4', 'read_mac', 'hard_reset')])
        self.assertEqual(hold.record, dict(enrolled=True, held=True, ossm_parked=True, released=True, errors=[]))
        self.assertEqual([variant for variant, _ in events], ['radr', '16mb', 'radr'])

    def test_the_radar_stays_held_when_the_ossm_cannot_be_parked(self):
        events = []
        self.failing.add('COM6')
        with tempfile.TemporaryDirectory() as directory, patch('run.esptool', side_effect=self.esptool), \
             patch('run.find_port', side_effect=self.port):
            hold = self.hold(directory, events)
            hold.hold()
            hold.release()
        self.assertNotIn(('COM4', 'read_mac', 'hard_reset'), self.calls)
        self.assertFalse(hold.record['released'])
        self.assertIn('the Radar stays held', hold.record['errors'][0])
        self.assertEqual(events[-1], ('radr', 'left in its ROM loader: the OSSM could not be parked'))

    def test_a_wrong_board_on_either_port_is_not_accepted(self):
        self.macs['COM4'] = 'AABBCCDDEEFF'
        with tempfile.TemporaryDirectory() as directory, patch('run.esptool', side_effect=self.esptool), \
             patch('run.find_port', side_effect=self.port):
            with self.assertRaisesRegex(RuntimeError, 'factory MAC'):
                self.hold(directory, []).hold()
            untouched = self.hold(directory, [])
            untouched.release()  # never held: nothing to park or release
        self.assertEqual(self.calls, [('COM4', 'read_mac', 'no_reset')])

    def run_main(self, repository='researchanddesire/OSSM', radar_enrolled=True):
        product = REPOSITORIES[repository]
        devices = {'16mb': OSSM_DEVICE} if product == 'ossm' else {'v1': {'port': 'COM7'}, 'v2': {'port': 'COM8'}}
        self.timeline, self.locks, self.fixtures = [], [], []
        def fixtures(path, repo):
            self.fixtures.append(repo)
            if repo == 'researchanddesire/radr':
                if not radar_enrolled:
                    raise ValueError('fixture does not cover every required variant')
                return {'r8': RADAR_DEVICE}
            return devices
        def lock(path, **kwargs):
            self.locks.append(Path(path).name)
            return MagicMock()
        def esptool(port, spec, args, log, timeout=90, after='no_reset'):
            self.timeline.append(f'esptool {port} {after}')
            return self.esptool(port, spec, args, log, timeout, after)
        class Recorder:
            def __init__(rec, *args): pass
            def start(rec): pass
            def stop(rec): pass
            def event(rec, variant, name): self.timeline.append(f'event {variant}: {name}')
        class Guard:
            def __init__(guard, *args): pass
            def require(guard, quiet=None): self.timeline.append('guard')
            def close(guard): pass
        def device(variant, *args):
            self.timeline.append('test_device')
            return dict(variant=variant, status='passed')
        manifest = dict(repository=repository, product=product)
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            argv = ['run.py', '--repository', repository, '--build-sha', SHA, '--run-id', '42', '--run-attempt', '1',
                    '--bundle', str(root/'bundle'), '--fixture', str(root/'fixture.json'),
                    '--output', str(root/'output'), '--lock-directory', str(root/'locks')]
            with patch('sys.argv', argv), patch('run.validate', return_value=manifest), \
                 patch('run.load_fixture', side_effect=fixtures), patch('run.rig_lock', side_effect=lock), \
                 patch('run.find_port', side_effect=lambda d: d.get('port') or self.port(d)), \
                 patch('run.esptool', side_effect=esptool), patch('run.Recorder', Recorder), \
                 patch('run.GuardWatch', Guard), patch('run.test_device', side_effect=device):
                code = main()
            report = json.loads((root/'output'/'results.json').read_text())
        return code, report

    def test_an_ossm_pr_run_holds_the_radar_for_the_whole_run(self):
        code, report = self.run_main()
        self.assertEqual(code, 0)
        self.assertEqual(self.locks, ['ossm.lock', 'radr.lock'])
        line = self.timeline
        self.assertLess(line.index('esptool COM4 no_reset'), line.index('guard'))
        self.assertLess(line.index('guard'), line.index('test_device'))
        self.assertLess(line.index('test_device'), line.index('esptool COM6 no_reset'))
        self.assertLess(line.index('esptool COM6 no_reset'), line.index('esptool COM4 hard_reset'))
        self.assertEqual(report['radar'], dict(enrolled=True, held=True, ossm_parked=True, released=True, errors=[]))
        self.assertIn('event radr: held in its ROM loader so it cannot connect to the OSSM', line)

    def test_a_rig_without_a_radar_runs_the_ossm_and_says_so(self):
        out = io.StringIO()
        with patch('sys.stdout', out):
            code, report = self.run_main(radar_enrolled=False)
        self.assertEqual(code, 0)
        self.assertEqual(self.locks, ['ossm.lock'])
        self.assertFalse(any('COM4' in step for step in self.timeline))
        self.assertEqual(report['radar'], dict(enrolled=False))
        self.assertIn('radar: not enrolled on this rig', out.getvalue())

    def test_a_radar_that_cannot_be_held_stops_the_ossm_run_before_any_write(self):
        self.failing.add('COM4')
        code, report = self.run_main()
        self.assertEqual(code, 1)
        self.assertEqual(report['devices'][0]['variant'], 'preflight')
        self.assertIn('refusing to run the OSSM beside it', report['devices'][0]['error'])
        self.assertNotIn('guard', self.timeline)
        self.assertNotIn('test_device', self.timeline)
        self.assertFalse(report['radar']['held'])

    def test_an_ossm_pr_run_boots_only_after_the_guard_session_clears(self):
        steps = []
        guard = MagicMock()
        guard.wait_session_clear.side_effect = lambda: steps.append('wait clear')
        manifest = dict(repository='researchanddesire/OSSM', build_sha=SHA,
                        variants={'16mb': dict(image_sha256='b'*64)})
        with tempfile.TemporaryDirectory() as directory, patch('run.find_port', return_value='COM6'), \
             patch('run.probe', side_effect=lambda *a: steps.append('probe')), \
             patch('run.flash', side_effect=lambda *a: steps.append('flash')), \
             patch('run.observe', side_effect=lambda *a: steps.append('observe')):
            test_device('16mb', OSSM_DEVICE, manifest, Path(directory), Path(directory), None, guard)
            self.assertEqual(steps, ['probe', 'flash', 'wait clear', 'observe'])
            steps.clear()
            guard.wait_session_clear.side_effect = RuntimeError('RS-485 safety guard: its homing session did not clear')
            result = test_device('16mb', OSSM_DEVICE, manifest, Path(directory), Path(directory), None, guard)
        self.assertEqual(steps, ['probe', 'flash'])
        self.assertEqual(result['status'], 'failed')
        self.assertIn('did not clear', result['error'])

    def test_other_products_never_touch_the_radar(self):
        code, report = self.run_main('researchanddesire/dtt')
        self.assertEqual(code, 0)
        self.assertEqual(self.fixtures, ['researchanddesire/dtt'])
        self.assertNotIn('radr.lock', self.locks)
        self.assertNotIn('radar', report)


class FakeMonitor:
    """A monitor whose soak, and play, passed."""
    SOAK_SECONDS = 180

    def __init__(self, expected, started):
        self.expected, self.play = expected, None

    def result(self, now):
        return dict(self.expected, status='passed', heartbeats=40)


class StepReportTests(unittest.TestCase):
    """Every part of a run is a named step with its own result in the results file."""
    MANIFEST = dict(repository='researchanddesire/OSSM', product='ossm', build_sha=SHA,
                    variants={'16mb': dict(image_sha256='b'*64)})

    def recorder(self, screen=None):
        recorder = MagicMock()
        recorder.started, recorder.steps, recorder.title = None, None, ''
        recorder.controller_result.return_value = screen
        return recorder

    def device(self, recorder=None, guard=None, observe=None, probe=None):
        def passing(device, port, monitor, log, guard, play, steps):
            steps.end('boot', 'passed', 'ready 19 s after reset')
        with tempfile.TemporaryDirectory() as directory, patch('run.find_port', return_value='COM6'), \
             patch('run.probe', side_effect=probe), patch('run.flash'), patch('run.Monitor', FakeMonitor), \
             patch('run.observe', side_effect=observe or passing):
            result = test_device('16mb', OSSM_DEVICE, self.MANIFEST, Path(directory), Path(directory), recorder, guard)
            saved = json.loads(Path(directory, '16mb-result.json').read_text())
        self.assertEqual(saved['steps'], result['steps'])
        return result

    def statuses(self, result):
        return [(step['key'], step['status']) for step in result['steps']]

    def test_a_passing_run_lists_its_steps_and_shows_them_on_the_video(self):
        recorder = self.recorder()
        result = self.device(recorder)
        self.assertEqual(result['status'], 'passed')
        self.assertEqual(self.statuses(result), [('flash', 'passed'), ('boot', 'passed')])
        self.assertEqual(result['steps'][0]['pace'], 'fast')
        self.assertIsInstance(recorder.steps, RunLog)
        self.assertEqual(recorder.title, 'OSSM 16MB · aaaaaaaaaa')
        self.assertEqual(recorder.steps.snapshot()['verdict']['status'], 'passed')

    def test_the_step_that_failed_carries_the_failure(self):
        result = self.device(probe=RuntimeError('factory MAC mismatch; refusing to write'))
        self.assertEqual(self.statuses(result), [('flash', 'failed')])
        self.assertEqual(result['steps'][0]['detail'], 'factory MAC mismatch; refusing to write')
        def lost(device, port, monitor, log, guard, play, steps):
            raise EvidenceError('Wi-Fi lost before the soak')
        result = self.device(observe=lost)
        self.assertEqual(self.statuses(result), [('flash', 'passed'), ('boot', 'failed')])
        self.assertEqual(result['steps'][1]['detail'], 'Wi-Fi lost before the soak')
        self.assertEqual(result['status'], 'failed')

    def test_an_ossm_run_adds_its_memory_and_controller_rows(self):
        dark = 'nothing appeared on the controller screen in 5 photographs of 5 pages'
        result = self.device(self.recorder(('warning', dark)), MagicMock())
        self.assertEqual(result['status'], 'passed')
        self.assertEqual(self.statuses(result), [('flash', 'passed'), ('boot', 'passed'), ('memory', 'skipped'),
                                                 ('controller', 'warning')])
        self.assertEqual(result['steps'][0]['title'], 'Identity check and flash')
        self.assertEqual(result['steps'][1]['title'], 'Boot and homing')

    def test_a_rig_that_requires_the_controller_screen_fails_a_run_that_showed_nothing(self):
        dark = 'nothing appeared on the controller screen in 5 photographs of 5 pages'
        recorder = self.recorder(('failed', dark))
        result = self.device(recorder, MagicMock())
        self.assertEqual(result['status'], 'failed')
        self.assertEqual(result['error'], 'controller screen: ' + dark)
        self.assertEqual(self.statuses(result)[-1], ('controller', 'failed'))
        self.assertEqual(recorder.steps.snapshot()['verdict']['status'], 'failed')
        # A screen that showed its pages changes nothing.
        result = self.device(self.recorder(('passed', 'the screen showed its pages in 5 photographs')), MagicMock())
        self.assertEqual((result['status'], self.statuses(result)[-1]), ('passed', ('controller', 'passed')))

    def test_the_play_is_given_the_step_log_the_guard_trace_and_the_camera(self):
        recorder, guard = self.recorder(), MagicMock()
        seen = {}
        def observe(device, port, monitor, log, guard, play, steps):
            seen.update(play=play, steps=steps)
            guard.observer(dict(trace=[[time.time(), -8347 - 8192]], stops=[-156557, -8347]))
        self.device(recorder, guard, observe)
        self.assertIs(seen['play'].steps, seen['steps'])
        self.assertIs(seen['play'].look, recorder.controller)
        self.assertEqual(seen['steps'].snapshot()['rail_mm'], 180.9)
        self.assertEqual(seen['steps'].snapshot()['positions'][0][1], 10.0)

    def test_heartbeat_figures_reach_the_video_and_nothing_else_does(self):
        log = RunLog()
        record = dict(event='heartbeat', boot_id=1, uptime_ms=5000, ready=True, wifi=True, bench_wifi=True,
                      ip='192.168.1.10', internet=True, mqtt=True, ble=False, device_id='AABBCC000001', **MEMORY)
        run._note_health(log, PREFIX + json.dumps(record))
        self.assertEqual(log.values, dict(wifi=True, internet=True, mqtt=True, ble=False, **MEMORY))
        run._note_health(log, 'OSSM_HEALTH ' + json.dumps(dict(event='heartbeat', homed=True, main_menu=True,
                                                               ram_free=39000, ram_largest='big')))
        self.assertEqual(log.values['homed'], True)
        self.assertEqual((log.values['ram_free'], log.values['ram_largest']), (39000, 20000))
        before = dict(log.values)
        for line in (PREFIX + '{broken', PREFIX + json.dumps(dict(record, event='boot', ram_free=1)),
                     'wifi password=secret-value', PREFIX + '[1, 2]'):
            run._note_health(log, line)
        self.assertEqual(log.values, before)

    def test_the_memory_row_is_judged_over_every_mode(self):
        def row(low, heartbeats=27):
            play = MagicMock()
            play.budget.result.return_value = dict(low=low, heartbeats=heartbeats, floors=dict(
                ram_free=ossm_play.RAM_FREE_FLOOR, ram_largest=ossm_play.RAM_LARGEST_FLOOR,
                ram_min=ossm_play.RAM_MIN_FLOOR))
            log = RunLog()
            run._memory_check(log, play)
            return log.result()[0]
        passed = row(dict(ram_free=26240, ram_largest=18432, ram_min=None))
        self.assertEqual((passed['key'], passed['status']), ('memory', 'passed'))
        self.assertEqual(passed['detail'], 'lowest over 27 heartbeats: free 25.6 KB (floor 12 KB), '
                                           'largest block 18.0 KB (floor 8 KB)')
        failed = row(dict(ram_free=26240, ram_largest=7000, ram_min=3000))
        self.assertEqual(failed['status'], 'failed')
        self.assertIn('largest block 6.8 KB (floor 8 KB), new low-water mark 2.9 KB (floor 4 KB)', failed['detail'])
        self.assertEqual(row(dict(ram_free=None, ram_largest=None, ram_min=None), 0)['status'], 'skipped')


if __name__ == '__main__':
    unittest.main()
