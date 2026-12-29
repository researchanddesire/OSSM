"""Task-stack stress session on the Test Rig's OSSM (a manual, preemptible bench session).

Same rig rules, locks, guard, images and command line as rig_session.py; only
the scenarios differ. It asks the `staging-heapdiag` build for `heaptasks` at
every step, so the log holds the deepest stack use of every task, the ones
that have ended included (`RAD_HSTACK`), across:

  boot (first start of a new image), homing, Wi-Fi and MQTT up, the first pairing status round
  a second boot (a normal start: Bluetooth and Wi-Fi start during homing), after the
  guard's homing session has cleared
  Stroke Engine over BLE: every pattern, three speeds, depth/stroke/sensation changes
  Simple Penetration over BLE
  the streaming page, one firmware update check, the pairing page
  BLE connect/read/disconnect rounds
  `wifileave`: Wi-Fi rejoin and an MQTT reconnect

With STACK_SESSION_HAT=off in the environment the session stores `hat off`
after the first boot, restarts, stores `hat auto` again as soon as the second
boot answers, and plays a short round without the HAT. The second boot homes
again, after the guard's homing session has cleared.

    python stack_session.py --fixture ... --lock-directory ... --diag ... --restore ... --output ...

Summarise one or more logs with `python stack_session.py --table LOG...`.
"""
from __future__ import annotations

import asyncio
import os
import re
import sys
import time

import rig_session as base

HAT_OFF = os.environ.get('STACK_SESSION_HAT', 'auto') == 'off'
# (pattern, speed, sensation, seconds). Speed is a percentage of 1000 mm/s.
PLAN = ((0, 5, 50, 12), (0, 12, 50, 10), (0, 20, 50, 10), (1, 6, 60, 8), (2, 6, -60, 8), (3, 6, 40, 8),
        (4, 6, 50, 8), (5, 6, -40, 8), (6, 6, 50, 8), (0, 5, 0, 6))
SHORT_PLAN = ((0, 5, 50, 15), (3, 8, 40, 10), (0, 15, 50, 10))


def make_play(OssmPlay, plan, extras):
    from ossm_play import START_TIMEOUT_S, SPEED_KNOB_AS_LIMIT

    class StressPlay(OssmPlay):
        async def _hold(self, client, seconds, state, speed):
            started = time.monotonic()
            next_state = next_speed = 0.0
            while time.monotonic() - started < seconds:
                if self._abort.is_set():
                    raise RuntimeError('play phase stopped early')
                now = time.monotonic()
                self._sample_guard()
                if now >= next_state:
                    summary = await self._state(client)
                    if summary is None or summary['state'] != state:
                        raise RuntimeError(f"the OSSM left {state} ({summary and summary['state']})")
                    next_state = now + 2.0
                if now >= next_speed:
                    await self._command(client, f'set:speed:{speed}')
                    next_speed = now + 5.0
                await asyncio.sleep(0.5)

        async def _page(self, client, command, seconds):
            """A page that moves nothing: ask for it, note the states it shows, go back."""
            await self._command(client, command)
            deadline = time.monotonic() + seconds
            while time.monotonic() < deadline and not self._abort.is_set():
                await self._state(client)
                await asyncio.sleep(1.0)
            await self._command(client, 'go:menu')
            await self._wait_state(client, 'menu.idle', START_TIMEOUT_S)

        async def _play(self, client):
            await self._wait_state(client, 'menu.idle', START_TIMEOUT_S)
            await client.write_gatt_char(SPEED_KNOB_AS_LIMIT, b'false', response=True)
            await self._command(client, 'go:strokeEngine')
            await self._wait_state(client, 'strokeEngine.idle', START_TIMEOUT_S)
            self._sample_guard()
            for text in ('set:pattern:0', 'set:depth:60', 'set:stroke:30', 'set:sensation:50'):
                await self._command(client, text)
            self.budget.enter('playing', time.monotonic())
            self.event('play', 'Stroke Engine')
            for index, (pattern, speed, sensation, seconds) in enumerate(plan):
                for text in (f'set:pattern:{pattern}', f'set:sensation:{sensation}',
                             f'set:depth:{60 - 5 * (index % 3)}', f'set:stroke:{30 - 5 * (index % 2)}'):
                    await self._command(client, text)
                await self._hold(client, seconds, 'strokeEngine.idle', speed)
            await self._command(client, 'set:speed:0')
            await self._command(client, 'go:menu')
            await self._wait_state(client, 'menu.idle', START_TIMEOUT_S)
            if extras:
                self.event('play', 'Simple Penetration')
                await self._command(client, 'go:simplePenetration')
                await self._wait_state(client, 'simplePenetration.idle', START_TIMEOUT_S)
                for text in ('set:depth:60', 'set:stroke:30'):
                    await self._command(client, text)
                await self._hold(client, 12, 'simplePenetration.idle', 5)
                await self._hold(client, 10, 'simplePenetration.idle', 12)
                await self._command(client, 'set:speed:0')
                await self._command(client, 'go:menu')
                await self._wait_state(client, 'menu.idle', START_TIMEOUT_S)
                for command, seconds in (('go:streaming', 6), ('go:update', 30), ('go:pairing', 20)):
                    self.event('play', command)
                    await self._page(client, command, seconds)
            self.budget.enter('stopping', time.monotonic())

    return StressPlay


def tasks(session, label):
    session.mark(label)
    session.command('heaptasks', r'RAD_HTASK (end|none)')


def boot(session, HardReset, device, event, variant, label):
    HardReset(session.port, uses_usb=device['usb_vid'] == 0x303a and device['usb_pid'] == 0x1001)()
    event(variant, f'reset ({label}); homing under the guard')
    session.health, session.ossm_health = {}, {}
    session.mark(label)
    session.wait_line(r'RAD_HDIAG start', base.BOOT_TIMEOUT_S)
    deadline = time.monotonic() + 20
    while time.monotonic() < deadline:
        session.command('heaptasks', r'RAD_HTASK (end|none)')
        session.idle(1.0)
    session.wait_until(lambda: session.health.get('wifi') is True, base.NETWORK_TIMEOUT_S, 'Wi-Fi')
    tasks(session, label + '-wifi-up')
    session.wait_until(lambda: session.health.get('mqtt') is True, base.NETWORK_TIMEOUT_S, 'MQTT')
    session.idle(base.MQTT_SETTLE_S)
    tasks(session, label + '-mqtt-up')
    session.wait_until(lambda: session.ossm_health.get('homed') is True
                       and session.ossm_health.get('main_menu') is True, base.HOMED_TIMEOUT_S, 'homed main menu')
    session.idle(10)
    session.checkpoint(label + '-homed')


def play(session, device, guard, event, OssmPlay, PlayBudget, summary, plan, extras, label):
    session.mark(label)
    session.command('heapreset', r'RAD_HDIAG reset')
    budget = PlayBudget(free_floor=0, largest_floor=0, min_floor=0, min_heartbeats=0)
    session.budget = budget
    run = make_play(OssmPlay, plan, extras)(dict(device, variant=summary['variant']), guard, event, budget)
    run.start()
    next_tasks = time.monotonic() + 15
    try:
        while budget.stage not in ('recovering', 'passed') and run.error is None:
            session.step()
            if run._thread is not None and not run._thread.is_alive():
                break
            if time.monotonic() >= next_tasks:
                session.command('heaptasks', r'RAD_HTASK (end|none)')
                next_tasks = time.monotonic() + 15
    finally:
        run.close()
    summary[label] = run.result()
    session.budget = None
    event(summary['variant'], f'{label}: ' + (run.error or 'stopped and disconnected'))
    session.idle(8)
    session.command('heapmin', r'RAD_HSNAP minlargest (end|none)')
    session.checkpoint('after-' + label)


def run_scenarios(args, session, HardReset, device, address, guard, event, OssmPlay, PlayBudget, ble_cycles_fn,
                  summary):
    variant = summary['variant']
    boot(session, HardReset, device, event, variant, 'boot')
    if HAT_OFF:
        hat_restored = False
        session.command('hat off', r'RAD_HAT .*"mode":"off"')
        try:
            session.idle(5)
            guard.check()
            guard.wait_session_clear()
            boot_started = time.monotonic()
            HardReset(session.port, uses_usb=device['usb_vid'] == 0x303a and device['usb_pid'] == 0x1001)()
            event(variant, 'reset (HAT off); homing under the guard')
            session.health, session.ossm_health = {}, {}
            session.mark('boot-hat-off')
            session.wait_line(r'RAD_HDIAG start', base.BOOT_TIMEOUT_S)
        finally:
            # Stored for the next boot at once: nothing after this can leave the HAT off.
            for _ in range(3):
                try:
                    session.command('hat auto', r'RAD_HAT .*"mode":"auto"', timeout=10)
                    hat_restored = True
                    break
                except Exception:  # noqa: BLE001 - tried again, then reported
                    time.sleep(1)
            summary['hat_auto_restored'] = hat_restored
            event(variant, 'hat auto stored for the next boot' if hat_restored else 'HAT MODE NOT RESTORED')
        deadline = time.monotonic() + 15
        while time.monotonic() < deadline:
            session.command('heaptasks', r'RAD_HTASK (end|none)')
            session.idle(1.0)
        session.wait_until(lambda: session.health.get('mqtt') is True, 2 * base.NETWORK_TIMEOUT_S, 'MQTT')
        session.wait_until(lambda: session.ossm_health.get('homed') is True
                           and session.ossm_health.get('main_menu') is True, base.HOMED_TIMEOUT_S,
                           'homed main menu')
        summary['hat_off_boot_s'] = round(time.monotonic() - boot_started, 1)
        session.idle(10)
        session.checkpoint('hat-off-homed')
        play(session, device, guard, event, OssmPlay, PlayBudget, summary, SHORT_PLAN, True, 'play-hat-off')
    else:
        # The boot after flashing is the first start of a new image: Bluetooth and Wi-Fi start
        # after homing. A second boot is a normal start, where they start while the machine homes.
        if session.ossm_health.get('hat') is not True:
            # A release job that stopped early can leave `hat off` stored: this session's
            # numbers and its play are meant for a machine that sees its HAT.
            raise RuntimeError('the OSSM HAT was not detected on a `hat auto` boot; is `hat off` still stored?')
        session.idle(5)
        guard.check()
        guard.wait_session_clear()
        boot(session, HardReset, device, event, variant, 'boot-normal')
        play(session, device, guard, event, OssmPlay, PlayBudget, summary, PLAN, True, 'play')
        session.mark('ble-cycles')
        done, errors = asyncio.run(ble_cycles_fn(address, args.cycles, lambda: session.idle(0.5)))
        summary['ble_cycles'] = dict(done=done, errors=errors)
        event(variant, f'{done} of {args.cycles} Bluetooth connect/disconnect rounds')
        session.idle(5)
        tasks(session, 'after-ble-cycles')
        session.mark('wifi-rejoin')
        session.command('wifileave', r'RAD_WIFI leave')
        session.wait_until(lambda: session.health.get('mqtt') is False, 30, 'MQTT drop after wifileave')
        session.wait_until(lambda: session.health.get('mqtt') is True, 2 * base.NETWORK_TIMEOUT_S,
                           'MQTT back after wifileave')
        session.idle(base.MQTT_SETTLE_S)
        session.checkpoint('after-wifi-rejoin')
        play(session, device, guard, event, OssmPlay, PlayBudget, summary, SHORT_PLAN, False, 'play-again')
    session.mark('final')
    session.command('heaptasks', r'RAD_HTASK (end|none)')
    session.command('heapmin', r'RAD_HSNAP minlargest (end|none)')
    session.command('heapdiag', r'RAD_HDIAG status')


STACK = re.compile(r'RAD_HSTACK (live|ended) (\S+) (\d+) (\d+) (\d+)')
FAULTS = re.compile(r'RAD_HFAIL|fault reported')


def table(paths):
    """Per task: stack block, deepest use over every log, how often it ended."""
    peak, failed = {}, 0
    for path in paths:
        with open(path, encoding='utf-8', errors='replace') as log:
            for line in log:
                failed += bool(FAULTS.search(line))
                match = STACK.search(line)
                if not match:
                    continue
                kind, name, size, left, ended = match.group(1), match.group(2), *map(int, match.group(3, 4, 5))
                if not size:
                    continue
                row = peak.setdefault((name, size), dict(used=0, ended=0, live=False))
                row['used'] = max(row['used'], size - left)
                row['ended'] = max(row['ended'], ended)
                row['live'] = row['live'] or kind == 'live'
    print(f'{"task":24} {"stack":>6} {"peak":>6} {"use":>5} {"ended":>5}')
    for (name, size), row in sorted(peak.items(), key=lambda item: -item[0][1]):
        print(f'{name:24} {size:6} {row["used"]:6} {100 * row["used"] // size:4}% {row["ended"]:5}')
    print(f'failed allocations and faults in these logs: {failed}')


if __name__ == '__main__':
    if len(sys.argv) > 2 and sys.argv[1] == '--table':
        table(sys.argv[2:])
        raise SystemExit(0)
    base.run_scenarios = run_scenarios
    base.OWNER = 'manual task stack session'
    raise SystemExit(base.main())
