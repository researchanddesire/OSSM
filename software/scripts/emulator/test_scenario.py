"""The scenario engine against a fake world (no QEMU, no GDB).

Run: python -m unittest discover -s software/scripts/emulator -p 'test_*.py'
"""
import json
import os
import sys
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "gdbside"))

import scenario  # noqa: E402


class FakeRadio:
    def __init__(self, world):
        self.world = world

    def save(self, name, password):
        self.world.log.append((self.world.now, "w", ("save", name, password)))

    def switch(self, name, on):
        self.world.log.append((self.world.now, "w", ("on" if on else "off", name)))


class FakeWorld:
    def __init__(self):
        self.radio = FakeRadio(self)
        self.now = 0
        self.knob_pct = 0.0
        self.button = 0
        self.armed = False
        self.enc = 0
        self.log = []          # (t, what)
        self.ended = False
        self.outcome = None
        self.steps_total = 0
        self.crashed_at = None

    def crash(self):
        self.crashed_at = self.now
        self.log.append((self.now, "e", "crash"))

    def unplug(self):
        self.crashed_at = self.now
        self.log.append((self.now, "e", "power cut"))

    def tick(self):
        return self.now

    def emit(self, kind, t, **kw):
        self.log.append((t, kind, kw))

    def event(self, msg, **kw):
        self.log.append((self.now, "e", msg))

    def chapter(self, name):
        self.log.append((self.now, "c", name))

    def end(self, outcome):
        if not self.ended:
            self.ended, self.outcome = True, outcome

    def set_knob(self, pct):
        self.knob_pct = float(pct)

    def turn_encoder(self, delta):
        self.enc += delta
        self.log.append((self.now, "n", self.enc))

    def set_button(self, level):
        assert self.armed or not level, "button pressed while the GPIO hook is not armed"
        self.button = level
        self.log.append((self.now, "b", level))

    def arm_button(self, on):
        assert on or not self.button, "the GPIO hook goes off while the button is down"
        self.armed = bool(on)

    def menu_option(self):
        return 0

    def events(self):
        return [(t, what) for t, kind, what in self.log if kind == "e"]


def load(name):
    with open(os.path.join(HERE, "scenarios", f"{name}.scenario.json")) as f:
        return scenario.validate(json.load(f))


def play(player, world, milestones, until, tick_ms=1):
    """Advance the fake world; milestones is {time: label} or a callable(world) -> label or None."""
    while world.now <= until and not world.ended:
        label = milestones(world) if callable(milestones) else milestones.get(world.now)
        if label:
            player.milestone(world, label)
        player.step(world, world.now)
        world.now += tick_ms
    return world


class BuiltInScenarios(unittest.TestCase):
    def test_every_scenario_file_is_valid(self):
        names = [f for f in os.listdir(os.path.join(HERE, "scenarios")) if f.endswith(".scenario.json")]
        self.assertGreaterEqual(len(names), 3)
        for name in names:
            with self.subTest(name=name):
                sc = load(name[:-len(".scenario.json")])
                self.assertEqual(name, f"{sc['id']}.scenario.json")

    def test_stroke_engine_plays_the_recorded_script(self):
        w = FakeWorld()
        p = scenario.Player(load("stroke-engine"))
        marks = {1000: "homing pass 1", 7000: "homing pass 2", 11000: "menu", 14000: "stroke engine",
                 26400: "pattern controls", 30200: "play controls", 48500: "menu"}
        play(p, w, marks, 60000)
        ev = dict((what, t) for t, what in reversed(w.events()))
        # menu at 11000: one row down at +1500, press at +2600 for 120 ms
        self.assertEqual(ev["encoder: one row down"], 12500)
        self.assertEqual(ev["button pressed"], 13600)
        # stroke engine at 14000
        self.assertEqual(ev["encoder: depth up to 70 %"], 15000)
        self.assertEqual(ev["speed knob turned up"], 17500)
        self.assertEqual(ev["button double press: pattern page"], 26000)
        # the pattern page at 26400, back on the play page at 30200
        self.assertEqual(ev["encoder: next pattern"], 27600)
        self.assertEqual(ev["button pressed: back to play"], 29600)
        self.assertEqual(ev["speed knob turned further up"], 31100)
        self.assertEqual(ev["button pressed: next setting"], 37100)
        self.assertEqual(ev["encoder: setting up by 20"], 38100)
        self.assertEqual(ev["speed knob back to zero"], 44100)
        self.assertEqual(ev["button held: stop"], 47600)
        self.assertEqual(ev["back on the menu"], 48500)
        self.assertTrue(p.finished)
        self.assertEqual(w.outcome, "scenario finished")
        self.assertEqual(w.now - 1, 52500)                       # four seconds on the menu
        self.assertEqual(w.enc, 6 + 30 * 4 + 6 + 20 * 2)
        presses = [(t, v) for t, kind, v in w.log if kind == "b"]
        self.assertEqual(presses, [(13600, 1), (13720, 0), (26000, 1), (26100, 0), (26250, 1), (26350, 0),
                                   (29600, 1), (29720, 0), (37100, 1), (37220, 0), (47600, 1), (48900, 0)])
        self.assertNotIn(scenario.RETRY_LABEL, ev)
        self.assertEqual(w.knob_pct, 0.0)
        self.assertFalse(w.armed)
        chapters = [name for _, kind, name in w.log if kind == "c"]
        self.assertEqual(chapters, ["Homing", "Menu", "Stroking", "Pattern", "Faster", "Setting", "Stop", "Menu"])

    def test_a_double_press_that_was_not_taken_is_repeated_as_a_double_press(self):
        w = FakeWorld()
        p = scenario.Player(load("stroke-engine"))
        # The pattern page opens only after the second attempt (decided 2.5 s after the first, pressed 200 ms later).
        marks = {1000: "homing pass 1", 7000: "homing pass 2", 11000: "menu", 14000: "stroke engine",
                 29200: "pattern controls", 33000: "play controls", 51300: "menu"}
        play(p, w, marks, 60000)
        presses = [(t, v) for t, kind, v in w.log if kind == "b"]
        self.assertEqual(presses[2:10], [(26000, 1), (26100, 0), (26250, 1), (26350, 0),
                                         (28700, 1), (28800, 0), (28950, 1), (29050, 0)])
        ev = dict((what, t) for t, what in reversed(w.events()))
        self.assertEqual(ev[scenario.RETRY_LABEL], 28700)
        self.assertEqual(ev["encoder: next pattern"], 30400)     # the rest follows the page, not the clock
        self.assertTrue(p.finished)

    def test_a_page_that_never_opens_ends_the_run_unfinished(self):
        w = FakeWorld()
        p = scenario.Player(load("stroke-engine"))
        marks = {1000: "homing pass 1", 7000: "homing pass 2", 11000: "menu", 14000: "stroke engine"}
        play(p, w, marks, 90000)
        self.assertFalse(p.finished)
        self.assertEqual(w.outcome, "gave up")
        self.assertFalse(w.armed)

    def test_knob_ramps_in_half_percent_steps_to_the_recorded_levels(self):
        w = FakeWorld()
        p = scenario.Player(load("stroke-engine"))
        marks = {1000: "homing pass 1", 7000: "homing pass 2", 11000: "menu", 14000: "stroke engine",
                 26400: "pattern controls", 30200: "play controls"}
        seen = {}

        def milestones(world):
            seen[world.now] = world.knob_pct
            return marks.get(world.now)

        play(p, w, milestones, 47000)
        self.assertEqual(seen[17500], 0.0)
        self.assertAlmostEqual(seen[18500 + 1], 20.0, delta=0.5)   # half way up to 40 %
        self.assertAlmostEqual(seen[25000], 40.0, delta=0.5)
        self.assertAlmostEqual(seen[35000], 70.0, delta=0.5)
        self.assertEqual(seen[46500], 0.0)

    def test_simple_penetration_ends_33_seconds_into_play(self):
        w = FakeWorld()
        p = scenario.Player(load("simple-penetration"))
        marks = {1000: "homing pass 1", 7000: "homing pass 2", 11000: "menu", 15000: "simple penetration"}
        play(p, w, marks, 60000)
        self.assertTrue(p.finished)
        self.assertEqual(w.now - 1, 48000)
        self.assertEqual(w.enc, 6 - 6 + 30 * 4 - 30 * 2)
        ev = dict((what, t) for t, what in reversed(w.events()))
        self.assertEqual(ev["button pressed"], 14600)
        self.assertEqual(ev["encoder: stroke down to 30 %"], 36000)

    def test_wifi_setup_saves_a_network_and_switches_its_router_off_and_on(self):
        p = scenario.Player(load("wifi-setup"))
        w = play(p, FakeWorld(), {1200: "homing pass 1", 7700: "homing pass 2", 11600: "menu",
                                  15600: "setup page", 25000: "network joined", 26000: "menu",
                                  45000: "network joined"}, until=60000)
        self.assertEqual([(t, what) for t, kind, what in w.log if kind == "w"],
                         [(20600, ("save", "Home", "correct horse")), (31000, ("off", "Home")),
                          (37000, ("on", "Home"))])
        self.assertTrue(p.finished)

    def test_a_click_that_is_not_taken_is_repeated_then_given_up(self):
        w = FakeWorld()
        p = scenario.Player(load("stroke-engine"))
        marks = {1000: "homing pass 1", 7000: "homing pass 2", 11000: "menu"}
        play(p, w, marks, 60000)
        again = [t for t, what in w.events() if what == scenario.RETRY_LABEL]
        # first click at 13600; a retry is decided every 2.5 s and pressed 200 ms later
        self.assertEqual(again, [16300, 18800, 21300, 23800])
        self.assertEqual(w.outcome, "gave up")
        self.assertFalse(p.finished)

    def test_a_retried_click_that_works_carries_on(self):
        w = FakeWorld()
        p = scenario.Player(load("stroke-engine"))
        marks = {1000: "homing pass 1", 7000: "homing pass 2", 11000: "menu", 16800: "stroke engine",
                 29200: "pattern controls", 33000: "play controls", 52000: "menu"}
        play(p, w, marks, 70000)
        self.assertTrue(p.finished)
        self.assertEqual(len([1 for _, what in w.events() if what == scenario.RETRY_LABEL]), 1)

    def test_the_menu_before_homing_ends_does_not_start_the_script(self):
        w = FakeWorld()
        p = scenario.Player(load("boot-menu"))
        marks = {500: "menu", 1000: "homing pass 1", 7000: "homing pass 2", 11000: "menu"}
        play(p, w, marks, 30000)
        self.assertEqual([t for t, what in w.events() if what == "encoder: one row down"], [12500])
        self.assertEqual(w.now - 1, 16000)

    def crash_run(self, pulse_at=None, until=90000, name="crash-mid-stroke"):
        """The crash or the power cut; the rod gets a step pulse `pulse_at` ms after the page opened."""
        w, p = FakeWorld(), scenario.Player(load(name))
        page_at, homed = [], []

        def firmware(world):
            t = world.now
            if world.crashed_at is None:
                if world.button and not page_at and t > 14000:
                    return None if any(e == "stroke engine" for _, e in world.events()) else "stroke engine"
                return {1000: "homing pass 1", 7000: "homing pass 2", 12000: "menu"}.get(t)
            if t == world.crashed_at + 3000:
                page_at.append(t)
                return "restarted page"
            if page_at and pulse_at is not None and t == page_at[0] + pulse_at:
                world.steps_total += 1
            if page_at and world.button and not homed:
                homed.append(t)
                return "homing pass 1"
            if homed:
                return {homed[0] + 6000: "homing pass 2", homed[0] + 11000: "menu"}.get(t)
            return None

        return play(p, w, firmware, until), p

    def test_after_a_crash_the_run_goes_on_and_the_press_homes(self):
        for name, cut in (("crash-mid-stroke", "crash"), ("power-cut-mid-stroke", "power cut")):
            w, p = self.crash_run(name=name)
            self.assertEqual((w.outcome, p.finished), ("scenario finished", True))
            seen = [e for _, e in w.events()]
            self.assertEqual(seen.count(cut), 1)
            self.assertLess(seen.index("the rod rested as long as it had to"), seen.index("button pressed: home"))

    def test_one_step_pulse_while_the_rod_has_to_rest_ends_the_run(self):
        w, p = self.crash_run(pulse_at=5000)
        self.assertEqual((w.outcome, p.finished), ("the rod moved", False))
        self.assertIn("the rod moved while it had to rest", [e for _, e in w.events()])

    def test_failed_homing_ends_the_run(self):
        w = FakeWorld()
        p = scenario.Player(load("boot-menu"))
        play(p, w, {1000: "homing pass 1", 41000: "homing failed"}, 60000)
        self.assertEqual(w.outcome, "homing failed")
        self.assertLess(w.now, 44000)

    def test_a_play_step_that_never_returns_to_the_menu_gives_up(self):
        w = FakeWorld()
        p = scenario.Player(load("stroke-engine"))
        marks = {1000: "homing pass 1", 7000: "homing pass 2", 11000: "menu", 14000: "stroke engine",
                 26400: "pattern controls", 30200: "play controls"}
        play(p, w, marks, 90000)
        self.assertEqual(w.outcome, "gave up")
        self.assertIn((75201, "gave up waiting for menu"), w.events())


class Validation(unittest.TestCase):
    HOME = {"Home": "secret"}

    def base(self, **kw):
        sc = {"schema": "rad-scenario/1", "id": "x", "name": "X", "steps": []}
        sc.update(kw)
        return sc

    def test_the_shared_schema_and_the_older_ossm_name_are_both_played(self):
        for schema in ("rad-scenario/1", "ossm-scenario/1"):
            scenario.validate(self.base(schema=schema, steps=[{"after": "menu", "do": [{"at": 0, "end": True}]}]))

    def test_rejects_what_the_engine_would_not_play(self):
        bad = [
            self.base(schema="ossm-scenario/2"),
            self.base(schema="rad-scenario/2"),
            self.base(id="has space"),
            self.base(steps=[{"after": "no such milestone"}]),
            self.base(steps=[{"after": "menu", "do": [{"encoder": 6}]}]),
            self.base(steps=[{"after": "menu", "do": [{"at": 0, "typo": 1}]}]),
            self.base(steps=[{"after": "menu", "do": [{"at": 0, "knob_ramp": {"to": 40}}]}]),
            self.base(steps=[{"after": "menu", "do": [{"at": 0, "retry_until": "menu"}]}]),
            self.base(limits={"firmware_ms": 0}),
            self.base(boot={"primed": False, "stored_drawing": True}),
            self.base(machine={"stop_percent": 0}),
            self.base(machine={"stop_percent": "weak"}),
            self.base(machine={"stops": 4}),
            self.base(steps=[{"after": "network joined"}]),
            self.base(steps=[{"after": "menu", "do": [{"at": 0, "save": ["Home", "secret"]}]}]),
            self.base(routers=["Home"]),
            self.base(routers={"Home": None}),
            self.base(routers=self.HOME, steps=[{"after": "menu", "do": [{"at": 0, "save": "Home"}]}]),
            self.base(routers=self.HOME, steps=[{"after": "menu", "do": [{"at": 0, "router": ["Hotel", "off"]}]}]),
            self.base(routers=self.HOME, steps=[{"after": "menu", "do": [{"at": 0, "router": ["Home", False]}]}]),
        ]
        for sc in bad:
            with self.subTest(sc=sc):
                with self.assertRaises(scenario.ScenarioError):
                    scenario.validate(sc)

    def test_a_network_that_no_router_has_may_be_saved(self):
        scenario.validate(self.base(routers=self.HOME, steps=[
            {"after": "menu", "do": [{"at": 0, "save": ["Hotel", ""]}, {"at": 1, "router": ["Home", "off"]}]},
            {"after": "network joined"}, {"after": "network stored"}]))

    def test_a_scenario_may_add_its_own_milestone(self):
        sc = self.base(milestones=[{"symbol": "pages::drawError", "label": "error page"}],
                       steps=[{"after": "error page", "do": [{"at": 0, "end": True}]}])
        p = scenario.Player(scenario.validate(sc))
        self.assertIn(("pages::drawError", "error page"), p.milestones)


class QuickPresses(unittest.TestCase):
    def test_a_press_soon_after_another_is_heard(self):
        # The hook of the first press goes off 600 ms after its release: before, during or after the second.
        for second in (1300, 1650, 1719, 1721, 1800, 1869, 1871):
            with self.subTest(second=second):
                w = FakeWorld()
                p = scenario.Player(scenario.validate(
                    dict(schema="rad-scenario/1", id="quick", name="Quick",
                         steps=[{"after": "menu", "do": [{"at": 1000, "press": 120}, {"at": second, "press": 120},
                                                         {"at": 4000, "end": True}]}])))
                play(p, w, {0: "menu"}, 5000)
                self.assertEqual([(t, v) for t, kind, v in w.log if kind == "b"],
                                 [(1000, 1), (1120, 0), (second, 1), (second + 120, 0)])
                self.assertFalse(w.armed)


class LiveInput(unittest.TestCase):
    def test_inputs_reach_the_world(self):
        w = FakeWorld()
        p = scenario.Player()
        self.assertIsNone(p.live_input(w, 0, {"type": "input", "knob": 55}))
        self.assertEqual(w.knob_pct, 55.0)
        self.assertIsNone(p.live_input(w, 0, {"type": "input", "encoder": -6}))
        self.assertEqual(w.enc, -6)
        self.assertIsNone(p.live_input(w, 0, {"type": "input", "button": "press"}))
        play(p, w, {}, 1000)
        self.assertEqual([(t, v) for t, kind, v in w.log if kind == "b"], [(20, 1), (140, 0)])
        self.assertFalse(w.armed)
        self.assertIsNone(p.live_input(w, w.now, {"type": "input", "button": "down"}))
        self.assertEqual(w.button, 1)
        self.assertIsNone(p.live_input(w, w.now, {"type": "input", "button": "up"}))
        self.assertEqual(w.button, 0)

    def test_bad_input_is_refused_not_applied(self):
        w = FakeWorld()
        p = scenario.Player()
        self.assertIsNotNone(p.live_input(w, 0, {"type": "input", "encoder": 5000}))
        self.assertIsNotNone(p.live_input(w, 0, {"type": "input", "button": "smash"}))
        self.assertIsNotNone(p.live_input(w, 0, {"type": "input", "knob": "fast"}))
        self.assertEqual((w.enc, w.button, w.knob_pct), (0, 0, 0.0))


if __name__ == "__main__":
    unittest.main()
