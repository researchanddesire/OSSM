"""Tests of the run file helpers: summary and verdict, credential scan, index, check.

    python3 -m unittest discover -s software/scripts/emulator -p 'test_*.py'
"""
import base64
import json
import os
import sys
import tempfile
import unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import emulator  # noqa: E402
import pack  # noqa: E402
import runfile  # noqa: E402

PAGE = base64.b64encode(bytes(1024)).decode()


def packed(**over):
    """The smallest packed run: homed, on the menu, one task."""
    d = {
        "motion": {"t": [0, 250, 500], "x": [0, 0, 0], "cur": [3.9, 3.9, 3.9], "knob": [0, 0, 40]}, "frames": [[0, 0]], "uniq": [PAGE], "settings": [], "log": [],
        "events": [{"t": 1000, "msg": "homing pass 1"}, {"t": 7000, "msg": "carriage reached a hard stop"},
                   {"t": 8000, "msg": "homing pass 2"}, {"t": 12000, "msg": "carriage reached a hard stop"},
                   {"t": 12300, "msg": "menu"}],
        "health": [[5000, 50000, 44000, 40000], [10000, 48000, 42000, 39000]],
        "enc": [[0, 0], [1500, 6]], "button": [[2600, 1], [2720, 0]], "grid": [], "chapters": [["Homing", 1000]],
        "tasks": [{"name": "ossmHat", "hwm": 3300, "stack": 4088}, {"name": "loopTask", "hwm": 2000, "stack": 8192}],
        "heap": [[1000, 47000, 41000], [2000, 46000, 40500]], "heap_total": 300000, "failures": [],
        "ram": [[250, 47500], [500, 45900], [13000, 46200], [14000, 46100]], "start": 0, "end": 15000,
    }
    d.update(over)
    return d


def run_of(d=None, result=None, scenario=None, facts=None):
    d = d or packed()
    scenario = scenario or {"id": "boot-menu", "name": "Boot to the menu"}
    summary = runfile.summarize(d, facts or {"tasks_recorded": True, "boots": 1},
                                result if result is not None else {"finished": True, "outcome": "scenario finished"},
                                scenario)
    source = {"repo": "researchanddesire/OSSM", "sha": "c3226e23a083" + "0" * 28, "ref": "staging", "dirty": False}
    emulator = {"recorder": ["world", "stacks"], "icount": "shift=3,align=off,sleep=off"}
    return runfile.envelope(d, source, scenario, json.dumps(scenario), emulator, "recorded", summary)


class Summary(unittest.TestCase):
    def test_a_finished_run_without_findings_passes(self):
        s = run_of()["summary"]
        self.assertEqual(s["verdict"], "pass")
        self.assertEqual(s["homing"], "ok")
        self.assertEqual(s["endstop_contacts"], 2)
        self.assertEqual(s["ram_free_min"], 39000)          # the low-water mark, not the lowest 4 Hz sample
        self.assertEqual(s["ram_free_min_after_homing"], 46100)
        self.assertEqual(s["ram_largest_min"], 40500)       # from the heap walk
        self.assertEqual(s["ram_min_since_boot"], 39000)    # the firmware's own figure
        self.assertEqual(s["stack_peaks"]["ossmHat"], [3300, 4088])
        self.assertEqual(s["failed_allocs"], 0)

    def test_an_unfinished_run_is_incomplete_not_failed(self):
        s = run_of(result={"finished": False, "outcome": "step timed out", "phase": "menu"})["summary"]
        self.assertEqual(s["verdict"], "incomplete")
        self.assertTrue(any("did not reach its end" in n for n in s["notes"]))

    def test_a_panic_a_restart_and_a_failed_allocation_fail(self):
        self.assertEqual(run_of(result={"finished": False, "panic": True, "panic_bt": ["abort"]})["summary"]["verdict"],
                         "fail")
        self.assertEqual(run_of(facts={"tasks_recorded": True, "boots": 2})["summary"]["verdict"], "fail")
        s = run_of(packed(failures=[{"t": 9000, "task": "wifi", "size": 4096}]))["summary"]
        self.assertEqual((s["verdict"], s["failed_allocs"]), ("fail", 1))

    def test_a_crash_the_scenario_asked_for_is_no_finding(self):
        facts = {"tasks_recorded": True, "boots": 2}
        asked = run_of(facts=facts, result={"finished": True, "restarts": 1, "crashes": 1})["summary"]
        self.assertEqual((asked["verdict"], asked["restarts"]), ("pass", 1))
        unplugged = run_of(facts=facts, result={"finished": True, "restarts": 1, "power_cuts": 1})["summary"]
        self.assertEqual(unplugged["verdict"], "pass")
        facts = {"tasks_recorded": True, "boots": 3}
        twice = run_of(facts=facts, result={"finished": True, "restarts": 1, "crashes": 1})["summary"]
        self.assertEqual(twice["verdict"], "fail")

    def test_a_rod_that_moves_while_it_has_to_rest_fails(self):
        d = packed(events=[{"t": 9000, "msg": "the rod moved while it had to rest"}])
        self.assertEqual(run_of(d, result={"finished": False})["summary"]["verdict"], "fail")

    def test_a_hang_shows_the_chips_lines_and_not_the_firmwares(self):
        lines = ["rst:0x1 (POWERON_RESET),boot:0x13", "I (30) boot: first", "[  5000][I][a.cpp:1] f(): private",
                 "Guru Meditation Error: Core  1 panic'ed"] + ["RAD_X private"] * 30 + [
                 "Rebooting...", "rst:0xc (SW_CPU_RESET),boot:0x13", "I (31) boot: second", "I (9) wifi:private"]
        with tempfile.TemporaryDirectory() as folder:
            path = os.path.join(folder, "serial.log")
            with open(path, "w") as f:
                f.write("\n".join(lines))
            self.assertEqual(emulator.chip_lines(path), ["Rebooting...", lines[-3], "I (31) boot: second"])

    def test_the_log_goes_on_after_a_restart(self):
        lines = ["rst:0x1 (POWERON_RESET),boot:0x13", "[  5000][I][a.cpp:1] f(): before",
                 "rst:0xc (SW_CPU_RESET),boot:0x13", "[   700][I][a.cpp:1] f(): after",
                 'RAD_HEALTH {"uptime_ms": 5000}']
        with tempfile.TemporaryDirectory() as folder:
            path = os.path.join(folder, "serial.log")
            with open(path, "w") as f:
                f.write("\n".join(lines))
            health, rows, _, boots = pack.parse_serial(path, [20000])
        self.assertEqual(([r[0] for r in rows], health[0]["uptime_ms"], boots), ([5000, 20700], 25000, 2))

    def test_failed_homing_fails_unless_the_scenario_expects_it(self):
        d = packed(events=[{"t": 1000, "msg": "homing pass 1"}, {"t": 9000, "msg": "homing failed"}])
        self.assertEqual(run_of(d)["summary"]["verdict"], "fail")
        d = packed(events=[{"t": 1000, "msg": "homing pass 1"}, {"t": 9000, "msg": "homing failed"}])
        wants = {"id": "no-rail", "name": "No rail", "expect": {"homing": "failed"}}
        self.assertEqual(run_of(d, scenario=wants)["summary"]["verdict"], "pass")

    def test_expectations_are_checked(self):
        tight = {"id": "x", "name": "X", "expect": {"ram_free_min_at_least": 40000, "stack_peak_pct_at_most": 90}}
        s = run_of(scenario=tight)["summary"]
        self.assertEqual(s["verdict"], "fail")
        self.assertTrue(any("ram_free_min is 39000" in n for n in s["notes"]))
        loose = {"id": "x", "name": "X", "expect": {"ram_free_min_at_least": 38000, "stack_peak_pct_at_most": 90,
                                                   "ram_free_min_after_homing_at_least": 46000}}
        self.assertEqual(run_of(scenario=loose)["summary"]["verdict"], "pass")
        self.assertEqual(run_of(facts={"tasks_recorded": True, "boots": 1, "ram_low": 37000},
                                scenario=loose)["summary"]["verdict"], "fail")

    def test_without_the_task_recorder_stacks_and_failures_are_unknown(self):
        s = run_of(packed(tasks=[], heap=[]), facts={"tasks_recorded": False, "boots": 1})["summary"]
        self.assertIsNone(s["failed_allocs"])
        self.assertIsNone(s["stack_peaks"])
        self.assertEqual(s["ram_largest_min"], 42000)       # falls back to RAD_HEALTH
        self.assertEqual(s["verdict"], "pass")


class Files(unittest.TestCase):
    def setUp(self):
        self.dir = tempfile.TemporaryDirectory()
        self.addCleanup(self.dir.cleanup)
        self.platformio = os.path.join(self.dir.name, "platformio.ini")
        with open(self.platformio, "w") as f:
            f.write("[env]\nbuild_flags =\n    -D MQTT_USERNAME=\\\"bench-user\\\"\n    -D MQTT_PASSWORD=\\\"benchbench\\\"\n")
        self.needles = runfile.secret_needles(self.dir.name)

    def write(self, run, name="boot-menu.radrun.json"):
        path = os.path.join(self.dir.name, name)
        runfile.write_run(run, path)
        return path

    def test_a_good_run_file_checks_clean_plain_and_gzipped(self):
        for name in ("a.radrun.json", "a.radrun.json.gz"):
            problems, warnings, facts = runfile.check_file(self.write(run_of(), name), self.needles)
            self.assertEqual(problems, [])
            self.assertEqual(warnings, [])
            self.assertEqual(facts["secrets"], {"MQTT_USERNAME": 0, "MQTT_PASSWORD": 0})
        self.assertEqual(runfile.read_run(os.path.join(self.dir.name, "a.radrun.json.gz"))["schema"], "rad-run/1")

    def test_a_run_file_is_a_rad_run_of_the_ossm(self):
        run = run_of()
        self.assertEqual((run["schema"], run["product"], run["variant"]), ("rad-run/1", "ossm", "v2"))
        self.assertEqual(run["screen"], {"w": 128, "h": 64, "format": "mono1", "uniq": [PAGE], "frames": [[0, 0]]})
        self.assertEqual((run["frames"], run["uniq"]), ([[0, 0]], [PAGE]))        # the v0 keys stay
        self.assertEqual(run["inputs"], [[500, "knob", "speed", 40], [1500, "encoder", "encoder", 6],
                                         [2600, "button", "encoder", 1], [2720, "button", "encoder", 0]])
        self.assertEqual(run["summary"]["panics"], 0)
        self.assertEqual(run["summary"]["milestones"], ["homing pass 1", "homing pass 2", "menu"])
        self.assertEqual(runfile.variant_of({"env": "production-4mb"}), "v1")
        panicked = run_of(result={"finished": False, "panic": True})
        self.assertEqual(panicked["summary"]["panics"], 1)

    def test_another_products_run_and_a_broken_screen_are_refused(self):
        for change in ({"product": "dtt"}, {"screen": {"w": 320, "h": 240, "format": "png", "uniq": [], "frames": []}},
                       {"screen": {"w": 128, "h": 64, "format": "mono1", "uniq": [PAGE], "frames": [[0, 3]]}},
                       {"inputs": [[0, "button", 1]]}):
            run = run_of()
            run.update(change)
            self.assertTrue(runfile.check_file(self.write(run), self.needles)[0], change)

    def test_a_run_file_from_before_the_shared_format_is_still_read(self):
        old = run_of()
        old["schema"] = "ossm-run/1"
        for key in ("product", "variant", "screen", "inputs"):
            del old[key]
        for key in ("panics", "milestones"):
            del old["summary"][key]
        path = self.write(old, "boot-menu.ossmrun.json.gz")
        problems, warnings, facts = runfile.check_file(path, self.needles)
        self.assertEqual(problems, [])
        self.assertTrue(any("ossm-run/1" in w for w in warnings))
        self.assertEqual(facts["schema"], "ossm-run/1")
        self.assertIn("| Free RAM lowest (B) | 39000 | 39000 | 0 |",
                      runfile.compare_markdown(runfile.read_run(path), run_of(), "old", "new").replace(",", ""))
        index = runfile.write_index(self.dir.name)                               # and listed beside new files
        self.assertEqual([(r["id"], r["product"], r["file"]) for r in index["runs"]],
                         [("c3226e2-boot-menu", "ossm", "boot-menu.ossmrun.json.gz")])
        self.assertEqual(runfile.run_stem("boot-menu.ossmrun.json.gz"), "boot-menu")
        self.assertEqual(runfile.run_stem("boot-menu.radrun.json"), "boot-menu")

    def test_credentials_are_found_and_scrubbed(self):
        self.assertEqual(self.needles, {"MQTT_USERNAME": {"bench-user"}, "MQTT_PASSWORD": {"benchbench"}})
        run = run_of(packed(log=[[900, "I", "mqtt", "login bench-user / benchbench"]]))
        problems, _, _ = runfile.check_file(self.write(run), self.needles)
        self.assertEqual(len(problems), 2)
        self.assertFalse(any("bench-" in p for p in problems))          # counted, never shown
        clean, replaced = runfile.scrub(run, self.needles)
        self.assertEqual(replaced, 2)
        self.assertEqual(runfile.check_file(self.write(clean), self.needles)[0], [])

    def test_a_build_from_another_checkout_is_scanned_for_that_checkouts_credentials(self):
        import ossm_emu
        # the firmware that was built: a checkout of another commit, with other credentials
        other = os.path.join(self.dir.name, "firmware-source")
        os.makedirs(os.path.join(other, "software", "firmware"))
        with open(os.path.join(other, "software", "firmware", "platformio.ini"), "w") as f:
            f.write("[env]\nbuild_flags =\n    -D MQTT_USERNAME=\\\"older-user\\\"\n")
        folders = ossm_emu.firmware_dirs_of({"sha": "0" * 40, "source_dir": other})
        self.assertEqual(folders[0], os.path.join(other, "software", "firmware"))
        needles = ossm_emu.needles_of(folders + [self.dir.name])
        self.assertEqual(needles["MQTT_USERNAME"] >= {"older-user", "bench-user"}, True)
        run = run_of(packed(log=[[900, "I", "mqtt", "login older-user"]]))
        self.assertEqual(len(runfile.check_file(self.write(run), needles)[0]), 1)
        self.assertEqual(runfile.check_file(self.write(run), self.needles)[0], [])   # this checkout's alone miss it

    def test_keys_elf_data_and_bad_frames_are_refused(self):
        key = "-----BEGIN " + "PRIVATE KEY-----"
        for d in (packed(log=[[1, "I", "x", key]]), packed(uniq=["AAAA"])):
            self.assertTrue(runfile.check_file(self.write(run_of(d)), self.needles)[0])
        run = run_of()
        del run["summary"]["verdict"]
        self.assertTrue(runfile.check_file(self.write(run), self.needles)[0])

    def test_the_index_names_each_run_once(self):
        self.write(run_of(), "boot-menu.radrun.json")
        self.write(run_of(), "boot-menu.radrun.json.gz")
        other = run_of(scenario={"id": "stroke-engine", "name": "Stroke Engine"})
        self.write(other, "stroke-engine.radrun.json.gz")
        index = runfile.write_index(self.dir.name)
        self.assertEqual((index["schema"], index["product"]), ("rad-run-index/1", "ossm"))
        self.assertEqual({(r["product"], r["variant"]) for r in index["runs"]}, {("ossm", "v2")})
        self.assertEqual([r["id"] for r in index["runs"]], ["c3226e2-boot-menu", "c3226e2-stroke-engine"])
        self.assertEqual(index["first"], "c3226e2-boot-menu")
        self.assertEqual(index["runs"][0]["summary"]["verdict"], "pass")

    def test_compare_shows_the_difference(self):
        a, b = run_of(), run_of(packed(ram=[[250, 47500], [500, 45900], [13000, 45200]]))
        text = runfile.compare_markdown(a, b, "staging", "branch").replace(",", "")
        self.assertIn("staging", text)
        self.assertIn("| Free RAM lowest after homing (B) | 46100 | 45200 | -900 |", text)
        self.assertIn("| Free RAM lowest (B) | 39000 | 39000 | 0 |", text)


if __name__ == "__main__":
    unittest.main()
