"""run_all.py (ADR-025): the one-command campaign, against a fake ROS stack and fake child processes."""
import csv
import json
import os
import sys
import tempfile
import types
import unittest

import support  # noqa: F401  (puts scripts/ on sys.path)
import ab_matrix
import ab_run
import run_all
from support import SCRIPTS

REPO = os.path.normpath(os.path.join(SCRIPTS, "..", "..", ".."))


class FakeProc:
    def __init__(self, pid):
        self.pid = pid


class FakeRunner:
    """A ROS stack that is up as soon as it is launched; Unity connects after `connect_after` seconds."""

    def __init__(self, connect_after=0.0, master_up_before=False):
        self.t = 0.0
        self.connect_after = connect_after
        self.launched_at = None
        self.master_before = master_up_before
        self.popens, self.killed, self.alive = [], [], set()

    def clock(self):
        return self.t

    def sleep(self, s):
        self.t += s

    def popen(self, cmd, **kw):
        self.popens.append(list(cmd))
        self.launched_at = self.t
        p = FakeProc(100 + len(self.popens))
        self.alive.add(p.pid)
        return p

    def is_ros_master_up(self):
        return self.master_before or bool(self.alive)

    def get_ros_nodes(self):
        return ["/unity_endpoint", "/rosout"] if self.connected() else ["/rosout"]

    def get_system_state(self):
        return {"/clock": ["/unity_endpoint"]} if self.connected() else {}

    def connected(self):
        return self.launched_at is not None and self.t - self.launched_at >= self.connect_after and bool(self.alive)

    def is_pid_alive(self, pid):
        return pid in self.alive

    def kill_pg(self, pid, sig):
        self.killed.append((pid, sig))
        self.alive.discard(pid)


def args(*extra):
    a = run_all.parse_args(["--no-keep-awake", "--play-wait-s", "120"] + list(extra))
    return a


class FakeCalls:
    """Child commands: returns a code per script name (and per --box for the second probe)."""

    def __init__(self, **codes):
        self.codes = codes
        self.cmds = []

    def __call__(self, cmd, log_path=None):
        self.cmds.append(list(cmd))
        script = os.path.basename(cmd[2]) if len(cmd) > 2 else cmd[0]
        key = script.replace(".py", "") + ("_box" if "--box" in cmd else "")
        return self.codes.get(key, 0)

    def scripts(self):
        return [os.path.basename(c[2]) + (" --box" if "--box" in c else "") for c in self.cmds]


def campaign(tmp, runner, calls, *extra, resumed=False):
    c = run_all.Campaign(args(*extra), os.path.join(tmp, "c1"), resumed, runner=runner, call=calls, clock=runner.clock)
    return c


def log_text(c):
    with open(c.path("campaign.log"), "r", encoding="utf-8") as f:
        return f.read()


class PureHelpersTest(unittest.TestCase):
    def test_old_csvs_are_archived_and_current_ones_kept(self):
        with tempfile.TemporaryDirectory() as tmp:
            old = os.path.join(tmp, "old_runs.csv")
            new = os.path.join(tmp, "new_runs.csv")
            with open(old, "w", newline="") as f:
                csv.writer(f).writerow(["run_id", "planner"])
            with open(new, "w", newline="") as f:
                csv.writer(f).writerow(ab_run.CSV_COLUMNS)
            os.makedirs(os.path.join(tmp, "20261026_214123"))
            with open(os.path.join(tmp, "notes.txt"), "w") as f:
                f.write("x")
            moved = run_all.archive_stale_csvs([tmp, os.path.join(tmp, "missing")], ab_run.CSV_COLUMNS, "T")
            self.assertEqual(moved, [os.path.join(tmp, "_archive", "T", "old_runs.csv")])
            self.assertTrue(os.path.exists(moved[0]))
            self.assertTrue(os.path.exists(new))
            self.assertTrue(os.path.isdir(os.path.join(tmp, "20261026_214123")))   # sessions stay
            self.assertTrue(os.path.exists(os.path.join(tmp, "notes.txt")))

    def test_the_keep_awake_helper_changes_no_setting_and_ends_by_itself(self):
        s = run_all.keep_awake_script(r"\\wsl$\Ubuntu-20.04\home\x\it's.hb", 12)
        self.assertIn("SetThreadExecutionState", s)
        self.assertIn("2147483651", s)          # ES_CONTINUOUS | ES_SYSTEM_REQUIRED | ES_DISPLAY_REQUIRED
        self.assertIn("2147483648", s)          # cleared at the end
        self.assertIn("-gt 300", s)             # stale heartbeat: the helper exits
        self.assertIn("it''s.hb", s)           # quoted for PowerShell
        self.assertIn("AddHours(12.0)", s)
        self.assertNotIn("powercfg", s.lower())

    def test_keep_awake_starts_the_helper_and_stops_by_removing_the_heartbeat(self):
        with tempfile.TemporaryDirectory() as tmp:
            started = []
            ka = run_all.KeepAwake(tmp, types.SimpleNamespace(log=lambda m: None),
                                   popen=lambda cmd, **kw: started.append(cmd) or FakeProc(1),
                                   shell=lambda cmd: (0, r"\\wsl$\x\keepawake.heartbeat"))
            self.assertTrue(ka.start())
            self.assertEqual(started[0][0], "powershell.exe")
            self.assertTrue(os.path.exists(ka.hb))
            ka.stop()
            self.assertFalse(os.path.exists(ka.hb))

    def test_keep_awake_without_powershell_says_so_and_goes_on(self):
        with tempfile.TemporaryDirectory() as tmp:
            msgs = []

            def boom(cmd, **kw):
                raise OSError("no interop")
            ka = run_all.KeepAwake(tmp, types.SimpleNamespace(log=msgs.append), popen=boom, shell=lambda cmd: (0, "C:\\x"))
            self.assertFalse(ka.start())
            self.assertIn("may sleep", msgs[0])

    def test_the_latest_unfinished_campaign_is_resumed(self):
        with tempfile.TemporaryDirectory() as tmp:
            now = lambda: __import__("datetime").datetime(2026, 11, 10, 20, 0, 0)
            d, resumed = run_all.resolve_campaign_dir(tmp, None, False, now)
            self.assertEqual((d, resumed), (os.path.join(tmp, "20261110_200000"), False))
            os.makedirs(d)
            with open(os.path.join(tmp, "latest_campaign.txt"), "w") as f:
                f.write(d + "\n")
            self.assertEqual(run_all.resolve_campaign_dir(tmp, None, False, now), (d, True))
            self.assertFalse(run_all.resolve_campaign_dir(tmp, None, True, now)[1])     # --new
            st = run_all.State(os.path.join(d, "campaign_state.json"))
            st.data["finished"] = True
            st.save()
            self.assertFalse(run_all.resolve_campaign_dir(tmp, None, False, now)[1])    # finished: a new one
            self.assertEqual(run_all.resolve_campaign_dir(tmp, "/x/y", False, now), ("/x/y", True))

    def test_defaults_are_all_ten_scenarios_and_core_is_the_core_tier(self):
        self.assertEqual(run_all.parse_args([]).scenario_list, ab_matrix.ALL_SCENARIOS)
        self.assertEqual(len(ab_matrix.ALL_SCENARIOS), 10)
        self.assertEqual(run_all.parse_args(["--core"]).scenario_list, ab_matrix.DEFAULT_SCENARIOS)
        self.assertEqual(run_all.parse_args(["--scenarios", "S-04, S-06"]).scenario_list, ["S-04", "S-06"])
        self.assertEqual(run_all.parse_args([]).repeats, 20)

    def test_the_estimate_is_hours_and_grows_with_the_matrix(self):
        full = run_all.estimate_hours(10, 20)
        self.assertGreater(full, 6.0)
        self.assertLess(full, 8.0)
        self.assertLess(run_all.estimate_hours(6, 20), full)
        self.assertGreater(run_all.estimate_hours(10, 20, box_arms=True), full)


class CampaignTest(unittest.TestCase):
    def test_the_happy_path_runs_every_stage_in_order_and_finishes(self):
        with tempfile.TemporaryDirectory() as tmp:
            r, calls = FakeRunner(connect_after=10.0), FakeCalls()
            c = campaign(tmp, r, calls)
            self.assertEqual(c.run(), run_all.EXIT_OK)
            self.assertEqual(r.popens[0][:3], ["roslaunch", "warehouse_bringup", "bringup.launch"])
            self.assertIn("nav:=false", r.popens[0])
            self.assertTrue(r.killed)   # the live-check stack is stopped by process group
            names = calls.scripts()
            self.assertEqual(names[:4], ["fingerprint_probe.py", "fingerprint_probe.py --box", "layout_check.py", "ab_matrix.py"])
            m = calls.cmds[3]
            self.assertEqual(m[m.index("--dir") + 1], c.path("matrix"))
            self.assertIn("--held-awake", m)
            self.assertEqual(m[m.index("--layout-report") + 1], c.path("live_check", "layout_report.json"))
            self.assertEqual(m[m.index("--scenarios") + 1], ",".join(ab_matrix.ALL_SCENARIOS))
            self.assertEqual(m[m.index("--repeats") + 1], "20")
            self.assertNotIn("--box-arms", m)
            st = json.load(open(c.path("campaign_state.json")))
            self.assertTrue(st["finished"])
            for stage in ("archive", "live_check", "matrix"):
                self.assertEqual(st["stages"][stage]["status"], "done", stage)
            self.assertNotIn("ACTION", log_text(c))

    def test_a_running_ros_stack_is_one_action_line_and_nothing_is_started(self):
        with tempfile.TemporaryDirectory() as tmp:
            r, calls = FakeRunner(master_up_before=True), FakeCalls()
            c = campaign(tmp, r, calls)
            self.assertEqual(c.run(), run_all.EXIT_ACTION)
            self.assertEqual(r.popens, [])
            self.assertEqual(calls.cmds, [])
            self.assertEqual(log_text(c).count(">>> ACTION:"), 1)
            self.assertIn("Clean Stop All ROS", log_text(c))

    def test_unity_not_in_play_gives_one_hint_then_one_action_and_the_stack_is_stopped(self):
        with tempfile.TemporaryDirectory() as tmp:
            r, calls = FakeRunner(connect_after=1e9), FakeCalls()
            c = campaign(tmp, r, calls)
            self.assertEqual(c.run(), run_all.EXIT_ACTION)
            text = log_text(c)
            self.assertEqual(text.count("press Play in Unity"), 2)   # the hint while waiting, and the final action
            self.assertTrue(r.killed)
            self.assertEqual(calls.cmds, [])

    def test_unity_that_connects_late_is_waited_for(self):
        with tempfile.TemporaryDirectory() as tmp:
            r, calls = FakeRunner(connect_after=100.0), FakeCalls()
            c = campaign(tmp, r, calls)
            self.assertEqual(c.run(), run_all.EXIT_OK)
            self.assertIn("press Play in Unity", log_text(c))   # the hint, once

    def test_no_answer_to_the_seeded_reset_stops_with_one_action(self):
        with tempfile.TemporaryDirectory() as tmp:
            r, calls = FakeRunner(), FakeCalls(fingerprint_probe=1)
            c = campaign(tmp, r, calls)
            self.assertEqual(c.run(), run_all.EXIT_ACTION)
            self.assertIn("did not answer the seeded reset", log_text(c))
            self.assertNotIn("ab_matrix.py", calls.scripts())

    def test_old_csharp_without_box_on_is_a_warning_and_the_box_arms_are_skipped(self):
        with tempfile.TemporaryDirectory() as tmp:
            r, calls = FakeRunner(), FakeCalls(fingerprint_probe_box=1)
            c = campaign(tmp, r, calls, "--box-arms")
            self.assertEqual(c.run(), run_all.EXIT_OK)
            st = json.load(open(c.path("campaign_state.json")))
            self.assertFalse(st["stages"]["live_check"]["box_on_supported"])
            self.assertEqual(st["stages"]["box_arms"]["status"], "skipped")
            self.assertEqual(calls.scripts().count("ab_matrix.py"), 1)

    def test_the_box_arms_run_as_a_second_matrix_when_asked(self):
        with tempfile.TemporaryDirectory() as tmp:
            r, calls = FakeRunner(), FakeCalls()
            c = campaign(tmp, r, calls, "--box-arms")
            self.assertEqual(c.run(), run_all.EXIT_OK)
            mats = [cmd for cmd in calls.cmds if cmd[2].endswith("ab_matrix.py")]
            self.assertEqual(len(mats), 2)
            self.assertIn("--box-arms", mats[1])
            self.assertEqual(mats[1][mats[1].index("--dir") + 1], c.path("matrix_box_arms"))

    def test_a_failed_live_layout_check_is_a_warning_not_a_stop(self):
        with tempfile.TemporaryDirectory() as tmp:
            r, calls = FakeRunner(), FakeCalls(layout_check=1)
            c = campaign(tmp, r, calls)
            self.assertEqual(c.run(), run_all.EXIT_OK)
            self.assertIn("layout check on the live /map found problems", log_text(c))

    def test_a_matrix_that_lost_unity_stops_and_the_next_run_resumes_without_redoing_the_live_check(self):
        with tempfile.TemporaryDirectory() as tmp:
            r, calls = FakeRunner(), FakeCalls(ab_matrix=1)
            c = campaign(tmp, r, calls)
            os.makedirs(c.path("matrix"))
            with open(c.path("matrix", "matrix_state.json"), "w") as f:
                json.dump({"aborted": "the ROS stack failed to start twice in a row: is Unity in Play mode?"}, f)
            self.assertEqual(c.run(), run_all.EXIT_ACTION)
            self.assertIn("Unity stopped answering", log_text(c))
            r2, calls2 = FakeRunner(), FakeCalls()
            c2 = campaign(tmp, r2, calls2, resumed=True)
            self.assertEqual(c2.run(), run_all.EXIT_OK)
            self.assertEqual(calls2.scripts()[0], "ab_matrix.py")      # archive and live check were done
            self.assertEqual(r2.popens, [])

    def test_an_interrupt_ends_with_the_resume_hint(self):
        with tempfile.TemporaryDirectory() as tmp:
            r = FakeRunner()
            holder = {}

            def calls(cmd, log_path=None):
                if cmd[2].endswith("ab_matrix.py"):
                    holder["c"].interrupted = True
                    return 130
                return 0
            c = campaign(tmp, r, calls)
            holder["c"] = c
            self.assertEqual(c.run(), run_all.EXIT_INTERRUPTED)
            self.assertIn("Run run_all.bat again to resume", log_text(c))
            self.assertFalse(json.load(open(c.path("campaign_state.json")))["finished"])

    def test_dry_and_strict_reach_the_matrix(self):
        with tempfile.TemporaryDirectory() as tmp:
            r, calls = FakeRunner(), FakeCalls()
            c = campaign(tmp, r, calls, "--dry", "--strict", "--core")
            c.run()
            m = [cmd for cmd in calls.cmds if cmd[2].endswith("ab_matrix.py")][0]
            self.assertIn("--dry", m)
            self.assertIn("--strict", m)
            self.assertEqual(m[m.index("--scenarios") + 1], ",".join(ab_matrix.DEFAULT_SCENARIOS))


    def test_the_interaction_reaches_the_matrix_only_when_it_is_not_the_rules(self):
        for extra, want in (((), None), (("--interaction", "manoeuvre"), "manoeuvre")):
            with tempfile.TemporaryDirectory() as tmp:
                r, calls = FakeRunner(), FakeCalls()
                c = campaign(tmp, r, calls, "--core", *extra)
                c.run()
                m = [cmd for cmd in calls.cmds if cmd[2].endswith("ab_matrix.py")][0]
                if want is None:
                    self.assertNotIn("--interaction", m)
                else:
                    self.assertEqual(m[m.index("--interaction") + 1], want)
                saved = json.load(open(c.path("campaign_state.json")))["settings"]
                self.assertEqual(saved["interaction"], want or "rules")


class MatrixHooksTest(unittest.TestCase):
    def test_ancestor_pids_contain_this_process_and_its_parent(self):
        pids = ab_matrix.ancestor_pids()
        self.assertIn(os.getpid(), pids)
        self.assertIn(os.getppid(), pids)

    def test_dir_and_held_awake_are_options(self):
        a = ab_matrix.parse_args(["--dir", "/tmp/x", "--held-awake"])
        self.assertEqual((a.dir, a.held_awake), ("/tmp/x", True))
        a = ab_matrix.parse_args([])
        self.assertEqual((a.dir, a.held_awake), (None, False))


class LauncherTest(unittest.TestCase):
    def test_run_all_bat_starts_run_all_and_kills_nothing(self):
        with open(os.path.join(REPO, "run_all.bat"), "r", encoding="utf-8") as f:
            bat = f.read().lower()
        commands = " ".join(l for l in bat.splitlines() if not l.strip().startswith(("echo", "rem", "title")))
        self.assertIn("run_all.py", commands)
        self.assertIn("%*", commands)
        self.assertIn("ubuntu-20.04", commands)
        for word in ("killall", "pkill", "taskkill", "stop_ros", "start_ros", "powercfg"):
            self.assertNotIn(word, commands)

    def test_run_all_kills_nothing_by_name_and_changes_no_power_setting(self):
        import ast
        with open(os.path.join(SCRIPTS, "run_all.py"), "r", encoding="utf-8") as f:
            tree = ast.parse(f.read())
        for node in ast.walk(tree):
            if isinstance(node, ast.Constant) and isinstance(node.value, str):
                self.assertNotIn(node.value.strip(), ("killall", "pkill", "taskkill"))
                self.assertNotIn("powercfg /change", node.value.lower())
                self.assertNotIn("powercfg -change", node.value.lower())


if __name__ == "__main__":
    unittest.main()
