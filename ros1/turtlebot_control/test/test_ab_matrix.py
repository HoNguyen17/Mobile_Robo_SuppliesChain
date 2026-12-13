"""ab_matrix.py: cell order, top-ups, timeouts, resume, preflight, report (ADR-020). Pure Python, no ROS, no Unity."""
import ast
import contextlib
import csv
import io
import json
import os
import signal
import sys
import tempfile
import types
import unittest
from typing import Any, Callable, Dict, List, Optional

TEST_DIR = os.path.dirname(os.path.abspath(__file__))
if TEST_DIR not in sys.path:
    sys.path.insert(0, TEST_DIR)

import support  # noqa: F401,E402 (adds scripts/ to sys.path)
import ab_matrix  # noqa: E402
import ab_run  # noqa: E402

SCRIPTS = os.path.normpath(os.path.join(TEST_DIR, "..", "scripts"))
REPO = os.path.normpath(os.path.join(TEST_DIR, "..", "..", ".."))


def row(run_index, outcome="succeeded", reason="", **kw):
    r = {c: "" for c in ab_run.CSV_COLUMNS}
    r.update({"run_index": run_index, "outcome": outcome, "invalid_reason": reason, "seed": 1000 + run_index,
              "collisions": 0, "collisions_npc": 0, "npc_min_gap_m": 0.5, "sim_time_to_goal_s": 40.0, "early_replans": 2})
    r.update(kw)
    return r


class FakeProc:
    def __init__(self, pid: int, code: Optional[int]) -> None:
        self.pid = pid
        self._code = code

    def poll(self) -> Optional[int]:
        return self._code


class FakeRunner:
    """Stands in for ab_batch.Runner. `behavior(cell_info) -> rows | None` decides what an ab_batch attempt writes;
    None = the attempt hangs until it is killed."""

    def __init__(self, behavior: Callable[[Dict[str, Any]], Any]) -> None:
        self.behavior = behavior
        self.now = 1000.0
        self.calls = []  # type: List[Dict[str, Any]]
        self.killed = []  # type: List[Any]
        self.alive = set()
        self.master_up = False
        self.reports = []  # type: List[List[str]]
        self.next_pid = 5000
        self.procs = {}  # type: Dict[int, FakeProc]
        self.on_popen = None  # type: Optional[Callable[[Dict[str, Any]], None]]

    def clock(self) -> float:
        return self.now

    def sleep(self, seconds: float) -> None:
        self.now += seconds

    def is_ros_master_up(self) -> bool:
        return self.master_up

    def is_pid_alive(self, pid: int) -> bool:
        return pid in self.alive

    def kill_pg(self, pid: int, sig: int) -> None:
        self.killed.append((pid, sig))
        self.alive.discard(pid)
        self.procs[pid]._code = 130

    def git_commit_hash(self, timeout: float = 0.0) -> str:
        return "abcdef1234567890"

    def git_status_short(self, timeout: float = 0.0) -> str:
        return ""

    def run(self, cmd, **kw):
        self.reports.append(list(cmd))
        return types.SimpleNamespace(returncode=0, stdout="", stderr="")

    def popen(self, cmd, stdout=None, stderr=None, preexec_fn=None, **kw):
        a = cmd
        info = {
            "planner": a[a.index("--planner") + 1], "scenario": a[a.index("--scenario") + 1],
            "repeats": int(a[a.index("--repeats") + 1]), "first_index": int(a[a.index("--first-index") + 1]),
            "seed_base": int(a[a.index("--seed-base") + 1]) if "--seed-base" in a else None, "out": a[a.index("--out") + 1], "cmd": list(cmd),
            "attempt": int(os.path.basename(a[a.index("--out") + 1]).replace("attempt", "")),
            "n_calls": len(self.calls),
        }
        self.calls.append(info)
        pid = self.next_pid
        self.next_pid += 1
        if self.on_popen:
            self.on_popen(info)
        rows = self.behavior(info)
        if rows is None:
            proc = FakeProc(pid, None)
            self.alive.add(pid)
        else:
            session = os.path.join(info["out"], "20261109_120000")
            os.makedirs(session, exist_ok=True)
            if rows:
                with open(os.path.join(session, "%s_runs.csv" % info["planner"]), "w", encoding="utf-8", newline="") as f:
                    w = csv.DictWriter(f, fieldnames=ab_run.CSV_COLUMNS)
                    w.writeheader()
                    w.writerows(rows)
            proc = FakeProc(pid, 0 if rows else 1)
        self.procs[pid] = proc
        return proc


def all_valid(info):
    return [row(i) for i in range(info["first_index"], info["first_index"] + info["repeats"])]


def make_config(**kw):
    cfg = {"scenarios": ["S-04", "S-06"], "planners": ["astar", "dstar"], "repeats": 5, "seed_base": 1000, "max_attempts": 3,
           "cell_timeout_s": None, "alternate": True, "dry": False, "unchecked_layouts": [], "created": "2026-11-09T12:00:00",
           "git_commit": "abcdef1234567890", "git_dirty": False}
    cfg.update(kw)
    return cfg


def make_matrix(behavior, tmpdir, **cfg):
    runner = FakeRunner(behavior)
    m = ab_matrix.Matrix(make_config(**cfg), tmpdir, runner, clock=runner.clock,
                         goals={"S-04": (-3.75, -3.13), "S-06": (-3.75, -3.13)}, leg_timeouts={"S-04": 90.0, "S-06": 90.0})
    return m, runner


class PureHelpersTest(unittest.TestCase):
    def test_the_first_planner_alternates_from_scenario_to_scenario(self):
        cells = ab_matrix.build_cells(["A", "B", "C"], ["astar", "dstar"])
        self.assertEqual([(c.scenario, c.planner) for c in cells],
                         [("A", "astar"), ("A", "dstar"), ("B", "dstar"), ("B", "astar"), ("C", "astar"), ("C", "dstar")])
        fixed = ab_matrix.build_cells(["A", "B"], ["astar", "dstar"], alternate=False)
        self.assertEqual([c.planner for c in fixed], ["astar", "dstar", "astar", "dstar"])

    def test_estimate_and_timeout(self):
        self.assertAlmostEqual(ab_matrix.estimate_seconds(10, 20) / 3600.0, 10 * (120 + 20 * 50 * 1.1) / 3600.0)
        self.assertAlmostEqual(ab_matrix.cell_timeout_s(20, 90.0), 120 + 120 + 1.3 * 20 * (90 + 7 + 15))
        self.assertEqual(ab_matrix.cell_timeout_s(20, 90.0, override=600.0), 600.0)

    def test_next_attempt_plan_tops_up_with_fresh_indices(self):
        self.assertEqual(ab_matrix.next_attempt_plan([], 20), (1, 20))
        rows = [row(i) for i in range(1, 21)]
        self.assertIsNone(ab_matrix.next_attempt_plan(rows, 20))
        rows[3] = row(4, "invalid", "settle movement")
        rows[9] = row(10, "invalid", "pose off start")
        self.assertEqual(ab_matrix.next_attempt_plan(rows, 20), (21, 2))
        self.assertEqual(ab_matrix.next_attempt_plan([row(1, "invalid", "x")], 3), (2, 3))

    def test_a_timeout_or_aborted_run_is_a_valid_run_but_invalid_is_not(self):
        rows = [row(1, "timeout"), row(2, "aborted"), row(3, "invalid", "x"), row(4)]
        self.assertEqual(ab_matrix.count_valid(rows), 3)

    def test_parsers(self):
        self.assertEqual(ab_matrix.parse_ac_dc("Power Setting Index: 0x00000000\n Current AC Power Setting Index: 0x00000384\n"
                                              " Current DC Power Setting Index: 0x00000258\n"), (900, 600))
        self.assertIsNone(ab_matrix.parse_ac_dc("nothing"))
        self.assertTrue(ab_matrix.parse_battery("BATTERY:none"))
        self.assertTrue(ab_matrix.parse_battery("BATTERY:2"))
        self.assertFalse(ab_matrix.parse_battery("BATTERY:1"))
        self.assertIsNone(ab_matrix.parse_battery("garbage"))

    def test_stray_processes(self):
        ps = ["  1 /sbin/init", " 200 /usr/bin/python3 /usr/bin/networkd-dispatcher", " 300 python3 /opt/ros/noetic/bin/roslaunch x y",
              " 301 /usr/bin/python3 /home/u/nav_ws/src/ros_tcp_endpoint/default_server_endpoint.py", " 400 python3 ab_matrix.py",
              " 500 ps -eo pid=,args=", " 600 bash -c something"]
        found = ab_matrix.find_stray_processes(ps, own_pids=[400])
        self.assertEqual(len(found), 2)
        self.assertTrue(all("roslaunch" in f or "default_server_endpoint" in f for f in found))


class PreflightTest(unittest.TestCase):
    CFG = make_config(repeats=20)

    def shell(self, battery="BATTERY:2", sleep_ac=0, free_c="500000000000", plan="Power Scheme GUID: x  (Balanced)",
              ps="  1 /sbin/init", lid_ac=0, fail_power=False):
        def run(cmd, timeout=20.0):
            if cmd[0] == "ps":
                return 0, ps
            if fail_power:
                return 127, "no powershell"
            text = cmd[-1]
            if "Get-PSDrive" in text:
                return 0, free_c + "\n"
            if "getactivescheme" in text:
                return 0, plan
            if "Win32_Battery" in text:
                return 0, battery
            if "STANDBYIDLE" in text:
                return 0, "Current AC Power Setting Index: 0x%08x\nCurrent DC Power Setting Index: 0x00000258\n" % sleep_ac
            if "LIDACTION" in text:
                return 0, "Current AC Power Setting Index: 0x%08x\nCurrent DC Power Setting Index: 0x00000001\n" % lid_ac
            return 1, ""
        return run

    def preflight(self, runner=None, **kw):
        shell_kw = {k: kw.pop(k) for k in list(kw) if k in ("battery", "sleep_ac", "free_c", "plan", "ps", "lid_ac", "fail_power")}
        runner = runner or FakeRunner(all_valid)
        cfg = kw.pop("cfg", self.CFG)
        usage = kw.pop("disk", lambda p: types.SimpleNamespace(free=50e9))
        with tempfile.TemporaryDirectory() as tmp:
            return {c.name: c for c in ab_matrix.run_preflight(
                cfg, tmp, runner, shell=self.shell(**shell_kw), own_pids=[1], disk_usage=usage,
                scenario_check=kw.pop("scenario_check", lambda: []))}

    def test_a_healthy_machine_has_no_fail_and_lists_the_manual_steps(self):
        checks = self.preflight()
        self.assertEqual([c.name for c in checks.values() if c.status == "FAIL"], [])  # tests run inside WSL (CLAUDE.md)
        for name in ("Estimated time", "Unity (manual)", "Hands off (manual)"):
            self.assertEqual(checks[name].status, "INFO")
        self.assertEqual(checks["Plugged in"].status, "PASS")
        self.assertEqual(checks["Sleep on AC"].status, "PASS")
        self.assertEqual(checks["Power plan"].detail, "Balanced")

    def test_battery_is_a_fail(self):
        self.assertEqual(self.preflight(battery="BATTERY:1")["Plugged in"].status, "FAIL")

    def test_a_sleep_timeout_shorter_than_the_matrix_is_a_fail_and_a_long_one_a_warn(self):
        self.assertEqual(self.preflight(sleep_ac=900)["Sleep on AC"].status, "FAIL")
        self.assertEqual(self.preflight(sleep_ac=10 * 3600 * 10)["Sleep on AC"].status, "WARN")

    def test_a_lid_action_is_a_warn(self):
        self.assertEqual(self.preflight(lid_ac=1)["Lid close on AC"].status, "WARN")

    def test_stray_ros_processes_and_a_running_master_are_fails(self):
        self.assertEqual(self.preflight(ps="  9 python3 /opt/ros/noetic/bin/roslaunch warehouse_bringup bringup.launch")["Stray processes"].status, "FAIL")
        r = FakeRunner(all_valid)
        r.master_up = True
        self.assertEqual(self.preflight(runner=r)["ROS master"].status, "FAIL")

    def test_disk_space(self):
        low = lambda p: types.SimpleNamespace(free=0.5e9)
        mid = lambda p: types.SimpleNamespace(free=3e9)
        self.assertEqual(self.preflight(disk=low)["WSL disk"].status, "FAIL")
        self.assertEqual(self.preflight(disk=mid)["WSL disk"].status, "WARN")
        self.assertEqual(self.preflight(free_c="1000000000")["Windows C: disk"].status, "FAIL")

    def test_when_powershell_is_not_reachable_the_power_checks_warn_but_do_not_fail(self):
        checks = self.preflight(fail_power=True)
        for name in ("Windows C: disk", "Plugged in", "Sleep on AC"):
            self.assertEqual(checks[name].status, "WARN", name)

    def test_scenario_problems_and_unchecked_layouts(self):
        checks = self.preflight(scenario_check=lambda: ["scenarios.json is stale"])
        self.assertEqual(checks["Scenario files"].status, "FAIL")
        cfg = make_config(unchecked_layouts=["S-06"])
        self.assertEqual(self.preflight(cfg=cfg)["Layout S-06"].status, "WARN")

    def test_the_layout_warning_carries_the_reason_from_the_layout_report(self):
        cfg = make_config(unchecked_layouts=["S-06"], layout_notes={"S-06": "worker oncoming starts inside a rack"})
        self.assertIn("inside a rack", self.preflight(cfg=cfg)["Layout S-06"].detail)

    def test_new_config_takes_layout_checked_from_the_report_not_from_the_yaml(self):
        import layout_check
        spec = ab_run.load_scenario_spec()
        with tempfile.TemporaryDirectory() as tmp:
            args = ab_matrix.parse_args(["--scenarios", "S-00c,S-06", "--layout-report", os.path.join(tmp, "none.json")])
            cfg = ab_matrix.new_config(args, spec, types.SimpleNamespace())
            self.assertEqual(cfg["unchecked_layouts"], ["S-00c", "S-06"])
            self.assertIn("no layout report", cfg["layout_notes"]["S-06"])
            report = {"source": "live /map", "scenarios_yaml_sha256": ab_matrix._sha256(spec.DEFAULT_YAML),
                      "scenarios": {"S-00c": {"layout_checked": True, "problems": []},
                                    "S-06": {"layout_checked": False, "problems": ["worker oncoming starts inside a rack"]}}}
            path = os.path.join(tmp, "layout_report.json")
            with open(path, "w", encoding="utf-8") as f:
                json.dump(report, f)
            cfg = ab_matrix.new_config(ab_matrix.parse_args(["--scenarios", "S-00c,S-06", "--layout-report", path, "--strict"]),
                                       spec, types.SimpleNamespace())
            self.assertEqual(cfg["unchecked_layouts"], ["S-06"])
            self.assertTrue(cfg["strict_fingerprint"])

    def test_format(self):
        text = ab_matrix.format_preflight(list(self.preflight().values()))
        self.assertIn("=== Preflight checklist ===", text)
        self.assertIn("Result:", text)

    def test_the_real_scenario_files_pass_their_check(self):
        support_spec = ab_run.load_scenario_spec()
        self.assertEqual(ab_matrix.scenario_problems(support_spec), [])


class MatrixRunTest(unittest.TestCase):
    def test_every_cell_runs_once_with_the_seeded_arguments_and_the_report_is_written(self):
        with tempfile.TemporaryDirectory() as tmp:
            m, r = make_matrix(all_valid, tmp)
            self.assertEqual(m.run(), 0)
            self.assertEqual([(c["scenario"], c["planner"]) for c in r.calls],
                             [("S-04", "astar"), ("S-04", "dstar"), ("S-06", "dstar"), ("S-06", "astar")])
            c = r.calls[0]["cmd"]
            self.assertEqual(c[c.index("--seed-base") + 1], "1000")
            self.assertEqual(c[c.index("--first-index") + 1], "1")
            self.assertEqual(c[c.index("--repeats") + 1], "5")
            self.assertEqual(c[c.index("--timeout") + 1], "90.0")
            self.assertIn("--no-report", c)
            self.assertNotIn("--dry", c)
            self.assertTrue(os.path.exists(os.path.join(tmp, "matrix_report.md")))
            merged = os.path.join(tmp, "data", "S-04", "astar_runs.csv")
            with open(merged, "r", encoding="utf-8", newline="") as f:
                self.assertEqual(len(list(csv.DictReader(f))), 5)
            self.assertEqual(len(r.reports), 2)  # ab_report per scenario
            with open(os.path.join(tmp, "matrix_state.json"), "r", encoding="utf-8") as f:
                self.assertEqual(len(json.load(f)["attempts"]), 4)

    def test_runs_without_an_encounter_are_topped_up_until_n_have_one(self):
        def behavior(info):
            first = info["first_index"]
            if info["attempt"] == 1:   # 5 runs, 2 with an encounter
                return [row(i, encounter=1 if i in (2, 4) else 0) for i in range(first, first + info["repeats"])]
            return [row(i, encounter=1) for i in range(first, first + info["repeats"])]
        with tempfile.TemporaryDirectory() as tmp:
            m, r = make_matrix(behavior, tmp, scenarios=["S-04"], planners=["astar"], encounter_required={"S-04": True})
            self.assertEqual(m.run(), 0)
            self.assertEqual(len(r.calls), 2)
            second = r.calls[1]["cmd"]
            self.assertEqual(second[second.index("--first-index") + 1], "6")
            # 3 missing, 2 of 5 valid runs had an encounter (rate 0.4, floored at 0.5): ceil(3 / 0.5) = 6 runs
            self.assertEqual(second[second.index("--repeats") + 1], "6")
            text = open(os.path.join(tmp, "matrix_report.md"), encoding="utf-8").read()
            self.assertNotIn("Incomplete cells", text)
            with open(os.path.join(tmp, "data", "S-04", "astar_runs.csv"), encoding="utf-8", newline="") as f:
                merged = list(csv.DictReader(f))
            with open(os.path.join(tmp, "data_all", "S-04", "astar_runs.csv"), encoding="utf-8", newline="") as f:
                everything = list(csv.DictReader(f))
            self.assertEqual(len(merged), 8)          # what ab_report analyses: only runs with an encounter (2 + 6)
            self.assertEqual({c["encounter"] for c in merged}, {"1"})
            self.assertEqual(len(everything), 11)     # nothing is thrown away

    def test_a_cell_that_cannot_get_encounters_gives_up_after_max_attempts_and_says_so(self):
        with tempfile.TemporaryDirectory() as tmp:
            m, r = make_matrix(lambda info: [row(i, encounter=0) for i in range(info["first_index"], info["first_index"] + info["repeats"])],
                               tmp, scenarios=["S-04"], planners=["astar"], encounter_required={"S-04": True}, max_attempts=2)
            self.assertEqual(m.run(), 2)
            self.assertEqual(len(r.calls), 2)
            text = open(os.path.join(tmp, "matrix_report.md"), encoding="utf-8").read()
            self.assertIn("Incomplete cells", text)
            self.assertIn("had no encounter", text)

    def test_a_scenario_that_needs_no_encounter_counts_every_valid_run(self):
        with tempfile.TemporaryDirectory() as tmp:
            m, r = make_matrix(lambda info: [row(i, encounter=0) for i in range(info["first_index"], info["first_index"] + info["repeats"])],
                               tmp, scenarios=["S-04"], planners=["astar"], encounter_required={"S-04": False})
            self.assertEqual(m.run(), 0)
            self.assertEqual(len(r.calls), 1)

    def test_invalid_runs_are_topped_up_with_fresh_indices_and_logged(self):
        def behavior(info):
            if info["attempt"] == 1:
                return [row(1), row(2, "invalid", "settle movement"), row(3), row(4, "invalid", "no worker seen"), row(5)]
            return all_valid(info)
        with tempfile.TemporaryDirectory() as tmp:
            m, r = make_matrix(behavior, tmp, scenarios=["S-04"], planners=["astar"])
            self.assertEqual(m.run(), 0)
            self.assertEqual(len(r.calls), 2)
            second = r.calls[1]["cmd"]
            self.assertEqual(second[second.index("--first-index") + 1], "6")
            self.assertEqual(second[second.index("--repeats") + 1], "2")
            with open(os.path.join(tmp, "invalid_runs.csv"), "r", encoding="utf-8", newline="") as f:
                log = list(csv.DictReader(f))
            self.assertEqual([(x["run_index"], x["seed"], x["reason"]) for x in log],
                             [("2", "1002", "settle movement"), ("4", "1004", "no worker seen")])
            self.assertIn("2 invalid run(s)", open(os.path.join(tmp, "matrix_report.md"), encoding="utf-8").read())

    def test_a_cell_that_never_reaches_n_valid_runs_gives_up_after_max_attempts_and_the_exit_code_says_so(self):
        always_bad = lambda info: [row(i, "invalid", "pose off start") for i in range(info["first_index"], info["first_index"] + info["repeats"])]
        with tempfile.TemporaryDirectory() as tmp:
            m, r = make_matrix(always_bad, tmp, scenarios=["S-04"], planners=["astar"], repeats=3)
            self.assertEqual(m.run(), 2)
            self.assertEqual(len(r.calls), 3)
            self.assertEqual([c["first_index"] for c in r.calls], [1, 4, 7])
            report = open(os.path.join(tmp, "matrix_report.md"), encoding="utf-8").read()
            self.assertIn("Incomplete cells", report)
            self.assertIn("S-04/astar (0 of 3)", report)

    def test_a_hanging_attempt_is_stopped_at_the_cell_timeout_and_logged(self):
        with tempfile.TemporaryDirectory() as tmp:
            m, r = make_matrix(lambda info: None, tmp, scenarios=["S-04"], planners=["astar"], repeats=2,
                               cell_timeout_s=600.0, max_attempts=1)
            self.assertEqual(m.run(), 2)
            self.assertEqual(r.killed[0][1], signal.SIGINT)
            self.assertGreaterEqual(r.now - 1000.0, 600.0)
            with open(os.path.join(tmp, "invalid_runs.csv"), "r", encoding="utf-8", newline="") as f:
                reasons = [x["reason"] for x in csv.DictReader(f)]
            self.assertTrue(any("timed out" in x or "timeout" in x for x in reasons), reasons)
            state = json.load(open(os.path.join(tmp, "matrix_state.json"), encoding="utf-8"))
            self.assertTrue(state["attempts"]["S-04|astar"][0]["timed_out"])

    def test_a_master_that_survives_a_timeout_aborts_the_matrix(self):
        with tempfile.TemporaryDirectory() as tmp:
            m, r = make_matrix(lambda info: None, tmp, scenarios=["S-04", "S-06"], planners=["astar"], repeats=2, cell_timeout_s=60.0)
            r.master_up = True
            self.assertEqual(m.run(), 1)
            self.assertEqual(len(r.calls), 1)
            self.assertIn("still up", m.state["aborted"])

    def test_two_failed_stack_starts_in_a_row_abort_the_matrix(self):
        with tempfile.TemporaryDirectory() as tmp:
            m, r = make_matrix(lambda info: [], tmp, scenarios=["S-04", "S-06", "S-08"], planners=["astar"], max_attempts=1)
            self.assertEqual(m.run(), 1)
            self.assertEqual(len(r.calls), 2)
            self.assertIn("Play mode", m.state["aborted"])
            self.assertIn("The matrix stopped early", open(os.path.join(tmp, "matrix_report.md"), encoding="utf-8").read())

    def test_a_failed_stack_start_or_an_interrupt_does_not_use_up_an_attempt(self):
        self.assertEqual(ab_matrix.counted_attempts([{"stack_failed": True}, {"interrupted": True}, {}, {"stack_failed": False}]), 2)
        with tempfile.TemporaryDirectory() as tmp:
            # the first start fails (Unity not ready); the cell stops at once, and on resume it still has its whole budget
            m, r = make_matrix(lambda info: [] if info["n_calls"] == 0 else all_valid(info), tmp,
                               scenarios=["S-04"], planners=["astar"], max_attempts=1)
            m.run()
            self.assertEqual(len(r.calls), 1)
            self.assertTrue(m.state["attempts"]["S-04|astar"][0]["stack_failed"])
            m2 = ab_matrix.Matrix(make_config(scenarios=["S-04"], planners=["astar"], max_attempts=1), tmp, r, clock=r.clock,
                                  goals={"S-04": (-3.75, -3.13)}, leg_timeouts={"S-04": 90.0})
            m2.state = m.state
            m2.interrupted = False
            self.assertTrue(m2.run_cell(m2.cells[0]))
            self.assertEqual(len(r.calls), 2)
            self.assertEqual(ab_matrix.count_valid(m2.rows(m2.cells[0])), 5)

    def test_resume_skips_complete_cells_and_continues_the_rest(self):
        with tempfile.TemporaryDirectory() as tmp:
            holder = {}

            def interrupt_on_second_cell(info):
                if info["n_calls"] == 1:
                    holder["m"].interrupted = True

            def behavior(info):
                return all_valid(info) if info["n_calls"] == 0 else None

            m, r = make_matrix(behavior, tmp, scenarios=["S-04", "S-06"], planners=["astar"], repeats=2)
            holder["m"] = m
            r.on_popen = interrupt_on_second_cell
            self.assertEqual(m.run(), 1)
            self.assertEqual(len(r.calls), 2)

            m2, r2 = make_matrix(all_valid, tmp, scenarios=["S-04", "S-06"], planners=["astar"], repeats=2)
            self.assertEqual(m2.run(), 0)
            self.assertEqual([c["scenario"] for c in r2.calls], ["S-06"])  # S-04 was complete
            self.assertEqual(r2.calls[0]["attempt"], 2)
            self.assertTrue(r2.calls[0]["out"].endswith("attempt2"))

    def test_strict_is_passed_to_every_attempt_only_when_asked(self):
        with tempfile.TemporaryDirectory() as tmp:
            m, r = make_matrix(all_valid, tmp, scenarios=["S-04"], planners=["astar"])
            m.run()
            self.assertNotIn("--strict-fingerprint", r.calls[0]["cmd"])
        with tempfile.TemporaryDirectory() as tmp:
            m, r = make_matrix(all_valid, tmp, scenarios=["S-04"], planners=["astar"], strict_fingerprint=True)
            m.run()
            self.assertIn("--strict-fingerprint", r.calls[0]["cmd"])

    def test_the_interaction_is_passed_to_every_attempt_only_when_it_is_not_the_rules(self):
        with tempfile.TemporaryDirectory() as tmp:
            m, r = make_matrix(all_valid, tmp, scenarios=["S-04"], planners=["astar"])
            m.run()
            self.assertNotIn("--interaction", r.calls[0]["cmd"])
        with tempfile.TemporaryDirectory() as tmp:
            m, r = make_matrix(all_valid, tmp, scenarios=["S-04"], planners=["astar"], interaction="manoeuvre")
            m.run()
            cmd = r.calls[0]["cmd"]
            self.assertEqual(cmd[cmd.index("--interaction") + 1], "manoeuvre")

    def test_the_weight_table_is_passed_to_every_attempt_only_when_given(self):
        with tempfile.TemporaryDirectory() as tmp:
            m, r = make_matrix(all_valid, tmp, scenarios=["S-04"], planners=["astar"], interaction="manoeuvre")
            m.run()
            self.assertNotIn("--manoeuvre-weights", r.calls[0]["cmd"])
        with tempfile.TemporaryDirectory() as tmp:
            m, r = make_matrix(all_valid, tmp, scenarios=["S-04"], planners=["astar"], interaction="manoeuvre",
                               manoeuvre_weights="/w.json")
            m.run()
            cmd = r.calls[0]["cmd"]
            self.assertEqual(cmd[cmd.index("--manoeuvre-weights") + 1], "/w.json")
        with contextlib.redirect_stderr(io.StringIO()), self.assertRaises(SystemExit):
            ab_matrix.parse_args(["--manoeuvre-weights", "/w.json"])

    def test_the_commitment_is_passed_to_every_attempt_only_when_given(self):
        with tempfile.TemporaryDirectory() as tmp:
            m, r = make_matrix(all_valid, tmp, scenarios=["S-04"], planners=["astar"], interaction="manoeuvre")
            m.run()
            self.assertNotIn("--manoeuvre-commit", r.calls[0]["cmd"])
        with tempfile.TemporaryDirectory() as tmp:
            m, r = make_matrix(all_valid, tmp, scenarios=["S-04"], planners=["astar"], interaction="manoeuvre",
                               manoeuvre_commit="hold,side,pivot,release")
            m.run()
            cmd = r.calls[0]["cmd"]
            self.assertEqual(cmd[cmd.index("--manoeuvre-commit") + 1], "hold,side,pivot,release")
        with contextlib.redirect_stderr(io.StringIO()), self.assertRaises(SystemExit):
            ab_matrix.parse_args(["--manoeuvre-commit", "hold"])

    def test_dry_mode_passes_dry_runs_one_attempt_and_makes_no_ab_report(self):
        with tempfile.TemporaryDirectory() as tmp:
            m, r = make_matrix(all_valid, tmp, scenarios=["S-04"], planners=["astar"], dry=True, repeats=3, max_attempts=1)
            self.assertEqual(m.run(), 0)
            self.assertIn("--dry", r.calls[0]["cmd"])
            self.assertEqual(r.reports, [])


def all_valid_with_encounter(info):
    return [row(i, encounter=1) for i in range(info["first_index"], info["first_index"] + info["repeats"])]


def arm_config(**kw):
    cfg = make_config(scenarios=["S-04"], planners=["astar"], repeats=10, box_arms=True, encounter_required={"S-04": True})
    cfg.update(kw)
    return cfg


class MixTest(unittest.TestCase):
    """ADR-065: a matrix runs one worker mix, passed to every cell."""

    def test_every_cell_gets_the_mix_and_no_mix_adds_nothing(self):
        with tempfile.TemporaryDirectory() as tmp:
            m, r = make_matrix(all_valid_with_encounter, tmp, scenarios=["S-04", "S-06"], planners=["astar"], repeats=3,
                               mix="realistic")
            self.assertEqual(m.run(), 0)
            self.assertEqual(len(r.calls), 2)
            for c in r.calls:
                self.assertEqual(c["cmd"][c["cmd"].index("--mix") + 1], "realistic")
        with tempfile.TemporaryDirectory() as tmp:
            m, r = make_matrix(all_valid_with_encounter, tmp, scenarios=["S-04"], planners=["astar"], repeats=3)
            self.assertEqual(m.run(), 0)
            self.assertNotIn("--mix", r.calls[0]["cmd"])

    def test_the_command_line_and_the_config(self):
        self.assertIsNone(ab_matrix.parse_args([]).mix)
        self.assertEqual(ab_matrix.parse_args(["--mix", "stress"]).mix, "stress")
        with contextlib.redirect_stderr(io.StringIO()):
            with self.assertRaises(SystemExit):
                ab_matrix.parse_args(["--mix", "stress", "--box-arms"])
            with self.assertRaises(SystemExit):
                ab_matrix.parse_args(["--mix", "mixed"])
        spec = ab_run.load_scenario_spec()
        cfg = ab_matrix.new_config(ab_matrix.parse_args(["--mix", "stress", "--scenarios", "S-06", "--layout-report",
                                                         "/nonexistent/r.json"]), spec, types.SimpleNamespace())
        self.assertEqual(cfg["mix"], "stress")
        cfg = ab_matrix.new_config(ab_matrix.parse_args(["--scenarios", "S-06", "--layout-report", "/nonexistent/r.json"]),
                                   spec, types.SimpleNamespace())
        self.assertEqual(cfg["mix"], "")


class BoxArmsTest(unittest.TestCase):
    """The three S-04 arms (ADR-023): A seeded and box isolated, B seeded and box=on, C plain."""

    def test_there_are_three_cells_for_astar_with_their_arm(self):
        cells = ab_matrix.config_cells(arm_config())
        self.assertEqual([(c.scenario, c.planner, c.arm) for c in cells], [("S-04", "astar", a) for a in "ABC"])
        self.assertEqual([ab_matrix.cell_key(c) for c in cells], ["S-04|astar|A", "S-04|astar|B", "S-04|astar|C"])
        self.assertEqual(ab_matrix.cell_dirname(cells[1]), "S-04_astar_B")
        self.assertEqual(ab_matrix.cell_key(ab_matrix.Cell("S-04", "astar")), "S-04|astar")   # the ordinary matrix is unchanged

    def test_each_arm_runs_with_its_own_protocol(self):
        with tempfile.TemporaryDirectory() as tmp:
            m, r = make_matrix(all_valid_with_encounter, tmp, scenarios=["S-04"], planners=["astar"], repeats=10, box_arms=True,
                               encounter_required={"S-04": True})
            self.assertEqual(m.run(), 0)
            self.assertEqual(len(r.calls), 3)
            by_arm = {}
            for c in r.calls:
                arm = os.path.basename(os.path.dirname(c["out"])).rsplit("_", 1)[1]
                by_arm[arm] = c["cmd"]
            self.assertEqual(sorted(by_arm), ["A", "B", "C"])
            self.assertIn("--seed-base", by_arm["A"])
            self.assertNotIn("--box", by_arm["A"])
            self.assertIn("--seed-base", by_arm["B"])
            self.assertIn("--box", by_arm["B"])
            self.assertNotIn("--seed-base", by_arm["C"])   # plain S-04: the bare scenario ID
            self.assertNotIn("--box", by_arm["C"])
            for arm in "ABC":
                self.assertEqual(by_arm[arm][by_arm[arm].index("--repeats") + 1], "10")

    def test_arm_c_needs_no_encounter_because_unity_publishes_no_workers_for_it(self):
        need = {"S-04": True}
        self.assertTrue(ab_matrix.arm_needs_encounter(ab_matrix.Cell("S-04", "astar", "A"), need))
        self.assertTrue(ab_matrix.arm_needs_encounter(ab_matrix.Cell("S-04", "astar", "B"), need))
        self.assertFalse(ab_matrix.arm_needs_encounter(ab_matrix.Cell("S-04", "astar", "C"), need))
        with tempfile.TemporaryDirectory() as tmp:
            def behavior(info):
                arm = os.path.basename(os.path.dirname(info["out"])).rsplit("_", 1)[1]
                return [row(i, encounter=0 if arm == "C" else 1) for i in range(info["first_index"], info["first_index"] + info["repeats"])]
            m, r = make_matrix(behavior, tmp, scenarios=["S-04"], planners=["astar"], repeats=10, box_arms=True, encounter_required={"S-04": True})
            self.assertEqual(m.run(), 0)
            self.assertEqual(len(r.calls), 3)   # no top-up for C although none of its runs has an encounter

    def test_the_report_has_the_permutation_table_for_a_vs_b_and_c_vs_b(self):
        def arm_rows(offset, **kw):
            return [row(i, sim_time_to_goal_s=40.0 + offset + 0.1 * i, driven_m=9.0, early_replans=2 + offset, encounter=1, **kw) for i in range(1, 7)]
        cell_rows = {"S-04|astar|A": arm_rows(0.0), "S-04|astar|B": arm_rows(5.0), "S-04|astar|C": arm_rows(0.0)}
        text = ab_matrix.build_report(arm_config(), cell_rows, {"attempts": {}}, [])
        self.assertIn("## S-04 arms: the box effect and the protocol effect (ADR-023)", text)
        self.assertIn("| Metric | A (n runs) | B | C | p (A vs B) | p (C vs B) |", text)
        line = [l for l in text.splitlines() if l.startswith("| Time to goal (s)")][0]
        cols = [c.strip() for c in line.strip("|").split("|")]
        self.assertEqual(cols[1], "40.35 (n=6)")
        self.assertEqual(cols[2], "45.35 (n=6)")
        self.assertEqual(cols[3], "40.35 (n=6)")
        self.assertEqual(cols[4], "0.002")   # 5 s apart with a spread of 0.5 s: the smallest possible p is 2 / 924
        self.assertEqual(cols[5], "0.002")
        draw = [l for l in text.splitlines() if l.startswith("| Driven distance")][0]
        self.assertTrue(draw.strip().endswith("| 1.000 | 1.000 |"))     # identical samples: p = 1
        self.assertIn("Outcomes: A: 6/6 succeeded", text)
        self.assertIn("S-04 arm A", text)

    def test_an_arm_without_data_shows_dashes_not_a_crash(self):
        text = ab_matrix.build_report(arm_config(), {}, {"attempts": {}}, [])
        line = [l for l in text.splitlines() if l.startswith("| Time to goal (s)")][0]
        self.assertIn("| — | — | — | - | - |", line)

    def test_the_arms_write_their_merged_csv_files(self):
        with tempfile.TemporaryDirectory() as tmp:
            m, r = make_matrix(all_valid_with_encounter, tmp, scenarios=["S-04"], planners=["astar"], repeats=4, box_arms=True,
                               encounter_required={"S-04": True})
            self.assertEqual(m.run(), 0)
            for arm in "ABC":
                self.assertTrue(os.path.exists(os.path.join(tmp, "data", "S-04", "astar_arm%s_runs.csv" % arm)), arm)
            self.assertEqual(r.reports, [])   # no ab_report in the arms mode

    def test_command_line_defaults_for_the_arms(self):
        args = ab_matrix.parse_args(["--box-arms"])
        self.assertEqual((args.planners, args.repeats, args.box_arms), ("astar", 10, True))
        args = ab_matrix.parse_args([])
        self.assertEqual((args.planners, args.repeats, args.box_arms), ("astar,dstar", 20, False))
        self.assertEqual(ab_matrix.parse_args(["--box-arms", "--repeats", "6"]).repeats, 6)

    def test_new_config_for_the_arms(self):
        spec = ab_run.load_scenario_spec()
        cfg = ab_matrix.new_config(ab_matrix.parse_args(["--box-arms", "--layout-report", "/nonexistent/r.json"]), spec, types.SimpleNamespace())
        self.assertEqual((cfg["scenarios"], cfg["planners"], cfg["repeats"], cfg["box_arms"]), (["S-04"], ["astar"], 10, True))
        self.assertTrue(cfg["encounter_required"]["S-04"])

    def test_the_comparison_uses_the_exact_permutation_test(self):
        import ab_report
        a = [1.0, 2.0, 3.0, 4.0]
        b = [10.0, 11.0, 12.0, 13.0]
        rows = ab_matrix.arm_comparison({"A": [row(i, sim_time_to_goal_s=v, encounter=1) for i, v in enumerate(a, 1)],
                                         "B": [row(i, sim_time_to_goal_s=v, encounter=1) for i, v in enumerate(b, 1)],
                                         "C": []}, {"A": True, "B": True, "C": False})
        first = rows[0]
        self.assertEqual(first["p_a_b"], ab_report.permutation_test_means(a, b))
        self.assertAlmostEqual(first["p_a_b"], 2 / 70.0)
        self.assertIsNone(first["p_c_b"])
        self.assertEqual(first["n"], {"A": 4, "B": 4, "C": 0})

    def test_runs_that_failed_are_not_in_the_time_samples_and_runs_without_an_encounter_not_in_a_or_b(self):
        rows = [row(1, sim_time_to_goal_s=30.0, encounter=1), row(2, "timeout", sim_time_to_goal_s=90.0, encounter=1),
                row(3, sim_time_to_goal_s=50.0, encounter=0), row(4, "invalid", "x", sim_time_to_goal_s=1.0, encounter=1)]
        self.assertEqual(ab_matrix.arm_samples(rows, True, "sim_time_to_goal_s", True), [30.0])
        self.assertEqual(ab_matrix.arm_samples(rows, False, "sim_time_to_goal_s", True), [30.0, 50.0])
        self.assertEqual(ab_matrix.arm_samples(rows, True, "early_replans", False), [2.0, 2.0])


class EncounterCountTest(unittest.TestCase):
    def test_counting_and_planning(self):
        rows = [row(1, encounter=1), row(2, encounter=0), row(3, "invalid", "x", encounter=1), row(4, encounter=1)]
        self.assertEqual(ab_matrix.count_counted(rows), 3)
        self.assertEqual(ab_matrix.count_counted(rows, True), 2)
        self.assertEqual(ab_matrix.next_attempt_plan(rows, 3, True), (5, 2))   # 1 missing, rate 2 of 3 -> ceil(1 / 0.667) = 2
        self.assertIsNone(ab_matrix.next_attempt_plan(rows, 2, True))
        self.assertIsNone(ab_matrix.next_attempt_plan(rows, 3, False))
        self.assertEqual(ab_matrix.next_attempt_plan([], 20, True), (1, 20))

    def test_the_summary_of_an_encounter_cell_is_about_the_runs_with_an_encounter(self):
        rows = [row(1, encounter=1), row(2, encounter=0), row(3, encounter=1, collisions_npc=1, collisions=1)]
        s = ab_matrix.summarize_cell(rows, 2, need_encounter=True)
        self.assertEqual((s["valid"], s["valid_all"], s["no_encounter"], s["encounters"]), (2, 3, 1, 2))
        self.assertEqual(s["success_rate"], 1.0)
        plain = ab_matrix.summarize_cell(rows, 2)
        self.assertEqual((plain["valid"], plain["no_encounter"]), (3, 0))


class ReportTest(unittest.TestCase):
    def rows_for(self, **kw):
        return [row(i, **kw) for i in range(1, 6)]

    def build(self, cell_rows, cfg=None, state=None, invalid=()):
        cfg = cfg or make_config(scenarios=["S-00c", "S-04"], planners=["astar", "dstar"])
        return ab_matrix.build_report(cfg, cell_rows, state or {"attempts": {}}, list(invalid))

    def test_summary_numbers(self):
        rows = [row(1, collisions=1, collisions_npc=1, npc_min_gap_m=0.05), row(2, "timeout"), row(3, npc_min_gap_m=0.4), row(4, "invalid", "x")]
        s = ab_matrix.summarize_cell(rows, 5)
        self.assertEqual((s["valid"], s["invalid"], s["succeeded"], s["timeouts"]), (3, 1, 2, 1))
        self.assertAlmostEqual(s["success_rate"], 2 / 3)
        self.assertEqual((s["collisions"], s["collisions_npc"], s["runs_with_npc_collision"]), (1, 1, 1))
        self.assertAlmostEqual(s["gap_min"], 0.05)
        self.assertAlmostEqual(s["gap_below_share"], 1 / 3)

    def test_flags_follow_the_draft_rules(self):
        clean = ab_matrix.summarize_cell(self.rows_for(), 5)
        self.assertEqual(ab_matrix.draft_flags("S-04", "astar", clean, 40.0), [])
        bad = ab_matrix.summarize_cell([row(1, collisions_npc=1, collisions=1), row(2, "timeout"), row(3, npc_min_gap_m=0.05, sim_time_to_goal_s=90.0)], 5)
        text = "; ".join(ab_matrix.draft_flags("S-04", "astar", bad, 40.0))
        for part in ("success", "worker collision", "worker gap", "median time", "timeout"):
            self.assertIn(part, text)
        self.assertEqual(ab_matrix.draft_flags("S-04", "astar", ab_matrix.summarize_cell([], 5), None), ["no valid runs"])

    def test_the_report_has_a_row_per_cell_and_says_the_thresholds_are_a_draft(self):
        cell_rows = {"S-00c|astar": self.rows_for(), "S-00c|dstar": self.rows_for(), "S-04|astar": self.rows_for(collisions_npc=1, collisions=1),
                     "S-04|dstar": self.rows_for()}
        text = self.build(cell_rows)
        self.assertEqual(text.count("| S-04 |"), 2)
        self.assertIn("NOT approved", text)
        self.assertIn("**S-04 / astar:**", text)
        self.assertNotIn("**S-04 / dstar:**", text)

    def test_banners_for_incomplete_cells_unchecked_layouts_and_a_dry_run(self):
        cfg = make_config(scenarios=["S-04"], planners=["astar"], unchecked_layouts=["S-04"], dry=True)
        text = self.build({"S-04|astar": self.rows_for()[:2]}, cfg=cfg)
        self.assertIn("Incomplete cells", text)
        self.assertIn("Layout not verified by `layout_check.py`:** S-04", text)
        self.assertIn("DRY RUN", text)

    def test_a_cell_with_dirty_start_poses_is_flagged_env_dirty_and_keeps_its_runs(self):
        dirty = [row(i, env_dirty=1, env_kept_median=14) for i in range(1, 6)]
        s = ab_matrix.summarize_cell(dirty, 5)
        self.assertEqual((s["env_dirty"], s["env_dirty_runs"], s["env_measured"], s["env_kept_median"], s["valid"]), (True, 5, 5, 14.0, 5))
        clean = ab_matrix.summarize_cell([row(i, env_dirty=0, env_kept_median=0) for i in range(1, 6)], 5)
        self.assertFalse(clean["env_dirty"])
        unknown = ab_matrix.summarize_cell(self.rows_for(), 5)  # rows without a fingerprint: not measured is not clean
        self.assertEqual((unknown["env_measured"], unknown["env_dirty"]), (0, False))
        text = self.build({"S-00c|astar": dirty, "S-00c|dstar": [row(i, env_dirty=0, env_kept_median=0) for i in range(1, 6)]})
        self.assertIn("`env_dirty` cells", text)
        self.assertIn("S-00c/astar (5 of 5 runs, median 14.0 hits)", text)
        self.assertNotIn("S-00c/dstar (", text)
        self.assertIn("| 5 / 5 |", text)

    def test_invalid_runs_are_summarised_by_reason(self):
        text = self.build({}, invalid=[{"reason": "no worker seen"}, {"reason": "no worker seen"}, {"reason": "settle movement"}])
        self.assertIn("3 invalid run(s) or failed attempt(s)", text)
        self.assertIn("no worker seen: 2", text)


class SourceRulesTest(unittest.TestCase):
    def test_no_killall_or_pkill_anywhere_in_the_runner(self):
        with open(os.path.join(SCRIPTS, "ab_matrix.py"), "r", encoding="utf-8") as f:
            tree = ast.parse(f.read())
        for node in ast.walk(tree):
            if isinstance(node, ast.Constant) and isinstance(node.value, str):
                self.assertNotIn(node.value.strip(), ("killall", "pkill", "taskkill"))

    def test_the_launcher_starts_the_runner_and_kills_nothing(self):
        with open(os.path.join(REPO, "start_matrix.bat"), "r", encoding="utf-8") as f:
            bat = f.read().lower()
        # the echo lines only warn about stop_ros.bat; what counts is what the file runs
        commands = " ".join(l for l in bat.splitlines() if not l.strip().startswith(("echo", "rem", "title")))
        self.assertIn("ab_matrix.py", commands)
        self.assertIn("%*", commands)
        for word in ("killall", "pkill", "taskkill", "stop_ros", "start_ros"):
            self.assertNotIn(word, commands)
        self.assertIn("ubuntu-20.04", commands)


if __name__ == "__main__":
    unittest.main()
