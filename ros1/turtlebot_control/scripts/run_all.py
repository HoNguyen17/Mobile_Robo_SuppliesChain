#!/usr/bin/env python3
"""The whole milestone 3 campaign in one command (ADR-025): `run_all.bat` on Windows, or this script inside WSL.

    environment check -> A* and D* Lite on every dynamic scenario -> analysis -> recommendation -> teacher deck

Stages, each recorded in `campaign_state.json` so an interrupted campaign resumes where it stopped:

  1. archive    CSV files with an old header in ~/ab_runs and ~/ab_matrix are moved to <root>/_archive/<time>/.
  2. live_check The ROS stack is started here (no Unity menu), and the script waits until Unity in Play connects
                (/clock from the TCP endpoint). Then, with nothing driving the robot: three seeded resets of S-00c with
                the environment fingerprint (fingerprint_probe.py), one `S-04?seed=0&box=on` reset that proves the C# of
                ADR-023 is compiled, and the layout check on the live /map (layout_check.py). The stack is stopped again.
  3. matrix     ab_matrix.py on all ten dynamic scenarios x A* and D* Lite x N (seeds, encounter top-up, env_dirty flags,
                per-cell timeouts and resume as in ADR-020 to ADR-024). Optional: the S-04 box arms (--box-arms).
  4. analysis   ab_analyze.py: report.md with the recommendation, summary.csv, figures.
  5. deck       build_deck.py: the teacher deck (.pptx) from the analysis.

Windows is kept awake with SetThreadExecutionState from a helper PowerShell process while the campaign runs; no power
setting is changed, so there is nothing to restore, and the helper ends by itself within 5 minutes if this script dies.
Everything goes into ~/ab_campaign/<time>/ (campaign.log, live_check/, matrix/, analysis/, deck/).

Never use start_ros.bat, stop_ros.bat or Unity menu 3 while it runs (they killall python3). Python 3.8, standard library.
"""
import argparse
import csv
import datetime
import json
import os
import shutil
import signal
import subprocess
import sys
import threading
import time
from typing import Any, Callable, Dict, List, Optional, Sequence, Tuple

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
if SCRIPT_DIR not in sys.path:
    sys.path.insert(0, SCRIPT_DIR)

import ab_batch  # noqa: E402
import ab_matrix  # noqa: E402
import ab_run  # noqa: E402

DEFAULT_ROOT = "~/ab_campaign"
STAGES = ["archive", "live_check", "matrix", "box_arms", "analysis", "deck"]
PLAY_WAIT_S = 900.0          # how long to wait for Unity to connect (Play) before giving up
PLAY_HINT_AFTER_S = 45.0     # print the one-line hint after this long
ARCHIVE_ROOTS = ["~/ab_runs", "~/ab_matrix"]
HEARTBEAT_S = 60.0           # the keep-awake helper stops when the heartbeat is older than 5 minutes
EXIT_OK, EXIT_ACTION, EXIT_FAILED, EXIT_INTERRUPTED = 0, 3, 1, 130


# ---------------- small pure helpers ----------------

def archive_stale_csvs(roots: Sequence[str], columns: Sequence[str], stamp: str) -> List[str]:
    """Moves every top-level *.csv of the roots whose header is not `columns` to <root>/_archive/<stamp>/. Returns the new
    paths. ab_run refuses to append to a CSV with another header; session folders are left alone."""
    moved = []  # type: List[str]
    for root in roots:
        root = os.path.expanduser(root)
        if not os.path.isdir(root):
            continue
        for name in sorted(os.listdir(root)):
            path = os.path.join(root, name)
            if not (name.endswith(".csv") and os.path.isfile(path)):
                continue
            try:
                with open(path, "r", encoding="utf-8", errors="replace", newline="") as f:
                    header = next(csv.reader(f), None)
            except OSError:
                continue
            if header == list(columns):
                continue
            dest_dir = os.path.join(root, "_archive", stamp)
            os.makedirs(dest_dir, exist_ok=True)
            dest = os.path.join(dest_dir, name)
            shutil.move(path, dest)
            moved.append(dest)
    return moved


def keep_awake_script(heartbeat_windows_path: str, max_hours: float) -> str:
    """PowerShell that holds the system and display awake (ES_CONTINUOUS | ES_SYSTEM_REQUIRED | ES_DISPLAY_REQUIRED)
    while the heartbeat file exists and is fresh, at most max_hours, then clears the flag. No setting is written."""
    hb = heartbeat_windows_path.replace("'", "''")
    return (
        "$sig = '[DllImport(\"kernel32.dll\")] public static extern uint SetThreadExecutionState(uint esFlags);'; "
        "$k = Add-Type -MemberDefinition $sig -Name RunAllAwake -Namespace Warehouse -PassThru; "
        "$hb = '%s'; $end = (Get-Date).AddHours(%.1f); "
        "while ($true) { $null = $k::SetThreadExecutionState([uint32]2147483651); Start-Sleep -Seconds 30; "
        "if (-not (Test-Path -LiteralPath $hb)) { break }; "
        "if (((Get-Date) - (Get-Item -LiteralPath $hb).LastWriteTime).TotalSeconds -gt 300) { break }; "
        "if ((Get-Date) -gt $end) { break } }; "
        "$null = $k::SetThreadExecutionState([uint32]2147483648)" % (hb, max_hours)
    )


def estimate_hours(n_scenarios: int, repeats: int, planners: int = 2, box_arms: bool = False) -> float:
    cells = n_scenarios * planners
    seconds = ab_matrix.estimate_seconds(cells, repeats) + 300.0  # + the live check
    if box_arms:
        seconds += ab_matrix.estimate_seconds(3, 10)
    return seconds / 3600.0


def read_matrix_abort(matrix_dir: str) -> Optional[str]:
    """The `aborted` reason ab_matrix wrote into matrix_state.json, if any."""
    try:
        with open(os.path.join(matrix_dir, "matrix_state.json"), "r", encoding="utf-8") as f:
            return json.load(f).get("aborted")
    except (OSError, ValueError, AttributeError):
        return None


class State:
    """campaign_state.json: which stages are done, and the settings the campaign started with."""

    def __init__(self, path: str) -> None:
        self.path = path
        self.data = {"stages": {}, "finished": False}  # type: Dict[str, Any]
        try:
            with open(path, "r", encoding="utf-8") as f:
                loaded = json.load(f)
            if isinstance(loaded, dict):
                self.data.update(loaded)
        except (OSError, ValueError):
            pass

    def done(self, stage: str) -> bool:
        return self.data["stages"].get(stage, {}).get("status") == "done"

    def mark(self, stage: str, status: str, **info: Any) -> None:
        entry = self.data["stages"].setdefault(stage, {})
        entry.update(info)
        entry["status"] = status
        entry["at"] = datetime.datetime.now().isoformat(timespec="seconds")
        self.save()

    def save(self) -> None:
        tmp = self.path + ".tmp"
        with open(tmp, "w", encoding="utf-8") as f:
            json.dump(self.data, f, indent=2)
        os.replace(tmp, self.path)


def resolve_campaign_dir(root: str, resume: Optional[str], new: bool, now: Callable[[], datetime.datetime] = datetime.datetime.now) -> Tuple[str, bool]:
    """(campaign folder, resumed?). Without --new the latest unfinished campaign is resumed."""
    root = os.path.expanduser(root)
    if resume:
        return os.path.expanduser(resume), True
    latest = os.path.join(root, "latest_campaign.txt")
    if not new and os.path.exists(latest):
        try:
            with open(latest, "r", encoding="utf-8") as f:
                last = f.read().strip()
            if last and os.path.isdir(last) and not State(os.path.join(last, "campaign_state.json")).data.get("finished"):
                return last, True
        except OSError:
            pass
    return os.path.join(root, now().strftime("%Y%m%d_%H%M%S")), False


# ---------------- keep awake ----------------

class KeepAwake:
    """Holds Windows awake from WSL through a helper powershell.exe; a heartbeat file decides how long it lives."""

    def __init__(self, campaign_dir: str, logger: Any, max_hours: float = 24.0,
                 popen: Callable[..., Any] = subprocess.Popen, shell: Callable[..., Any] = ab_matrix._shell) -> None:
        self.hb = os.path.join(campaign_dir, "keepawake.heartbeat")
        self.logger = logger
        self.max_hours = max_hours
        self.popen = popen
        self.shell = shell
        self.proc = None  # type: Any
        self._stop = threading.Event()
        self._thread = None  # type: Optional[threading.Thread]

    def start(self) -> bool:
        with open(self.hb, "w", encoding="utf-8") as f:
            f.write(str(time.time()))
        rc, win = self.shell(["wslpath", "-w", self.hb])
        if rc != 0 or not win.strip():
            self.logger.log("Keep-awake: wslpath failed (%s); the PC may sleep. Set Sleep to Never by hand." % win.strip())
            return False
        try:
            self.proc = self.popen(["powershell.exe", "-NoProfile", "-NonInteractive", "-Command",
                                    keep_awake_script(win.strip().splitlines()[-1], self.max_hours)],
                                   stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        except OSError as exc:
            self.logger.log("Keep-awake: powershell.exe not reachable (%s); the PC may sleep." % exc)
            return False
        self._thread = threading.Thread(target=self._beat, daemon=True)
        self._thread.start()
        self.logger.log("Keep-awake: on (Windows will not sleep or turn the screen off while this runs; no setting changed)")
        return True

    def _beat(self) -> None:
        while not self._stop.wait(HEARTBEAT_S):
            try:
                os.utime(self.hb, None)
            except OSError:
                pass

    def stop(self) -> None:
        self._stop.set()
        try:
            os.remove(self.hb)  # the helper sees it within 30 s, clears the flag and exits
        except OSError:
            pass
        self.logger.log("Keep-awake: released")


# ---------------- the campaign ----------------

class Campaign:
    def __init__(self, args: argparse.Namespace, campaign_dir: str, resumed: bool,
                 runner: Any = None, call: Optional[Callable[..., int]] = None,
                 clock: Callable[[], float] = time.time, keep_awake: Any = None) -> None:
        self.args = args
        self.dir = campaign_dir
        self.resumed = resumed
        self.runner = runner or ab_batch.Runner()
        self.call = call or self._call
        self.clock = clock
        os.makedirs(self.dir, exist_ok=True)
        self.logger = ab_batch.TeeLogger(os.path.join(self.dir, "campaign.log"))
        self.state = State(os.path.join(self.dir, "campaign_state.json"))
        self.keep_awake = keep_awake
        self.interrupted = False
        self.child = None  # type: Any

    def path(self, *parts: str) -> str:
        return os.path.join(self.dir, *parts)

    def log(self, msg: str) -> None:
        self.logger.log(msg)

    def action(self, msg: str) -> None:
        """The one line the person has to act on."""
        self.log("\n>>> ACTION: " + msg)

    def _call(self, cmd: List[str], log_path: Optional[str] = None) -> int:
        """Runs a command to the end; its output goes to the console, campaign.log and log_path."""
        self.log("$ " + " ".join(cmd))
        extra = open(log_path, "a", encoding="utf-8") if log_path else None
        try:
            proc = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, bufsize=1,
                                    env=dict(os.environ, PYTHONUNBUFFERED="1"))
            self.child = proc
            for line in proc.stdout:
                self.logger.log(line.rstrip("\n"))
                if extra:
                    extra.write(line)
            return proc.wait()
        finally:
            self.child = None
            if extra:
                extra.close()

    def py(self, script: str, *argv: str) -> List[str]:
        return [sys.executable, "-u", os.path.join(SCRIPT_DIR, script)] + list(argv)

    # -- stages --
    def stage_archive(self) -> int:
        moved = archive_stale_csvs(ARCHIVE_ROOTS, ab_run.CSV_COLUMNS, datetime.datetime.now().strftime("%Y%m%d_%H%M%S"))
        for m in moved:
            self.log("Archived an old CSV (another header): %s" % m)
        if not moved:
            self.log("No old CSV to archive.")
        self.state.mark("archive", "done", moved=moved)
        return EXIT_OK

    def wait_for_unity(self, procs: List[Any]) -> bool:
        t0 = self.clock()
        hinted = False
        while self.clock() - t0 < self.args.play_wait_s and not self.interrupted:
            if self.runner.is_ros_master_up():
                nodes = self.runner.get_ros_nodes()
                pubs = self.runner.get_system_state() or {}
                if any("unity_endpoint" in n for n in nodes) and any("unity_endpoint" in p for p in pubs.get("/clock", [])):
                    self.log("Unity is connected (/clock from the TCP endpoint).")
                    return True
            if not hinted and self.clock() - t0 >= PLAY_HINT_AFTER_S:
                self.action("press Play in Unity (scene Warehouse.unity). Waiting up to %.0f min; nothing else to do." % (
                    self.args.play_wait_s / 60.0))
                hinted = True
            self.runner.sleep(2.0)
        return False

    def stage_live_check(self) -> int:
        out = self.path("live_check")
        os.makedirs(out, exist_ok=True)
        if self.runner.is_ros_master_up():
            self.action("a ROS stack is already running (Unity menu 1 or start_ros.bat). Stop it with Unity menu "
                        "'3. Clean Stop All ROS', then run run_all.bat again.")
            return EXIT_ACTION
        bring_log = open(os.path.join(out, "bringup.log"), "a", encoding="utf-8")
        cmd = ["roslaunch", "warehouse_bringup", "bringup.launch", "rviz:=false", "nav:=false"]
        self.log("Starting the ROS stack for the live check: " + " ".join(cmd))
        procs = [self.runner.popen(cmd, stdout=bring_log, stderr=subprocess.STDOUT,
                                   preexec_fn=os.setsid if hasattr(os, "setsid") else None)]
        try:
            if not self.wait_for_unity(procs):
                if self.interrupted:
                    return EXIT_INTERRUPTED
                self.action("Unity did not connect: press Play in Unity (scene Warehouse.unity), then run run_all.bat again.")
                return EXIT_ACTION
            self.runner.sleep(5.0)  # the first /map and /scan
            rc = self.call(self.py("fingerprint_probe.py", "--scenario", "S-00c", "--seed", "0", "--repeats", "3", "--out", out),
                           os.path.join(out, "fingerprint.log"))
            if rc != 0:
                self.action("Unity did not answer the seeded reset 'S-00c?seed=0'. Let Unity finish compiling (no spinner "
                            "bottom right), press Play again, then run run_all.bat again.")
                return EXIT_ACTION
            box_rc = self.call(self.py("fingerprint_probe.py", "--scenario", "S-04", "--seed", "0", "--box", "--repeats", "1",
                                       "--out", os.path.join(out, "box_on")), os.path.join(out, "box_on.log"))
            box_ok = box_rc == 0
            if not box_ok:
                self.log("WARN: Unity refused 'S-04?seed=0&box=on': the C# of ADR-023 is not compiled. The main matrix does not "
                         "need it; the box arms are skipped.")
            layout_rc = self.call(self.py("layout_check.py", "--out", os.path.join(out, "layout_report.json")),
                                  os.path.join(out, "layout_check.log"))
            if layout_rc != 0:
                self.log("WARN: the layout check on the live /map found problems (see live_check/layout_report.json); the "
                         "matrix runs anyway and the report says which scenarios are affected.")
            self.state.mark("live_check", "done", box_on_supported=box_ok, layout_ok=layout_rc == 0)
            return EXIT_OK
        finally:
            ab_batch.cleanup_group(self.runner, procs, self.logger)
            bring_log.close()

    def matrix_cmd(self, out_dir: str, box_arms: bool = False) -> List[str]:
        cmd = self.py("ab_matrix.py", "--dir", out_dir, "--held-awake",
                      "--layout-report", self.path("live_check", "layout_report.json"))
        if box_arms:
            return cmd + ["--box-arms"]
        cmd += ["--scenarios", ",".join(self.args.scenario_list), "--repeats", str(self.args.repeats)]
        if self.args.dry:
            cmd.append("--dry")
        if self.args.strict:
            cmd.append("--strict")
        if getattr(self.args, "interaction", "rules") != "rules":
            cmd += ["--interaction", self.args.interaction]   # ADR-044: the same campaign with the manoeuvre planner
        return cmd

    def stage_matrix(self, name: str = "matrix", box_arms: bool = False) -> int:
        out_dir = self.path(name)
        self.state.mark(name, "running", dir=out_dir)
        rc = self.call(self.matrix_cmd(out_dir, box_arms), self.path("%s.log" % name))
        if self.interrupted or rc == 130:
            return EXIT_INTERRUPTED
        if rc == 1:
            reason = read_matrix_abort(out_dir) or "its preflight failed (see %s.log)" % name
            if "Unity" in str(reason):
                self.action("Unity stopped answering: press Play in Unity, then run run_all.bat again (it resumes).")
            else:
                self.action("the %s stopped: %s. Fix it, then run run_all.bat again (it resumes)." % (name, reason))
            self.state.mark(name, "stopped", exit_code=rc, reason=str(reason))
            return EXIT_ACTION
        self.state.mark(name, "done", exit_code=rc, complete=rc == 0)
        if rc == 2:
            self.log("Some cells have fewer than N counted runs after the top-ups; the analysis says which.")
        return EXIT_OK

    def stage_analysis(self) -> int:
        script = os.path.join(SCRIPT_DIR, "ab_analyze.py")
        if not os.path.exists(script):
            self.log("ab_analyze.py is not there yet: analysis skipped.")
            return EXIT_OK
        cmd = self.py("ab_analyze.py", self.path("matrix"), "--out", self.path("analysis"),
                      "--live-check", self.path("live_check"))
        if self.state.done("box_arms"):
            cmd += ["--box-arms", self.path("matrix_box_arms")]
        rc = self.call(cmd, self.path("analysis.log"))
        self.state.mark("analysis", "done" if rc == 0 else "failed", exit_code=rc)
        return EXIT_OK if rc == 0 else EXIT_FAILED

    def stage_deck(self) -> int:
        script = os.path.join(SCRIPT_DIR, "build_deck.py")
        if not os.path.exists(script):
            self.log("build_deck.py is not there yet: deck skipped.")
            return EXIT_OK
        rc = self.call(self.py("build_deck.py", self.path("analysis"), "--out", self.path("deck", "M3_benchmark.pptx")),
                       self.path("deck.log"))
        self.state.mark("deck", "done" if rc == 0 else "failed", exit_code=rc)
        return EXIT_OK if rc == 0 else EXIT_FAILED

    # -- the whole thing --
    def run(self) -> int:
        a = self.args
        self.log("=== Milestone 3 campaign %s: %s ===" % ("resumed" if self.resumed else "started", self.dir))
        self.log("Scenarios: %s; planners: astar, dstar; N=%d%s%s. Estimated %.1f h." % (
            ", ".join(a.scenario_list), a.repeats, " (dry: 3 runs per cell)" if a.dry else "",
            "; people passed by the manoeuvre planner (ADR-044)" if getattr(a, "interaction", "rules") != "rules" else "",
            estimate_hours(len(a.scenario_list), 3 if a.dry else a.repeats, box_arms=a.box_arms)))
        self.state.data.setdefault("settings", {
            "scenarios": a.scenario_list, "repeats": a.repeats, "dry": a.dry, "box_arms": a.box_arms, "strict": a.strict,
            "interaction": getattr(a, "interaction", "rules")})
        self.state.save()
        try:
            with open(os.path.join(os.path.dirname(self.dir), "latest_campaign.txt"), "w", encoding="utf-8") as f:
                f.write(self.dir + "\n")
        except OSError:
            pass
        if self.keep_awake:
            self.keep_awake.start()
        try:
            steps = [("archive", self.stage_archive)]
            if not a.skip_live_check:
                steps.append(("live_check", self.stage_live_check))
            steps.append(("matrix", lambda: self.stage_matrix("matrix")))
            if a.box_arms:
                steps.append(("box_arms", lambda: self.stage_box_arms()))
            steps += [("analysis", self.stage_analysis), ("deck", self.stage_deck)]
            for name, fn in steps:
                if self.interrupted:
                    break
                if self.state.done(name) and name not in ("analysis", "deck"):
                    self.log("Stage %s: already done, skipped." % name)
                    continue
                self.log("\n=== Stage: %s ===" % name)
                rc = fn()
                if rc != EXIT_OK:
                    if rc == EXIT_INTERRUPTED or self.interrupted:
                        self.log("Interrupted. Run run_all.bat again to resume this campaign.")
                        return EXIT_INTERRUPTED
                    self.log("Stopped at stage %s. Run run_all.bat again to resume once it is fixed." % name)
                    return rc
            if self.interrupted:
                self.log("Interrupted. Run run_all.bat again to resume this campaign.")
                return EXIT_INTERRUPTED
            self.state.data["finished"] = True
            self.state.save()
            self.print_conclusion()
            return EXIT_OK
        finally:
            if self.keep_awake:
                self.keep_awake.stop()
            self.logger.close()

    def stage_box_arms(self) -> int:
        if not self.state.data["stages"].get("live_check", {}).get("box_on_supported", True):
            self.log("Box arms skipped: Unity does not support box=on (compile the C# of ADR-023 first).")
            self.state.mark("box_arms", "skipped")
            return EXIT_OK
        rc = self.stage_matrix("matrix_box_arms", box_arms=True)
        if rc == EXIT_OK:
            self.state.mark("box_arms", "done", dir=self.path("matrix_box_arms"))
        return rc

    def print_conclusion(self) -> None:
        rec = self.path("analysis", "recommendation.json")
        try:
            with open(rec, "r", encoding="utf-8") as f:
                r = json.load(f)
            self.log("\n=== Conclusion ===\n%s (confidence: %s)\n%s" % (r.get("headline"), r.get("confidence"), r.get("summary", "")))
        except (OSError, ValueError):
            self.log("\n=== Done ===")
        self.log("Report: %s" % self.path("analysis", "report.md"))
        self.log("Deck:   %s" % self.path("deck", "M3_benchmark.pptx"))
        self.log("Folder: %s" % self.dir)


def parse_args(argv: Optional[Sequence[str]] = None) -> argparse.Namespace:
    p = argparse.ArgumentParser(description="The whole milestone 3 campaign in one command (ADR-025)")
    p.add_argument("--new", action="store_true", help="Start a new campaign even if the last one is unfinished")
    p.add_argument("--resume", default=None, metavar="DIR", help="Resume this campaign folder")
    p.add_argument("--core", action="store_true", help="Only the core scenarios (%s)" % ", ".join(ab_matrix.DEFAULT_SCENARIOS))
    p.add_argument("--scenarios", default=None, help="Comma separated (default: all ten dynamic scenarios)")
    p.add_argument("--repeats", type=int, default=20, help="Counted runs per cell (default: 20)")
    p.add_argument("--dry", action="store_true", help="3 runs per cell, no top-ups: a check of the whole chain (about 1 h)")
    p.add_argument("--box-arms", action="store_true", help="Also run the three S-04 box arms (A* only, N=10, about 35 min)")
    p.add_argument("--strict", action="store_true", help="env_dirty runs are invalid (ADR-021); default: flagged and kept")
    p.add_argument("--interaction", choices=["rules", "manoeuvre"], default="rules",
                   help="How people are passed: rules (ADR-042, default) or manoeuvre (ADR-044)")
    p.add_argument("--skip-live-check", action="store_true", help="Skip stage 2 (not recommended)")
    p.add_argument("--no-keep-awake", action="store_true", help="Do not hold Windows awake")
    p.add_argument("--play-wait-s", type=float, default=PLAY_WAIT_S, help="How long to wait for Unity Play (default: 900)")
    p.add_argument("--root", default=DEFAULT_ROOT, help="Where campaign folders go (default: ~/ab_campaign)")
    p.add_argument("--analyze-only", default=None, metavar="CAMPAIGN_DIR", help="Only redo analysis and deck of a campaign")
    args = p.parse_args(argv)
    if args.scenarios:
        args.scenario_list = [s.strip() for s in args.scenarios.split(",") if s.strip()]
    else:
        args.scenario_list = list(ab_matrix.DEFAULT_SCENARIOS if args.core else ab_matrix.ALL_SCENARIOS)
    return args


def main(argv: Optional[Sequence[str]] = None) -> int:
    args = parse_args(argv)
    if args.analyze_only:
        c = Campaign(args, os.path.expanduser(args.analyze_only), True)
        try:
            rc = c.stage_analysis()
            return rc if rc else c.stage_deck()
        finally:
            c.logger.close()
    campaign_dir, resumed = resolve_campaign_dir(args.root, args.resume, args.new)
    if resumed and os.path.exists(os.path.join(campaign_dir, "campaign_state.json")):
        saved = State(os.path.join(campaign_dir, "campaign_state.json")).data.get("settings")
        if saved:  # a resumed campaign keeps its own settings
            args.scenario_list, args.repeats = saved["scenarios"], saved["repeats"]
            args.dry, args.box_arms, args.strict = saved["dry"], saved["box_arms"], saved["strict"]
            args.interaction = saved.get("interaction", "rules")   # campaigns from before ADR-044 used the rules
    os.makedirs(campaign_dir, exist_ok=True)
    keep = None if args.no_keep_awake else KeepAwake(campaign_dir, None)
    campaign = Campaign(args, campaign_dir, resumed, keep_awake=keep)
    if keep:
        keep.logger = campaign.logger

    def on_signal(_signum: int, _frame: Any) -> None:
        campaign.interrupted = True
        if campaign.child is not None:
            try:
                campaign.child.send_signal(signal.SIGINT)  # ab_matrix stops its attempt cleanly and writes its report
            except OSError:
                pass

    old_int = signal.signal(signal.SIGINT, on_signal)
    old_term = signal.signal(signal.SIGTERM, on_signal)
    try:
        return campaign.run()
    finally:
        signal.signal(signal.SIGINT, old_int)
        signal.signal(signal.SIGTERM, old_term)


if __name__ == "__main__":
    sys.exit(main())
