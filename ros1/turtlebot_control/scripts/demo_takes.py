#!/usr/bin/env python3
"""ADR-070: record the demo video's takes from a committed take list, every take logged and kept.

    python3 scripts/demo_takes.py [--takes config/demo_takes.csv] [--out ~/demo] [--caption <file>] [--from K]
                                  [--bag] [--no-probe] [--dry]

For each row of the take list (act, scenario, mix, seed, note), in order:
1. writes the OBS caption file: "S-04 | mix realistic | seed 8101 | 1x, uncut | take 7 of 32 | <note>";
2. starts the avatar probe's recorder (scripts/avatar_probe.py --record <out>/probe/take_NN.jsonl) and, with --bag, a
   rosbag of the robot's own topics (for an RViz replay);
3. runs ab_run.py for that one take, exactly as a benchmark run: the same reset message, settle, goal and leg result,
   one row in <out>/demo_runs.csv (the evidence source, decided 2026-11-09);
4. stops the recorders (SIGINT to the processes it started, nothing else), appends one row to <out>/takes.csv and
   shows the result in the caption for --hold seconds.

Resume: takes already in takes.csv are skipped, unless --from K says where to start (a repeated take keeps both rows).
Unity must be in Play and the ROS stack up (Unity menu 1 or start_ros.bat) before this starts. Point --caption at a
Windows folder (e.g. /mnt/c/Users/<you>/Videos/caption.txt) so an OBS Text source can read it.

The logic is pure functions (tested in test/test_demo_takes.py without ROS); main() only runs processes and files.
"""
import argparse
import csv
import datetime
import io
import os
import signal
import subprocess
import sys
import time
from typing import Any, Dict, Iterable, List, Optional, Sequence

import ab_run

HERE = os.path.dirname(os.path.abspath(__file__))
DEFAULT_TAKES = os.path.normpath(os.path.join(HERE, "..", "config", "demo_takes.csv"))
TAKE_FIELDS = ("act", "scenario", "mix", "seed", "note")
MIXES = ("realistic", "stress", "blind")
LABEL = "demo"
TAKES_COLUMNS = (["take", "of", "act", "scenario", "mix", "seed", "note", "outcome", "invalid_reason",
                  "sim_time_to_goal_s", "collisions", "collisions_npc"] + list(ab_run.CLASS_COLUMNS.values())
                 + ["npc_min_gap_m", "worker_classes", "run_id", "probe", "bag", "started_at", "ended_at"])
# The robot's own topics, for an RViz replay of a take; ground truth comes from the probe's record, not the bag.
BAG_TOPICS = ("/clock", "/tf", "/tf_static", "/map", "/scan", "/robot/pose", "/odom", "/cmd_vel", "/planned_path",
              "/sim/collision", "/sim/reset_scenario", "/nav/leg_result")


# ---------------- pure core ----------------

def load_takes(text: str) -> List[Dict[str, Any]]:
    """The take list: a CSV with the header act,scenario,mix,seed,note; lines starting with # are comments. Each take
    gets its number "take" (1..n, file order); "seed" is an int or None and "mix" a string or None. Raises ValueError on
    a malformed row (unknown mix, bad seed, a mix without a seed)."""
    lines = [ln for ln in text.splitlines() if ln.strip() and not ln.lstrip().startswith("#")]
    reader = csv.DictReader(io.StringIO("\n".join(lines)))
    if reader.fieldnames is None or tuple(f.strip() for f in reader.fieldnames) != TAKE_FIELDS:
        raise ValueError("the take list needs the header %s, got %s" % (",".join(TAKE_FIELDS), reader.fieldnames))
    takes = []
    for k, row in enumerate(reader, start=1):
        scenario = (row.get("scenario") or "").strip()
        mix = (row.get("mix") or "").strip() or None
        seed_text = (row.get("seed") or "").strip()
        if not scenario:
            raise ValueError("take %d: no scenario" % k)
        if mix is not None and mix not in MIXES:
            raise ValueError("take %d: mix must be one of %s, got %r" % (k, ", ".join(MIXES), mix))
        seed = None
        if seed_text:
            try:
                seed = int(seed_text)
            except ValueError:
                raise ValueError("take %d: seed must be an integer, got %r" % (k, seed_text))
            if seed < 1:
                raise ValueError("take %d: seed must be >= 1 (ab_run's seed base is seed - 1)" % k)
        if mix is not None and seed is None:
            raise ValueError("take %d: a mix needs a seed" % k)
        takes.append({"take": k, "act": (row.get("act") or "").strip(), "scenario": scenario, "mix": mix, "seed": seed,
                      "note": (row.get("note") or "").strip()})
    if not takes:
        raise ValueError("the take list has no takes")
    return takes


def check_takes(takes: Sequence[Dict[str, Any]], config: Dict[str, Any], is_spec) -> List[str]:
    """Problems with the take list against scenarios.yaml: unknown scenario, a seed on a scenario without workers (it
    takes only the plain reset), or no seed on one with workers. `is_spec(config, scenario)` is
    scenario_spec.is_spec_scenario."""
    problems = []
    for t in takes:
        sid = t["scenario"]
        if sid not in config.get("scenarios", {}):
            problems.append("take %d: unknown scenario %s" % (t["take"], sid))
        elif t["seed"] is not None and not is_spec(config, sid):
            problems.append("take %d: %s has no workers, so it takes no seed" % (t["take"], sid))
        elif t["seed"] is None and is_spec(config, sid):
            problems.append("take %d: %s has workers; give it a seed so the take can be re-run" % (t["take"], sid))
    return problems


def caption(take: Dict[str, Any], n: int, result: Optional[str] = None) -> str:
    """The OBS caption of a take: scenario, mix, seed, film rate and "uncut", take k of n, then its note and result."""
    parts = [take["scenario"]]
    if take["seed"] is None:
        parts.append("plain reset")
    else:
        parts.append("mix %s" % (take["mix"] or "none (scripted)"))
        parts.append("seed %d" % take["seed"])
    parts += ["1x, uncut", "take %d of %d" % (take["take"], n)]
    if take.get("note"):
        parts.append(take["note"])
    text = " | ".join(parts)
    if result:
        text += "\n" + result
    return text


def ab_run_command(take: Dict[str, Any], python: str, ab_run_path: str, goal: Sequence[float], out_dir: str,
                   settle_s: float, timeout_s: float, label: str = LABEL) -> List[str]:
    """The ab_run.py command of one take: one run (--repeats 1), and for a seeded take --seed-base seed - 1 with
    --first-index 1, so ab_run's seed (seed base + run index) is the take's seed."""
    cmd = [python, ab_run_path, "--scenario", take["scenario"], "--goal", str(goal[0]), str(goal[1]),
           "--repeats", "1", "--settle", str(settle_s), "--timeout", str(timeout_s), "--out", out_dir, "--label", label]
    if take["seed"] is not None:
        cmd += ["--seed-base", str(take["seed"] - 1), "--first-index", "1"]
    if take["mix"]:
        cmd += ["--mix", take["mix"]]
    return cmd


def result_text(row: Optional[Dict[str, Any]]) -> str:
    """One line for the caption after a take: outcome, time and worker contacts by class."""
    if not row:
        return "result: no ab_run row (see the log)"
    out = "result: %s" % (row.get("outcome") or "?")
    t = row.get("sim_time_to_goal_s")
    if t not in (None, ""):
        try:
            out += " in %.1f s" % float(t)
        except ValueError:
            pass
    n = row.get("collisions_npc")
    out += ", worker contacts %s" % ("?" if n in (None, "") else n)
    split = ["%s %s" % (cls, row.get(col)) for cls, col in ab_run.CLASS_COLUMNS.items() if str(row.get(col) or "0") != "0"]
    if split:
        out += " (" + ", ".join(split) + ")"
    if row.get("invalid_reason"):
        out += ", INVALID: %s" % row["invalid_reason"]
    return out


def takes_row(take: Dict[str, Any], n: int, row: Optional[Dict[str, Any]], probe: str, bag: str, started_at: str,
              ended_at: str) -> Dict[str, Any]:
    """The takes.csv row of one take: the take list's fields, then ab_run's result (blank without a row)."""
    out = {c: "" for c in TAKES_COLUMNS}
    out.update({"take": take["take"], "of": n, "act": take["act"], "scenario": take["scenario"], "mix": take["mix"] or "",
                "seed": "" if take["seed"] is None else take["seed"], "note": take["note"], "probe": probe, "bag": bag,
                "started_at": started_at, "ended_at": ended_at})
    if row:
        for c in ("outcome", "invalid_reason", "sim_time_to_goal_s", "collisions", "collisions_npc", "npc_min_gap_m",
                  "worker_classes", "run_id") + tuple(ab_run.CLASS_COLUMNS.values()):
            out[c] = row.get(c, "")
    else:
        out["outcome"] = "no_row"
    return out


def done_takes(rows: Iterable[Dict[str, Any]]) -> set:
    """Take numbers already recorded in takes.csv."""
    done = set()
    for r in rows:
        try:
            done.add(int(r.get("take")))
        except (TypeError, ValueError):
            continue
    return done


def takes_to_run(takes: Sequence[Dict[str, Any]], done: set, start: Optional[int]) -> List[Dict[str, Any]]:
    """With --from K: every take from K on (recorded or not). Without: the takes not yet in takes.csv."""
    if start is not None:
        return [t for t in takes if t["take"] >= start]
    return [t for t in takes if t["take"] not in done]


def take_file(out_dir: str, kind: str, take: Dict[str, Any], ext: str, stamp: str) -> str:
    """<out>/<kind>/take_07_S-04_8101_<stamp>.<ext>: one file per attempt, never overwritten."""
    seed = "plain" if take["seed"] is None else str(take["seed"])
    return os.path.join(out_dir, kind, "take_%02d_%s_%s_%s.%s" % (take["take"], take["scenario"], seed, stamp, ext))


# ---------------- thin wrapper: processes and files ----------------

def _read_csv(path: str) -> List[Dict[str, str]]:
    if not os.path.exists(path) or os.path.getsize(path) == 0:
        return []
    with open(path, newline="", encoding="utf-8") as f:
        return list(csv.DictReader(f))


def _append_row(path: str, row: Dict[str, Any]) -> None:
    new = not os.path.exists(path) or os.path.getsize(path) == 0
    with open(path, "a", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=TAKES_COLUMNS)
        if new:
            w.writeheader()
        w.writerow(row)


def _write_caption(path: str, text: str) -> None:
    tmp = path + ".tmp"
    with open(tmp, "w", encoding="utf-8") as f:
        f.write(text + "\n")
    os.replace(tmp, path)   # OBS never reads a half-written file


def _start(cmd: List[str], log_path: str) -> subprocess.Popen:
    with open(log_path, "a", encoding="utf-8") as log:   # the child keeps its own copy of the file
        return subprocess.Popen(cmd, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)


def _signal_group(proc: subprocess.Popen, sig: int) -> None:
    """A signal to the process group of a process this script started in its own session: `rosbag record` runs the
    recorder as a child process, which closes the bag only when it gets the SIGINT itself."""
    try:
        os.killpg(os.getpgid(proc.pid), sig)
    except (ProcessLookupError, PermissionError, AttributeError):
        proc.send_signal(sig)


def _stop(proc: Optional[subprocess.Popen], wait_s: float = 10.0) -> None:
    """SIGINT to a process this script started (rosbag and rospy close their files on it), then SIGTERM if it hangs.
    Only its own children, never a kill by name."""
    if proc is None or proc.poll() is not None:
        return
    _signal_group(proc, signal.SIGINT)
    try:
        proc.wait(timeout=wait_s)
    except subprocess.TimeoutExpired:
        _signal_group(proc, signal.SIGTERM)
        try:
            proc.wait(timeout=5.0)
        except subprocess.TimeoutExpired:
            proc.kill()


def parse_args(argv: Optional[Sequence[str]] = None) -> argparse.Namespace:
    p = argparse.ArgumentParser(description="Record the demo takes of a committed take list (ADR-070).")
    p.add_argument("--takes", default=DEFAULT_TAKES, help="take list CSV (default: config/demo_takes.csv)")
    p.add_argument("--out", default="~/demo", help="output folder (default: ~/demo)")
    p.add_argument("--caption", default=None, help="caption file for OBS (default: <out>/caption.txt)")
    p.add_argument("--from", dest="start", type=int, default=None, help="start at take K, recorded or not")
    p.add_argument("--settle", type=float, default=7.0, help="ab_run settle time, sim s (default 7)")
    p.add_argument("--timeout", type=float, default=None, help="ab_run leg timeout, sim s (default: the scenario's)")
    p.add_argument("--hold", type=float, default=4.0, help="wall seconds the result stays in the caption (default 4)")
    p.add_argument("--bag", action="store_true", help="also record a rosbag of the robot's topics per take")
    p.add_argument("--no-probe", action="store_true", help="do not record the avatar probe per take")
    p.add_argument("--dry", action="store_true", help="check the take list and print the commands; run nothing")
    return p.parse_args(argv)


def main(argv: Optional[Sequence[str]] = None) -> int:
    args = parse_args(argv)
    with open(args.takes, encoding="utf-8") as f:
        takes = load_takes(f.read())
    spec = ab_run.load_scenario_spec()
    config = spec.load_config()
    problems = check_takes(takes, config, spec.is_spec_scenario)
    if problems:
        print("take list refused:\n  " + "\n  ".join(problems), file=sys.stderr)
        return 2
    out_dir = os.path.expanduser(args.out)
    for sub in ("", "probe", "bag", "log"):
        os.makedirs(os.path.join(out_dir, sub), exist_ok=True)
    caption_path = os.path.expanduser(args.caption) if args.caption else os.path.join(out_dir, "caption.txt")
    takes_csv = os.path.join(out_dir, "takes.csv")
    todo = takes_to_run(takes, done_takes(_read_csv(takes_csv)), args.start)
    n = len(takes)
    print("%d takes in the list, %d to run; results in %s" % (n, len(todo), takes_csv))
    runs_csv = os.path.join(out_dir, "%s_runs.csv" % LABEL)
    for take in todo:
        goal = spec.scenario_goal(config, take["scenario"])
        timeout = args.timeout or float(config["scenarios"][take["scenario"]].get("leg_timeout_s", 120.0))
        cmd = ab_run_command(take, sys.executable, os.path.join(HERE, "ab_run.py"), goal, out_dir, args.settle, timeout)
        stamp = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
        probe_path = "" if args.no_probe else take_file(out_dir, "probe", take, "jsonl", stamp)
        bag_path = take_file(out_dir, "bag", take, "bag", stamp) if args.bag else ""
        if args.dry:
            print("take %d: %s\n  caption: %s" % (take["take"], " ".join(cmd), caption(take, n).replace("\n", " / ")))
            continue
        _write_caption(caption_path, caption(take, n))
        log_path = take_file(out_dir, "log", take, "log", stamp)
        probe = _start([sys.executable, os.path.join(HERE, "avatar_probe.py"), "--record", probe_path], log_path) \
            if probe_path else None
        bag = _start(["rosbag", "record", "-O", bag_path] + list(BAG_TOPICS), log_path) if bag_path else None
        before = len(_read_csv(runs_csv))
        started = datetime.datetime.now().isoformat()
        print("take %d of %d: %s" % (take["take"], n, caption(take, n).splitlines()[0]))
        try:
            with open(log_path, "a", encoding="utf-8") as log:
                code = subprocess.call(cmd, stdout=log, stderr=subprocess.STDOUT)
        finally:
            _stop(probe)
            _stop(bag)
        rows = _read_csv(runs_csv)[before:]
        row = rows[-1] if rows else None
        if code != 0:
            print("  ab_run exited with %d (log %s)" % (code, log_path), file=sys.stderr)
        _append_row(takes_csv, takes_row(take, n, row, probe_path, bag_path, started, datetime.datetime.now().isoformat()))
        res = result_text(row)
        print("  " + res)
        _write_caption(caption_path, caption(take, n, res))
        time.sleep(max(0.0, args.hold))
    return 0


if __name__ == "__main__":
    sys.exit(main())
