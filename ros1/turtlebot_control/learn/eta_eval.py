"""ADR-075: task ETA with conformal P10-P90 ranges, by the rule fixed in the ADR before any judged run.

    python3 learn/eta_eval.py dev --stored docs/benchmark-data/20261127_adr068_judgement/runs.jsonl.gz --out DIR
        development only: features rebuilt from the seeds of stored base-arm GEN runs (old worker model), split by
        warehouse, the whole report on them
    python3 learn/eta_eval.py run --set train|cal --out DIR [--workers 3]
    python3 learn/eta_eval.py run --set test --judge --out DIR [--workers 3]        # touched once
        harness runs of the unchanged robot on the generated warehouses of the set, 4 situations x 3 mixes each;
        rows go to DIR/<set>.jsonl as they finish, a second call resumes
    python3 learn/eta_eval.py report --out DIR [--dev DIR_DEV/dev.jsonl]
        the judged report (train, cal, test of DIR) and the rule; with --dev also the shift check (a model fitted on the
        old-worker-model rows, scored on the judged test rows)
    python3 learn/eta_eval.py transfer --out DIR [--model FILE] --unity CSV_DIR [--unity CSV_DIR ...]
        [--harness-real STORED.jsonl.gz]
        the deployable model scored on the real warehouse's route: harness rows and Unity ab_run CSVs (reported apart,
        never used to recalibrate)
    python3 learn/eta_eval.py export --out DIR [--model-out config/eta_model.json]
        the shipped model (train fit, cal ranges) as JSON for scripts/eta_estimate.py

Plain Python and numpy; run inside WSL. The robot is never changed: every run is the default stack.
"""
import argparse
import copy
import csv
import glob
import gzip
import json
import math
import multiprocessing
import os
import subprocess
import sys
import time
from typing import Any, Dict, List, Optional, Sequence, Tuple

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, "..", "scripts"))
sys.path.insert(0, os.path.join(HERE, "..", "test"))
import eta_model as em  # noqa: E402
import realistic_cells as rc  # noqa: E402
from eta_estimate import EtaModel, path_features  # noqa: E402

# ---- fixed in ADR-075 before any judged run ----
SETS = {"train": range(18000, 18250), "cal": range(18500, 18625), "test": range(19000, 19125)}
PER_MAP = 4                       # situations per warehouse (benchmark_v2.situation, seed = map * 1000 + k)
MIXES = ("realistic", "stress", "blind")
ALPHA = 0.2                       # P10-P90
PRIMARY = ("deployable", "signed", True)   # feature set, conformal score, Mondrian by mix
COVER_MIN_PER_MIX = 0.72
COVER_POOLED = (0.74, 0.86)
OVERFIT_RATIO = 1.15              # test MAE at most this times the training MAE
R_SPLITS = 300                    # repeated re-splits of the calibration and test warehouses
DEV_SPLIT = (125, 63)             # development: warehouses for training and calibration, the rest test
DEV_SEED = 0
MODELS = ("rate", "length", "deployable", "oracle")
# ------------------------------------------------


def oracle_features(ws: Sequence[Dict[str, Any]]) -> Dict[str, float]:
    """What the worker generator knows and a real robot does not (ADR-075: an upper bound only)."""
    return {"n_workers": float(len(ws)), "n_stop": float(sum(1 for w in ws if w.get("kind") == "stop")),
            "dwell_s": float(sum(sum(max(0.0, float(p.get("dwell_s", 0.0))) for p in w["waypoints"]) for w in ws)),
            "n_nonreactive": float(sum(1 for w in ws if not w.get("reaction")))}


def features_for(seed: int, mix: str) -> Tuple[Dict[str, float], Any, List[Dict[str, Any]]]:
    import benchmark_v2 as bv
    site = bv.make_site(seed // 1000)
    ws = bv.situation(site, seed, mix)
    f = path_features(site.route)
    f.update(oracle_features(ws))
    return f, site, ws


def _dev_features(row: Dict[str, Any]) -> Dict[str, Any]:
    f, _site, _ws = features_for(int(row["seed"]), row["mix"])
    out = {k: row.get(k) for k in ("scenario", "seed", "mix", "ok", "why", "t", "stopped_s", "contacts", "classes")}
    out.update(f, map=int(row["seed"]) // 1000)
    return out


def run_task(task: Tuple[str, int, int, str]) -> Dict[str, Any]:
    """One harness run of the unchanged robot: (set, map seed, situation k, mix)."""
    import scenario_harness as sh
    name, mp, k, mix = task
    seed = mp * 1000 + k
    f, site, ws = features_for(seed, mix)
    res = sh.run("generated", seed, None, limit_s=60.0 + f["L"] / 0.26 * 2.0, workers=copy.deepcopy(ws), site=site)
    row = rc.row_of("GEN", seed, mix, ws, res)
    row.update(f, set=name, map=mp, k=k, max_worker_step_excess=res.get("max_worker_step_excess"))
    return row


def tasks(name: str) -> List[Tuple[str, int, int, str]]:
    return [(name, mp, k, m) for mp in SETS[name] for k in range(PER_MAP) for m in MIXES]


def load_jsonl(path: str) -> List[Dict[str, Any]]:
    if not os.path.exists(path):
        return []
    op = gzip.open if path.endswith(".gz") else open
    with op(path, "rt", encoding="utf-8") as fh:
        return [json.loads(line) for line in fh if line.strip()]


# ---------------- fitting and scoring ----------------

class Fitted:
    """One point model fitted on training rows: predict(rows) -> np.ndarray."""

    def __init__(self, name: str, rows: Sequence[Dict[str, Any]]) -> None:
        self.name = name
        y = np.array([r["t"] for r in rows], dtype=float)
        if name == "rate":
            self.features = ("L",)
            self.s_per_m = em.fit_rate(np.array([r["L"] for r in rows], dtype=float), y)
            self.beta = np.array([0.0, self.s_per_m])
        else:
            self.features = em.FEATURE_SETS[name]
            self.beta = em.fit_ols(em.design(rows, self.features), y)

    def predict(self, rows: Sequence[Dict[str, Any]]) -> np.ndarray:
        return em.design(rows, self.features) @ self.beta


def _y(rows):
    return np.array([r["t"] for r in rows], dtype=float)


def _mix(rows):
    return [r["mix"] for r in rows]


def ok_rows(rows: Sequence[Dict[str, Any]]) -> List[Dict[str, Any]]:
    """Legs that reached the goal: a failed leg has no ETA (its share is reported as the base rate)."""
    return [r for r in rows if r.get("ok") and r.get("t") is not None]


def evaluate(train: Sequence[Dict], cal: Sequence[Dict], test: Sequence[Dict], seed: int = 1) -> Dict[str, Any]:
    """Every model on train, cal and test (point metrics, overall and per mix), every range variant on train and test,
    the repeated re-splits of the primary, the paired warehouse bootstrap against the rate baseline, and the rule."""
    train, cal, test = ok_rows(train), ok_rows(cal), ok_rows(test)
    out = {"n": {"train": len(train), "cal": len(cal), "test": len(test)},
           "warehouses": {"train": len({r["map"] for r in train}), "cal": len({r["map"] for r in cal}),
                          "test": len({r["map"] for r in test})}, "models": {}}
    edges = em.terciles(np.array([r["L"] for r in train]))[1]
    fits = {m: Fitted(m, train) for m in MODELS}
    for m, fit in fits.items():
        rec = {"beta": [round(float(b), 4) for b in fit.beta], "features": list(fit.features), "point": {}, "ranges": {}}
        for part, rows in (("train", train), ("cal", cal), ("test", test)):
            y, p = _y(rows), fit.predict(rows)
            rec["point"][part] = em.point_metrics(y, p)
            for mx in MIXES:
                s = np.array([r["mix"] == mx for r in rows])
                if s.any():
                    rec["point"]["%s %s" % (part, mx)] = em.point_metrics(y[s], p[s])
        res_cal = _y(cal) - fit.predict(cal)
        for kind in ("signed", "absolute"):
            b = em.bands(res_cal, _mix(cal), ALPHA, kind)
            for mond in (False, True):
                key = "%s %s" % (kind, "mondrian" if mond else "pooled")
                r_out = {"bands": {k: [round(v[0], 3), round(v[1], 3)] for k, v in b.items()}}
                for part, rows in (("train", train), ("test", test)):
                    y, p = _y(rows), fit.predict(rows)
                    lo, hi = em.interval(p, _mix(rows), b, mond)
                    r_out[part] = em.interval_metrics(y, lo, hi, ALPHA)
                    for mx in MIXES:
                        s = np.array([r["mix"] == mx for r in rows])
                        if s.any():
                            r_out["%s %s" % (part, mx)] = em.interval_metrics(y[s], lo[s], hi[s], ALPHA)
                    if part == "test":
                        bins, _ = em.terciles(np.array([r["L"] for r in rows]), edges)
                        for t_ in range(3):
                            s = bins == t_
                            if s.any():
                                r_out["test L tercile %d" % t_] = em.interval_metrics(y[s], lo[s], hi[s], ALPHA)
                rec["ranges"][key] = r_out
        out["models"][m] = rec
    out["length_tercile_edges_m"] = [round(e, 2) for e in edges]
    # paired, by warehouse: |e_rate| - |e_deployable| on the test rows
    y = _y(test)
    gain = np.abs(y - fits["rate"].predict(test)) - np.abs(y - fits["deployable"].predict(test))
    mean, lo, hi = em.warehouse_bootstrap([r["map"] for r in test], gain, seed=seed)
    out["deployable_vs_rate"] = {"mae_gain_s": round(mean, 3), "ci95": [round(lo, 3), round(hi, 3)],
                                 "relative": round(mean / float(np.mean(np.abs(y - fits["rate"].predict(test)))), 3)}
    gain_o = np.abs(y - fits["deployable"].predict(test)) - np.abs(y - fits["oracle"].predict(test))
    mean, lo, hi = em.warehouse_bootstrap([r["map"] for r in test], gain_o, seed=seed)
    out["oracle_vs_deployable"] = {"mae_gain_s": round(mean, 3), "ci95": [round(lo, 3), round(hi, 3)]}
    out["resplits"] = resplits(train, cal, test, seed)
    out["rule"] = rule(out)
    return out


def resplits(train, cal, test, seed: int = 1, R: int = R_SPLITS) -> Dict[str, Any]:
    """The primary range over R random re-splits of the calibration and test warehouses (training fixed): how much
    the realised coverage moves from one calibration set to another (Angelopoulos and Bates 2021, section 3.3)."""
    feat, kind, mond = PRIMARY
    fit = Fitted(feat, train)
    pool = list(cal) + list(test)
    maps = np.array(sorted({r["map"] for r in pool}))
    n_cal = len({r["map"] for r in cal})
    y, p, mix = _y(pool), fit.predict(pool), np.array(_mix(pool))
    mp = np.array([r["map"] for r in pool])
    rng = np.random.RandomState(seed)
    cov, width, per = [], [], {m: [] for m in MIXES}
    for _ in range(R):
        m = maps.copy()
        rng.shuffle(m)
        c, t_ = np.isin(mp, m[:n_cal]), np.isin(mp, m[n_cal:])
        b = em.bands(y[c] - p[c], mix[c].tolist(), ALPHA, kind)
        lo, hi = em.interval(p[t_], mix[t_].tolist(), b, mond)
        ok = (y[t_] >= lo) & (y[t_] <= hi)
        cov.append(float(np.mean(ok)))
        width.append(float(np.mean(hi - lo)))
        for mx in MIXES:
            s = mix[t_] == mx
            if s.any():
                per[mx].append(float(np.mean(ok[s])))
    q = lambda a, x: round(float(np.percentile(a, x)), 3)   # noqa: E731
    return {"R": R, "coverage_mean": round(float(np.mean(cov)), 3), "coverage_5_95": [q(cov, 5), q(cov, 95)],
            "width_mean": round(float(np.mean(width)), 2),
            "per_mix": {mx: {"mean": round(float(np.mean(v)), 3), "5_95": [q(v, 5), q(v, 95)]} for mx, v in per.items() if v}}


def rule(out: Dict[str, Any]) -> Dict[str, Any]:
    feat, kind, mond = PRIMARY
    rec = out["models"][feat]
    rng_ = rec["ranges"]["%s %s" % (kind, "mondrian" if mond else "pooled")]
    per_mix = {mx: rng_.get("test %s" % mx, {}).get("coverage") for mx in MIXES}
    pooled = rng_["test"]["coverage"]
    r1 = all(v is not None and v >= COVER_MIN_PER_MIX for v in per_mix.values()) and \
        COVER_POOLED[0] <= pooled <= COVER_POOLED[1]
    ratio = rec["point"]["test"]["mae"] / rec["point"]["train"]["mae"]
    r3 = ratio <= OVERFIT_RATIO
    ci = out["deployable_vs_rate"]["ci95"]
    return {"coverage_per_mix": per_mix, "coverage_pooled": pooled, "R1_coverage": r1,
            "mae_test_over_train": round(ratio, 3), "R3_no_overfit": r3,
            "R2_beats_rate": ci[0] > 0.0, "ship": bool(r1 and r3)}


# ---------------- report ----------------

def _fmt(x, nd=2):
    return "-" if x is None or (isinstance(x, float) and not math.isfinite(x)) else ("%.*f" % (nd, x))


def markdown(rep: Dict[str, Any], title: str) -> str:
    L = ["# %s" % title, "",
         "Rows (legs that reached the goal): train %(train)d, cal %(cal)d, test %(test)d." % rep["n"] +
         " Warehouses: train %(train)d, cal %(cal)d, test %(test)d." % rep["warehouses"], ""]
    if "base_rate" in rep:
        L += ["Legs that did not reach the goal (no ETA): " + ", ".join(
            "%s %d of %d" % (k, v[0], v[1]) for k, v in rep["base_rate"].items()), ""]
    L += ["## Point estimate, training against held-out (split by warehouse)", "",
          "| Model | features | MAE train | MAE cal | MAE test | MAPE test | R2 train | R2 test | bias test (s) |",
          "|---|---|---|---|---|---|---|---|---|"]
    for m in MODELS:
        p = rep["models"][m]["point"]
        L.append("| %s | %s | %s | %s | %s | %s | %s | %s | %s |" % (
            m, ", ".join(rep["models"][m]["features"]), _fmt(p["train"]["mae"]), _fmt(p["cal"]["mae"]),
            _fmt(p["test"]["mae"]), _fmt(100 * p["test"]["mape"], 1) + " %", _fmt(p["train"]["r2"], 3),
            _fmt(p["test"]["r2"], 3), _fmt(p["test"]["bias"])))
    L += ["", "| Model | " + " | ".join("MAE train / test %s" % mx for mx in MIXES) + " |", "|---|---|---|---|"]
    for m in MODELS:
        p = rep["models"][m]["point"]
        L.append("| %s | %s |" % (m, " | ".join("%s / %s" % (_fmt(p.get("train %s" % mx, {}).get("mae")),
                                                              _fmt(p.get("test %s" % mx, {}).get("mae"))) for mx in MIXES)))
    d = rep["deployable_vs_rate"]
    o = rep["oracle_vs_deployable"]
    L += ["", "Deployable against the rate baseline on test, paired by warehouse: MAE %+.2f s (%.0f %%), 95 %% CI %.2f to %.2f." % (
        -d["mae_gain_s"], -100 * d["relative"], -d["ci95"][1], -d["ci95"][0]),
        "Oracle (generator knowledge, an upper bound) against deployable: MAE %+.2f s, 95 %% CI %.2f to %.2f." % (
        -o["mae_gain_s"], -o["ci95"][1], -o["ci95"][0]), "",
        "## P10-P90 ranges (alpha %.2f), training against held-out" % ALPHA, "",
        "| Model | range | coverage train | coverage test | below / above test | width test (s) | interval score test | test %s |" % " / ".join(MIXES),
        "|---|---|---|---|---|---|---|---|"]
    for m in MODELS:
        for key, r in rep["models"][m]["ranges"].items():
            L.append("| %s | %s | %s | %s | %s / %s | %s | %s | %s |" % (
                m, key, _fmt(r["train"]["coverage"], 3), _fmt(r["test"]["coverage"], 3), _fmt(r["test"]["below"], 3),
                _fmt(r["test"]["above"], 3), _fmt(r["test"]["width"], 1), _fmt(r["test"]["score"], 1),
                " / ".join(_fmt(r.get("test %s" % mx, {}).get("coverage"), 3) for mx in MIXES)))
    feat, kind, mond = PRIMARY
    pr = rep["models"][feat]["ranges"]["%s %s" % (kind, "mondrian" if mond else "pooled")]
    L += ["", "Primary range by planned length (tercile edges %s m from training): %s." % (
        rep["length_tercile_edges_m"], "; ".join("tercile %d coverage %s width %s s" % (
            t, _fmt(pr["test L tercile %d" % t]["coverage"], 3), _fmt(pr["test L tercile %d" % t]["width"], 1))
            for t in range(3) if "test L tercile %d" % t in pr)),
        "Primary bands (s, added to the estimate): " + "; ".join("%s [%+.1f, %+.1f]" % (k, v[0], v[1]) for k, v in pr["bands"].items()),
        ""]
    rs = rep["resplits"]
    L += ["Over %d re-splits of the calibration and test warehouses: coverage mean %.3f (5-95 %%: %.3f-%.3f), width %.1f s; %s." % (
        rs["R"], rs["coverage_mean"], rs["coverage_5_95"][0], rs["coverage_5_95"][1], rs["width_mean"],
        "; ".join("%s %.3f (%.3f-%.3f)" % (mx, v["mean"], v["5_95"][0], v["5_95"][1]) for mx, v in rs["per_mix"].items())), ""]
    if "shift" in rep:
        s = rep["shift"]
        L += ["## Shift: old worker model to corrected", "",
              "A model fitted and calibrated on the old-worker-model rows, scored on the judged test rows: MAE %s s "
              "(judged fit %s s); coverage %s (judged calibration %s); per mix %s." % (
                  _fmt(s["mae"]), _fmt(s["mae_judged"]), _fmt(s["coverage"], 3), _fmt(s["coverage_judged"], 3),
                  ", ".join("%s %s" % (k, _fmt(v, 3)) for k, v in s["per_mix"].items())), ""]
    ru = rep["rule"]
    L += ["## Rule (ADR-075)", "",
          "- R1 coverage: per mix %s (each >= %.2f), pooled %s (in %.2f-%.2f): **%s**" % (
              ", ".join("%s %s" % (k, _fmt(v, 3)) for k, v in ru["coverage_per_mix"].items()), COVER_MIN_PER_MIX,
              _fmt(ru["coverage_pooled"], 3), COVER_POOLED[0], COVER_POOLED[1], "pass" if ru["R1_coverage"] else "FAIL"),
          "- R3 no overfitting: test MAE / train MAE %.3f (at most %.2f): **%s**" % (
              ru["mae_test_over_train"], OVERFIT_RATIO, "pass" if ru["R3_no_overfit"] else "FAIL"),
          "- R2 (the claim only) deployable beats the rate baseline: **%s**" % ("yes" if ru["R2_beats_rate"] else "no"),
          "", "**%s**" % ("Ship the ETA with its range." if ru["ship"] else "Do not ship the range.")]
    return "\n".join(L) + "\n"


def dev_split(rows: Sequence[Dict[str, Any]]) -> Tuple[List, List, List]:
    maps = np.array(sorted({r["map"] for r in rows}))
    rng = np.random.RandomState(DEV_SEED)
    rng.shuffle(maps)
    a, b = DEV_SPLIT
    tr, ca = set(maps[:a].tolist()), set(maps[a:a + b].tolist())
    return ([r for r in rows if r["map"] in tr], [r for r in rows if r["map"] in ca],
            [r for r in rows if r["map"] not in tr and r["map"] not in ca])


def base_rate(rows: Sequence[Dict[str, Any]]) -> Dict[str, Tuple[int, int]]:
    out = {}
    for mx in MIXES:
        rs = [r for r in rows if r["mix"] == mx]
        if rs:
            out[mx] = (sum(1 for r in rs if not r.get("ok")), len(rs))
    return out


def shift(dev_rows: Sequence[Dict], train, cal, test) -> Dict[str, Any]:
    """A model fitted and calibrated on old-worker-model rows (development split), scored on the judged test rows."""
    d_tr, d_ca, _ = dev_split(ok_rows(dev_rows))
    feat, kind, mond = PRIMARY
    fit = Fitted(feat, d_tr)
    b = em.bands(_y(d_ca) - fit.predict(d_ca), _mix(d_ca), ALPHA, kind)
    test = ok_rows(test)
    y, p = _y(test), fit.predict(test)
    lo, hi = em.interval(p, _mix(test), b, mond)
    ok = (y >= lo) & (y <= hi)
    j = Fitted(feat, ok_rows(train))
    jb = em.bands(_y(ok_rows(cal)) - j.predict(ok_rows(cal)), _mix(ok_rows(cal)), ALPHA, kind)
    jlo, jhi = em.interval(j.predict(test), _mix(test), jb, mond)
    mix = np.array(_mix(test))
    return {"mae": float(np.mean(np.abs(y - p))), "mae_judged": float(np.mean(np.abs(y - j.predict(test)))),
            "coverage": float(np.mean(ok)), "coverage_judged": float(np.mean((y >= jlo) & (y <= jhi))),
            "per_mix": {mx: float(np.mean(ok[mix == mx])) for mx in MIXES if (mix == mx).any()}}


def shipped_model(train, cal, info: Dict[str, Any]) -> EtaModel:
    feat, kind, _mond = PRIMARY
    train, cal = ok_rows(train), ok_rows(cal)
    fit = Fitted(feat, train)
    b = em.bands(_y(cal) - fit.predict(cal), _mix(cal), ALPHA, kind)
    return EtaModel(fit.features, fit.beta.tolist(), b, ALPHA, "eta-ols-v1", info)


# ---------------- transfer to the real warehouse's route ----------------

def real_route_features() -> Dict[str, float]:
    """The deployable features of the real warehouse's route as the planner plans it on the offline map (the route
    every scenario uses)."""
    import scenario_harness as sh
    import planner_core as pc
    core = pc.make_core(sh.REAL.maps, "astar")
    corners = core.plan(sh.ROUTE[0], sh.ROUTE[-1], 2.0, pc.radius_ladder(0.35))
    return path_features(corners)


def unity_rows(dirs: Sequence[str]) -> List[Dict[str, Any]]:
    out = []
    for d in dirs:
        for path in sorted(glob.glob(os.path.join(d, "**", "*_runs.csv"), recursive=True)):
            with open(path, newline="", encoding="utf-8") as fh:
                for r in csv.DictReader(fh):
                    try:
                        t = float(r.get("sim_time_to_goal_s") or "nan")
                    except ValueError:
                        continue
                    name = os.path.basename(os.path.normpath(d))
                    if name == "runs":   # a campaign's runs/ folder: name it by the campaign
                        name = os.path.basename(os.path.dirname(os.path.normpath(d)))
                    out.append({"source": os.path.relpath(path, d), "dir": name,
                                "scenario": r.get("scenario"), "mix": r.get("mix") or "blind",
                                "ok": r.get("outcome") in ("succeeded", "success") and math.isfinite(t), "t": t})
    return out


def transfer(model: EtaModel, feats: Dict[str, float], groups: Dict[str, List[Dict[str, Any]]]) -> List[Dict[str, Any]]:
    out = []
    for name, rows in groups.items():
        rows = [r for r in rows if r.get("ok")]
        if not rows:
            continue
        y = np.array([r["t"] for r in rows], dtype=float)
        p = model.predict(feats)
        offs = [model.band(r.get("mix"))[1] for r in rows]
        lo = np.array([p + o[0] for o in offs])
        hi = np.array([p + o[1] for o in offs])
        out.append({"group": name, "n": len(rows), "t_median": float(np.median(y)), "eta_s": round(model.predict(feats), 1),
                    "coverage": float(np.mean((y >= lo) & (y <= hi))), "below": float(np.mean(y < lo)),
                    "above": float(np.mean(y > hi)), "mae": float(np.mean(np.abs(y - model.predict(feats))))})
    return out


def git_head() -> str:
    try:
        return subprocess.check_output(["git", "rev-parse", "--short", "HEAD"], cwd=HERE, text=True).strip()
    except Exception:   # noqa: BLE001 (no git: the report says so)
        return "unknown"


GUARDED = ("ros1/warehouse_eval/src/warehouse_eval/worker_model.py", "ros1/turtlebot_control/test/scenario_harness.py",
           "ros1/turtlebot_control/test/benchmark_v2.py")


def dirty_sources() -> List[str]:
    """The files that make the runs, where they differ from the commit (judged rows must come from committed code)."""
    try:
        top = subprocess.check_output(["git", "rev-parse", "--show-toplevel"], cwd=HERE, text=True).strip()
        out = subprocess.check_output(["git", "status", "--porcelain", "--"] + list(GUARDED), cwd=top, text=True)
        return [line[3:] for line in out.splitlines() if line.strip()]
    except Exception:   # noqa: BLE001
        return ["(no git)"]


def main(argv: Optional[Sequence[str]] = None) -> int:
    p = argparse.ArgumentParser(description="ADR-075: task ETA with conformal ranges")
    p.add_argument("stage", choices=("dev", "run", "report", "transfer", "export"))
    p.add_argument("--out", required=True)
    p.add_argument("--stored")
    p.add_argument("--set", choices=tuple(SETS))
    p.add_argument("--judge", action="store_true", help="needed for the test set, which is touched once")
    p.add_argument("--workers", type=int, default=3)
    p.add_argument("--dev")
    p.add_argument("--model")
    p.add_argument("--model-out")
    p.add_argument("--unity", action="append", default=[])
    p.add_argument("--harness-real")
    a = p.parse_args(argv)
    out = os.path.expanduser(a.out)
    os.makedirs(out, exist_ok=True)
    log = rc._Log(os.path.join(out, "run.log"))
    if a.stage == "dev":
        stored = [r for r in load_jsonl(a.stored) if r.get("scenario") == "GEN" and r.get("arm", "base") == "base"]
        path = os.path.join(out, "dev.jsonl")
        rows = load_jsonl(path)
        if not rows:
            t0 = time.time()
            with multiprocessing.Pool(a.workers) as pool:
                stored.sort(key=lambda r: r["seed"])
                rows = pool.map(_dev_features, stored, chunksize=12)
            with open(path, "w", encoding="utf-8") as fh:
                for r in rows:
                    fh.write(json.dumps(r) + "\n")
            log.log("dev: features of %d stored rows rebuilt from their seeds in %.0f s" % (len(rows), time.time() - t0))
        tr, ca, te = dev_split(rows)
        rep = evaluate(tr, ca, te)
        rep["base_rate"] = base_rate(rows)
        rep["git"] = git_head()
        with open(os.path.join(out, "dev_report.json"), "w", encoding="utf-8") as fh:
            json.dump(rep, fh, indent=1)
        text = markdown(rep, "ADR-075 development (stored ADR-068 base runs, old worker model)")
        with open(os.path.join(out, "dev_report.md"), "w", encoding="utf-8") as fh:
            fh.write(text)
        log.log("dev report\n" + text)
        return 0
    if a.stage == "run":
        if a.set is None:
            p.error("run needs --set")
        if a.set == "test" and not a.judge:
            p.error("the test set is touched once: add --judge")
        dirty = dirty_sources()
        if dirty:
            p.error("uncommitted changes in %s: judged rows must come from committed code" % ", ".join(dirty))
        path = os.path.join(out, "%s.jsonl" % a.set)
        rows = load_jsonl(path)
        done = {(r["map"], r["k"], r["mix"]) for r in rows}
        todo = [t for t in tasks(a.set) if (t[1], t[2], t[3]) not in done]
        log.log("ADR-075 run %s at %s: %d done, %d to run on %d processes" % (a.set, git_head(), len(done), len(todo),
                                                                             a.workers))
        t0 = time.time()
        head = git_head()
        with multiprocessing.Pool(a.workers) as pool, open(path, "a", encoding="utf-8") as fh:
            for i, row in enumerate(pool.imap_unordered(run_task, todo, chunksize=4)):
                row["git"] = head
                fh.write(json.dumps(row) + "\n")
                fh.flush()
                if (i + 1) % 300 == 0 or i + 1 == len(todo):
                    rate = (time.time() - t0) / (i + 1)
                    log.log("%d of %d, %.2f s per run overall, about %.0f min left" % (
                        i + 1, len(todo), rate, rate * (len(todo) - i - 1) / 60.0))
        return 0
    if a.stage in ("report", "export"):
        parts = {k: load_jsonl(os.path.join(out, "%s.jsonl" % k)) for k in SETS}
        missing = [k for k, v in parts.items() if not v]
        if missing:
            p.error("no rows for %s in %s" % (", ".join(missing), out))
        if a.stage == "export":
            info = {"calibrated_on": "offline harness runs, generated warehouses %d-%d (train) and %d-%d (cal), "
                                     "not Unity" % (SETS["train"][0], SETS["train"][-1], SETS["cal"][0], SETS["cal"][-1]),
                    "git": git_head(), "adr": "ADR-075"}
            model = shipped_model(parts["train"], parts["cal"], info)
            dst = a.model_out or os.path.join(out, "eta_model.json")
            with open(dst, "w", encoding="utf-8") as fh:
                json.dump(model.to_dict(), fh, indent=1)
            log.log("exported %s" % dst)
            return 0
        rep = evaluate(parts["train"], parts["cal"], parts["test"])
        rep["base_rate"] = base_rate(parts["train"] + parts["cal"] + parts["test"])
        rep["git"] = git_head()
        if a.dev:
            rep["shift"] = shift(load_jsonl(a.dev), parts["train"], parts["cal"], parts["test"])
        with open(os.path.join(out, "report.json"), "w", encoding="utf-8") as fh:
            json.dump(rep, fh, indent=1)
        text = markdown(rep, "ADR-075 judgement")
        with open(os.path.join(out, "report.md"), "w", encoding="utf-8") as fh:
            fh.write(text)
        log.log("report\n" + text)
        return 0
    # transfer
    if a.model:
        model = EtaModel.load(a.model)
    else:
        rows = load_jsonl(os.path.join(out, "dev.jsonl"))
        tr, ca, _te = dev_split(rows)
        model = shipped_model(tr, ca, {"calibrated_on": "development rows (old worker model)"})
    feats = real_route_features()
    groups = {}
    for r in unity_rows(a.unity):
        groups.setdefault("Unity %s %s %s" % (r["dir"], r["scenario"], r["mix"]), []).append(r)
    if a.harness_real:
        for r in load_jsonl(a.harness_real):
            if r.get("scenario") != "GEN" and r.get("arm", "base") == "base":
                groups.setdefault("harness %s %s" % (r["scenario"], r["mix"]), []).append(r)
    for prefix in ("Unity", "harness"):   # pooled over the scenarios, each run once
        pooled = [r for k, rs in groups.items() if k.startswith(prefix + " ") for r in rs]
        if pooled:
            groups["%s, all scenarios" % prefix] = pooled
    rows_out = transfer(model, feats, groups)
    with open(os.path.join(out, "transfer.json"), "w", encoding="utf-8") as fh:
        json.dump({"features": feats, "model": model.to_dict(), "groups": rows_out}, fh, indent=1)
    L = ["# ADR-075 transfer to the real warehouse's route (reported apart, never recalibrated)", "",
         "Route: %.2f m, %d corners, %.2f rad of turns; estimate %.1f s." % (
             feats["L"], feats["corners"], feats["turn_rad"], model.predict(feats)), "",
         "| Group | n | median t (s) | MAE (s) | coverage | below / above |", "|---|---|---|---|---|---|"]
    for g in rows_out:
        L.append("| %s | %d | %.1f | %.1f | %.2f | %.2f / %.2f |" % (g["group"], g["n"], g["t_median"], g["mae"],
                                                                    g["coverage"], g["below"], g["above"]))
    text = "\n".join(L) + "\n"
    with open(os.path.join(out, "transfer.md"), "w", encoding="utf-8") as fh:
        fh.write(text)
    log.log("transfer\n" + text)
    return 0


if __name__ == "__main__":
    sys.exit(main())
