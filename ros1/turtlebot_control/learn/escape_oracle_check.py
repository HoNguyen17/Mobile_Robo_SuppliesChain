"""Rule B of ADR-056: how much could faster escape moves save, at best? Reads labels of
`search_labels.py --prims --contacts-only` (one or more rounds) and prints, against the current candidates:

  per decision   among danger decisions (the planner's own choice, held 2 s, ends in a contact), the share where the
                 best current candidate avoids it, and the share where the best of candidates and escape moves does,
                 by lead (2-3, 3-5, 5-8 s)
  per run        contact runs with a searched decision where some action avoids the contact (the oracle saves it),
                 current set against expanded set, per 100 runs driven; the physical floor (contact runs where
                 nothing tried avoids it, and those with no decision 2 to 8 s before the contact)
  by the kind of worker touched (oncoming, stop, cross)

    python escape_oracle_check.py <labels_round1.npz> [<labels_round2.npz> ...]
"""
import os
import sys

import numpy as np

CONTACT = -25.0            # an outcome at or below this had a contact (one contact is -50), as train_gated.CONTACT
BINS = ((2.0, 3.0), (3.0, 5.0), (5.0, 8.0))
KINDS = ("oncoming", "stop", "cross")
A_CONTACT_PER100 = 100.0 * (83 + 34) / (499 + 500)    # ADR-056 A, planner alone, both classes


def load(path):
    d = dict(np.load(path, allow_pickle=True))
    ttp = np.load(os.path.splitext(path)[0] + "_ttp.npy")
    st = d["start"]
    decs = []
    for i in range(len(d["a"])):
        q = d["q"][st[i]:st[i + 1]].astype(float)
        decs.append({"run": int(d["run"][i]), "q": q, "a": int(d["a"][i]), "qp": d["qp"][i].astype(float),
                     "lead": float(ttp[i])})
    return decs, d["run_contacts"], d["run_kinds"]


def kind_of(s):
    for k in KINDS:
        if k in s:
            return k
    return "other"


def main(paths):
    D, rc_all, rk_all, off = [], [], [], 0
    for p in paths:
        decs, rc, rk = load(p)
        for x in decs:
            x["run"] += off
        D += decs
        rc_all += list(rc)
        rk_all += list(rk)
        off += len(rc)
    n_runs = len(rc_all)
    contact_runs = [r for r in range(n_runs) if rc_all[r] > 0]
    print("runs driven %d, contact runs %d (%.1f per 100), searched decisions %d" % (
        n_runs, len(contact_runs), 100.0 * len(contact_runs) / n_runs, len(D)))
    ok = [x for x in D if np.isfinite(x["q"]).all() and np.isfinite(x["qp"]).all()]
    print("decisions with every outcome finite: %d of %d" % (len(ok), len(D)))
    danger = [x for x in ok if x["q"][x["a"]] <= CONTACT]
    print("\nper danger decision (the planner's own choice ends in a contact): %d" % len(danger))
    shares = {}
    for lo, hi in BINS:
        sub = [x for x in danger if lo <= x["lead"] < hi]
        cur = np.mean([x["q"].max() > CONTACT for x in sub]) if sub else float("nan")
        exp = np.mean([max(x["q"].max(), x["qp"].max()) > CONTACT for x in sub]) if sub else float("nan")
        only = np.mean([x["q"].max() <= CONTACT < x["qp"].max() for x in sub]) if sub else float("nan")
        shares[(lo, hi)] = (cur, exp)
        print("  lead %g-%g s: %4d | best candidate saves %5.1f %% | with escapes %5.1f %% | only an escape %5.1f %%"
              % (lo, hi, len(sub), 100 * cur, 100 * exp, 100 * only))
    prim_names = ("exit_left", "exit_right", "reverse")
    for j, name in enumerate(prim_names):
        print("  %-10s saves %5.1f %% of danger decisions" % (name, 100 * np.mean([x["qp"][j] > CONTACT for x in danger])))
    by_run = {}
    for x in ok:
        by_run.setdefault(x["run"], []).append(x)
    print("\nper contact run (an oracle acting once at the best searched decision):")
    tot = {"cur": 0, "exp": 0, "none": 0, "unsearched": 0}
    per_kind = {k: {"runs": 0, "cur": 0, "exp": 0, "none": 0, "unsearched": 0} for k in KINDS + ("other",)}
    for r in contact_runs:
        k = kind_of(str(rk_all[r]))
        per_kind[k]["runs"] += 1
        xs = by_run.get(r, [])
        if not xs:
            tot["unsearched"] += 1
            per_kind[k]["unsearched"] += 1
            continue
        cur = any(x["q"].max() > CONTACT for x in xs)
        exp = any(max(x["q"].max(), x["qp"].max()) > CONTACT for x in xs)
        tot["cur"] += cur
        tot["exp"] += exp
        tot["none"] += not exp
        per_kind[k]["cur"] += cur
        per_kind[k]["exp"] += exp
        per_kind[k]["none"] += not exp
    per100 = 100.0 / n_runs
    print("  saved by the current set %d (%.1f per 100 runs), by the expanded set %d (%.1f per 100): +%.1f per 100" % (
        tot["cur"], tot["cur"] * per100, tot["exp"], tot["exp"] * per100, (tot["exp"] - tot["cur"]) * per100))
    print("  physical floor of these moves: nothing tried saves %d runs, no decision 2-8 s before the contact %d" % (
        tot["none"], tot["unsearched"]))
    for k, v in per_kind.items():
        if v["runs"]:
            print("  %-8s contact runs %3d | current saves %3d | expanded saves %3d | nothing %3d | unsearched %3d" % (
                k, v["runs"], v["cur"], v["exp"], v["none"], v["unsearched"]))
    # ADR-056 amendment: a round stopped by the clock leaves contact runs unfinished, so per 100 runs is the share of
    # contact runs saved times the contact runs per 100 of A's planner-alone arm (117 of 999)
    gain = (tot["exp"] - tot["cur"]) / max(1, len(contact_runs)) * A_CONTACT_PER100
    print("  as the amendment computes it: (%d - %d) / %d contact runs x %.1f = +%.1f per 100 runs" % (
        tot["exp"], tot["cur"], len(contact_runs), A_CONTACT_PER100, gain))
    cur35, exp35 = shares[(3.0, 5.0)]
    go = gain >= 3.0 and (exp35 - cur35) >= 0.15
    print("\nADR-056 rule B: +%.1f contact runs saved per 100 (need 3.0); share 3-5 s ahead %.1f -> %.1f %% (need +15) "
          "-> %s" % (gain, 100 * cur35, 100 * exp35, "GO" if go else "NO-GO"))


if __name__ == "__main__":
    main(sys.argv[1:])
