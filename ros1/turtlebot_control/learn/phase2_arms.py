"""ADR-113 Phase 2: the three closed-loop arms (amendment 9). Each arm differs from base in the moving decision only.

- base: the robot as launched (K0, world_model.WorldModel, every fix off).
- F3s: K1, ADR-109's F3s as frozen (MOTION_EVIDENCE on, EVID_STRONG_CELLS = 5), the only Phase 1 survivor. Its switches
  are module globals read at run time; they are set for the run and always put back.
- oracle: the oracle classification arm (learn/oracle_tracker.py) drives the robot. Its labels come from
  phase1_record.OracleLabeller, a scenario_harness pre_update hook, fresh for every run. A diagnostic upper bound,
  never a candidate.

Association, memory rules, the standing clock, the planner and the people handling are the same in every arm.
No ROS.
"""
import contextlib

import world_model as wm
import oracle_tracker as orc
import phase1_record as p1

ARMS = ("base", "F3s", "oracle")


@contextlib.contextmanager
def arm(name):
    """Within the block: the module switches of the arm are set; yields the extra scenario_harness.run kwargs."""
    if name not in ARMS:
        raise ValueError("unknown arm %r" % (name,))
    patch = p1.K1_PATCH if name == "F3s" else ()
    saved = [(n, getattr(wm, n)) for n, _v in patch]
    try:
        for n, v in patch:
            setattr(wm, n, v)
        if name == "oracle":
            yield {"world_factory": orc.OracleWorldModel, "pre_update": p1.OracleLabeller()}
        else:
            yield {}
    finally:
        for n, v in saved:
            setattr(wm, n, v)
