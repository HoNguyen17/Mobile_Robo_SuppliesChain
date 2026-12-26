"""ADR-114's box-oracle: the current tracker (K0) with one decision replaced. A confirmed track counts as not moving on
the scans where its cluster is a box cluster. A diagnostic, never a candidate. No ROS.

Box cluster (fixed in ADR-114 section 2): at least gt.PURE of its beams on boxes, all boxes and parts counted together,
and no walker beam. Any other cluster: the box-oracle abstains and the tracker decides.

What the label may reach. world_model restarts a track's velocity from its own moving decision (ADR-097), so putting the
label straight into `moving`, as ADR-113's oracle does, also changes the box track's velocity and through it the
association. ADR-114 allows neither. Here the whole kinematic update runs on the tracker's own decision, and the label is
applied afterwards: `moving`, and `was_moving` and `stopped_since` (the standing clock), which follow from it by
world_model's own rule. On identical scans, positions, velocities and associations therefore equal the tracker's.
"""
import contextlib

import gt_record as gt
import phase2_arms as pa
from phase2_arms import arm as _phase2_arm   # bound here: the stage 0 runner replaces pa.arm
import world_model as wm

ARMS = pa.ARMS + ("box_oracle",)


def is_box_cluster(ids):
    """ids: what each beam of the cluster hit (gt_record.beam_ids): ('b', j), ('w', k), 'map' or None."""
    if not ids:
        return False
    kinds = [b[0] if isinstance(b, tuple) else None for b in ids]
    return 'w' not in kinds and kinds.count('b') >= gt.PURE * len(ids)


class BoxOracleTrack(wm.Track):
    box = False          # its last matched cluster was a box cluster
    group = -1           # that cluster's index in its scan
    own_only = False     # during the kinematic update: the tracker's own decision

    @property
    def moving(self):
        return wm.Track.moving.fget(self) and (self.own_only or not self.box)

    @property
    def own_moving(self):
        return wm.Track.moving.fget(self)


class BoxOracleWorldModel(wm.WorldModel):
    def __init__(self, *a, **k):
        super().__init__(*a, **k)
        self.box_clusters = ()         # this scan's box clusters, by cluster index
        self.walker_clusters = ()      # ... and those with any walker beam (only read by tests)
        self._group_of = {}
        self.changed = []              # ids of the tracks whose decision the label changes on this scan
        self.first_changed_t = None
        self.counts = {"box_clusters": 0, "changed": 0, "abstained_walker": 0, "abstained_other": 0}

    def set_clusters(self, box_clusters, walker_clusters=()):
        self.box_clusters, self.walker_clusters = frozenset(box_clusters), frozenset(walker_clusters)

    def _track(self, t, dt, groups, points, cell_groups):
        self._group_of = {id(cells): g for g, cells in enumerate(cell_groups)}
        super()._track(t, dt, groups, points, cell_groups)
        for tr in self.tracks:
            if not isinstance(tr, BoxOracleTrack):
                tr.__class__ = BoxOracleTrack     # new this scan: not confirmed, so not moving either way
        self.changed = [tr.id for tr in self.tracks if tr.own_moving and not tr.moving]
        self.counts["changed"] += len(self.changed)
        if self.changed and self.first_changed_t is None:
            self.first_changed_t = t

    def _correct(self, tr, t, cluster):
        if t - tr.last_t <= 1e-6:
            return wm.WorldModel._correct(tr, t, cluster)
        was_moving, stopped = tr.was_moving, tr.stopped_since
        tr.own_only = True
        try:
            wm.WorldModel._correct(tr, t, cluster)
        finally:
            tr.own_only = False
        tr.group = self._group_of.get(id(cluster[3]), -1)
        tr.box = tr.group in self.box_clusters
        tr.was_moving, tr.stopped_since = was_moving, stopped     # world_model._correct's last rule, on the label
        if tr.moving:
            tr.was_moving, tr.stopped_since = True, None
        elif tr.was_moving and tr.stopped_since is None:
            tr.stopped_since = t


class BoxLabeller:
    """The scenario_harness pre_update hook: names this scan's box clusters from the beams' ground-truth identities."""

    def __call__(self, t, lidar_xy, yaw, true_ranges, ranges, cells, kept, spots, radii, seen_as, live_boxes, world):
        lx, ly = lidar_xy
        ids = gt.beam_ids(lx, ly, yaw, true_ranges, ranges, spots, radii, live_boxes)
        beams = gt.kept_beams(lx, ly, yaw, ranges, kept)
        box, walker = [], []
        for g, idx in enumerate(wm.cluster_points(kept)):
            c = [ids[beams[k]] for k in idx]
            if any(isinstance(b, tuple) and b[0] == 'w' for b in c):
                walker.append(g)
            if is_box_cluster(c):
                box.append(g)
                world.counts["box_clusters"] += 1
            elif any(isinstance(b, tuple) and b[0] == 'b' for b in c):
                world.counts["abstained_walker" if any(isinstance(b, tuple) and b[0] == 'w' for b in c)
                             else "abstained_other"] += 1
        world.set_clusters(box, walker)


@contextlib.contextmanager
def arm(name):
    """phase2_arms.arm plus the box-oracle."""
    if name == "box_oracle":
        yield {"world_factory": BoxOracleWorldModel, "pre_update": BoxLabeller()}
    else:
        with _phase2_arm(name) as kw:
            yield kw
