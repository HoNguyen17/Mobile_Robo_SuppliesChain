"""ADR-113's oracle classification arm (amendment 1, section 2): a world model whose tracks take their moving decision
from the ground truth of the cluster they were updated with, and nothing else.

It replaces only the moving decision of each confirmed track. Clustering, association, track identity (fragments stay
fragments, switches stay switches), the memory rules, the standing clock, was_moving and pausing are the parent's, fed
by the oracle's decision. Per update, the label of the cluster matched to the track:
- a pure cluster (purity >= 0.8) on a walker: moving if that walker's ground-truth state is moving (amendment 2's
  hysteresis), otherwise not moving;
- a pure cluster on a box or the map: not moving (so it never sets was_moving);
- a mixed cluster, or one with no true object: the oracle abstains and the tracker's own decision (K0) stands.
The labels are set per scan by the recorder (set_labels), by cluster index, before update(); the clusters are the
world model's own (cluster_points of the same kept points, deterministic). It is a diagnostic upper bound, never a
candidate, and the only arm that reads the truth. No ROS.
"""
import world_model as wm


class OracleTrack(wm.Track):
    """A Track whose moving decision is the oracle's label when it has one (see the module)."""

    @property
    def moving(self):
        if not self.confirmed:
            return False
        pending = getattr(self, "_pending_hits", None)
        label = self._pending if (pending is not None and self.hits >= pending) else getattr(self, "oracle", None)
        if label is None:
            return wm.Track.moving.fget(self)
        return label


class OracleWorldModel(wm.WorldModel):
    def __init__(self, *a, **k):
        super().__init__(*a, **k)
        self.labels = []           # per cluster index of this scan: True / False / None (abstain)
        self._group_of = {}
        self._centres = []
        self.oracle_counts = {"labelled": 0, "abstained": 0}

    def set_labels(self, labels):
        self.labels = list(labels)

    def _label(self, g):
        return self.labels[g] if 0 <= g < len(self.labels) else None

    def _track(self, t, dt, groups, points, cell_groups):
        self._group_of = {id(cells): g for g, cells in enumerate(cell_groups)}
        self._centres = []
        for g, idx in enumerate(groups):
            xs, ys = [points[k][0] for k in idx], [points[k][1] for k in idx]
            self._centres.append((sum(xs) / len(xs), sum(ys) / len(ys), g))
        super()._track(t, dt, groups, points, cell_groups)
        for tr in self.tracks:
            if not isinstance(tr, OracleTrack):           # created this scan from an unmatched cluster
                tr.__class__ = OracleTrack
                g = next((c[2] for c in self._centres if c[0] == tr.x and c[1] == tr.y), -1)
                tr.oracle = self._label(g)

    def _correct(self, tr, t, cluster):
        if t - tr.last_t <= 1e-6:
            return wm.WorldModel._correct(tr, t, cluster)
        label = self._label(self._group_of.get(id(cluster[3]), -1))
        if tr.hits + 1 >= wm.CONFIRM_HITS:
            self.oracle_counts["abstained" if label is None else "labelled"] += 1
        tr._pending, tr._pending_hits = label, tr.hits + 1    # the new decision applies once the update counts
        try:
            out = wm.WorldModel._correct(tr, t, cluster)
        finally:
            tr.oracle = label
            tr._pending_hits = None
        return out

    def _reanchor(self, tr, t, cluster):
        out = wm.WorldModel._reanchor(tr, t, cluster)
        tr.oracle = self._label(self._group_of.get(id(cluster[3]), -1))
        return out
