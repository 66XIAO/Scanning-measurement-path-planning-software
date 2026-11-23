"""Count-driven refinement on one private mesh, independent of legacy routing."""
from dataclasses import asdict, dataclass, replace
import heapq
import math
import time

import numpy as np

from curvature_segmentation import (
    _check_cancel, _edge_map, _key, _make_patch, _metrics,
    _prepare_control_mesh, _split,
)


@dataclass(eq=False)
class _Region:
    uid: int
    triangles: object
    face: object
    depth: int
    metric: object = None
    children: object = None
    boundaries: object = None


def _score(metric, config):
    """All five terms scale as 1/s under L*s, deviation*s*s, angle*s."""
    size, kappa = metric["size"], metric["kappa"]
    angle = math.radians(config.normal_angle_deg)
    return max(size / config.max_size, math.sqrt(metric["deviation"] / config.deviation),
               metric["angle"] / config.normal_angle_deg,
               size * math.sqrt(kappa / (8 * config.deviation)),
               size * kappa / (2 * angle))


def _violations(metric, config):
    kappa = metric["kappa"]
    target = config.max_size
    if kappa > 1e-12:
        target = min(target, math.sqrt(8 * config.deviation / kappa),
                     2 * math.radians(config.normal_angle_deg) / kappa)
    return [name for name, actual, allowed in (
        ("size_or_curvature", metric["size"], target),
        ("deviation", metric["deviation"], config.deviation),
        ("normal_angle", metric["angle"], config.normal_angle_deg))
        if actual > allowed * (1 + 1e-8)]


def _scaled(config, scale):
    maximum = config.max_size * scale
    return replace(config, max_size=maximum, deviation=config.deviation * scale ** 2,
                   normal_angle_deg=min(89.99, max(.001, config.normal_angle_deg * scale)),
                   min_size=min(config.min_size, maximum / 10000), max_regions=5000).validate()


class _Partition:
    def __init__(self, base, tolerance, cancelled):
        self.base, self.tolerance, self.cancelled = base, tolerance, cancelled
        self.next_id = 0

    def new(self, triangles, face, depth):
        region = _Region(self.next_id, triangles, face, depth)
        self.next_id += 1
        return region

    def metric(self, region):
        _check_cancel(self.cancelled)
        if region.metric is None:
            region.metric = _metrics(region.triangles, region.face, self.base, self.cancelled)
        return region.metric

    def split(self, region):
        if region.children is None:
            if region.depth >= 40 or self.metric(region)["size"] <= self.tolerance * 100:
                region.children = []
            else:
                region.children = [self.new(part, region.face, region.depth + 1)
                                   for part in _split(region.triangles, self.tolerance)]
        return region.children

    def edges(self, region):
        if region.boundaries is None:
            region.boundaries = np.asarray([owner[0][1:] for owner in
                _edge_map(region.triangles, self.tolerance).values() if len(owner) == 1])
        return region.boundaries

    def trial(self, roots, config):
        pending, leaves = list(reversed(roots)), []
        while pending:
            _check_cancel(self.cancelled)
            region = pending.pop()
            if (_violations(self.metric(region), config)
                    and self.metric(region)["size"] > config.min_size
                    and len(leaves) + len(pending) + 2 <= config.max_regions):
                children = self.split(region)
                if len(children) >= 2 and len(leaves) + len(pending) + len(children) <= config.max_regions:
                    pending.extend(reversed(children))
                    continue
            leaves.append(region)
        return leaves

    def shared_boundary(self, first, second):
        """Positive-length overlap also handles boundary T junctions after cuts."""
        if first.face is not second.face:
            return False
        a, b = self.edges(first), self.edges(second)
        tol = self.tolerance * 10
        if not len(a) or not len(b):
            return False
        if np.any(a.max(axis=(0, 1)) < b.min(axis=(0, 1)) - tol) or np.any(
                b.max(axis=(0, 1)) < a.min(axis=(0, 1)) - tol):
            return False
        for p, q in a:
            _check_cancel(self.cancelled)
            vector = q - p
            length = np.linalg.norm(vector)
            if length <= tol:
                continue
            direction = vector / length
            offsets = b - p
            collinear = np.all(np.linalg.norm(np.cross(offsets, direction), axis=2) <= tol, axis=1)
            if not np.any(collinear):
                continue
            projections = offsets[collinear] @ direction
            overlap = np.minimum(length, projections.max(axis=1)) - np.maximum(0, projections.min(axis=1))
            if np.any(overlap > tol):
                return True
        return False

    def coarsen(self, regions, desired):
        active = {region.uid: region for region in regions}
        neighbors = {uid: set() for uid in active}
        edges = {}
        # Exact shared edges cover ordinary cases; the geometric fallback below
        # handles partial overlaps rather than treating point contact as adjacent.
        for region in regions:
            for p, q in self.edges(region):
                if np.linalg.norm(q - p) <= self.tolerance * 10:
                    continue
                key = (region.face.index, tuple(sorted((_key(p, self.tolerance), _key(q, self.tolerance)))))
                for other in edges.get(key, ()):
                    neighbors[region.uid].add(other)
                    neighbors[other].add(region.uid)
                edges.setdefault(key, []).append(region.uid)
        heap = []

        def enqueue(a, b):
            if a > b:
                a, b = b, a
            first, second = active[a], active[b]
            merged = self.new(np.concatenate((first.triangles, second.triangles)),
                              first.face, max(first.depth, second.depth))
            cost = lambda region: self.metric(region)["area"] * _score(self.metric(region), self.base) ** 2
            heapq.heappush(heap, (cost(merged) - cost(first) - cost(second), a, b, merged))

        for a in active:
            for b in sorted(neighbors[a]):
                if a < b:
                    enqueue(a, b)
        while len(active) > desired:
            _check_cancel(self.cancelled)
            while heap and (heap[0][1] not in active or heap[0][2] not in active):
                heapq.heappop(heap)
            if not heap:
                ordered = sorted(active)
                for i, a in enumerate(ordered):
                    for b in ordered[i + 1:]:
                        if self.shared_boundary(active[a], active[b]):
                            neighbors[a].add(b)
                            neighbors[b].add(a)
                            enqueue(a, b)
                if not heap:
                    raise ValueError("Cannot merge connected regions to the requested count")
            _, a, b, merged = heapq.heappop(heap)
            linked = (neighbors.pop(a) | neighbors.pop(b)) - {a, b}
            del active[a], active[b]
            active[merged.uid] = merged
            neighbors[merged.uid] = linked
            for other in sorted(linked):
                neighbors[other].difference_update((a, b))
                neighbors[other].add(merged.uid)
                enqueue(other, merged.uid)
        return [active[uid] for uid in sorted(active)]

    def correct(self, regions, target, tolerance):
        if len(regions) > target + tolerance:
            return self.coarsen(regions, target)
        active = {region.uid: region for region in regions}
        heap = [(-_score(self.metric(region), self.base), region.uid, region) for region in regions]
        heapq.heapify(heap)
        while len(active) < target - tolerance:
            _check_cancel(self.cancelled)
            if not heap:
                raise ValueError("Numerical or depth limit prevents the requested region count")
            _, _, region = heapq.heappop(heap)
            children = self.split(region)
            if len(children) < 2:
                continue
            remaining = target - len(active)
            if len(children) - 1 > remaining:
                children = self.coarsen(children, remaining + 1)
            del active[region.uid]
            for child in children:
                active[child.uid] = child
                heapq.heappush(heap, (-_score(self.metric(child), self.base), child.uid, child))
        return [active[uid] for uid in sorted(active)]


def segment_to_count(shape, base, target, exact, cancelled, reference_normal, started):
    if isinstance(target, bool) or not isinstance(target, (int, np.integer)) or not 1 <= target <= 5000:
        raise ValueError("Target region count must be an integer between 1 and 5000")
    if not isinstance(exact, bool):
        raise ValueError("Exact count must be a boolean")
    target = int(target)
    base = replace(base, max_regions=5000)
    pending, contexts, source_area, triangles, deflection, tol = _prepare_control_mesh(
        shape, base, cancelled, reference_normal)
    if target < len(pending):
        raise ValueError("Target {} is below the minimum {} source-face connected regions".format(target, len(pending)))
    partition = _Partition(base, tol, cancelled)
    roots = [partition.new(*item) for item in pending]
    allowance = 0 if exact else max(1, int(.05 * target))
    trials, best = [], None
    lower, upper, scale = None, None, 1.0
    # Search to +/-5% first even in exact mode; count correction avoids spending
    # repeated evaluations at a discontinuous threshold that skips N entirely.
    search_allowance = max(1, int(.05 * target))
    if abs(len(roots) - target) <= (0 if exact else search_allowance):
        scale = max(_score(partition.metric(node), base) for node in roots)
        best = (roots, _scaled(base, max(scale, 1e-9)), max(scale, 1e-9))
    for _ in range(0 if best is not None else 24):
        _check_cancel(cancelled)
        config = _scaled(base, scale)
        leaves = partition.trial(roots, config)
        count = len(leaves)
        trials.append({"scale": scale, "count": count, "parameters": asdict(config)})
        if best is None or (abs(count - target), -count) < (abs(len(best[0]) - target), -len(best[0])):
            best = (leaves, config, scale)
        if abs(count - target) <= search_allowance:
            break
        if count > target:
            lower = scale
        else:
            upper = scale
        next_scale = math.sqrt(lower * upper) if lower is not None and upper is not None else (
            scale * 2 if count > target else scale / 2)
        if abs(math.log(next_scale / scale)) < 1e-6:
            break
        scale = next_scale
    leaves, _, scale = best
    before = len(leaves)
    leaves = partition.correct(leaves, target, allowance)
    # Record automatically relaxed thresholds covering the resulting discrete
    # partition; the angle retains the existing API's <90 degree bound.
    effective_scale = max(scale, max(_score(partition.metric(node), base) for node in leaves))
    effective = _scaled(base, effective_scale * (1 + 1e-9))
    patches = []
    for region in leaves:
        metric = partition.metric(region)
        violations = _violations(metric, effective)
        patches.append(_make_patch(region.triangles, region.face, region.depth, metric,
                                   tol, len(patches), "count_target" if violations else "satisfied", violations))
    total = sum(p.area for p in patches)
    ratio = total / source_area
    if abs(ratio - 1) > 1e-6:
        raise RuntimeError("Count partition failed mesh area conservation: {}".format(ratio))
    if abs(len(patches) - target) > allowance:
        raise RuntimeError("Requested region count was not achieved")
    incomplete = sum(bool(p.violations) for p in patches)
    undefined = sum(context.undefined_curvatures for context in contexts)
    warnings = []
    if incomplete:
        warnings.append("{} regions retain geometric violations under the automatic angle cap; count has priority".format(incomplete))
    if undefined:
        warnings.append("Curvature unavailable at {} probes; direct geometry checks used".format(undefined))
    return patches, {
        "strategy": "curvature_adaptive", "mode": "target_count", "parameters": asdict(effective),
        "target_region_count": target, "exact_count": exact, "count_tolerance": allowance,
        "count_error": len(patches) - target, "count_achieved": True,
        "minimum_region_count": len(roots), "search_trials": trials,
        "count_before_correction": before, "original_face_count": len(contexts),
        "patch_count": len(patches), "source_mesh_area": source_area, "patch_area_sum": total,
        "area_ratio": ratio, "mesh_triangle_count": triangles, "mesh_linear_deflection": deflection,
        "max_sampled_deviation": max(p.sampled_deviation for p in patches),
        "max_sampled_normal_angle_deg": max(p.sampled_normal_angle_deg for p in patches),
        "unmet_region_count": incomplete, "undefined_curvature_probes": undefined,
        "status": "complete", "warnings": warnings, "seconds": time.perf_counter() - started,
    }
