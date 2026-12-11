"""Your code for the Robot branch: fill in every ``# BEGIN TODO n`` ... ``# END TODO n`` block.

Units: metres, seconds, radians. Angles counter-clockwise, ``yaw = 0`` along +x.
Grids are indexed ``occ[i, j]`` with ``i`` along x and ``j`` along y (see ``world.GridSpec``).

TODO 1  fk_2link, ik_2link                 arm kinematics (2 revolute joints)
TODO 2  inflate_grid, scan_to_grid         occupancy grid from a LiDAR scan
TODO 3  astar                              grid planner, 8-connected
TODO 4  rrt_star                           sampling planner
TODO 5  shortcut, path_curvature           smoothing and the curvature it leaves
TODO 6  pure_pursuit                       steering law for a unicycle
TODO 7  navigate                           closed loop: follow a path until goal / contact / timeout
Bonus   navigate_replan                    plan on your own LiDAR map and replan while driving
"""
from __future__ import annotations

import heapq
import math

import numpy as np

from .world import (DT, ROBOT_RADIUS, V_MAX, W_MAX, GridSpec, grid_segment_free, lidar_scan, resample,
                    unicycle_step, wrap, path_length)

__all__ = ["fk_2link", "ik_2link", "inflate_grid", "scan_to_grid", "astar", "rrt_star", "shortcut",
           "path_curvature", "pure_pursuit", "navigate", "navigate_replan"]


# ============================================================================ TODO 1 · arm kinematics
def fk_2link(q, l1: float = 0.4, l2: float = 0.3) -> np.ndarray:
    """Forward kinematics of a planar arm with two revolute joints, base at the origin.

    Args:
        q: Joint angles ``(q1, q2)``; ``q2`` is measured relative to link 1.
        l1, l2: Link lengths (m).

    Returns:
        End-effector position ``array([x, y])``.
    """
    # BEGIN TODO 1
    q1, q2 = np.asarray(q, dtype=float)
    a = float(q1)
    b = a + float(q2)
    return np.array([l1 * math.cos(a) + l2 * math.cos(b),
                     l1 * math.sin(a) + l2 * math.sin(b)], dtype=float)
    # END TODO 1


def ik_2link(x: float, y: float, l1: float = 0.4, l2: float = 0.3, elbow_up: bool = True):
    """Analytic inverse kinematics of the same arm.

    Returns:
        ``array([q1, q2])`` that reaches ``(x, y)``, or ``None`` if the point is out of reach.
        ``elbow_up=True`` picks the solution with ``q2 <= 0`` (elbow above the line base -> target for a target on +x).
        Both angles wrapped to ``[-pi, pi)``.
    """
    # BEGIN TODO 1
    r2 = float(x) ** 2 + float(y) ** 2
    c2 = (r2 - l1*l1 - l2*l2) / (2.0 * l1 * l2)
    if c2 < -1.0 - 1e-12 or c2 > 1.0 + 1e-12:
        return None
    c2 = float(np.clip(c2, -1.0, 1.0))
    q2 = (-1.0 if elbow_up else 1.0) * math.acos(c2)
    q1 = math.atan2(float(y), float(x)) - math.atan2(l2 * math.sin(q2), l1 + l2 * math.cos(q2))
    return np.array([wrap(q1), wrap(q2)], dtype=float)
    # END TODO 1


# ============================================================================ TODO 2 · occupancy grid
def inflate_grid(occ, res: float, radius: float):
    """Grow every occupied cell by a disc of ``radius`` metres (a cell is occupied if its centre is within
    ``radius`` of an occupied cell centre). ``radius <= 0`` returns a copy."""
    # BEGIN TODO 2
    g = np.asarray(occ, dtype=bool)
    out = g.copy()
    if radius <= 0 or res <= 0 or not g.any():
        return out
    cells = int(math.floor(float(radius) / float(res) + 1e-12))
    offsets = [(di, dj) for di in range(-cells, cells + 1)
               for dj in range(-cells, cells + 1)
               if (di * res) ** 2 + (dj * res) ** 2 <= radius ** 2 + 1e-12]
    ni, nj = g.shape
    for di, dj in offsets:
        if di >= 0:
            si, ti = slice(0, ni-di), slice(di, ni)
        else:
            si, ti = slice(-di, ni), slice(0, ni+di)
        if dj >= 0:
            sj, tj = slice(0, nj-dj), slice(dj, nj)
        else:
            sj, tj = slice(-dj, nj), slice(0, nj+dj)
        out[ti, tj] |= g[si, sj]
    return out
    # END TODO 2


def scan_to_grid(ranges, angles, pose, spec: GridSpec, max_range: float = 6.0, inflate: float = 0.0, occ=None):
    """Mark the end point of every beam that hit something (``range < max_range``) as occupied, then inflate.

    Args:
        ranges, angles: From ``world.lidar_scan`` (angles relative to the robot heading).
        pose: Robot pose ``(x, y, yaw)`` at the time of the scan.
        spec: Grid geometry; end points outside the grid are ignored.
        inflate: Inflation radius (m) applied with ``inflate_grid``.
        occ: Optional existing grid (hits before inflation) to add to; it is not modified.

    Returns:
        ``(hits, occ_inflated)``: the raw hit grid (use it as ``occ`` for the next scan) and the inflated grid.
    """
    # BEGIN TODO 2
    ranges = np.asarray(ranges, dtype=float).ravel()
    angles = np.asarray(angles, dtype=float).ravel()
    if len(ranges) != len(angles):
        raise ValueError("ranges and angles must have equal length")
    hits = np.zeros(spec.shape, dtype=bool) if occ is None else np.asarray(occ, dtype=bool).copy()
    if hits.shape != spec.shape:
        raise ValueError("occ shape must match GridSpec")
    x, y, yaw = (float(z) for z in pose)
    for distance, angle in zip(ranges, angles):
        if not np.isfinite(distance) or distance >= max_range or distance < 0.0:
            continue
        a = yaw + float(angle)
        point = (x + distance * math.cos(a), y + distance * math.sin(a))
        # Avoid floating-point values such as 1.5/0.1 landing just below an
        # exact cell boundary (Python's floor division can return 14 there).
        cell = (math.floor((point[0] - spec.x0) / spec.res + 1e-10),
                math.floor((point[1] - spec.y0) / spec.res + 1e-10))
        if spec.inside(cell):
            hits[cell] = True
    return hits, inflate_grid(hits, spec.res, inflate)
    # END TODO 2


# ============================================================================ TODO 3 · A*
def astar(occ, start, goal):
    """A* on an 8-connected grid.

    Moves cost 1 (straight) or sqrt(2) (diagonal); a diagonal move is allowed only if both side cells are free
    (no corner cutting). Use an admissible heuristic (octile or Euclidean distance).

    Args:
        occ: Bool grid, ``True`` = blocked.
        start, goal: Cells ``(i, j)``.

    Returns:
        ``(path, n_expanded)``: list of cells from start to goal inclusive (``None`` if no path or if start/goal
        is blocked or outside the grid) and the number of cells popped from the open list.
    """
    # BEGIN TODO 3
    grid = np.asarray(occ, dtype=bool)
    nx, ny = grid.shape
    start, goal = tuple(map(int, start)), tuple(map(int, goal))
    def valid(cell):
        i, j = cell
        return 0 <= i < nx and 0 <= j < ny and not grid[i, j]
    if not valid(start) or not valid(goal):
        return None, 0
    if start == goal:
        return [start], 0
    moves = [(di, dj, math.hypot(di, dj)) for di in (-1, 0, 1)
             for dj in (-1, 0, 1) if di or dj]
    def h(cell):
        return math.hypot(goal[0] - cell[0], goal[1] - cell[1])
    costs, came = {start: 0.0}, {}
    queue = [(h(start), 0.0, start)]
    expanded = 0
    while queue:
        _, cost, cell = heapq.heappop(queue)
        if cost > costs.get(cell, math.inf) + 1e-12:
            continue
        expanded += 1
        if cell == goal:
            path = [cell]
            while cell in came:
                cell = came[cell]
                path.append(cell)
            return path[::-1], expanded
        i, j = cell
        for di, dj, step in moves:
            nxt = (i + di, j + dj)
            if not valid(nxt):
                continue
            if di and dj and (grid[i + di, j] or grid[i, j + dj]):
                continue
            new_cost = cost + step
            if new_cost + 1e-12 < costs.get(nxt, math.inf):
                costs[nxt], came[nxt] = new_cost, cell
                heapq.heappush(queue, (new_cost + h(nxt), new_cost, nxt))
    return None, expanded
    # END TODO 3


# ============================================================================ TODO 4 · RRT*
def rrt_star(is_free, start, goal, bounds, rng, n_iter: int = 1500, step: float = 0.5, radius: float = 1.0,
             goal_bias: float = 0.1, goal_tol: float = 0.3):
    """RRT* in the plane.

    Each iteration: sample a point (the goal with probability ``goal_bias``, else uniform in ``bounds``), steer
    from the nearest node at most ``step`` m towards it, and if ``is_free(nearest, new)``:
    choose the parent among the nodes within ``radius`` that gives the lowest cost-to-come through a free segment,
    then rewire those neighbours through the new node when that lowers their cost.
    Keep iterating after the goal is first reached (that is what makes it RRT*, not RRT).

    Args:
        is_free: ``is_free(a, b) -> bool`` for the straight segment ``a -> b``.
        start, goal: ``(x, y)``.
        bounds: ``(xmin, ymin, xmax, ymax)``.
        rng: ``np.random.Generator`` (use only this for randomness).
        goal_tol: A node within this distance of the goal with a free segment to it can finish the path.

    Returns:
        ``(path, info)``: ``path`` is an ``(N, 2)`` array from start to exactly ``goal`` (``None`` if not found);
        ``info = {"n_nodes": int, "cost": float (path length, inf if none), "first_iter": int or None}``
        where ``first_iter`` is the iteration at which the goal was first reached.
    """
    # BEGIN TODO 4
    start, goal = np.asarray(start, float)[:2], np.asarray(goal, float)[:2]
    xmin, ymin, xmax, ymax = map(float, bounds)
    nodes = [start.copy()]
    parents = [-1]
    costs = [0.0]
    children = [set()]
    first_iter = None
    best_goal = None
    best_cost = math.inf

    def path_to(index):
        out = []
        while index >= 0:
            out.append(nodes[index])
            index = parents[index]
        return np.asarray(out[::-1], dtype=float)

    def update_subtree(root):
        stack = [root]
        while stack:
            p = stack.pop()
            for ch in children[p]:
                costs[ch] = costs[p] + float(np.linalg.norm(nodes[ch] - nodes[p]))
                stack.append(ch)

    for it in range(int(n_iter)):
        sample = goal if rng.random() < goal_bias else np.array([rng.uniform(xmin, xmax), rng.uniform(ymin, ymax)])
        dists = np.linalg.norm(np.asarray(nodes) - sample, axis=1)
        nearest = int(np.argmin(dists))
        delta = sample - nodes[nearest]
        length = float(np.linalg.norm(delta))
        if length < 1e-12:
            continue
        new = nodes[nearest] + delta * min(1.0, float(step) / length)
        if not is_free(nodes[nearest], new):
            continue
        near = [i for i, q in enumerate(nodes) if np.linalg.norm(q - new) <= radius]
        if nearest not in near:
            near.append(nearest)
        parent = nearest
        new_cost = costs[nearest] + float(np.linalg.norm(new - nodes[nearest]))
        for i in near:
            cand = costs[i] + float(np.linalg.norm(new - nodes[i]))
            if cand + 1e-12 < new_cost and is_free(nodes[i], new):
                parent, new_cost = i, cand
        idx = len(nodes)
        nodes.append(new.copy()); parents.append(parent); costs.append(new_cost); children.append(set())
        children[parent].add(idx)
        # Do not rewire an ancestor of the new node through its descendant.
        ancestors, p = set(), parent
        while p >= 0:
            ancestors.add(p)
            p = parents[p]
        for i in near:
            if i == parent or i in ancestors:
                continue
            cand = costs[idx] + float(np.linalg.norm(nodes[i] - new))
            if cand + 1e-12 < costs[i] and is_free(new, nodes[i]):
                old = parents[i]
                children[old].discard(i)
                parents[i] = idx
                children[idx].add(i)
                costs[i] = cand
                update_subtree(i)
        dist_goal = float(np.linalg.norm(new - goal))
        if dist_goal <= goal_tol and is_free(new, goal):
            total = costs[idx] + dist_goal
            if first_iter is None:
                first_iter = it
            if total < best_cost:
                best_cost, best_goal = total, idx

    if best_goal is None:
        return None, {"n_nodes": len(nodes), "cost": math.inf, "first_iter": None}
    path = path_to(best_goal)
    if np.linalg.norm(path[-1] - goal) > 1e-12:
        path = np.vstack([path, goal])
    return path, {"n_nodes": len(nodes), "cost": float(path_length(path)), "first_iter": first_iter}
    # END TODO 4


# ============================================================================ TODO 5 · smoothing
def shortcut(path, is_free, rng, n_iter: int = 200):
    """Random shortcutting: pick two points on the path, and if the straight segment between them is free,
    replace everything in between by that segment. The first and last points never move.

    Returns:
        ``(N, 2)`` array, never longer than the input path.
    """
    # BEGIN TODO 5
    out = np.asarray(path, dtype=float).copy()
    if len(out) <= 2:
        return out
    for _ in range(int(n_iter)):
        if len(out) <= 2:
            break
        i, j = sorted(rng.choice(len(out), size=2, replace=False).tolist())
        if j <= i + 1 or not is_free(out[i], out[j]):
            continue
        candidate = np.vstack([out[:i+1], out[j:]])
        if path_length(candidate) <= path_length(out) + 1e-12:
            out = candidate
    return out
    # END TODO 5


def path_curvature(path, spacing: float = 0.05) -> np.ndarray:
    """Curvature (1/m) along the path after ``world.resample(path, spacing)``.

    For three consecutive points ``a, b, c`` use the Menger curvature ``4 * area(a, b, c) / (|ab| |bc| |ca|)``
    with a sign: positive for a left turn. Returns an array with one value per interior point
    (empty if fewer than 3 points).
    """
    # BEGIN TODO 5
    p = resample(np.asarray(path, dtype=float), spacing)
    if len(p) < 3:
        return np.zeros(0, dtype=float)
    a, b, c = p[:-2], p[1:-1], p[2:]
    ab, bc, ca = b-a, c-b, a-c
    cross = ab[:, 0] * bc[:, 1] - ab[:, 1] * bc[:, 0]
    area2 = np.abs(cross)
    denom = np.linalg.norm(ab, axis=1) * np.linalg.norm(bc, axis=1) * np.linalg.norm(ca, axis=1)
    return np.divide(2.0 * cross, denom, out=np.zeros_like(cross), where=denom > 1e-12)
    # END TODO 5


# ============================================================================ TODO 6 · pure pursuit
def pure_pursuit(pose, path, idx: int, lookahead: float, v_ref: float = 0.6, w_max: float = W_MAX):
    """Pure pursuit for a unicycle.

    1. Move ``idx`` forward (never backward) to the path point closest to the robot, searching only a short
       window ahead (at most ``2 * lookahead`` m of path) so a path that comes back near itself is not skipped.
    2. Target = first path point at least ``lookahead`` m from the robot, searching forward from ``idx``;
       if none is that far, the last point.
    3. ``alpha`` = bearing of the target in the robot frame. If ``|alpha| > pi/2`` turn in place:
       ``v = 0, w = w_max * sign(alpha)``. Otherwise ``w = 2 v_ref sin(alpha) / L`` with ``L`` the distance to the
       target; if ``|w| > w_max`` clip it and lower ``v`` so the turning radius stays the same.

    Args:
        pose: ``(x, y, yaw)``.
        path: ``(N, 2)`` points, densely spaced (use ``world.resample``).

    Returns:
        ``(v, w, idx, target)``.
    """
    # BEGIN TODO 6
    pose = np.asarray(pose, dtype=float)
    p = np.asarray(path, dtype=float)
    if len(p) == 0:
        return 0.0, 0.0, 0, np.asarray(pose[:2], float)
    idx = int(np.clip(idx, 0, len(p)-1))
    # Search only a bounded arclength window ahead, preserving monotonic progress.
    end = idx
    max_dist = 2.0 * max(float(lookahead), 0.0)
    dist_along = 0.0
    while end + 1 < len(p) and dist_along + np.linalg.norm(p[end+1] - p[end]) <= max_dist + 1e-12:
        dist_along += float(np.linalg.norm(p[end+1] - p[end]))
        end += 1
    closest = idx + int(np.argmin(np.sum((p[idx:end+1] - pose[:2])**2, axis=1)))
    idx = max(idx, closest)
    target_i = len(p) - 1
    for j in range(idx, len(p)):
        if np.linalg.norm(p[j] - pose[:2]) >= lookahead:
            target_i = j
            break
    target = p[target_i].copy()
    dx, dy = target - pose[:2]
    alpha = float(wrap(math.atan2(dy, dx) - pose[2]))
    if abs(alpha) > math.pi / 2:
        return 0.0, float(w_max * math.copysign(1.0, alpha)), idx, target
    distance = max(math.hypot(dx, dy), 1e-9)
    v = min(float(v_ref), V_MAX)
    w = 2.0 * v * math.sin(alpha) / distance
    if abs(w) > w_max:
        w = math.copysign(float(w_max), w)
        radius = distance / max(2.0 * abs(math.sin(alpha)), 1e-12)
        v = min(v, abs(w) * radius)
    return float(v), float(w), idx, target
    # END TODO 6


# ============================================================================ TODO 7 · closed loop
def navigate(world, path, lookahead: float = 0.6, v_ref: float = 0.6, max_time: float = 60.0, goal_tol: float = 0.15,
             start_pose=None):
    """Follow ``path`` with ``pure_pursuit`` on the simulated robot until one of:

    * ``"goal"``: the robot centre is within ``goal_tol`` of the last path point,
    * ``"collision"``: ``world.collides(xy)`` after a step (stop there),
    * ``"timeout"``: ``max_time`` seconds elapsed.

    Steps: resample the path every 0.05 m; state ``[x, y, yaw, v, w]`` starts at ``start_pose`` (default
    ``world.start``) at rest; each step call ``pure_pursuit`` then ``unicycle_step`` from ``world.py`` (time step ``DT``).
    Within ``lookahead`` of the goal, scale ``v_ref`` by ``distance / lookahead`` (but at least 0.1 m/s) so the
    robot does not overshoot.

    Returns:
        ``{"status": str, "time": float, "traj": (T+1, 5) array of states including the start}``.
    """
    # BEGIN TODO 7
    path = resample(np.asarray(path, dtype=float), 0.05)
    if len(path) == 0:
        return {"status": "timeout", "time": 0.0, "traj": np.asarray([[*(world.start[:2]), world.start[2], 0.0, 0.0]])}
    initial = world.start if start_pose is None else start_pose
    state = np.array([initial[0], initial[1], initial[2], 0.0, 0.0], dtype=float)
    traj = [state.copy()]
    idx, elapsed = 0, 0.0
    status = "timeout"
    goal = path[-1]
    while elapsed + 1e-12 < max_time:
        distance = float(np.linalg.norm(goal - state[:2]))
        if distance <= goal_tol:
            status = "goal"
            break
        vref = float(v_ref)
        if distance < lookahead:
            vref = max(0.1, vref * distance / max(lookahead, 1e-9))
        v, w, idx, _ = pure_pursuit(state[:3], path, idx, lookahead, v_ref=vref)
        state = unicycle_step(state, v, w, DT)
        traj.append(state.copy())
        elapsed += DT
        if world.collides(state[:2]):
            status = "collision"
            break
        if np.linalg.norm(goal - state[:2]) <= goal_tol:
            status = "goal"
            break
    return {"status": status, "time": elapsed, "traj": np.asarray(traj)}
    # END TODO 7


# ============================================================================ Bonus · plan on your own map
def navigate_replan(world, lookahead: float = 0.6, v_ref: float = 0.6, res: float = 0.05,
                    inflate: float = ROBOT_RADIUS + 0.05, noise_std: float = 0.0, replan_every: float = 1.0,
                    max_time: float = 90.0, goal_tol: float = 0.15, seed: int = 0, n_beams: int = 180):
    """Drive from ``world.start`` to ``world.goal`` WITHOUT the prior map: the robot starts with an empty grid
    (unknown = free), scans with ``lidar_scan(world, pose, n_beams, noise_std=noise_std, rng=...)``, adds the hits
    with your ``scan_to_grid``, plans with your ``astar`` on the inflated grid and follows with ``pure_pursuit``.
    Every ``replan_every`` seconds it scans again and replans from where it is. If the robot's own cell or the goal
    cell becomes blocked in the inflated grid, clear a disc of ``inflate`` around it before planning.

    Returns:
        ``{"status": "goal"|"collision"|"timeout"|"no_path", "time", "traj", "n_replans", "map_hits": int}``.
    """
    # BEGIN BONUS
    raise NotImplementedError("bonus chưa làm")
    # END BONUS
