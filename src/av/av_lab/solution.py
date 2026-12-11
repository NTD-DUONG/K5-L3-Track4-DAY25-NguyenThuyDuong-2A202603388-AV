"""Your code for the AV branch: fill in every ``# BEGIN TODO n`` ... ``# END TODO n`` block.

The names and signatures of ``astar``, ``quintic_lane_change``, ``pid_step``, ``pure_pursuit``, ``stanley``,
``mpc_step`` and ``Controller`` are the same as in ``avsim/stubs.py`` (see ``avsim/docs`` in the AV-SIM repo).
Units: metres, seconds, radians. Angles counter-clockwise, ``yaw = 0`` along +x.

TODO 1  bicycle_step, turning_radius          kinematics
TODO 2  astar, plan_parking                   grid planning (parking lot)
TODO 3  quintic_lane_change, min_duration     trajectory for a lane change
TODO 4  pid_step                              speed control
TODO 5  pure_pursuit, stanley                 steering laws
TODO 6  LaneKeeper                            closed loop in one lane
TODO 7  Controller                            full highway driver (lane changes + traffic)
Bonus   mpc_step, safety_filter
"""
from __future__ import annotations

import heapq
import math

import numpy as np

from .scaffold import DriverScaffold, curve_speed

__all__ = ["bicycle_step", "turning_radius", "astar", "inflate", "plan_parking", "quintic_lane_change",
           "min_duration", "resample", "fillet", "pid_step", "pure_pursuit", "stanley", "LaneKeeper", "Controller", "mpc_step",
           "safety_filter", "WHEELBASE", "MAX_STEER"]

WHEELBASE = 2.8   # m, same car as avsim.vehicle.CAR
MAX_STEER = 0.55  # rad


def _wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


# ============================================================================ TODO 1 · kinematics
def bicycle_step(state, steer: float, accel: float, dt: float = 0.05, wheelbase: float = WHEELBASE):
    """One Euler step of the kinematic bicycle, reference point at the centre of the car (``lr = L / 2``).

    ``beta = atan(lr / L * tan(steer))``; ``x += v cos(yaw + beta) dt``; ``y += v sin(yaw + beta) dt``;
    ``yaw += v / lr * sin(beta) dt``; ``v = max(0, v + accel dt)``. (The engine ``avsim.vehicle.step_bicycle``
    uses the midpoint of ``v`` and ``yaw`` instead, so after 5 s the two differ by ~0.2 m: integration error.)

    Args:
        state: ``[x, y, yaw, v]``.
        steer: Front-wheel angle (rad), already within limits.
        accel: Acceleration (m/s^2).

    Returns:
        New ``np.array([x, y, yaw, v])``.
    """
    # BEGIN TODO 1
    x, y, yaw, v = np.asarray(state, dtype=float)
    lr = wheelbase / 2.0
    beta = math.atan((lr / wheelbase) * math.tan(float(steer)))
    out = np.array([x + v * math.cos(yaw + beta) * dt,
                    y + v * math.sin(yaw + beta) * dt,
                    yaw + v / lr * math.sin(beta) * dt,
                    max(0.0, v + accel * dt)], dtype=float)
    return out
    # END TODO 1


def turning_radius(steer: float, wheelbase: float = WHEELBASE) -> float:
    """Radius (m) of the circle driven by the rear axle at a constant steering angle: ``L / tan(steer)``.

    Returns ``inf`` for ``steer == 0``; the sign follows the steering (positive = left).
    """
    # BEGIN TODO 1
    steer = float(steer)
    if abs(steer) < 1e-15:
        return math.inf
    return float(wheelbase / math.tan(steer))
    # END TODO 1


# ============================================================================ TODO 2 · grid planning
def inflate(grid, radius_cells: int):
    """Grow obstacles by ``radius_cells`` (disc kernel) so the car can be planned as a point. Given."""
    g = np.asarray(grid, bool)
    out = g.copy()
    r = int(radius_cells)
    H, W = g.shape
    for dr in range(-r, r + 1):
        for dc in range(-r, r + 1):
            if dr * dr + dc * dc > r * r + 0.5 or (dr == 0 and dc == 0):
                continue
            src = g[max(0, -dr):H - max(0, dr), max(0, -dc):W - max(0, dc)]
            out[max(0, dr):H - max(0, -dr), max(0, dc):W - max(0, -dc)] |= src
    return out


def astar(blocked, start, goal):
    """A* between two ``(row, col)`` cells of a boolean grid (``True`` = blocked).

    8-connected moves (cost 1 straight, sqrt(2) diagonal), Euclidean heuristic, and no corner cutting:
    a diagonal move is forbidden when either of the two cells it passes between is blocked.

    Returns:
        List of ``(row, col)`` from start to goal (both included), or ``None`` if unreachable.
    """
    # BEGIN TODO 2
    g = np.asarray(blocked, dtype=bool)
    H, W = g.shape
    start, goal = tuple(map(int, start)), tuple(map(int, goal))
    for r, c in (start, goal):
        if not (0 <= r < H and 0 <= c < W) or g[r, c]:
            return None
    if start == goal:
        return [start]
    moves = [(dr, dc, math.hypot(dr, dc))
             for dr in (-1, 0, 1) for dc in (-1, 0, 1) if dr or dc]
    def heuristic(p):
        return math.hypot(goal[0] - p[0], goal[1] - p[1])
    best = {start: 0.0}
    parent = {}
    queue = [(heuristic(start), 0.0, start)]
    while queue:
        _, cost, cur = heapq.heappop(queue)
        if cost > best.get(cur, math.inf) + 1e-12:
            continue
        if cur == goal:
            path = [cur]
            while cur in parent:
                cur = parent[cur]
                path.append(cur)
            return path[::-1]
        r, c = cur
        for dr, dc, step in moves:
            nr, nc = r + dr, c + dc
            if not (0 <= nr < H and 0 <= nc < W) or g[nr, nc]:
                continue
            if dr and dc and (g[r, nc] or g[nr, c]):
                continue
            nxt, new_cost = (nr, nc), cost + step
            if new_cost + 1e-12 < best.get(nxt, math.inf):
                best[nxt], parent[nxt] = new_cost, cur
                heapq.heappush(queue, (new_cost + heuristic(nxt), new_cost, nxt))
    return None
    # END TODO 2


def plan_parking(env, margin_cells: int = 1, margin: float = 0.3, radius: float = 3.0, spacing: float = 0.25):
    """Path from ``env.start`` to ``env.goal`` in a ``parking_aa`` scenario.

    Steps: inflate the grid by ``margin_cells + 1`` (fall back to thinner margins if no path), free the
    start and goal cells, run ``astar``, convert cells to their centres in metres, pin the first and last
    point to the exact start and goal, then remove waypoints while the straight shortcut stays clear
    (every 0.25 m the car footprint ``env.pose_free(x, y, heading)`` is free, also shifted ``margin`` m to
    either side),
    round every corner with the given ``fillet`` (arc of ``radius`` m, so curvature <= 1/radius where the
    arc fits; ``env.check_path`` wants <= 0.40 1/m) and resample every ``spacing`` metres: the built-in follower looks for the NEAREST waypoint, so a
    sparse path cannot be followed.

    Returns:
        ``(n, 2)`` array of ``[x, y]`` (m), or ``None``.
    """
    # BEGIN TODO 2
    grid = np.asarray(env.grid, dtype=bool)
    start_pose, goal_pose = env.start, env.goal
    start_cell = env.cell_of(start_pose[0], start_pose[1])
    goal_cell = env.cell_of(goal_pose[0], goal_pose[1])
    cells = None
    for extra in (1, 0, -1, -2):
        inflated = inflate(grid, max(0, int(margin_cells) + extra))
        inflated[start_cell] = False
        inflated[goal_cell] = False
        cells = astar(inflated, start_cell, goal_cell)
        if cells is not None:
            break
    if cells is None:
        return None
    points = np.asarray([((c + 0.5) * env.cell, (r + 0.5) * env.cell) for r, c in cells], float)
    points[0] = start_pose[:2]
    points[-1] = goal_pose[:2]
    def shortcut_free(a, b):
        delta = b - a
        length = float(np.linalg.norm(delta))
        n = max(1, int(math.ceil(length / 0.25)))
        heading = math.atan2(delta[1], delta[0])
        # Check the car footprint and two lateral clearance samples along the shortcut.
        normal = np.array([-math.sin(heading), math.cos(heading)])
        for u in np.linspace(0.0, 1.0, n + 1):
            q = a + u * delta
            for off in (0.0, float(margin), -float(margin)):
                z = q + off * normal
                if not env.pose_free(float(z[0]), float(z[1]), heading):
                    return False
        return True
    # Greedily remove intermediate grid points when the direct segment remains clear.
    simplified = [points[0]]
    i = 0
    while i < len(points) - 1:
        j = len(points) - 1
        while j > i + 1 and not shortcut_free(points[i], points[j]):
            j -= 1
        simplified.append(points[j])
        i = j
    path = np.asarray(simplified, float)
    def free(x, y, heading):
        return env.pose_free(float(x), float(y), float(heading))
    rounded = fillet(path, radius, free, step=min(float(spacing), 0.25))
    return resample(rounded, spacing)
    # END TODO 2


def fillet(path, radius: float, free, step: float = 0.25):
    """Replace each corner of a polyline by a circular arc tangent to both legs. Given.

    The arc radius is ``radius``, smaller if a leg is too short (an arc may use at most half of a middle
    leg and all but 0.5 m of a first or last leg) or if ``free(x, y, heading)`` fails on the arc; a corner
    whose radius drops under 1 m is kept sharp.
    """
    p = np.asarray(path, float)
    if len(p) < 3:
        return p
    out = [p[0]]
    for i in range(1, len(p) - 1):
        a, c, b = p[i - 1], p[i], p[i + 1]
        l1, l2 = np.hypot(*(c - a)), np.hypot(*(b - c))
        u1, u2 = (c - a) / l1, (b - c) / l2
        cross = u1[0] * u2[1] - u1[1] * u2[0]
        theta = math.atan2(abs(cross), float(u1 @ u2))  # turning angle
        if theta < 1e-3:
            out.append(c)
            continue
        cap1 = l1 - 0.5 if i == 1 else 0.5 * l1
        cap2 = l2 - 0.5 if i == len(p) - 2 else 0.5 * l2
        r = min(radius, max(min(cap1, cap2), 0.0) / math.tan(theta / 2))
        arc = None
        while r >= 1.0:
            t = r * math.tan(theta / 2)
            start = c - u1 * t
            normal = np.array([-u1[1], u1[0]]) * math.copysign(1.0, cross)
            centre = start + normal * r
            n = max(2, int(math.ceil(r * theta / step)))
            phi0 = math.atan2(*(start - centre)[::-1])
            phis = phi0 + math.copysign(1.0, cross) * theta * np.arange(n + 1) / n
            cand = centre + r * np.stack([np.cos(phis), np.sin(phis)], axis=1)
            heads = phis + math.copysign(math.pi / 2, cross)
            if all(free(q[0], q[1], h) for q, h in zip(cand, heads)):
                arc = cand
                break
            r *= 0.7
        out.extend(arc if arc is not None else [c])
    out.append(p[-1])
    return np.array(out)




def resample(path, spacing: float = 0.25):
    """Points every ``spacing`` metres along a polyline (first and last point kept). Given."""
    p = np.asarray(path, float)
    cum = np.concatenate([[0.0], np.cumsum(np.hypot(*np.diff(p, axis=0).T))])
    if cum[-1] < 1e-9:
        return p[:1].copy()
    s = np.append(np.arange(0.0, cum[-1], spacing), cum[-1])
    return np.stack([np.interp(s, cum, p[:, 0]), np.interp(s, cum, p[:, 1])], axis=1)


# ============================================================================ TODO 3 · lane change
def quintic_lane_change(road, s0: float, d0: float, d_dot0: float, d1: float, v: float, T: float, dt: float = 0.1):
    """Lateral quintic ``d(t) = sum c_i t^i`` from ``d0`` to ``d1`` in ``T`` seconds at constant speed ``v``.

    Boundary conditions: ``d(0) = d0``, ``d'(0) = d_dot0``, ``d''(0) = 0``, ``d(T) = d1``, ``d'(T) = d''(T) = 0``.
    Sample ``t = 0, dt, ..., T``; ``s = s0 + v t``; ``xy`` from ``road.to_xy(s, d)``.

    Returns:
        dict ``t, s, d, xy (n, 2), jerk_cost`` (``sum(d'''(t)^2) * dt``) and ``coeffs`` (6,), lowest order first.
    """
    # BEGIN TODO 3
    T, dt = float(T), float(dt)
    if T <= 0.0 or dt <= 0.0:
        raise ValueError("T and dt must be positive")
    # c0..c2 follow initial position, velocity and acceleration; solve c3..c5 at T.
    c0, c1, c2 = float(d0), float(d_dot0), 0.0
    rhs = np.array([float(d1) - c0 - c1*T,
                    -c1,
                    0.0])
    mat = np.array([[T**3, T**4, T**5],
                    [3*T**2, 4*T**3, 5*T**4],
                    [6*T, 12*T**2, 20*T**3]], dtype=float)
    coeffs = np.array([c0, c1, c2, *np.linalg.solve(mat, rhs)], dtype=float)
    t = np.arange(0.0, T, dt)
    t = np.append(t, T)
    d = sum(coeffs[i] * t**i for i in range(6))
    s = float(s0) + float(v) * t
    x, y, _ = road.to_xy(s, d)
    jerk = 6*coeffs[3] + 24*coeffs[4]*t + 60*coeffs[5]*t**2
    return {"t": t, "s": s, "d": d, "xy": np.stack([x, y], axis=1),
            "jerk_cost": float(np.sum(jerk**2) * dt), "coeffs": coeffs}
    # END TODO 3


def min_duration(D: float, a_lat_max: float = 2.0, j_lat_max: float = 4.0) -> float:
    """Shortest ``T`` (s) for a rest-to-rest quintic of lateral size ``|D|`` (m) that respects both limits.

    For that quintic the peak lateral acceleration is ``10 / sqrt(3) * D / T^2`` and the peak jerk is
    ``60 * D / T^3`` (derive them: maxima of ``d''`` and ``d'''``).
    """
    # BEGIN TODO 3
    D = abs(float(D))
    if D == 0.0:
        return 0.0
    if a_lat_max <= 0.0 or j_lat_max <= 0.0:
        raise ValueError("acceleration and jerk limits must be positive")
    t_acc = math.sqrt((10.0 / math.sqrt(3.0)) * D / a_lat_max)
    t_jerk = (60.0 * D / j_lat_max) ** (1.0 / 3.0)
    return max(t_acc, t_jerk)
    # END TODO 3


# ============================================================================ TODO 4 · PID
def pid_step(state, err: float, dt: float, kp: float, ki: float = 0.0, kd: float = 0.0,
             limit: float = float("inf"), i_limit: float = float("inf")):
    """One PID step without hidden state; ``state = (integral, previous_error)``, start with ``(0.0, None)``.

    ``integral`` is clamped to ``[-i_limit, i_limit]`` (anti wind-up); the derivative is 0 on the first call;
    ``u = kp e + ki integral + kd de/dt`` is clipped to ``[-limit, limit]``.

    Returns:
        ``(u, (integral, err))``.
    """
    # BEGIN TODO 4
    integral, prev = state
    integral = float(np.clip(float(integral) + float(err) * float(dt), -i_limit, i_limit))
    derivative = 0.0 if prev is None else (float(err) - float(prev)) / float(dt)
    u = kp * err + ki * integral + kd * derivative
    return float(np.clip(u, -limit, limit)), (integral, float(err))
    # END TODO 4


# ============================================================================ TODO 5 · steering laws
def pure_pursuit(pose, target, wheelbase: float = WHEELBASE) -> float:
    """Steering (rad) that puts a bicycle at ``pose = (x, y, yaw)`` on a circle through ``target = (x, y)``.

    With ``(lx, ly)`` the target in the car frame and ``l^2 = lx^2 + ly^2``: ``atan2(2 L ly, l^2)`` (0 if ``l^2 < 1e-6``).
    """
    # BEGIN TODO 5
    x, y, yaw = np.asarray(pose, dtype=float)[:3]
    dx, dy = np.asarray(target, dtype=float)[:2] - np.array([x, y])
    lx = math.cos(yaw) * dx + math.sin(yaw) * dy
    ly = -math.sin(yaw) * dx + math.cos(yaw) * dy
    l2 = lx*lx + ly*ly
    if l2 < 1e-6:
        return 0.0
    return math.atan2(2.0 * wheelbase * ly, l2)
    # END TODO 5


def stanley(pose, v: float, path_xy, path_yaw, k: float = 1.2, k_soft: float = 1.0, wheelbase: float = WHEELBASE) -> float:
    """Stanley steering (rad) measured at the front axle (``pose`` is the car centre, front = centre + L/2).

    Nearest path point ``p`` to the front axle; cross-track error ``e`` positive when the axle is LEFT of the path;
    return ``wrap(path_yaw[p] - yaw) + atan2(-k e, v + k_soft)``.
    """
    # BEGIN TODO 5
    pose = np.asarray(pose, dtype=float)
    path = np.asarray(path_xy, dtype=float)
    headings = np.asarray(path_yaw, dtype=float)
    front = pose[:2] + (wheelbase / 2.0) * np.array([math.cos(pose[2]), math.sin(pose[2])])
    idx = int(np.argmin(np.sum((path - front) ** 2, axis=1)))
    tangent = np.array([math.cos(headings[idx]), math.sin(headings[idx])])
    # Positive e means front axle lies to the left of the path tangent.
    e = tangent[0] * (front[1] - path[idx, 1]) - tangent[1] * (front[0] - path[idx, 0])
    return _wrap(float(headings[idx]) - float(pose[2])) + math.atan2(-k * e, float(v) + k_soft)
    # END TODO 5


# ============================================================================ TODO 6 · lane keeper
class LaneKeeper:
    """Keeps the lane the car starts in at ``v_set`` (curve speed limit applied), no lane changes.

    Args:
        road: ``avsim.road.Road``.
        v_set: Cruise speed (m/s).
        law: ``'stanley'`` or ``'pure_pursuit'``.
        k: Stanley gain.
        ld_gain: Pure-pursuit look-ahead ``max(ld_min, ld_gain * v)`` (m).
        ld_min: Minimum look-ahead (m).
        ff: Add curvature feed-forward ``atan(L * kappa)`` to Stanley.
        kp_v, ki_v: PI gains of the speed loop (``pid_step``).

    ``LaneKeeper(...)(obs) -> (steer, accel)``.
    """

    def __init__(self, road, v_set: float = 23.0, law: str = "stanley", k: float = 1.2, ld_gain: float = 0.5,
                 ld_min: float = 4.0, ff: bool = True, kp_v: float = 0.6, ki_v: float = 0.05):
        if law not in ("stanley", "pure_pursuit"):
            raise ValueError("law must be 'stanley' or 'pure_pursuit'")
        self.road, self.v_set, self.law, self.k = road, v_set, law, k
        self.ld_gain, self.ld_min, self.ff, self.kp_v, self.ki_v = ld_gain, ld_min, ff, kp_v, ki_v
        self.lane_d = None
        self.pid = (0.0, None)

    def __call__(self, obs):
        # BEGIN TODO 6
        ego = np.asarray(obs["ego"], dtype=float)
        s, d, _ = (float(q) for q in obs["frenet"])
        if self.lane_d is None:
            lane = int(self.road.lane_index(d))
            self.lane_d = float(self.road.lane_d(lane))
        speed = float(ego[3])
        ref_s = s + max(self.ld_min, self.ld_gain * speed)
        tx, ty, tyaw = self.road.to_xy(ref_s, self.lane_d)
        if self.law == "pure_pursuit":
            steer = pure_pursuit(ego[:3], np.array([tx, ty]))
        else:
            # Use nearby centreline points shifted to the selected lane.
            ss = np.clip(s + np.arange(-20.0, 80.1, 2.0), 0.0, self.road.length)
            dd = np.full_like(ss, self.lane_d)
            px, py, pyaw = self.road.to_xy(ss, dd)
            steer = stanley(ego[:3], speed, np.stack([px, py], axis=1), pyaw, k=self.k)
            if self.ff:
                steer += math.atan(WHEELBASE * float(self.road.curvature_at(s)))
        target_speed = curve_speed(self.road, s, self.v_set)
        accel, self.pid = pid_step(self.pid, target_speed - speed, 0.05, self.kp_v, self.ki_v,
                                   limit=2.0, i_limit=20.0)
        return float(np.clip(steer, -MAX_STEER, MAX_STEER)), accel
        # END TODO 6


# ============================================================================ TODO 7 · full driver
class Controller(DriverScaffold):
    """Driver for ``drive_course``: ``Controller(road)(obs) -> (steer_rad, accel_mps2, extras)``.

    Given by the scaffold: ``perceive``, ``lead_gap``, ``lane_is_safe``, ``blocked_ahead``, ``speed_command``.
    You write the behaviour: when to change lane (a slower car blocks us and the target lane is safe; go back
    right when the right lane is free), the lateral plan (``quintic_lane_change`` with ``T = max(t_lc,
    min_duration(...))``) and the tracking (Stanley on the planned ``d`` + curvature feed-forward).
    """

    def __init__(self, road, v_set: float = 23.0, t_lc: float = 4.5, k_lat: float = 1.5, k_soft: float = 2.0,
                 **scaffold_kw):
        super().__init__(road, v_set, t_lc, **scaffold_kw)   # e.g. j_brake, j_up
        self.k_lat, self.k_soft = k_lat, k_soft
        self.plan = None       # dict from quintic_lane_change while a lane change is running
        self.target = None     # lane index we are driving in / towards
        self.accel = 0.0
        self.cooldown = 0.0    # seconds before another lane change may start

    def _d_ref(self, t, lane_d):
        """Lateral reference (m) at time ``t``: the running quintic, else the target lane centre (no side effects)."""
        # BEGIN TODO 7
        if self.plan is None:
            return float(lane_d)
        tt = float(np.clip(t, self.plan["t"][0], self.plan["t"][-1]))
        return float(np.interp(tt, self.plan["t"], self.plan["d"]))
        # END TODO 7

    def _decide(self, obs, s, d, v, acts):
        """Pick the target lane; start a quintic plan when it changes."""
        # BEGIN TODO 7
        dt = 0.05
        self.cooldown = max(0.0, self.cooldown - dt)
        acts = self.perceive(obs)
        lane_now = int(self.road.lane_index(d))
        if self.target is None:
            self.target = lane_now
        desired = self.target
        lane_d = float(self.road.lane_d(self.target))
        if self.plan is None and self.cooldown <= 0.0:
            # Return right after the obstacle is passed; otherwise move one lane left
            # when blocked and the adjacent lane has acceptable gaps.
            right = self.target - 1
            if self.target > 0 and self.lane_is_safe(right, s, d, v, acts):
                if self.lead_gap(self.road.lane_d(self.target), s, acts) is None:
                    desired = right
            if desired == self.target and self.target < self.road.lanes - 1:
                lead = self.lead_gap(lane_d, s, acts)
                if (self.blocked_ahead(lane_d, s, v, acts) and
                        self.lane_is_safe(self.target + 1, s, d, v, acts)):
                    desired = self.target + 1
            if desired != self.target:
                target_d = float(self.road.lane_d(desired))
                T = max(self.t_lc, min_duration(target_d - d))
                self.plan = quintic_lane_change(self.road, s, d, 0.0, target_d, max(v, 1.0), T)
                self.plan_start = float(obs["t"])
                self.target = desired
                self.cooldown = T + 1.0
        return acts
        # END TODO 7

    def __call__(self, obs):
        # BEGIN TODO 7
        ego = np.asarray(obs["ego"], dtype=float)
        s, d, epsi = (float(q) for q in obs["frenet"])
        v = float(ego[3])
        acts = self._decide(obs, s, d, v, None)
        lane_d = float(self.road.lane_d(self.target if self.target is not None else int(self.road.lane_index(d))) )
        t_plan = float(obs["t"] - getattr(self, "plan_start", obs["t"]))
        d_ref = self._d_ref(t_plan, lane_d)
        # Stanley path uses a local Frenet reference; its sign convention is positive-left.
        e = d - d_ref
        steer = -epsi + math.atan2(-self.k_lat * e, max(v, 0.0) + self.k_soft)
        kappa = float(self.road.curvature_at(s))
        steer += math.atan(WHEELBASE * kappa)
        lead = self.lead_gap(lane_d, s, acts)
        # Keep ACC focused on the lane being driven toward. Treating every lane
        # as a lead lane makes unrelated traffic in adjacent lanes hold the ego
        # car below cruising speed for the whole episode.
        lanes_d = [lane_d]
        self.accel = self.speed_command(s, d, v, lanes_d, acts, self.accel)
        if self.plan is not None and t_plan >= float(self.plan["t"][-1]):
            self.plan = None
            self.plan_start = float(obs["t"])
        elif self.plan is None:
            self.plan_start = float(obs["t"])
        extras = {"target_lane": self.target, "d_ref": d_ref, "lead": lead}
        return float(np.clip(steer, -MAX_STEER, MAX_STEER)), float(self.accel), extras
        # END TODO 7


# ============================================================================ Bonus · MPC and safety filter
def mpc_step(e_y: float, e_psi: float, v, kappa, steer_prev: float = 0.0, ref=0.0, horizon: int = 15, dt: float = 0.1,
             q_y: float = 2.0, q_psi: float = 0.5, r: float = 0.5, r_rate: float = 2.0, wheelbase: float = WHEELBASE,
             max_steer: float = MAX_STEER, max_rate: float = 1.2, iters: int = 60, warm=None):
    """Lateral MPC on ``e_y += v dt e_psi``, ``e_psi += (v dt / L) u - v kappa dt`` (same signature as ``avsim.stubs``).

    The predicted errors are linear in ``u``, so the cost is a quadratic ``0.5 u^T H u + g^T u + c``. Solve it by
    projected gradient (step ``1 / lambda_max(H)``), projecting after every step onto ``|u| <= max_steer`` and the
    rate limit (clip each ``u[k]`` to ``u[k-1] +- max_rate dt`` in order).

    Returns:
        ``(steer, info)`` with ``info = {"u": (N,), "e_y": (N+1,), "e_psi": (N+1,), "cost": float}``.
    """
    # BEGIN BONUS
    N = int(horizon)
    if N <= 0:
        raise ValueError("horizon must be positive")
    v, dt = float(v), float(dt)
    kap = np.broadcast_to(np.asarray(kappa, float), (N,))
    refs = np.broadcast_to(np.asarray(ref, float), (N + 1,))
    F = np.array([[1.0, v * dt], [0.0, 1.0]])
    G = np.array([0.0, v * dt / wheelbase])
    x0 = np.array([float(e_y), float(e_psi)])

    # Build the affine prediction x[k] = base[k] + B[k] @ u.
    base = np.zeros((N + 1, 2), float)
    B = np.zeros((N + 1, 2, N), float)
    base[0] = x0
    for k in range(N):
        c = np.array([0.0, -v * kap[k] * dt])
        base[k + 1] = F @ base[k] + c
        B[k + 1] = F @ B[k]
        B[k + 1, :, k] += G

    # Stack weighted state residuals, steering effort, and steering-rate effort.
    A_blocks, b_blocks = [], []
    for k in range(1, N + 1):
        W = np.diag([math.sqrt(max(q_y, 0.0)), math.sqrt(max(q_psi, 0.0))])
        A_blocks.append(W @ B[k])
        b_blocks.append(W @ (base[k] - np.array([refs[min(k, N)], 0.0])))
    if r > 0:
        A_blocks.append(math.sqrt(r) * np.eye(N))
        b_blocks.append(np.zeros(N))
    D = np.eye(N)
    D[1:, :-1] -= np.eye(N - 1)
    offset = np.zeros(N)
    offset[0] = -float(steer_prev)
    if r_rate > 0:
        A_blocks.append(math.sqrt(r_rate) * D)
        b_blocks.append(math.sqrt(r_rate) * offset)
    A = np.vstack(A_blocks)
    b = np.concatenate(b_blocks)
    H = A.T @ A
    g = A.T @ b
    eigmax = float(np.linalg.eigvalsh(H)[-1]) if N else 0.0
    step = 1.0 / max(eigmax, 1e-9)

    if warm is None or np.asarray(warm).shape != (N,):
        u = np.full(N, float(steer_prev), dtype=float)
    else:
        u = np.asarray(warm, float).copy()

    def project(q):
        z = np.empty_like(q)
        previous = float(steer_prev)
        rate_step = max_rate * dt
        for i, val in enumerate(q):
            val = float(np.clip(val, -max_steer, max_steer))
            val = float(np.clip(val, previous - rate_step, previous + rate_step))
            z[i] = val
            previous = val
        return z

    u = project(u)
    for _ in range(max(1, int(iters))):
        nxt = project(u - step * (H @ u + g))
        if np.max(np.abs(nxt - u)) < 1e-9:
            u = nxt
            break
        u = nxt

    ey = np.empty(N + 1, float)
    epsi = np.empty(N + 1, float)
    ey[0], epsi[0] = x0
    for k in range(N):
        ey[k + 1] = ey[k] + v * dt * epsi[k]
        epsi[k + 1] = epsi[k] + (v * dt / wheelbase) * u[k] - v * kap[k] * dt
    residual = A @ u + b
    cost = float(residual @ residual)
    return float(u[0]), {"u": u, "e_y": ey, "e_psi": epsi, "cost": cost}
    # END BONUS


def safety_filter(steer: float, accel: float, v: float, gap=None, v_lead: float = 0.0, a_lat_max: float = 3.0,
                  ttc_min: float = 3.0, d0: float = 5.0, a_brake: float = -6.0, wheelbase: float = WHEELBASE):
    """Last layer before the actuators: change the command only when it is unsafe.

    1. Lateral: the bicycle at speed ``v`` and steering ``delta`` has ``a_lat = v^2 tan(delta) / L``; clamp
       ``|delta| <= atan(a_lat_max L / v^2)``.
    2. Longitudinal: with a car ahead (``gap`` m, closing speed ``v - v_lead > 0``) and time to collision
       ``gap / (v - v_lead) < ttc_min``, command at most the deceleration that stops the closing before
       ``d0``: ``-(v - v_lead)^2 / (2 max(gap - d0, 0.5))`` (and never weaker than the planner's command).

    Returns:
        ``(steer, accel, info)`` with ``info = {"lat_clamped": bool, "ttc": float, "brake": bool}``.
    """
    # BEGIN BONUS
    steer, accel, v = float(steer), float(accel), max(float(v), 0.0)
    steer_limit = MAX_STEER
    if v > 1e-9:
        steer_limit = min(steer_limit, math.atan(max(float(a_lat_max), 0.0) * wheelbase / (v * v)))
    steer_out = float(np.clip(steer, -steer_limit, steer_limit))
    lat_clamped = abs(steer_out - steer) > 1e-12

    closing = v - float(v_lead)
    ttc = math.inf
    brake = False
    accel_out = accel
    if gap is not None and closing > 1e-9:
        ttc = float(gap) / closing
        if ttc < float(ttc_min):
            distance = max(float(gap) - float(d0), 0.5)
            required = -(closing * closing) / (2.0 * distance)
            # Respect the configured physical brake bound, while retaining any
            # stronger braking already requested by the planner.
            required = max(float(a_brake), required)
            accel_out = min(accel, required)
            brake = accel_out < accel - 1e-12
    return steer_out, float(accel_out), {"lat_clamped": bool(lat_clamped), "ttc": float(ttc), "brake": bool(brake)}
    # END BONUS
