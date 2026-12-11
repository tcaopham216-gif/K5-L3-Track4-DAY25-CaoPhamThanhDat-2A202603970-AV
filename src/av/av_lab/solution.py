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
    x, y, yaw, v = state
    beta = math.atan(0.5 * math.tan(steer))
    return np.array([
        x + v * math.cos(yaw + beta) * dt,
        y + v * math.sin(yaw + beta) * dt,
        yaw + 2 * v / wheelbase * math.sin(beta) * dt,
        max(0.0, v + accel * dt),
    ])
    # END TODO 1


def turning_radius(steer: float, wheelbase: float = WHEELBASE) -> float:
    """Radius (m) of the circle driven by the rear axle at a constant steering angle: ``L / tan(steer)``.

    Returns ``inf`` for ``steer == 0``; the sign follows the steering (positive = left).
    """
    # BEGIN TODO 1
    return math.inf if steer == 0 else wheelbase / math.tan(steer)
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
    grid = np.asarray(blocked, dtype=bool)
    height, width = grid.shape
    start, goal = tuple(start), tuple(goal)

    def free(row, col):
        return 0 <= row < height and 0 <= col < width and not grid[row, col]

    if not (free(*start) and free(*goal)):
        return None
    cost = {start: 0.0}
    parent = {}
    queue = [(math.dist(start, goal), 0.0, start)]
    moves = [(dr, dc, math.hypot(dr, dc))
             for dr in (-1, 0, 1) for dc in (-1, 0, 1) if dr or dc]
    while queue:
        _, distance, cell = heapq.heappop(queue)
        if distance > cost[cell]:
            continue
        if cell == goal:
            path = [cell]
            while cell != start:
                cell = parent[cell]
                path.append(cell)
            return path[::-1]

        row, col = cell
        for dr, dc, step in moves:
            nxt = (row + dr, col + dc)
            if not free(*nxt):
                continue
            if dr and dc and (grid[row, col + dc] or grid[row + dr, col]):
                continue
            candidate = distance + step
            if candidate < cost.get(nxt, math.inf):
                cost[nxt] = candidate
                parent[nxt] = cell
                heapq.heappush(queue, (candidate + math.dist(nxt, goal), candidate, nxt))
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
    start = np.asarray(env.start[:2], float)
    goal = np.asarray(env.goal[:2], float)
    start_cell, goal_cell = env.cell_of(*start), env.cell_of(*goal)

    def clear_pose(x, y, heading):
        dx, dy = -clearance * math.sin(heading), clearance * math.cos(heading)
        return all(env.pose_free(x + sign * dx, y + sign * dy, heading)
                   for sign in (-1, 0, 1))

    def clear_segment(a, b):
        dx, dy = b - a
        heading = math.atan2(dy, dx)
        count = max(1, math.ceil(math.hypot(dx, dy) / 0.25))
        return all(clear_pose(x, y, heading) for x, y in np.linspace(a, b, count + 1))

    # Preserve the nose-in approach by planning to a point just outside the bay.
    goal_dir = np.array([math.cos(env.goal[2]), math.sin(env.goal[2])])
    for depth in (6.0, 5.0, 4.0, 3.0, 0.0):
        approach = goal - depth * goal_dir
        approach_cell = env.cell_of(*approach)
        for padding in range(max(0, margin_cells + 1), -1, -1):
            grid = inflate(env.grid, padding)
            grid[start_cell] = grid[approach_cell] = grid[goal_cell] = False
            cells = astar(grid, start_cell, approach_cell)
            if not cells or len(cells) < 2:
                continue
            points = (np.asarray(cells)[:, ::-1] + 0.5) * env.cell
            points[0], points[-1] = start, approach
            for clearance in dict.fromkeys((margin, margin / 2, 0.0)):
                if depth and not clear_segment(approach, goal):
                    continue
                corners = [start]
                i = 0
                while i < len(points) - 1:
                    j = next((j for j in range(len(points) - 1, i, -1)
                              if clear_segment(points[i], points[j])), None)
                    if j is None:
                        break
                    corners.append(points[j])
                    i = j
                if i != len(points) - 1:
                    continue
                if depth:
                    corners.append(goal)
                path = resample(fillet(corners, radius, clear_pose), spacing)
                check = env.check_path(path)
                if check["valid"] and check["curvature_ok"]:
                    return path
    return None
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
    if T <= 0 or dt <= 0:
        raise ValueError("T and dt must be positive")
    shift = d1 - d0
    coeffs = np.array([d0, d_dot0, 0.0,
                       (10 * shift - 6 * d_dot0 * T) / T**3,
                       (-15 * shift + 8 * d_dot0 * T) / T**4,
                       (6 * shift - 3 * d_dot0 * T) / T**5])
    t = np.arange(0.0, T, dt)
    t = np.append(t[t < T - 1e-12], T)
    s = s0 + v * t
    d = np.polynomial.polynomial.polyval(t, coeffs)
    jerk = np.polynomial.polynomial.polyval(t, np.polynomial.polynomial.polyder(coeffs, 3))
    x, y, _ = road.to_xy(s, d)
    return {"t": t, "s": s, "d": d, "xy": np.column_stack((x, y)),
            "jerk_cost": float(jerk @ jerk * dt), "coeffs": coeffs}
    # END TODO 3


def min_duration(D: float, a_lat_max: float = 2.0, j_lat_max: float = 4.0) -> float:
    """Shortest ``T`` (s) for a rest-to-rest quintic of lateral size ``|D|`` (m) that respects both limits.

    For that quintic the peak lateral acceleration is ``10 / sqrt(3) * D / T^2`` and the peak jerk is
    ``60 * D / T^3`` (derive them: maxima of ``d''`` and ``d'''``).
    """
    # BEGIN TODO 3
    distance = abs(D)
    return max(math.sqrt(10 * distance / (math.sqrt(3) * a_lat_max)),
               (60 * distance / j_lat_max) ** (1 / 3))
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
    integral, previous = state
    integral = max(-i_limit, min(i_limit, integral + err * dt))
    derivative = 0.0 if previous is None else (err - previous) / dt
    command = kp * err + ki * integral + kd * derivative
    return max(-limit, min(limit, command)), (integral, err)
    # END TODO 4


# ============================================================================ TODO 5 · steering laws
def pure_pursuit(pose, target, wheelbase: float = WHEELBASE) -> float:
    """Steering (rad) that puts a bicycle at ``pose = (x, y, yaw)`` on a circle through ``target = (x, y)``.

    With ``(lx, ly)`` the target in the car frame and ``l^2 = lx^2 + ly^2``: ``atan2(2 L ly, l^2)`` (0 if ``l^2 < 1e-6``).
    """
    # BEGIN TODO 5
    x, y, yaw = pose
    dx, dy = target[0] - x, target[1] - y
    length_squared = dx * dx + dy * dy
    if length_squared < 1e-6:
        return 0.0
    lateral = dy * math.cos(yaw) - dx * math.sin(yaw)
    return math.atan2(2 * wheelbase * lateral, length_squared)
    # END TODO 5


def stanley(pose, v: float, path_xy, path_yaw, k: float = 1.2, k_soft: float = 1.0, wheelbase: float = WHEELBASE) -> float:
    """Stanley steering (rad) measured at the front axle (``pose`` is the car centre, front = centre + L/2).

    Nearest path point ``p`` to the front axle; cross-track error ``e`` positive when the axle is LEFT of the path;
    return ``wrap(path_yaw[p] - yaw) + atan2(-k e, v + k_soft)``.
    """
    # BEGIN TODO 5
    x, y, yaw = pose
    front = np.array([x + wheelbase / 2 * math.cos(yaw),
                      y + wheelbase / 2 * math.sin(yaw)])
    offsets = front - np.asarray(path_xy)
    nearest = int(np.argmin(np.sum(offsets**2, axis=1)))
    heading = path_yaw[nearest]
    dx, dy = offsets[nearest]
    error = -dx * math.sin(heading) + dy * math.cos(heading)
    return _wrap(heading - yaw) + math.atan2(-k * error, v + k_soft)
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
        x, y, yaw, v = obs["ego"][:4]
        s, d, _ = obs["frenet"]
        if self.lane_d is None:
            self.lane_d = float(self.road.lane_d(self.road.lane_index(d)))
        if self.law == "pure_pursuit":
            lookahead = max(self.ld_min, self.ld_gain * v)
            # Pure pursuit uses rear-axle geometry.
            rear = (x - WHEELBASE / 2 * math.cos(yaw), y - WHEELBASE / 2 * math.sin(yaw), yaw)
            steer = pure_pursuit(rear, self.road.to_xy(s + lookahead, self.lane_d)[:2])
        else:
            samples = s + np.linspace(-1.0, 5.0, 25)
            px, py, headings = self.road.to_xy(samples, self.lane_d)
            steer = stanley((x, y, yaw), v, np.column_stack((px, py)), headings, k=self.k)
            if self.ff:
                steer += math.atan(WHEELBASE * self.road.curvature_at(s + WHEELBASE / 2))
        target = curve_speed(self.road, s, self.v_set)
        accel, self.pid = pid_step(self.pid, target - v, 0.05, self.kp_v, self.ki_v,
                                   limit=2.0, i_limit=5.0)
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
            return lane_d
        elapsed = np.clip(t - self.plan["start"], 0.0, self.plan["t"][-1])
        return np.polynomial.polynomial.polyval(elapsed, self.plan["coeffs"])
        # END TODO 7

    def _decide(self, obs, s, d, v, acts):
        """Pick the target lane; start a quintic plan when it changes."""
        # BEGIN TODO 7
        t = obs["t"]
        if self.target is None:
            self.target = int(self.road.lane_index(d))
        if self.plan is not None:
            if t - self.plan["start"] < self.plan["t"][-1]:
                return
            self.plan = None
            self.cooldown = t + 1.0
        if t < self.cooldown:
            return

        lane = self.target
        current = float(self.road.lane_d(lane))
        blocked = self.blocked_ahead(current, s, v, acts)
        for candidate in (lane - 1, lane + 1):
            if candidate > lane and not blocked:
                break
            if not self.lane_is_safe(candidate, s, d, v, acts):
                continue
            target = float(self.road.lane_d(candidate))
            lead = self.lead_gap(target, s, acts)
            if lead and lead[0] < 8 + 1.6 * v + 3 * max(v - lead[1], 0.0):
                continue
            lateral_speed = v * math.sin(obs["frenet"][2])
            duration = max(self.t_lc, min_duration(target - d))
            self.plan = quintic_lane_change(self.road, s, d, lateral_speed, target, v, duration)
            self.plan.update(start=t, source=current)
            self.target = candidate
            return
        # END TODO 7

    def __call__(self, obs):
        # BEGIN TODO 7
        x, y, yaw, v = obs["ego"][:4]
        s, d, _ = obs["frenet"]
        t = obs["t"]
        acts = self.perceive(obs)
        self._decide(obs, s, d, v, acts)
        lane_d = float(self.road.lane_d(self.target))
        offsets = np.linspace(-3.0, 7.0, 41)
        stations = s + offsets
        offsets_d = self._d_ref(t + offsets / max(v, 2.0), lane_d)
        px, py, _ = self.road.to_xy(stations, offsets_d)
        headings = np.unwrap(np.arctan2(np.gradient(py), np.gradient(px)))
        curvature = np.gradient(headings) / np.maximum(np.hypot(np.gradient(px), np.gradient(py)), 1e-6)
        kappa = float(np.interp(WHEELBASE / 2, offsets, curvature))
        steer = stanley((x, y, yaw), v, np.column_stack((px, py)), headings, k=self.k_lat, k_soft=self.k_soft)
        steer += math.atan(WHEELBASE * kappa)

        lanes = [lane_d]
        if self.plan is not None and abs(d - self.plan["source"]) < 2.6:
            lanes.append(self.plan["source"])
        self.accel = self.speed_command(s, d, v, lanes, acts, self.accel)
        return float(np.clip(steer, -MAX_STEER, MAX_STEER)), self.accel, {
            "target_lane": self.target, "d_ref": float(self._d_ref(t, lane_d)),
        }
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
    raise NotImplementedError("bonus chưa làm")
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
    raise NotImplementedError("bonus chưa làm")
    # END BONUS
