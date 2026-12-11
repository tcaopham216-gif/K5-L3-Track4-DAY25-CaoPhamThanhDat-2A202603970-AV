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
                    unicycle_step, wrap)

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
    q1, q2 = q
    return np.array([l1 * math.cos(q1) + l2 * math.cos(q1 + q2),
                     l1 * math.sin(q1) + l2 * math.sin(q1 + q2)])
    # END TODO 1


def ik_2link(x: float, y: float, l1: float = 0.4, l2: float = 0.3, elbow_up: bool = True):
    """Analytic inverse kinematics of the same arm.

    Returns:
        ``array([q1, q2])`` that reaches ``(x, y)``, or ``None`` if the point is out of reach.
        ``elbow_up=True`` picks the solution with ``q2 <= 0`` (elbow above the line base -> target for a target on +x).
        Both angles wrapped to ``[-pi, pi)``.
    """
    # BEGIN TODO 1
    cosine = (x * x + y * y - l1 * l1 - l2 * l2) / (2 * l1 * l2)
    if not -1 - 1e-12 <= cosine <= 1 + 1e-12:
        return None
    q2 = math.acos(max(-1.0, min(1.0, cosine)))
    if elbow_up:
        q2 = -q2
    q1 = math.atan2(y, x) - math.atan2(l2 * math.sin(q2), l1 + l2 * math.cos(q2))
    return np.array([wrap(q1), wrap(q2)])
    # END TODO 1


# ============================================================================ TODO 2 · occupancy grid
def inflate_grid(occ, res: float, radius: float):
    """Grow every occupied cell by a disc of ``radius`` metres (a cell is occupied if its centre is within
    ``radius`` of an occupied cell centre). ``radius <= 0`` returns a copy."""
    # BEGIN TODO 2
    grid = np.asarray(occ, dtype=bool)
    inflated = grid.copy()
    if radius <= 0:
        return inflated

    nx, ny = grid.shape
    cell_radius = radius / res
    reach = math.floor(cell_radius + 1e-12)
    for di in range(-min(reach, nx - 1), min(reach, nx - 1) + 1):
        for dj in range(-min(reach, ny - 1), min(reach, ny - 1) + 1):
            if di * di + dj * dj > cell_radius**2 + 1e-12:
                continue
            src_i = slice(max(0, -di), min(nx, nx - di))
            src_j = slice(max(0, -dj), min(ny, ny - dj))
            dst_i = slice(max(0, di), min(nx, nx + di))
            dst_j = slice(max(0, dj), min(ny, ny + dj))
            inflated[dst_i, dst_j] |= grid[src_i, src_j]
    return inflated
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
    hits = np.zeros(spec.shape, dtype=bool) if occ is None else np.array(occ, dtype=bool, copy=True)
    x, y, yaw = pose
    for distance, beam in zip(ranges, angles):
        if not (0 <= distance < max_range and math.isfinite(beam)):
            continue
        direction = yaw + beam
        hit_x = x + distance * math.cos(direction)
        hit_y = y + distance * math.sin(direction)
        cell = (math.floor((hit_x - spec.x0) / spec.res),
                math.floor((hit_y - spec.y0) / spec.res))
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
    start, goal = tuple(start), tuple(goal)
    diagonal_cost = math.sqrt(2.0)

    def free(i, j):
        return 0 <= i < nx and 0 <= j < ny and not grid[i, j]

    def heuristic(cell):
        dx, dy = abs(goal[0] - cell[0]), abs(goal[1] - cell[1])
        return max(dx, dy) + (diagonal_cost - 1) * min(dx, dy)

    if not (free(*start) and free(*goal)):
        return None, 0
    costs = {start: 0.0}
    parents = {}
    queue = [(heuristic(start), 0.0, start)]
    moves = [(di, dj, math.hypot(di, dj))
             for di in (-1, 0, 1) for dj in (-1, 0, 1) if di or dj]
    expanded = 0
    while queue:
        _, cost, cell = heapq.heappop(queue)
        if cost > costs[cell]:
            continue
        expanded += 1
        if cell == goal:
            path = [goal]
            while cell != start:
                cell = parents[cell]
                path.append(cell)
            return path[::-1], expanded
        i, j = cell
        for di, dj, step_cost in moves:
            nxt = (i + di, j + dj)
            if not free(*nxt):
                continue
            if di and dj and (grid[i + di, j] or grid[i, j + dj]):
                continue
            candidate = cost + step_cost
            if candidate + 1e-12 < costs.get(nxt, math.inf):
                costs[nxt] = candidate
                parents[nxt] = cell
                heapq.heappush(queue, (candidate + heuristic(nxt), candidate, nxt))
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
    start, goal = np.asarray(start, float), np.asarray(goal, float)
    lower, upper = bounds[:2], bounds[2:]
    nodes = np.empty((n_iter + 1, 2))
    parents = [-1]
    children = [set()]
    costs = np.empty(n_iter + 1)
    nodes[0], costs[0] = start, 0.0
    size = 1
    finishes = {}
    first = None
    direct = math.dist(start, goal)
    if direct <= goal_tol and is_free(start, goal):
        finishes[0] = direct
        first = 0 if n_iter else None

    for iteration in range(n_iter):
        sample = goal if rng.random() < goal_bias else rng.uniform(lower, upper)
        deltas = nodes[:size] - sample
        nearest = int(np.argmin(np.einsum("ij,ij->i", deltas, deltas)))
        distance = math.hypot(*deltas[nearest])
        if distance < 1e-12:
            continue
        point = sample if distance <= step else nodes[nearest] - (step / distance) * deltas[nearest]
        if not is_free(nodes[nearest], point):
            continue
        deltas = nodes[:size] - point
        lengths = np.hypot(deltas[:, 0], deltas[:, 1])
        if lengths.min() < 1e-12:
            continue

        nearby = np.flatnonzero(lengths <= radius)
        parent, cost = nearest, costs[nearest] + lengths[nearest]
        alternatives = costs[nearby] + lengths[nearby]
        for local in np.argsort(alternatives, kind="stable"):
            if alternatives[local] + 1e-12 >= cost:
                break
            candidate = int(nearby[local])
            if is_free(nodes[candidate], point):
                parent, cost = candidate, alternatives[local]
                break

        new = size
        nodes[new], costs[new] = point, cost
        parents.append(parent)
        children.append(set())
        children[parent].add(new)
        size += 1

        for neighbor in nearby:
            neighbor = int(neighbor)
            candidate = costs[new] + lengths[neighbor]
            if candidate + 1e-12 >= costs[neighbor] or not is_free(point, nodes[neighbor]):
                continue
            children[parents[neighbor]].remove(neighbor)
            parents[neighbor] = new
            children[new].add(neighbor)
            # Propagate the same cost decrease through the entire rewired subtree.
            decrease = costs[neighbor] - candidate
            stack = [neighbor]
            while stack:
                vertex = stack.pop()
                costs[vertex] -= decrease
                stack.extend(children[vertex])

        remaining = math.dist(point, goal)
        if remaining <= goal_tol and is_free(point, goal):
            finishes[new] = remaining
            if first is None:
                first = iteration

    info = {"n_nodes": size, "cost": math.inf, "first_iter": first}
    if not finishes:
        return None, info
    node = min(finishes, key=lambda index: costs[index] + finishes[index])
    info["cost"] = float(costs[node] + finishes[node])
    path = [goal] if finishes[node] > 0 else []
    while node >= 0:
        path.append(nodes[node])
        node = parents[node]
    return np.asarray(path[::-1]), info
    # END TODO 4


# ============================================================================ TODO 5 · smoothing
def shortcut(path, is_free, rng, n_iter: int = 200):
    """Random shortcutting: pick two points on the path, and if the straight segment between them is free,
    replace everything in between by that segment. The first and last points never move.

    Returns:
        ``(N, 2)`` array, never longer than the input path.
    """
    # BEGIN TODO 5
    points = np.array(path, dtype=float, copy=True)
    for _ in range(n_iter):
        if len(points) < 3:
            break
        i, j = sorted(rng.choice(len(points), size=2, replace=False))
        if j - i > 1 and is_free(points[i], points[j]):
            points = np.concatenate((points[:i + 1], points[j:]))
    return points
    # END TODO 5


def path_curvature(path, spacing: float = 0.05) -> np.ndarray:
    """Curvature (1/m) along the path after ``world.resample(path, spacing)``.

    For three consecutive points ``a, b, c`` use the Menger curvature ``4 * area(a, b, c) / (|ab| |bc| |ca|)``
    with a sign: positive for a left turn. Returns an array with one value per interior point
    (empty if fewer than 3 points).
    """
    # BEGIN TODO 5
    points = resample(path, spacing)
    if len(points) < 3:
        return np.empty(0)
    ab, bc, ac = points[1:-1] - points[:-2], points[2:] - points[1:-1], points[2:] - points[:-2]
    cross = ab[:, 0] * bc[:, 1] - ab[:, 1] * bc[:, 0]
    scale = np.hypot(*ab.T) * np.hypot(*bc.T) * np.hypot(*ac.T)
    return np.divide(2 * cross, scale, out=np.zeros_like(cross), where=scale > 0)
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
    x, y, yaw = pose[:3]
    points = np.asarray(path)
    tail = points[idx:]
    along = np.cumsum(np.hypot(*np.diff(tail, axis=0).T))
    count = 1 + int(np.searchsorted(along, 2 * lookahead + 1e-12, side="right"))
    offsets = tail - (x, y)
    distances_squared = np.einsum("ij,ij->i", offsets, offsets)
    nearest = int(np.argmin(distances_squared[:count]))
    idx += nearest
    candidates = np.flatnonzero(distances_squared[nearest:] >= lookahead**2 - 1e-12)
    target = points[idx + candidates[0]] if len(candidates) else points[-1]
    dx, dy = target - (x, y)
    length = math.hypot(dx, dy)
    if length < 1e-12:
        return 0.0, 0.0, idx, target
    alpha = wrap(math.atan2(dy, dx) - yaw)
    if abs(alpha) > math.pi / 2:
        return 0.0, math.copysign(w_max, alpha), idx, target
    omega = 2 * v_ref * math.sin(alpha) / length
    if abs(omega) > w_max:
        return v_ref * w_max / abs(omega), math.copysign(w_max, omega), idx, target
    return v_ref, omega, idx, target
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
    points = resample(path, 0.05)
    pose = world.start if start_pose is None else start_pose
    state = np.array([*pose[:3], 0.0, 0.0], dtype=float)
    trajectory = [state]
    idx = 0
    goal = points[-1]
    for tick in range(math.floor(max_time / DT + 1e-12) + 1):
        distance = math.dist(state[:2], goal)
        if world.collides(state[:2]):
            status = "collision"
            break
        if distance <= goal_tol:
            status = "goal"
            break
        if (tick + 1) * DT > max_time + 1e-12:
            status = "timeout"
            break
        speed = min(v_ref, max(0.1, v_ref * distance / lookahead)) if distance < lookahead else v_ref
        v, w, idx, _ = pure_pursuit(state[:3], points, idx, lookahead, v_ref=speed)
        state = unicycle_step(state, v, w)
        trajectory.append(state)
    return {"status": status, "time": (len(trajectory) - 1) * DT, "traj": np.array(trajectory)}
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
