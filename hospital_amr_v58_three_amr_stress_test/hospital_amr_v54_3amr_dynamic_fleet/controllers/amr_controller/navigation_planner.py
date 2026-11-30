"""Map-based motion planner for the hospital AMR simulation.

V30 replaces hand-authored routes with destination-based A* planning.
The planner uses the static hospital geometry from the V28/V29 world, inflates
obstacles by the AMR footprint, searches an 8-connected grid, then simplifies
the result with continuous line-of-sight checks.
"""

from __future__ import annotations

import heapq
import math
from typing import Iterable, List, Sequence, Tuple
from functools import lru_cache

Point = Tuple[float, float]
Rect = Tuple[float, float, float, float]  # center_x, center_y, size_x, size_y

# AMR body in the V28/V29 world: 0.90 x 0.64 m.
# Use a circumscribed radius + margin so rotation/corners remain clear.
AMR_RADIUS = math.hypot(0.45, 0.32) + 0.06
GRID_RESOLUTION = 0.15
SWEEP_STEP = 0.06

X_MIN, X_MAX = -10.25, 10.25
Y_MIN, Y_MAX = -14.25, 14.25

# Floor-level architectural solids from hospital_world_v25.wbt.
STATIC_WALLS: List[Rect] = [
    (10.85, 0.0, 0.30, 30.0),
    (-10.85, 0.0, 0.30, 30.0),
    (0.0, -14.85, 22.0, 0.30),
    (0.0, 14.85, 22.0, 0.30),
    (9.0, -9.0, 0.25, 8.0),
    (5.5, -13.0, 7.0, 0.25),
    (5.5, -5.0, 7.0, 0.25),
    (2.0, -11.7, 0.22, 2.6),
    (2.0, -6.3, 0.22, 2.6),
    (9.0, 0.0, 0.25, 8.0),
    (5.5, -4.0, 7.0, 0.25),
    (5.5, 4.0, 7.0, 0.25),
    (2.0, -2.7, 0.22, 2.6),
    (2.0, 2.7, 0.22, 2.6),
    (9.0, 9.0, 0.25, 8.0),
    (5.5, 5.0, 7.0, 0.25),
    (5.5, 13.0, 7.0, 0.25),
    (2.0, 6.3, 0.22, 2.6),
    (2.0, 11.7, 0.22, 2.6),
    (-4.6, 11.0, 0.24, 7.5),
    (-7.7, 14.2, 6.4, 0.24),
    (-10.0, 11.0, 0.24, 7.5),
    (-3.65, 7.2, 1.9, 0.24),
    (-9.25, 7.2, 1.5, 0.24),
]

# Large floor-level fixed objects from the world. Including these makes the
# route genuinely map-aware rather than wall-aware only.
STATIC_OBJECTS: List[Rect] = [
    (0.0, 3.0, 0.8, 1.0),          # HOSPITAL_CART
    (-6.0, -3.0, 0.8, 1.0),        # WardCart
    (5.0, -11.0, 0.75, 1.50),      # ICU_Bed1
    (5.0, -8.0, 0.75, 1.50),       # ICU_Bed2
    (5.0, -5.5, 0.75, 1.50),       # ICU_Bed3
    (5.0, -2.5, 0.75, 1.50),       # Ward_Bed1
    (5.0, 0.0, 0.75, 1.50),        # Ward_Bed2
    (5.0, 2.5, 0.75, 1.50),        # Ward_Bed3
    (5.3, 10.0, 0.75, 1.50),       # Path_Table
    (7.0, 6.0, 0.75, 1.50),        # Path_Cabinet
]

OBSTACLES: Tuple[Rect, ...] = tuple(STATIC_WALLS + STATIC_OBJECTS)


def _rect_clearance_bounds(rect: Rect, radius: float = AMR_RADIUS) -> Tuple[float, float, float, float]:
    cx, cy, sx, sy = rect
    return (
        cx - sx / 2.0 - radius,
        cx + sx / 2.0 + radius,
        cy - sy / 2.0 - radius,
        cy + sy / 2.0 + radius,
    )


def point_is_free(p: Point, radius: float = AMR_RADIUS) -> bool:
    x, y = p
    if x < X_MIN or x > X_MAX or y < Y_MIN or y > Y_MAX:
        return False
    for rect in OBSTACLES:
        min_x, max_x, min_y, max_y = _rect_clearance_bounds(rect, radius)
        if min_x <= x <= max_x and min_y <= y <= max_y:
            return False
    return True


def _segment_intersects_rect(a: Point, b: Point, bounds: Tuple[float, float, float, float]) -> bool:
    """Exact segment-vs-AABB test using the slab method."""
    min_x, max_x, min_y, max_y = bounds
    ax, ay = a
    dx, dy = b[0] - ax, b[1] - ay
    t0, t1 = 0.0, 1.0

    for p, d, lo, hi in ((ax, dx, min_x, max_x), (ay, dy, min_y, max_y)):
        if abs(d) < 1e-12:
            if p < lo or p > hi:
                return False
            continue
        inv = 1.0 / d
        ta = (lo - p) * inv
        tb = (hi - p) * inv
        if ta > tb:
            ta, tb = tb, ta
        t0 = max(t0, ta)
        t1 = min(t1, tb)
        if t0 > t1:
            return False
    return True


def segment_is_free(a: Point, b: Point, radius: float = AMR_RADIUS) -> bool:
    """Check an entire motion segment exactly against every inflated AABB.

    The previous sampled check could alias over a very small wall corner: a long
    segment could be classified free while a short sub-segment of that same line
    was classified blocked. Exact segment/AABB testing removes that inconsistency.
    """
    if not point_is_free(a, radius) or not point_is_free(b, radius):
        return False
    for rect in OBSTACLES:
        if _segment_intersects_rect(a, b, _rect_clearance_bounds(rect, radius)):
            # Touching an inflated obstacle counts as unsafe; the AABB is the
            # configuration-space forbidden region for the AMR center.
            return False
    return True


def _grid_dimensions() -> Tuple[int, int]:
    return (
        int(round((X_MAX - X_MIN) / GRID_RESOLUTION)),
        int(round((Y_MAX - Y_MIN) / GRID_RESOLUTION)),
    )


def _world_to_cell(p: Point) -> Tuple[int, int]:
    return (
        int(round((p[0] - X_MIN) / GRID_RESOLUTION)),
        int(round((p[1] - Y_MIN) / GRID_RESOLUTION)),
    )


def _cell_to_world(c: Tuple[int, int]) -> Point:
    return (
        X_MIN + c[0] * GRID_RESOLUTION,
        Y_MIN + c[1] * GRID_RESOLUTION,
    )


@lru_cache(maxsize=50000)
def _cached_cell_free(c: Tuple[int, int]) -> bool:
    return point_is_free(_cell_to_world(c))


@lru_cache(maxsize=200000)
def _cached_grid_edge_free(a: Tuple[int, int], b: Tuple[int, int]) -> bool:
    return segment_is_free(_cell_to_world(a), _cell_to_world(b))


def _find_nearest_free_cell(c: Tuple[int, int]) -> Tuple[int, int]:
    width, height = _grid_dimensions()
    cx, cy = c
    if 0 <= cx <= width and 0 <= cy <= height and _cached_cell_free(c):
        return c

    for radius in range(1, 50):
        for dx in range(-radius, radius + 1):
            for dy in (-radius, radius):
                candidate = (cx + dx, cy + dy)
                x, y = candidate
                if 0 <= x <= width and 0 <= y <= height and point_is_free(_cell_to_world(candidate)):
                    return candidate
        for dy in range(-radius + 1, radius):
            for dx in (-radius, radius):
                candidate = (cx + dx, cy + dy)
                x, y = candidate
                if 0 <= x <= width and 0 <= y <= height and point_is_free(_cell_to_world(candidate)):
                    return candidate
    raise RuntimeError(f"No free grid cell near {c}")




def _find_reachable_free_cell(p: Point, preferred: Tuple[int, int]) -> Tuple[int, int]:
    """Find a nearby grid cell that is free AND directly reachable from p."""
    width, height = _grid_dimensions()
    cx, cy = preferred
    best = None
    best_score = float("inf")
    for radius in range(0, 35):
        for dx in range(-radius, radius + 1):
            for dy in range(-radius, radius + 1):
                if max(abs(dx), abs(dy)) != radius:
                    continue
                c = (cx + dx, cy + dy)
                if not (0 <= c[0] <= width and 0 <= c[1] <= height):
                    continue
                q = _cell_to_world(c)
                if not point_is_free(q):
                    continue
                if not segment_is_free(p, q):
                    continue
                score = math.dist(p, q) + 0.02 * math.hypot(dx, dy)
                if score < best_score:
                    best = c
                    best_score = score
        if best is not None:
            return best
    raise RuntimeError(f"No reachable free grid cell near {p}")

def _reconstruct(came_from: dict, current: Tuple[int, int]) -> List[Tuple[int, int]]:
    path = [current]
    while current in came_from:
        current = came_from[current]
        path.append(current)
    path.reverse()
    return path


def _grid_astar(start: Point, goal: Point) -> List[Point]:
    width, height = _grid_dimensions()
    # The exact live pose can be very close to an inflated wall corner. Do not
    # blindly snap it to the nearest free grid cell: the connecting segment
    # itself must be collision-free.
    start_cell = _find_reachable_free_cell(start, _world_to_cell(start))
    goal_cell = _find_reachable_free_cell(goal, _world_to_cell(goal))

    moves = [
        (-1, 0), (1, 0), (0, -1), (0, 1),
        (-1, -1), (-1, 1), (1, -1), (1, 1),
    ]

    open_heap: List[Tuple[float, float, Tuple[int, int]]] = []
    heapq.heappush(open_heap, (0.0, 0.0, start_cell))
    came_from: dict = {}
    g_score = {start_cell: 0.0}

    while open_heap:
        _, _, current = heapq.heappop(open_heap)
        if current == goal_cell:
            cells = _reconstruct(came_from, current)
            points = [_cell_to_world(c) for c in cells]
            if points:
                # Keep the exact live pose as its own node. Do NOT replace the
                # first grid cell with the live pose: the robot may be close to
                # a wall corner, and the segment from the live pose directly to
                # the second grid cell can be unsafe even though the short
                # live-pose -> first-cell connection is safe.
                if math.dist(start, points[0]) > 1e-9:
                    points.insert(0, start)
                else:
                    points[0] = start

                # Likewise, connect the last safe grid cell to the exact goal
                # rather than pretending that the grid cell itself is the goal.
                if math.dist(points[-1], goal) > 1e-9:
                    points.append(goal)
                else:
                    points[-1] = goal
            return points

        for dx, dy in moves:
            nxt = (current[0] + dx, current[1] + dy)
            if not (0 <= nxt[0] <= width and 0 <= nxt[1] <= height):
                continue
            if not _cached_cell_free(nxt):
                continue

            # The whole grid edge must be collision-free, not merely its
            # endpoint. This is especially important when the live AMR pose
            # starts close to a wall corner (for example after a previous
            # look-ahead step).
            current_world = _cell_to_world(current)
            next_world = _cell_to_world(nxt)
            if not _cached_grid_edge_free(current, nxt):
                continue

            step_cost = math.hypot(dx, dy)
            tentative = g_score[current] + step_cost
            if tentative >= g_score.get(nxt, float("inf")):
                continue

            g_score[nxt] = tentative
            came_from[nxt] = current
            h = math.hypot(nxt[0] - goal_cell[0], nxt[1] - goal_cell[1])
            # Tiny bend preference prevents noisy grid zig-zags without making
            # the planner choose a meaningfully longer route.
            priority = tentative + h
            heapq.heappush(open_heap, (priority, tentative, nxt))

    raise RuntimeError(f"No collision-free path from {start} to {goal}")


def simplify_path(points: Sequence[Point]) -> List[Point]:
    if len(points) <= 2:
        return list(points)

    simplified = [points[0]]
    i = 0
    while i < len(points) - 1:
        best = None
        for j in range(len(points) - 1, i, -1):
            if segment_is_free(points[i], points[j]):
                best = j
                break
        if best is None:
            # Preserve the planner's verified grid edge rather than inventing
            # an unsafe segment. This should only occur at a numerical corner.
            best = i + 1
            if not segment_is_free(points[i], points[best]):
                return list(points)
        simplified.append(points[best])
        i = best
    return simplified


def plan_path(start: Point, goal: Point) -> List[Point]:
    """Return a short collision-free polyline from start to goal."""
    if not point_is_free(start):
        raise ValueError(f"Start pose is not in free space: {start}")
    if not point_is_free(goal):
        raise ValueError(f"Goal pose is not in free space: {goal}")

    raw = _grid_astar(start, goal)
    simplified = simplify_path(raw)

    # Make absolutely sure continuous segments are safe after simplification.
    for a, b in zip(simplified, simplified[1:]):
        if not segment_is_free(a, b):
            raise RuntimeError("Planner simplification produced an unsafe segment")
    return simplified


def path_length(points: Sequence[Point]) -> float:
    return sum(math.dist(a, b) for a, b in zip(points, points[1:]))


def closest_point_on_segment(p: Point, a: Point, b: Point) -> Tuple[Point, float]:
    vx, vy = b[0] - a[0], b[1] - a[1]
    denom = vx * vx + vy * vy
    if denom <= 1e-12:
        return a, 0.0
    t = ((p[0] - a[0]) * vx + (p[1] - a[1]) * vy) / denom
    t = max(0.0, min(1.0, t))
    return (a[0] + vx * t, a[1] + vy * t), t


def safe_lookahead_target(position: Point, path: Sequence[Point], lookahead: float = 0.75) -> Point:
    """Return a point ahead on the planned polyline that is directly reachable.

    The old lookahead calculation could choose a point on the next segment while
    the straight chord from the live pose to that point cut across a corner. That
    is exactly the failure mode that trapped V37 on the return trip. We now sample
    along the *path arc* and choose the farthest candidate whose direct motion
    segment is collision-free.
    """
    if len(path) <= 1:
        return path[-1]

    # Find the nearest path segment.
    best_dist = float("inf")
    best_segment = 0
    best_t = 0.0
    for i, (a, b) in enumerate(zip(path, path[1:])):
        q, t = closest_point_on_segment(position, a, b)
        d = math.dist(position, q)
        if d < best_dist:
            best_dist = d
            best_segment = i
            best_t = t

    # If the nearest point is essentially the end of a segment, advance to the
    # next segment. Otherwise the controller can return the current vertex as its
    # "lookahead" forever and appear frozen at a corner.
    if best_t > 0.98 and best_segment < len(path) - 2:
        best_segment += 1
        best_t = 0.0

    # Walk forward along the path at small arc-length increments.
    # Always retain the nearest point that is directly reachable.
    best = None
    i = best_segment
    t = best_t
    current = path[i]
    if i < len(path) - 1:
        a, b = path[i], path[i + 1]
        current = (a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t)
        if segment_is_free(position, current):
            best = current

    sample_step = max(0.08, min(0.18, lookahead / 5.0))
    remaining = lookahead
    while i < len(path) - 1 and remaining >= 0.0:
        a, b = path[i], path[i + 1]
        sx = a[0] + (b[0] - a[0]) * t
        sy = a[1] + (b[1] - a[1]) * t
        start_on_segment = (sx, sy)
        seg_len = math.dist(start_on_segment, b)
        if seg_len <= 1e-9:
            i += 1
            t = 0.0
            continue

        step = min(sample_step, seg_len, remaining if remaining > 1e-9 else seg_len)
        local_ratio = step / seg_len
        candidate = (start_on_segment[0] + (b[0] - start_on_segment[0]) * local_ratio,
                     start_on_segment[1] + (b[1] - start_on_segment[1]) * local_ratio)
        if segment_is_free(position, candidate):
            best = candidate

        remaining -= step
        if step >= seg_len - 1e-9:
            i += 1
            t = 0.0
        else:
            # Advance by the fraction of the segment consumed.
            t += step / math.dist(a, b)

        if remaining <= 1e-9:
            break

    # Prefer the next verified vertex if it is reachable; this lets the robot
    # round corners cleanly instead of freezing just before them.
    for j in range(best_segment + 1, len(path)):
        if math.dist(position, path[j]) > max(lookahead * 1.25, 0.5):
            break
        if segment_is_free(position, path[j]):
            best = path[j]

    return best if best is not None else path[min(best_segment + 1, len(path) - 1)]


def lookahead_target(position: Point, path: Sequence[Point], lookahead: float = 0.75) -> Point:
    """Find a point ahead of the AMR along the path for smooth steering."""
    if len(path) <= 1:
        return path[-1]

    best_dist = float("inf")
    best_segment = 0
    best_t = 0.0

    for i, (a, b) in enumerate(zip(path, path[1:])):
        q, t = closest_point_on_segment(position, a, b)
        d = math.dist(position, q)
        if d < best_dist:
            best_dist = d
            best_segment = i
            best_t = t

    remaining = lookahead
    i = best_segment
    t = best_t
    while i < len(path) - 1:
        a, b = path[i], path[i + 1]
        segment_remaining = math.dist((a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t), b)
        if remaining <= segment_remaining:
            qx = a[0] + (b[0] - a[0]) * t
            qy = a[1] + (b[1] - a[1]) * t
            length = math.dist((qx, qy), b)
            if length > 1e-9:
                ratio = remaining / length
                return (qx + (b[0] - qx) * ratio, qy + (b[1] - qy) * ratio)
            return b
        remaining -= segment_remaining
        i += 1
        t = 0.0

    return path[-1]
