"""Autonomous navigation core for the NEXUS-4 college tour-guide rover.

Pure-Python, stdlib-only module intended to be importable by both the Pi GUI
and the headless simulator. It provides:

- Pose / LidarScan data structures
- OccupancyGrid with LiDAR scan integration and obstacle inflation
- A* path planner on the grid
- PurePursuit differential-drive controller
- Navigator facade combining mapping, planning, and control

Coordinate frame:
    x: east/right (meters)
    y: north/up (meters)
    theta: heading in radians, 0 = +x, CCW positive

Wheel command convention:
    left/right in [-255, 255], positive = forward, negative = reverse.
"""

from __future__ import annotations

import heapq
import json
import math
from dataclasses import dataclass, field
from typing import Iterable, List, Optional, Sequence, Tuple


Point = Tuple[float, float]
GridCell = Tuple[int, int]

# Placeholder demo destinations matching tour_map.json (see its calibration_note).
DEMO_MAP: dict[str, dict] = {
    "1": {"name": "Library", "x": 2.5, "y": 9.5},
    "2": {"name": "Reception", "x": 4.5, "y": 3.5},
    "3": {"name": "Management Office", "x": 13.5, "y": 9.5},
    "4": {"name": "Exit Door", "x": 14.5, "y": 1.5},
}


def clamp(value: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, value))


def apply_deadband(pwm: float, deadband_pwm: float) -> float:
    """Effective PWM after motor deadband: 0 within ±deadband, else
    sign * (|pwm| - deadband).

    Calibration anchor (2026-12-30, duty 135, deadband 60 inherited):
    LiDAR scan-match of two forward runs (3.30 m / 10.99 s and 2.01 m /
    7.11 s) gives mean forward v(135) = 0.2937 m/s; two reverse runs
    (3.47 m / 11.00 s and 2.26 m / 7.11 s) give mean reverse v(135) =
    0.3162 m/s (reverse/fwd = 1.0764). Forward arcs slightly right
    (left side ~0.9% faster); reverse arcs left (left side ~6.1% faster
    while reversing). See side_wheel_model()/wheel_speed_from_pwm() and
    tour_map.json for the per-side forward/reverse slopes."""
    if abs(pwm) <= deadband_pwm:
        return 0
    return pwm - deadband_pwm if pwm > 0 else pwm + deadband_pwm


def _side_name(side: str) -> str:
    return "right" if str(side).upper().startswith("R") else "left"


def side_wheel_model(robot: dict, side: str, reverse: bool = False) -> tuple[float, int]:
    """Return (k m/s per effective duty, deadband pwm) for a wheel side.

    Forward uses ``{left,right}_k_mps_per_duty``. Reverse prefers the
    measured ``{left,right}_reverse_k_mps_per_duty``; if absent it falls
    back to forward k times ``reverse_speed_factor`` (default 1.0, so old
    configs stay valid). Missing k falls back to max_linear/max_pwm.
    """
    name = _side_name(side)
    max_pwm = max(float(robot.get("max_wheel_speed", 255)), 1.0)
    default_k = float(robot.get("max_linear_speed_mps", 0.6)) / max_pwm
    k = float(robot.get(f"{name}_k_mps_per_duty", default_k))
    if reverse:
        rev_key = f"{name}_reverse_k_mps_per_duty"
        if robot.get(rev_key) is not None:
            k = float(robot[rev_key])
        else:
            k *= float(robot.get("reverse_speed_factor", 1.0))
    db = robot.get(f"deadband_{name}_pwm", robot.get("deadband_pwm", 0))
    return k, int(db)


def wheel_speed_from_pwm(pwm: float, side: str, robot: dict) -> float:
    """Signed ground speed (m/s) for a signed PWM command on one side."""
    k, db = side_wheel_model(robot, side, reverse=pwm < 0)
    return apply_deadband(pwm, db) * k


def choose_straight_pairs(
    robot: dict,
    target_v: float,
    reverse: bool = False,
    duty_min: int = 125,
    duty_max: int = 145,
    tolerance: float = 0.06,
) -> dict:
    """Choose two ESP-representable duty pairs that dither to zero bias.

    /drive?t=&r= can represent only same-parity left/right duties, so each
    pair here has (dR-dL) even and encodes exactly via encode_drive_pair().
    Pair A has vR-vL>0 and pair B vR-vL<0; time shares cancel the weighted
    left/right velocity difference. Returns positive-duty magnitudes plus
    signed velocities and shares; reverse callers negate the duties.
    """
    pairs: list[tuple] = []
    sign = -1 if reverse else 1
    for dL in range(max(1, duty_min), duty_max + 1):
        for dR in range(max(1, duty_min), duty_max + 1):
            if ((dR - dL) & 1) != 0:
                continue  # not exactly representable through /drive t/r
            # Use public signed model so reverse db/sign handling stays in one place.
            vL = wheel_speed_from_pwm(sign * dL, "L", robot)
            vR = wheel_speed_from_pwm(sign * dR, "R", robot)
            avg = 0.5 * (vL + vR)
            if abs(abs(avg) - target_v) > tolerance:
                continue
            diff = vR - vL
            if diff == 0:
                continue
            rel = abs(diff) / max(abs(avg), 1e-9)
            pairs.append((rel, dL, dR, vL, vR, avg, diff))
    pos = sorted([p for p in pairs if p[6] > 0], key=lambda p: p[0])
    neg = sorted([p for p in pairs if p[6] < 0], key=lambda p: p[0])
    if not pos or not neg:
        raise ValueError("no representable balancing pairs near target speed")
    best = None
    for a in pos:
        for b in neg:
            fa = (-b[6]) / (a[6] - b[6])
            fb = 1.0 - fa
            avg = fa * a[5] + fb * b[5]
            # Minimise per-chunk curvature wiggle and speed error.
            wiggle = fa * abs(a[6]) / max(abs(a[5]), 1e-9) + fb * abs(b[6]) / max(abs(b[5]), 1e-9)
            cost = wiggle + 2.0 * abs(abs(avg) - target_v)
            if best is None or cost < best[0]:
                best = (cost, a, b, fa, fb, avg)
    assert best is not None
    _, a, b, fa, fb, avg = best
    return {
        "pair_a": (a[1], a[2]),
        "pair_b": (b[1], b[2]),
        "share_a": fa,
        "share_b": fb,
        "avg_speed_mps": avg,
        "pair_a_speeds": (a[3], a[4]),
        "pair_b_speeds": (b[3], b[4]),
    }


def front_body_point(pose: "Pose", robot: dict) -> Point:
    """Point on the rover's front body reference, ahead of the motor axle.

    Pose origin is the motor/differential axle centre; the measured
    motor-to-front-body overhang is robot.motor_to_front_body_m (0.040 m).
    """
    offset = float(robot.get("motor_to_front_body_m", 0.04))
    return (
        pose.x + offset * math.cos(pose.theta),
        pose.y + offset * math.sin(pose.theta),
    )


def normalize_angle(angle: float) -> float:
    """Wrap angle to [-pi, pi]."""
    while angle > math.pi:
        angle -= 2.0 * math.pi
    while angle < -math.pi:
        angle += 2.0 * math.pi
    return angle


@dataclass
class Pose:
    x: float
    y: float
    theta: float = 0.0

    def copy(self) -> "Pose":
        return Pose(self.x, self.y, self.theta)


@dataclass
class LidarScan:
    """A 2D LiDAR scan as a list of (angle_rad, distance_m, valid).

    angle_rad is relative to the robot heading (0 = straight ahead, CCW positive).
    valid=False means no return / out of range; distance should be ignored.
    """

    readings: List[Tuple[float, float, bool]] = field(default_factory=list)

    @classmethod
    def from_points(cls, points: Iterable[Tuple[float, float, bool]]) -> "LidarScan":
        return cls(list(points))


class OccupancyGrid:
    """Simple 2D occupancy grid.

    Cell values:
        0   = unknown/free (traversable by default unless marked blocked)
        1   = free (explicitly observed)
        -1  = occupied

    For planning we treat only occupied (-1) as blocked; unknown is traversable
    but can be made conservative by marking obstacles from known map data.
    """

    FREE = 1
    UNKNOWN = 0
    OCCUPIED = -1

    def __init__(self, width_m: float, height_m: float, resolution_m: float = 0.1):
        if width_m <= 0 or height_m <= 0 or resolution_m <= 0:
            raise ValueError("width, height, and resolution must be positive")
        self.width_m = float(width_m)
        self.height_m = float(height_m)
        self.resolution = float(resolution_m)
        self.cols = int(math.ceil(self.width_m / self.resolution))
        self.rows = int(math.ceil(self.height_m / self.resolution))
        self._cells = [[self.UNKNOWN for _ in range(self.cols)] for _ in range(self.rows)]
        self._blocked = [[False for _ in range(self.cols)] for _ in range(self.rows)]

    def in_bounds(self, cx: int, cy: int) -> bool:
        return 0 <= cx < self.cols and 0 <= cy < self.rows

    def world_to_cell(self, x: float, y: float) -> GridCell:
        cx = int(math.floor(x / self.resolution))
        cy = int(math.floor(y / self.resolution))
        return cx, cy

    def cell_to_world(self, cx: int, cy: int) -> Point:
        x = (cx + 0.5) * self.resolution
        y = (cy + 0.5) * self.resolution
        return x, y

    def get(self, cx: int, cy: int) -> int:
        if not self.in_bounds(cx, cy):
            return self.OCCUPIED
        return self._cells[cy][cx]

    def set(self, cx: int, cy: int, value: int) -> None:
        if not self.in_bounds(cx, cy):
            return
        self._cells[cy][cx] = value
        self._blocked[cy][cx] = value == self.OCCUPIED

    def mark_obstacle(self, x: float, y: float) -> None:
        cx, cy = self.world_to_cell(x, y)
        self.set(cx, cy, self.OCCUPIED)

    def mark_free(self, x: float, y: float) -> None:
        """Mark the cell containing (x,y) explicitly free."""
        cx, cy = self.world_to_cell(x, y)
        if self.in_bounds(cx, cy):
            self.set(cx, cy, self.FREE)

    def mark_obstacle_cell(self, cx: int, cy: int) -> None:
        self.set(cx, cy, self.OCCUPIED)

    def mark_free_cell(self, cx: int, cy: int) -> None:
        """Raytraced free-space update: never erase an observed obstacle."""
        if not self.in_bounds(cx, cy):
            return
        if self._cells[cy][cx] != self.OCCUPIED:
            self._cells[cy][cx] = self.FREE
            self._blocked[cy][cx] = False

    def is_blocked(self, x: float, y: float) -> bool:
        cx, cy = self.world_to_cell(x, y)
        if not self.in_bounds(cx, cy):
            return True
        return self._blocked[cy][cx]

    def is_blocked_cell(self, cx: int, cy: int) -> bool:
        if not self.in_bounds(cx, cy):
            return True
        return self._blocked[cy][cx]

    def add_rect_obstacle(self, x1: float, y1: float, x2: float, y2: float) -> None:
        """Mark an axis-aligned rectangle [x1,x2]x[y1,y2] as occupied."""
        lo_x, hi_x = sorted((x1, x2))
        lo_y, hi_y = sorted((y1, y2))
        c0x, c0y = self.world_to_cell(lo_x, lo_y)
        c1x, c1y = self.world_to_cell(hi_x, hi_y)
        for cy in range(c0y, c1y + 1):
            for cx in range(c0x, c1x + 1):
                if self.in_bounds(cx, cy):
                    self.set(cx, cy, self.OCCUPIED)

    def inflate(self, radius_m: float) -> None:
        """Inflate occupied cells by radius_m (Minkowski sum approximation)."""
        if radius_m <= 0:
            return
        r_cells = int(math.ceil(radius_m / self.resolution))
        occupied = [
            (cx, cy)
            for cy in range(self.rows)
            for cx in range(self.cols)
            if self._cells[cy][cx] == self.OCCUPIED
        ]
        for cx, cy in occupied:
            for dy in range(-r_cells, r_cells + 1):
                for dx in range(-r_cells, r_cells + 1):
                    nx, ny = cx + dx, cy + dy
                    if not self.in_bounds(nx, ny):
                        continue
                    if dx * dx + dy * dy <= r_cells * r_cells:
                        self._blocked[ny][nx] = True
                        # Keep original occupancy value as OCCUPIED only for source cells;
                        # inflated cells are blocked for planning but retain map value unless needed.
                        # We mark inflated cells as OCCUPIED to make planning conservative.
                        self._cells[ny][nx] = self.OCCUPIED

    def _bresenham(self, x0: int, y0: int, x1: int, y1: int):
        """Yield grid cells on a line from (x0,y0) to (x1,y1), inclusive."""
        dx = abs(x1 - x0)
        dy = abs(y1 - y0)
        x, y = x0, y0
        sx = 1 if x0 < x1 else -1
        sy = 1 if y0 < y1 else -1
        err = dx - dy
        while True:
            yield x, y
            if x == x1 and y == y1:
                break
            e2 = 2 * err
            if e2 > -dy:
                err -= dy
                x += sx
            if e2 < dx:
                err += dx
                y += sy

    def from_scan(self, pose: Pose, scan: LidarScan, max_range: float = 8.0) -> None:
        """Integrate a LiDAR scan into the grid.

        For each valid hit, marks the endpoint as occupied and raytraces free
        space from the robot cell to the hit cell. For invalid/too-far readings,
        no obstacle is marked (conservative: we don't claim free beyond max_range
        unless explicitly ranged).
        """
        robot_cx, robot_cy = self.world_to_cell(pose.x, pose.y)
        for angle_rel, dist, valid in scan.readings:
            if not valid or dist is None:
                continue
            if dist <= 0.05:
                continue
            dist = min(float(dist), float(max_range))
            angle = pose.theta + float(angle_rel)
            hit_x = pose.x + dist * math.cos(angle)
            hit_y = pose.y + dist * math.sin(angle)
            hit_cx, hit_cy = self.world_to_cell(hit_x, hit_y)

            # Raytrace free cells up to but not including the hit cell.
            cells = list(self._bresenham(robot_cx, robot_cy, hit_cx, hit_cy))
            for cx, cy in cells[:-1]:
                self.mark_free_cell(cx, cy)
            # Mark hit as occupied if it was an in-range return.
            if 0.05 < dist < max_range and self.in_bounds(hit_cx, hit_cy):
                self.mark_obstacle_cell(hit_cx, hit_cy)
            elif cells:
                # Max-range reading: mark endpoint as free (no obstacle observed).
                last_cx, last_cy = cells[-1]
                self.mark_free_cell(last_cx, last_cy)

    def nearest_blocked_distance(self, x: float, y: float, search_radius_m: float = 1.5) -> float:
        """Approximate distance from (x,y) to nearest blocked cell center."""
        cx, cy = self.world_to_cell(x, y)
        r = int(math.ceil(search_radius_m / self.resolution))
        best = search_radius_m + 1.0
        for dy in range(-r, r + 1):
            for dx in range(-r, r + 1):
                nx, ny = cx + dx, cy + dy
                if not self.in_bounds(nx, ny):
                    # Treat out-of-bounds as blocked.
                    wx, wy = self.cell_to_world(nx, ny)
                    d = math.hypot(wx - x, wy - y)
                    if d < best:
                        best = d
                    continue
                if self._blocked[ny][nx]:
                    wx, wy = self.cell_to_world(nx, ny)
                    d = math.hypot(wx - x, wy - y)
                    if d < best:
                        best = d
        return best


def match_pose(
    grid: OccupancyGrid,
    pose: Pose,
    scan: LidarScan,
    *,
    max_range: float = 8.0,
    search_xy_m: float = 0.3,
    search_theta_rad: float = 0.12,
    xy_step_m: float = 0.1,
    theta_step_rad: float = 0.04,
    min_hit_frac: float = 0.35,
    min_improve: float = 0.10,
    min_margin: float = 0.05,
    min_points: int = 40,
    max_points: int = 120,
    min_dist_m: float = 0.15,
) -> Tuple[Pose, Optional[dict]]:
    """Score a lattice of small pose offsets against the uninflated grid.

    Score(candidate) is the fraction of usable scan endpoints landing on an
    OCCUPIED, in-bounds cell. On acceptance returns the winning pose and an
    info dict; otherwise returns (a copy of pose, None). Never mutates inputs.
    """
    if xy_step_m <= 0 or theta_step_rad <= 0 or max_points <= 0:
        raise ValueError("step sizes and max_points must be positive")
    if search_xy_m < 0 or search_theta_rad < 0:
        raise ValueError("search window must be non-negative")

    points: List[Tuple[float, float]] = []
    for angle_rel, dist, valid in scan.readings:
        if not valid or dist is None:
            continue
        dist = float(dist)
        if min_dist_m <= dist < max_range:
            points.append((float(angle_rel), dist))
    if len(points) > max_points:
        stride = int(math.ceil(len(points) / max_points))
        points = points[::stride]
    if len(points) < min_points:
        return pose.copy(), None
    n_points = len(points)

    def score(candidate_x: float, candidate_y: float, candidate_theta: float) -> float:
        hits = 0
        for angle_rel, dist in points:
            angle = candidate_theta + angle_rel
            hit_x = candidate_x + dist * math.cos(angle)
            hit_y = candidate_y + dist * math.sin(angle)
            hit_cx, hit_cy = grid.world_to_cell(hit_x, hit_y)
            if grid.in_bounds(hit_cx, hit_cy) and grid.get(hit_cx, hit_cy) == grid.OCCUPIED:
                hits += 1
        return hits / n_points

    def robot_cell_free(candidate_x: float, candidate_y: float) -> bool:
        cx, cy = grid.world_to_cell(candidate_x, candidate_y)
        return grid.in_bounds(cx, cy) and grid.get(cx, cy) != grid.OCCUPIED

    def lattice(limit: float, step: float) -> List[float]:
        # Largest |offset| <= limit; epsilon guards float division (0.3/0.1 < 3).
        count = int(math.floor(limit / step + 1e-6))
        return [round(i * step, 10) for i in range(-count, count + 1)]

    offsets = [
        (dx, dy, dtheta)
        for dx in lattice(search_xy_m, xy_step_m)
        for dy in lattice(search_xy_m, xy_step_m)
        for dtheta in lattice(search_theta_rad, theta_step_rad)
    ]
    # Visit smallest offsets first so score ties prefer moving least.
    offsets.sort(key=lambda o: (math.hypot(o[0], o[1]), abs(o[2])))

    score_before = score(pose.x, pose.y, pose.theta)
    best_score = -1.0
    best_offset: Optional[Tuple[float, float, float]] = None
    scored: List[Tuple[Tuple[float, float, float], float]] = []
    for dx, dy, dtheta in offsets:
        cand_x = pose.x + dx
        cand_y = pose.y + dy
        cand_theta = normalize_angle(pose.theta + dtheta)
        if not robot_cell_free(cand_x, cand_y):
            continue
        candidate_score = score(cand_x, cand_y, cand_theta)
        scored.append(((dx, dy, dtheta), candidate_score))
        if candidate_score > best_score:
            best_score = candidate_score
            best_offset = (dx, dy, dtheta)

    if best_offset is None:
        return pose.copy(), None
    if best_score < min_hit_frac or best_score < score_before + min_improve:
        return pose.copy(), None
    # Ambiguity gate: the winner must beat the best *distinct* candidate
    # (outside 0.15 m / 0.06 rad of the winner) by at least min_margin, so
    # ties along a wall (sliding scores equally) never produce a correction.
    # Blocked/out-of-bounds robot cells were pre-filtered above and can
    # never win; a blocked current pose simply falls through unchanged.
    wdx, wdy, wdtheta = best_offset
    distinct_best = max(
        (
            s
            for (odx, ody, odtheta), s in scored
            if math.hypot(odx - wdx, ody - wdy) > 0.15 or abs(odtheta - wdtheta) > 0.06
        ),
        default=None,
    )
    if distinct_best is not None and best_score - distinct_best < min_margin:
        return pose.copy(), None
    if not robot_cell_free(pose.x + wdx, pose.y + wdy):
        return pose.copy(), None

    dx, dy, dtheta = best_offset
    corrected = Pose(pose.x + dx, pose.y + dy, normalize_angle(pose.theta + dtheta))
    info = {
        "score_before": float(score_before),
        "score_after": float(best_score),
        "dx": float(dx),
        "dy": float(dy),
        "dtheta": float(dtheta),
        "n_points": int(n_points),
    }
    return corrected, info


def astar(grid: OccupancyGrid, start: Point, goal: Point) -> List[Point]:
    """A* path planner on an OccupancyGrid.

    Returns a list of world-coordinate waypoints from start to goal (inclusive
    of goal when reachable). Returns an empty list when no path exists.

    Features:
    - 8-connected moves
    - diagonal corner-cut prevention
    - Euclidean heuristic
    - small clearance penalty near obstacles to prefer safer paths
    """
    start_cell = grid.world_to_cell(start[0], start[1])
    goal_cell = grid.world_to_cell(goal[0], goal[1])

    if not grid.in_bounds(*start_cell) or not grid.in_bounds(*goal_cell):
        return []
    if grid.is_blocked_cell(*goal_cell):
        # Try to find a nearby free goal cell.
        alt = _nearest_free_cell(grid, goal_cell, max_radius_cells=8)
        if alt is None:
            return []
        goal_cell = alt
    if grid.is_blocked_cell(*start_cell):
        alt = _nearest_free_cell(grid, start_cell, max_radius_cells=8)
        if alt is None:
            return []
        start_cell = alt

    def heuristic(a: GridCell, b: GridCell) -> float:
        return math.hypot(a[0] - b[0], a[1] - b[1])

    # 8-connected neighbors: (dx, dy, cost)
    neighbors = [
        (1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0),
        (1, 1, math.sqrt(2.0)), (1, -1, math.sqrt(2.0)),
        (-1, 1, math.sqrt(2.0)), (-1, -1, math.sqrt(2.0)),
    ]

    open_heap: List[Tuple[float, float, GridCell]] = []
    heapq.heappush(open_heap, (heuristic(start_cell, goal_cell), 0.0, start_cell))
    came_from: dict[GridCell, Optional[GridCell]] = {start_cell: None}
    g_score: dict[GridCell, float] = {start_cell: 0.0}
    closed: set[GridCell] = set()

    while open_heap:
        _, g_current, current = heapq.heappop(open_heap)
        if current in closed:
            continue
        if g_current > g_score.get(current, float("inf")) + 1e-9:
            continue
        if current == goal_cell:
            path = _reconstruct_path(grid, came_from, current)
            # Use exact start/goal coordinates when they lie in their grid cells
            # so the controller terminates at the true destination, not a cell center.
            if path and grid.world_to_cell(*path[0]) == start_cell:
                path[0] = (float(start[0]), float(start[1]))
            if path and grid.world_to_cell(goal[0], goal[1]) == goal_cell:
                path[-1] = (float(goal[0]), float(goal[1]))
            return path
        closed.add(current)

        cx, cy = current
        for dx, dy, move_cost in neighbors:
            nx, ny = cx + dx, cy + dy
            nxt = (nx, ny)
            if not grid.in_bounds(nx, ny) or grid.is_blocked_cell(nx, ny):
                continue
            # Prevent diagonal corner cutting.
            if dx != 0 and dy != 0:
                if grid.is_blocked_cell(cx + dx, cy) or grid.is_blocked_cell(cx, cy + dy):
                    continue

            # Clearance penalty: prefer cells farther from obstacles.
            clearance_penalty = 0.0
            # Check 4-neighborhood for nearby obstacles (cheap local check).
            near_wall = 0
            for ax, ay in ((1, 0), (-1, 0), (0, 1), (0, -1)):
                bx, by = nx + ax, ny + ay
                if not grid.in_bounds(bx, by) or grid.is_blocked_cell(bx, by):
                    near_wall += 1
            if near_wall > 0:
                clearance_penalty = 0.15 * near_wall

            tentative_g = g_current + move_cost + clearance_penalty
            if tentative_g < g_score.get(nxt, float("inf")):
                came_from[nxt] = current
                g_score[nxt] = tentative_g
                f = tentative_g + heuristic(nxt, goal_cell)
                heapq.heappush(open_heap, (f, tentative_g, nxt))

    return []


def _nearest_free_cell(grid: OccupancyGrid, cell: GridCell, max_radius_cells: int = 6) -> Optional[GridCell]:
    cx, cy = cell
    if grid.in_bounds(cx, cy) and not grid.is_blocked_cell(cx, cy):
        return cell
    for r in range(1, max_radius_cells + 1):
        for dy in range(-r, r + 1):
            for dx in range(-r, r + 1):
                if max(abs(dx), abs(dy)) != r:
                    continue
                nx, ny = cx + dx, cy + dy
                if grid.in_bounds(nx, ny) and not grid.is_blocked_cell(nx, ny):
                    return (nx, ny)
    return None


def _reconstruct_path(grid: OccupancyGrid, came_from: dict[GridCell, Optional[GridCell]], current: GridCell) -> List[Point]:
    cells: List[GridCell] = []
    while current is not None:
        cells.append(current)
        current = came_from.get(current)
    cells.reverse()
    # Convert to world points and simplify collinear segments.
    world = [grid.cell_to_world(cx, cy) for cx, cy in cells]
    if not world:
        return []
    simplified: List[Point] = [world[0]]
    for i in range(1, len(world) - 1):
        px, py = simplified[-1]
        cx, cy = world[i]
        nx, ny = world[i + 1]
        # Keep point if direction changes.
        v1 = (cx - px, cy - py)
        v2 = (nx - cx, ny - cy)
        cross = v1[0] * v2[1] - v1[1] * v2[0]
        if abs(cross) > 1e-6:
            simplified.append(world[i])
    simplified.append(world[-1])
    return simplified


class PurePursuit:
    """Pure pursuit controller for a differential-drive robot.

    Produces left/right wheel PWM commands in [-max_pwm, max_pwm].
    """

    def __init__(
        self,
        wheel_base_m: float = 0.42,
        wheel_diameter_m: float = 0.072,
        motor_to_front_body_m: float = 0.04,
        max_pwm: int = 255,
        max_linear_speed_mps: float = 0.6,
        cruise_speed_mps: float = 0.35,
        slow_speed_mps: float = 0.15,
        lookahead_m: float = 0.6,
        goal_tolerance_m: float = 0.35,
        heading_slowdown_rad: float = 0.8,
        obstacle_stop_distance_m: float = 0.45,
        obstacle_slow_distance_m: float = 0.9,
        deadband_pwm: int = 0,
        left_k_mps_per_duty: float | None = None,
        right_k_mps_per_duty: float | None = None,
        left_reverse_k_mps_per_duty: float | None = None,
        right_reverse_k_mps_per_duty: float | None = None,
        reverse_speed_factor: float = 1.0,
        deadband_left_pwm: int | None = None,
        deadband_right_pwm: int | None = None,
    ):
        self.wheel_base_m = wheel_base_m
        self.wheel_diameter_m = wheel_diameter_m
        self.motor_to_front_body_m = motor_to_front_body_m
        self.max_pwm = max_pwm
        self.max_linear_speed_mps = max_linear_speed_mps
        self.cruise_speed_mps = cruise_speed_mps
        self.slow_speed_mps = slow_speed_mps
        self.lookahead_m = lookahead_m
        self.goal_tolerance_m = goal_tolerance_m
        self.heading_slowdown_rad = heading_slowdown_rad
        self.obstacle_stop_distance_m = obstacle_stop_distance_m
        self.obstacle_slow_distance_m = obstacle_slow_distance_m
        self.deadband_pwm = deadband_pwm
        # Per-side, per-direction ground-speed model (LiDAR scan-match
        # 2026-12-30): v = k * (pwm - deadband) for pwm>0 and
        # v = k_reverse * (pwm + deadband) for pwm<0. The right side is
        # slightly weaker forward (~0.9%) and noticeably weaker reverse
        # (~6.1%), and reverse is ~7.6% faster overall. Explicit reverse
        # slopes win; otherwise forward k * reverse_speed_factor is used.
        _k = (max_linear_speed_mps / max_pwm) if max_pwm else 0.0
        self.left_k_mps_per_duty = _k if left_k_mps_per_duty is None else left_k_mps_per_duty
        self.right_k_mps_per_duty = _k if right_k_mps_per_duty is None else right_k_mps_per_duty
        self.reverse_speed_factor = reverse_speed_factor
        self.left_reverse_k_mps_per_duty = (
            self.left_k_mps_per_duty * reverse_speed_factor
            if left_reverse_k_mps_per_duty is None
            else left_reverse_k_mps_per_duty
        )
        self.right_reverse_k_mps_per_duty = (
            self.right_k_mps_per_duty * reverse_speed_factor
            if right_reverse_k_mps_per_duty is None
            else right_reverse_k_mps_per_duty
        )
        self.deadband_left_pwm = deadband_pwm if deadband_left_pwm is None else deadband_left_pwm
        self.deadband_right_pwm = deadband_pwm if deadband_right_pwm is None else deadband_right_pwm

    def wheel_rpm(self, linear_mps: float) -> float:
        """Wheel rotational speed (rpm) for a desired linear wheel speed."""
        circumference = math.pi * self.wheel_diameter_m
        return (linear_mps / circumference) * 60.0 if circumference > 0 else 0.0

    def _side_model(self, side: str, linear_mps: float) -> tuple[float, int]:
        right = side == "R"
        if linear_mps < 0:
            k = self.right_reverse_k_mps_per_duty if right else self.left_reverse_k_mps_per_duty
        else:
            k = self.right_k_mps_per_duty if right else self.left_k_mps_per_duty
        db = self.deadband_right_pwm if right else self.deadband_left_pwm
        return k, db

    def _speed_to_pwm(self, linear_mps: float, side: str = "L") -> int:
        # Inverse of the per-side deadband ground-speed model used by
        # the simulator/dead-reckoning: pwm = deadband_side + |v|/k_side.
        if linear_mps == 0:
            return 0
        k, db = self._side_model(side, linear_mps)
        if k <= 0:
            return 0
        scaled = db + abs(linear_mps) / k
        # A nonzero speed must land strictly outside the deadband: rounding
        # db + tiny_v/k can equal db, which apply_deadband() maps back to 0.
        duty = max(int(round(scaled)), int(db) + 1)
        duty = int(clamp(duty, 0, self.max_pwm))
        return duty if linear_mps > 0 else -duty

    def _model_speed(self, pwm: int, side: str) -> float:
        k, db = self._side_model(side, pwm)
        return apply_deadband(pwm, db) * k

    def _speed_pair_to_pwm(self, v_left: float, v_right: float) -> tuple[int, int]:
        """Convert desired wheel speeds to an integer PWM pair.

        Independent rounding of the two sides causes PWM-quantisation
        veer when the sides are compensated for a small (<1 step)
        asymmetry, especially at low duty. Enumerate nearby integer
        duties per side and pick the pair that best preserves the
        requested differential (straightness) while tracking speed.
        """
        choices: list[list[int]] = []
        for side, v in (("L", v_left), ("R", v_right)):
            if v == 0:
                choices.append([0])
                continue
            k, db = self._side_model(side, v)
            if k <= 0:
                choices.append([0])
                continue
            mag = max(db + abs(v) / k, db + 0.5)
            lo = max(int(math.floor(mag)) - 1, int(db) + 1)
            hi = min(int(math.ceil(mag)) + 1, self.max_pwm)
            if hi < lo:
                lo = hi = int(clamp(lo, 0, self.max_pwm))
            duties = [p if v > 0 else -p for p in range(lo, hi + 1)]
            choices.append(duties)
        desired_diff = (v_right - v_left) / 2.0
        best: tuple[float, int, int] | None = None
        for left_pwm in choices[0]:
            for right_pwm in choices[1]:
                sl = self._model_speed(left_pwm, "L")
                sr = self._model_speed(right_pwm, "R")
                common_err = ((sl - v_left) + (sr - v_right)) / 2.0
                diff_err = ((sr - sl) / 2.0) - desired_diff
                # Curvature/differential error is weighted heavily:
                # a straight target must stay straight; speed error is
                # secondary within the integer-PWM quantisation floor.
                cost = common_err * common_err + 9.0 * diff_err * diff_err
                if best is None or cost < best[0]:
                    best = (cost, left_pwm, right_pwm)
        assert best is not None
        return best[1], best[2]

    def _find_lookahead_point(self, pose: Pose, path: Sequence[Point]) -> Optional[Point]:
        if not path:
            return None
        # Find closest segment point index by proximity, then look ahead from there.
        closest_idx = 0
        closest_dist = float("inf")
        for i, (px, py) in enumerate(path):
            d = math.hypot(px - pose.x, py - pose.y)
            if d < closest_dist:
                closest_dist = d
                closest_idx = i

        # Prefer a point at least lookahead distance away along the remaining path.
        for i in range(closest_idx, len(path)):
            px, py = path[i]
            if math.hypot(px - pose.x, py - pose.y) >= self.lookahead_m:
                return (px, py)
        return path[-1]

    def _obstacle_ahead_distance(self, pose: Pose, scan: Optional[LidarScan], front_arc_rad: float = 0.45) -> float:
        """Return minimum valid obstacle distance in a forward arc, or inf."""
        if scan is None or not scan.readings:
            return float("inf")
        min_dist = float("inf")
        for angle_rel, dist, valid in scan.readings:
            if not valid or dist is None:
                continue
            if abs(normalize_angle(angle_rel)) <= front_arc_rad and dist > 0.05:
                if dist < min_dist:
                    min_dist = dist
        return min_dist

    def compute(
        self,
        pose: Pose,
        path: Sequence[Point],
        scan: Optional[LidarScan] = None,
    ) -> Tuple[int, int, str]:
        """Compute (left_pwm, right_pwm, status)."""
        if not path:
            return 0, 0, "no_path"

        goal = path[-1]
        goal_dist = math.hypot(goal[0] - pose.x, goal[1] - pose.y)
        if goal_dist <= self.goal_tolerance_m:
            return 0, 0, "arrived"

        target = self._find_lookahead_point(pose, path)
        if target is None:
            return 0, 0, "no_path"

        dx = target[0] - pose.x
        dy = target[1] - pose.y
        target_dist = math.hypot(dx, dy)
        if target_dist < 1e-6:
            return 0, 0, "arrived"

        angle_to_target = math.atan2(dy, dx)
        heading_error = normalize_angle(angle_to_target - pose.theta)

        # Base speed: slow down for large heading error or when near goal.
        speed = self.cruise_speed_mps
        if abs(heading_error) > self.heading_slowdown_rad:
            speed = self.slow_speed_mps
        if goal_dist < max(self.goal_tolerance_m * 2.0, 0.8):
            speed = min(speed, self.slow_speed_mps)

        # Obstacle slowdown/stop.
        front_dist = self._obstacle_ahead_distance(pose, scan)
        if front_dist <= self.obstacle_stop_distance_m:
            # Obstacle directly ahead: stop and let caller replan/wait.
            return 0, 0, "blocked"
        if front_dist < self.obstacle_slow_distance_m:
            # Scale speed linearly between stop and slow distances.
            span = max(self.obstacle_slow_distance_m - self.obstacle_stop_distance_m, 1e-6)
            scale = clamp((front_dist - self.obstacle_stop_distance_m) / span, 0.0, 1.0)
            speed = min(speed, self.slow_speed_mps + scale * (self.cruise_speed_mps - self.slow_speed_mps))

        # Pure pursuit curvature: kappa = 2*sin(alpha)/L_d
        lookahead = max(self.lookahead_m, target_dist, 0.2)
        curvature = 2.0 * math.sin(heading_error) / lookahead

        # Differential drive: v_l = v*(1 - kappa*L/2), v_r = v*(1 + kappa*L/2)
        half_base = self.wheel_base_m / 2.0
        v_left = speed * (1.0 - curvature * half_base)
        v_right = speed * (1.0 + curvature * half_base)

        # Normalize to max speed while preserving turning ratio.
        max_v = max(abs(v_left), abs(v_right), 1e-6)
        if max_v > self.max_linear_speed_mps:
            scale = self.max_linear_speed_mps / max_v
            v_left *= scale
            v_right *= scale

        left_pwm, right_pwm = self._speed_pair_to_pwm(v_left, v_right)

        # Ensure minimum movement when not arrived/blocked (avoid deadband stall).
        min_pwm = 45
        if speed > 0.05 and abs(left_pwm) < min_pwm and abs(right_pwm) < min_pwm:
            # Preserve sign/ratio with a small boost.
            if abs(left_pwm) >= abs(right_pwm):
                boost = min_pwm / max(abs(left_pwm), 1)
            else:
                boost = min_pwm / max(abs(right_pwm), 1)
            left_pwm = int(clamp(round(left_pwm * boost), -self.max_pwm, self.max_pwm))
            right_pwm = int(clamp(round(right_pwm * boost), -self.max_pwm, self.max_pwm))

        return left_pwm, right_pwm, "tracking"


class Navigator:
    """High-level navigation facade.

    Combines OccupancyGrid + A* + PurePursuit. Typical usage:

        nav = Navigator.from_config_file("tour_map.json")
        nav.set_scan(pose, scan)                    # update map from LiDAR
        nav.plan_to(goal_x, goal_y, start_pose=pose) # compute path
        left, right, status = nav.step(pose, scan)   # control output
    """

    def __init__(self, config: dict):
        self.config = config
        robot = config.get("robot", {})
        grid_cfg = config.get("grid", {})
        nav_cfg = config.get("navigation", {})

        self.inflation_m = float(grid_cfg.get("inflation_m", 0.35))
        self.max_range_m = float(nav_cfg.get("max_range_m", grid_cfg.get("lidar_max_range_m", 8.0)))

        self.controller = PurePursuit(
            wheel_base_m=float(robot.get("wheel_base_m", 0.42)),
            wheel_diameter_m=float(robot.get("wheel_diameter_m", 0.072)),
            motor_to_front_body_m=float(robot.get("motor_to_front_body_m", 0.04)),
            max_pwm=int(robot.get("max_wheel_speed", 255)),
            max_linear_speed_mps=float(robot.get("max_linear_speed_mps", 0.6)),
            cruise_speed_mps=float(robot.get("cruise_speed_mps", 0.35)),
            slow_speed_mps=float(robot.get("slow_speed_mps", 0.15)),
            lookahead_m=float(nav_cfg.get("lookahead_m", 0.6)),
            goal_tolerance_m=float(nav_cfg.get("goal_tolerance_m", 0.35)),
            heading_slowdown_rad=float(nav_cfg.get("heading_slowdown_rad", 0.8)),
            obstacle_stop_distance_m=float(nav_cfg.get("obstacle_stop_distance_m", 0.45)),
            obstacle_slow_distance_m=float(nav_cfg.get("obstacle_slow_distance_m", 0.9)),
            deadband_pwm=int(robot.get("deadband_pwm", 0)),
            left_k_mps_per_duty=robot.get("left_k_mps_per_duty"),
            right_k_mps_per_duty=robot.get("right_k_mps_per_duty"),
            left_reverse_k_mps_per_duty=robot.get("left_reverse_k_mps_per_duty"),
            right_reverse_k_mps_per_duty=robot.get("right_reverse_k_mps_per_duty"),
            reverse_speed_factor=float(robot.get("reverse_speed_factor", 1.0)),
            deadband_left_pwm=robot.get("deadband_left_pwm"),
            deadband_right_pwm=robot.get("deadband_right_pwm"),
        )

        # Static map: known obstacles, inflated once for safety clearance.
        self.base_grid = OccupancyGrid(
            width_m=float(grid_cfg.get("width_m", 16.0)),
            height_m=float(grid_cfg.get("height_m", 12.0)),
            resolution_m=float(grid_cfg.get("resolution_m", 0.1)),
        )
        for obs in config.get("known_obstacles", []):
            self.base_grid.add_rect_obstacle(
                float(obs["x1"]), float(obs["y1"]), float(obs["x2"]), float(obs["y2"])
            )
        self.base_grid.inflate(self.inflation_m)

        self.grid = self._fresh_grid()
        self.path: List[Point] = []
        self.goal: Optional[Point] = None
        self.last_pose: Optional[Pose] = None

    @classmethod
    def from_config_file(cls, path: str) -> "Navigator":
        with open(path, "r", encoding="utf-8") as f:
            return cls(json.load(f))

    @classmethod
    def from_config_dict(cls, config: dict) -> "Navigator":
        return cls(config)

    def _fresh_grid(self) -> OccupancyGrid:
        """Fresh copy of the static grid so scan hits never permanently seal corridors."""
        b = self.base_grid
        g = OccupancyGrid(b.width_m, b.height_m, b.resolution)
        g._cells = [row[:] for row in b._cells]
        g._blocked = [row[:] for row in b._blocked]
        return g

    def set_scan(self, pose: Pose, scan: LidarScan) -> None:
        """Rebuild working grid from static map, integrate scan, and inflate hits.

        Starting from a fresh copy of the already-inflated static grid guarantees
        scan hits never permanently seal corridors. Since from_scan() never erases
        OCCUPIED cells, inflating only the newly occupied scan hits is equivalent
        to calling inflate() on the entire grid, but much faster.
        """
        self.last_pose = pose.copy()
        self.grid = self._fresh_grid()
        self.grid.from_scan(pose, scan, max_range=self.max_range_m)
        r_cells = int(math.ceil(self.inflation_m / self.grid.resolution))
        new_hits = [
            (cx, cy)
            for cy in range(self.grid.rows)
            for cx in range(self.grid.cols)
            if self.grid._cells[cy][cx] == self.grid.OCCUPIED
            and not self.base_grid._blocked[cy][cx]
        ]
        for cx, cy in new_hits:
            for dy in range(-r_cells, r_cells + 1):
                for dx in range(-r_cells, r_cells + 1):
                    nx, ny = cx + dx, cy + dy
                    if not self.grid.in_bounds(nx, ny):
                        continue
                    if dx * dx + dy * dy <= r_cells * r_cells:
                        self.grid._blocked[ny][nx] = True
                        self.grid._cells[ny][nx] = self.grid.OCCUPIED

    def plan_to(self, goal_x: float, goal_y: float, start_pose: Optional[Pose] = None) -> List[Point]:
        """Set goal and compute an A* path from start_pose (or last observed pose)."""
        self.goal = (float(goal_x), float(goal_y))
        start_pose = start_pose or self.last_pose
        if start_pose is None:
            raise ValueError("start_pose is required before plan_to(); call set_scan() or step() first")
        self.path = astar(self.grid, (start_pose.x, start_pose.y), self.goal)
        return list(self.path)

    def reached_goal(self, pose: Pose, tol: Optional[float] = None) -> bool:
        if self.goal is None:
            return False
        tol = self.controller.goal_tolerance_m if tol is None else tol
        return math.hypot(self.goal[0] - pose.x, self.goal[1] - pose.y) <= tol

    def step(self, pose: Pose, scan: Optional[LidarScan] = None) -> Tuple[int, int, str]:
        """Closed-loop control tick: refresh map, replan from current pose, compute command.

        Returns (left_pwm, right_pwm, status) with status in
        {'tracking', 'arrived', 'blocked', 'no_path', 'replanning'}.
        """
        if scan is not None:
            self.set_scan(pose, scan)
        else:
            self.last_pose = pose.copy()

        if self.goal is None:
            return 0, 0, "no_path"
        if self.reached_goal(pose):
            self.path = []
            return 0, 0, "arrived"

        prev_path = self.path
        self.path = astar(self.grid, (pose.x, pose.y), self.goal)
        if not self.path:
            self.path = prev_path
            return 0, 0, "no_path"

        left, right, status = self.controller.compute(pose, self.path, scan=scan)
        if status == "tracking" and self.path != prev_path:
            status = "replanning"
        return left, right, status

    def get_path(self) -> List[Point]:
        return list(self.path)


def _point_to_segment_distance(p: Point, a: Point, b: Point) -> float:
    ax, ay = a
    bx, by = b
    px, py = p
    abx = bx - ax
    aby = by - ay
    ab2 = abx * abx + aby * aby
    if ab2 <= 1e-9:
        return math.hypot(px - ax, py - ay)
    t = clamp(((px - ax) * abx + (py - ay) * aby) / ab2, 0.0, 1.0)
    cx = ax + t * abx
    cy = ay + t * aby
    return math.hypot(px - cx, py - cy)


def load_tour_config(path: str) -> dict:
    with open(path, "r", encoding="utf-8") as f:
        return json.load(f)


__all__ = [
    "Pose",
    "LidarScan",
    "OccupancyGrid",
    "PurePursuit",
    "Navigator",
    "astar",
    "match_pose",
    "DEMO_MAP",
    "load_tour_config",
    "normalize_angle",
    "clamp",
]
