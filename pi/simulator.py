#!/usr/bin/env python3
"""Headless 2D simulator for the NEXUS-4 tour-guide rover.

Simulates:
- differential-drive kinematics with simple noise
- 360-degree LiDAR raycasting against map obstacles
- the Navigator (occupancy grid + A* + pure pursuit)

Runs the rover to all 4 destinations defined in tour_map.json.

Usage:
    python3 simulator.py
    python3 simulator.py --verbose
    python3 simulator.py --map tour_map.json --timeout 90
"""

from __future__ import annotations

import argparse
import math
import os
import random
import sys
from dataclasses import dataclass
from typing import List, Optional, Sequence, Tuple

# Make local imports work when run from repo root or pi/ directory.
THIS_DIR = os.path.dirname(os.path.abspath(__file__))
if THIS_DIR not in sys.path:
    sys.path.insert(0, THIS_DIR)

from nav_core import LidarScan, Navigator, Pose, apply_deadband, clamp, load_tour_config, normalize_angle


Point = Tuple[float, float]


@dataclass
class RectObstacle:
    name: str
    x1: float
    y1: float
    x2: float
    y2: float

    def normalized(self) -> "RectObstacle":
        return RectObstacle(self.name, min(self.x1, self.x2), min(self.y1, self.y2), max(self.x1, self.x2), max(self.y1, self.y2))

    def contains(self, x: float, y: float, margin: float = 0.0) -> bool:
        r = self.normalized()
        return (r.x1 - margin) <= x <= (r.x2 + margin) and (r.y1 - margin) <= y <= (r.y2 + margin)


class SimulatorMap:
    def __init__(self, config: dict):
        self.width = float(config["grid"]["width_m"])
        self.height = float(config["grid"]["height_m"])
        self.obstacles: List[RectObstacle] = []
        for obs in config.get("known_obstacles", []):
            self.obstacles.append(
                RectObstacle(
                    str(obs.get("name", "obstacle")),
                    float(obs["x1"]),
                    float(obs["y1"]),
                    float(obs["x2"]),
                    float(obs["y2"]),
                ).normalized()
            )

    def in_bounds(self, x: float, y: float) -> bool:
        return 0.0 <= x <= self.width and 0.0 <= y <= self.height

    def is_collision(self, x: float, y: float, radius: float = 0.0) -> bool:
        if not self.in_bounds(x, y):
            return True
        for obs in self.obstacles:
            if obs.contains(x, y, margin=radius):
                return True
        return False

    def raycast(self, x: float, y: float, angle: float, max_range: float) -> float:
        """Raycast from (x,y) at world angle, return distance to nearest obstacle/boundary."""
        dx = math.cos(angle)
        dy = math.sin(angle)
        best = max_range

        # World boundaries (axis-aligned).
        if abs(dx) > 1e-9:
            t = (0.0 - x) / dx
            if 0 < t < best:
                y_hit = y + t * dy
                if -1e-6 <= y_hit <= self.height + 1e-6:
                    best = t
            t = (self.width - x) / dx
            if 0 < t < best:
                y_hit = y + t * dy
                if -1e-6 <= y_hit <= self.height + 1e-6:
                    best = t
        if abs(dy) > 1e-9:
            t = (0.0 - y) / dy
            if 0 < t < best:
                x_hit = x + t * dx
                if -1e-6 <= x_hit <= self.width + 1e-6:
                    best = t
            t = (self.height - y) / dy
            if 0 < t < best:
                x_hit = x + t * dx
                if -1e-6 <= x_hit <= self.width + 1e-6:
                    best = t

        # Axis-aligned rectangles.
        for obs in self.obstacles:
            t = _ray_aabb_intersection(x, y, dx, dy, obs.x1, obs.y1, obs.x2, obs.y2)
            if t is not None and 0 < t < best:
                best = t

        return max(0.0, best)


def _ray_aabb_intersection(ox: float, oy: float, dx: float, dy: float, x1: float, y1: float, x2: float, y2: float) -> Optional[float]:
    tmin = -float("inf")
    tmax = float("inf")

    if abs(dx) < 1e-9:
        if ox < x1 or ox > x2:
            return None
    else:
        inv = 1.0 / dx
        t1 = (x1 - ox) * inv
        t2 = (x2 - ox) * inv
        t_near, t_far = (t1, t2) if t1 <= t2 else (t2, t1)
        tmin = max(tmin, t_near)
        tmax = min(tmax, t_far)
        if tmin > tmax:
            return None

    if abs(dy) < 1e-9:
        if oy < y1 or oy > y2:
            return None
    else:
        inv = 1.0 / dy
        t1 = (y1 - oy) * inv
        t2 = (y2 - oy) * inv
        t_near, t_far = (t1, t2) if t1 <= t2 else (t2, t1)
        tmin = max(tmin, t_near)
        tmax = min(tmax, t_far)
        if tmin > tmax:
            return None

    if tmax < 0:
        return None
    if tmin >= 0:
        return tmin
    return tmax


class DifferentialDriveSim:
    """Differential-drive kinematics with optional small process noise."""

    def __init__(self, config: dict, seed: int = 42, noise_scale: float = 0.005, heading_noise: float = 0.005):
        robot = config.get("robot", {})
        self.wheel_base = float(robot.get("wheel_base_m", 0.42))
        self.wheel_diameter = float(robot.get("wheel_diameter_m", 0.072))
        self.motor_to_front_body_m = float(robot.get("motor_to_front_body_m", 0.04))
        self.max_pwm = int(robot.get("max_wheel_speed", 255))
        self.max_linear_speed = float(robot.get("max_linear_speed_mps", 0.6))
        self.deadband_pwm = int(robot.get("deadband_pwm", 0))
        _s = self.max_linear_speed / max(self.max_pwm, 1)
        self.left_k = float(robot.get("left_k_mps_per_duty", _s))
        self.right_k = float(robot.get("right_k_mps_per_duty", _s))
        rev_factor = float(robot.get("reverse_speed_factor", 1.0))
        self.left_reverse_k = float(
            robot.get("left_reverse_k_mps_per_duty", self.left_k * rev_factor)
        )
        self.right_reverse_k = float(
            robot.get("right_reverse_k_mps_per_duty", self.right_k * rev_factor)
        )
        self.deadband_left_pwm = int(robot.get("deadband_left_pwm", self.deadband_pwm))
        self.deadband_right_pwm = int(robot.get("deadband_right_pwm", self.deadband_pwm))
        self.noise_scale = noise_scale
        self.heading_noise = heading_noise
        self.rng = random.Random(seed)

    def pwm_to_speed(self, pwm: int, side: str = "L") -> float:
        pwm = int(clamp(pwm, -self.max_pwm, self.max_pwm))
        if side == "R":
            k = self.right_reverse_k if pwm < 0 else self.right_k
            return apply_deadband(pwm, self.deadband_right_pwm) * k
        k = self.left_reverse_k if pwm < 0 else self.left_k
        return apply_deadband(pwm, self.deadband_left_pwm) * k

    def wheel_rpm(self, linear_mps: float) -> float:
        """Wheel rotational speed (rpm) for a linear wheel speed."""
        circumference = math.pi * self.wheel_diameter
        return (linear_mps / circumference) * 60.0 if circumference > 0 else 0.0

    def front_body_point(self, pose: Pose) -> Point:
        """Front-body reference point (motor axle + motor_to_front_body_m)."""
        return (
            pose.x + self.motor_to_front_body_m * math.cos(pose.theta),
            pose.y + self.motor_to_front_body_m * math.sin(pose.theta),
        )

    def step(self, pose: Pose, left_pwm: int, right_pwm: int, dt: float) -> Pose:
        v_l = self.pwm_to_speed(left_pwm, "L")
        v_r = self.pwm_to_speed(right_pwm, "R")
        if self.noise_scale:
            v_l *= 1.0 + self.rng.uniform(-self.noise_scale, self.noise_scale)
            v_r *= 1.0 + self.rng.uniform(-self.noise_scale, self.noise_scale)

        v = (v_l + v_r) / 2.0
        omega = (v_r - v_l) / max(self.wheel_base, 1e-6)
        if self.heading_noise:
            omega += self.rng.uniform(-self.heading_noise, self.heading_noise)

        # Euler integration using current heading (matches SimHardware in tour_gui.py).
        new_x = pose.x + v * math.cos(pose.theta) * dt
        new_y = pose.y + v * math.sin(pose.theta) * dt
        new_theta = normalize_angle(pose.theta + omega * dt)
        return Pose(new_x, new_y, new_theta)


def simulate_lidar(
    sim_map: SimulatorMap,
    pose: Pose,
    max_range: float = 8.0,
    n_rays: int = 180,
    noise_std: float = 0.003,
    rng: Optional[random.Random] = None,
) -> LidarScan:
    """Synthetic 360-degree LiDAR scan by raycasting against map obstacles."""
    rng = rng or random.Random(0)
    readings: List[Tuple[float, float, bool]] = []
    for i in range(n_rays):
        angle_rel = -math.pi + i * (2.0 * math.pi / n_rays)
        world_angle = pose.theta + angle_rel
        d = sim_map.raycast(pose.x, pose.y, world_angle, max_range=max_range)
        if noise_std and d < max_range - 1e-3:
            d = clamp(d + rng.gauss(0.0, noise_std), 0.05, max_range)
        valid = d < max_range - 0.01
        readings.append((angle_rel, d, valid))
    return LidarScan(readings)


def path_length(points: Sequence[Point]) -> float:
    if len(points) < 2:
        return 0.0
    total = 0.0
    for i in range(len(points) - 1):
        total += math.hypot(points[i + 1][0] - points[i][0], points[i + 1][1] - points[i][1])
    return total


def run_to_destination(
    config: dict,
    sim_map: SimulatorMap,
    start_pose: Pose,
    destination: dict,
    timeout_s: float,
    verbose: bool = False,
    seed: int = 42,
) -> dict:
    nav = Navigator.from_config_dict(config)
    robot_sim = DifferentialDriveSim(config, seed=seed)
    rng = random.Random(seed)

    pose = start_pose.copy()
    goal_x = float(destination["x"])
    goal_y = float(destination["y"])
    goal_name = str(destination.get("name", "goal"))
    nav.goal = (goal_x, goal_y)

    dt = 1.0 / float(config.get("navigation", {}).get("control_hz", 20))
    max_range = float(config.get("navigation", {}).get("max_range_m", config.get("grid", {}).get("lidar_max_range_m", 8.0)))
    body_radius = 0.18  # conservative robot-center collision margin

    t = 0.0
    steps = 0
    collisions = 0
    min_obstacle_clearance = float("inf")
    trace: List[Point] = [(pose.x, pose.y)]
    status = "init"

    while t < timeout_s:
        scan = simulate_lidar(sim_map, pose, max_range=max_range, n_rays=180, noise_std=0.003, rng=rng)
        left, right, status = nav.step(pose, scan)

        if status == "blocked" or status == "no_path":
            left, right = 0, 0
        else:
            pose = robot_sim.step(pose, left, right, dt)
            trace.append((pose.x, pose.y))

        steps += 1
        t += dt

        if sim_map.is_collision(pose.x, pose.y, radius=body_radius):
            collisions += 1
            status = "collision"
            if verbose:
                print(f"  [t={t:6.2f}s] COLLISION at ({pose.x:.2f}, {pose.y:.2f})")
            break

        clearance = _min_scan_distance(scan)
        if clearance < min_obstacle_clearance:
            min_obstacle_clearance = clearance

        if verbose and (steps % int(1.0 / dt) == 0):
            dist = math.hypot(goal_x - pose.x, goal_y - pose.y)
            print(
                f"  [t={t:6.2f}s] pos=({pose.x:5.2f},{pose.y:5.2f},th={pose.theta:5.2f}) "
                f"goal='{goal_name}' dist={dist:4.2f}m status={status} cmd=({left:+4d},{right:+4d})"
            )

        if nav.reached_goal(pose):
            status = "arrived"
            break

    final_error = math.hypot(goal_x - pose.x, goal_y - pose.y)
    reached = nav.reached_goal(pose) and collisions == 0
    if not reached and status != "collision":
        status = "timeout" if t >= timeout_s else status

    return {
        "name": goal_name,
        "goal": (goal_x, goal_y),
        "reached": reached,
        "status": status,
        "final_pose": (pose.x, pose.y, pose.theta),
        "final_error_m": final_error,
        "elapsed_s": t,
        "steps": steps,
        "path_length_m": path_length(trace),
        "collisions": collisions,
        "min_obstacle_clearance_m": min_obstacle_clearance,
        "planned_path_points": len(nav.get_path()),
    }


def _min_scan_distance(scan: LidarScan) -> float:
    best = float("inf")
    for _, dist, valid in scan.readings:
        if valid and dist < best:
            best = dist
    return best if best != float("inf") else 0.0


def format_result(result: dict) -> str:
    name = result["name"]
    status = "PASS" if result["reached"] and result["collisions"] == 0 else "FAIL"
    px, py, pth = result["final_pose"]
    gx, gy = result["goal"]
    return (
        f"{status} | destination={name} "
        f"goal=({gx:.2f},{gy:.2f}) final=({px:.2f},{py:.2f},th={pth:.2f}) "
        f"error={result['final_error_m']:.3f}m "
        f"time={result['elapsed_s']:.2f}s "
        f"path_len={result['path_length_m']:.2f}m "
        f"collisions={result['collisions']} "
        f"status={result['status']}"
    )


def main(argv: Optional[Sequence[str]] = None) -> int:
    parser = argparse.ArgumentParser(description="Headless 2D simulator for NEXUS-4 rover navigation")
    parser.add_argument("--map", default=os.path.join(THIS_DIR, "tour_map.json"), help="Path to tour_map.json")
    parser.add_argument("--timeout", type=float, default=240.0, help="Per-destination timeout in seconds")
    parser.add_argument("--verbose", action="store_true", help="Print periodic progress")
    parser.add_argument("--seed", type=int, default=42, help="Random seed")
    args = parser.parse_args(argv)

    config = load_tour_config(args.map)
    sim_map = SimulatorMap(config)

    start = config.get("start_pose", {"x": 1.2, "y": 1.2, "theta": 0.0})
    pose = Pose(float(start["x"]), float(start["y"]), float(start.get("theta", 0.0)))

    # Validate start pose.
    if sim_map.is_collision(pose.x, pose.y, radius=0.18):
        print(f"FAIL | invalid start pose ({pose.x:.2f},{pose.y:.2f}) collides with map")
        return 1

    destinations_cfg = config.get("destinations", {})
    # Sort by numeric key where possible.
    def _key(k: str):
        try:
            return (0, int(k))
        except Exception:
            return (1, k)

    ordered_keys = sorted(destinations_cfg.keys(), key=_key)
    if not ordered_keys:
        print("FAIL | no destinations defined in tour_map.json")
        return 1

    print("NEXUS-4 headless simulator")
    print(f"Map: {args.map}")
    print(f"Start: ({pose.x:.2f}, {pose.y:.2f}, th={pose.theta:.2f})")
    print(f"Destinations: {len(ordered_keys)} | timeout={args.timeout:.1f}s each | seed={args.seed}")
    print("-")

    all_ok = True
    results = []

    # Run each destination from the same start pose to evaluate each route independently.
    # This is clearer for acceptance than one long chained run.
    for key in ordered_keys:
        dest = destinations_cfg[key]
        name = dest.get("name", key)
        goal = (float(dest["x"]), float(dest["y"]))
        if sim_map.is_collision(goal[0], goal[1], radius=0.1):
            result = {
                "name": name,
                "goal": goal,
                "reached": False,
                "status": "invalid_goal",
                "final_pose": (pose.x, pose.y, pose.theta),
                "final_error_m": math.hypot(goal[0] - pose.x, goal[1] - pose.y),
                "elapsed_s": 0.0,
                "steps": 0,
                "path_length_m": 0.0,
                "collisions": 0,
                "min_obstacle_clearance_m": 0.0,
                "planned_path_points": 0,
            }
        else:
            if args.verbose:
                print(f"\n==> Running to destination {key}: {name} ({goal[0]:.2f}, {goal[1]:.2f})")
            result = run_to_destination(
                config=config,
                sim_map=sim_map,
                start_pose=pose,
                destination=dest,
                timeout_s=args.timeout,
                verbose=args.verbose,
                seed=args.seed + int(key) * 100 if str(key).isdigit() else args.seed,
            )
        results.append(result)
        line = format_result(result)
        print(line)
        if not (result["reached"] and result["collisions"] == 0):
            all_ok = False

    print("-")
    passed = sum(1 for r in results if r["reached"] and r["collisions"] == 0)
    total = len(results)
    if all_ok:
        print(f"OVERALL: PASS ({passed}/{total} destinations reached, 0 collisions)")
        return 0

    print(f"OVERALL: FAIL ({passed}/{total} destinations reached)")
    return 1


if __name__ == "__main__":
    raise SystemExit(main())
