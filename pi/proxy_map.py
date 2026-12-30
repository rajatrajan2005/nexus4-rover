import json, math, statistics, sys, time
sys.path.insert(0, "/home/nexuspi/nexus4/pi")
from nav_core import OccupancyGrid, Pose, apply_deadband
from lidar_c1 import RPLidarC1
from tour_gui import load_config
from wifi_link import WifiRover, probe_health

LOG_GRID = "/home/nexuspi/nexus4/proxymap_grid.json"
cfg = load_config()
gset = cfg["grid"]
grid = OccupancyGrid(gset["width_m"], gset["height_m"], gset["resolution_m"])
pose = Pose(8.0, 6.0, 0.0)  # proxy-map frame: grid centre (corner start clipped scans)
traj = [[pose.x, pose.y, pose.theta]]
rset = cfg["robot"]
SCALE = rset["max_linear_speed_mps"] / max(rset["max_wheel_speed"], 1)
KL = float(rset.get("left_k_mps_per_duty", SCALE)); KR = float(rset.get("right_k_mps_per_duty", SCALE))
DBL = int(rset.get("deadband_left_pwm", rset.get("deadband_pwm", 0)))
DBR = int(rset.get("deadband_right_pwm", rset.get("deadband_pwm", 0)))

def log(*a):
    print(*a, flush=True)

def save():
    data = {"cols": grid.cols, "rows": grid.rows, "res": grid.resolution,
            "cells": grid._cells, "trajectory": traj,
            "final_pose": [pose.x, pose.y, pose.theta]}
    with open(LOG_GRID, "w") as f:
        json.dump(data, f)

def integrate(p, l, r, dt):
    vl, vr = apply_deadband(l, DBL) * KL, apply_deadband(r, DBR) * KR
    v = 0.5 * (vl + vr)
    omega = (vr - vl) / max(rset["wheel_base_m"], 0.01)
    p.x = min(max(p.x + v * math.cos(p.theta) * dt, 0.0), gset["width_m"])
    p.y = min(max(p.y + v * math.sin(p.theta) * dt, 0.0), gset["height_m"])
    p.theta += omega * dt

lidar = RPLidarC1("/dev/serial/by-id/usb-Silicon_Labs_CP2102N_USB_to_UART_Bridge_Controller_7ccea57bbf1df111bebbbee40f0f12f8-if00-port0")
lidar.start()

def fresh_scan(timeout=6.0):
    t0 = time.monotonic()
    while time.monotonic() - t0 < timeout:
        s = lidar.latest_scan()
        if len(s.readings) > 100:
            return s
        time.sleep(0.15)
    return lidar.latest_scan()

def sector(scan, center_deg, half=25):
    vals = []
    for a, d, ok in scan.readings:
        if not ok or d is None or not (0.15 < float(d) < 12.0):
            continue
        deg = math.degrees(float(a))
        deg = (deg + 180) % 360 - 180
        diff = abs((deg - center_deg + 180) % 360 - 180)
        if diff <= half:
            vals.append(float(d))
    if not vals:
        return (0, None, None)
    return (len(vals), round(min(vals), 2), round(statistics.median(vals), 2))

def is_clear(st):
    n, mn, med = st
    return n >= 15 and mn is not None and mn >= 0.55 and med >= 0.8

try:
    scan = fresh_scan()
    grid.from_scan(pose, scan, 8.0)
    save()
    log("initial scan integrated, pose", pose.x, pose.y, pose.theta)

    health = None
    for i in range(1, 61):
        health = probe_health(timeout_s=1.0)
        if health:
            log(f"HEALTH_OK poll {i}: {health}")
            break
        time.sleep(3)
    if not health:
        log("FAIL no health, no drive")
        sys.exit(1)

    deadline = time.monotonic() + 150
    with WifiRover() as rover:
        for step in range(12):
            if time.monotonic() > deadline:
                log("deadline reached, stopping")
                break
            scan = fresh_scan()
            grid.from_scan(pose, scan, 8.0)
            ahead = sector(scan, 0)
            left = sector(scan, 90)
            right = sector(scan, -90)
            back = sector(scan, 180)
            log(f"step {step} pose=({pose.x:.2f},{pose.y:.2f},{math.degrees(pose.theta):.0f}deg) "
                f"ahead={ahead} left={left} right={right} back={back}")
            if is_clear(ahead):
                rover.drive(135, 135, 0.6); integrate(pose, 135, 135, 0.6); act = "fwd"
            elif is_clear(left):
                rover.drive(-135, 135, 0.35); integrate(pose, -135, 135, 0.35); act = "turn-left"
            elif is_clear(right):
                rover.drive(135, -135, 0.35); integrate(pose, 135, -135, 0.35); act = "turn-right"
            elif is_clear(back) and back[1] >= 0.7:
                rover.drive(-135, -135, 0.4); integrate(pose, -135, -135, 0.4); act = "reverse"
            else:
                log("no safe direction, stopping")
                break
            traj.append([pose.x, pose.y, pose.theta])
            rover.stop()
            save()
            log(f"  -> {act}, new pose=({pose.x:.2f},{pose.y:.2f},{math.degrees(pose.theta):.0f}deg)")
            time.sleep(0.4)
        explore_traj = list(traj)
        log(f"=== RETURN: backtracking {len(explore_traj)} explore points ===")
        rdeadline = time.monotonic() + 150
        for wi in range(len(explore_traj) - 2, 0, -1):
            wx, wy = explore_traj[wi][0], explore_traj[wi][1]
            leg_ok = False
            for attempt in range(14):
                if time.monotonic() > rdeadline:
                    break
                scan = fresh_scan()
                grid.from_scan(pose, scan, 8.0)
                dx, dy = wx - pose.x, wy - pose.y
                dist = math.hypot(dx, dy)
                if dist < 0.15:
                    leg_ok = True
                    break
                ahead = sector(scan, 0)
                err = (math.atan2(dy, dx) - pose.theta + math.pi) % (2 * math.pi) - math.pi
                if abs(err) > 0.30:
                    if err > 0:
                        rover.drive(-135, 135, 0.3); integrate(pose, -135, 135, 0.3); act = "turn-left"
                    else:
                        rover.drive(135, -135, 0.3); integrate(pose, 135, -135, 0.3); act = "turn-right"
                elif ahead[0] >= 15 and ahead[1] is not None and ahead[1] >= 0.35 and ahead[2] >= 0.8:  # return corridor: traversed before, relaxed min
                    rover.drive(135, 135, 0.5); integrate(pose, 135, 135, 0.5); act = "fwd"
                else:
                    log(f" leg wp{wi} blocked ahead={ahead} dist={dist:.2f}")
                    break
                traj.append([pose.x, pose.y, pose.theta])
                rover.stop(); save()
                log(f" return wp{wi} att{attempt} dist={dist:.2f} err={math.degrees(err):.0f} -> {act} pose=({pose.x:.2f},{pose.y:.2f},{math.degrees(pose.theta):.0f})")
                time.sleep(0.3)
            log(f" leg wp{wi} target=({wx:.2f},{wy:.2f}) ok={leg_ok}")
            if time.monotonic() > rdeadline:
                break
        for _ in range(16):
            err = (0.0 - pose.theta + math.pi) % (2 * math.pi) - math.pi
            if abs(err) < 0.15:
                break
            if err > 0:
                rover.drive(-135, 135, 0.25); integrate(pose, -135, 135, 0.25)
            else:
                rover.drive(135, -135, 0.25); integrate(pose, 135, -135, 0.25)
            traj.append([pose.x, pose.y, pose.theta]); rover.stop(); save(); time.sleep(0.3)
        log(f"RETURN DONE est pose=({pose.x:.2f},{pose.y:.2f},{math.degrees(pose.theta):.1f}deg) start=(8.00,6.00,0deg)")
        rover.stop()
        log("final health:", rover.health())
    save()
    log("=== proxy map DONE ===")
finally:
    try:
        lidar.stop()
    except Exception:
        pass
