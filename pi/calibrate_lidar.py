#!/usr/bin/env python3
"""Calibrate and diagnose the Slamtec RPLidar C1 on the Pi 5.

Run with the touchscreen service stopped so /dev/ttyUSB0 is free:
    sudo systemctl stop nexus4-touch
    python3 ~/nexus4/pi/calibrate_lidar.py --seconds 8
    sudo systemctl start nexus4-touch

Checks:
  * Device info / health / scan-mode configuration (official S&C protocol)
  * Raw node stream integrity (sync/check bits, quality, distance)
  * Rotation frequency (RPM / Hz) from sync markers
  * 360-degree angular coverage (1-degree bins, dead angles, gaps)
  * Distance and quality percentiles, angle-wrap vs sync agreement
  * Agreement between raw parser and lidar_c1.RPLidarC1 driver output
  * Optional PMIC / RP1 ADC power rail readings during stop vs scan
"""

from __future__ import annotations

import argparse
import math
import statistics
import struct
import subprocess
import time
import serial

from lidar_c1 import C1_BAUD, DEFAULT_PORT, RPLidarC1, find_lidar_port

CMD_STOP = 0x25
CMD_SCAN = 0x20
CMD_RESET = 0x40
CMD_GET_DEVICE_INFO = 0x50
CMD_GET_DEVICE_HEALTH = 0x52
CMD_GET_LIDAR_CONF = 0x84

ANS_DEVINFO = 0x04
ANS_DEVHEALTH = 0x06
ANS_MEASUREMENT = 0x81
ANS_GET_CONF = 0x20

CONF_SCAN_MODE_COUNT = 0x00000070
CONF_SCAN_MODE_US_PER_SAMPLE = 0x00000071
CONF_SCAN_MODE_MAX_DISTANCE = 0x00000074
CONF_SCAN_MODE_ANS_TYPE = 0x00000075
CONF_SCAN_MODE_NAME = 0x0000007F
CONF_SCAN_MODE_TYPICAL = 0x0000007C
CONF_DESIRED_ROT_FREQ = 0x00000001
CONF_MIN_ROT_FREQ = 0x00000004
CONF_MAX_ROT_FREQ = 0x00000005
CONF_MODEL_NAME_ALIAS = 0x00000081


def xor_checksum(data: bytes) -> int:
    c = 0
    for b in data:
        c ^= b
    return c


def send_command(ser: serial.Serial, cmd: int, payload: bytes = b"") -> None:
    has_payload = bool(payload)
    frame = bytearray([0xA5, cmd | (0x80 if has_payload else 0)])
    if has_payload:
        frame.append(len(payload))
        frame.extend(payload)
    frame.append(xor_checksum(frame))
    ser.reset_input_buffer()
    ser.write(bytes(frame))
    ser.flush()


def read_response(ser: serial.Serial, expected_type: int, timeout: float = 1.5) -> bytes:
    deadline = time.monotonic() + timeout
    buf = bytearray()
    while time.monotonic() < deadline:
        chunk = ser.read(256)
        if chunk:
            buf.extend(chunk)
        i = buf.find(b"\xa5\x5a")
        if i < 0:
            del buf[:-1]
            continue
        if len(buf) < i + 7:
            continue
        size_q30 = struct.unpack_from("<I", buf, i + 2)[0]
        size = size_q30 & 0x3FFFFFFF
        ans_type = buf[i + 6]
        if len(buf) < i + 7 + size:
            continue
        payload = bytes(buf[i + 7 : i + 7 + size])
        del buf[: i + 7 + size]
        if ans_type != expected_type:
            continue
        # size field is the exact answer payload length (no extra checksum byte)
        return payload
    raise TimeoutError(f"no response for answer type 0x{expected_type:02x}")


def query_info(ser: serial.Serial) -> dict:
    out: dict = {}
    send_command(ser, CMD_GET_DEVICE_INFO)
    try:
        p = read_response(ser, ANS_DEVINFO)
        if len(p) >= 20:
            model, fw, hw = p[0], struct.unpack_from("<H", p, 1)[0], p[3]
            sn = p[4:20].rstrip(b"\x00").decode("ascii", "replace")
            out["device_info"] = {
                "model_raw": f"0x{model:02x}",
                "model": f"C{(model >> 4) - 4 + 1}M{model & 0xF}" if (model >> 4) >= 4 else f"0x{model:02x}",
                "firmware": f"{fw >> 8}.{fw & 0xFF}",
                "hardware": hw,
                "serial": sn,
            }
    except TimeoutError as e:
        out["device_info_error"] = str(e)

    send_command(ser, CMD_GET_DEVICE_HEALTH)
    try:
        p = read_response(ser, ANS_DEVHEALTH)
        if len(p) >= 3:
            status, err = p[0], struct.unpack_from("<H", p, 1)[0]
            out["health"] = {"status": {0: "OK", 1: "WARNING", 2: "ERROR"}.get(status, str(status)),
                             "error_code": err}
    except TimeoutError as e:
        out["health_error"] = str(e)

    def conf(t: int, length: int) -> bytes | None:
        try:
            send_command(ser, CMD_GET_LIDAR_CONF, struct.pack("<I", t))
            return read_response(ser, ANS_GET_CONF)[4:4 + length]
        except TimeoutError:
            return None

    b = conf(CONF_SCAN_MODE_COUNT, 2)
    out["scan_mode_count"] = struct.unpack("<H", b)[0] if b and len(b) >= 2 else None
    b = conf(CONF_SCAN_MODE_TYPICAL, 2)
    out["typical_scan_mode"] = struct.unpack("<H", b)[0] if b and len(b) >= 2 else None
    b = conf(CONF_MIN_ROT_FREQ, 2)
    out["min_rpm"] = struct.unpack("<H", b)[0] if b and len(b) >= 2 else None
    b = conf(CONF_MAX_ROT_FREQ, 2)
    out["max_rpm"] = struct.unpack("<H", b)[0] if b and len(b) >= 2 else None
    b = conf(CONF_DESIRED_ROT_FREQ, 4)
    out["desired_rpm"] = struct.unpack_from("<H", b)[0] if b and len(b) >= 2 else None
    b = conf(CONF_MODEL_NAME_ALIAS, 32)
    if b:
        out["model_alias"] = b.rstrip(b"\x00").decode("ascii", "replace")
    modes = []
    n = out["scan_mode_count"] or 0
    for i in range(min(n, 8)):
        try:
            def mode_field(kind: int, nbytes: int):
                # getLidarConf payload: u32 conf type + optional u16 scan mode ID
                send_command(ser, CMD_GET_LIDAR_CONF,
                             struct.pack("<I", kind) + struct.pack("<H", i))
                raw = read_response(ser, ANS_GET_CONF, 0.6)
                return raw[4:4 + nbytes]
            s = mode_field(CONF_SCAN_MODE_US_PER_SAMPLE, 4)
            d = mode_field(CONF_SCAN_MODE_MAX_DISTANCE, 4)
            a = mode_field(CONF_SCAN_MODE_ANS_TYPE, 1)
            nm = mode_field(CONF_SCAN_MODE_NAME, 32)
            modes.append({
                "id": i,
                "us_per_sample": (struct.unpack("<I", s)[0] / 256.0) if s and len(s) >= 4 else None,
                "max_distance_m": (struct.unpack("<I", d)[0] >> 8) if d and len(d) >= 4 else None,
                "ans_type": f"0x{a[0]:02x}" if a else None,
                "name": nm.rstrip(b"\x00").decode("ascii", "replace") if nm else None,
            })
        except TimeoutError:
            break
    if modes:
        out["scan_modes"] = modes
    return out


def query_motor_speed(ser: serial.Serial) -> str:
    """GET_MOTOR_SPEED (0xA0); run only after scans are finished."""
    try:
        send_command(ser, 0xA0)
        p = read_response(ser, 0x20, 1.0)
        return f"{p.hex(' ')}" + (f" ({struct.unpack_from('<H', p)[0]} RPM)" if len(p) >= 2 else "")
    except TimeoutError as e:
        return str(e)


def raw_capture(ser: serial.Serial, seconds: float) -> dict:
    data = bytearray()
    t0 = time.monotonic()
    for attempt in range(3):
        send_command(ser, CMD_SCAN)
        ser.reset_input_buffer()
        t0 = time.monotonic()
        while time.monotonic() - t0 < seconds:
            chunk = ser.read(2048)
            if chunk:
                data.extend(chunk)
        if len(data) >= 500:
            break
        time.sleep(0.2)
    send_command(ser, CMD_STOP)

    # Find a true 5-byte node boundary using official SDK checks across a run of
    # consecutive nodes:
    #   b0: (b0>>1) ^ b0 & 1 == 1  -> C field 01 or 10
    #   b1: check bit (LSB) == 1, angle_q6 <= 360*64
    #   distance_q2 <= 16384 (16.384 m max standard-mode range)
    raw = bytes(data)
    def node_ok(off: int) -> bool:
        if off + 5 > len(raw):
            return False
        b0, b1, b2, b3, b4 = raw[off : off + 5]
        if not (((b0 >> 1) ^ b0) & 1) or not (b1 & 1):
            return False
        angle = ((b1 >> 1) | (b2 << 7)) / 64.0
        dist = (b3 | (b4 << 8)) / 4.0
        return angle <= 360.0 and dist <= 16384.0

    start = None
    for i in range(min(8, len(raw) - 40)):
        if all(node_ok(i + k * 5) for k in range(8)):
            start = i
            break
    if start is None:
        return {"error": "no valid node stream found", "bytes": len(raw)}

    n_nodes = (len(raw) - start) // 5
    bad_c = bad_check = zero_dist = zero_quality = valid = 0
    sync_at_wrap = 0
    sync_times: list[float] = []
    wrap_times: list[float] = []
    angles: list[float] = []
    dists: list[float] = []
    quals: list[int] = []
    bins = [0] * 360
    prev_angle: float | None = None
    # Approximate per-node time from total capture window; good enough for RPM.
    dt_node = seconds / max(1, n_nodes)
    for k in range(n_nodes):
        off = start + k * 5
        b0, b1, b2, b3, b4 = raw[off : off + 5]
        if not (((b0 >> 1) ^ b0) & 1):
            bad_c += 1
        if not (b1 & 1):
            bad_check += 1
        c = b0 & 0x03
        quality = b0 >> 2
        angle = ((b1 >> 1) | (b2 << 7)) / 64.0
        dist = (b3 | (b4 << 8)) / 4.0
        t = t0 + (start + k * 5) / max(1, len(raw)) * seconds
        wrapped = prev_angle is not None and angle < prev_angle - 180.0
        if c == 1:
            sync_times.append(t)
            if wrapped:
                sync_at_wrap += 1
        if wrapped:
            wrap_times.append(t)
        prev_angle = angle
        angles.append(angle)
        if dist == 0.0:
            zero_dist += 1
            continue
        if quality == 0:
            zero_quality += 1
            continue
        valid += 1
        dists.append(dist / 1000.0)
        quals.append(quality)
        bins[int(angle) % 360] += 1

    rates = []
    for a, b in zip(sync_times, sync_times[1:]):
        if 0.05 < (b - a) < 1.0:
            rates.append(b - a)
    periods = statistics.median(rates) if rates else None
    sorted_d = sorted(dists)
    def pct(p: float) -> float:
        return sorted_d[min(len(sorted_d) - 1, int(len(sorted_d) * p))] if sorted_d else 0.0

    zero_bins = [i for i, c in enumerate(bins) if c == 0]
    low_bins = [i for i, c in enumerate(bins) if c <= 1]
    # Find contiguous empty angular gaps
    gaps = []
    if zero_bins:
        run_start = prev = zero_bins[0]
        for b in zero_bins[1:] + [360]:
            if b != prev + 1:
                gaps.append((run_start, prev))
                run_start = b
            prev = b

    return {
        "bytes_received": len(raw),
        "skipped_prefix_bytes": start,
        "nodes": n_nodes,
        "bad_c_field": bad_c,
        "bad_checkbit": bad_check,
        "zero_distance_nodes": zero_dist,
        "zero_quality_nodes": zero_quality,
        "valid_points": valid,
        "valid_rate_pct": round(100.0 * valid / max(1, n_nodes), 2),
        "sample_rate_hz": round(n_nodes / seconds, 1),
        "rotation_period_s": round(periods, 4) if periods else None,
        "rotation_hz": round(1.0 / periods, 2) if periods else None,
        "rpm": round(60.0 / periods, 1) if periods else None,
        "sync_markers": len(sync_times),
        "angle_wraps": len(wrap_times),
        "sync_vs_wrap_delta": len(sync_times) - len(wrap_times),
        "sync_coincident_with_wrap": sync_at_wrap,
        "angle_min_deg": round(min(angles), 2) if angles else None,
        "angle_max_deg": round(max(angles), 2) if angles else None,
        "distance_min_m": round(min(dists), 3) if dists else None,
        "distance_p01_m": round(pct(0.01), 3),
        "distance_p50_m": round(pct(0.50), 3),
        "distance_p95_m": round(pct(0.95), 3),
        "distance_max_m": round(max(dists), 3) if dists else None,
        "over_12m": sum(1 for d in dists if d > 12.0),
        "quality_min": min(quals) if quals else None,
        "quality_p50": int(statistics.median(quals)) if quals else None,
        "quality_max": max(quals) if quals else None,
        "empty_1deg_bins": len(zero_bins),
        "sparse_1deg_bins": len(low_bins),
        "empty_gaps_deg": gaps[:12],
        "bin_counts_sample": [bins[i] for i in range(0, 360, 30)],
    }


def driver_check(port: str, seconds: float = 3.0) -> dict:
    lidar = RPLidarC1(port)
    lidar.start()
    t0 = time.monotonic()
    scans = []
    while time.monotonic() - t0 < seconds:
        s = lidar.get_scan(timeout_s=1.0)
        if s.readings and (not scans or s.timestamp != scans[-1].timestamp):
            scans.append(s)
    lidar.stop()
    return {
        "revolutions": len(scans),
        "points_per_rev": [len(s) for s in scans],
        "min_distance_m": round(min((d for s in scans for _, d, _ in s), default=0), 3),
        "max_distance_m": round(max((d for s in scans for _, d, _ in s), default=0), 3),
        "first_angles_deg": [round(math.degrees(s.readings[0][0]), 2) if s.readings else None for s in scans],
    }


def pmic_read() -> str:
    try:
        return subprocess.check_output(["vcgencmd", "pmic_read_adc"], text=True, timeout=3).strip()
    except Exception as e:
        return f"unavailable: {e}"


def parse_pmic(text: str) -> dict:
    out = {}
    for line in text.splitlines():
        if "=" not in line:
            continue
        name = line.split()[0]
        val = line.split("=", 1)[1].strip().rstrip("AV")
        try:
            out[name] = float(val)
        except ValueError:
            pass
    return out


def power_sample(label: str) -> dict:
    p = parse_pmic(pmic_read())
    rails = ["3V7_WL_SW_A", "3V3_SYS_A", "1V8_SYS_A", "1V1_SYS_A", "0V8_SW_A",
             "VDD_CORE_A", "DDR_VDD2_A", "DDR_VDDQ_A", "3V3_DAC_A", "3V3_ADC_A",
             "0V8_AON_A", "HDMI_A"]
    soc_w = sum(p.get(r, 0.0) * p.get(r.replace("_A", "_V"), 0.0) for r in rails)
    core_w = p.get("VDD_CORE_A", 0.0) * p.get("VDD_CORE_V", 0.0)
    adc = {}
    for ch in range(1, 5):
        try:
            with open(f"/sys/class/hwmon/hwmon1/in{ch}_input") as f:
                adc[f"in{ch}"] = int(f.read().strip())
        except OSError:
            pass
    try:
        temp = float(subprocess.check_output(["vcgencmd", "measure_temp"], text=True).strip().split("=")[1].split("'")[0])
    except Exception:
        temp = None
    try:
        fan = int(open("/sys/class/hwmon/hwmon2/fan1_input").read().strip())
    except OSError:
        fan = None
    return {"phase": label, "soc_rails_w": round(soc_w, 3), "core_w": round(core_w, 3),
            "ext5v_v": p.get("EXT5V_V"), "rp1_adc_mv": adc,
            "cpu_temp_c": temp, "fan_rpm": fan,
            "load": open("/proc/loadavg").read().split()[:3]}


def main() -> None:
    ap = argparse.ArgumentParser(description="Calibrate/diagnose RPLidar C1")
    ap.add_argument("--port", default=None)
    ap.add_argument("--seconds", type=float, default=8.0)
    ap.add_argument("--offset", type=float, default=0.0, help="angle offset (deg) for driver test")
    args = ap.parse_args()
    port = args.port or find_lidar_port() or DEFAULT_PORT
    print(f"=== RPLidar C1 calibration on {port} @ {C1_BAUD} baud ===")

    with serial.Serial(port, C1_BAUD, timeout=0.2) as ser:
        send_command(ser, CMD_STOP)
        time.sleep(0.3)
        info = query_info(ser)
        print("--- Device info / health / scan modes ---")
        for k, v in info.items():
            print(f"  {k}: {v}")

        print(f"--- Raw node capture ({args.seconds:.1f} s) ---")
        raw_stats = raw_capture(ser, args.seconds)
        for k, v in raw_stats.items():
            print(f"  {k}: {v}")

        print("--- Power: motor STOPPED (3 samples) ---")
        send_command(ser, CMD_STOP)
        time.sleep(1.0)
        for _ in range(3):
            print(" ", power_sample("lidar_stopped"))
            time.sleep(0.5)
        print(f"--- Power: scanning ({args.seconds:.1f} s, 3 samples) ---")
        send_command(ser, CMD_SCAN)
        for i in range(3):
            print(" ", power_sample("lidar_scanning"))
            if i < 2:
                time.sleep(max(0.2, (args.seconds - 0.5) / 2))
        send_command(ser, CMD_STOP)

    print("--- Driver (lidar_c1.RPLidarC1) cross-check ---")
    print(" ", driver_check(port, 3.0))
    with serial.Serial(port, C1_BAUD, timeout=0.2) as ser:
        print("--- GET_MOTOR_SPEED (0xA0) ---")
        print(" ", query_motor_speed(ser))


if __name__ == "__main__":
    main()
