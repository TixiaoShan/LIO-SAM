#!/usr/bin/env python
"""Score LIO-SAM runs.

    evaluate.py run <run dir> <bag> <settings yaml> <ground truth or ""> <end reference>
    evaluate.py summary <run dir> [<run dir> ...]

RMSE: keyframes of the final path against the GPS of the bag (or a ground truth file with ECEF positions),
interpolated at the keyframe times, after a rigid 2D alignment and without z, as in Table III of the paper.
End-to-end error: estimated pose of the last scans in the frame of the first scan, against a reference from scan
registration (campus_small_ends.txt), because the bag stops about 8 m away from its start.
"""
from __future__ import print_function

import json
import os
import re
import sys

import numpy as np

LIMITS = {  # campus_small: RMSE [m], end-to-end [m]; from Tables II and III, see the replication log
    "odom": (None, 3.7), "gps": (1.64, 2.7), "sam": (1.44, 0.30)}
MIN_MAPPED, MAX_MS, INTERVAL = 0.95, 100.0, 0.15


def rotation(quat):
    x, y, z, w = np.asarray(quat, float) / np.linalg.norm(quat)
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def pose(row):
    out = np.eye(4)
    out[:3, :3], out[:3, 3] = rotation(row[4:8]), row[1:4]
    return out


def ecef(lat, lon, alt):
    n = 6378137.0 / np.sqrt(1 - 6.69437999014e-3 * np.sin(lat) ** 2)
    return np.array([(n + alt) * np.cos(lat) * np.cos(lon), (n + alt) * np.cos(lat) * np.sin(lon),
                     (n * (1 - 6.69437999014e-3) + alt) * np.sin(lat)]).T


def to_enu(points):
    """ECEF -> east, north, up at the first point (geodetic latitude by fixed-point iteration)."""
    x, y, z = points[0]
    lon, lat = np.arctan2(y, x), np.arctan2(z, np.hypot(x, y))
    for _ in range(10):
        n = 6378137.0 / np.sqrt(1 - 6.69437999014e-3 * np.sin(lat) ** 2)
        lat = np.arctan2(z + 6.69437999014e-3 * n * np.sin(lat), np.hypot(x, y))
    rot = np.array([[-np.sin(lon), np.cos(lon), 0],
                    [-np.sin(lat) * np.cos(lon), -np.sin(lat) * np.sin(lon), np.cos(lat)],
                    [np.cos(lat) * np.cos(lon), np.cos(lat) * np.sin(lon), np.sin(lat)]])
    return (points - points[0]).dot(rot.T)


def align(src, dst):
    """Rigid transform (no scale) that maps src on dst, any dimension."""
    a, b = src - src.mean(0), dst - dst.mean(0)
    u, _, vt = np.linalg.svd(a.T.dot(b))
    sign = np.eye(src.shape[1])
    sign[-1, -1] = np.sign(np.linalg.det(vt.T.dot(u.T)))
    rot = vt.T.dot(sign).dot(u.T)
    return a.dot(rot.T) + dst.mean(0)


def read_bag(path, settings):
    import rosbag
    match = re.search(r'pointCloudTopic:\s*"([^"]+)"', open(settings).read())
    topic = "/" + (match.group(1) if match else "points_raw")
    fixes, stamps = [], []
    with rosbag.Bag(path) as bag:
        length = bag.get_end_time() - bag.get_start_time()
        for _, msg, _ in bag.read_messages(topics=["/gps/fix"]):
            fixes.append((msg.header.stamp.to_sec(), np.radians(msg.latitude), np.radians(msg.longitude), msg.altitude))
        for _, raw, _ in bag.read_messages(topics=[topic], raw=True):
            secs, nsecs = np.frombuffer(raw[1][4:12], "<u4")
            stamps.append(secs + 1e-9 * nsecs)
    return length, np.array(fixes), np.array(stamps)


def selected(stamps):
    """Number of scans that mapOptmization.cpp maps when none is dropped (mappingProcessInterval)."""
    last, count = -1, 0
    for stamp in stamps:
        if stamp - last >= INTERVAL:
            last, count = stamp, count + 1
    return count


def pairs(name):
    return dict(line.split()[:2] for line in open(name) if line.strip())


def rmse(err):
    return float(np.sqrt((err ** 2).sum(1).mean()))


def evaluate(run, bag, settings, truth, ends):
    length, fixes, stamps = read_bag(bag, settings)
    info, counts = pairs(run + "/run.txt"), pairs(run + "/counts.txt")
    log = open(run + "/lio_sam.log").read()
    out = {"run": os.path.basename(run), "config": re.search(r"_(odom|gps|sam|loop)_r", run).group(1),
           "rate": float(info["rate"]), "campus": "campus_small" in bag,
           "achieved_rate": length / (float(info["end"]) - float(info["start"])),
           "load": [float(info["load_start"]), float(info["load_end"])],
           "restarts": log.count("restarting process"), "imu_resets": log.count("reset IMU-preintegration"),
           "scans": len(stamps), "deskewed": int(counts["deskewed"]), "selected": selected(stamps),
           "loops": int(counts["loops"]), "gps_odometry": int(counts["gps_odometry"])}
    try:
        before, after = pairs(run + "/cpu_start.txt"), pairs(run + "/cpu_end.txt")
        wall = 1e6 * (float(info["end"]) - float(info["start"]))
        out["cpus_used"] = (int(after["usage_usec"]) - int(before["usage_usec"])) / wall
        out["throttled_periods"] = (int(after["nr_throttled"]) - int(before["nr_throttled"])) / float(
            max(1, int(after["nr_periods"]) - int(before["nr_periods"])))
    except (IOError, KeyError, ValueError):
        pass
    scans = np.loadtxt(run + "/scans.txt", ndmin=2)
    keys = np.loadtxt(run + "/keyframes.tum", ndmin=2)
    out.update(mapped=len(scans), keyframes=len(keys))
    if len(keys) < 10:
        return out
    ms = scans[:, 8][np.isfinite(scans[:, 8])]
    out.update(mapping_ms=float(ms.mean()), mapping_ms_p95=float(np.percentile(ms, 95)),
               path_m=float(np.linalg.norm(np.diff(keys[:, 1:4], axis=0), axis=1).sum()))
    if truth:
        data = np.loadtxt(truth)
        ref_t, ref = data[:, 0], to_enu(data[:, 1:4])
    else:
        ref_t, ref = fixes[:, 0], to_enu(ecef(*fixes[:, 1:4].T))
    keep = (keys[:, 0] >= ref_t[0]) & (keys[:, 0] <= ref_t[-1])
    target = np.array([np.interp(keys[keep, 0], ref_t, ref[:, k]) for k in range(3)]).T
    est = keys[keep, 1:4]
    out["rmse_2d"] = rmse(align(est[:, :2], target[:, :2]) - target[:, :2])
    out["rmse_3d"] = rmse(align(est, target) - target)
    if out["campus"]:
        table = np.loadtxt(ends)
        table = table[table[:, 8] < 0.1]
        near = table[np.argmin(abs(table[:, 0] - keys[0, 0]))]
        origin = pose(keys[0]).dot(np.linalg.inv(pose(near)))   # pose of the first scan of the bag
        errors = []
        for row in keys[keys[:, 0] > stamps[-1] - 6]:
            j = np.argmin(abs(table[:, 0] - row[0]))
            if abs(table[j, 0] - row[0]) < 0.01:
                diff = np.linalg.inv(pose(table[j])).dot(np.linalg.inv(origin)).dot(pose(row))
                angle = np.degrees(np.arccos(np.clip((np.trace(diff[:3, :3]) - 1) / 2, -1, 1)))
                errors.append((np.linalg.norm(diff[:3, 3]), angle, row[0]))
        out["end_keyframes"] = len(errors)
        out["first_gap_s"] = float(abs(near[0] - keys[0, 0]))
        if errors:
            out["end_to_end_m"], out["end_to_end_deg"] = [float(v) for v in np.median(errors, 0)[:2]]
            out["end_to_end_last_m"] = float(errors[-1][0])
    return out


def judge(res):
    """Failed criteria of one run."""
    failed = []
    max_rmse, max_end = LIMITS.get(res["config"], (None, None))
    if res["restarts"] or res["imu_resets"] or res["mapped"] < MIN_MAPPED * res["selected"]:
        failed.append("C1")
    if max_rmse and not res.get("rmse_2d", 1e9) <= max_rmse:
        failed.append("C2")
    if max_end and not res.get("end_to_end_m", 1e9) <= max_end:
        failed.append("C3")
    if not res.get("mapping_ms", 1e9) <= MAX_MS:
        failed.append("C4")
    return failed


def show(res):
    get = res.get
    print("[demo] %-34s mapped %d/%d (bag: %d scans), restarts %d, IMU resets %d, loops %d, played at %.2fx" % (
        res["run"], res["mapped"], res["selected"], res["scans"], res["restarts"], res["imu_resets"], res["loops"],
        res["achieved_rate"]))
    print("[demo]   path %.0f m, RMSE 2D %.2f m (3D %.2f), end-to-end %.2f m / %.2f deg, mapping %.1f ms (95%%: %.1f), "
          "%.2f CPUs, load %.1f-%.1f" % (
              get("path_m", -1), get("rmse_2d", -1), get("rmse_3d", -1), get("end_to_end_m", -1),
              get("end_to_end_deg", -1), get("mapping_ms", -1), get("mapping_ms_p95", -1), get("cpus_used", -1),
              res["load"][0], res["load"][1]))


def summary(runs):
    results = [json.load(open(run + "/result.json")) for run in runs]
    print("[demo] == summary ==")
    ok, mean_end = True, {}
    for res in results:
        show(res)
    if not all(res["campus"] for res in results):
        print("[demo] no criterion for this bag")
        return
    for res in results:
        failed = judge(res)
        ok = ok and not failed
        print("[demo] %-34s %s" % (res["run"], "failed: " + ", ".join(failed) if failed else "C1-C4 ok"))
        mean_end.setdefault(res["config"], []).append(res.get("end_to_end_m", 1e9))
    if set(("odom", "gps", "sam")) <= set(mean_end):
        ends = dict((key, np.mean(val)) for key, val in mean_end.items())
        order = ends["sam"] < ends["gps"] and ends["sam"] < ends["odom"]
        ok = ok and order
        print("[demo] C5 mean end-to-end error: odom %.2f, gps %.2f, sam %.2f m: %s" % (
            ends["odom"], ends["gps"], ends["sam"], "ok" if order else "failed"))
    else:
        print("[demo] C5 not checked: it needs runs of odom, gps and sam")
    print("[demo] RESULT: %s" % ("PASS" if ok else "FAIL"))


def main():
    if sys.argv[1] == "run":
        result = evaluate(*sys.argv[2:7])
        with open(sys.argv[2] + "/result.json", "w") as out:
            json.dump(result, out, indent=1, sort_keys=True)
        show(result)
    else:
        summary(sys.argv[2:])


if __name__ == "__main__":
    main()
