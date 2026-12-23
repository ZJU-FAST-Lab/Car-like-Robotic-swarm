#!/usr/bin/env python3
"""Independent check of recorded trials: python3 evaluate.py <trial.npz> [...]

Uses only the recorded poses and the obstacle points of the map, no code of the planner. A car is its full
rectangle, 4.80 m x 2.10 m, with the centre 1.3864 m in front of the rear axle (values of swarm.launch).
"""
import glob
import os
import sys

import numpy as np

LENGTH, WIDTH, D_CR = 4.80, 2.10, 1.3864
MAX_ACC, MAX_CUR = 3.0, 0.3
ARRIVED_DIST, ARRIVED_SPEED = 1.0, 0.3
DT = 0.02


def corners(x, y, yaw):
    """(T, 4, 2) corners of the car, counter-clockwise."""
    cx, cy = x + D_CR * np.cos(yaw), y + D_CR * np.sin(yaw)
    dx = np.array([1, -1, -1, 1]) * LENGTH / 2
    dy = np.array([1, 1, -1, -1]) * WIDTH / 2
    c, s = np.cos(yaw)[:, None], np.sin(yaw)[:, None]
    return np.stack([cx[:, None] + c * dx - s * dy, cy[:, None] + s * dx + c * dy], axis=2)


def point_segment(p, a, b):
    d = b - a
    u = np.clip(((p - a) * d).sum(-1) / (d * d).sum(-1), 0, 1)
    return np.linalg.norm(p - a - u[..., None] * d, axis=-1)


def rectangle_distance(A, B):
    """Distance of two rectangles over time; negative (penetration depth) when they overlap."""
    gaps = []
    for P, Q in ((A, B), (B, A)):
        for k in (0, 1):
            e = P[:, k + 1] - P[:, k]
            normal = np.stack([-e[:, 1], e[:, 0]], 1) / np.linalg.norm(e, axis=1)[:, None]
            p, q = np.einsum("tij,tj->ti", P, normal), np.einsum("tij,tj->ti", Q, normal)
            gaps.append(np.maximum(q.min(1) - p.max(1), p.min(1) - q.max(1)))
    gap = np.max(gaps, axis=0)
    out = gap.copy()
    apart = gap > 0
    if apart.any():
        A, B = A[apart], B[apart]
        out[apart] = np.min([point_segment(P[:, i], Q[:, j], Q[:, (j + 1) % 4])
                             for P, Q in ((A, B), (B, A)) for i in range(4) for j in range(4)], axis=0)
    return out


def obstacle_distance(x, y, yaw, pts):
    """Distance from the car rectangle to the nearest obstacle point over time; negative inside."""
    out = np.full(len(x), np.inf)
    cx, cy = x + D_CR * np.cos(yaw), y + D_CR * np.sin(yaw)
    for k in range(len(x)):
        d = pts - (cx[k], cy[k])
        d = d[np.abs(d).max(1) < 8.0]
        if not len(d):
            continue
        c, s = np.cos(yaw[k]), np.sin(yaw[k])
        q = np.abs(np.stack([c * d[:, 0] + s * d[:, 1], -s * d[:, 0] + c * d[:, 1]], 1)) - (LENGTH / 2, WIDTH / 2)
        out[k] = (np.linalg.norm(np.maximum(q, 0), axis=1) + np.minimum(q.max(1), 0)).min()
    return out


def evaluate(path):
    d = np.load(path)
    n, t0 = int(d["n"]), float(d["t0"])
    odom = []
    for i in range(n):
        o = d["odom_%d" % i]
        o = o[np.argsort(o[:, 0], kind="stable")]
        odom.append(o[np.r_[True, np.diff(o[:, 0]) > 1e-6]])
    t = np.arange(t0, min(o[-1, 0] for o in odom), DT)
    r = {"name": os.path.basename(path)[:-4], "n": n, "max_gap": max(np.diff(o[o[:, 0] >= t0, 0]).max() for o in odom)}
    shapes, obs, arrive, length, acc, cur, lat, jump = [], [], [], [], [], [], [], []
    for o, goal in zip(odom, d["goals"]):
        x, y, v = (np.interp(t, o[:, 0], o[:, k]) for k in (1, 2, 4))
        yaw = np.interp(t, o[:, 0], np.unwrap(o[:, 3]))
        shapes.append(corners(x, y, yaw))
        obs.append(obstacle_distance(x, y, yaw, d["obstacles"]).min())
        there = (np.hypot(x - goal[0], y - goal[1]) < ARRIVED_DIST) & (np.abs(v) < ARRIVED_SPEED)
        arrive.append(t[np.argmax(there)] - t0 if there[-1] else np.nan)
        step = np.hypot(np.diff(x), np.diff(y))
        length.append(step.sum())
        jump.append((step - np.maximum(np.abs(v[1:]), np.abs(v[:-1])) * DT).max())
        w = np.interp(t, o[:, 0], o[:, 5])
        moving = np.abs(v) > 0.5
        k5 = int(round(0.1 / DT))
        acc.append(np.abs(v[k5:] - v[:-k5]) / (k5 * DT))
        cur.append(np.abs(w[moving] / v[moving]))
        lat.append(np.abs(v * w))
    pairs = {(i, j): rectangle_distance(shapes[i], shapes[j]) for i in range(n) for j in range(i + 1, n)}
    pair = min(pairs, key=lambda k: pairs[k].min())
    r.update(car_dist=pairs[pair].min(), pair=pair, pair_t=t[pairs[pair].argmin()] - t0,
             obs_dist=min(obs), obs_car=int(np.argmin(obs)), arrived=int(np.isfinite(arrive).sum()),
             time=np.nanmax(arrive) if np.isfinite(arrive).any() else np.nan, length=np.mean(length),
             speed=max(np.abs(o[o[:, 0] >= t0, 4]).max() for o in odom), acc=max(a.max() for a in acc),
             acc99=np.percentile(np.concatenate(acc), 99), cur=max(c.max() for c in cur),
             cur99=np.percentile(np.concatenate(cur), 99), lat=max(k.max() for k in lat), jump=max(jump),
             times=d["times"], over_budget=int(d["over_budget"]), died=int(d["died"]), vmax=float(d["vmax"]),
             rtf=(t[-1] - t0) / float(d["wall"]))
    r["free"] = r["car_dist"] > 0 and r["obs_dist"] > 0
    r["ok"] = bool(r["free"] and r["arrived"] == n)
    return r


def main():
    files = [f for a in sys.argv[1:] for f in sorted(glob.glob(a))]
    rs = [evaluate(f) for f in files]
    print("%-24s %5s %8s %8s %7s %7s %7s %6s %6s %6s %6s %6s %6s %5s %5s" % (
        "trial", "free", "car-car", "car-obs", "arrived", "time_s", "len_m", "vmax", "acc", "acc99", "cur", "cur99",
        "jump", "over", "rtf"))
    for r in rs:
        print("%-24s %5s %8.3f %8.3f %5d/%d %7.2f %7.1f %6.2f %6.2f %6.2f %6.3f %6.3f %6.3f %5d %5.2f%s" % (
            r["name"], "yes" if r["free"] else "NO", r["car_dist"], r["obs_dist"], r["arrived"], r["n"], r["time"],
            r["length"], r["speed"], r["acc"], r["acc99"], r["cur"], r["cur99"], r["jump"], r["over_budget"], r["rtf"],
            "  NODE DIED" if r["died"] else ""))
        if r["car_dist"] <= 0:
            print("    cars %d and %d overlap, deepest at t = %.2f s" % (r["pair"] + (r["pair_t"],)))
        if r["obs_dist"] <= 0:
            print("    car %d touches an obstacle" % r["obs_car"])
    groups = {}
    for r in rs:
        groups.setdefault(r["name"].rsplit("_t", 1)[0], []).append(r)
    for g, v in groups.items():
        T = np.concatenate([r["times"] for r in v])
        total = T[:, 1:].sum(1)
        T, total = T[np.isfinite(total)], total[np.isfinite(total)]
        print("[group] %-20s collision-free %d/%d, collision-free and all arrived %d/%d" % (
            g, sum(r["free"] for r in v), len(v), sum(r["ok"] for r in v), len(v)))
        for label, x in (("path search", T[:, 1]), ("speed search", T[:, 2]), ("optimization", T[:, 3]), ("total", total)):
            print("[group]     %-13s max %8.3f  average %7.3f  min %7.3f ms  (%d plannings)" % (
                label, x.max(), x.mean(), x.min(), len(x)))
    return rs


if __name__ == "__main__":
    main()
