#!/usr/bin/env python3
"""Runs one trial: starts the nodes, publishes the goal trigger, records every car, stops.

Writes <out>/<name>.npz (poses of all cars, obstacle points, planning times) and the nodes' logs.
"""
import argparse
import glob
import os
import re
import signal
import subprocess
import sys
import threading
import time

import numpy as np
import rospy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from sensor_msgs import point_cloud2
from sensor_msgs.msg import PointCloud2

import make_launch
import scenes

TIMEOUT = 90.0        # simulated seconds after the trigger
ARRIVED_DIST, ARRIVED_SPEED = 1.0, 0.3
FLOAT = r"([-+0-9.eE]+)"


def planning_times(logs):
    """One row per planning of a car: car, path search, speed search, optimization [ms]."""
    rows = []
    for name in logs:
        car = int(re.search(r"car_(\d+)_planner_node", name).group(1))
        path = speed = np.nan
        with open(name, errors="replace") as f:
            for line in f:
                m = re.search(r"^search time: " + FLOAT, line)
                if m:
                    path, speed = float(m.group(1)), np.nan
                m = re.search(r"^time serach time: " + FLOAT, line)
                if m:
                    speed = float(m.group(1))
                m = re.search(r"iter=\d+,time\(ms\)=\s*" + FLOAT, line)
                if m:
                    rows.append((car, path, speed, float(m.group(1).rstrip("."))))
    return np.array(rows).reshape(-1, 4)


class Recorder:
    def __init__(self, n):
        self.lock = threading.Lock()
        self.odom = [[] for _ in range(n)]
        self.clouds = [0] * n
        self.obstacles = None
        self.subs = [rospy.Subscriber("/map_generator/global_cloud", PointCloud2, self.on_map, queue_size=1)]
        for i in range(n):
            self.subs.append(rospy.Subscriber("/car_%d/odometry" % i, Odometry, self.on_odom, i, queue_size=1000))
            self.subs.append(rospy.Subscriber("/car_%d_laser_simulator/car_%d_local_pointcloud" % (i, i),
                                              PointCloud2, self.on_cloud, i, queue_size=1))

    def on_map(self, msg):
        if self.obstacles is None:
            pts = np.array(list(point_cloud2.read_points(msg, field_names=("x", "y"))))
            self.obstacles = np.unique(np.round(pts, 2), axis=0)

    def on_cloud(self, _msg, i):
        self.clouds[i] += 1

    def on_odom(self, m, i):
        p, q, v = m.pose.pose.position, m.pose.pose.orientation, m.twist.twist
        row = (m.header.stamp.to_sec(), p.x, p.y, 2 * np.arctan2(q.z, q.w), v.linear.x, v.angular.z)
        with self.lock:
            self.odom[i].append(row)

    def last(self):
        with self.lock:
            return [o[-1] if o else None for o in self.odom]


def wait(condition, seconds, what):
    end = time.monotonic() + seconds
    while not condition():
        if time.monotonic() > end:
            raise RuntimeError("timeout: " + what)
        time.sleep(0.2)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("scene", choices=["released", "case1", "case2", "case3", "case3r"])
    ap.add_argument("planner", choices=["full", "no_tg", "no_sp", "none", "tg6"])
    ap.add_argument("vmax", type=float)
    ap.add_argument("trial", type=int)
    ap.add_argument("out")
    a = ap.parse_args()
    rtf = float(os.environ.get("RTF", "0.25"))
    name = "%s_%s_v%g_t%02d" % (a.scene, a.planner, a.vmax, a.trial)
    work = os.path.join(a.out, name)
    os.makedirs(work, exist_ok=True)
    starts, goals, _ = scenes.get(a.scene, a.trial)
    n = len(starts)
    launch = make_launch.write(work, a.scene, a.trial, starts, goals, a.planner, a.vmax, rtf)

    env = dict(os.environ, ROS_LOG_DIR=os.path.join(work, "ros"))
    here = os.path.dirname(os.path.abspath(__file__))
    console = open(os.path.join(work, "console.log"), "w")
    procs = [subprocess.Popen(["roslaunch", "--wait", launch], stdout=console, stderr=subprocess.STDOUT, env=env)]
    core = subprocess.Popen(["roscore"], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, env=env)
    try:
        time.sleep(4)
        rospy.init_node("trial_recorder", disable_rostime=True, disable_signals=True)
        wait(lambda: rospy.has_param("/scene/rtf"), 60, "launch file")
        procs.append(subprocess.Popen([sys.executable, os.path.join(here, "sim_clock.py")], env=env))
        rec = Recorder(n)
        trigger = rospy.Publisher("/move_base_simple/goal", PoseStamped, queue_size=1)
        wait(lambda: trigger.get_num_connections() == n, 90, "planners")
        wait(lambda: rec.obstacles is not None and min(rec.clouds) >= 20, 300, "map and lidar")
        t0 = max(o[0] for o in rec.last())
        trigger.publish(PoseStamped())       # the content is ignored: each planner has its goal as a parameter
        wall0, still = time.monotonic(), None

        while True:
            time.sleep(0.1)
            last = rec.last()
            t = max(o[0] for o in last)
            done = all(np.hypot(o[1] - g[0], o[2] - g[1]) < ARRIVED_DIST and abs(o[4]) < ARRIVED_SPEED
                       for o, g in zip(last, goals))
            still = (still or t) if done else None
            if (still and t - still > 1.0) or t - t0 > TIMEOUT:
                break
            if procs[0].poll() is not None:
                raise RuntimeError("roslaunch ended")
            if time.monotonic() - wall0 > 3 * TIMEOUT / rtf:
                raise RuntimeError("wall clock timeout")
        wall = time.monotonic() - wall0
        for s in rec.subs:
            s.unregister()
    finally:
        for p in procs[:1] + [core] + procs[1:]:
            if p.poll() is None:
                p.send_signal(signal.SIGINT)
        for p in procs + [core]:
            try:
                p.wait(20)
            except subprocess.TimeoutExpired:
                p.kill()
        console.close()

    times = planning_times(glob.glob(os.path.join(work, "ros", "**", "car_*_planner_node-*.log"), recursive=True))
    with open(os.path.join(work, "console.log"), errors="replace") as f:
        text = f.read()
    data = {"odom_%d" % i: np.array(o) for i, o in enumerate(rec.odom)}
    np.savez_compressed(os.path.join(a.out, name + ".npz"), n=n, t0=t0, starts=starts, goals=goals,
                        obstacles=rec.obstacles, vmax=a.vmax, times=times, rtf=rtf, wall=wall,
                        over_budget=text.count("Out of time budget"), died=text.count("has died"), **data)


if __name__ == "__main__":
    main()
