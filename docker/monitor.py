#!/usr/bin/env python3
"""Headless trial monitor for the EGO-Planner simulation (replication helper).

Waits for the simulator (odometry + global map cloud), sends a goal on /move_base_simple/goal
(the RViz "2D Nav Goal" of the README), then records the flight until the drone stops near the goal
or the timeout expires.  Prints one "[trial]" line with: reached, flight time, path length,
jerk-squared integral (energy, from the commanded acceleration), maximum speed, minimum clearance
of the flown path to the ground-truth obstacle cloud, and the per-replan planning times parsed from
the planner's "total time:" lines in the launch log.
"""
import re
import sys

import numpy as np
import rospy
from nav_msgs.msg import Odometry
from geometry_msgs.msg import PoseStamped
from quadrotor_msgs.msg import PositionCommand
from scipy.spatial import cKDTree
from sensor_msgs import point_cloud2
from sensor_msgs.msg import PointCloud2


class Monitor:
    def __init__(self):
        self.label = rospy.get_param("~label", "trial")
        self.launch_log = rospy.get_param("~launch_log", "")
        self.timeout = float(rospy.get_param("~timeout", 120.0))
        self.goal = np.array([float(rospy.get_param("~goal_x", 18.0)),
                              float(rospy.get_param("~goal_y", 0.0)), 1.0])
        self.goal_tol = float(rospy.get_param("~goal_tol", 0.5))
        self.collision_dist = float(rospy.get_param("~collision_dist", 0.1))
        self.traj_csv = rospy.get_param("~traj_csv", "")
        self.odom = []      # (t, x, y, z, speed)
        self.acc = []       # (t, ax, ay, az) commanded
        self.cloud = None
        self.recording = False
        rospy.Subscriber("/visual_slam/odom", Odometry, self.odom_cb, queue_size=100)
        rospy.Subscriber("/planning/pos_cmd", PositionCommand, self.cmd_cb, queue_size=100)
        rospy.Subscriber("/map_generator/global_cloud", PointCloud2, self.cloud_cb, queue_size=1)
        self.goal_pub = rospy.Publisher("/move_base_simple/goal", PoseStamped, queue_size=1, latch=True)

    def odom_cb(self, msg):
        p, v = msg.pose.pose.position, msg.twist.twist.linear
        self.last = (msg.header.stamp.to_sec(), p.x, p.y, p.z, float(np.linalg.norm([v.x, v.y, v.z])))
        if self.recording:
            self.odom.append(self.last)

    def cmd_cb(self, msg):
        if self.recording:
            a = msg.acceleration
            self.acc.append((msg.header.stamp.to_sec(), a.x, a.y, a.z))

    def cloud_cb(self, msg):
        if self.cloud is None:
            pts = np.array(list(point_cloud2.read_points(msg, field_names=("x", "y", "z"), skip_nans=True)))
            if len(pts):
                self.cloud = pts

    def free_goal(self, tree):
        """Return the goal, moved along +/-y in 0.5 m steps if it lies within 0.6 m of an obstacle."""
        for k in range(0, 21):
            for s in (1, -1):
                g = self.goal + np.array([0.0, s * 0.5 * k, 0.0])
                if tree.query(g)[0] > 0.6:
                    return g
        return self.goal

    def planning_times(self):
        if not self.launch_log:
            return []
        with open(self.launch_log, errors="replace") as f:
            txt = f.read()
        return [float(m) * 1e3 for m in re.findall(r"total time:\x1b\[42m([0-9.eE+-]+)", txt)]

    def run(self):
        t0 = rospy.Time.now()
        while not rospy.is_shutdown() and (self.cloud is None or not hasattr(self, "last")):
            if (rospy.Time.now() - t0).to_sec() > 60:
                print("[trial] %s ERROR: no odometry or map cloud after 60 s" % self.label)
                return 1
            rospy.sleep(0.2)
        rospy.sleep(3.0)  # let the planner nodes finish initialising
        tree = cKDTree(self.cloud)
        goal = self.free_goal(tree)
        start = np.array(self.last[1:4])
        n_plan0 = len(self.planning_times())
        msg = PoseStamped()
        msg.header.frame_id = "world"
        msg.header.stamp = rospy.Time.now()
        msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = goal
        msg.pose.orientation.w = 1.0
        self.recording = True
        self.goal_pub.publish(msg)
        t_goal = rospy.Time.now().to_sec()
        print("[demo] %s: map %d points, start (%.1f, %.1f), goal sent (%.1f, %.1f, %.1f)"
              % (self.label, len(self.cloud), start[0], start[1], goal[0], goal[1], goal[2]))
        sys.stdout.flush()
        reached = False
        t_moved = None
        while not rospy.is_shutdown():
            rospy.sleep(0.1)
            now = rospy.Time.now().to_sec()
            if now - t_goal > self.timeout:
                break
            if not self.odom:
                continue
            t, x, y, z, sp = self.odom[-1]
            if t_moved is None and sp > 0.1:
                t_moved = t
            if np.linalg.norm(np.array([x, y, z]) - goal) < self.goal_tol and sp < 0.1:
                reached = True
                break
        self.recording = False
        od = np.array(self.odom)
        if len(od) < 2:
            print("[trial] %s ERROR: no odometry recorded" % self.label)
            return 1
        t_start = t_moved if t_moved is not None else od[0, 0]
        fl = od[od[:, 0] >= t_start]
        xyz = fl[:, 1:4]
        length = float(np.sum(np.linalg.norm(np.diff(xyz, axis=0), axis=1)))
        ftime = float(fl[-1, 0] - t_start)
        vmax = float(fl[:, 4].max())
        clear = float(tree.query(xyz)[0].min())
        energy = float("nan")
        ac = np.array(self.acc)
        if len(ac) > 3:
            ac = ac[ac[:, 0] >= t_start]
            dt = np.diff(ac[:, 0])
            ok = dt > 1e-4
            jerk = np.diff(ac[:, 1:4], axis=0)[ok] / dt[ok, None]
            energy = float(np.sum(np.sum(jerk ** 2, axis=1) * dt[ok]))
        tp = np.array(self.planning_times()[n_plan0:])
        if self.traj_csv:
            np.savetxt(self.traj_csv, od, delimiter=",", header="t,x,y,z,speed", comments="")
        collided = clear < self.collision_dist
        ok_trial = reached and not collided
        tp_txt = ("n=%d mean=%.3f median=%.3f max=%.3f ms" % (len(tp), tp.mean(), np.median(tp), tp.max())
                  if len(tp) else "n=0")
        print("[trial] %s %s reached=%s time=%.2f s length=%.2f m energy=%.1f vmax=%.2f m/s "
              "min_clearance=%.2f m collision=%s plan_time: %s"
              % (self.label, "PASS" if ok_trial else "FAIL", reached, ftime, length, energy, vmax, clear,
                 collided, tp_txt))
        sys.stdout.flush()
        return 0 if ok_trial else 1


if __name__ == "__main__":
    rospy.init_node("ego_demo_monitor", disable_signals=True)
    sys.exit(Monitor().run())
