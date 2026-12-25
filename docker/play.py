#!/usr/bin/env python3
"""Play a bag into a running LiLoc, count the processed scans and call LiLoc's save services.

  play.py <bag> --rate R --out DIR [--init "x y yaw"] [--save-session] [--seconds S]

With --init the pose is published on /initialpose first (what RViz's "2D Pose Estimate" button does).
LiLoc uses a scan only if it is at least Mapping/timeInterval (0.2 s) after the last one, so the number of
scans it should process follows from the stamps; fewer odometry messages mean that scans were dropped.
--rate is the highest playback rate: after each scan that LiLoc should process, the player waits (at most
--wait seconds) for its odometry message, so that a busy computer slows the playback and drops no data.
--wait 0 plays like rosbag play.
Writes play.json and odometry.csv (stamp, x, y, z of every /liloc/mapping/odometry message) to --out.
"""
import argparse
import csv
import json
import math
import os
import sys
import time

import rosbag
import rospy
from geometry_msgs.msg import PoseWithCovarianceStamped
from liloc.srv import save_map, save_session
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu, PointCloud2


class ScanFilter:
    """Follows LiLoc's rule for the scans it processes: Mapping/timeInterval, two scans of delay."""

    def __init__(self, interval):
        self.interval, self.last, self.queue, self.expected = interval, -1.0, [], 0

    def add(self, stamp):
        """Add a published scan; return the stamp of the scan that LiLoc processes now, or None."""
        self.queue.append(stamp)
        if len(self.queue) <= 2:
            return None
        current = self.queue.pop(0)
        if current - self.last < self.interval:
            return None
        self.last = current
        self.expected += 1
        return current

    def dropped(self, last_processed):
        """LiLoc did not process the scan returned by add(): its filter still counts from the last one."""
        self.last = last_processed


def wait_until(condition, seconds):
    end = time.monotonic() + seconds
    while time.monotonic() < end and not rospy.is_shutdown():
        if condition():
            return True
        time.sleep(0.002)
    return False


def initial_pose(text):
    x, y, yaw = (float(v) for v in text.split())
    msg = PoseWithCovarianceStamped()
    msg.header.frame_id = 'map'
    msg.pose.pose.position.x, msg.pose.pose.position.y = x, y
    msg.pose.pose.orientation.z = math.sin(yaw / 2)
    msg.pose.pose.orientation.w = math.cos(yaw / 2)
    return msg


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('bag')
    ap.add_argument('--rate', type=float, required=True)
    ap.add_argument('--out', required=True)
    ap.add_argument('--wait', type=float, default=5.0)
    ap.add_argument('--init')
    ap.add_argument('--save-session', action='store_true')
    ap.add_argument('--seconds', type=float, default=1e9)
    args = ap.parse_args()

    rospy.init_node('liloc_player', disable_signals=True)
    cloud_topic = rospy.resolve_name(rospy.get_param('System/pointCloudTopic'))
    imu_topic = rospy.resolve_name(rospy.get_param('System/imuTopic'))
    interval = rospy.get_param('Mapping/timeInterval')
    pubs = {cloud_topic: rospy.Publisher(cloud_topic, PointCloud2, queue_size=50),
            imu_topic: rospy.Publisher(imu_topic, Imu, queue_size=2000)}
    pub_init = rospy.Publisher('/initialpose', PoseWithCovarianceStamped, queue_size=1)
    odom, wall = [], [time.monotonic()]

    def on_odom(msg):
        p = msg.pose.pose.position
        odom.append((msg.header.stamp.to_sec(), p.x, p.y, p.z))
        wall[0] = time.monotonic()

    stopped = []
    rospy.Subscriber('/liloc/mapping/odometry', Odometry, on_odom, queue_size=1000)
    rospy.wait_for_service('/liloc/save_map', timeout=900)  # advertised after the prior map is loaded
    ready = wait_until(lambda: pubs[cloud_topic].get_num_connections() >= 1
                       and pubs[imu_topic].get_num_connections() >= 2
                       and pub_init.get_num_connections() >= 1, 900)
    if not ready:
        sys.exit('[play] LiLoc did not subscribe to the bag topics')
    if args.init:
        pub_init.publish(initial_pose(args.init))
        time.sleep(1.0)

    scans, waits, timeouts = ScanFilter(interval), [], 0
    played, start, first = 0, time.monotonic(), None
    wall_start = start
    with rosbag.Bag(args.bag) as bag:
        for topic, msg, stamp in bag.read_messages(topics=list(pubs)):
            t = stamp.to_sec()
            first = t if first is None else first
            if rospy.is_shutdown() or t - first > args.seconds:
                break
            delay = start + (t - first) / args.rate - time.monotonic()
            if delay > 0:
                time.sleep(delay)
            elif args.wait:
                start -= delay  # no catching up: the playback is never faster than --rate
            pubs[topic].publish(msg)
            if topic == cloud_topic and pubs[topic].get_num_connections() == 0:
                stopped.append(round(t - first, 1))
                break
            if topic == cloud_topic:
                played += 1
                current = scans.add(msg.header.stamp.to_sec())
                if current is not None and args.wait:
                    begin = time.monotonic()
                    if not wait_until(lambda: odom and odom[-1][0] >= current - 1e-4, args.wait):
                        timeouts += 1
                        scans.dropped(odom[-1][0] if odom else -1.0)
                    waits.append(time.monotonic() - begin)
    wall[0] = time.monotonic()
    wait_until(lambda: time.monotonic() - wall[0] > 5.0, 120)

    save_ok = session_ok = None
    if odom and not stopped:
        save_ok = rospy.ServiceProxy('/liloc/save_map', save_map)(0.2, 1, 1).success
        if args.save_session:
            session_ok = rospy.ServiceProxy('/liloc/save_session', save_session)(0.2).success
    info = {'bag': os.path.basename(args.bag), 'rate': args.rate, 'scans_played': played,
            'scans_expected': scans.expected, 'scans_processed': len(odom),
            'processed_fraction': len(odom) / max(scans.expected, 1), 'wait_timeouts': timeouts,
            'max_wait_s': round(max(waits, default=0.0), 3),
            'wall_s': round(time.monotonic() - wall_start, 1), 'save_map': save_ok, 'save_session': session_ok,
            'node_died_at_s': stopped[0] if stopped else None}
    with open(os.path.join(args.out, 'play.json'), 'w') as handle:
        json.dump(info, handle, indent=1)
    with open(os.path.join(args.out, 'odometry.csv'), 'w', newline='') as handle:
        csv.writer(handle).writerows(odom)
    print('[play]', json.dumps(info))
    if not save_ok:
        sys.exit('[play] LiLoc stopped or processed no scan: nothing was saved')


if __name__ == '__main__':
    main()
