#!/usr/bin/env python3
"""Xem vị trí xe trên bản đồ, mỗi giây một dòng. Chỉ đọc. Ctrl+C để thoát."""
import collections, math, sys, time
import rospy
from geometry_msgs.msg import PoseWithCovarianceStamped
from lidar_localization.msg import LocalizationStatus

name = sys.argv[1] if len(sys.argv) > 1 else "/mapLocalization"
poses, last = collections.deque(maxlen=100), {}

def pose(m):
    p, q = m.pose.pose.position, m.pose.pose.orientation
    poses.append((time.time(), p.x, p.y, math.atan2(2*(q.w*q.z + q.x*q.y), 1 - 2*(q.y**2 + q.z**2))))

rospy.init_node("xem_vi_tri", anonymous=True)
rospy.Subscriber(name + "/pose", PoseWithCovarianceStamped, pose)
rospy.Subscriber(name + "/status", LocalizationStatus, lambda m: last.update(s=m, t=time.time()))
while not rospy.is_shutdown():
    time.sleep(1.0)
    if "s" not in last or time.time() - last["t"] > 2.0:
        print("chưa nhận được trạng thái: mapLocalization đã chạy chưa, LiDAR và IMU có dữ liệu chưa?", flush=True)
        continue
    s, now = last["s"], time.time()
    line = "%-12s" % s.state_name
    p = [x for x in poses if now - x[0] < 3.0]
    if s.usable and p:
        n = len(p); x, y = sum(a[1] for a in p)/n, sum(a[2] for a in p)/n
        yaw = math.degrees(math.atan2(sum(math.sin(a[3]) for a in p), sum(math.cos(a[3]) for a in p)))
        spread = max(math.hypot(a[1] - x, a[2] - y) for a in p)
        line += " x %8.3f  y %8.3f  hướng %7.2f°  khớp %3.0f%%  dao động 3 s: %.3f m" % (x, y, yaw, 100*s.inlier_ratio, spread)
    print(line + ("  | " + s.message if s.message else ""), flush=True)
