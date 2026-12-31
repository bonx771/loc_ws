#!/usr/bin/env python3
"""extract_light.py <out.npz> <bag>...: IMU, wheels and EKF of a drive, without the clouds."""
import sys
import numpy as np
import rosbag

NAV = "/outdoor_waypoint_nav/"
imu, wheel, ekf = [], [], []
for name in sys.argv[2:]:
    with rosbag.Bag(name) as bag:
        for topic, m, t in bag.read_messages(topics=["/imu/data_new", "/warthog_velocity_controller/odom", NAV + "odometry/filtered"]):
            t = t.to_sec()
            if topic == "/imu/data_new":
                o, w, a = m.orientation, m.angular_velocity, m.linear_acceleration
                imu.append([m.header.stamp.to_sec(), t, o.x, o.y, o.z, o.w, w.x, w.y, w.z, a.x, a.y, a.z])
            else:
                p, q, v = m.pose.pose.position, m.pose.pose.orientation, m.twist.twist
                (ekf if topic.endswith("filtered") else wheel).append([m.header.stamp.to_sec(), t, p.x, p.y, q.x, q.y, q.z, q.w, v.linear.x, v.linear.y, v.angular.z])
np.savez(sys.argv[1], imu=imu, wheel=wheel, ekf=ekf)
