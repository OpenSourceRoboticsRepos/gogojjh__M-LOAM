#!/usr/bin/env python
# [replication] save a nav_msgs/Odometry topic as a TUM trajectory file on shutdown.
# usage: record_odom.py <topic> <out.txt>
import sys, rospy
from nav_msgs.msg import Odometry
rows = []
def cb(m):
    p, q = m.pose.pose.position, m.pose.pose.orientation
    rows.append('%.9f %.8f %.8f %.8f %.8f %.8f %.8f %.8f' % (m.header.stamp.to_sec(), p.x, p.y, p.z, q.x, q.y, q.z, q.w))
def save():
    with open(sys.argv[2], 'w') as f:
        f.write('\n'.join(rows) + '\n')
rospy.init_node('record_odom', anonymous=True)
rospy.Subscriber(sys.argv[1], Odometry, cb, queue_size=1000)
rospy.on_shutdown(save)
rospy.spin()
