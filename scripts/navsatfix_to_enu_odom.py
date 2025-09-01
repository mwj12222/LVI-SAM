#!/usr/bin/env python3
import rospy, math
from sensor_msgs.msg import NavSatFix
from nav_msgs.msg import Odometry
from geographiclib.geodesic import Geodesic

pub = None
ref = None  # (lat, lon, h)

def latlon_to_enu(lat, lon, h, lat0, lon0, h0):
    g = Geodesic.WGS84.Inverse(lat0, lon0, lat, lon)
    az = math.radians(g['azi1'])  # from north, clockwise
    north = g['s12'] * math.cos(az)
    east  = g['s12'] * math.sin(az)
    up    = h - h0
    return east, north, up

def cb(msg):
    global ref
    if msg.status.status < 0:
        return
    if ref is None:
        ref = (msg.latitude, msg.longitude, msg.altitude)
        rospy.loginfo("ENU reference set: lat=%.8f lon=%.8f h=%.2f" % ref)
    ex, ny, uz = latlon_to_enu(msg.latitude, msg.longitude, msg.altitude, *ref)

    odom = Odometry()
    odom.header.stamp = msg.header.stamp
    odom.header.frame_id = "odom"
    odom.child_frame_id  = "gps"
    odom.pose.pose.position.x = ex
    odom.pose.pose.position.y = ny
    odom.pose.pose.position.z = uz

    # 用 NavSatFix 自带的 position_covariance 更好；若不可用给保守值
    cov = msg.position_covariance
    if cov[0] == 0.0 and cov[4] == 0.0:  # 驱动没填，给默认
        vxy, vz = 4.0, 8.0  # m^2
        cov = [vxy,0,0, 0,vxy,0, 0,0,vz]
    odom.pose.covariance = [
        cov[0],0,0, 0,0,0,
        0,cov[4],0, 0,0,0,
        0,0,cov[8],0,0,0,
        0,0,0,1e6,0,0,
        0,0,0,0,1e6,0,
        0,0,0,0,0,1e6
    ]
    pub.publish(odom)

if __name__ == "__main__":
    rospy.init_node("navsatfix_to_enu_odom")
    pub = rospy.Publisher("/gps/odom", Odometry, queue_size=10)
    rospy.Subscriber("/gps/fix", NavSatFix, cb, queue_size=50)
    rospy.spin()
