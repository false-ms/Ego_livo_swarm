#!/usr/bin/env python
import rospy
from nav_msgs.msg import Odometry
from geometry_msgs.msg import PoseStamped

def odom_cb(msg):
    # 创建 PoseStamped 消息
    pose_msg = PoseStamped()
    
    #对齐
    pose_msg.header.stamp = msg.header.stamp

    #强制修改 frame_id 为 "camera_init"
    pose_msg.header.frame_id = "camera_init"

    # 注意：MAVROS通常只需要 Pose，不需要 Twist
    pose_msg.pose = msg.pose.pose
    
    # 发布给 MAVROS
    pub.publish(pose_msg)

if __name__ == "__main__":
    rospy.init_node('odom_to_mavros_converter')
    
    # 订阅 FAST-LIVO2 的输出话题 (请确认实际话题名)
    rospy.Subscriber("/aft_mapped_to_init", Odometry, odom_cb)
    
    # 发布给 MAVROS 的视觉定位接口
    pub = rospy.Publisher("/mavros/vision_pose/pose", PoseStamped, queue_size=10)
    
    rospy.spin()