import rospy
from geometry_msgs.msg import PoseStamped, Point
from nav_msgs.msg import Odometry
import math
from pyquaternion import Quaternion
import tf

local_odom = Odometry()
local_odom.header.frame_id = 'world'
quaternion = tf.transformations.quaternion_from_euler(0, -math.pi/2, math.pi/2)
q = Quaternion([quaternion[3],quaternion[0],quaternion[1],quaternion[2]])
# broadcaster = tf.TransformBroadcaster()
def vins_callback(data):
    local_odom.pose.pose.position.x = data.pose.pose.position.x
    local_odom.pose.pose.position.y = data.pose.pose.position.y
    local_odom.pose.pose.position.z = data.pose.pose.position.z
    q_= Quaternion([data.pose.pose.orientation.w,data.pose.pose.orientation.x,data.pose.pose.orientation.y,data.pose.pose.orientation.z])
    q_ = q_*q
    local_odom.pose.pose.orientation.w = q_[0]
    local_odom.pose.pose.orientation.x = q_[1]
    local_odom.pose.pose.orientation.y = q_[2]
    local_odom.pose.pose.orientation.z = q_[3]

    # broadcaster.sendTransform((data.pose.pose.position.x, data.pose.pose.position.y, data.pose.pose.position.z),
    #                            (q_[1], q_[2], q_[3], q_[0]),
    #                            rospy.Time.now(), "my_link", "world")
    
    print("ela_odom received")
    local_odom.header.stamp = data.header.stamp
    position_pub.publish(local_odom) 
    
rospy.init_node('vins_2_ela_odom')
rospy.Subscriber("/vins_estimator/camera_pose", Odometry, vins_callback,queue_size=1)
position_pub = rospy.Publisher("/ela_odom", Odometry, queue_size=1)
rate = rospy.Rate(30) 
rospy.spin()
# while not rospy.is_shutdown():
#     if (local_odom.pose.pose.position == Point()):
#         continue
#     else:
#         print("ela_odom received")
#         local_odom.header.stamp = rospy.Time.now()
#         position_pub.publish(local_odom) 
#     try:
#         rate.sleep()
#     except:
#         continue
  
