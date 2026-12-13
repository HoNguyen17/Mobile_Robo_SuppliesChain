import rospy
from geometry_msgs.msg import PoseStamped

def main():
    rospy.init_node('test_goal_sender', anonymous=True)
    pub = rospy.Publisher('/move_base_simple/goal', PoseStamped, queue_size=1)
    rospy.sleep(0.5)

    msg = PoseStamped()
    msg.header.frame_id = 'map'
    msg.header.stamp = rospy.Time.now()
    # Test B-0002 dock in open aisle (X=1.25, Y=2.20)
    msg.pose.position.x = 1.25
    msg.pose.position.y = 2.20
    msg.pose.orientation.z = 0.707
    msg.pose.orientation.w = 0.707

    pub.publish(msg)
    print("Published goal for B-0002 dock at (1.25, 2.20)")
    rospy.sleep(0.5)

if __name__ == '__main__':
    main()
