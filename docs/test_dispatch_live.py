import rospy
import time
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path
from std_msgs.msg import String

rospy.init_node("test_dispatch_client", anonymous=True)

path_received = []
def on_path(msg):
    print(f"[PATH RECEIVED] {len(msg.poses)} waypoints!")
    path_received.append(msg)

leg_results = []
def on_leg_result(msg):
    print(f"[LEG RESULT] {msg.data}")
    leg_results.append(msg.data)

rospy.Subscriber("/planned_path", Path, on_path)
rospy.Subscriber("/nav/leg_result", String, on_leg_result)

pub = rospy.Publisher("/move_base_simple/goal", PoseStamped, queue_size=1)
time.sleep(1.0)

# Goal to R01 (3.50, 2.20)
goal = PoseStamped()
goal.header.frame_id = "map"
goal.header.stamp = rospy.Time.now()
goal.pose.position.x = 3.50
goal.pose.position.y = 2.20
goal.pose.orientation.w = 1.0

print(f"Publishing goal to ({goal.pose.position.x}, {goal.pose.position.y})...")
pub.publish(goal)

# Wait 4 seconds to observe path and leg results
start = time.time()
while time.time() - start < 4.0 and not rospy.is_shutdown():
    time.sleep(0.1)

print(f"Done. Paths received: {len(path_received)}, Results: {leg_results}")
