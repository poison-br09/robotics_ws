import math
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, TransformStamped
from nav_msgs.msg import Odometry
from tf2_ros import TransformBroadcaster

class SimulatorNode(Node):
    def __init__(self):
        super().__init__('simulator_node')
        
        # State
        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0
        
        self.v = 0.0
        self.w = 0.0
        
        # Subscriber
        self.cmd_sub = self.create_subscription(
            Twist, 'cmd_vel', self.cmd_callback, 10)
            
        # Publisher
        self.odom_pub = self.create_publisher(Odometry, 'odom', 10)
        self.tf_broadcaster = TransformBroadcaster(self)
        
        # Timer (100 Hz simulation step)
        self.dt = 0.01
        self.timer = self.create_timer(self.dt, self.sim_step)
        
    def cmd_callback(self, msg: Twist):
        self.v = msg.linear.x
        self.w = msg.angular.z
        
    def sim_step(self):
        # Update state (Euler integration)
        self.x += self.v * math.cos(self.yaw) * self.dt
        self.y += self.v * math.sin(self.yaw) * self.dt
        self.yaw += self.w * self.dt
        
        # Normalize yaw
        self.yaw = math.atan2(math.sin(self.yaw), math.cos(self.yaw))
        
        # Publish Odometry
        odom = Odometry()
        now = self.get_clock().now().to_msg()
        
        odom.header.stamp = now
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_link'
        
        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        odom.pose.pose.position.z = 0.0
        
        # Custom quaternion from euler yaw
        cy = math.cos(self.yaw * 0.5)
        sy = math.sin(self.yaw * 0.5)
        # roll=0, pitch=0 means cr=1, sr=0, cp=1, sp=0
        q = [0.0, 0.0, sy, cy] # x, y, z, w
        
        odom.pose.pose.orientation.x = q[0]
        odom.pose.pose.orientation.y = q[1]
        odom.pose.pose.orientation.z = q[2]
        odom.pose.pose.orientation.w = q[3]
        
        odom.twist.twist.linear.x = self.v
        odom.twist.twist.angular.z = self.w
        
        self.odom_pub.publish(odom)
        
        # Publish TF
        t = TransformStamped()
        t.header.stamp = now
        t.header.frame_id = 'odom'
        t.child_frame_id = 'base_link'
        
        t.transform.translation.x = self.x
        t.transform.translation.y = self.y
        t.transform.translation.z = 0.0
        
        t.transform.rotation.x = q[0]
        t.transform.rotation.y = q[1]
        t.transform.rotation.z = q[2]
        t.transform.rotation.w = q[3]
        
        self.tf_broadcaster.sendTransform(t)

def main(args=None):
    rclpy.init(args=args)
    node = SimulatorNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
