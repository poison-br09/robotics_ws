import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from std_msgs.msg import String
from visualization_msgs.msg import MarkerArray

import json
from path_tracking.core.pure_pursuit import PurePursuitController
import math

class ControllerNode(Node):
    def __init__(self):
        super().__init__('controller_node')
        
        # Declare parameters
        self.declare_parameter('lookahead_distance', 0.5)
        self.declare_parameter('max_v', 0.5)
        self.declare_parameter('max_w', 1.0)
        self.declare_parameter('k_rep', 0.5)
        self.declare_parameter('obs_radius', 0.5)
        
        # In-memory storage
        self.trajectory = []
        self.obstacles = []
        self.current_pose = None  # (x, y, yaw)
        
        # Init controller 
        self.controller = PurePursuitController(
            lookahead_distance=self.get_parameter('lookahead_distance').value,
            max_v=self.get_parameter('max_v').value,
            max_w=self.get_parameter('max_w').value,
            k_rep=self.get_parameter('k_rep').value,
            obs_radius=self.get_parameter('obs_radius').value
        )
        
        # Subscribers
        self.odom_sub = self.create_subscription(
            Odometry, 'odom', self.odom_callback, 10)
        self.traj_sub = self.create_subscription(
            String, 'trajectory_json', self.traj_callback, 10)
        self.obs_sub = self.create_subscription(
            MarkerArray, 'obstacles', self.obs_callback, 10)
            
        # Publisher
        self.cmd_pub = self.create_publisher(Twist, 'cmd_vel', 10)
        
        # Control loop timer (50 Hz)
        self.timer = self.create_timer(0.02, self.control_loop)
        
    def odom_callback(self, msg: Odometry):
        # Extract x, y, yaw
        x = msg.pose.pose.position.x
        y = msg.pose.pose.position.y
        orientation_q = msg.pose.pose.orientation
        
        x_q = orientation_q.x
        y_q = orientation_q.y
        z_q = orientation_q.z
        w_q = orientation_q.w
        
        # yaw (z-axis rotation) from quaternion
        siny_cosp = 2 * (w_q * z_q + x_q * y_q)
        cosy_cosp = 1 - 2 * (y_q * y_q + z_q * z_q)
        yaw = math.atan2(siny_cosp, cosy_cosp)
        
        self.current_pose = (x, y, yaw)
        
    def traj_callback(self, msg: String):
        if not self.trajectory:
            try:
                self.trajectory = json.loads(msg.data)
                self.get_logger().info('Received trajectory for tracking!')
            except Exception as e:
                self.get_logger().error(f'Failed to parse trajectory JSON: {e}')

    def obs_callback(self, msg: MarkerArray):
        # Extract obstacles from markers
        new_obs = []
        for marker in msg.markers:
            # Assuming cylindrical or spherical obstacles
            new_obs.append((marker.pose.position.x, marker.pose.position.y))
        self.obstacles = new_obs
                
    def control_loop(self):
        cmd = Twist()
        
        if self.current_pose is None or not self.trajectory:
            self.cmd_pub.publish(cmd)
            return
            
        v, w = self.controller.compute_cmd(self.current_pose, self.trajectory, self.obstacles)
        
        cmd.linear.x = v
        cmd.angular.z = w
        self.cmd_pub.publish(cmd)

def main(args=None):
    rclpy.init(args=args)
    node = ControllerNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
