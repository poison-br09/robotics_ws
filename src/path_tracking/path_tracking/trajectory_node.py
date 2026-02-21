import rclpy
from rclpy.node import Node
from nav_msgs.msg import Path
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import String
import json
import ast

from path_tracking.core.spline_smoother import SplineSmoother
from path_tracking.core.trajectory_generator import TrajectoryGenerator

class TrajectoryNode(Node):
    def __init__(self):
        super().__init__('trajectory_node')
        
        # Declare parameters
        self.declare_parameter('waypoints', '[[0.0, 0.0], [2.0, 1.0], [4.0, 0.0], [4.0, 3.0], [1.0, 3.0], [0.0, 0.0]]')
        self.declare_parameter('smoothing_factor', 0.0)
        self.declare_parameter('resolution', 0.05)
        self.declare_parameter('max_v', 0.5)
        self.declare_parameter('max_w', 1.0)
        self.declare_parameter('max_a', 0.5)
        self.declare_parameter('profile_type', 'trapezoidal')
        
        # Publishers
        self.path_pub = self.create_publisher(Path, 'smoothed_path', 10)
        self.traj_pub = self.create_publisher(String, 'trajectory_json', 10)
        
        # Generate the trajectory
        self.generate()
        
        # Publish periodically to ensure late subscribers get it
        self.timer = self.create_timer(2.0, self.timer_callback)

    def generate(self):
        waypoints_str = self.get_parameter('waypoints').value
        smoothing_factor = self.get_parameter('smoothing_factor').value
        resolution = self.get_parameter('resolution').value
        max_v = self.get_parameter('max_v').value
        max_w = self.get_parameter('max_w').value
        max_a = self.get_parameter('max_a').value
        profile_type = self.get_parameter('profile_type').value
        
        waypoints = ast.literal_eval(waypoints_str)
        
        # 1. Smooth path
        self.get_logger().info('Smoothing path...')
        smoother = SplineSmoother(smoothing_factor=smoothing_factor, resolution=resolution)
        smoothed_path = smoother.smooth_path(waypoints)
        
        # 2. Time-parameterize
        self.get_logger().info('Generating trajectory...')
        generator = TrajectoryGenerator(max_v=max_v, max_w=max_w, max_a=max_a)
        self.trajectory = generator.generate_trajectory(smoothed_path, profile=profile_type)
        
        # Create Path msg
        self.path_msg = Path()
        self.path_msg.header.frame_id = 'odom'
        
        for p in self.trajectory:
            pose = PoseStamped()
            pose.header.frame_id = 'odom'
            pose.pose.position.x = p[0]
            pose.pose.position.y = p[1]
            # simplified orientation
            self.path_msg.poses.append(pose)
            
        # Serialize to JSON for controller
        self.traj_json = json.dumps(self.trajectory)
        self.get_logger().info(f'Generated trajectory with {len(self.trajectory)} points.')

    def timer_callback(self):
        # Update timestamp and publish
        self.path_msg.header.stamp = self.get_clock().now().to_msg()
        self.path_pub.publish(self.path_msg)
        
        msg = String()
        msg.data = self.traj_json
        self.traj_pub.publish(msg)

def main(args=None):
    rclpy.init(args=args)
    node = TrajectoryNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
