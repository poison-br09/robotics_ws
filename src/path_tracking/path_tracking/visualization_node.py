import rclpy
from rclpy.node import Node
from visualization_msgs.msg import Marker, MarkerArray
from std_msgs.msg import ColorRGBA
import ast

class VisualizationNode(Node):
    def __init__(self):
        super().__init__('visualization_node')
        
        self.declare_parameter('waypoints', '[[0.0, 0.0], [2.0, 1.0], [4.0, 0.0], [4.0, 3.0], [1.0, 3.0], [0.0, 0.0]]')
        self.declare_parameter('obstacles', '[[2.0, 0.5], [3.0, 1.5], [1.5, 2.5]]')
        
        self.waypoint_pub = self.create_publisher(MarkerArray, 'waypoints', 10)
        self.obstacle_pub = self.create_publisher(MarkerArray, 'obstacles', 10)
        
        self.timer = self.create_timer(1.0, self.publish_markers)
        
    def publish_markers(self):
        waypoints_str = self.get_parameter('waypoints').value
        obstacles_str = self.get_parameter('obstacles').value
        
        waypoints = ast.literal_eval(waypoints_str)
        obstacles = []
        if obstacles_str:
            obstacles = ast.literal_eval(obstacles_str)
            
        waypoint_markers = MarkerArray()
        for i, wp in enumerate(waypoints):
            marker = Marker()
            marker.header.frame_id = 'odom'
            marker.header.stamp = self.get_clock().now().to_msg()
            marker.ns = 'waypoints'
            marker.id = i
            marker.type = Marker.SPHERE
            marker.action = Marker.ADD
            marker.pose.position.x = float(wp[0])
            marker.pose.position.y = float(wp[1])
            marker.pose.position.z = 0.0
            marker.scale.x = 0.1
            marker.scale.y = 0.1
            marker.scale.z = 0.1
            # Blue waypoints
            marker.color = ColorRGBA(r=0.0, g=0.0, b=1.0, a=1.0)
            waypoint_markers.markers.append(marker)
            
        self.waypoint_pub.publish(waypoint_markers)
        
        obstacle_markers = MarkerArray()
        for i, obs in enumerate(obstacles):
            marker = Marker()
            marker.header.frame_id = 'odom'
            marker.header.stamp = self.get_clock().now().to_msg()
            marker.ns = 'obstacles'
            marker.id = i
            marker.type = Marker.CYLINDER
            marker.action = Marker.ADD
            marker.pose.position.x = float(obs[0])
            marker.pose.position.y = float(obs[1])
            marker.pose.position.z = 0.1
            marker.scale.x = 0.5  # Fixed obstacle size to match obs_radius
            marker.scale.y = 0.5
            marker.scale.z = 0.2
            # Red obstacles
            marker.color = ColorRGBA(r=1.0, g=0.0, b=0.0, a=0.8)
            obstacle_markers.markers.append(marker)
            
        self.obstacle_pub.publish(obstacle_markers)

def main(args=None):
    rclpy.init(args=args)
    node = VisualizationNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
