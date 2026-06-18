#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from gazebo_msgs.srv import SetEntityState
from gazebo_msgs.msg import EntityState

class GazeboPoseSync(Node):
    def __init__(self):
        super().__init__('gazebo_pose_sync')
        self.subscription = self.create_subscription(
            PoseStamped,
            '/mavros/local_position/pose',
            self.pose_callback,
            10)
        
        self.cli = self.create_client(SetEntityState, '/gazebo/set_entity_state')
        while not self.cli.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('service not available, waiting again...')
        
        self.req = SetEntityState.Request()
        self.model_name = 'drone_camera_platform'

    def pose_callback(self, msg):
        # Create EntityState
        state = EntityState()
        state.name = self.model_name
        # MAVROS /mavros/local_position/pose uses ENU (East North Up)
        # Gazebo also uses ENU.
        state.pose.position = msg.pose.position
        # Force orientation to 0 (identity) to make it visually holonomic
        state.pose.orientation.x = 0.0
        state.pose.orientation.y = 0.0
        state.pose.orientation.z = 0.0
        state.pose.orientation.w = 1.0
        state.reference_frame = 'world'
        
        self.req.state = state
        # Fire and forget (don't block waiting for response)
        self.cli.call_async(self.req)
        
        # Debug logging to ensure it's running
        self.get_logger().info(f"Syncing pose: z={state.pose.position.z:.2f}")

def main(args=None):
    rclpy.init(args=args)
    node = GazeboPoseSync()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
