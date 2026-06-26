import rclpy
from rclpy.node import Node
from gazebo_msgs.srv import SetEntityState
from gazebo_msgs.msg import EntityState
import math
import threading

class PersonMover(Node):
    def __init__(self):
        super().__init__('person_mover')
        self.cli = self.create_client(SetEntityState, '/gazebo/set_entity_state')
        while not self.cli.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('service not available, waiting again...')
        self.req = SetEntityState.Request()
        
        self.moving = False
        self.start_time = 0.0
        
        from std_msgs.msg import Empty
        self.sub = self.create_subscription(Empty, '/start_person', self.start_cb, 10)
        
        self.timer = self.create_timer(0.05, self.timer_cb)
        self.get_logger().info("Person mover ready. Waiting for /start_person...")

    def start_cb(self, msg):
        if not self.moving:
            self.moving = True
            self.start_time = self.get_clock().now().nanoseconds / 1e9
            self.get_logger().info("Person started moving!")

    def timer_cb(self):
        if not self.moving:
            return
            
        t = (self.get_clock().now().nanoseconds / 1e9) - self.start_time
        
        # Figure-8 (Lissajous curve) Parametric Equation
        # x(t) = A * sin(omega * t)
        # y(t) = B * sin(2 * omega * t)
        A = 5.0
        B = 5.0
        omega = 0.075  # Reduced speed by 50%
        
        # Start exactly where the person is in target_tracking.world (2.0, 0.0)
        x_center = 2.0
        y_center = 0.0
        
        x = x_center + A * math.sin(omega * t)
        y = y_center + B * math.sin(2.0 * omega * t)
        
        # Calculate velocity to find the heading (yaw)
        dx_dt = A * omega * math.cos(omega * t)
        dy_dt = B * 2.0 * omega * math.cos(2.0 * omega * t)
        yaw = math.atan2(dy_dt, dx_dt)
            
        state = EntityState()
        state.name = 'person'
        state.pose.position.x = x
        state.pose.position.y = y
        state.pose.position.z = 0.0
        
        # Convert yaw to quaternion
        state.pose.orientation.z = math.sin(yaw / 2.0)
        state.pose.orientation.w = math.cos(yaw / 2.0)
        
        self.req.state = state
        self.cli.call_async(self.req)

def main(args=None):
    rclpy.init(args=args)
    node = PersonMover()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
