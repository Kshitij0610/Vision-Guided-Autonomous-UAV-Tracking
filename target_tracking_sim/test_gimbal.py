import rclpy
from rclpy.node import Node
from mavros_msgs.msg import MountControl

class MountController(Node):
    def __init__(self):
        super().__init__('mount_controller')
        self.pub = self.create_publisher(MountControl, '/mavros/mount_control/command', 10)
        self.timer = self.create_timer(1.0, self.timer_callback)
        self.pitch = -60.0 # pointing forward and down

    def timer_callback(self):
        msg = MountControl()
        msg.header.frame_id = 'map'
        msg.mode = 2 # MAV_MOUNT_MODE_MAVLINK_TARGETING
        msg.pitch = self.pitch
        msg.roll = 0.0
        msg.yaw = 0.0
        self.pub.publish(msg)
        self.get_logger().info(f'Published MountControl: pitch={self.pitch}')

def main():
    rclpy.init()
    node = MountController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
