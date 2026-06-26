import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
from gazebo_msgs.srv import SetEntityState
from gazebo_msgs.msg import ModelStates
from mavros_msgs.msg import MountControl
import cv2
import random
import time
import os
import threading
import math
from tqdm import tqdm

class DatasetGenerator(Node):
    def __init__(self):
        super().__init__('dataset_generator')
        self.bridge = CvBridge()
        self.image_sub = self.create_subscription(Image, '/cam/image_raw', self.image_cb, 10)
        self.model_sub = self.create_subscription(ModelStates, '/gazebo/model_states', self.model_cb, 10)
        self.mount_pub = self.create_publisher(MountControl, '/mavros/mount_control/command', 10)
        self.mount_timer = self.create_timer(0.5, self.publish_mount)
        
        self.cli = self.create_client(SetEntityState, '/gazebo/set_entity_state')
        while not self.cli.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('waiting for /gazebo/set_entity_state...')
        
        self.current_frame = None
        self.drone_x = 0.0
        self.drone_y = 0.0
        self.dataset_dir = os.path.join(os.path.expanduser('~'), 'ros2_ws', 'src', 'target_tracking_sim', 'yolo_dataset')
        
        # Setup directories
        for d in ['images/train', 'labels/train']:
            os.makedirs(os.path.join(self.dataset_dir, d), exist_ok=True)
            
        # Create dataset.yaml
        yaml_content = f"""
path: {self.dataset_dir}
train: images/train
val: images/train
nc: 1
names: ['person']
"""
        with open(os.path.join(self.dataset_dir, 'dataset.yaml'), 'w') as f:
            f.write(yaml_content)
            
        self.num_images = 500
        self.generation_thread = threading.Thread(target=self.generate_dataset)
        self.generation_thread.start()
        
    def image_cb(self, msg):
        self.current_frame = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
        
    def model_cb(self, msg):
        try:
            idx = msg.name.index('drone_with_gimbal')
            self.drone_x = msg.pose[idx].position.x
            self.drone_y = msg.pose[idx].position.y
        except ValueError:
            pass
            
    def publish_mount(self):
        msg = MountControl()
        msg.header.frame_id = 'map'
        msg.mode = 2 # MAV_MOUNT_MODE_MAVLINK_TARGETING
        msg.pitch = -90.0
        msg.roll = 0.0
        msg.yaw = 0.0
        self.mount_pub.publish(msg)
        
    def set_model_pose(self, name, x, y, z=0.0, yaw=0.0):
        req = SetEntityState.Request()
        req.state.name = name
        req.state.pose.position.x = float(x)
        req.state.pose.position.y = float(y)
        req.state.pose.position.z = float(z)
        req.state.pose.orientation.z = math.sin(yaw / 2.0)
        req.state.pose.orientation.w = math.cos(yaw / 2.0)
        self.cli.call(req)

    def generate_dataset(self):
        time.sleep(2.0) # Wait for camera to initialize
        
        print("\n=== Starting Autonomous YOLO Dataset Generation ===")
        print("Note: The script is randomly scattering background boxes and teleporting the person.")
        print("Make sure the drone is hovering around 5m in Gazebo.\n")
        
        pbar = tqdm(total=self.num_images, desc="Generating Images", unit="img")
        
        for i in range(self.num_images):
            # Randomize the false-positive colored boxes to train the network to ignore them
            for j in range(1, 5):
                box_x = self.drone_x + random.uniform(-4, 4)
                box_y = self.drone_y + random.uniform(-3, 3)
                self.set_model_pose(f'ref_box_{j}', box_x, box_y, 0.5)
                
            # Simulate altitude variation by changing the relative distance (Z offset) of the person
            # Z=0 is ground level. Z=2 simulates the drone flying 2m lower.
            z_offset = random.uniform(-1.0, 2.0)
            
            # Hide person far away to take the pure background image
            self.set_model_pose('person', 100, 100, 0)
            time.sleep(0.3) # Wait for Gazebo to render
            
            if self.current_frame is None:
                continue
            bg_img = self.current_frame.copy()
            
            # Teleport person into view directly underneath the drone
            px = self.drone_x + random.uniform(-2.5, 2.5)
            py = self.drone_y + random.uniform(-1.5, 1.5)
            pyaw = random.uniform(0, 2*math.pi)
            
            self.set_model_pose('person', px, py, z_offset, pyaw)
            time.sleep(0.3) # Wait for Gazebo to render
            fg_img = self.current_frame.copy()
            
            # Image differencing to find exact bounding box
            diff = cv2.absdiff(fg_img, bg_img)
            gray = cv2.cvtColor(diff, cv2.COLOR_BGR2GRAY)
            _, thresh = cv2.threshold(gray, 25, 255, cv2.THRESH_BINARY)
            
            contours, _ = cv2.findContours(thresh, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            
            if contours:
                c = max(contours, key=cv2.contourArea)
                if cv2.contourArea(c) > 50: # Valid detection
                    x, y, w, h = cv2.boundingRect(c)
                    
                    # Expand the box slightly to capture edges
                    padding = 10
                    x = max(0, x - padding)
                    y = max(0, y - padding)
                    w = min(fg_img.shape[1] - x, w + 2*padding)
                    h = min(fg_img.shape[0] - y, h + 2*padding)
                    
                    # Convert to normalized YOLO format
                    h_img, w_img = fg_img.shape[:2]
                    cx = (x + w/2) / w_img
                    cy = (y + h/2) / h_img
                    nw = w / w_img
                    nh = h / h_img
                    
                    img_path = os.path.join(self.dataset_dir, f'images/train/img_{i}.jpg')
                    lbl_path = os.path.join(self.dataset_dir, f'labels/train/img_{i}.txt')
                    
                    cv2.imwrite(img_path, fg_img)
                    with open(lbl_path, 'w') as f:
                        f.write(f"0 {cx} {cy} {nw} {nh}\n")
            
            pbar.update(1)
            
        pbar.close()
        print(f"\nDataset generation complete! {self.num_images} images saved to {self.dataset_dir}")
        print("You can now run 'python3 train_yolo.py' to begin training.")
        
        # Reset scene
        for j in range(1, 5):
            self.set_model_pose(f'ref_box_{j}', 5.0 if j%2!=0 else -5.0, 5.0 if j<3 else -5.0, 0.5)
        self.set_model_pose('person', 2.0, 0.0, 0.0)
        
        rclpy.shutdown()

def main():
    rclpy.init()
    node = DatasetGenerator()
    from rclpy.executors import MultiThreadedExecutor
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except Exception:
        pass

if __name__ == '__main__':
    main()
