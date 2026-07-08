import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
from gazebo_msgs.srv import SetEntityState
from gazebo_msgs.msg import ModelStates
import cv2
import random
import time
import os
import threading
import math
from tqdm import tqdm
from pymavlink import mavutil

class DatasetGeneratorForward(Node):
    def __init__(self):
        super().__init__('dataset_generator_forward')
        self.bridge = CvBridge()
        self.image_sub = self.create_subscription(Image, '/cam/image_raw', self.image_cb, 10)
        self.model_sub = self.create_subscription(ModelStates, '/gazebo/model_states', self.model_cb, 10)
        
        self.cli = self.create_client(SetEntityState, '/gazebo/set_entity_state')
        while not self.cli.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('waiting for /gazebo/set_entity_state...')
            
        print("[Generator] Connecting to MAVLink to force camera forward...")
        self.master = mavutil.mavlink_connection('udp:127.0.0.1:14551')
        self.master.wait_heartbeat()
        
        # Disable Ardupilot Mount to allow raw servo override
        self.master.mav.param_set_send(
            self.master.target_system, self.master.target_component,
            b'SERVO6_FUNCTION', 0.0, mavutil.mavlink.MAV_PARAM_TYPE_REAL32
        )
        time.sleep(1)
        
        # Set pitch to 0 (forward) -> PWM 1500
        self.master.mav.command_long_send(
            self.master.target_system, self.master.target_component,
            mavutil.mavlink.MAV_CMD_DO_SET_SERVO, 1, 6, 1500, 0, 0, 0, 0, 0 
        )
        time.sleep(2) # let the camera rotate
        
        self.current_frame = None
        self.drone_x = 0.0
        self.drone_y = 0.0
        self.drone_yaw = 0.0 # Approximate drone heading
        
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
            
            # Convert quaternion to yaw
            q = msg.pose[idx].orientation
            siny_cosp = 2 * (q.w * q.z + q.x * q.y)
            cosy_cosp = 1 - 2 * (q.y * q.y + q.z * q.z)
            self.drone_yaw = math.atan2(siny_cosp, cosy_cosp)
            
        except ValueError:
            pass
            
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
        time.sleep(2.0)
        
        print("\n=== Starting Autonomous YOLO Dataset Generation (FORWARD-FACING & OCCLUSION) ===")
        print("Note: The script will place background boxes and the person IN FRONT of the drone.")
        print("Some images will intentionally have the person partially occluded behind the boxes.")
        print("Make sure the drone is hovering at 1m in Gazebo.\n")
        
        pbar = tqdm(total=self.num_images, desc="Generating Images", unit="img")
        
        for i in range(self.num_images):
            # Spawn boxes in front of the drone to act as background clutter & occluders
            # We want them in a cone in front of the drone.
            for j in range(1, 5):
                dist = random.uniform(2.0, 10.0)
                angle = random.uniform(-0.5, 0.5) # radians, roughly +-30 degrees FOV
                box_x = self.drone_x + dist * math.cos(self.drone_yaw + angle)
                box_y = self.drone_y + dist * math.sin(self.drone_yaw + angle)
                self.set_model_pose(f'ref_box_{j}', box_x, box_y, 0.5)
                
            # Hide person far away to take the pure background image
            self.set_model_pose('person', 100, 100, 0)
            time.sleep(0.3)
            
            if self.current_frame is None:
                continue
            bg_img = self.current_frame.copy()
            
            # Spawn person in front of the drone.
            dist = random.uniform(2.0, 15.0)
            angle = random.uniform(-0.4, 0.4)
            px = self.drone_x + dist * math.cos(self.drone_yaw + angle)
            py = self.drone_y + dist * math.sin(self.drone_yaw + angle)
            
            # Occasional Partial Occlusion (25% chance)
            # We spawn the person directly behind one of the boxes
            if random.random() < 0.25:
                occluder_dist = random.uniform(3.0, 8.0)
                occluder_angle = random.uniform(-0.3, 0.3)
                ox = self.drone_x + occluder_dist * math.cos(self.drone_yaw + occluder_angle)
                oy = self.drone_y + occluder_dist * math.sin(self.drone_yaw + occluder_angle)
                self.set_model_pose('ref_box_1', ox, oy, 0.5)
                
                # Place person directly behind the occluder box
                px = ox + 0.5 * math.cos(self.drone_yaw)
                py = oy + 0.5 * math.sin(self.drone_yaw)

            # Person's orientation relative to camera
            pyaw = random.uniform(0, 2*math.pi)
            
            # Elevate the person slightly randomly (simulate height differences or drone altitude shifts)
            z_offset = random.uniform(0.0, 0.5)
            
            self.set_model_pose('person', px, py, z_offset, pyaw)
            time.sleep(0.3)
            fg_img = self.current_frame.copy()
            
            # Image differencing to find exact bounding box
            diff = cv2.absdiff(fg_img, bg_img)
            gray = cv2.cvtColor(diff, cv2.COLOR_BGR2GRAY)
            _, thresh = cv2.threshold(gray, 25, 255, cv2.THRESH_BINARY)
            
            contours, _ = cv2.findContours(thresh, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            
            if contours:
                c = max(contours, key=cv2.contourArea)
                if cv2.contourArea(c) > 50:
                    x, y, w, h = cv2.boundingRect(c)
                    
                    padding = 5
                    x = max(0, x - padding)
                    y = max(0, y - padding)
                    w = min(fg_img.shape[1] - x, w + 2*padding)
                    h = min(fg_img.shape[0] - y, h + 2*padding)
                    
                    h_img, w_img = fg_img.shape[:2]
                    cx = (x + w/2) / w_img
                    cy = (y + h/2) / h_img
                    nw = w / w_img
                    nh = h / h_img
                    
                    img_path = os.path.join(self.dataset_dir, f'images/train/img_fwd_{i}.jpg')
                    lbl_path = os.path.join(self.dataset_dir, f'labels/train/img_fwd_{i}.txt')
                    
                    cv2.imwrite(img_path, fg_img)
                    with open(lbl_path, 'w') as f:
                        f.write(f"0 {cx} {cy} {nw} {nh}\n")
            
            pbar.update(1)
            
        pbar.close()
        print(f"\nDataset generation complete! Images saved to {self.dataset_dir}")
        print("You can now run 'python3 target_tracking_sim/train_yolo.py' to begin training.")
        
        # Reset scene
        for j in range(1, 5):
            self.set_model_pose(f'ref_box_{j}', 5.0 if j%2!=0 else -5.0, 5.0 if j<3 else -5.0, 0.5)
        self.set_model_pose('person', 2.0, 0.0, 0.0)
        
        rclpy.shutdown()

def main():
    rclpy.init()
    node = DatasetGeneratorForward()
    from rclpy.executors import MultiThreadedExecutor
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except Exception:
        pass

if __name__ == '__main__':
    main()
