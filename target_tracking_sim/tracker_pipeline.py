import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
from mavros_msgs.msg import MountControl
import cv2
import threading
import time
import math
import numpy as np
from pymavlink import mavutil
from ultralytics import YOLO




class VehicleState:
    """Thread-safe container for vehicle telemetry."""
    def __init__(self):
        self.lock = threading.Lock()
        self.alt = 0.0  # Relative altitude (m)
        self.yaw = 0.0  # Heading (rad)
        self.mode = ""
        self.armed = False
        self.last_heartbeat = 0.0
        self.last_attitude_time = 0.0

    def update_attitude(self, alt, yaw):
        with self.lock:
            self.alt = alt
            self.yaw = yaw
            self.last_attitude_time = time.time()

    def update_heartbeat(self, mode, armed):
        with self.lock:
            self.mode = mode
            self.armed = armed
            self.last_heartbeat = time.time()

    def get_state(self):
        with self.lock:
            return self.alt, self.yaw, self.mode, self.armed, self.last_heartbeat, self.last_attitude_time


class ArduPilotTelemetryBridge(threading.Thread):
    def __init__(self, connection_str, vehicle_state):
        super().__init__()
        self.daemon = True
        self.conn_str = connection_str
        self.state = vehicle_state
        self.master = None
        self.running = True

    def run(self):
        print(f"[Telemetry] Connecting to {self.conn_str}...")
        self.master = mavutil.mavlink_connection(self.conn_str)
        self.master.wait_heartbeat()
        print("[Telemetry] Heartbeat received!")

        # Request data streams
        self.master.mav.request_data_stream_send(
            self.master.target_system, self.master.target_component,
            mavutil.mavlink.MAV_DATA_STREAM_ALL, 20, 1)

        while self.running:
            msg = self.master.recv_match(blocking=True, timeout=0.1)
            if not msg:
                continue

            if msg.get_type() == 'HEARTBEAT':
                mode = mavutil.mode_string_v10(msg)
                armed = msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED
                self.state.update_heartbeat(mode, armed)

            elif msg.get_type() == 'GLOBAL_POSITION_INT':
                alt = msg.relative_alt / 1000.0  # mm to meters
                yaw = math.radians(msg.hdg / 100.0)  # cdeg to radians
                self.state.update_attitude(alt, yaw)

    def send_velocity_ned(self, vx, vy, vz=0.0):
        if not self.master:
            return
        self.master.mav.set_position_target_local_ned_send(
            0,  # time_boot_ms
            self.master.target_system, self.master.target_component,
            mavutil.mavlink.MAV_FRAME_LOCAL_NED,
            0b0000111111000111,  # mask to ignore position, accel; use Vx, Vy, Vz
            0, 0, 0,  # x, y, z positions (ignored)
            vx, vy, vz,  # x, y, z velocity in m/s
            0, 0, 0,  # x, y, z acceleration (ignored)
            0, 0)     # yaw, yaw_rate (ignored)

    def send_velocity_body(self, vx, vy, vz=0.0):
        if not self.master:
            return
        self.master.mav.set_position_target_local_ned_send(
            0,  # time_boot_ms
            self.master.target_system, self.master.target_component,
            mavutil.mavlink.MAV_FRAME_BODY_NED,
            0x07C7,  # mask: use Vx, Vy, Vz AND lock Yaw_Rate to 0 offset (ignore yaw, use yaw_rate)
            0, 0, 0,  # x, y, z positions (ignored)
            vx, vy, vz,  # x, y, z velocity in m/s
            0, 0, 0,  # x, y, z acceleration (ignored)
            0, 0)     # yaw, yaw_rate (yaw_rate = 0)


class VelocityControlEngine(threading.Thread):
    def __init__(self, telemetry_bridge, vehicle_state, shared_target):
        super().__init__()
        self.daemon = True
        self.telemetry = telemetry_bridge
        self.state = vehicle_state
        self.shared_target = shared_target
        self.running = True

        self.kp = 0.5
        self.ki = 0.0
        self.kd = 1.0
        self.max_spd = 2.0
        
        self.integral_x = 0.0
        self.integral_y = 0.0
        self.integral_max = 5.0
        
        self.prev_delta_x = 0.0
        self.prev_delta_y = 0.0
        self.prev_last_seen = 0.0
        self.deriv_x = 0.0
        self.deriv_y = 0.0
        
        self.deriv_x_ema = 0.0
        self.deriv_y_ema = 0.0
        self.alpha_d = 0.15 # Strong low-pass filter for noisy YOLO boxes
        self.last_control_time = time.time()
        self.is_sending_commands = False

        # Camera intrinsics (approx for 640x480 at 1.2 rad FOV)
        self.fx = 467.0
        self.fy = 467.0

    def run(self):
        rate = 20  # Hz
        period = 1.0 / rate

        while self.running:
            start_time = time.time()

            alt, yaw, mode, armed, hb_time, att_time = self.state.get_state()
            target_err_x, target_err_y, target_active, last_seen, tracking_enabled, man_vx, man_vy, man_vz = self.shared_target.get()

            # Check Manual Control Override
            current_time = time.time()
            if man_vx != 0.0 or man_vy != 0.0 or man_vz != 0.0:
                if armed and mode == 'GUIDED':
                    self.telemetry.send_velocity_body(man_vx, man_vy, man_vz)
                    self.is_sending_commands = True
                time.sleep(period)
                continue
                
            # If tracking is disabled, do nothing (let ArduPilot hover/fly naturally)
            if not tracking_enabled:
                if self.is_sending_commands and armed and mode == 'GUIDED':
                    # Send a single 0,0,0 brake command then stop sending
                    self.telemetry.send_velocity_body(0.0, 0.0, 0.0)
                    self.is_sending_commands = False
                time.sleep(period)
                continue

            # Failsafe Monitor (Target Lost / Too Low)
            if current_time - last_seen > 1.0 or not target_active or alt < 1.0 or mode != 'GUIDED':
                self.integral_x = 0.0
                self.integral_y = 0.0
                if self.is_sending_commands and armed and mode == 'GUIDED' and alt >= 1.0:
                    self.telemetry.send_velocity_body(0.0, 0.0, 0.0)
                    self.is_sending_commands = False
                time.sleep(period)
                continue

            # 1. Pixel to Metric in Camera/Body Frame
            # Reverted to mathematically correct physics!
            delta_y_body = (target_err_x * alt) / self.fx
            delta_x_body = -(target_err_y * alt) / self.fy

            # 2. PD Control Velocity in Body Frame (Updated ONLY when new frame arrives)
            if last_seen != self.prev_last_seen:
                dt_vision = last_seen - self.prev_last_seen
                if dt_vision > 0 and dt_vision < 1.0:
                    raw_deriv_x = (delta_x_body - self.prev_delta_x) / dt_vision
                    raw_deriv_y = (delta_y_body - self.prev_delta_y) / dt_vision
                    
                    # Apply Exponential Moving Average (EMA) to the D-term to remove high-frequency noise
                    self.deriv_x_ema = self.alpha_d * raw_deriv_x + (1.0 - self.alpha_d) * self.deriv_x_ema
                    self.deriv_y_ema = self.alpha_d * raw_deriv_y + (1.0 - self.alpha_d) * self.deriv_y_ema
                    
                    self.integral_x += delta_x_body * dt_vision
                    self.integral_y += delta_y_body * dt_vision
                    # Anti-windup
                    self.integral_x = max(min(self.integral_x, self.integral_max), -self.integral_max)
                    self.integral_y = max(min(self.integral_y, self.integral_max), -self.integral_max)
                else:
                    self.deriv_x_ema = 0.0
                    self.deriv_y_ema = 0.0
                    
                self.prev_delta_x = delta_x_body
                self.prev_delta_y = delta_y_body
                self.prev_last_seen = last_seen

            vx_cmd = self.kp * delta_x_body + self.ki * self.integral_x + self.kd * self.deriv_x_ema
            vy_cmd = self.kp * delta_y_body + self.ki * self.integral_y + self.kd * self.deriv_y_ema
            
            # Clip velocities
            vx_cmd = max(min(vx_cmd, self.max_spd), -self.max_spd)
            vy_cmd = max(min(vy_cmd, self.max_spd), -self.max_spd)

            # 3. Direct Command Output (No EMA Lag!)
            if armed and mode == 'GUIDED':
                # We can just send this in BODY frame without yaw math
                self.telemetry.send_velocity_body(vx_cmd, vy_cmd, 0.0)
                self.is_sending_commands = True

            elapsed = time.time() - start_time
            if elapsed < period:
                time.sleep(period - elapsed)

class SharedTarget:
    def __init__(self):
        self.lock = threading.Lock()
        self.err_x = 0.0
        self.err_y = 0.0
        self.active = False
        self.tracking_enabled = False
        self.last_seen = 0.0
        self.kp = 0.5
        self.ki = 0.0
        self.kd = 0.0
        self.max_spd = 2.0
        self.manual_vx = 0.0
        self.manual_vy = 0.0
        self.manual_vz = 0.0
        self.last_manual_time = 0.0

    def update(self, err_x, err_y):
        with self.lock:
            self.err_x = err_x
            self.err_y = err_y
            self.active = True
            self.last_seen = time.time()

    def clear(self):
        with self.lock:
            self.active = False

    def get(self):
        with self.lock:
            return self.err_x, self.err_y, self.active, self.last_seen, self.tracking_enabled, self.manual_vx, self.manual_vy, self.manual_vz
            
    def update_pid_params(self, kp, ki, kd, max_spd):
        with self.lock:
            self.kp = kp
            self.ki = ki
            self.kd = kd
            self.max_spd = max_spd


class TrackingTranslationBridge(Node):
    def __init__(self, shared_target):
        super().__init__('tracking_translation_bridge')
        self.shared_target = shared_target
        self.bridge = CvBridge()
        self.sub = self.create_subscription(Image, '/cam/image_raw', self.image_callback, 10)
        
        from std_msgs.msg import Empty
        self.person_pub = self.create_publisher(Empty, '/start_person', 10)
        
        self.mount_pub = self.create_publisher(MountControl, '/mavros/mount_control/command', 10)
        self.gimbal_pitch = -90.0
        
        # Continuously publish gimbal pitch to prevent ArduPilot from retracting it
        self.mount_timer = self.create_timer(0.5, self.publish_mount)

        # Load YOLO
        import os
        # Load the custom fine-tuned YOLO model
        model_path = os.path.join(os.path.expanduser('~'), 'ros2_ws', 'src', 'target_tracking_sim', 'yolo_dataset', 'target_tracker_model', 'weights', 'best.pt')
        self.yolo = YOLO(model_path)
        self.yolo_classes = [0] # person
        self.use_yolo = True
        
        self.mil_tracker = None
        self.drawing = False
        self.start_pt = (-1, -1)
        self.current_pt = (-1, -1)
        self.new_bbox = None
        
        # Setup OpenCV UI
        cv2.namedWindow('UAV Target Tracking')
        cv2.setMouseCallback('UAV Target Tracking', self.mouse_callback)
        
        def nothing(x): pass
        cv2.createTrackbar('Kp (Speed)', 'UAV Target Tracking', 10, 300, nothing)    # Default: 1.0 (10/10.0) -> changed to 100/100.0 (1.0)
        cv2.createTrackbar('Ki (Integral)', 'UAV Target Tracking', 0, 100, nothing)
        cv2.createTrackbar('Kd (Damping)', 'UAV Target Tracking', 15, 300, nothing)  # Default: 0.15 (15/100.0)
        cv2.createTrackbar('MaxSpd (m/s)', 'UAV Target Tracking', 20, 100, nothing) # Default 2.0 (20/10.0)
        cv2.createTrackbar('Tracking (0:Off, 1:On)', 'UAV Target Tracking', 0, 1, nothing)
        cv2.createTrackbar('Mode (0:MIL, 1:YOLO)', 'UAV Target Tracking', 1, 1, nothing)

    def publish_mount(self):
        msg_mount = MountControl()
        msg_mount.header.frame_id = 'map'
        msg_mount.mode = 2 # MAV_MOUNT_MODE_MAVLINK_TARGETING
        msg_mount.pitch = self.gimbal_pitch
        msg_mount.roll = 0.0
        msg_mount.yaw = 0.0
        self.mount_pub.publish(msg_mount)

    def mouse_callback(self, event, x, y, flags, param):
        if event == cv2.EVENT_LBUTTONDOWN:
            self.drawing = True
            self.start_pt = (x, y)
            self.current_pt = (x, y)
            self.new_bbox = None
            self.use_yolo = False
            cv2.setTrackbarPos('Mode (0:MIL, 1:YOLO)', 'UAV Target Tracking', 0)
        elif event == cv2.EVENT_MOUSEMOVE:
            if self.drawing:
                self.current_pt = (x, y)
        elif event == cv2.EVENT_LBUTTONUP:
            self.drawing = False
            self.current_pt = (x, y)
            x_min = min(self.start_pt[0], self.current_pt[0])
            y_min = min(self.start_pt[1], self.current_pt[1])
            w = abs(self.start_pt[0] - self.current_pt[0])
            h = abs(self.start_pt[1] - self.current_pt[1])
            if w > 20 and h > 20:
                self.new_bbox = (x_min, y_min, w, h)

    def image_callback(self, msg):
        frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        frame_disp = frame.copy()
        h_img, w_img = frame.shape[:2]
        center_x, center_y = w_img // 2, h_img // 2

        # Read UI
        raw_kp = cv2.getTrackbarPos('Kp (Speed)', 'UAV Target Tracking')
        raw_ki = cv2.getTrackbarPos('Ki (Integral)', 'UAV Target Tracking')
        raw_kd = cv2.getTrackbarPos('Kd (Damping)', 'UAV Target Tracking')
        raw_max_speed = cv2.getTrackbarPos('MaxSpd (m/s)', 'UAV Target Tracking')
        
        # Scale resolution
        kp = raw_kp / 100.0  # 0 to 3.00, step 0.01
        ki = raw_ki / 100.0  # 0 to 1.00, step 0.01
        kd = raw_kd / 100.0  # 0 to 3.00, step 0.01
        max_speed = raw_max_speed / 10.0
        self.shared_target.update_pid_params(kp, ki, kd, max_speed)
        
        mode_ui = cv2.getTrackbarPos('Mode (0:MIL, 1:YOLO)', 'UAV Target Tracking')
        track_on = cv2.getTrackbarPos('Tracking (0:Off, 1:On)', 'UAV Target Tracking')
        
        with self.shared_target.lock:
            self.shared_target.tracking_enabled = (track_on == 1)

        if mode_ui == 1 and not self.use_yolo:
            self.use_yolo = True
            self.mil_tracker = None
            self.shared_target.clear()
        elif mode_ui == 0 and self.use_yolo:
            self.use_yolo = False
            self.shared_target.clear()

        if self.new_bbox is not None:
            self.mil_tracker = cv2.TrackerMIL_create()
            self.mil_tracker.init(frame, self.new_bbox)
            self.new_bbox = None
            self.shared_target.clear()
            self.get_logger().info("Manual Tracker Initialized")

        if self.drawing:
            cv2.rectangle(frame_disp, self.start_pt, self.current_pt, (0, 255, 0), 2)
            self.shared_target.clear()
            
        elif self.use_yolo:
            results = self.yolo.track(frame, persist=True, classes=self.yolo_classes, verbose=False)
            target_found = False
            if results[0].boxes.id is not None:
                # Track largest box
                boxes = results[0].boxes.xyxy.cpu().numpy().astype(int)
                areas = (boxes[:, 2] - boxes[:, 0]) * (boxes[:, 3] - boxes[:, 1])
                idx = np.argmax(areas)
                x1, y1, x2, y2 = boxes[idx]
                cv2.rectangle(frame_disp, (x1, y1), (x2, y2), (255, 0, 0), 2)
                obj_cx = (x1 + x2) // 2
                obj_cy = (y1 + y2) // 2
                
                err_x = obj_cx - center_x
                err_y = obj_cy - center_y
                self.shared_target.update(err_x, err_y)
                cv2.line(frame_disp, (center_x, center_y), (obj_cx, obj_cy), (0, 0, 255), 2)
                target_found = True
            
            if not target_found:
                self.shared_target.clear()
                cv2.putText(frame_disp, "YOLO: Target Lost", (15, 200), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 255), 2)

        elif self.mil_tracker is not None:
            success, box = self.mil_tracker.update(frame)
            if success:
                x, y, w, h = [int(v) for v in box]
                cv2.rectangle(frame_disp, (x, y), (x + w, y + h), (255, 0, 0), 2)
                obj_cx = x + w // 2
                obj_cy = y + h // 2
                
                err_x = obj_cx - center_x
                err_y = obj_cy - center_y
                self.shared_target.update(err_x, err_y)
                cv2.line(frame_disp, (center_x, center_y), (obj_cx, obj_cy), (0, 0, 255), 2)
            else:
                self.shared_target.clear()
                cv2.putText(frame_disp, "MIL: Tracking Lost", (15, 200), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 255), 2)
        else:
            cv2.drawMarker(frame_disp, (center_x, center_y), (0, 255, 255), cv2.MARKER_CROSS, 20, 2)
            self.shared_target.clear()

        # Overlays
        cv2.putText(frame_disp, f"Mode: {'YOLOv8' if self.use_yolo else 'MIL'}", (15, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 2)
        err_x, err_y, active, _, tracking_enabled, _, _, _ = self.shared_target.get()
        if active:
            cv2.putText(frame_disp, f"Err: ({err_x}, {err_y})", (15, 60), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)
        if not tracking_enabled:
            cv2.putText(frame_disp, "TRACKING DISABLED", (15, 90), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 255), 2)
            
        cv2.putText(frame_disp, f"Gimbal Pitch: {self.gimbal_pitch} deg (W/S to tilt)", (15, 120), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 165, 0), 2)
        if not tracking_enabled:
            cv2.putText(frame_disp, "MANUAL CONTROL: I/K/J/L (move) +/- (alt)", (15, 150), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 0, 255), 2)
        
        cv2.imshow('UAV Target Tracking', frame_disp)
        key = cv2.waitKey(1) & 0xFF
        
        # Manual Flight Keys with Timeout (Fixing OpenCV OS Key Repeat issues)
        valid_keys = [ord('i'), ord('k'), ord('j'), ord('l'), ord('='), ord('+'), ord('-')]
        if key in valid_keys:
            with self.shared_target.lock:
                self.shared_target.last_manual_time = time.time()
                if key == ord('i'): self.shared_target.manual_vx = 2.0
                elif key == ord('k'): self.shared_target.manual_vx = -2.0
                
                if key == ord('j'): self.shared_target.manual_vy = -2.0
                elif key == ord('l'): self.shared_target.manual_vy = 2.0
                
                if key == ord('=') or key == ord('+'): self.shared_target.manual_vz = -1.0
                elif key == ord('-'): self.shared_target.manual_vz = 1.0

        with self.shared_target.lock:
            if time.time() - self.shared_target.last_manual_time > 0.3:
                self.shared_target.manual_vx = 0.0
                self.shared_target.manual_vy = 0.0
                self.shared_target.manual_vz = 0.0

        if key == 27: # ESC
            self.shared_target.clear()
            rclpy.shutdown()
        elif key == ord('t'):
            current_track = cv2.getTrackbarPos('Tracking (0:Off, 1:On)', 'UAV Target Tracking')
            cv2.setTrackbarPos('Tracking (0:Off, 1:On)', 'UAV Target Tracking', 1 - current_track)
        elif key == ord('p'):
            from std_msgs.msg import Empty
            self.person_pub.publish(Empty())
            self.get_logger().info("Sent /start_person signal")
        elif key == ord('w') and self.gimbal_pitch < 0:
            self.gimbal_pitch += 15.0
        elif key == ord('s') and self.gimbal_pitch > -90:
            self.gimbal_pitch -= 15.0
        elif key == ord('c'):
            self.use_yolo = True
            cv2.setTrackbarPos('Mode (0:MIL, 1:YOLO)', 'UAV Target Tracking', 1)
            self.mil_tracker = None
            self.shared_target.clear()


def main(args=None):
    rclpy.init(args=args)
    
    vehicle_state = VehicleState()
    shared_target = SharedTarget()
    
    telemetry = ArduPilotTelemetryBridge('udp:127.0.0.1:14551', vehicle_state)
    telemetry.start()
    
    engine = VelocityControlEngine(telemetry, vehicle_state, shared_target)
    engine.start()
    
    tracker_node = TrackingTranslationBridge(shared_target)
    
    try:
        # We need a loop to dynamically update engine PID from shared_target UI variables
        def spin_with_update():
            while rclpy.ok():
                rclpy.spin_once(tracker_node, timeout_sec=0.1)
                # Sync params
                with shared_target.lock:
                    kp, ki, kd, max_spd = shared_target.kp, shared_target.ki, shared_target.kd, shared_target.max_spd
                engine.kp = kp
                engine.ki = ki
                engine.kd = kd
                engine.max_spd = max_spd

        spin_with_update()
    except KeyboardInterrupt:
        pass
    
    tracker_node.destroy_node()
    rclpy.shutdown()
    cv2.destroyAllWindows()
    telemetry.running = False
    engine.running = False
    telemetry.join()
    engine.join()

if __name__ == '__main__':
    main()
