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

        self.master.mav.request_data_stream_send(
            self.master.target_system, self.master.target_component,
            mavutil.mavlink.MAV_DATA_STREAM_ALL, 20, 1)
            
        # Free up Channel 6 from the ArduPilot Mount backend so we can directly control the Servo
        print("[Telemetry] Disabling ArduPilot internal Mount on SERVO6 to allow direct control...")
        self.master.mav.param_set_send(
            self.master.target_system, self.master.target_component,
            b'SERVO6_FUNCTION',
            0.0,
            mavutil.mavlink.MAV_PARAM_TYPE_REAL32
        )

        while self.running:
            msg = self.master.recv_match(blocking=True, timeout=0.1)
            if not msg:
                continue

            if msg.get_type() == 'HEARTBEAT':
                mode = mavutil.mode_string_v10(msg)
                armed = msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED
                self.state.update_heartbeat(mode, armed)

            elif msg.get_type() == 'GLOBAL_POSITION_INT':
                alt = msg.relative_alt / 1000.0
                yaw = math.radians(msg.hdg / 100.0)
                self.state.update_attitude(alt, yaw)

    def send_velocity_body(self, vx, vy, vz=0.0):
        if not self.master:
            return
        self.master.mav.set_position_target_local_ned_send(
            0,
            self.master.target_system, self.master.target_component,
            mavutil.mavlink.MAV_FRAME_BODY_NED,
            0x07C7,
            0, 0, 0,
            vx, vy, vz,
            0, 0, 0,
            0, 0)
            
    def send_mount_control(self, pitch_deg):
        if not self.master:
            return
            
        # pitch_deg = 0 (Forward) -> PWM = 1500
        # pitch_deg = -90 (Downward) -> PWM = 1000
        
        # Linear interpolation
        pwm = 1500 + (pitch_deg / 90.0) * 500
        pwm = max(1000, min(2000, int(pwm)))
        
        self.master.mav.command_long_send(
            self.master.target_system,
            self.master.target_component,
            mavutil.mavlink.MAV_CMD_DO_SET_SERVO,
            1,
            6, pwm, 0, 0, 0, 0, 0 
        )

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
        self.integral_z = 0.0
        self.integral_max = 5.0
        
        self.prev_err_x = 0.0
        self.prev_err_y = 0.0
        self.prev_err_z = 0.0
        self.prev_last_seen = 0.0
        
        self.deriv_x_ema = 0.0
        self.deriv_y_ema = 0.0
        self.deriv_z_ema = 0.0
        self.alpha_d = 0.15
        self.is_sending_commands = False

        self.fx = 467.0
        self.fy = 467.0

    def run(self):
        rate = 20
        period = 1.0 / rate

        while self.running:
            start_time = time.time()

            alt, yaw, mode, armed, hb_time, att_time = self.state.get_state()
            target_err_x, target_err_y, target_active, last_seen, tracking_enabled, man_vx, man_vy, man_vz, camera_mode, current_area, ref_area = self.shared_target.get()

            current_time = time.time()
            if man_vx != 0.0 or man_vy != 0.0 or man_vz != 0.0:
                if armed and mode == 'GUIDED':
                    self.telemetry.send_velocity_body(man_vx, man_vy, man_vz)
                    self.is_sending_commands = True
                time.sleep(period)
                continue
                
            if not tracking_enabled:
                if self.is_sending_commands and armed and mode == 'GUIDED':
                    self.telemetry.send_velocity_body(0.0, 0.0, 0.0)
                    self.is_sending_commands = False
                time.sleep(period)
                continue

            if current_time - last_seen > 1.0 or not target_active or alt < 1.0 or mode != 'GUIDED':
                self.integral_x = 0.0
                self.integral_y = 0.0
                self.integral_z = 0.0
                if self.is_sending_commands and armed and mode == 'GUIDED' and alt >= 1.0:
                    self.telemetry.send_velocity_body(0.0, 0.0, 0.0)
                    self.is_sending_commands = False
                time.sleep(period)
                continue

            err_1 = 0.0
            err_2 = 0.0
            err_3 = 0.0
            
            if camera_mode == "DOWNWARD":
                err_1 = -(target_err_y * alt) / self.fy
                err_2 = (target_err_x * alt) / self.fx
                err_3 = 0.0
            elif camera_mode == "FORWARD":
                area_diff = float(ref_area - current_area)
                err_1 = area_diff / 30000.0  # Vx surge (scaled Area)
                err_2 = (target_err_x * 2.0) / self.fx  # Vy sway (horizontal pixel error)
                err_3 = (target_err_y * 2.0) / self.fy  # Vz heave (vertical pixel error)

            if last_seen != self.prev_last_seen:
                dt_vision = last_seen - self.prev_last_seen
                if dt_vision > 0 and dt_vision < 1.0:
                    raw_deriv_x = (err_1 - self.prev_err_x) / dt_vision
                    raw_deriv_y = (err_2 - self.prev_err_y) / dt_vision
                    raw_deriv_z = (err_3 - self.prev_err_z) / dt_vision
                    
                    self.deriv_x_ema = self.alpha_d * raw_deriv_x + (1.0 - self.alpha_d) * self.deriv_x_ema
                    self.deriv_y_ema = self.alpha_d * raw_deriv_y + (1.0 - self.alpha_d) * self.deriv_y_ema
                    self.deriv_z_ema = self.alpha_d * raw_deriv_z + (1.0 - self.alpha_d) * self.deriv_z_ema
                    
                    self.integral_x = max(min(self.integral_x + err_1 * dt_vision, self.integral_max), -self.integral_max)
                    self.integral_y = max(min(self.integral_y + err_2 * dt_vision, self.integral_max), -self.integral_max)
                    self.integral_z = max(min(self.integral_z + err_3 * dt_vision, self.integral_max), -self.integral_max)
                else:
                    self.deriv_x_ema = 0.0
                    self.deriv_y_ema = 0.0
                    self.deriv_z_ema = 0.0
                    
                self.prev_err_x = err_1
                self.prev_err_y = err_2
                self.prev_err_z = err_3
                self.prev_last_seen = last_seen

            with self.shared_target.lock:
                if camera_mode == "DOWNWARD":
                    active_kp, active_ki, active_kd, active_max_spd = self.shared_target.kp_down, self.shared_target.ki_down, self.shared_target.kd_down, self.shared_target.max_spd_down
                else:
                    active_kp, active_ki, active_kd, active_max_spd = self.shared_target.kp_fwd, self.shared_target.ki_fwd, self.shared_target.kd_fwd, self.shared_target.max_spd_fwd

            vx_cmd = active_kp * err_1 + active_ki * self.integral_x + active_kd * self.deriv_x_ema
            vy_cmd = active_kp * err_2 + active_ki * self.integral_y + active_kd * self.deriv_y_ema
            vz_cmd = active_kp * err_3 + active_ki * self.integral_z + active_kd * self.deriv_z_ema
            
            vx_cmd = max(min(vx_cmd, active_max_spd), -active_max_spd)
            vy_cmd = max(min(vy_cmd, active_max_spd), -active_max_spd)
            vz_cmd = max(min(vz_cmd, active_max_spd), -active_max_spd)

            if armed and mode == 'GUIDED':
                self.telemetry.send_velocity_body(vx_cmd, vy_cmd, vz_cmd)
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
        
        # Dual PID Banks
        self.kp_down = 0.5
        self.ki_down = 0.0
        self.kd_down = 0.15
        self.max_spd_down = 2.0
        
        self.kp_fwd = 1.1
        self.ki_fwd = 0.0
        self.kd_fwd = 0.1
        self.max_spd_fwd = 1.0
        
        self.manual_vx = 0.0
        self.manual_vy = 0.0
        self.manual_vz = 0.0
        self.last_manual_time = 0.0
        self.camera_mode = "DOWNWARD"
        self.area = 0.0
        self.reference_area = 0.0

    def update(self, err_x, err_y, area=0.0):
        with self.lock:
            self.err_x = err_x
            self.err_y = err_y
            self.area = area
            self.active = True
            self.last_seen = time.time()
            if self.reference_area == 0.0 and area > 0:
                self.reference_area = area

    def reset_reference(self):
        with self.lock:
            self.reference_area = 0.0

    def clear(self):
        with self.lock:
            self.active = False

    def get(self):
        with self.lock:
            return self.err_x, self.err_y, self.active, self.last_seen, self.tracking_enabled, self.manual_vx, self.manual_vy, self.manual_vz, self.camera_mode, self.area, self.reference_area
            
    def get_pid(self):
        with self.lock:
            if self.camera_mode == "DOWNWARD":
                return self.kp_down, self.ki_down, self.kd_down, self.max_spd_down
            else:
                return self.kp_fwd, self.ki_fwd, self.kd_fwd, self.max_spd_fwd
                
    def get_all_pid_raw(self):
        with self.lock:
            return (self.kp_down, self.ki_down, self.kd_down, self.max_spd_down,
                    self.kp_fwd, self.ki_fwd, self.kd_fwd, self.max_spd_fwd)

    def update_pid_params(self, kp, ki, kd, max_spd):
        with self.lock:
            if self.camera_mode == "DOWNWARD":
                self.kp_down = kp
                self.ki_down = ki
                self.kd_down = kd
                self.max_spd_down = max_spd
            else:
                self.kp_fwd = kp
                self.ki_fwd = ki
                self.kd_fwd = kd
                self.max_spd_fwd = max_spd

class TrackingTranslationBridge(Node):
    def __init__(self, shared_target, telemetry):
        supe
        
        r().__init__('tracking_translation_bridge')
        self.shared_target = shared_target
        self.telemetry = telemetry
        self.bridge = CvBridge()
        self.sub = self.create_subscription(Image, '/cam/image_raw', self.image_callback, 10)
        
        from std_msgs.msg import Empty
        self.person_pub = self.create_publisher(Empty, '/start_person', 10)
        self.mount_pub = self.create_publisher(MountControl, '/mavros/mount_control/command', 10)
        self.gimbal_pitch = -90.0
        
        self.mount_timer = self.create_timer(0.5, self.publish_mount)

        import os
        model_path = os.path.join(os.path.expanduser('~'), 'ros2_ws', 'src', 'target_tracking_sim', 'yolo_dataset', 'target_tracker_model', 'weights', 'best.pt')
        self.yolo = YOLO(model_path)
        self.yolo_classes = [0]
        self.use_yolo = True
        
        self.mil_tracker = None
        self.drawing = False
        self.start_pt = (-1, -1)
        self.current_pt = (-1, -1)
        self.new_bbox = None
        
        cv2.namedWindow('UAV Target Tracking')
        cv2.setMouseCallback('UAV Target Tracking', self.mouse_callback)
        
        def nothing(x): pass
        cv2.createTrackbar('Kp (Speed)', 'UAV Target Tracking', 10, 300, nothing)
        cv2.createTrackbar('Ki (Integral)', 'UAV Target Tracking', 0, 100, nothing)
        cv2.createTrackbar('Kd (Damping)', 'UAV Target Tracking', 15, 300, nothing)
        cv2.createTrackbar('MaxSpd (m/s)', 'UAV Target Tracking', 20, 100, nothing)
        cv2.createTrackbar('Tracking (0:Off, 1:On)', 'UAV Target Tracking', 0, 1, nothing)
        cv2.createTrackbar('Mode (0:MIL, 1:YOLO)', 'UAV Target Tracking', 1, 1, nothing)

    def publish_mount(self):
        msg_mount = MountControl()
        msg_mount.header.frame_id = 'map'
        msg_mount.mode = 2
        msg_mount.pitch = self.gimbal_pitch
        msg_mount.roll = 0.0
        msg_mount.yaw = 0.0
        self.mount_pub.publish(msg_mount)
        self.telemetry.send_mount_control(self.gimbal_pitch)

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

        raw_kp = cv2.getTrackbarPos('Kp (Speed)', 'UAV Target Tracking')
        raw_ki = cv2.getTrackbarPos('Ki (Integral)', 'UAV Target Tracking')
        raw_kd = cv2.getTrackbarPos('Kd (Damping)', 'UAV Target Tracking')
        raw_max_speed = cv2.getTrackbarPos('MaxSpd (m/s)', 'UAV Target Tracking')
        
        kp = raw_kp / 100.0
        ki = raw_ki / 100.0
        kd = raw_kd / 100.0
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
            self.shared_target.reset_reference()
        elif mode_ui == 0 and self.use_yolo:
            self.use_yolo = False
            self.shared_target.clear()
            self.shared_target.reset_reference()

        if self.new_bbox is not None:
            self.mil_tracker = cv2.TrackerMIL_create()
            self.mil_tracker.init(frame, self.new_bbox)
            self.new_bbox = None
            self.shared_target.clear()
            self.shared_target.reset_reference()
            self.get_logger().info("Manual Tracker Initialized")

        if self.drawing:
            cv2.rectangle(frame_disp, self.start_pt, self.current_pt, (0, 255, 0), 2)
            self.shared_target.clear()
            
        elif self.use_yolo:
            results = self.yolo.track(frame, persist=True, classes=self.yolo_classes, verbose=False)
            target_found = False
            if results[0].boxes.id is not None:
                boxes = results[0].boxes.xyxy.cpu().numpy().astype(int)
                areas = (boxes[:, 2] - boxes[:, 0]) * (boxes[:, 3] - boxes[:, 1])
                idx = np.argmax(areas)
                x1, y1, x2, y2 = boxes[idx]
                target_area = float(areas[idx])
                cv2.rectangle(frame_disp, (x1, y1), (x2, y2), (255, 0, 0), 2)
                obj_cx = (x1 + x2) // 2
                obj_cy = (y1 + y2) // 2
                
                err_x = obj_cx - center_x
                err_y = obj_cy - center_y
                self.shared_target.update(err_x, err_y, target_area)
                cv2.line(frame_disp, (center_x, center_y), (obj_cx, obj_cy), (0, 0, 255), 2)
                target_found = True
            
            if not target_found:
                self.shared_target.clear()
                cv2.putText(frame_disp, "YOLO: Target Lost", (15, 200), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 255), 2)

        elif self.mil_tracker is not None:
            success, box = self.mil_tracker.update(frame)
            if success:
                x, y, w, h = [int(v) for v in box]
                target_area = float(w * h)
                cv2.rectangle(frame_disp, (x, y), (x + w, y + h), (255, 0, 0), 2)
                obj_cx = x + w // 2
                obj_cy = y + h // 2
                
                err_x = obj_cx - center_x
                err_y = obj_cy - center_y
                self.shared_target.update(err_x, err_y, target_area)
                cv2.line(frame_disp, (center_x, center_y), (obj_cx, obj_cy), (0, 0, 255), 2)
            else:
                self.shared_target.clear()
                cv2.putText(frame_disp, "MIL: Tracking Lost", (15, 200), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 255), 2)
        else:
            cv2.drawMarker(frame_disp, (center_x, center_y), (0, 255, 255), cv2.MARKER_CROSS, 20, 2)
            self.shared_target.clear()

        cv2.putText(frame_disp, f"Tracker: {'YOLOv8' if self.use_yolo else 'MIL'}", (15, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 2)
        err_x, err_y, active, _, tracking_enabled, _, _, _, camera_mode, current_area, ref_area = self.shared_target.get()
        cv2.putText(frame_disp, f"Camera Mode: {camera_mode} ('G' to Toggle)", (15, 60), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 100, 255), 2)
        
        if active:
            cv2.putText(frame_disp, f"Err: ({err_x}, {err_y}) | Area: {current_area} (Ref: {ref_area})", (15, 90), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)
        if not tracking_enabled:
            cv2.putText(frame_disp, "TRACKING DISABLED ('T' to toggle)", (15, 120), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 255), 2)
            
        cv2.putText(frame_disp, f"Gimbal Pitch: {self.gimbal_pitch} deg", (15, 150), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 165, 0), 2)
        if not tracking_enabled:
            cv2.putText(frame_disp, "MANUAL CONTROL: I/K/J/L (move) +/- (alt)", (15, 180), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 0, 255), 2)
        
        cv2.imshow('UAV Target Tracking', frame_disp)
        key = cv2.waitKey(1) & 0xFF
        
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

        if key == 27:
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
            self.telemetry.send_mount_control(self.gimbal_pitch)
        elif key == ord('s') and self.gimbal_pitch > -90:
            self.gimbal_pitch -= 15.0
            self.telemetry.send_mount_control(self.gimbal_pitch)
        elif key == ord('g'):
            if self.gimbal_pitch == -90.0:
                self.gimbal_pitch = 0.0
                with self.shared_target.lock:
                    self.shared_target.camera_mode = "FORWARD"
            else:
                self.gimbal_pitch = -90.0
                with self.shared_target.lock:
                    self.shared_target.camera_mode = "DOWNWARD"
            self.shared_target.reset_reference()
            self.telemetry.send_mount_control(self.gimbal_pitch)
            self.get_logger().info(f"Toggled Camera Mode to: {self.shared_target.camera_mode}")
            
            # Update Trackbars visually to match new mode's PID
            kp, ki, kd, max_spd = self.shared_target.get_pid()
            cv2.setTrackbarPos('Kp (Speed)', 'UAV Target Tracking', int(kp * 100))
            cv2.setTrackbarPos('Ki (Integral)', 'UAV Target Tracking', int(ki * 100))
            cv2.setTrackbarPos('Kd (Damping)', 'UAV Target Tracking', int(kd * 100))
            cv2.setTrackbarPos('MaxSpd (m/s)', 'UAV Target Tracking', int(max_spd * 10))
        elif key == ord('c'):
            self.use_yolo = True
            cv2.setTrackbarPos('Mode (0:MIL, 1:YOLO)', 'UAV Target Tracking', 1)
            self.mil_tracker = None
            self.shared_target.clear()
            self.shared_target.reset_reference()

def main(args=None):
    rclpy.init(args=args)
    vehicle_state = VehicleState()
    shared_target = SharedTarget()
    
    telemetry = ArduPilotTelemetryBridge('udp:127.0.0.1:14551', vehicle_state)
    telemetry.start()
    
    engine = VelocityControlEngine(telemetry, vehicle_state, shared_target)
    engine.start()
    
    tracker_node = TrackingTranslationBridge(shared_target, telemetry)
    
    try:
        def spin_with_update():
            while rclpy.ok():
                rclpy.spin_once(tracker_node, timeout_sec=0.1)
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
