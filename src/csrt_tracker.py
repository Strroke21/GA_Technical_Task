from ctypes import alignment

import cv2
import numpy as np
from pymavlink import mavutil
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image
from geometry_msgs.msg import PoseStamped
from cv_bridge import CvBridge
import threading
import time
import math
import statistics
# -------------------------------------
# Mouse callback
# -------------------------------------
target_point = None
new_target = False
counter = 0

# CAMERA PARAMETERS ----------------------------------------------
W = 1280
H = 720
HFOV = np.deg2rad(114.6)
VFOV = np.deg2rad(92)

fx = W / (2 * np.tan(HFOV / 2))
fy = H / (2 * np.tan(VFOV / 2))

cx_img = W / 2
cy_img = H / 2

max_pitch = np.deg2rad(45)
max_roll  = np.deg2rad(45)

theta = np.deg2rad(15.0) # camera tilt angle
target_radius = 120 #meters
target_ratio = 0.9
terminal_altitude = 100
final_alt = 50
IGNORE = 65535  # MAVLink: do not change this channel
y_error_threshold = 0.6
history = []  # For distance filtering
px_error_threshold = 0.11

# Global frame (no queue)
latest_frame = None

# ================================================================
# ROS2 IMAGE SUBSCRIBER – Best Effort QoS
# ================================================================
class ImageSubscriber(Node):
    def __init__(self):
        super().__init__("image_subscriber")
        self.bridge = CvBridge()

        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            depth=1
        )

        self.subscription = self.create_subscription(
            Image,
            "/camera/image",
            self.image_callback,
            qos
        )

        self.publisher = self.create_publisher(Image, "/Target_Tracker",1)
        self.trajectory_publisher = self.create_publisher(PoseStamped, "/Target_Trajectory",1)
        self.attitude_publisher = self.create_publisher(PoseStamped, "/uav_Attitude",1)

    def image_callback(self, msg):
        global latest_frame
        latest_frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding="rgb8")

def publish_image(self, frame):
    msg = self.bridge.cv2_to_imgmsg(frame) #,encoding="rgb8")
    msg.header.stamp = self.get_clock().now().to_msg()
    msg.header.frame_id = "camera"
    self.publisher.publish(msg)

def publish_trajectory(self,vehicle):
    pos = get_local_position(vehicle)
    msg = PoseStamped()
    msg.header.stamp = self.get_clock().now().to_msg()
    msg.header.frame_id = "drone"
    msg.pose.position.x = pos[0]
    msg.pose.position.y = pos[1]
    msg.pose.position.z = pos[2]
    self.trajectory_publisher.publish(msg)

def publish_attitude(self,vehicle):
    att = vehicle.recv_match(type='ATTITUDE', blocking=True)
    msg = PoseStamped()
    msg.header.stamp = self.get_clock().now().to_msg()
    msg.header.frame_id = "drone"
    msg.pose.position.x = float(att.roll*180.0/math.pi) #attitude in degrees
    msg.pose.position.y = float(att.pitch*180.0/math.pi)
    msg.pose.position.z = float(att.yaw*180.0/math.pi)
    self.attitude_publisher.publish(msg)

def filter_distance(distance, threshold=0.5):
    global history

    history.append(distance)

    # Keep only last 5 values
    if len(history) > 5:
        history.pop(0)

    # Not enough samples yet
    if len(history) < 5:
        return distance

    median = statistics.median(history)

    # Reject outlier
    if abs(distance - median) > threshold:
        return median

    return distance
# ================================================================
# MAVLINK FUNCTIONS (unchanged)
# ================================================================
def connect(connection_string):
    vehicle = mavutil.mavlink_connection(connection_string)
    vehicle.wait_heartbeat()
    return vehicle

def enable_data_stream(vehicle, stream_rate):
    vehicle.mav.request_data_stream_send(
        vehicle.target_system,
        vehicle.target_component,
        mavutil.mavlink.MAV_DATA_STREAM_ALL,
        stream_rate, 1)

def get_rangefinder_data(vehicle):
    global rng_alt
    msg = vehicle.recv_match(type='DISTANCE_SENSOR', blocking=False)
    if msg and msg.current_distance is not None:
        rng_alt = msg.current_distance / 100.0
    return rng_alt

def get_local_position(vehicle):
    msg = vehicle.recv_match(type='LOCAL_POSITION_NED', blocking=True)
    if msg:
        return msg.x, msg.y, msg.z

def mouse_click(event, x, y, flags, param):
    global target_point, new_target
    if event == cv2.EVENT_LBUTTONDOWN:
        target_point = np.array([[x, y]], dtype=np.float32)
        new_target = True
        print(f"Target selected at: {x}, {y}")

def rc_override(vehicle,
                roll_pwm=IGNORE,
                pitch_pwm=IGNORE,
                throttle_pwm=IGNORE,
                yaw_pwm=IGNORE):
    
    vehicle.mav.rc_channels_override_send(
        vehicle.target_system,
        vehicle.target_component,
        roll_pwm,        # CH1 Roll
        pitch_pwm,       # CH2 Pitch
        throttle_pwm,    # CH3 Throttle
        yaw_pwm,         # CH4 Yaw
        IGNORE,          # CH5
        IGNORE,          # CH6
        IGNORE,          # CH7
        IGNORE           # CH8
    )

def cmd_to_rc(cmd):
    cmd = np.clip(cmd, -1, 1)
    return int(1500 + 500 * cmd)  #1000-2000

def current_alt(vehicle):
    msg = vehicle.recv_match(type='TERRAIN_REPORT', blocking=True)
    if msg:
        curr_alt = msg.current_height #in meters
        return curr_alt

def arm(vehicle):
    #arm the drone
    vehicle.mav.command_long_send(vehicle.target_system, vehicle.target_component,mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0, 1, 0, 0, 0, 0, 0, 0)
    
def VehicleMode(vehicle, mode):
    modes = ["STABILIZE","ACRO","ALT_HOLD","AUTO","GUIDED","LOITER","RTL","CIRCLE","","LAND"]
    mode_id = modes.index(mode) if mode in modes else 12
    vehicle.mav.set_mode_send(vehicle.target_system,
                              mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
                              mode_id)
    
def force_disarm(master):
    master.mav.command_long_send(
    master.target_system,
    master.target_component,
    mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
    0,          # confirmation
    0,          # param1: 0 = disarm
    21196,      # param2: force disarm magic number
    0, 0, 0, 0, 0
)

class PID:
    def __init__(self, kp, ki, kd, output_limit=None):

        self.kp = kp
        self.ki = ki
        self.kd = kd

        self.integral = 0.0
        self.prev_error = 0.0
        self.prev_time = time.time()

        self.output_limit = output_limit

    def update(self, error):

        now = time.time()
        dt = now - self.prev_time

        if dt <= 0:
            dt = 0.01

        self.integral += error * dt

        derivative = (error - self.prev_error) / dt

        output = (
            self.kp * error +
            self.ki * self.integral +
            self.kd * derivative
        )

        if self.output_limit is not None:
            output = max(-self.output_limit,
                         min(self.output_limit, output))

        self.prev_error = error
        self.prev_time = now

        return output
    
class Roll_PID:
    def __init__(self, kp, ki, kd, out_limit=1.0, i_limit=0.3, d_filter_alpha=0.2):
        self.kp, self.ki, self.kd = kp, ki, kd
        self.integral = 0.0
        self.prev_error = 0.0
        self.prev_time = None
        self.out_limit = out_limit
        self.i_limit = i_limit
        self.filtered_derivative = 0.0
        self.d_filter_alpha = d_filter_alpha

    def update(self, error, now):
        if self.prev_time is None:
            dt = 0.0
        else:
            dt = now - self.prev_time
        self.prev_time = now

        self.integral = np.clip(self.integral + error * dt, -self.i_limit, self.i_limit)

        raw_derivative = (error - self.prev_error) / dt if dt > 0 else 0.0
        self.filtered_derivative = (
            self.d_filter_alpha * raw_derivative
            + (1 - self.d_filter_alpha) * self.filtered_derivative
        )
        self.prev_error = error

        out = self.kp * error + self.ki * self.integral + self.kd * self.filtered_derivative
        return np.clip(out, -self.out_limit, self.out_limit)


def landing_controller(horizontal_dist, alt, start_h_dist, start_alt):

    # Fraction of horizontal distance remaining
    ratio = horizontal_dist / max(start_h_dist, 1.0)

    ratio = max(0.0, min(1.0, ratio))

    # Desired altitude follows the same ratio
    desired_alt = start_alt * ratio

    # Altitude error
    error = alt - desired_alt

    # Pitch
    pitch_pwm = int(1050 + 150 * ratio)

    # Throttle
    Kp = 15
    throttle_pwm = int(1500 - Kp * error)

    # Limits
    pitch_pwm = max(1050, min(1200, pitch_pwm))
    throttle_pwm = max(1050, min(1500, throttle_pwm))

    return pitch_pwm, throttle_pwm

def yaw_controller(error_x,kp,deadband=0.03,trim=1500,min_pwm=1100,max_pwm=1900):

    # Deadband
    if abs(error_x) < deadband:
        return trim

    pwm = trim + kp * error_x

    return int(max(min_pwm, min(max_pwm, pwm)))
    

class ClimbRateEstimator:
    def __init__(self, alpha=0.3):
        """
        alpha: low-pass filter coefficient (0-1). Lower = smoother but laggier.
        """
        self.alpha = alpha
        self.prev_alt = None
        self.prev_time = None
        self.filtered_rate = 0.0

    def update(self, alt, now):
        if self.prev_alt is None:
            self.prev_alt = alt
            self.prev_time = now
            return 0.0

        dt = now - self.prev_time
        if dt <= 0:
            return self.filtered_rate  # guard against duplicate timestamps

        raw_rate = (alt - self.prev_alt) / dt  # m/s, positive = climbing

        # exponential low-pass filter
        self.filtered_rate = self.alpha * raw_rate + (1 - self.alpha) * self.filtered_rate

        self.prev_alt = alt
        self.prev_time = now
        return self.filtered_rate
    
class VelocityEstimator:
    def __init__(self, alpha=0.3):
        """
        alpha: low-pass filter coefficient (0-1). Lower = smoother but laggier.
        """
        self.alpha = alpha
        self.prev_vel = None
        self.prev_time = None
        self.filtered_rate = 0.0

    def update(self, alt, now):
        if self.prev_vel is None:
            self.prev_vel = alt
            self.prev_time = now
            return 0.0

        dt = now - self.prev_time
        if dt <= 0:
            return self.filtered_rate  # guard against duplicate timestamps

        raw_rate = (alt - self.prev_vel) / dt  # m/s, positive = climbing

        # exponential low-pass filter
        self.filtered_rate = self.alpha * raw_rate + (1 - self.alpha) * self.filtered_rate

        self.prev_vel = alt
        self.prev_time = now
        return self.filtered_rate
    
pitch_pid = PID(kp=10, ki=2.5, kd=18, output_limit=500)
throttle_pid = PID(kp=10, ki=0.3, kd=1.5, output_limit=150)
roll_pid = Roll_PID(kp=0.25, ki=0.3, kd=0.8, out_limit=0.9, i_limit=0.5, d_filter_alpha=0.1)

# ================================================================
# MAIN TRACKER LOOP (CSRT)
# ================================================================
def main():
    vehicle = connect('tcp:127.0.0.1:5772')
    enable_data_stream(vehicle, 100)

    # ---- ROS2 SETUP ----
    rclpy.init()
    node = ImageSubscriber()

    ros_thread = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    ros_thread.start()

    global latest_frame
    print("Waiting for /camera/image ...")
    while latest_frame is None:
        pass

    cv2.namedWindow("Tracker")
    cv2.setMouseCallback("Tracker", mouse_click)

    global target_point, new_target

    tracker = None
    tracking = False

    ROI_SIZE = 25       # Initial tracking window (pixels)
    climb_estimator = ClimbRateEstimator(alpha=0.5)
    velocity_estimator = VelocityEstimator(alpha=0.5)
    tracking_counter = 0 #essential for starting distance and altitude for landing controller

    while rclpy.ok():

        if latest_frame is None:
            continue

        frame = latest_frame.copy()

        alt = current_alt(vehicle)

        # ---------------------------------------------------------
        # Initialize tracker after mouse click
        # ---------------------------------------------------------
        if new_target:
            cx, cy = target_point.astype(int).ravel()

            x = max(0, cx - ROI_SIZE // 2)
            y = max(0, cy - ROI_SIZE // 2)

            w = min(ROI_SIZE, frame.shape[1] - x)
            h = min(ROI_SIZE, frame.shape[0] - y)

            tracker = cv2.TrackerCSRT_create()
            tracker.init(frame, (x, y, w, h))

            tracking = True
            new_target = False

        # ---------------------------------------------------------
        # Update tracker
        # ---------------------------------------------------------
        if tracking:

            success, bbox = tracker.update(frame)

            if success:

                x, y, w, h = [int(v) for v in bbox]
                cx = (x + w // 2) 
                cy = y + h // 2

                # Draw bounding box
                cv2.rectangle(frame,(x, y),(x + w, y + h),(0, 255, 0), 2)

                # Crosshair
                size_x = 100
                size_y = 75

                cv2.line(frame,(cx - size_x, cy),(cx + size_x, cy),(255, 0, 255), 1)

                cv2.line(frame,(cx, cy - size_y),(cx, cy + size_y),(255, 0, 255), 1)
                # -------------------------------------------------
                # Forward 45 degree camera
                # -------------------------------------------------
                curr_mode = vehicle.flightmode
                print(f"vehicle mode: {curr_mode}")

                error_x = (cx - cx_img) / cx_img
                error_y = (cy - cy_img) / cy_img
                print(f"error_x: {error_x:.3f}, error_y: {error_y:.3f}")

                x_angle = math.atan2((cx - cx_img), fx)
                y_angle = math.atan2((cy - cy_img), fy)
                drone_pitch = vehicle.recv_match(type='ATTITUDE', blocking=True).pitch

                #effective vertical error
                theta2 = theta + y_angle - drone_pitch #theta (positive is downward tilt of camera) + y_angle (from image positive is downward) - drone_pitch (positive is nose up)
                slant_dist = (alt* math.sqrt(1.0 + math.tan(x_angle)**2)/ math.sin(theta2)) #1 is added to avoid division by zero when x_angle is 0.0 (target is in center of image)
                horizontal_dist = filter_distance(slant_dist * math.cos(theta2))
                now = time.time()
                roll_cmd = roll_pid.update(error_x,now)
                current_climb_rate = climb_estimator.update(alt, now)
                current_forward_speed = velocity_estimator.update(horizontal_dist, now)
                rc_roll = cmd_to_rc(roll_cmd)
                rc_yaw = int(yaw_controller(error_x,kp=350)*0.99)
                tracking_counter += 1
                if tracking_counter==1:
                    start_h_dist = horizontal_dist
                    start_alt = alt
                rc_pitch, rc_throttle = landing_controller(horizontal_dist, alt, start_h_dist, start_alt)

                print(f"Normal Distance: {slant_dist:.2f} m Horizontal Distance: {horizontal_dist:.2f} m Forward Speed: {abs(current_forward_speed):.2f} m/s climb rate: {current_climb_rate:.2f} m/s.")
                print(f"RC Roll={rc_roll}, Pitch={rc_pitch}, Throttle={rc_throttle}, Altitude={alt:.2f} m Yaw: {rc_yaw} Distance to Target: {abs(horizontal_dist):.2f} m")
                
                if (abs(error_x) > px_error_threshold) and (alt>terminal_altitude) :

                    rc_override(vehicle,pitch_pwm=rc_pitch,throttle_pwm=rc_throttle,yaw_pwm=rc_yaw,roll_pwm=rc_roll)
                    print("roll & yaw alignment!!!")
                                
                if (abs(error_x)< px_error_threshold) and (alt>terminal_altitude):
                    rc_override(vehicle,pitch_pwm=rc_pitch,throttle_pwm=rc_throttle,yaw_pwm=rc_yaw,roll_pwm=rc_roll)
                    print("Target Locked!!! descending...")

                if alt<= terminal_altitude:
                    error_x = (cx - cx_img) / cx_img + 0.1 #current horizontal error in proximity
                    roll_pid2 = Roll_PID(kp=0.1, ki=0, kd=0.5, out_limit=0.2, i_limit=0, d_filter_alpha=0.2)
                    roll_cmd2 = roll_pid2.update(error_x,now)
                    rc_roll2 = cmd_to_rc(roll_cmd2)
                    rc_override(vehicle,pitch_pwm=rc_pitch,throttle_pwm=rc_throttle,roll_pwm=rc_roll2)
                    print("terminal Guidance mode!!!")
                
                publish_image(node, frame) #image tracker
                publish_trajectory(node, vehicle) #publish trajectory   
                publish_attitude(node, vehicle) #publish attitude
                        
            else:
                tracking = False
                tracker = None
                tracking_counter = 0
                print("Tracking lost")


        cv2.imshow("Tracker", frame)
        publish_image(node, frame)

        if cv2.waitKey(1) & 0xFF == ord('q'):
            break

    rclpy.shutdown()
    cv2.destroyAllWindows()

if __name__ == "__main__":
    main()