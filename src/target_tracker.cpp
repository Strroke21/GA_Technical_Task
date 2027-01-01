// C++ (rclcpp) copy of the Python target tracker.
// Same order of statements, same constants, same formulas, same prints and
// the same MAVLink messages as the Python script. The only C++-side helpers
// are the small pieces that stand in for pymavlink / numpy / statistics.

#include <ardupilotmega/mavlink.h>

#include <arpa/inet.h>
#include <netdb.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <fcntl.h>
#include <sys/select.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <map>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>
#include <tuple>
#include <utility>
#include <vector>

#include <opencv2/core.hpp>
#include <opencv2/highgui.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/tracking.hpp>

#include <cv_bridge/cv_bridge.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>

// ================================================================
// Small stand-ins for Python built-ins / numpy
// ================================================================
static double deg2rad(double deg) { return deg * (M_PI / 180.0); }  // np.deg2rad

static double np_clip(double v, double lo, double hi) {  // np.clip
  return std::min(std::max(v, lo), hi);
}

// int(float): truncates toward zero and, like Python, stops the program on NaN / inf
static long long py_int(double v) {
  if (std::isnan(v)) throw std::domain_error("ValueError: cannot convert float NaN to integer");
  if (std::isinf(v)) throw std::overflow_error("OverflowError: cannot convert float infinity to integer");
  return static_cast<long long>(v);
}

static double time_time() {  // time.time()
  return std::chrono::duration<double>(std::chrono::system_clock::now().time_since_epoch()).count();
}

// ================================================================
// pymavlink stand-in: mavutil.mavlink_connection('tcp:host:port')
// Single socket read by the calling thread, exactly like mavutil:
//   recv_match(type, blocking=True) throws away every other message
//   until the wanted one arrives.
// ================================================================
// Flight mode names, same tables as pymavlink (AP_MAV_TYPE_MODE_MAP)
static const char *ap_mode_name(uint8_t mav_type, uint32_t custom_mode) {
  switch (mav_type) {
    case 2:
    case 3:
    case 4:
    case 13:
    case 14:
    case 15:
    case 29:
    case 35:
      switch (custom_mode) {
        case 0: return "STABILIZE";
        case 1: return "ACRO";
        case 2: return "ALT_HOLD";
        case 3: return "AUTO";
        case 4: return "GUIDED";
        case 5: return "LOITER";
        case 6: return "RTL";
        case 7: return "CIRCLE";
        case 8: return "POSITION";
        case 9: return "LAND";
        case 10: return "OF_LOITER";
        case 11: return "DRIFT";
        case 13: return "SPORT";
        case 14: return "FLIP";
        case 15: return "AUTOTUNE";
        case 16: return "POSHOLD";
        case 17: return "BRAKE";
        case 18: return "THROW";
        case 19: return "AVOID_ADSB";
        case 20: return "GUIDED_NOGPS";
        case 21: return "SMART_RTL";
        case 22: return "FLOWHOLD";
        case 23: return "FOLLOW";
        case 24: return "ZIGZAG";
        case 25: return "SYSTEMID";
        case 26: return "AUTOROTATE";
        case 27: return "AUTO_RTL";
        case 28: return "TURTLE";
        case 29: return "RATE_ACRO";
        default: return nullptr;
      }
    case 1:
    case 19:
    case 20:
    case 21:
      switch (custom_mode) {
        case 0: return "MANUAL";
        case 1: return "CIRCLE";
        case 2: return "STABILIZE";
        case 3: return "TRAINING";
        case 4: return "ACRO";
        case 5: return "FBWA";
        case 6: return "FBWB";
        case 7: return "CRUISE";
        case 8: return "AUTOTUNE";
        case 10: return "AUTO";
        case 11: return "RTL";
        case 12: return "LOITER";
        case 13: return "TAKEOFF";
        case 14: return "AVOID_ADSB";
        case 15: return "GUIDED";
        case 16: return "INITIALISING";
        case 17: return "QSTABILIZE";
        case 18: return "QHOVER";
        case 19: return "QLOITER";
        case 20: return "QLAND";
        case 21: return "QRTL";
        case 22: return "QAUTOTUNE";
        case 23: return "QACRO";
        case 24: return "THERMAL";
        case 25: return "LOITERALTQLAND";
        case 26: return "AUTOLAND";
        default: return nullptr;
      }
    case 10:
    case 11:
      switch (custom_mode) {
        case 0: return "MANUAL";
        case 1: return "ACRO";
        case 2: return "LEARNING";
        case 3: return "STEERING";
        case 4: return "HOLD";
        case 5: return "LOITER";
        case 6: return "FOLLOW";
        case 7: return "SIMPLE";
        case 8: return "DOCK";
        case 9: return "CIRCLE";
        case 10: return "AUTO";
        case 11: return "RTL";
        case 12: return "SMART_RTL";
        case 15: return "GUIDED";
        case 16: return "INITIALISING";
        default: return nullptr;
      }
    case 5:
      switch (custom_mode) {
        case 0: return "MANUAL";
        case 1: return "STOP";
        case 2: return "SCAN";
        case 4: return "GUIDED";
        case 10: return "AUTO";
        case 16: return "INITIALISING";
        default: return nullptr;
      }
    case 12:
      switch (custom_mode) {
        case 0: return "STABILIZE";
        case 1: return "ACRO";
        case 2: return "ALT_HOLD";
        case 3: return "AUTO";
        case 4: return "GUIDED";
        case 7: return "CIRCLE";
        case 9: return "SURFACE";
        case 16: return "POSHOLD";
        case 19: return "MANUAL";
        default: return nullptr;
      }
    case 7:
      switch (custom_mode) {
        case 0: return "LAND";
        case 1: return "MANUAL";
        case 2: return "VELOCITY";
        case 3: return "LOITER";
        case 4: return "RTL";
        case 5: return "AUTO";
        case 6: return "HOLD";
        default: return nullptr;
      }
    default: return nullptr;
  }
}

class MavlinkConnection {
 public:
  explicit MavlinkConnection(const std::string &device) {
    if (device.rfind("tcp:", 0) != 0) throw std::invalid_argument("only tcp:host:port is supported");
    const std::string rest = device.substr(4);
    const auto colon = rest.find(':');
    if (colon == std::string::npos || rest.find(':', colon + 1) != std::string::npos)
      throw std::invalid_argument("TCP ports must be specified as host:port");
    const std::string host = rest.substr(0, colon);
    const std::string port = rest.substr(colon + 1);

    // mavtcp.do_connect(): retries=3, one second between attempts
    int retries = 3;
    while (retries >= 0) {
      retries -= 1;
      std::string error;
      if (try_connect(host, port, error)) break;
      if (retries == 0) throw std::runtime_error(error);
      std::printf("%s sleeping\n", error.c_str());
      std::fflush(stdout);
      std::this_thread::sleep_for(std::chrono::seconds(1));
    }
    ::fcntl(fd_, F_SETFL, ::fcntl(fd_, F_GETFL, 0) | O_NONBLOCK);
    ::fcntl(fd_, F_SETFD, FD_CLOEXEC);
    int one = 1;
    ::setsockopt(fd_, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one));

    // pymavlink sends MAVLink 1 unless MAVLINK20 is set or the vehicle talks MAVLink 2
    if (std::getenv("MAVLINK20") == nullptr)
      mavlink_get_channel_status(MAVLINK_COMM_0)->flags |= MAVLINK_STATUS_FLAG_OUT_MAVLINK1;
    else
      mavlink2_ = true;
  }

  ~MavlinkConnection() {
    if (fd_ >= 0) ::close(fd_);
  }
  MavlinkConnection(const MavlinkConnection &) = delete;
  MavlinkConnection &operator=(const MavlinkConnection &) = delete;

  // vehicle.target_system / vehicle.target_component / vehicle.flightmode
  uint8_t target_system() const { return sysid_; }
  uint8_t target_component() const { return 0; }  // mavutil never changes this from 0
  std::string flightmode() const {
    const auto it = flightmode_.find(sysid_);
    return it == flightmode_.end() ? std::string("UNKNOWN") : it->second;
  }
  static constexpr uint8_t source_system = 255;
  static constexpr uint8_t source_component = 0;

  // vehicle.wait_heartbeat()
  void wait_heartbeat() {
    mavlink_message_t msg;
    recv_match(MAVLINK_MSG_ID_HEARTBEAT, true, msg);
  }

  // vehicle.recv_match(type=..., blocking=...)  -> false means "None"
  bool recv_match(uint32_t type, bool blocking, mavlink_message_t &msg) {
    while (true) {
      if (!recv_msg(msg)) {
        if (blocking) {
          select(0.05);
          continue;
        }
        return false;
      }
      if (msg.msgid != type) continue;
      return true;
    }
  }

  // vehicle.mav.<message>_send(...)
  void write(const mavlink_message_t &msg) {
    uint8_t buf[MAVLINK_MAX_PACKET_LEN];
    const uint16_t len = mavlink_msg_to_send_buffer(buf, &msg);
    (void)!::send(fd_, buf, len, MSG_NOSIGNAL);
  }

 private:
  bool try_connect(const std::string &host, const std::string &port, std::string &error) {
    addrinfo hints{};
    hints.ai_family = AF_INET;
    hints.ai_socktype = SOCK_STREAM;
    addrinfo *res = nullptr;
    const int rc = ::getaddrinfo(host.c_str(), port.c_str(), &hints, &res);
    if (rc != 0 || res == nullptr) {
      error = std::string("[Errno ") + std::to_string(rc) + "] " + ::gai_strerror(rc);
      return false;
    }
    if (fd_ < 0) fd_ = ::socket(AF_INET, SOCK_STREAM, 0);
    const bool ok = ::connect(fd_, res->ai_addr, res->ai_addrlen) == 0;
    if (!ok) error = std::string("[Errno ") + std::to_string(errno) + "] " + std::strerror(errno);
    ::freeaddrinfo(res);
    return ok;
  }

  void select(double timeout) {
    fd_set rin;
    FD_ZERO(&rin);
    FD_SET(fd_, &rin);
    timeval tv;
    tv.tv_sec = static_cast<long>(timeout);
    tv.tv_usec = static_cast<long>((timeout - static_cast<double>(tv.tv_sec)) * 1e6);
    ::select(fd_ + 1, &rin, nullptr, nullptr, &tv);
  }

  // mavtcp.recv(): returns the number of new bytes (0 = nothing waiting)
  size_t recv() {
    const ssize_t n = ::recv(fd_, buf_, sizeof(buf_), 0);
    if (n < 0) {
      if (errno == EAGAIN || errno == EWOULDBLOCK) return 0;
      if (errno == ECONNRESET || errno == EPIPE) {
        std::printf("Connection reset or closed by peer on TCP socket\n");
        std::fflush(stdout);
      }
      throw std::runtime_error(std::string("socket error: ") + std::strerror(errno));
    }
    if (n == 0) {
      std::printf("EOF on TCP socket\n");
      std::fflush(stdout);
      return 0;
    }
    pos_ = 0;
    len_ = static_cast<size_t>(n);
    if (first_byte_) auto_mavlink_version(buf_[0]);
    return len_;
  }

  void auto_mavlink_version(uint8_t magic) {
    if (magic != 254 && magic != 253) return;
    first_byte_ = false;
    if (!mavlink2_ && magic == 253) {
      mavlink2_ = true;
      mavlink_get_channel_status(MAVLINK_COMM_0)->flags &= static_cast<uint8_t>(~MAVLINK_STATUS_FLAG_OUT_MAVLINK1);
    }
  }

  // mavfile.recv_msg()
  bool recv_msg(mavlink_message_t &msg) {
    while (true) {
      while (pos_ < len_) {
        if (mavlink_parse_char(MAVLINK_COMM_0, buf_[pos_++], &msg, &status_)) {
          post_message(msg);
          return true;
        }
      }
      if (recv() == 0) return false;
    }
  }

  // mavfile.post_message(): lock onto the first vehicle heartbeat, keep the flight mode name
  void post_message(const mavlink_message_t &msg) {
    if (msg.msgid != MAVLINK_MSG_ID_HEARTBEAT) return;
    mavlink_heartbeat_t hb;
    mavlink_msg_heartbeat_decode(&msg, &hb);
    // probably_vehicle_heartbeat()
    if (msg.compid == MAV_COMP_ID_GIMBAL) return;
    if (hb.type == MAV_TYPE_GCS || hb.type == MAV_TYPE_GIMBAL || hb.type == MAV_TYPE_ADSB ||
        hb.type == MAV_TYPE_ONBOARD_CONTROLLER)
      return;
    if (hb.autopilot == MAV_AUTOPILOT_INVALID) return;
    if (sysid_ == 0) sysid_ = msg.sysid;
    flightmode_[msg.sysid] = mode_string_v10(hb);
  }

  static std::string mode_string_v10(const mavlink_heartbeat_t &hb) {
    char text[32];
    if (!(hb.base_mode & MAV_MODE_FLAG_CUSTOM_MODE_ENABLED)) {
      std::snprintf(text, sizeof(text), "Mode(0x%08x)", static_cast<unsigned>(hb.base_mode));
      return text;
    }
    const char *name = ap_mode_name(hb.type, hb.custom_mode);
    if (name != nullptr) return name;
    std::snprintf(text, sizeof(text), "Mode(%u)", static_cast<unsigned>(hb.custom_mode));
    return text;
  }

  int fd_ = -1;
  uint8_t buf_[4096];
  size_t pos_ = 0, len_ = 0;
  bool first_byte_ = true;
  bool mavlink2_ = false;
  mavlink_status_t status_{};
  uint8_t sysid_ = 0;
  std::map<uint8_t, std::string> flightmode_;
};

// -------------------------------------
// Mouse callback
// -------------------------------------
cv::Point2f target_point;  // target_point = None
bool new_target = false;
int counter = 0;

// CAMERA PARAMETERS ----------------------------------------------
const int W = 1280;
const int H = 720;
const double HFOV = deg2rad(114.6);
const double VFOV = deg2rad(92);

const double fx = W / (2 * std::tan(HFOV / 2));
const double fy = H / (2 * std::tan(VFOV / 2));

const double cx_img = W / 2.0;
const double cy_img = H / 2.0;

const double max_pitch = deg2rad(45);
const double max_roll = deg2rad(45);

const double theta = deg2rad(15.0);  // camera tilt angle
const int target_radius = 120;       // meters
const double target_ratio = 0.9;
const int terminal_altitude = 100;
const int final_alt = 50;
const int IGNORE = 65535;  // MAVLink: do not change this channel
const double y_error_threshold = 0.6;
std::vector<double> history;  // For distance filtering
const double px_error_threshold = 0.11;

// Global frame (no queue)
cv::Mat latest_frame;          // empty == None
std::mutex latest_frame_mutex; // C++ needs a lock where Python has the GIL

static bool latest_frame_is_none() {
  std::lock_guard<std::mutex> lock(latest_frame_mutex);
  return latest_frame.empty();
}

double rng_alt = 0.0;  // "global rng_alt" in get_rangefinder_data

// ================================================================
// ROS2 IMAGE SUBSCRIBER - Best Effort QoS
// ================================================================
class ImageSubscriber : public rclcpp::Node {
 public:
  ImageSubscriber() : Node("image_subscriber") {
    rclcpp::QoS qos(1);  // depth=1
    qos.best_effort();   // reliability=BEST_EFFORT

    subscription = this->create_subscription<sensor_msgs::msg::Image>(
        "/camera/image", qos, std::bind(&ImageSubscriber::image_callback, this, std::placeholders::_1));

    publisher = this->create_publisher<sensor_msgs::msg::Image>("/Target_Tracker", 1);
    trajectory_publisher = this->create_publisher<geometry_msgs::msg::PoseStamped>("/Target_Trajectory", 1);
  }

  void image_callback(const sensor_msgs::msg::Image::ConstSharedPtr msg) {
    cv::Mat frame = cv_bridge::toCvCopy(msg, "rgb8")->image;
    std::lock_guard<std::mutex> lock(latest_frame_mutex);
    latest_frame = frame;
  }

  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr subscription;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr publisher;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr trajectory_publisher;
};

std::tuple<double, double, double> get_local_position(MavlinkConnection &vehicle);

void publish_image(ImageSubscriber &self, const cv::Mat &frame) {
  // bridge.cv2_to_imgmsg(frame) without an encoding -> "8UC3"
  sensor_msgs::msg::Image::SharedPtr msg = cv_bridge::CvImage(std_msgs::msg::Header(), "8UC3", frame).toImageMsg();
  msg->header.stamp = self.get_clock()->now();
  msg->header.frame_id = "camera";
  self.publisher->publish(*msg);
}

void publish_trajectory(ImageSubscriber &self, MavlinkConnection &vehicle) {
  const auto pos = get_local_position(vehicle);
  geometry_msgs::msg::PoseStamped msg;
  msg.header.stamp = self.get_clock()->now();
  msg.header.frame_id = "drone";
  msg.pose.position.x = std::get<0>(pos);
  msg.pose.position.y = std::get<1>(pos);
  msg.pose.position.z = std::get<2>(pos);
  self.trajectory_publisher->publish(msg);
}

double filter_distance(double distance, double threshold = 0.5) {
  history.push_back(distance);

  // Keep only last 5 values
  if (history.size() > 5) history.erase(history.begin());

  // Not enough samples yet
  if (history.size() < 5) return distance;

  std::vector<double> sorted = history;  // statistics.median
  std::sort(sorted.begin(), sorted.end());
  const double median = sorted[2];

  // Reject outlier
  if (std::abs(distance - median) > threshold) return median;

  return distance;
}

// ================================================================
// MAVLINK FUNCTIONS (unchanged)
// ================================================================
std::unique_ptr<MavlinkConnection> connect(const std::string &connection_string) {
  auto vehicle = std::make_unique<MavlinkConnection>(connection_string);
  vehicle->wait_heartbeat();
  return vehicle;
}

void enable_data_stream(MavlinkConnection &vehicle, int stream_rate) {
  mavlink_message_t msg;
  mavlink_msg_request_data_stream_pack_chan(
      MavlinkConnection::source_system, MavlinkConnection::source_component, MAVLINK_COMM_0, &msg,
      vehicle.target_system(), vehicle.target_component(), MAV_DATA_STREAM_ALL,
      static_cast<uint16_t>(stream_rate), 1);
  vehicle.write(msg);
}

double get_rangefinder_data(MavlinkConnection &vehicle) {
  mavlink_message_t msg;
  if (vehicle.recv_match(MAVLINK_MSG_ID_DISTANCE_SENSOR, false, msg)) {
    rng_alt = mavlink_msg_distance_sensor_get_current_distance(&msg) / 100.0;
  }
  return rng_alt;
}

std::tuple<double, double, double> get_local_position(MavlinkConnection &vehicle) {
  mavlink_message_t msg;
  vehicle.recv_match(MAVLINK_MSG_ID_LOCAL_POSITION_NED, true, msg);
  return {mavlink_msg_local_position_ned_get_x(&msg), mavlink_msg_local_position_ned_get_y(&msg),
          mavlink_msg_local_position_ned_get_z(&msg)};
}

void mouse_click(int event, int x, int y, int /*flags*/, void * /*param*/) {
  if (event == cv::EVENT_LBUTTONDOWN) {
    target_point = cv::Point2f(static_cast<float>(x), static_cast<float>(y));
    new_target = true;
    std::printf("Target selected at: %d, %d\n", x, y);
  }
}

void rc_override(MavlinkConnection &vehicle, int roll_pwm = IGNORE, int pitch_pwm = IGNORE,
                 int throttle_pwm = IGNORE, int yaw_pwm = IGNORE) {
  mavlink_message_t msg;
  mavlink_msg_rc_channels_override_pack_chan(
      MavlinkConnection::source_system, MavlinkConnection::source_component, MAVLINK_COMM_0, &msg,
      vehicle.target_system(), vehicle.target_component(),
      static_cast<uint16_t>(roll_pwm),      // CH1 Roll
      static_cast<uint16_t>(pitch_pwm),     // CH2 Pitch
      static_cast<uint16_t>(throttle_pwm),  // CH3 Throttle
      static_cast<uint16_t>(yaw_pwm),       // CH4 Yaw
      IGNORE,                               // CH5
      IGNORE,                               // CH6
      IGNORE,                               // CH7
      IGNORE,                               // CH8
      0, 0, 0, 0, 0, 0, 0, 0, 0, 0);        // CH9-18: not given in Python -> pymavlink default 0
  vehicle.write(msg);
}

int cmd_to_rc(double cmd) {
  cmd = np_clip(cmd, -1, 1);
  return static_cast<int>(py_int(1500 + 500 * cmd));  // 1000-2000
}

double current_alt(MavlinkConnection &vehicle) {
  mavlink_message_t msg;
  vehicle.recv_match(MAVLINK_MSG_ID_TERRAIN_REPORT, true, msg);
  const double curr_alt = mavlink_msg_terrain_report_get_current_height(&msg);  // in meters
  return curr_alt;
}

void arm(MavlinkConnection &vehicle) {
  // arm the drone
  mavlink_message_t msg;
  mavlink_msg_command_long_pack_chan(MavlinkConnection::source_system, MavlinkConnection::source_component,
                                     MAVLINK_COMM_0, &msg, vehicle.target_system(), vehicle.target_component(),
                                     MAV_CMD_COMPONENT_ARM_DISARM, 0, 1, 0, 0, 0, 0, 0, 0);
  vehicle.write(msg);
}

void VehicleMode(MavlinkConnection &vehicle, const std::string &mode) {
  const std::vector<std::string> modes = {"STABILIZE", "ACRO", "ALT_HOLD", "AUTO", "GUIDED",
                                          "LOITER",    "RTL",  "CIRCLE",   "",     "LAND"};
  const auto it = std::find(modes.begin(), modes.end(), mode);
  const uint32_t mode_id = it != modes.end() ? static_cast<uint32_t>(it - modes.begin()) : 12;
  mavlink_message_t msg;
  mavlink_msg_set_mode_pack_chan(MavlinkConnection::source_system, MavlinkConnection::source_component,
                                 MAVLINK_COMM_0, &msg, vehicle.target_system(),
                                 MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, mode_id);
  vehicle.write(msg);
}

void force_disarm(MavlinkConnection &master) {
  mavlink_message_t msg;
  mavlink_msg_command_long_pack_chan(MavlinkConnection::source_system, MavlinkConnection::source_component,
                                     MAVLINK_COMM_0, &msg, master.target_system(), master.target_component(),
                                     MAV_CMD_COMPONENT_ARM_DISARM,
                                     0,      // confirmation
                                     0,      // param1: 0 = disarm
                                     21196,  // param2: force disarm magic number
                                     0, 0, 0, 0, 0);
  master.write(msg);
}

class PID {
 public:
  PID(double kp, double ki, double kd, double output_limit)
      : kp(kp), ki(ki), kd(kd), prev_time(time_time()), output_limit(output_limit), has_output_limit(true) {}
  PID(double kp, double ki, double kd) : kp(kp), ki(ki), kd(kd), prev_time(time_time()) {}

  double update(double error) {
    const double now = time_time();
    double dt = now - prev_time;

    if (dt <= 0) dt = 0.01;

    integral += error * dt;

    const double derivative = (error - prev_error) / dt;

    double output = (kp * error + ki * integral + kd * derivative);

    if (has_output_limit) output = std::max(-output_limit, std::min(output_limit, output));

    prev_error = error;
    prev_time = now;

    return output;
  }

  double kp, ki, kd;
  double integral = 0.0;
  double prev_error = 0.0;
  double prev_time;
  double output_limit = 0.0;
  bool has_output_limit = false;  // output_limit=None
};

class Roll_PID {
 public:
  Roll_PID(double kp, double ki, double kd, double out_limit = 1.0, double i_limit = 0.3,
           double d_filter_alpha = 0.2)
      : kp(kp), ki(ki), kd(kd), out_limit(out_limit), i_limit(i_limit), d_filter_alpha(d_filter_alpha) {}

  double update(double error, double now) {
    double dt;
    if (!has_prev_time)
      dt = 0.0;
    else
      dt = now - prev_time;
    prev_time = now;
    has_prev_time = true;

    integral = np_clip(integral + error * dt, -i_limit, i_limit);

    const double raw_derivative = dt > 0 ? (error - prev_error) / dt : 0.0;
    filtered_derivative = (d_filter_alpha * raw_derivative + (1 - d_filter_alpha) * filtered_derivative);
    prev_error = error;

    const double out = kp * error + ki * integral + kd * filtered_derivative;
    return np_clip(out, -out_limit, out_limit);
  }

  double kp, ki, kd;
  double integral = 0.0;
  double prev_error = 0.0;
  double prev_time = 0.0;
  bool has_prev_time = false;  // prev_time = None
  double out_limit;
  double i_limit;
  double filtered_derivative = 0.0;
  double d_filter_alpha;
};

std::pair<int, int> landing_controller(double horizontal_dist, double alt, double start_h_dist, double start_alt) {
  // Fraction of horizontal distance remaining
  double ratio = horizontal_dist / std::max(start_h_dist, 1.0);

  ratio = std::max(0.0, std::min(1.0, ratio));

  // Desired altitude follows the same ratio
  const double desired_alt = start_alt * ratio;

  // Altitude error
  const double error = alt - desired_alt;

  // Pitch
  long long pitch_pwm = py_int(1050 + 150 * ratio);

  // Throttle
  const int Kp = 15;
  long long throttle_pwm = py_int(1500 - Kp * error);

  // Limits
  pitch_pwm = std::max(1050LL, std::min(1200LL, pitch_pwm));
  throttle_pwm = std::max(1050LL, std::min(1500LL, throttle_pwm));

  return {static_cast<int>(pitch_pwm), static_cast<int>(throttle_pwm)};
}

int yaw_controller(double error_x, double kp, double deadband = 0.03, int trim = 1500, int min_pwm = 1100,
                   int max_pwm = 1900) {
  // Deadband
  if (std::abs(error_x) < deadband) return trim;

  const double pwm = trim + kp * error_x;

  return static_cast<int>(py_int(std::max<double>(min_pwm, std::min<double>(max_pwm, pwm))));
}

class ClimbRateEstimator {
 public:
  // alpha: low-pass filter coefficient (0-1). Lower = smoother but laggier.
  explicit ClimbRateEstimator(double alpha = 0.3) : alpha(alpha) {}

  double update(double alt, double now) {
    if (!has_prev) {
      prev_alt = alt;
      prev_time = now;
      has_prev = true;
      return 0.0;
    }

    const double dt = now - prev_time;
    if (dt <= 0) return filtered_rate;  // guard against duplicate timestamps

    const double raw_rate = (alt - prev_alt) / dt;  // m/s, positive = climbing

    // exponential low-pass filter
    filtered_rate = alpha * raw_rate + (1 - alpha) * filtered_rate;

    prev_alt = alt;
    prev_time = now;
    return filtered_rate;
  }

  double alpha;
  double prev_alt = 0.0;
  double prev_time = 0.0;
  bool has_prev = false;  // prev_alt = None
  double filtered_rate = 0.0;
};

class VelocityEstimator {
 public:
  // alpha: low-pass filter coefficient (0-1). Lower = smoother but laggier.
  explicit VelocityEstimator(double alpha = 0.3) : alpha(alpha) {}

  double update(double alt, double now) {
    if (!has_prev) {
      prev_vel = alt;
      prev_time = now;
      has_prev = true;
      return 0.0;
    }

    const double dt = now - prev_time;
    if (dt <= 0) return filtered_rate;  // guard against duplicate timestamps

    const double raw_rate = (alt - prev_vel) / dt;  // m/s, positive = climbing

    // exponential low-pass filter
    filtered_rate = alpha * raw_rate + (1 - alpha) * filtered_rate;

    prev_vel = alt;
    prev_time = now;
    return filtered_rate;
  }

  double alpha;
  double prev_vel = 0.0;
  double prev_time = 0.0;
  bool has_prev = false;  // prev_vel = None
  double filtered_rate = 0.0;
};

PID pitch_pid(10, 2.5, 18, 500);
PID throttle_pid(10, 0.3, 1.5, 150);
Roll_PID roll_pid(0.25, 0.3, 0.8, 0.9, 0.5, 0.1);

// ================================================================
// MAIN TRACKER LOOP (CSRT)
// ================================================================
int main(int argc, char **argv) {
  std::unique_ptr<MavlinkConnection> vehicle_ptr = connect("tcp:127.0.0.1:5773");
  MavlinkConnection &vehicle = *vehicle_ptr;
  enable_data_stream(vehicle, 100);

  // ---- ROS2 SETUP ----
  // No rclcpp signal handler: Ctrl-C stops the program at once, as it does in Python.
  rclcpp::init(argc, argv, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);
  auto node = std::make_shared<ImageSubscriber>();

  std::thread ros_thread([node]() { rclcpp::spin(node); });

  std::printf("Waiting for /camera/image ...\n");
  std::fflush(stdout);
  while (latest_frame_is_none()) {
  }

  cv::namedWindow("Tracker");
  cv::setMouseCallback("Tracker", mouse_click);

  cv::Ptr<cv::Tracker> tracker;  // tracker = None
  bool tracking = false;

  const int ROI_SIZE = 25;  // Initial tracking window (pixels)
  ClimbRateEstimator climb_estimator(0.5);
  VelocityEstimator velocity_estimator(0.5);
  int tracking_counter = 0;  // essential for starting distance and altitude for landing controller

  // Python function-level variables that keep their value between loop passes
  int x = 0, y = 0, w = 0, h = 0, cx = 0, cy = 0;
  double start_h_dist = 0.0, start_alt = 0.0;

  while (rclcpp::ok()) {
    if (latest_frame_is_none()) continue;

    cv::Mat frame;
    {
      std::lock_guard<std::mutex> lock(latest_frame_mutex);
      frame = latest_frame.clone();
    }

    const double alt = current_alt(vehicle);

    // ---------------------------------------------------------
    // Initialize tracker after mouse click
    // ---------------------------------------------------------
    if (new_target) {
      cx = static_cast<int>(target_point.x);
      cy = static_cast<int>(target_point.y);

      x = std::max(0, cx - ROI_SIZE / 2);
      y = std::max(0, cy - ROI_SIZE / 2);

      w = std::min(ROI_SIZE, frame.cols - x);
      h = std::min(ROI_SIZE, frame.rows - y);

      tracker = cv::TrackerCSRT::create();
      tracker->init(frame, cv::Rect(x, y, w, h));

      tracking = true;
      new_target = false;
    }

    // ---------------------------------------------------------
    // Update tracker
    // ---------------------------------------------------------
    if (tracking) {
      cv::Rect bbox;
      const bool success = tracker->update(frame, bbox);

      if (success) {
        x = bbox.x;
        y = bbox.y;
        w = bbox.width;
        h = bbox.height;
        cx = (x + w / 2);
        cy = y + h / 2;

        // Draw bounding box
        cv::rectangle(frame, cv::Point(x, y), cv::Point(x + w, y + h), cv::Scalar(0, 255, 0), 2);

        // Crosshair
        const int size_x = 100;
        const int size_y = 75;

        cv::line(frame, cv::Point(cx - size_x, cy), cv::Point(cx + size_x, cy), cv::Scalar(255, 0, 255), 1);

        cv::line(frame, cv::Point(cx, cy - size_y), cv::Point(cx, cy + size_y), cv::Scalar(255, 0, 255), 1);
        // -------------------------------------------------
        // Forward 45 degree camera
        // -------------------------------------------------
        const std::string curr_mode = vehicle.flightmode();
        std::printf("vehicle mode: %s\n", curr_mode.c_str());

        double error_x = (cx - cx_img) / cx_img;
        const double error_y = (cy - cy_img) / cy_img;
        std::printf("error_x: %.3f, error_y: %.3f\n", error_x, error_y);

        const double x_angle = std::atan2((cx - cx_img), fx);
        const double y_angle = std::atan2((cy - cy_img), fy);
        mavlink_message_t attitude;
        vehicle.recv_match(MAVLINK_MSG_ID_ATTITUDE, true, attitude);
        const double drone_pitch = mavlink_msg_attitude_get_pitch(&attitude);

        // effective vertical error
        const double theta2 = theta + y_angle - drone_pitch;
        const double sin_theta2 = std::sin(theta2);
        if (sin_theta2 == 0.0) throw std::domain_error("ZeroDivisionError: float division by zero");
        const double tan_x_angle = std::tan(x_angle);
        const double slant_dist = (alt * std::sqrt(1.0 + tan_x_angle * tan_x_angle) / sin_theta2);
        const double horizontal_dist = filter_distance(slant_dist * std::cos(theta2));
        const double dist_error = horizontal_dist - 1;
        const double now = time_time();
        const double roll_cmd = roll_pid.update(error_x, now);
        const double current_climb_rate = climb_estimator.update(alt, now);
        const double current_forward_speed = velocity_estimator.update(horizontal_dist, now);
        const int rc_roll = cmd_to_rc(roll_cmd);
        const int rc_yaw = static_cast<int>(py_int(yaw_controller(error_x, 350) * 0.99));
        tracking_counter += 1;
        if (tracking_counter == 1) {
          start_h_dist = horizontal_dist;
          start_alt = alt;
        }
        int rc_pitch, rc_throttle;
        std::tie(rc_pitch, rc_throttle) = landing_controller(horizontal_dist, alt, start_h_dist, start_alt);

        std::printf(
            "Normal Distance: %.2f m Horizontal Distance: %.2f m Forward Speed: %.2f m/s climb rate: %.2f m/s.\n",
            slant_dist, horizontal_dist, std::abs(current_forward_speed), current_climb_rate);
        std::printf("RC Roll=%d, Pitch=%d, Throttle=%d, Altitude=%.2f m Yaw: %d Distance to Target: %.2f m\n",
                    rc_roll, rc_pitch, rc_throttle, alt, rc_yaw, std::abs(dist_error));

        if ((std::abs(error_x) > px_error_threshold) && (alt > terminal_altitude)) {
          rc_override(vehicle, rc_roll, rc_pitch, rc_throttle, rc_yaw);
          std::printf("roll & yaw alignment!!!\n");
        }

        if ((std::abs(error_x) < px_error_threshold) && (alt > terminal_altitude)) {
          rc_override(vehicle, rc_roll, rc_pitch, rc_throttle, rc_yaw);
          std::printf("Target Locked!!! descending...\n");
        }

        if (alt <= terminal_altitude) {
          error_x = (cx - cx_img) / cx_img + 0.1;  // current horizontal error in proximity
          Roll_PID roll_pid2(0.1, 0, 0.5, 0.2, 0, 0.2);
          const double roll_cmd2 = roll_pid2.update(error_x, now);
          const int rc_roll2 = cmd_to_rc(roll_cmd2);
          rc_override(vehicle, rc_roll2, rc_pitch, rc_throttle);
          std::printf("terminal Guidance mode!!!\n");
        }

        publish_image(*node, frame);          // image tracker
        publish_trajectory(*node, vehicle);  // publish trajectory

      } else {
        tracking = false;
        tracker.release();  // tracker = None
        tracking_counter = 0;
        std::printf("Tracking lost\n");
      }
    }

    cv::imshow("Tracker", frame);
    publish_image(*node, frame);

    if ((cv::waitKey(1) & 0xFF) == 'q') break;
  }

  rclcpp::shutdown();
  if (ros_thread.joinable()) ros_thread.join();
  cv::destroyAllWindows();
  return 0;
}