/**
Software License Agreement (BSD)
\file      generic_motor_driver.cpp
\authors   Adapted from create_driver
\copyright Copyright (c) 2015, Autonomy Lab (Simon Fraser University), All rights reserved.
Redistribution and use in source and binary forms, with or without
modification, are permitted provided that the following conditions are met:
 * Redistributions of source code must retain the above copyright notice,
   this list of conditions and the following disclaimer.
 * Redistributions in binary form must reproduce the above copyright notice,
   this list of conditions and the following disclaimer in the
   documentation and/or other materials provided with the distribution.
 * Neither the name of Autonomy Lab nor the names of its contributors may
   be used to endorse or promote products derived from this software without
   specific prior written permission.
THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
POSSIBILITY OF SUCH DAMAGE.
*/

#include "create_driver/generic_motor_driver.h"

#include <chrono>
#include <cmath>
#include <memory>
#include <string>
#include <thread>
#include <fcntl.h>
#include <termios.h>
#include <sys/ioctl.h>
#include <unistd.h>
#include <cstring>
#include <sstream>
#include <algorithm>
#include <exception>
#include <stdexcept>

#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "rcl_interfaces/msg/parameter_descriptor.hpp"
#include "rcl_interfaces/msg/set_parameters_result.hpp"

namespace
{
std::array<double, 36> covariance_from_diagonal(
  const std::vector<double>& diagonal, const std::string& name)
{
  if (diagonal.size() != 6) {
    throw std::invalid_argument(name + " must contain six finite positive variances: x,y,z,roll,pitch,yaw");
  }
  std::array<double, 36> matrix{};
  for (size_t i = 0; i < diagonal.size(); ++i) {
    if (!std::isfinite(diagonal[i]) || diagonal[i] <= 0.0) {
      throw std::invalid_argument(name + " must contain six finite positive variances: x,y,z,roll,pitch,yaw");
    }
    matrix[i * 7] = diagonal[i];
  }
  return matrix;
}
}  // namespace


GenericMotorDriver::GenericMotorDriver()
: Node("generic_motor_driver"),
  serial_fd_(-1),
  connected_(false),
  wheel_base_(0.57),  // Measured lateral distance between wheel contact points
  wheel_radius_(0.112),  // Calibrated drive-wheel radius
  motor_gear_ratio_(90.0),  // Default no gear reduction
  belt_drive_ratio_(6.4),  // Default no belt drive
  total_reduction_ratio_(1.0),  // Will be calculated
  x_(0.0), y_(0.0), theta_(0.0),
  last_left_encoder_(0.0), last_right_encoder_(0.0),
  last_odom_time_(),  // Will be set to now() in constructor body to ensure correct clock type
  encoders_initialized_(false),
  tf_broadcaster_(this),
  diagnostics_(this),
  last_cmd_vel_time_(),  // Will be set to now() in constructor body to ensure correct clock type
  cached_left_motor_speed_(0.0),
  cached_right_motor_speed_(0.0),
  latch_duration_(std::chrono::nanoseconds{0}),
  is_running_slowly_(false)
{
  // Get parameters
  dev_ = declare_parameter<std::string>("dev", "/dev/motor_controller");
  baud_ = declare_parameter<int>("baud", 115200);
  base_frame_ = declare_parameter<std::string>("base_frame", "base_footprint");
  odom_frame_ = declare_parameter<std::string>("odom_frame", "odom");
  wheel_base_ = declare_parameter<double>("wheel_base", 0.57);
  wheel_radius_ = declare_parameter<double>("wheel_radius", 0.112);
  motor_gear_ratio_ = declare_parameter<double>("motor_gear_ratio", 90.0);
  belt_drive_ratio_ = declare_parameter<double>("belt_drive_ratio", 6.4);
  const double command_timeout = declare_parameter<double>("latch_cmd_duration", 0.2);
  encoder_timeout_ = declare_parameter<double>("encoder_timeout", 0.3);
  if (!std::isfinite(command_timeout) || command_timeout <= 0.0 ||
      !std::isfinite(encoder_timeout_) || encoder_timeout_ <= 0.0) {
    throw std::invalid_argument("Drive timeouts must be finite and positive");
  }
  latch_duration_ = rclcpp::Duration::from_seconds(command_timeout);
  drive_session_ = std::to_string(std::chrono::steady_clock::now().time_since_epoch().count());
  loop_hz_ = declare_parameter<double>("loop_hz", 20.0);  // Default 20 Hz for lower latency
  publish_tf_ = declare_parameter<bool>("publish_tf", true);
  max_motor_speed_ = declare_parameter<double>("max_motor_speed", 980.0);
  if (!std::isfinite(max_motor_speed_) || max_motor_speed_ <= 0.0 || max_motor_speed_ > 1000.0 ||
      !std::isfinite(loop_hz_) || loop_hz_ < 10.0) {
    throw std::invalid_argument("Drive speed cap must be in (0,1000] and loop_hz must be >=10");
  }
  invert_left_encoder_ = declare_parameter<bool>("invert_left_encoder", false);
  invert_right_encoder_ = declare_parameter<bool>("invert_right_encoder", true);
  invert_left_motor_ = declare_parameter<bool>("invert_left_motor", false);
  invert_right_motor_ = declare_parameter<bool>("invert_right_motor", true);
  swap_motors_ = declare_parameter<bool>("swap_motors", true);
  linear_command_sign_ = declare_parameter<double>("linear_command_sign", -1.0);
  linear_command_sign_ = (linear_command_sign_ >= 0.0) ? 1.0 : -1.0;
  linear_odom_sign_ = declare_parameter<double>("linear_odom_sign", -1.0);
  linear_odom_sign_ = (linear_odom_sign_ >= 0.0) ? 1.0 : -1.0;
  cmd_vel_filter_alpha_ = declare_parameter<double>("cmd_vel_filter_alpha", 1.0);
  if (cmd_vel_filter_alpha_ < 0.0) {
    cmd_vel_filter_alpha_ = 0.0;
  } else if (cmd_vel_filter_alpha_ > 1.0) {
    cmd_vel_filter_alpha_ = 1.0;
  }
  filtered_cmd_lin_x_ = 0.0;
  filtered_cmd_ang_z_ = 0.0;
  cmd_vel_filter_initialized_ = false;
  // RViz-only: multiply published /joint_states position & velocity for each wheel (+1 or -1).
  // Does not affect odometry; use to match URDF wheel axis vs encoder chirality.
  joint_state_left_sign_ = declare_parameter<double>("joint_state_left_sign", -1.0);
  joint_state_right_sign_ = declare_parameter<double>("joint_state_right_sign", 1.0);
  // Normalize to exactly ±1 so any positive/negative parameter value maps to one direction.
  joint_state_left_sign_ = (joint_state_left_sign_ >= 0.0) ? 1.0 : -1.0;
  joint_state_right_sign_ = (joint_state_right_sign_ >= 0.0) ? 1.0 : -1.0;
  
  // Joint names (default to Create 2 URDF joint names)
  declare_parameter<std::vector<std::string>>("joint_names", 
    std::vector<std::string>{"left_wheel_joint", "right_wheel_joint"});
  joint_names_ = get_parameter("joint_names").as_string_array();
  
  // Ensure we have at least 2 joint names (for left and right wheels)
  if (joint_names_.size() < 2) {
    RCLCPP_WARN(get_logger(), "Only %zu joint names provided, need at least 2. Using defaults.", joint_names_.size());
    joint_names_ = {"left_wheel_joint", "right_wheel_joint"};
  }
  // Resize to 2 if needed
  if (joint_names_.size() > 2) {
    RCLCPP_WARN(get_logger(), "More than 2 joint names provided, using only first 2.");
    joint_names_.resize(2);
  }
  
  // Calculate total reduction ratio
  total_reduction_ratio_ = motor_gear_ratio_ * belt_drive_ratio_;

  RCLCPP_INFO_STREAM(get_logger(), "[MOTOR] Using device: " << dev_ << " at " << baud_ << " baud");
  RCLCPP_INFO_STREAM(get_logger(), "[MOTOR] Motor gear ratio: " << motor_gear_ratio_);
  RCLCPP_INFO_STREAM(get_logger(), "[MOTOR] Belt drive ratio: " << belt_drive_ratio_);
  RCLCPP_INFO_STREAM(get_logger(), "[MOTOR] Total reduction ratio: " << total_reduction_ratio_);
  RCLCPP_INFO_STREAM(get_logger(), "[MOTOR] Encoder inversion: left=" << (invert_left_encoder_ ? "true" : "false") 
                     << ", right=" << (invert_right_encoder_ ? "true" : "false"));
  RCLCPP_INFO_STREAM(get_logger(), "[MOTOR] Motor inversion: left=" << (invert_left_motor_ ? "true" : "false") 
                     << ", right=" << (invert_right_motor_ ? "true" : "false"));
  RCLCPP_INFO_STREAM(get_logger(), "[MOTOR] Motor channel swap: "
                     << (swap_motors_ ? "M1=right, M2=left" : "M1=left, M2=right"));
  RCLCPP_INFO_STREAM(get_logger(), "[MOTOR] Linear command sign: " << linear_command_sign_);
  RCLCPP_INFO_STREAM(get_logger(), "[MOTOR] Linear odom sign: " << linear_odom_sign_);
  if (cmd_vel_filter_alpha_ < 1.0) {
    RCLCPP_INFO_STREAM(get_logger(), "[MOTOR] cmd_vel low-pass alpha=" << cmd_vel_filter_alpha_
                       << " (1.0=disabled)");
  }
  RCLCPP_INFO_STREAM(get_logger(), "[MOTOR] JointState RViz sign: left=" << joint_state_left_sign_
                     << ", right=" << joint_state_right_sign_);

  // Keep measurement covariance separate for pose and twist. These initial
  // diagonal values preserve existing magnitudes; they are not calibrated.
  rcl_interfaces::msg::ParameterDescriptor pose_descriptor;
  pose_descriptor.description = "Wheel pose diagonal variances [x,y,z,roll,pitch,yaw]: m^2 then rad^2; six finite positive doubles";
  rcl_interfaces::msg::ParameterDescriptor twist_descriptor;
  twist_descriptor.description = "Wheel twist diagonal variances [vx,vy,vz,vroll,vpitch,vyaw]: (m/s)^2 then (rad/s)^2; six finite positive doubles";
  odom_pose_covariance_ = covariance_from_diagonal(
    declare_parameter<std::vector<double>>("odom_pose_covariance_diagonal",
      std::vector<double>(6, 1e-5), pose_descriptor), "odom_pose_covariance_diagonal");
  odom_twist_covariance_ = covariance_from_diagonal(
    declare_parameter<std::vector<double>>("odom_twist_covariance_diagonal",
      std::vector<double>(6, 1e-5), twist_descriptor), "odom_twist_covariance_diagonal");
  covariance_callback_ = add_on_set_parameters_callback(
    [this](const std::vector<rclcpp::Parameter>& parameters) {
      auto pose = odom_pose_covariance_;
      auto twist = odom_twist_covariance_;
      rcl_interfaces::msg::SetParametersResult result;
      result.successful = false;
      try {
        for (const auto& parameter : parameters) {
          const auto& name = parameter.get_name();
          if (name != "odom_pose_covariance_diagonal" && name != "odom_twist_covariance_diagonal") {
            continue;
          }
          if (parameter.get_type() != rclcpp::ParameterType::PARAMETER_DOUBLE_ARRAY) {
            throw std::invalid_argument(name + " must be a double array (use decimal values)");
          }
          const auto matrix = covariance_from_diagonal(parameter.as_double_array(), name);
          if (name == "odom_pose_covariance_diagonal") {
            pose = matrix;
          } else {
            twist = matrix;
          }
        }
      } catch (const std::exception& ex) {
        result.reason = ex.what();
        return result;
      }
      // Default mutually-exclusive callbacks serialize this with publication.
      // Commit neither matrix if either requested value is invalid.
      odom_pose_covariance_ = pose;
      odom_twist_covariance_ = twist;
      result.successful = true;
      return result;
    });

  // Connect to serial device
  if (!connectSerial()) {
    RCLCPP_FATAL(get_logger(), "[MOTOR] Failed to establish serial connection.");
    disconnectSerial();
    throw std::runtime_error("Motor serial connection failed");
  }

  RCLCPP_INFO(get_logger(), "[MOTOR] Connection established.");
  RCLCPP_INFO(get_logger(), "[MOTOR] Waiting for encoder data from motor controller...");

  // Set frame_id's
  tf_odom_.header.frame_id = odom_frame_;
  tf_odom_.child_frame_id = base_frame_;
  odom_msg_.header.frame_id = odom_frame_;
  odom_msg_.child_frame_id = base_frame_;
  
  // Setup joint state message (joint names will be set from parameters after they're loaded)
  joint_state_msg_.name.resize(2);
  joint_state_msg_.position.resize(2);
  joint_state_msg_.velocity.resize(2);
  joint_state_msg_.effort.resize(2);
  // Joint names are set from parameters (see above)
  for (size_t i = 0; i < 2 && i < joint_names_.size(); i++) {
    joint_state_msg_.name[i] = joint_names_[i];
  }

  // Populate initial covariances
  odom_msg_.pose.covariance = odom_pose_covariance_;
  odom_msg_.twist.covariance = odom_twist_covariance_;

  // Setup subscribers
  cmd_vel_sub_ = create_subscription<geometry_msgs::msg::TwistStamped>(
    "/drive/cmd_vel", 1, std::bind(&GenericMotorDriver::cmdVelCallback, this, std::placeholders::_1));
  drive_status_pub_ = create_publisher<std_msgs::msg::String>("/drive/status", 1);
  drive_stop_sub_ = create_subscription<std_msgs::msg::Bool>(
    "/drive/emergency_stop", rclcpp::QoS(1).reliable().transient_local(),
    [this](std_msgs::msg::Bool::ConstSharedPtr msg) {
      if (msg->data) { latchDriveStop("operator stop"); }
    });
  drive_reset_srv_ = create_service<std_srvs::srv::Trigger>(
    "~/reset_stop", [this](const std::shared_ptr<std_srvs::srv::Trigger::Request>,
                          std::shared_ptr<std_srvs::srv::Trigger::Response> response) {
      response->success = encoderFresh() && encoders_initialized_ &&
        std::abs(odom_msg_.twist.twist.linear.x) <= 0.02 &&
        std::abs(odom_msg_.twist.twist.angular.z) <= 0.03;
      response->message = response->success ? "driver reset; authority remains disarmed" :
        "fresh encoder baseline and indicated stationarity required";
      if (response->success) {
        cached_left_motor_speed_ = cached_right_motor_speed_ = 0.0;
        cmd_vel_filter_initialized_ = false;
        have_drive_command_ = false;
        command_epoch_ns_ = now().nanoseconds();
        last_command_stamp_ns_ = 0;
        drive_stop_latched_ = false;
        drive_stop_reason_ = "reset";
        sendMotorSpeeds(0, 0, 0, 0);
      }
    });

  // Setup publishers (larger queue for smoother publishing)
  odom_pub_ = create_publisher<nav_msgs::msg::Odometry>("odom", 50);
  joint_state_pub_ = create_publisher<sensor_msgs::msg::JointState>("joint_states", 50);
  motor_speeds_pub_ = create_publisher<std_msgs::msg::Int32MultiArray>("motor_speeds", 50);
  serial_rx_pub_ = create_publisher<std_msgs::msg::String>("serial_rx", 50);  // Raw serial data received
  serial_tx_pub_ = create_publisher<std_msgs::msg::String>("serial_tx", 50);  // Raw serial commands sent

  // Setup diagnostics
  diagnostics_.add("Serial Status", this, &GenericMotorDriver::updateSerialDiagnostics);
  diagnostics_.add("Driver Status", this, &GenericMotorDriver::updateDriverDiagnostics);
  diagnostics_.setHardwareID("Generic Motor Controller");

  // Setup update loop
  const auto loop_period = std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::duration<double>(1.0 / loop_hz_));
  loop_timer_ = create_wall_timer(loop_period, std::bind(&GenericMotorDriver::spinOnce, this));

  // Initialize time variables with current time (now that Node is fully constructed)
  // Use get_clock()->now() to ensure all times use the same clock source (ROS time or system time)
  rclcpp::Time init_time = this->get_clock()->now();
  last_odom_time_ = init_time;
  last_cmd_vel_time_ = init_time;
  
  // Initialize motor_data timestamp with the same clock source
  {
    std::lock_guard<std::mutex> lock(motor_data_mutex_);
    motor_data_.timestamp = rclcpp::Time(0, 0, this->get_clock()->get_clock_type());
  }

  RCLCPP_INFO(get_logger(), "[MOTOR] Ready.");
}

GenericMotorDriver::~GenericMotorDriver()
{
  RCLCPP_INFO(get_logger(), "[MOTOR] Destruct sequence initiated.");
  // Destruction may follow ROS context shutdown: do not publish from here.
  // This write is best effort only; a controller-side watchdog is still needed.
  if (connected_ && serial_fd_ >= 0) {
    const char stop[] = "$spd:0,0,0,0#";
    (void)write(serial_fd_, stop, sizeof(stop) - 1);
  }
  disconnectSerial();
}

bool GenericMotorDriver::connectSerial()
{
  serial_fd_ = open(dev_.c_str(), O_RDWR | O_NOCTTY | O_SYNC);
  if (serial_fd_ < 0) {
    RCLCPP_ERROR(get_logger(), "[MOTOR] Failed to open serial port: %s", dev_.c_str());
    return false;
  }

  if (ioctl(serial_fd_, TIOCEXCL) != 0) {
    close(serial_fd_);
    serial_fd_ = -1;
    RCLCPP_ERROR(get_logger(), "[MOTOR] Cannot acquire exclusive serial ownership");
    return false;
  }
  struct termios tty;
  if (tcgetattr(serial_fd_, &tty) != 0) {
    RCLCPP_ERROR(get_logger(), "[MOTOR] Failed to get serial attributes");
    return false;
  }

  // Set baud rate
  speed_t speed;
  switch (baud_) {
    case 115200: speed = B115200; break;
    case 57600:  speed = B57600;  break;
    case 38400:  speed = B38400;  break;
    case 19200:  speed = B19200;  break;
    case 9600:   speed = B9600;   break;
    default:
      RCLCPP_ERROR(get_logger(), "[MOTOR] Unsupported baud rate: %d", baud_);
      return false;
  }

  cfsetospeed(&tty, speed);
  cfsetispeed(&tty, speed);

  // Configure serial port: 8N1, no flow control
  tty.c_cflag = (tty.c_cflag & ~CSIZE) | CS8;     // 8-bit chars
  tty.c_iflag &= ~IGNBRK;         // disable break processing
  tty.c_lflag = 0;                // no signaling chars, no echo, no canonical processing
  tty.c_oflag = 0;                // no remapping, no delays
  tty.c_cc[VMIN]  = 0;            // read doesn't block
  tty.c_cc[VTIME] = 1;            // 0.1 seconds read timeout (reduced for lower latency)

  tty.c_iflag &= ~(IXON | IXOFF | IXANY); // shut off xon/xoff ctrl
  tty.c_cflag &= ~(PARENB | PARODD);      // shut off parity
  tty.c_cflag &= ~CSTOPB;
  tty.c_cflag &= ~CRTSCTS;

  if (tcsetattr(serial_fd_, TCSANOW, &tty) != 0) {
    RCLCPP_ERROR(get_logger(), "[MOTOR] Failed to set serial attributes");
    return false;
  }

  connected_ = true;
  sendCommand("$upload:1,1,1#\r\n");
  sendCommand("$mline:64#\r\n");
  sendCommand("$mphase:576#\r\n");
  sendCommand("$wdiameter:230#\r\n");
  return true;
}

void GenericMotorDriver::disconnectSerial()
{
  if (serial_fd_ >= 0) {
    close(serial_fd_);
    serial_fd_ = -1;
  }
  connected_ = false;
}

bool GenericMotorDriver::sendCommand(const std::string& command)
{
  if (!connected_ || serial_fd_ < 0) {
    RCLCPP_WARN(get_logger(), "[MOTOR] Not connected, cannot send command: %s", command.c_str());
    return false;
  }

  std::lock_guard<std::mutex> lock(serial_mutex_);
  ssize_t written = write(serial_fd_, command.c_str(), command.length());
  bool success = written == static_cast<ssize_t>(command.length());
  
  // Publish serial command sent for logging/monitoring
  if (serial_tx_pub_ && success) {
    std_msgs::msg::String tx_msg;
    tx_msg.data = command;
    serial_tx_pub_->publish(tx_msg);
  }
  
  if (success) {
    //RCLCPP_INFO(get_logger(), "[MOTOR] Sent command: %s", command.c_str());
  } else {
    RCLCPP_WARN(get_logger(), "[MOTOR] Failed to send command: %s (written: %ld, expected: %zu)", 
                command.c_str(), written, command.length());
  }
  
  return success;
}

void GenericMotorDriver::readSerialData()
{
  if (!connected_ || serial_fd_ < 0) {
    return;
  }
  std::lock_guard<std::mutex> lock(serial_mutex_);
  // Drain bytes already available without flushing encoder packets or waiting
  // for a new packet. Preserve a partial frame until the next update cycle.
  char buffer[512];
  size_t drained = 0;
  while (drained < 8192) {
    int available = 0;
    if (ioctl(serial_fd_, FIONREAD, &available) != 0 || available <= 0) {
      break;
    }
    const ssize_t count = read(serial_fd_, buffer, std::min(available, static_cast<int>(sizeof(buffer))));
    if (count <= 0) {
      break;
    }
    serial_rx_buffer_.append(buffer, static_cast<size_t>(count));
    drained += static_cast<size_t>(count);
    while (true) {
      const auto start = serial_rx_buffer_.find('$');
      if (start == std::string::npos) {
        serial_rx_buffer_.clear();
        break;
      }
      serial_rx_buffer_.erase(0, start);
      const auto end = serial_rx_buffer_.find('#');
      const auto next_start = serial_rx_buffer_.find('$', 1);
      if (next_start != std::string::npos && (end == std::string::npos || next_start < end)) {
        serial_rx_buffer_.erase(0, next_start);
        continue;
      }
      if (end == std::string::npos) {
        break;
      }
      parseMotorData(serial_rx_buffer_.substr(0, end + 1));
      serial_rx_buffer_.erase(0, end + 1);
    }
  }
  if (serial_rx_buffer_.size() > 8192) {
    serial_rx_buffer_.clear();
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                        "[MOTOR] Dropped oversized incomplete serial frame");
  }
}

void GenericMotorDriver::parseMotorData(const std::string& data)
{
  if (data.length() < 3) return;
  
  // Publish raw serial data for logging/monitoring
  if (serial_rx_pub_) {
    std_msgs::msg::String rx_msg;
    rx_msg.data = data;
    serial_rx_pub_->publish(rx_msg);
  }
  
  //RCLCPP_INFO(get_logger(), "[MOTOR] Received data: %s", data.c_str());
  
  std::string command = data.substr(1, 4);  // Extract command (e.g., "MAll", "MTEP", "MSPD")

  auto parse_first_two_values = [&](const std::string& payload, double (&target)[2], bool update_timestamp) {
    std::stringstream ss(payload);
    std::string item;
    double values[2];
    // Commit both channels atomically; an incomplete/invalid packet must never
    // establish the absolute-encoder baseline or mix old and new wheel counts.
    for (int i = 0; i < 2; ++i) {
      try {
        if (!std::getline(ss, item, ',')) {
          throw std::invalid_argument("missing wheel channel");
        }
        const auto first = item.find_first_not_of(" \t\r\n");
        if (first == std::string::npos) {
          throw std::invalid_argument("empty wheel channel");
        }
        const auto last = item.find_last_not_of(" \t\r\n");
        const std::string token = item.substr(first, last - first + 1);
        size_t consumed = 0;
        values[i] = std::stod(token, &consumed);
        if (consumed != token.size() || !std::isfinite(values[i])) {
          throw std::invalid_argument("invalid wheel count");
        }
      } catch (const std::exception& ex) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                            "[MOTOR] Ignoring invalid %s payload '%s': %s",
                            command.c_str(), payload.c_str(), ex.what());
        return false;
      }
    }
    target[0] = values[0];
    target[1] = values[1];
    if (update_timestamp) {
      motor_data_.timestamp = this->get_clock()->now();
    }
    return true;
  };

  if (command == "MAll") {
    // Parse total encoder data: $MAll:M1,M2,M3,M4# (only use M1 and M2)
    size_t colon_pos = data.find(':');
    if (colon_pos != std::string::npos) {
      std::string values = data.substr(colon_pos + 1, data.length() - colon_pos - 2);
      std::lock_guard<std::mutex> lock(motor_data_mutex_);
      if (parse_first_two_values(values, motor_data_.total_encoder, true)) {
        total_encoder_initialized_ = true;
        last_absolute_encoder_receipt_ = std::chrono::steady_clock::now();
      }
      //RCLCPP_INFO(get_logger(), "[MOTOR] Updated total encoders: [%.1f, %.1f]", 
      //             motor_data_.total_encoder[0], motor_data_.total_encoder[1]);
    }
  }
  else if (command == "MTEP") {
    // Parse real-time encoder data: $MTEP:M1,M2,M3,M4# (only use M1 and M2)
    size_t colon_pos = data.find(':');
    if (colon_pos != std::string::npos) {
      std::string values = data.substr(colon_pos + 1, data.length() - colon_pos - 2);
      std::lock_guard<std::mutex> lock(motor_data_mutex_);
      parse_first_two_values(values, motor_data_.realtime_encoder, true);  // Update timestamp with encoder data
    }
  }
  else if (command == "MSPD") {
    // Parse speed data: $MSPD:M1,M2,M3,M4# (only use M1 and M2)
    size_t colon_pos = data.find(':');
    if (colon_pos != std::string::npos) {
      std::string values = data.substr(colon_pos + 1, data.length() - colon_pos - 2);
      std::lock_guard<std::mutex> lock(motor_data_mutex_);
      parse_first_two_values(values, motor_data_.speed, false);
    }
  }
}

void GenericMotorDriver::sendMotorSpeeds(double m1, double m2, double m3, double m4)
{
  (void)m3;
  (void)m4;

  // Only send M1 and M2, set M3 and M4 to 0
  std::stringstream ss;
  const int m1_i = static_cast<int>(m1);
  const int m2_i = static_cast<int>(m2);

  ss << "$spd:" << m1_i << "," << m2_i
     << ",0,0#";  // M3 and M4 always 0
  
  // Debug: Log motor speeds occasionally (reduced frequency for performance)
  static int debug_counter = 0;
  if (++debug_counter % 100 == 0) {  // Log every 100th call (about every 10 seconds at 10 Hz)
    RCLCPP_DEBUG(get_logger(), "[MOTOR] Sending speeds: M1=%.1f, M2=%.1f (invert_left=%s, invert_right=%s)",
                 m1, m2, invert_left_motor_ ? "true" : "false", invert_right_motor_ ? "true" : "false");
  }
  
  if (!sendCommand(ss.str())) {
    RCLCPP_ERROR(get_logger(), "[MOTOR] Serial command failed; drive stop latched");
    if (!drive_stop_latched_ || drive_stop_reason_ != "serial write failure") { ++drive_fault_generation_; }
    drive_stop_latched_ = true;
    drive_stop_reason_ = "serial write failure";
    have_drive_command_ = false;
    cached_left_motor_speed_ = cached_right_motor_speed_ = 0.0;
    (void)sendCommand("$spd:0,0,0,0#");
  }

  // Publish the exact integer $spd values we send over serial.
  // Topic: /motor_speeds  data: [M1, M2]
  if (motor_speeds_pub_) {
    std_msgs::msg::Int32MultiArray msg;
    msg.data.resize(2);
    msg.data[0] = m1_i;
    msg.data[1] = m2_i;
    motor_speeds_pub_->publish(msg);
  }
}

bool GenericMotorDriver::updateOdometry()
{
  std::lock_guard<std::mutex> lock(motor_data_mutex_);
  // MTEP/MSPD may arrive before MAll; only two valid absolute counts can
  // initialize either pose or twist. Do not publish odometry before that.
  if (!total_encoder_initialized_) {
    return false;
  }

  double left_encoder = swap_motors_ ? motor_data_.total_encoder[1] : motor_data_.total_encoder[0];
  double right_encoder = swap_motors_ ? motor_data_.total_encoder[0] : motor_data_.total_encoder[1];
  if (invert_left_encoder_) {
    left_encoder = -left_encoder;
  }
  if (invert_right_encoder_) {
    right_encoder = -right_encoder;
  }
  const rclcpp::Time current_time = this->now();
  if (!encoders_initialized_) {
    last_left_encoder_ = left_encoder;
    last_right_encoder_ = right_encoder;
    last_odom_time_ = current_time;
    encoders_initialized_ = true;
    odom_msg_.twist.twist.linear.x = 0.0;
    odom_msg_.twist.twist.angular.z = 0.0;
    RCLCPP_INFO(get_logger(), "[MOTOR] Initialized logical encoders: L=%.1f, R=%.1f (inverted: L=%s, R=%s, swap=%s)",
                left_encoder, right_encoder,
                invert_left_encoder_ ? "yes" : "no",
                invert_right_encoder_ ? "yes" : "no",
                swap_motors_ ? "true" : "false");
    return true;
  }

  const double dt = (current_time - last_odom_time_).seconds();
  if (dt <= 0.01) {
    return true;
  }
  // Pose and twist use the same encoder pair, delta and time interval.
  const double meters_per_count = (2.0 * M_PI * wheel_radius_) / (64.0 * total_reduction_ratio_);
  const double left_distance = (left_encoder - last_left_encoder_) * meters_per_count;
  const double right_distance = (right_encoder - last_right_encoder_) * meters_per_count;
  const double delta_distance = linear_odom_sign_ * (left_distance + right_distance) / 2.0;
  const double delta_theta = (left_distance - right_distance) / wheel_base_;
  x_ += delta_distance * cos(theta_);
  y_ += delta_distance * sin(theta_);
  theta_ += delta_theta;
  odom_msg_.twist.twist.linear.x = delta_distance / dt;
  odom_msg_.twist.twist.angular.z = delta_theta / dt;
  // Refresh at rest too, so the next movement's velocity is not averaged over
  // the whole preceding stationary period.
  last_left_encoder_ = left_encoder;
  last_right_encoder_ = right_encoder;
  last_odom_time_ = current_time;
  return true;
}

bool GenericMotorDriver::encoderFresh() const
{
  return total_encoder_initialized_ &&
    std::chrono::duration<double>(std::chrono::steady_clock::now() -
      last_absolute_encoder_receipt_).count() <= encoder_timeout_;
}

void GenericMotorDriver::latchDriveStop(const std::string& reason)
{
  if (!drive_stop_latched_ || reason != drive_stop_reason_) { ++drive_fault_generation_; }
  drive_stop_latched_ = true;
  drive_stop_reason_ = reason;
  have_drive_command_ = false;
  cached_left_motor_speed_ = cached_right_motor_speed_ = 0.0;
  filtered_cmd_lin_x_ = filtered_cmd_ang_z_ = 0.0;
  cmd_vel_filter_initialized_ = false;
  sendMotorSpeeds(0, 0, 0, 0);
}

void GenericMotorDriver::publishDriveStatus()
{
  std_msgs::msg::String message;
  const bool stationary = encoderFresh() && encoders_initialized_ &&
    std::abs(odom_msg_.twist.twist.linear.x) <= 0.02 &&
    std::abs(odom_msg_.twist.twist.angular.z) <= 0.03;
  std::ostringstream out;
  out << "{\"session\":\"" << drive_session_ << "\",\"generation\":" << drive_fault_generation_
      << ",\"latched\":" << (drive_stop_latched_ ? "true" : "false")
      << ",\"encoder_fresh\":" << (encoderFresh() ? "true" : "false")
      << ",\"stationary\":" << (stationary ? "true" : "false")
      << ",\"reason\":\"" << drive_stop_reason_ << "\"}";
  message.data = out.str();
  drive_status_pub_->publish(message);
}

void GenericMotorDriver::cmdVelCallback(geometry_msgs::msg::TwistStamped::UniquePtr command)
{
  auto * msg = &command->twist;
  const double values[] = {msg->linear.x, msg->linear.y, msg->linear.z,
    msg->angular.x, msg->angular.y, msg->angular.z};
  if (!std::all_of(std::begin(values), std::end(values), [](double value) { return std::isfinite(value); }) ||
      msg->linear.y != 0.0 || msg->linear.z != 0.0 || msg->angular.x != 0.0 || msg->angular.y != 0.0) {
    latchDriveStop("invalid command");
    return;
  }
  if (drive_stop_latched_) { return; }
  const int64_t stamp = rclcpp::Time(command->header.stamp).nanoseconds();
  const double age = (now().nanoseconds() - stamp) / 1e9;
  if (command->header.frame_id != base_frame_ || stamp <= command_epoch_ns_ ||
      stamp <= last_command_stamp_ns_ || age < -0.02 || age > latch_duration_.seconds()) {
    latchDriveStop("stale or invalid stamped command");
    return;
  }
  auto owners = get_publishers_info_by_topic("/drive/cmd_vel");
  if (owners.size() != 1 || owners.front().node_name() != "drive_command_authority") {
    latchDriveStop("command ownership conflict");
    return;
  }
  if (!encoderFresh()) { latchDriveStop("encoder timeout"); return; }
  last_command_stamp_ns_ = stamp;
  last_command_receipt_ = std::chrono::steady_clock::now();
  have_drive_command_ = true;
  if (msg->linear.x == 0.0 && msg->angular.z == 0.0) {
    cached_left_motor_speed_ = cached_right_motor_speed_ = 0.0;
    cmd_vel_filter_initialized_ = false;
    sendMotorSpeeds(0, 0, 0, 0);
    return;  // Stop commands never pass through a low-pass filter.
  }
  // Convert twist to motor speeds
  // Assuming motors 1 and 2 are left and right wheels
  double linear = linear_command_sign_ * msg->linear.x;
  double angular = msg->angular.z;

  if (cmd_vel_filter_alpha_ < 1.0) {
    const double a = cmd_vel_filter_alpha_;
    if (!cmd_vel_filter_initialized_) {
      filtered_cmd_lin_x_ = linear;
      filtered_cmd_ang_z_ = angular;
      cmd_vel_filter_initialized_ = true;
    } else {
      filtered_cmd_lin_x_ = a * linear + (1.0 - a) * filtered_cmd_lin_x_;
      filtered_cmd_ang_z_ = a * angular + (1.0 - a) * filtered_cmd_ang_z_;
    }
    linear = filtered_cmd_lin_x_;
    angular = filtered_cmd_ang_z_;
  }
  
  // Calculate wheel angular velocities (rad/s)
  // Note: Left motor is negated when sent, so we swap angular signs
  double left_wheel_angular_vel = (linear + angular * wheel_base_ / 2.0) / wheel_radius_;
  double right_wheel_angular_vel = (linear - angular * wheel_base_ / 2.0) / wheel_radius_;
  
  // Convert wheel angular velocity to motor controller speed units
  // The motor controller expects speeds in the range -200 to2100
  // We need to scale rad/s to this range. For maximum speed:
  // Send linear velocity >= max_motor_speed * wheel_radius to hit the cap
  // Example: For wheel_radius=0.036m, max_motor_speed=200:
  //   linear >= 100 * 0.036 = 3.6 m/s to reach 100% motor speed
  
  // Convert wheel angular velocity (rad/s) to linear velocity (mm/s)
  // Motor controller expects speed in mm/s units
  // linear_vel (m/s) = angular_vel (rad/s) * wheel_radius (m)
  // linear_vel (mm/s) = angular_vel (rad/s) * wheel_radius (m) * 1000
  double left_motor_speed = left_wheel_angular_vel * wheel_radius_ * 1000.0;  // rad/s -> mm/s
  double right_motor_speed = right_wheel_angular_vel * wheel_radius_ * 1000.0;  // rad/s -> mm/s
  
  // Scale speeds to motor controller range (-max_motor_speed to max_motor_speed)
  left_motor_speed = std::max(-max_motor_speed_, std::min(max_motor_speed_, left_motor_speed));
  right_motor_speed = std::max(-max_motor_speed_, std::min(max_motor_speed_, right_motor_speed));
  
  // Cache motor speeds instead of sending immediately
  // This prevents serial port congestion when cmd_vel arrives faster than update loop
  {
    std::lock_guard<std::mutex> lock(cmd_vel_mutex_);
    // Calculate base motor speeds
    // Left motor is negated by default (due to wiring/physical setup)
    double base_left_speed = left_motor_speed;
    double base_right_speed = right_motor_speed;
    
    // Apply motor direction inversion if needed
    // If invert flag is true, negate the speed to reverse direction
    if (invert_left_motor_) {
      base_left_speed = -base_left_speed;
    }
    if (invert_right_motor_) {
      base_right_speed = -base_right_speed;
    }
    
    cached_left_motor_speed_ = swap_motors_ ? base_right_speed : base_left_speed;
    cached_right_motor_speed_ = swap_motors_ ? base_left_speed : base_right_speed;
    
    // Debug: Log inversion status on first cmd_vel
    static bool logged_inversion = false;
    if (!logged_inversion) {
      RCLCPP_INFO(get_logger(), "[MOTOR] Motor inversion settings: left=%s, right=%s, swap_motors=%s",
                   invert_left_motor_ ? "INVERTED" : "normal",
                   invert_right_motor_ ? "INVERTED" : "normal",
                   swap_motors_ ? "true" : "false");
      RCLCPP_INFO(get_logger(), "[MOTOR] Example: forward cmd -> M1=%.1f, M2=%.1f (logical before inversion: left=%.1f, right=%.1f)",
                   cached_left_motor_speed_, cached_right_motor_speed_,
                   left_motor_speed, right_motor_speed);
      logged_inversion = true;
    }
  }
  
  // Update last command time using the node's clock to ensure consistent time source
  last_cmd_vel_time_ = this->now();
}

void GenericMotorDriver::publishOdom()
{
  if (!updateOdometry()) {
    return;
  }

  // Populate position info
  tf2::Quaternion tf_quat;
  tf_quat.setRPY(0.0, 0.0, theta_);
  geometry_msgs::msg::Quaternion quat = tf2::toMsg(tf_quat);
  
  rclcpp::Time current_time = this->now();
  odom_msg_.header.stamp = current_time;
  odom_msg_.pose.pose.position.x = x_;
  odom_msg_.pose.pose.position.y = y_;
  odom_msg_.pose.pose.orientation = quat;
  
  odom_msg_.twist.twist.linear.y = 0.0;

  // Update covariances
  odom_msg_.pose.covariance = odom_pose_covariance_;
  odom_msg_.twist.covariance = odom_twist_covariance_;
  
  if (publish_tf_) {
    tf_odom_.header.stamp = this->now();
    tf_odom_.transform.translation.x = x_;
    tf_odom_.transform.translation.y = y_;
    tf_odom_.transform.rotation = quat;
    tf_broadcaster_.sendTransform(tf_odom_);
  }
  
  odom_pub_->publish(odom_msg_);
}

void GenericMotorDriver::publishJointState()
{
  std::lock_guard<std::mutex> lock(motor_data_mutex_);
  
  joint_state_msg_.header.stamp = this->now();
  for (int i = 0; i < 2; i++) {
    // Publish joint states in logical left/right order, independent of raw M1/M2 wiring.
    const int raw_index = swap_motors_ ? 1 - i : i;
    double total_enc = motor_data_.total_encoder[raw_index];
    double realtime_enc = motor_data_.realtime_encoder[raw_index];
    if (i == 0 && invert_left_encoder_) {
      total_enc = -total_enc;
      realtime_enc = -realtime_enc;
    } else if (i == 1 && invert_right_encoder_) {
      total_enc = -total_enc;
      realtime_enc = -realtime_enc;
    }
    
    // Wheel angle (rad): same scaling as updateOdometry / MTEP velocity — counts per rev at motor = 64 ($mline)
    const double wheel_revolutions = total_enc / (64.0 * total_reduction_ratio_);
    const double joint_sign = (i == 0) ? joint_state_left_sign_ : joint_state_right_sign_;
    joint_state_msg_.position[i] = joint_sign * wheel_revolutions * (2.0 * M_PI);
    
    // Convert real-time encoder counts (per 10ms) to wheel angular velocity (rad/s)
    // MTEP gives encoder counts over 10ms, convert to rad/s
    double wheel_rotations_per_10ms =  realtime_enc / (64.0 * total_reduction_ratio_);
    joint_state_msg_.velocity[i] = joint_sign * wheel_rotations_per_10ms * 2.0 * M_PI / 0.01;  // rad/s
    
    joint_state_msg_.effort[i] = 0.0;  // Not available from this controller
  }

  joint_state_pub_->publish(joint_state_msg_);
}

void GenericMotorDriver::updateSerialDiagnostics(diagnostic_updater::DiagnosticStatusWrapper& stat)
{
  if (!connected_) {
    stat.summary(diagnostic_msgs::msg::DiagnosticStatus::ERROR, "Serial port not connected");
  } else {
    stat.summary(diagnostic_msgs::msg::DiagnosticStatus::OK, "Serial connection is good");
  }
  
  stat.add("Device", dev_);
  stat.add("Baud Rate", baud_);
  stat.add("Connected", connected_);
}

void GenericMotorDriver::updateDriverDiagnostics(diagnostic_updater::DiagnosticStatusWrapper& stat)
{
  if (is_running_slowly_) {
    stat.summary(diagnostic_msgs::msg::DiagnosticStatus::WARN, "Internal loop running slowly");
  } else {
    stat.summary(diagnostic_msgs::msg::DiagnosticStatus::OK, "Maintaining loop frequency");
  }
}

bool GenericMotorDriver::update()
{
  // Read encoder data from motor controller (reduced to 1 read for speed)
  readSerialData();
  
  // Get current time once for all checks
  if (!encoderFresh()) { latchDriveStop("encoder timeout"); }
  if (have_drive_command_ && std::chrono::duration<double>(
      std::chrono::steady_clock::now() - last_command_receipt_).count() > latch_duration_.seconds()) {
    latchDriveStop("command timeout");
  }

  publishOdom();
  publishJointState();
  
  // Send motor speeds at update loop rate (prevents serial port congestion)
  // If last velocity command was sent longer than latch duration, stop robot
  double m1_speed = 0.0;
  double m2_speed = 0.0;
  
  if (!drive_stop_latched_ && have_drive_command_) {
    std::lock_guard<std::mutex> lock(cmd_vel_mutex_);
    m1_speed = cached_left_motor_speed_;
    m2_speed = cached_right_motor_speed_;
  }

  // Send motor speeds at update loop rate
  sendMotorSpeeds(m1_speed, m2_speed, 0.0, 0.0);
  publishDriveStatus();
  return true;
}

void GenericMotorDriver::spinOnce()
{
  const auto spin_start = now();

  update();

  diagnostics_.force_update();

  // Check if the spin took longer than the target loop period
  const auto spin_end = now();
  const auto elapsed = spin_end - spin_start;
  const double target_period = 1. / loop_hz_;
  is_running_slowly_ = elapsed.seconds() > target_period;

  if (is_running_slowly_) {
    RCLCPP_WARN(get_logger(), "[MOTOR] Loop running slowly.");
  }
}

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  try {
    auto motor_driver = std::make_shared<GenericMotorDriver>();
    rclcpp::spin(motor_driver);
  } catch (const std::exception& ex) {
    RCLCPP_FATAL(rclcpp::get_logger("generic_motor_driver"), "[MOTOR] Startup/runtime error: %s", ex.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
