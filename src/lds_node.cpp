// Copyright 2026 KAIA.AI, MAKERSPET.COM
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
//
// lds_node: read a 2D LiDAR's scan stream from a serial port and publish it as
// sensor_msgs/LaserScan. Packet parsing reuses the host-side kaiaai/LDS decoders
// (as vendored by kaiaai_telemetry); the LaserScan assembly mirrors that node.
// This node adds the motor control the on-robot ESP32 used to do: UART commands
// for the self-spinning LDROBOT LD14P, and a GPIO PWM + PID loop for host-driven
// LiDARs (Xiaomi LDS02RR, 3irobotix Delta-2A) that only stream while spun.

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include <sensor_msgs/msg/laser_scan.hpp>

#include "lds.h"
#include "lds_ldrobot_ld14p.h"
#include "lds_lds02rr.h"
#include "lds_delta_2a.h"

#include "ld14p_motor.hpp"
#include "motor_pwm.hpp"
#include "pid.hpp"
#include "serial_port.hpp"

namespace lds_ros2
{

static constexpr double DEG_TO_RAD = 0.017453292519943295769236907684886;

// Per-model defaults. angle_offset_deg / clockwise / ranges match
// kaiaai_telemetry's config/telem.yaml; PID gains and targets match lds2d's
// hardware-verified host-motor drivers.
struct Profile
{
  std::string canonical;       // must equal the decoder's get_model_name()
  int baud;
  int scan_size;
  double angle_offset_deg;
  bool clockwise;
  double range_min;
  double range_max;
  bool host_motor;             // needs the Pi to spin it (PWM + PID)
  bool uart_motor;             // self-spinning, motor commanded over UART (LD14P)
  double target_hz;
  double kp, ki, kd;           // PID in the RPM domain (host_motor only)
  double initial_duty;
};

inline bool resolve_profile(const std::string & model, Profile & p)
{
  std::string m = model;
  std::transform(m.begin(), m.end(), m.begin(), ::toupper);

  if (m == "LDROBOT-LD14P" || m == "LD14P") {
    p = {"LDROBOT-LD14P", 230400, 720, 0.0, true, 0.10, 8.0,
         false, true, 6.0, 0, 0, 0, 0};
    return true;
  }
  if (m == "XIAOMI-LDS02RR" || m == "LDS02RR") {
    p = {"XIAOMI-LDS02RR", 115200, 360, -180.0, true, 0.15, 6.0,
         true, false, 5.0, 3.0e-3, 1.0e-3, 0.0, 0.5};
    return true;
  }
  if (m == "3IROBOTIX-DELTA-2A" || m == "DELTA-2A" || m == "DELTA2A") {
    p = {"3IROBOTIX-DELTA-2A", 115200, 720, -90.0, true, 0.15, 8.0,
         true, false, 6.0, 0.3 / 60.0, 0.1 / 60.0, 0.0, 0.6};
    return true;
  }
  return false;
}

inline LDS * make_decoder(const std::string & canonical)
{
  if (canonical == LDS_LDRobotLD14P::get_model_name()) return new LDS_LDRobotLD14P();
  if (canonical == LDS_LDS02RR::get_model_name()) return new LDS_LDS02RR();
  if (canonical == LDS_Delta2A::get_model_name()) return new LDS_Delta2A();
  return nullptr;
}

class LdsNode : public rclcpp::Node
{
public:
  LdsNode()
  : Node("lds_node")
  {
    // Resolve the model first so the rest of the parameters can default sensibly.
    const std::string model = this->declare_parameter<std::string>("model", "LDROBOT-LD14P");
    if (!resolve_profile(model, profile_)) {
      RCLCPP_FATAL(get_logger(),
        "unknown lidar model '%s' (known: LDROBOT-LD14P, XIAOMI-LDS02RR, "
        "3IROBOTIX-DELTA-2A)", model.c_str());
      throw std::runtime_error("unknown lidar model");
    }

    port_ = this->declare_parameter<std::string>("port", "/dev/serial0");
    int baud = this->declare_parameter<int>("baud", 0);
    baud_ = baud > 0 ? baud : profile_.baud;

    frame_id_ = this->declare_parameter<std::string>("frame_id", "laser");
    const std::string topic = this->declare_parameter<std::string>("topic", "scan");

    scan_size_ = this->declare_parameter<int>("scan_size", profile_.scan_size);
    angle_offset_deg_ = this->declare_parameter<double>("angle_offset_deg", profile_.angle_offset_deg);
    clockwise_ = this->declare_parameter<bool>("clockwise", profile_.clockwise);
    range_min_ = this->declare_parameter<double>("range_min", profile_.range_min);
    range_max_ = this->declare_parameter<double>("range_max", profile_.range_max);
    publish_intensities_ = this->declare_parameter<bool>("intensities", false);
    mask_radius_ = this->declare_parameter<double>("mask_radius", 0.0);

    // Motor: by default the node manages the motor (the whole point on a Pi).
    motor_control_ = this->declare_parameter<bool>("motor.control", true);
    target_hz_ = this->declare_parameter<double>("motor.scan_freq", profile_.target_hz);
    pwm_gpio_ = this->declare_parameter<int>("motor.pwm_gpio", 18);
    pwm_freq_ = this->declare_parameter<int>("motor.pwm_freq", 10000);
    gpiochip_ = this->declare_parameter<int>("motor.gpiochip", 0);
    kp_ = this->declare_parameter<double>("motor.kp", profile_.kp);
    ki_ = this->declare_parameter<double>("motor.ki", profile_.ki);
    kd_ = this->declare_parameter<double>("motor.kd", profile_.kd);

    if (scan_size_ <= 0) {
      RCLCPP_FATAL(get_logger(), "scan_size must be > 0 (got %d)", scan_size_);
      throw std::runtime_error("invalid scan_size");
    }
    ranges_.resize(scan_size_, 0.0f);
    intensities_.resize(scan_size_, 0.0f);

    scan_pub_ = this->create_publisher<sensor_msgs::msg::LaserScan>(
      topic, rclcpp::SensorDataQoS());

    decoder_ = make_decoder(profile_.canonical);  // resolve_profile guarantees a match
    decoder_->setReadByteCallback(&LdsNode::read_byte_cb);
    decoder_->setScanPointCallback(&LdsNode::scan_point_cb);

    RCLCPP_INFO(get_logger(), "%s on %s @ %d baud -> /%s (%d bins)",
      profile_.canonical.c_str(), port_.c_str(), baud_, topic.c_str(), scan_size_);
  }

  ~LdsNode() override
  {
    stop();
    delete decoder_;
    decoder_ = nullptr;
  }

  void start()
  {
    serial_ = std::make_unique<SerialPort>(port_, baud_);
    running_ = true;
    worker_ = std::thread(&LdsNode::run, this);
  }

  void stop()
  {
    running_ = false;
    if (worker_.joinable()) {
      worker_.join();
    }
  }

private:
  // ---- LDS callbacks (static trampolines carrying `this` as context) ----
  static int read_byte_cb(const void * ctx)
  {
    return const_cast<LdsNode *>(reinterpret_cast<const LdsNode *>(ctx))->read_lds_byte();
  }

  static void scan_point_cb(const void * ctx, float angle_deg, float dist_mm,
    float quality, float intensity, bool scan_completed)
  {
    const_cast<LdsNode *>(reinterpret_cast<const LdsNode *>(ctx))->process_scan_point(
      angle_deg, dist_mm, quality, intensity, scan_completed);
  }

  int read_lds_byte()
  {
    if (rx_idx_ >= rx_len_) {
      return -1;          // buffer drained -> decoder returns RESULT_NOT_READY
    }
    return rx_buf_[rx_idx_++];
  }

  // ---- the read + motor loop (its own thread) ----
  void run()
  {
    setup_motor();

    std::vector<uint8_t> buf(512);
    while (running_ && rclcpp::ok()) {
      const ssize_t n = serial_->read(buf.data(), buf.size());
      if (n > 0) {
        rx_buf_ = buf.data();
        rx_len_ = static_cast<size_t>(n);
        rx_idx_ = 0;
        while (rx_idx_ < rx_len_) {
          handle_decode_result(decoder_->decode_data(this));
        }
      }
      step_motor();
    }

    shutdown_motor();
  }

  void handle_decode_result(int err)
  {
    switch (err) {
      case LDS::RESULT_OK:
      case LDS::RESULT_NOT_READY:
        break;
      case LDS::RESULT_CHECKSUM_ERROR:
        ++crc_errors_;
        break;
      case LDS::RESULT_INVALID_PACKET:
        ++invalid_packets_;
        break;
      default:
        break;
    }
  }

  // ---- motor control ----
  void setup_motor()
  {
    if (!motor_control_) {
      return;
    }
    if (profile_.host_motor) {
      try {
        motor_ = std::make_unique<MotorPwm>(pwm_gpio_, pwm_freq_, gpiochip_);
      } catch (const std::exception & e) {
        RCLCPP_FATAL(get_logger(), "motor PWM init failed: %s", e.what());
        rclcpp::shutdown();
        return;
      }
      pid_ = std::make_unique<Pid>(kp_, ki_, kd_, target_hz_ * 60.0, 0.0, 1.0, 20.0);
      pid_->initialize(0.0, profile_.initial_duty);
      motor_->set_duty(profile_.initial_duty);
      RCLCPP_INFO(get_logger(), "driving motor: GPIO%d PWM %d Hz, target %.1f Hz "
        "(initial duty %.2f)", pwm_gpio_, pwm_freq_, target_hz_, profile_.initial_duty);
    } else if (profile_.uart_motor) {
      const auto speed = ld14p::set_speed_frame(
        std::min(std::max(target_hz_, ld14p::MIN_HZ), ld14p::MAX_HZ));
      serial_->write(speed.data(), speed.size());
      const auto start = ld14p::start_frame();
      serial_->write(start.data(), start.size());
      RCLCPP_INFO(get_logger(), "sent LD14P start + %.1f Hz", target_hz_);
    }
  }

  void step_motor()
  {
    if (!motor_control_ || !profile_.host_motor || !motor_ || !pid_) {
      return;
    }
    const float scan_time = decoder_->get_scan_time();   // seconds per rotation
    const double rpm = scan_time > 0.0f ? 60.0 / scan_time : 0.0;
    double duty;
    if (pid_->compute(rpm, duty)) {
      motor_->set_duty(duty);
    }
  }

  void shutdown_motor()
  {
    if (!motor_control_) {
      return;
    }
    if (profile_.host_motor && motor_) {
      motor_->set_duty(0.0);
      motor_->close();
    } else if (profile_.uart_motor && serial_) {
      const auto stop = ld14p::stop_frame();
      serial_->write(stop.data(), stop.size());
    }
  }

  // ---- LaserScan assembly (mirrors kaiaai_telemetry) ----
  void process_scan_point(float angle_deg, float distance_mm, float /*quality*/,
    float intensity, bool scan_completed)
  {
    if (scan_completed) {
      publish_scan();
      clear_ranges();
    }
    if (distance_mm <= 0.0f) {
      return;                                  // no return on this ray
    }
    const double distance_m = distance_mm * 0.001;
    if (mask_radius_ >= distance_m) {
      return;                                  // ignore points inside the mask
    }

    angle_deg = clockwise_ ? angle_deg : 360.0f - angle_deg;
    angle_deg = std::fmod(angle_deg, 360.0f);
    if (angle_deg < 0.0f) {
      angle_deg += 360.0f;
    }

    const double increment_deg = 360.0 / scan_size_;
    const int idx = static_cast<int>(std::lround(angle_deg / increment_deg)) % scan_size_;
    if (idx >= 0 && idx < scan_size_) {
      ranges_[idx] = static_cast<float>(distance_m);
      intensities_[idx] = intensity;
    }
  }

  void clear_ranges()
  {
    std::fill(ranges_.begin(), ranges_.end(), 0.0f);
    std::fill(intensities_.begin(), intensities_.end(), 0.0f);
  }

  void publish_scan()
  {
    const rclcpp::Time now = this->now();
    if (!have_prev_scan_) {
      // First completion only establishes the start time; nothing to publish yet.
      prev_scan_time_ = now;
      have_prev_scan_ = true;
      return;
    }

    auto msg = sensor_msgs::msg::LaserScan();
    msg.header.stamp = prev_scan_time_;
    msg.header.frame_id = frame_id_;

    const double increment_deg = 360.0 / scan_size_;
    msg.angle_min = angle_offset_deg_ * DEG_TO_RAD;
    msg.angle_max = (angle_offset_deg_ + 360.0 * (scan_size_ - 1) / scan_size_) * DEG_TO_RAD;
    msg.angle_increment = increment_deg * DEG_TO_RAD;
    msg.range_min = range_min_;
    msg.range_max = range_max_;

    // Prefer the sensor-reported rotation period; fall back to wall-clock.
    double scan_time = decoder_->get_scan_time();
    if (!(scan_time > 0.0)) {
      scan_time = (now - prev_scan_time_).seconds();
    }
    msg.scan_time = static_cast<float>(scan_time);
    msg.time_increment = static_cast<float>(scan_time / (scan_size_ - 1));

    msg.ranges = ranges_;
    if (publish_intensities_) {
      msg.intensities = intensities_;
    }

    scan_pub_->publish(msg);
    prev_scan_time_ = now;
  }

  // parameters / config
  Profile profile_{};
  std::string port_;
  std::string frame_id_;
  int baud_ = 0;
  int scan_size_ = 0;
  double angle_offset_deg_ = 0.0;
  bool clockwise_ = true;
  double range_min_ = 0.0;
  double range_max_ = 0.0;
  bool publish_intensities_ = false;
  double mask_radius_ = 0.0;
  bool motor_control_ = true;
  double target_hz_ = 0.0;
  int pwm_gpio_ = 18;
  int pwm_freq_ = 10000;
  int gpiochip_ = 0;
  double kp_ = 0.0, ki_ = 0.0, kd_ = 0.0;

  // runtime state
  LDS * decoder_ = nullptr;
  std::unique_ptr<SerialPort> serial_;
  std::unique_ptr<MotorPwm> motor_;
  std::unique_ptr<Pid> pid_;
  rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr scan_pub_;
  std::thread worker_;
  std::atomic<bool> running_{false};

  const uint8_t * rx_buf_ = nullptr;
  size_t rx_len_ = 0;
  size_t rx_idx_ = 0;

  std::vector<float> ranges_;
  std::vector<float> intensities_;
  rclcpp::Time prev_scan_time_{0, 0, RCL_ROS_TIME};
  bool have_prev_scan_ = false;
  unsigned long crc_errors_ = 0;
  unsigned long invalid_packets_ = 0;
};

}  // namespace lds_ros2

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  try {
    auto node = std::make_shared<lds_ros2::LdsNode>();
    node->start();
    rclcpp::spin(node);
    node->stop();
  } catch (const std::exception & e) {
    RCLCPP_FATAL(rclcpp::get_logger("lds_node"), "fatal: %s", e.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
