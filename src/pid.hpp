// Copyright 2026 KAIA.AI, MAKERSPET.COM
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0

// PID controller used to hold host-driven LiDAR motors (LDS02RR, Delta-2A) at a
// target speed. A faithful port of Brett Beauregard's Arduino PID v1
// (derivative-on-measurement, integral clamp) as used by kaiaai/LDS and lds2d.
#pragma once

#include <algorithm>
#include <chrono>

namespace lds_ros2
{

class Pid
{
public:
  Pid(double kp, double ki, double kd, double setpoint,
      double out_min, double out_max, double sample_ms)
  : setpoint_(setpoint), out_min_(out_min), out_max_(out_max)
  {
    sample_s_ = sample_ms / 1000.0;
    kp_ = kp;
    ki_ = ki * sample_s_;                       // pre-scaled by the sample period
    kd_ = sample_s_ > 0.0 ? kd / sample_s_ : 0.0;
    // Schedule the first compute() to run immediately.
    last_time_ = Clock::now() - std::chrono::duration_cast<Clock::duration>(
                   std::chrono::duration<double>(sample_s_));
  }

  // Bumpless transfer: seed the integral term with the current output.
  void initialize(double current_input, double current_output)
  {
    i_term_ = clamp(current_output);
    last_input_ = current_input;
  }

  void set_setpoint(double setpoint) { setpoint_ = setpoint; }
  double setpoint() const { return setpoint_; }

  // Returns true and writes a new output if the sample period has elapsed.
  bool compute(double current_input, double & output)
  {
    const auto now = Clock::now();
    const double dt = std::chrono::duration<double>(now - last_time_).count();
    if (dt < sample_s_) {
      return false;
    }
    const double error = setpoint_ - current_input;
    i_term_ = clamp(i_term_ + ki_ * error);
    const double d_input = current_input - last_input_;
    output = clamp(kp_ * error + i_term_ - kd_ * d_input);
    last_input_ = current_input;
    last_time_ = now;
    return true;
  }

private:
  using Clock = std::chrono::steady_clock;

  double clamp(double v) const { return std::min(std::max(v, out_min_), out_max_); }

  double kp_, ki_, kd_;
  double setpoint_, out_min_, out_max_, sample_s_;
  double i_term_ = 0.0;
  double last_input_ = 0.0;
  Clock::time_point last_time_;
};

}  // namespace lds_ros2
