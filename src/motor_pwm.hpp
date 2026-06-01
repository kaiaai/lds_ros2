// Copyright 2026 KAIA.AI, MAKERSPET.COM
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0

// Software PWM on a Raspberry Pi GPIO via lgpio, used to spin host-driven LiDAR
// motors (Xiaomi LDS02RR, 3irobotix Delta-2A) through the Maker's Pet adapter's
// MOT_EN pin. Mirrors lds2d's gpiozero SoftwarePWM back end (the tested path).
//
// If the package is built without lgpio (LDS_HAVE_LGPIO undefined), constructing
// a MotorPwm throws — read-only use (self-spinning LD14P) still works.
#pragma once

#include <algorithm>
#include <stdexcept>
#include <string>

#ifdef LDS_HAVE_LGPIO
#include <lgpio.h>
#endif

namespace lds_ros2
{

class MotorPwm
{
public:
  // chip: gpiochip number. On the Raspberry Pi 5 (RP1) the 40-pin header is
  // usually gpiochip0 on recent kernels; older Pis / kernels may use 4.
  MotorPwm(int gpio, int freq_hz, int chip)
  : gpio_(gpio), freq_hz_(freq_hz)
  {
#ifdef LDS_HAVE_LGPIO
    handle_ = lgGpiochipOpen(chip);
    if (handle_ < 0) {
      throw std::runtime_error(
        "lgGpiochipOpen(" + std::to_string(chip) + ") failed (" +
        std::to_string(handle_) + "); is /dev/gpiochip" + std::to_string(chip) +
        " present and accessible?");
    }
    int rc = lgGpioClaimOutput(handle_, 0, gpio_, 0);
    if (rc < 0) {
      lgGpiochipClose(handle_);
      handle_ = -1;
      throw std::runtime_error(
        "lgGpioClaimOutput(GPIO" + std::to_string(gpio_) + ") failed (" +
        std::to_string(rc) + ")");
    }
    set_duty(0.0);
#else
    (void)chip;
    throw std::runtime_error(
      "this LiDAR needs the Pi to drive its motor, but lds_ros2 was built "
      "without lgpio; install liblgpio-dev and rebuild");
#endif
  }

  ~MotorPwm() { close(); }

  MotorPwm(const MotorPwm &) = delete;
  MotorPwm & operator=(const MotorPwm &) = delete;

  // duty in [0, 1].
  void set_duty(double duty)
  {
    duty = std::min(std::max(duty, 0.0), 1.0);
#ifdef LDS_HAVE_LGPIO
    if (handle_ >= 0) {
      if (duty <= 0.0) {
        // lgTxPwm(0) only stops the waveform and can leave the pad latched HIGH
        // (= MOT_EN full-on). Stop the PWM, then force the pad LOW so the motor
        // actually turns off.
        lgTxPwm(handle_, gpio_, static_cast<float>(freq_hz_), 0.0f, 0, 0);
        lgGpioWrite(handle_, gpio_, 0);
      } else {
        lgTxPwm(handle_, gpio_, static_cast<float>(freq_hz_),
                static_cast<float>(duty * 100.0), 0, 0);
      }
    }
#else
    (void)duty;
#endif
  }

  void close()
  {
#ifdef LDS_HAVE_LGPIO
    if (handle_ >= 0) {
      // Leave the pad driven LOW (motor off) *before* releasing the line; a line
      // released from a LOW state stays low, but one released mid-PWM stays high.
      lgTxPwm(handle_, gpio_, static_cast<float>(freq_hz_), 0.0f, 0, 0);
      lgGpioWrite(handle_, gpio_, 0);
      lgGpioFree(handle_, gpio_);
      lgGpiochipClose(handle_);
      handle_ = -1;
    }
#endif
  }

private:
  int gpio_;
  int freq_hz_;
#ifdef LDS_HAVE_LGPIO
  int handle_ = -1;
#endif
};

}  // namespace lds_ros2
