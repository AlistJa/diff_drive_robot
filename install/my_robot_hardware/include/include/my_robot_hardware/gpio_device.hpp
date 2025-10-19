#pragma once

#include <cstdint>
#include <string>
#include <pigpiod_if2.h>
#include <memory>

namespace Ddbot_control {
// pin assignments
const uint8_t PWM_L_FWD = 21;
//const int MOTOR_L_FWD = 26;
const uint8_t PWM_L_REV = 26;
//const int MOTOR_L_REV = 13;
const uint8_t PWM_R_FWD = 20;
//const int MOTOR_R_FWD = 19;
const uint8_t PWM_R_REV = 19;
//const int MOTOR_R_REV = 6;
const uint16_t MAX_RPM = 280;
const float PI = 3.14159;
const uint16_t MAX_DUTY_CYCLE = 255;
const int16_t MIN_DUTY_CYCLE = -255;
const uint16_t NEUTRAL_DUTY_CYCLE = 0;
const uint8_t LEFT_MOTOR_ID = 1;
const uint8_t RIGHT_MOTOR_ID = 2;

class GPIODevice {
public:
  GPIODevice();
  ~GPIODevice();
  bool init();
  double getVelocityRadianPerSec(int16_t motor_id);
  void setTargetVelocityRadianPerSec(int16_t motor_id, double target_velocity_rads_per_sec);
  void deactivate() {
    setDutyCycle(PWM_L_FWD, PWM_L_REV, NEUTRAL_DUTY_CYCLE);
    setDutyCycle(PWM_R_FWD, PWM_R_REV, NEUTRAL_DUTY_CYCLE);
  }


private:
  bool enableMotor(uint8_t pin_fwd, uint8_t pin_rev);
  bool setDutyCycle(uint8_t pin_fwd, uint8_t pin_rev, int16_t duty_cycle);
  int pi;
  int16_t left_motor_duty_cycle_;
  int16_t right_motor_duty_cycle_;
};
} // namespace Ddbot_control