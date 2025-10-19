#include <pigpiod_if2.h>
#include <iostream>
#include <cstdint>
#include "my_robot_hardware/gpio_device.hpp"
#include "rclcpp/rclcpp.hpp"

using namespace Ddbot_control;

GPIODevice::GPIODevice() {
  left_motor_duty_cycle_ = 0;
  right_motor_duty_cycle_ = 0;
}
GPIODevice::~GPIODevice() {
    pigpio_stop(pi);
}

double GPIODevice::getVelocityRadianPerSec(int16_t motor_id) {
  if (motor_id == LEFT_MOTOR_ID) {
    double rpm = (static_cast<double>(left_motor_duty_cycle_) / MAX_DUTY_CYCLE) * MAX_RPM;
    double rads_per_sec = (rpm * 2.0 * PI) / 60.0;
    return rads_per_sec;
  } else if (motor_id == RIGHT_MOTOR_ID) {
    double rpm = (static_cast<double>(right_motor_duty_cycle_) / MAX_DUTY_CYCLE) * MAX_RPM;
    double rads_per_sec = (rpm * 2.0 * PI) / 60.0;
    return rads_per_sec;
  }
  return 0.0;
}

  void GPIODevice::setTargetVelocityRadianPerSec(int16_t motor_id, double target_velocity_rads_per_sec) {
    // Convert rad/s to duty cycle
    double rpm = (target_velocity_rads_per_sec * 60.0) / (2.0 * PI);
    int16_t duty_cycle = static_cast<int16_t>((rpm / MAX_RPM) * MAX_DUTY_CYCLE);
/*     RCLCPP_INFO(rclcpp::get_logger("GPIODevice"), "Target velocity (rad/s): %f, RPM: %f, Duty Cycle: %d", 
                    target_velocity_rads_per_sec, rpm, duty_cycle);
 */    // Clamp duty cycle to valid range
    if (duty_cycle > MAX_DUTY_CYCLE) {
      duty_cycle = MAX_DUTY_CYCLE;
    } else if (duty_cycle < MIN_DUTY_CYCLE) {
      duty_cycle = MIN_DUTY_CYCLE;
    }
    RCLCPP_INFO(rclcpp::get_logger("GPIODevice"), "Target velocity (rad/s): %f, RPM: %f, Duty Cycle: %d", 
                  target_velocity_rads_per_sec, rpm, duty_cycle);
 
    // Set duty cycle for the appropriate motor
    if (motor_id == LEFT_MOTOR_ID) {
      setDutyCycle(PWM_L_FWD, PWM_L_REV, duty_cycle);
      left_motor_duty_cycle_ = duty_cycle;
    } else if (motor_id == RIGHT_MOTOR_ID) {
      setDutyCycle(PWM_R_FWD, PWM_R_REV, duty_cycle);
      right_motor_duty_cycle_ = duty_cycle;
    }
  }

bool GPIODevice::init() {
    bool motor_left_enabled = enableMotor(PWM_L_FWD, PWM_L_REV);
    bool motor_right_enabled = enableMotor(PWM_R_FWD, PWM_R_REV);

    return motor_left_enabled && motor_right_enabled;
}

bool GPIODevice::enableMotor(uint8_t pin_fwd, uint8_t pin_rev) {
    //handshake Pigpio daemon and setup pins
    char *addrStr = NULL;
    char *portStr = NULL;

    pi = pigpio_start(addrStr, portStr);
    if(pi < 0)
    {
        //printf("pigpio_start FAILED\n");
        return false;
    }
    //printf("pigpio_start SUCCESS\n");

    set_mode(pi, pin_fwd, PI_OUTPUT);
    set_mode(pi, pin_rev, PI_OUTPUT);
    //set_mode(pi, MOTOR_L_REV, PI_OUTPUT);

    gpio_write(pi, pin_fwd, PI_LOW);
    gpio_write(pi, pin_rev, PI_LOW);

    return true;
}
bool GPIODevice::setDutyCycle(uint8_t pin_fwd, uint8_t pin_rev, int16_t duty_cycle) {
    std::cout << "Forward: " << duty_cycle << std::endl;
    RCLCPP_INFO(rclcpp::get_logger("GPIODevice"), "Forward: %d", duty_cycle);
    if((duty_cycle < 60) && (duty_cycle > -60))
    {
      gpio_write(pi, pin_fwd, PI_LOW);
      gpio_write(pi, pin_rev, PI_LOW); 
    }
    else if((duty_cycle > 60))// && (duty_cycle > -.5))
    {

      //gpio_write(pi, pin_fwd, PI_LOW);
      //gpio_write(pi, pin_rev, PI_HIGH);
      set_PWM_dutycycle(pi, pin_fwd, duty_cycle /** 170*/);
      set_PWM_dutycycle(pi, pin_rev, PI_LOW);
    }
    
    else if((duty_cycle < -60))// && (duty_cycle > -1.5))
    {
      //gpio_write(pi, pin_fwd, PI_HIGH);
      //gpio_write(pi, pin_rev, PI_LOW);
      set_PWM_dutycycle(pi, pin_rev, -duty_cycle /** -170*/);
      set_PWM_dutycycle(pi, pin_fwd, PI_LOW);
    }

    return true;
}