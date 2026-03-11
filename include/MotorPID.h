#ifndef MOTORPID_H
#define MOTORPID_H

#include <Arduino.h>

class MotorPID {
  private:
    float kp, ki, kd, integral_error, prev_error;
    unsigned long prev_time; 
    int max_pwm = 255;
  public:
    MotorPID(float p, float i, float d) {
      kp = p; ki = i; kd = d;
      integral_error = 0; prev_error = 0; prev_time = millis();
    }
    int compute(float target_rpm, float current_rpm) {
      unsigned long now = millis();
      float dt = (now - prev_time) / 1000.0; 
      if (dt <= 0.0) return 0;
      float error = target_rpm - current_rpm;
      float p_term = kp * error;
      integral_error += error * dt;
      float i_max = max_pwm / ki;
      if (integral_error > i_max) integral_error = i_max;
      if (integral_error < -i_max) integral_error = -i_max;
      float i_term = ki * integral_error;
      float d_term = kd * ((error - prev_error) / dt);
      float output = p_term + i_term + d_term;
      prev_error = error; prev_time = now;
      if (output > max_pwm) output = max_pwm;
      if (output < -max_pwm) output = -max_pwm;
      return (int)output;
    }
    void reset() {
      integral_error = 0;
      prev_error = 0;
      prev_time = millis(); 
    }
};

#endif