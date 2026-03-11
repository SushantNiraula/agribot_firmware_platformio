#ifndef DIFFERENTIALDRIVE_H
#define DIFFERENTIALDRIVE_H

#include <Arduino.h>

class DifferentialDrive {
  private:
    float wheel_radius, wheel_base, meters_per_tick;
    float x_pos = 0.0, y_pos = 0.0, theta = 0.0;
    int32_t prev_left_ticks = 0, prev_right_ticks = 0;
  public:
    DifferentialDrive(float w_radius, float w_base, int cpr) {
      wheel_radius = w_radius; wheel_base = w_base;
      meters_per_tick = (2.0 * PI * wheel_radius) / (float)cpr;
    }
    void getWheelRPMs(float v, float w, float &target_rpm_l, float &target_rpm_r) {
      float v_left = v - (w * wheel_base / 2.0);
      float v_right = v + (w * wheel_base / 2.0);
      target_rpm_l = (v_left * 60.0) / (2.0 * PI * wheel_radius);
      target_rpm_r = (v_right * 60.0) / (2.0 * PI * wheel_radius);
    }
    void updateOdometry(int32_t current_left_ticks, int32_t current_right_ticks) {
      int32_t delta_l = current_left_ticks - prev_left_ticks;
      int32_t delta_r = current_right_ticks - prev_right_ticks;
      float dist_l = delta_l * meters_per_tick;
      float dist_r = delta_r * meters_per_tick;
      float dist_c = (dist_r + dist_l) / 2.0;
      float d_theta = (dist_r - dist_l) / wheel_base;
      x_pos += dist_c * cos(theta + (d_theta / 2.0));
      y_pos += dist_c * sin(theta + (d_theta / 2.0));
      theta += d_theta;
      if (theta > PI) theta -= 2.0 * PI;
      if (theta < -PI) theta += 2.0 * PI;
      prev_left_ticks = current_left_ticks; 
      prev_right_ticks = current_right_ticks;
    }
    float getX() { return x_pos; }
    float getY() { return y_pos; }
    float getTheta() { return theta; }
};

#endif