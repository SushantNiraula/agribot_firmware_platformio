#ifndef BTS7960MOTOR_H
#define BTS7960MOTOR_H

#include <Arduino.h>

class BTS7960Motor {
  private:
    int l_pwm_pin, r_pwm_pin, en1_pin, en2_pin, l_pwm_channel, r_pwm_channel;
    int pwm_max = 255;
  public:
    BTS7960Motor(int lpwm, int rpwm, int en1, int en2, int l_ch, int r_ch){
      l_pwm_pin = lpwm; r_pwm_pin = rpwm; en1_pin = en1; en2_pin = en2;
      l_pwm_channel = l_ch; r_pwm_channel = r_ch;
    }
    void begin(int pwm_hz, int pwm_res_bits){
      pinMode(en1_pin, OUTPUT); pinMode(en2_pin, OUTPUT);
      digitalWrite(en1_pin, HIGH); digitalWrite(en2_pin, HIGH);
      ledcSetup(l_pwm_channel, pwm_hz, pwm_res_bits); ledcAttachPin(l_pwm_pin, l_pwm_channel);
      ledcSetup(r_pwm_channel, pwm_hz, pwm_res_bits); ledcAttachPin(r_pwm_pin, r_pwm_channel);
      setSpeed(0);
    }
    void setSpeed(int speed){
      if(speed > pwm_max) speed = pwm_max;
      if(speed < -pwm_max) speed = -pwm_max;
      if(speed > 0){
        ledcWrite(l_pwm_channel, speed); ledcWrite(r_pwm_channel, 0);
      } else if (speed < 0){
        ledcWrite(l_pwm_channel, 0); ledcWrite(r_pwm_channel, -speed); 
      } else {
        ledcWrite(l_pwm_channel, 0); ledcWrite(r_pwm_channel, 0);
      }
    }
};

#endif