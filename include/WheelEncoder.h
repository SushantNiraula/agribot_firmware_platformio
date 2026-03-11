#ifndef WHEELENCODER_H
#define WHEELENCODER_H

#include <Arduino.h>

class WheelEncoder {
  private:
    volatile int32_t* count_ptr; 
    int ticks_per_rev;
    unsigned long prev_time; 
    int32_t prev_count;
  public:
    WheelEncoder(volatile int32_t* global_count_ptr, int cpr) {
      count_ptr = global_count_ptr; 
      ticks_per_rev = cpr;
      prev_time = 0; 
      prev_count = 0;
    }
    float getRPM() {
      unsigned long current_time = millis();
      unsigned long dt = current_time - prev_time;
      if (dt == 0) return 0.0; 
      noInterrupts(); 
      int32_t current_count = *count_ptr; 
      interrupts();
      int32_t delta_ticks = current_count - prev_count;
      float rpm = ((float)delta_ticks * 1000.0 * 60.0) / ((float)dt * ticks_per_rev);
      prev_count = current_count; 
      prev_time = current_time;
      return rpm;
    }
};

#endif