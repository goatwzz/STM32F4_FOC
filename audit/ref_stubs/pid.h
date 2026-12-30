#pragma once
#include <cmath>
extern unsigned long audit_us;
inline unsigned long _micros() { return audit_us; }
inline float _constrain(float x, float a, float b) { return x < a ? a : (x > b ? b : x); }
class PIDController {
public:
  PIDController(float P, float I, float D, float ramp, float limit);
  float operator()(float error);
  float P, I, D, output_ramp, limit, error_prev, output_prev, integral_prev;
  unsigned long timestamp_prev;
};
