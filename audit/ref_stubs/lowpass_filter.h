#pragma once
#include "pid.h"
class LowPassFilter {
public:
  LowPassFilter(float time_constant);
  float operator()(float x);
  float Tf, y_prev;
  unsigned long timestamp_prev;
};
