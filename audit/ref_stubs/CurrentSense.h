#pragma once
#include <cmath>
struct PhaseCurrent_s { float a, b, c; };
struct DQCurrent_s { float d, q; };
inline float _sin(float x) { return std::sin(x); }
inline float _cos(float x) { return std::cos(x); }
inline float _sqrt(float x) { return std::sqrt(x); }
constexpr float _1_SQRT3 = 0.57735026919f;
constexpr float _2_SQRT3 = 1.15470053838f;
class CurrentSense {
public:
  PhaseCurrent_s value;
  PhaseCurrent_s getPhaseCurrents() { return value; }
  float getDCCurrent(float motor_electrical_angle);
  DQCurrent_s getFOCCurrents(float angle_el);
};
