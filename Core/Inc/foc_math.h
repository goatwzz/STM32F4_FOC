#ifndef FOC_MATH_H
#define FOC_MATH_H
#include <stdint.h>

#define FOC_PI 3.14159265358979323846f
#define FOC_TWO_PI (2.0f * FOC_PI)
typedef struct { float d, q; } FOC_DQ;
typedef struct { float a, b, c; } FOC_Duty;
typedef struct { float kp, ki, integral, previous_error; } FOC_PIController;

float FOC_Clamp(float value, float low, float high);
float FOC_Wrap(float angle);
void FOC_SinCos(float angle, float *sine, float *cosine);
int32_t FOC_EncoderDelta(uint16_t raw, uint16_t previous);
float FOC_Slew(float target, float previous, float rate, float dt);
float FOC_PIUpdate(FOC_PIController *pi, float error, float dt, float limit);
FOC_DQ FOC_ClarkePark(float ia, float ib, float sine, float cosine);
/* Common-mode injection, equivalent to centered space-vector PWM. */
FOC_Duty FOC_Modulate(FOC_DQ voltage, float sine, float cosine);
void FOC_LimitVector(FOC_DQ *value, float limit);
#endif
