#include "foc_math.h"
#include <math.h>

float FOC_Clamp(float v, float low, float high)
{
  return (v < low) ? low : ((v > high) ? high : v);
}

float FOC_Wrap(float angle)
{
  angle = fmodf(angle, FOC_TWO_PI);
  return (angle < 0.0f) ? angle + FOC_TWO_PI : angle;
}

/* 256-step sine table extended by 65 entries so cos(x) = sin(x + pi/2)
 * requires no wrap-around branch in the 20 kHz current ISR. */
static const float foc_sin_lut[321] = {
   0.0000000f,  0.0245412f,  0.0490677f,  0.0735646f,  0.0980171f,  0.1224107f,  0.1467305f,  0.1709619f,
   0.1950903f,  0.2191012f,  0.2429802f,  0.2667128f,  0.2902847f,  0.3136817f,  0.3368899f,  0.3598950f,
   0.3826834f,  0.4052413f,  0.4275551f,  0.4496113f,  0.4713967f,  0.4928982f,  0.5141027f,  0.5349976f,
   0.5555702f,  0.5758082f,  0.5956993f,  0.6152316f,  0.6343933f,  0.6531728f,  0.6715590f,  0.6895405f,
   0.7071068f,  0.7242471f,  0.7409511f,  0.7572088f,  0.7730105f,  0.7883464f,  0.8032075f,  0.8175848f,
   0.8314696f,  0.8448536f,  0.8577286f,  0.8700870f,  0.8819213f,  0.8932243f,  0.9039893f,  0.9142098f,
   0.9238795f,  0.9329928f,  0.9415441f,  0.9495282f,  0.9569403f,  0.9637761f,  0.9700313f,  0.9757021f,
   0.9807853f,  0.9852776f,  0.9891765f,  0.9924795f,  0.9951847f,  0.9972905f,  0.9987955f,  0.9996988f,
   1.0000000f,  0.9996988f,  0.9987955f,  0.9972905f,  0.9951847f,  0.9924795f,  0.9891765f,  0.9852776f,
   0.9807853f,  0.9757021f,  0.9700313f,  0.9637761f,  0.9569403f,  0.9495282f,  0.9415441f,  0.9329928f,
   0.9238795f,  0.9142098f,  0.9039893f,  0.8932243f,  0.8819213f,  0.8700870f,  0.8577286f,  0.8448536f,
   0.8314696f,  0.8175848f,  0.8032075f,  0.7883464f,  0.7730105f,  0.7572088f,  0.7409511f,  0.7242471f,
   0.7071068f,  0.6895405f,  0.6715590f,  0.6531728f,  0.6343933f,  0.6152316f,  0.5956993f,  0.5758082f,
   0.5555702f,  0.5349976f,  0.5141027f,  0.4928982f,  0.4713967f,  0.4496113f,  0.4275551f,  0.4052413f,
   0.3826834f,  0.3598950f,  0.3368899f,  0.3136817f,  0.2902847f,  0.2667128f,  0.2429802f,  0.2191012f,
   0.1950903f,  0.1709619f,  0.1467305f,  0.1224107f,  0.0980171f,  0.0735646f,  0.0490677f,  0.0245412f,
   0.0000000f, -0.0245412f, -0.0490677f, -0.0735646f, -0.0980171f, -0.1224107f, -0.1467305f, -0.1709619f,
  -0.1950903f, -0.2191012f, -0.2429802f, -0.2667128f, -0.2902847f, -0.3136817f, -0.3368899f, -0.3598950f,
  -0.3826834f, -0.4052413f, -0.4275551f, -0.4496113f, -0.4713967f, -0.4928982f, -0.5141027f, -0.5349976f,
  -0.5555702f, -0.5758082f, -0.5956993f, -0.6152316f, -0.6343933f, -0.6531728f, -0.6715590f, -0.6895405f,
  -0.7071068f, -0.7242471f, -0.7409511f, -0.7572088f, -0.7730105f, -0.7883464f, -0.8032075f, -0.8175848f,
  -0.8314696f, -0.8448536f, -0.8577286f, -0.8700870f, -0.8819213f, -0.8932243f, -0.9039893f, -0.9142098f,
  -0.9238795f, -0.9329928f, -0.9415441f, -0.9495282f, -0.9569403f, -0.9637761f, -0.9700313f, -0.9757021f,
  -0.9807853f, -0.9852776f, -0.9891765f, -0.9924795f, -0.9951847f, -0.9972905f, -0.9987955f, -0.9996988f,
  -1.0000000f, -0.9996988f, -0.9987955f, -0.9972905f, -0.9951847f, -0.9924795f, -0.9891765f, -0.9852776f,
  -0.9807853f, -0.9757021f, -0.9700313f, -0.9637761f, -0.9569403f, -0.9495282f, -0.9415441f, -0.9329928f,
  -0.9238795f, -0.9142098f, -0.9039893f, -0.8932243f, -0.8819213f, -0.8700870f, -0.8577286f, -0.8448536f,
  -0.8314696f, -0.8175848f, -0.8032075f, -0.7883464f, -0.7730105f, -0.7572088f, -0.7409511f, -0.7242471f,
  -0.7071068f, -0.6895405f, -0.6715590f, -0.6531728f, -0.6343933f, -0.6152316f, -0.5956993f, -0.5758082f,
  -0.5555702f, -0.5349976f, -0.5141027f, -0.4928982f, -0.4713967f, -0.4496113f, -0.4275551f, -0.4052413f,
  -0.3826834f, -0.3598950f, -0.3368899f, -0.3136817f, -0.2902847f, -0.2667128f, -0.2429802f, -0.2191012f,
  -0.1950903f, -0.1709619f, -0.1467305f, -0.1224107f, -0.0980171f, -0.0735646f, -0.0490677f, -0.0245412f,
   0.0000000f,  0.0245412f,  0.0490677f,  0.0735646f,  0.0980171f,  0.1224107f,  0.1467305f,  0.1709619f,
   0.1950903f,  0.2191012f,  0.2429802f,  0.2667128f,  0.2902847f,  0.3136817f,  0.3368899f,  0.3598950f,
   0.3826834f,  0.4052413f,  0.4275551f,  0.4496113f,  0.4713967f,  0.4928982f,  0.5141027f,  0.5349976f,
   0.5555702f,  0.5758082f,  0.5956993f,  0.6152316f,  0.6343933f,  0.6531728f,  0.6715590f,  0.6895405f,
   0.7071068f,  0.7242471f,  0.7409511f,  0.7572088f,  0.7730105f,  0.7883464f,  0.8032075f,  0.8175848f,
   0.8314696f,  0.8448536f,  0.8577286f,  0.8700870f,  0.8819213f,  0.8932243f,  0.9039893f,  0.9142098f,
   0.9238795f,  0.9329928f,  0.9415441f,  0.9495282f,  0.9569403f,  0.9637761f,  0.9700313f,  0.9757021f,
   0.9807853f,  0.9852776f,  0.9891765f,  0.9924795f,  0.9951847f,  0.9972905f,  0.9987955f,  0.9996988f,
   1.0000000f
};

void FOC_SinCos(float angle, float *sine, float *cosine)
{
  /* Scale angle to [0, 256) using fast FPU truncation without libm floorf. */
  float scaled = angle * (256.0f / FOC_TWO_PI);
  int32_t whole = (int32_t)scaled;
  if (scaled < (float)whole) whole--;
  float frac = scaled - (float)whole;
  uint32_t idx = (uint32_t)whole & 255U;
  *sine = foc_sin_lut[idx] + frac * (foc_sin_lut[idx + 1U] - foc_sin_lut[idx]);
  *cosine = foc_sin_lut[idx + 64U] + frac * (foc_sin_lut[idx + 65U] - foc_sin_lut[idx + 64U]);
}

int32_t FOC_EncoderDelta(uint16_t raw, uint16_t previous)
{
  int32_t delta = (int32_t)(raw & 0x3FFFU) - (previous & 0x3FFFU);
  if (delta > 8192) delta -= 16384;
  if (delta < -8192) delta += 16384;
  return delta;
}

float FOC_Slew(float target, float previous, float rate, float dt)
{
  return previous + FOC_Clamp(target - previous, -rate * dt, rate * dt);
}

float FOC_PIUpdate(FOC_PIController *pi, float error, float dt, float limit)
{
  /* SimpleFOC v2.4.0 pid.cpp, D=0 (docs/SimpleFOC-LICENSE.txt).
   * Keep conditional integration and discard blocked error history. */
  float increment = 0.5f * pi->ki * dt * (error + pi->previous_error);
  float candidate = FOC_Clamp(pi->integral + increment, -limit, limit);
  float output = pi->kp * error + candidate;
  /* Conditional integration lets the integrator unwind while saturated. */
  if ((fabsf(output) <= limit) || (output * error < 0.0f))
  {
    pi->integral = candidate;
    pi->previous_error = error;
  }
  else pi->previous_error = 0.0f;
  return FOC_Clamp(pi->kp * error + pi->integral, -limit, limit);
}

FOC_DQ FOC_ClarkePark(float ia, float ib, float sine, float cosine)
{
  float beta = (ia + 2.0f * ib) * 0.57735026919f;
  FOC_DQ result = {ia * cosine + beta * sine, -ia * sine + beta * cosine};
  return result;
}

void FOC_LimitVector(FOC_DQ *value, float limit)
{
  float squared = value->d * value->d + value->q * value->q;
  if (squared > limit * limit)
  {
    float scale = limit / sqrtf(squared);
    value->d *= scale;
    value->q *= scale;
  }
}

FOC_Duty FOC_Modulate(FOC_DQ voltage, float sine, float cosine)
{
  float alpha = voltage.d * cosine - voltage.q * sine;
  float beta = voltage.d * sine + voltage.q * cosine;
  float a = alpha;
  float b = -0.5f * alpha + 0.86602540378f * beta;
  float c = -0.5f * alpha - 0.86602540378f * beta;
  float common = 0.5f * (fmaxf(a, fmaxf(b, c)) + fminf(a, fminf(b, c)));
  FOC_Duty duty = {FOC_Clamp(0.5f + a - common, 0.02f, 0.98f),
                  FOC_Clamp(0.5f + b - common, 0.02f, 0.98f),
                  FOC_Clamp(0.5f + c - common, 0.02f, 0.98f)};
  return duty;
}
