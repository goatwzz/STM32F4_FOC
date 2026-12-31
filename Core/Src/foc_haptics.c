#include "foc_haptics.h"
#include "foc_config.h"
#include "foc_math.h"
#include "torque_control.h"
#include <math.h>
#include <string.h>

/* ==== 1. Bilateral Haptic Link State ==== */

static uint8_t link_leader; /* 0 bilateral, 1 or 2 passive leader */
static float link_sign, link_limit, link_slip, link_wall_bias;

/* ==== 2. Tactile Knob Workbench State ==== */

/* Positions stay relative to session start. Local anchors allow switching
 * tactile effects without a jump or losing the original home direction. */
typedef struct {
  float anchor;
  float tooth;
  float coast;
  float integral;
  float slow_time;
  float push_time;
} KnobAxis;

static KnobAxis feel[2];
static int effect;
static uint8_t gear, detent_ready[2];
/* A confirmed opposing current permits extended travel without moving zero. */
static uint8_t end_loaded[2];

static const float spacing = FOC_TWO_PI / 6.0f; /* 60 deg per gear */
static const float glide_limit = 8.0f;          /* rad/s */

/* ==== 3. Bilateral Force Feedback Engine ==== */

void FOC_Haptics_StartLink(uint8_t leader, int16_t limit)
{
  link_leader = leader;
  link_sign = limit < 0 ? -1.0f : 1.0f;
  link_limit = fminf(FOC_CURRENT_LIMIT_A, fabsf((float)limit) * 0.001f);
  link_slip = 0.0f;
  link_wall_bias = 0.0f;
}

uint8_t FOC_Haptics_LinkLeader(void)
{
  return link_leader;
}

/* Bilateral coupling keeps the engagement reference even under saturation.
 * Asymmetric force scaling: when one shaft is blocked and the hand keeps
 * turning the other shaft beyond 5 deg, amplify resistance on the hand side
 * (up to 3.2x / 320 mA) while keeping the blocked side gently capped at
 * link_limit (100 mA) so it neither rams the obstacle nor whips on release. */
void FOC_Haptics_ComputeLink(float dt, const float pos[2], const float vel[2],
                             const float fvel[2], float out_iq[2])
{
  float delta = pos[0] - link_sign * pos[1];
  float relative = fvel[0] - link_sign * fvel[1];

  if (!link_leader) {
    if (fabsf(delta) < 0.035f) {
      link_wall_bias *= fmaxf(0.0f, 1.0f - 8.0f * dt);
    } else {
      float sgn = delta >= 0.0f ? 1.0f : -1.0f;
      float pull1 = sgn * fvel[0];
      float pull2 = -sgn * link_sign * fvel[1];
      float net_pull = fmaxf(pull1, 0.0f) - fmaxf(pull2, 0.0f);
      link_wall_bias = FOC_Clamp(link_wall_bias + 12.0f * net_pull * dt, -1.0f, 1.0f);
    }
    float closing = delta < 0.0f ? relative : -relative;
    float scale = 1.0f / (1.0f + 0.65f * fmaxf(closing, 0.0f));
    float base = FOC_Clamp(1.15f * delta * scale + 0.012f * relative,
                           -link_limit, link_limit);
    float wall_limit = fminf(0.320f, link_limit * 3.2f);
    float wall_extra_limit = fmaxf(0.0f, wall_limit - link_limit);
    float extra_angle = delta - FOC_Clamp(delta, -0.087f, 0.087f);
    float wall_extra = FOC_Clamp(3.20f * extra_angle * scale,
                                 -wall_extra_limit, wall_extra_limit);
    /* Only engage the obstacle wall when the remote shaft is actually stalled
     * or resisting (follow speed < 19 RPM), never during unloaded fast tracking. */
    float sgn = delta >= 0.0f ? 1.0f : -1.0f;
    float follow1 = -sgn * fvel[0];
    float follow2 = sgn * link_sign * fvel[1];
    float blocked1 = FOC_Clamp((2.0f - follow1) / 1.5f, 0.0f, 1.0f);
    float blocked2 = FOC_Clamp((2.0f - follow2) / 1.5f, 0.0f, 1.0f);
    float w1 = (0.5f + 0.5f * link_wall_bias) * blocked2;
    float w2 = (0.5f - 0.5f * link_wall_bias) * blocked1;
    out_iq[0] = FOC_Clamp(-(base + w1 * wall_extra), -wall_limit, wall_limit);
    out_iq[1] = FOC_Clamp(link_sign * (base + w2 * wall_extra), -wall_limit, wall_limit);
  } else {
    /* Preserve the original slip behavior for the passive leader modes. */
    float error = FOC_Clamp(delta - link_slip, -0.40f, 0.40f);
    link_slip = delta - error;
    float effort = FOC_Clamp(0.20f * error + 0.006f * relative, -link_limit, link_limit);
    out_iq[0] = link_leader == 1U ? 0.0f : -effort;
    out_iq[1] = link_leader == 2U ? 0.0f : effort * link_sign;
  }

  /* Speed taper & protective braking: bilateral mode allows free unloaded hand
   * turning up to 180 RPM, then smoothly brakes toward 240 RPM well below the
   * 400/600 RPM overspeed ceiling. Passive-leader keeps legacy 75-135 RPM brake. */
  float threshold = FOC_TWO_PI * (link_leader ? 1.25f : 3.0f);
  for (uint8_t i = 0U; i < 2U; ++i) {
    float iq = out_iq[i];
    float v = vel[i];
    if (iq * v > 0.0f) {
      iq *= FOC_Clamp((FOC_VELOCITY_LIMIT - fabsf(v)) / 2.0f, 0.0f, 1.0f);
    }
    if (fabsf(v) > threshold) {
      float brake = link_limit * FOC_Clamp((fabsf(v) - threshold) / (FOC_TWO_PI * 1.0f),
                                           0.0f, 1.0f);
      iq = v > 0.0f ? fminf(iq, -brake) : fmaxf(iq, brake);
    }
    out_iq[i] = iq;
  }
}

/* ==== 4. Tactile Knob Workbench Engine ==== */

void FOC_Haptics_StartKnob(void)
{
  effect = 0;
  memset(feel, 0, sizeof(feel));
  gear = 2U;
  end_loaded[0] = end_loaded[1] = 0U;
  detent_ready[0] = detent_ready[1] = 1U;
}

uint8_t FOC_Haptics_KnobValid(int code)
{
  return code == 2 || (code >= KNOB_TEETH && code <= KNOB_GLIDE) ||
         code == KNOB_HOME || (code >= KNOB_DAMPED && code <= KNOB_DAMPED_MAX);
}

float FOC_Haptics_KnobOrigin(unsigned axis)
{
  return axis < 2U ? feel[axis].anchor : 0.0f;
}

uint8_t FOC_Haptics_KnobGear(uint8_t knob_running)
{
  return (!effect && knob_running) ? gear : 0U;
}

int FOC_Haptics_KnobCode(uint8_t knob_running)
{
  return effect ? effect : FOC_Haptics_KnobGear(knob_running);
}

void FOC_Haptics_SetGear(int next, uint8_t knob_running)
{
  if (!FOC_Haptics_KnobGear(knob_running) || next < 1 || next > 3 || next == gear) return;
  gear = (uint8_t)next;
  /* A lagging or held shaft must not command the old gear back. */
  detent_ready[0] = detent_ready[1] = 0U;
}

void FOC_Haptics_KnobSelect(int code, const float pos[2], const float vel[2],
                            uint8_t knob_running)
{
  if (!knob_running) return;
  if (code >= 1 && code <= 3 && !effect) {
    FOC_Haptics_SetGear(code, knob_running);
    return;
  }
  if (!FOC_Haptics_KnobValid(code) || effect == code) return;
  if (code >= KNOB_DAMPED && effect >= KNOB_DAMPED) {
    effect = code;
    return;
  }
  effect = code == 2 ? 0 : code;
  gear = 2U;
  for (unsigned i = 0U; i < 2U; ++i) {
    float p = pos[i];
    if (code == KNOB_HOME) p = roundf(p / FOC_TWO_PI) * FOC_TWO_PI;
    feel[i] = (KnobAxis){.anchor = p};
    /* An already moving shaft can coast through a detent in less than the
     * normal push confirmation time. Capture its speed before removing torque. */
    if (code == KNOB_GLIDE && fabsf(vel[i]) >= 2.1f) {
      feel[i].coast = FOC_Clamp(vel[i], -glide_limit, glide_limit);
    }
    end_loaded[i] = 0U;
    detent_ready[i] = 1U;
  }
}

void FOC_Haptics_AbsoluteHome(const float pos[2], const float vel[2],
                              const uint16_t last_raw[2],
                              uint16_t first, uint16_t second,
                              uint8_t knob_running)
{
  if (!knob_running) return;
  FOC_Haptics_KnobSelect(KNOB_HOME, pos, vel, knob_running);
  uint16_t target[2] = {first, second};
  for (unsigned i = 0U; i < 2U; ++i) {
    feel[i].anchor = pos[i] +
        FOC_EncoderDelta(target[i], last_raw[i]) * (FOC_TWO_PI / 16384.0f);
  }
}

/* A short centering spring, then a shallow ramp to the snap threshold.
 * Outside the end detents the stiffer wall has a separate current budget. */
static float KnobCurrent(float center, float position, float velocity)
{
  float error = center - position;
  float x = fabsf(error);
  float travel = fmaxf(0.0f, x - 0.0022f); /* 0.13 degree dead band */
  float spring = 4.6f * fminf(travel, 0.036f);
  spring += 0.25f * fmaxf(0.0f, travel - 0.036f);
  uint8_t wall = (position * center > 0.0f && fabsf(position) > spacing);
  if (wall) spring += 0.65f * fmaxf(0.0f, travel - 0.036f);
  float limit = FOC_HAPTIC_CURRENT_LIMIT_A;
  float restoring = copysignf(fminf(spring, limit), error);
  float vd = fabsf(velocity) > 0.06f ? velocity : 0.0f;
  float iq = FOC_Clamp(restoring - 0.025f * vd, -limit, limit);
  if (iq * velocity > 0.0f) {
    iq *= FOC_Clamp((7.0f - fabsf(velocity)) / 2.0f, 0.0f, 1.0f);
  }
  return iq;
}

static float EffectCurrent(unsigned i, float dt, const float pos[2],
                           const float vel[2], const float fvel[2])
{
  KnobAxis *k = &feel[i];
  float x = pos[i] - k->anchor;
  float v = vel[i];
  float iq = 0.0f;

  if (effect == KNOB_HOME) {
    /* Dedicated PID homing with bounded integral to eliminate static cogging offset. */
    float ax = fabsf(x);
    float travel = fmaxf(0.0f, ax - 0.0010f); /* 0.06 deg deadband */
    if (ax < 0.15f && ax > 0.0010f) {
      k->integral = FOC_Clamp(k->integral - 4.5f * x * dt, -0.045f, 0.045f);
    } else if (ax >= 0.15f) {
      k->integral = 0.0f;
    }
    float restore = copysignf(fminf(2.2f * travel, FOC_CURRENT_LIMIT_A), -x) + k->integral;
    float vf = fvel[i];
    float vd = fabsf(vf) > 0.06f ? vf : 0.0f;
    float hiq = FOC_Clamp(restore - 0.024f * vd, -FOC_CURRENT_LIMIT_A, FOC_CURRENT_LIMIT_A);
    if (hiq * vf > 0.0f) hiq *= FOC_Clamp((6.0f - fabsf(vf)) / 2.0f, 0.0f, 1.0f);
    return hiq;
  }

  if (effect == KNOB_TEETH) {
    /* Advance the output only on positive M1 clicks. Reverse clicks
     * reset the handle without pulling M2 back. Limit queued travel when
     * the output is held. M1 is processed before M2 in each control tick. */
    const float pitch = FOC_TWO_PI / 24.0f;
    float gap = x - k->tooth;
    if (!i) {
      if (fabsf(gap) > 0.56f * pitch) {
        float step = pitch * roundf(gap / pitch);
        k->tooth += step;
        float follower = pos[1] - feel[1].anchor;
        if (step > 0.0f && feel[1].tooth - follower < 2.0f * pitch) {
          feel[1].tooth += fminf(step, 2.0f * pitch);
        }
      }
      iq = -0.58f * (x - k->tooth) - 0.008f * fvel[i];
    } else {
      /* The output pawl can also be advanced directly, never decremented.
       * Use low-lag fast_velocity so M2 locks onto each tooth without buzz. */
      if (gap > 0.65f * pitch) k->tooth = pitch * roundf(x / pitch);
      iq = KnobCurrent(k->tooth, x, fvel[i]);
    }
  } else if (effect == KNOB_SPRING || effect >= KNOB_DAMPED) {
    float damping = effect == KNOB_SPRING ? 0.0f : 0.00060f * (float)(effect - KNOB_DAMPED);
    /* Use low-lag fast_velocity (0.65 ms) for viscous damping to eliminate
     * 11 Hz phase-lag limit cycles at high damping while keeping crisp spring feel. */
    float vf = fvel[i];
    float vd = fabsf(vf) > 0.08f ? vf : 0.0f;
    /* A/rad: firmer plain spring, unchanged damped response and current cap. */
    const float stiffness = effect == KNOB_SPRING ? 0.520f : 0.360f;
    iq = -stiffness * x - damping * vd;
  } else if (effect == KNOB_GLIDE) {
    /* Latch once per push. Re-sampling every speed peak creates positive
     * feedback. A brief cogging dip should not release the speed latch. */
    if (k->coast == 0.0f) {
      k->push_time = fabsf(v) > 1.35f ? k->push_time + dt : 0.0f;
      if (k->push_time >= 0.012f) {
        k->coast = FOC_Clamp(v, -glide_limit, glide_limit);
        k->push_time = 0.0f;
      }
    }
    if (k->coast != 0.0f) {
      float ratio = v / k->coast;
      k->slow_time = ratio < 0.45f ? k->slow_time + dt : 0.0f;
      if (k->slow_time >= 0.042f || ratio < -0.25f) {
        k->coast = k->integral = k->slow_time = 0.0f;
      } else {
        float error = k->coast - v;
        k->integral = FOC_Clamp(k->integral + 0.12f * error * dt, -0.03f, 0.03f);
        iq = FOC_Clamp(0.027f * error + k->integral, -0.06f, 0.06f);
      }
    }
  }

  /* Free dial requests zero torque. All effects brake near overspeed. */
  if (fabsf(v) > 14.0f) {
    iq = -copysignf(0.06f, v);
  } else if (effect != KNOB_GLIDE && iq * v > 0.0f) {
    iq *= FOC_Clamp(((effect == KNOB_TEETH ? 6.0f : 10.0f) - fabsf(v)) / 2.0f, 0.0f, 1.0f);
  }
  return FOC_Clamp(iq, -FOC_CURRENT_LIMIT_A, FOC_CURRENT_LIMIT_A);
}

static float DetentCenter(const float pos[2])
{
  float center = (float)(gear - 2) * spacing;
  for (unsigned i = 0U; i < 2U; ++i) {
    float delta = pos[i] - feel[i].anchor - center;
    if (fabsf(delta) < FOC_PI * (12.0f / 180.0f)) detent_ready[i] = 1U;
    if (detent_ready[i] && fabsf(delta) > FOC_PI * (34.0f / 180.0f)) {
      int next = gear + (delta > 0.0f ? 1 : -1);
      if (next >= 1 && next <= 3) {
        FOC_Haptics_SetGear(next, 1U);
        /* The hand can reverse immediately. Only the lagging shaft must
         * reach the new detent before it is allowed to change gears. */
        detent_ready[i] = 1U;
        break;
      }
    }
  }
  return (float)(gear - 2) * spacing;
}

uint8_t FOC_Haptics_ComputeKnob(float dt, const float pos[2], const float vel[2],
                                const float fvel[2], const float iq_cmd[2],
                                const float iq_dir[2], float out_iq[2],
                                uint8_t *travel_stop_axis)
{
  *travel_stop_axis = 0U;
  float detent = !effect ? DetentCenter(pos) : 0.0f;
  for (uint8_t i = 0U; i < 2U; ++i) {
    if (effect) {
      out_iq[i] = EffectCurrent(i, dt, pos, vel, fvel);
    } else {
      /* Never rebase a detent. Beyond the end gear the spring saturates,
       * so extra travel adds no current. KnobCurrent tapers return drive
       * between 5 and 7 rad/s, even after a long manual displacement. */
      float rel = pos[i] - feel[i].anchor;
      float angle = fabsf(rel);
      if (angle < spacing + 0.1f) end_loaded[i] = 0U;
      if (angle > spacing + FOC_PI / 9.0f && rel * detent > 0.0f && rel * vel[i] > 0.0f &&
          copysignf(1.0f, rel) * iq_cmd[i] < -0.090f &&
          copysignf(1.0f, rel) * iq_dir[i] < -0.070f) {
        end_loaded[i] = 1U;
      }
      float travel_limit = end_loaded[i] ? 4.0f * FOC_PI : spacing + FOC_PI / 2.0f;
      if (angle > travel_limit) {
        *travel_stop_axis = (uint8_t)(i + 1U);
        return 0U;
      }
      out_iq[i] = KnobCurrent(detent, rel, fvel[i]);
    }
  }
  return 1U;
}
