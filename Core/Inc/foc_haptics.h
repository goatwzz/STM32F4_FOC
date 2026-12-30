#ifndef FOC_HAPTICS_H
#define FOC_HAPTICS_H

#include <stdint.h>

/*
 * Dual-axis haptic & tactile interaction engine:
 *   - Asymmetric bilateral force feedback (3.2x obstacle wall on hand axis,
 *     gentle link_limit cap on blocked axis, true-stall gating, 180-240 RPM brake)
 *   - Multi-mode tactile knob workbench (3-gear detent, ratchet/teeth, spring,
 *     damped spring, free dial, inertia glide, precision PID absolute homing)
 *
 * Pure control/algorithm module with zero HAL/hardware register dependency.
 */

void FOC_Haptics_StartLink(uint8_t leader, int16_t limit);
uint8_t FOC_Haptics_LinkLeader(void);
void FOC_Haptics_ComputeLink(float dt, const float pos[2], const float vel[2],
                             const float fvel[2], float out_iq[2]);

void FOC_Haptics_StartKnob(void);
uint8_t FOC_Haptics_KnobValid(int code);
float FOC_Haptics_KnobOrigin(unsigned axis);
int FOC_Haptics_KnobCode(uint8_t knob_running);
uint8_t FOC_Haptics_KnobGear(uint8_t knob_running);
void FOC_Haptics_SetGear(int next, uint8_t knob_running);
void FOC_Haptics_KnobSelect(int code, const float pos[2], const float vel[2],
                            uint8_t knob_running);
void FOC_Haptics_AbsoluteHome(const float pos[2], const float vel[2],
                              const uint16_t last_raw[2],
                              uint16_t first, uint16_t second,
                              uint8_t knob_running);
uint8_t FOC_Haptics_ComputeKnob(float dt, const float pos[2], const float vel[2],
                                const float fvel[2], const float iq_cmd[2],
                                const float iq_dir[2], float out_iq[2],
                                uint8_t *travel_stop_axis);

#endif
