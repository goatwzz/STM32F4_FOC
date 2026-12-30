#ifndef FOC_CONFIG_H
#define FOC_CONFIG_H

/* 2804 12N14P motor and INA240A2 schematic supplied by the user. */
#define FOC_MOTOR_PHASE_R_OHM       2.55f
#define FOC_MOTOR_PHASE_L_H         0.0009f
#define FOC_NOMINAL_BUS_V           12.0f /* default reference before live ADC3 bus reading */
#define FOC_BUS_V_MIN               6.0f
#define FOC_BUS_V_MAX               24.0f
#define FOC_BUS_V_CONFIRM_MS        300U
#define FOC_NTC_TRIP_DECI_C         950   /* 95.0 C over-temperature trip */
#define FOC_NTC_INVALID_DECI_C      (-9999)
#define FOC_THERMAL_CONFIRM_MS      500U
#define FOC_M1_POLE_PAIRS          7U
#define FOC_M2_POLE_PAIRS          7U
#define FOC_ADC_VDDA_MV            3320U
#define FOC_SHUNT_MOHM             10U
#define FOC_CURRENT_GAIN           50U
#define FOC_ADC0_CURRENT_SIGN      1
#define FOC_ADC1_CURRENT_SIGN      (-1)
#define FOC_ADC2_CURRENT_SIGN      1
#define FOC_ADC3_CURRENT_SIGN      (-1)
/* Physical ADC groups: 0=ADC1 PA0/PA1; 1=ADC2 PA2/PA3.
 * Six-combination hardware capture (2026-11-11) confirms PWM1->ADC2,
 * PWM2->ADC1. Per-channel polarity stays attached to the physical input. */
#define FOC_M1_ADC_GROUP           1U
#define FOC_M2_ADC_GROUP           0U
#define FOC_M1_CURRENT_SWAP_AB     0
#define FOC_M2_CURRENT_SWAP_AB     1
/* Physical enable 0=PD15, 1=PC4. Measured independently of ADC assignment. */
#define FOC_M1_ENABLE_INDEX         1U
#define FOC_M2_ENABLE_INDEX         0U

/* Current PI output is Vphase / Vbus (dimensionless), not volts.
 * Gains therefore depend on bus voltage. Start low and tune on the real motor.
 * All angle/velocity calculations use mechanical radians and rad/s. */
#define FOC_CURRENT_KP             0.16f    /* normalized duty / A */
#define FOC_CURRENT_KI             450.0f   /* normalized duty / (A.s), nominal R/L zero */
#define FOC_CURRENT_FILTER_S       0.00015f
#define FOC_PM_FLUX_WB             0.0035f /* same nominal estimate as the PMSM simulation */
#define FOC_CURRENT_LIMIT_A        0.100f
#define FOC_HAPTIC_CURRENT_LIMIT_A 0.180f   /* crisp tactile detent peak for KNOB */
#define FOC_LINK_WALL_LIMIT_A      0.380f   /* strong blocked-obstacle wall peak for bilateral LINK */
#define FOC_PHASE_TRIP_A           1.500f
#define FOC_VOLTAGE_LIMIT          0.160f   /* |Vdq| / Vbus, headroom for 380 mA haptic wall */
#define FOC_ALIGN_VOLTAGE          0.045f /* 0.576 V @12.8 V; normal Iq limit unchanged */
#define FOC_ALIGN_HOLD_MS          600U
#define FOC_ALIGN_TURNS            3U
#define FOC_ALIGN_MS_PER_TURN      1500U
#define FOC_ALIGN_SWEEP_MS         (FOC_ALIGN_TURNS * FOC_ALIGN_MS_PER_TURN)
#define FOC_ALIGN_SETTLE_MS        600U
#define FOC_ALIGN_TRAVEL_TOLERANCE 0.12f
#define FOC_ALIGN_SENSE_WINDOW_MS  100U /* average only the final stationary field */
#define FOC_ALIGN_MIN_SAMPLES      32U
#define FOC_ALIGN_RELEASE_MS       200U /* reference initFOC releases voltage before loopFOC */
#define FOC_OWNER_HOLD_MS          150U
#define FOC_OWNER_SENSE_MS         50U
#define FOC_OWNER_TOTAL_MS         (2U * FOC_OWNER_HOLD_MS)
#define FOC_OWNER_MIN_MA           25.0f
/* On an ownership failure, measure PWM x EN combinations before stopping.
 * This never authorizes closed-loop operation after a failed ownership check. */
#define FOC_ROUTE_CASES             6U
#define FOC_ROUTE_BLANK_MS          2U
#define FOC_ROUTE_HOLD_MS           150U
#define FOC_ROUTE_SENSE_MS          50U
#define FOC_TRACKING_BLANK_MS      50U
#define FOC_TRACKING_CONFIRM_MS    80U
#define FOC_TRACKING_ERROR_A       0.220f
/* A/(rad/s). Interpolate on absolute speed target, not noisy feedback. */
#define FOC_SPEED_KP_CREEP        0.033f   /* up to 5 RPM */
#define FOC_SPEED_KP_CREEP_M2     0.032f   /* blend to common gain at 10 RPM */
#define FOC_SPEED_KP_LOW          0.030f   /* 10 RPM */
#define FOC_SPEED_KP_20           0.0460f  /* keep midrange tuning independent */
#define FOC_SPEED_KP_HIGH         0.019f   /* 70 RPM and up */
#define FOC_SPEED_KP               0.034f  /* 35 RPM */
#define FOC_POSITION_SPEED_KP      0.0260f /* velocity PI in position mode */
#define FOC_SPEED_KI               0.065f   /* A / rad */
#define FOC_SPEED_FILTER_S         0.005f
#define FOC_SPEED_LOOP_MS          1U
#define FOC_OUTER_TRACE_EVERY      40U /* 20 kHz / 40 = ~500 Hz, ~1.024 s retained */
#define FOC_POSITION_LOOP_MS       5U
#define FOC_POSITION_KP            13.5f     /* (rad/s) / rad */
/* Dedicated velocity mode. Position, current roll-off and haptics keep
 * their original 100 RPM scaling. */
#define FOC_SPEED_TARGET_RPM       200
#define FOC_SPEED_MARGIN_RAD_S     (150.0f * FOC_TWO_PI / 60.0f)
#define FOC_VELOCITY_LIMIT         10.4719755f /* 100 RPM */
#define FOC_ACCELERATION_LIMIT     10.0f    /* rad/s^2 */
#define FOC_IQ_SLEW_A_PER_S        0.20f /* direct-current mode */
/* SimpleFOC v2.2.1 default velocity-PID ramp. At 2 ms it permits 2 A,
 * exceeding the entire +/-100 mA target span, so feedback correction passes.
 * Shape commanded motion with FOC_ACCELERATION_LIMIT before the speed PI. */
#define FOC_SPEED_IQ_SLEW_A_PER_S  1000.0f /* speed/position; hardware validation pending */
#define FOC_OVERSPEED_RAD_S        41.887902f /* 400 RPM */
/* Manual input only. Never changes the powered speed command limit. */
#define FOC_HAND_PEAK_RAD_S        (10.0f * FOC_TWO_PI) /* 600 RPM */
#define FOC_ENCODER_TIMEOUT_MS     30U
#define FOC_ADC_TIMEOUT_MS         3U
#define FOC_SAMPLE_RATE_TOLERANCE  0.10f
#define FOC_FOREGROUND_TIMEOUT_MS  50U
#define FOC_POSITION_TRAVEL_RAD    6.28318530718f
#define FOC_POSITION_TOLERANCE_RAD 0.035f   /* about two degrees */
#define FOC_SETTLE_SPEED_RAD_S     0.20f
#define FOC_SETTLE_MS              500U

/* Voltage-limited open-loop control, stopped explicitly by KEY3. */
#define FOC_OPENLOOP_DUTY_Q15      2621U
#define FOC_OPENLOOP_M1_SIGN       (-1)
#define FOC_OPENLOOP_M2_SIGN       1
#define FOC_ENABLE_FLASH_WRITE_TEST 0 /* existing self-test erases the last 4 KB */

#if FOC_M1_POLE_PAIRS < 2 || FOC_M2_POLE_PAIRS < 2
#error "This baseline's alignment requires >= 2 pole pairs"
#endif
#if FOC_ALIGN_SENSE_WINDOW_MS >= FOC_ALIGN_SETTLE_MS
#error "Alignment current averaging window must be shorter than settle time"
#endif
#if FOC_ALIGN_TURNS < 1 || FOC_ALIGN_TURNS > 3
#error "Baseline alignment sweep supports one to three electrical turns"
#endif
#if FOC_M1_ADC_GROUP > 1 || FOC_M2_ADC_GROUP > 1 || FOC_M1_ADC_GROUP == FOC_M2_ADC_GROUP
#error "Each PWM motor must have a distinct ADC group"
#endif
#if FOC_OWNER_SENSE_MS >= FOC_OWNER_HOLD_MS
#error "Ownership current averaging must be shorter than the hold"
#endif
#if FOC_ROUTE_CASES != 6 || FOC_ROUTE_SENSE_MS >= FOC_ROUTE_HOLD_MS
#error "Wiring diagnostic requires six combinations and a shorter averaging window"
#endif
#if FOC_M1_ENABLE_INDEX > 1 || FOC_M2_ENABLE_INDEX > 1 || FOC_M1_ENABLE_INDEX == FOC_M2_ENABLE_INDEX
#error "Each PWM motor must have a distinct physical enable pin"
#endif
#endif
