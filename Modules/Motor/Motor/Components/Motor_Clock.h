/* SPDX-License-Identifier: GPL-3.0-or-later */
/* Copyright (C) 2025 FireSourcery. License: https://github.com/FireSourcery/FireSourcery_Library/blob/main/LICENSE */
#pragma once

/******************************************************************************/
/*!
    @file   Motor_Clock.h
    @brief  Time/Clock References.
*/
/******************************************************************************/
#include "Math/Angle/angle_speed_math.h"
#include <assert.h>


/*!
    @brief  PWM update frequency.
*/
#ifndef MOTOR_CONTROL_FREQ
#define MOTOR_CONTROL_FREQ (20000U)
#endif

#define MOTOR_CONTROL_PERIOD_US (1000000U / MOTOR_CONTROL_FREQ)

/*!
    @brief  The I loop's rate: the take, the PI, and the requests the PI runs on, the torque ramp and field weakening.
    @note   Their coefficients are per I loop cycle: the PI's [SampleFreq], [TorqueRampSlope_PuPerTick], [IfwGain], and MOTOR_TORQUE_CYCLES.
    @remark Built: the I loop every control cycle, MOTOR_I_LOOP_FREQ equal to MOTOR_CONTROL_FREQ, Motor_FOC_AngleControl().
            Kept for a divided I loop, MOTOR_CONTROL_FREQ / MOTOR_I_LOOP_DIVIDER, as on a board that can't fit the requests and the PI in every control cycle: the alternating form, whose PI write loads at the bottom.
    @see    [CurrentLoopSequences.md § Loads at the Bottom](../../Docs/Design/CurrentLoopSequences.md#loads-at-the-bottom-bottom)
*/
#ifndef MOTOR_I_LOOP_FREQ
#define MOTOR_I_LOOP_FREQ MOTOR_CONTROL_FREQ
#endif

/*!
    @brief  Control cycles per I loop cycle, the analog cycle's period. 1 as built.
*/
#define MOTOR_I_LOOP_DIVIDER (MOTOR_CONTROL_FREQ / MOTOR_I_LOOP_FREQ)

#ifndef MOTOR_SPEED_LOOP_FREQ
#define MOTOR_SPEED_LOOP_FREQ (1000U)
#endif


/*!
    @brief  ANGLE_DT_MAX <=> 1/2 electrical cycle <=> Fs/2 electrical cps
    @see    [TwoBases.md § Two complementary bases](../../Docs/Design/MotorElectrical/TwoBases.md#two-complementary-bases)
*/
#define MOTOR_ANGLE_FREQ_MAX    ANGLE_FREQ_NYQUIST(MOTOR_CONTROL_FREQ)
#define MOTOR_ANGLE_DT_MAX_RADS ANGLE_DT_MAX_RADS(MOTOR_CONTROL_FREQ)
#define MOTOR_ANGLE_DT_MAX_RPM  ANGLE_DT_MAX_RPM(MOTOR_CONTROL_FREQ)

/*!
    @remark Motor_Config use.
*/
#define CYCLES_OF_MS(Freq, Milliseconds)    ((uint32_t)((uint32_t)Milliseconds * Freq / 1000U))
#define MS_OF_CYCLES(Freq, Cycles)          ((uint32_t)((uint32_t)Cycles * 1000U / Freq))

#define MOTOR_CONTROL_CYCLES(Milliseconds)  CYCLES_OF_MS(MOTOR_CONTROL_FREQ, Milliseconds)
#define MOTOR_CONTROL_TIME_MS(Cycles)       MS_OF_CYCLES(MOTOR_CONTROL_FREQ, Cycles)

/*!
    @brief  Ramp Time.
    @note   The torque requests step at the I loop's rate: every control cycle as built.
*/
#define MOTOR_TORQUE_CYCLES(Milliseconds)   CYCLES_OF_MS(MOTOR_I_LOOP_FREQ, Milliseconds)
#define MOTOR_TORQUE_TIME_MS(Cycles)        MS_OF_CYCLES(MOTOR_I_LOOP_FREQ, Cycles)

#define MOTOR_I_CYCLES(Milliseconds)        CYCLES_OF_MS(MOTOR_I_LOOP_FREQ, Milliseconds)
#define MOTOR_I_TIME_MS(Cycles)             MS_OF_CYCLES(MOTOR_I_LOOP_FREQ, Cycles)

#define MOTOR_SPEED_CYCLES(Milliseconds)    CYCLES_OF_MS(MOTOR_SPEED_LOOP_FREQ, Milliseconds)
#define MOTOR_SPEED_TIME_MS(Cycles)         MS_OF_CYCLES(MOTOR_SPEED_LOOP_FREQ, Cycles)

static inline uint32_t _Motor_MillisOf(uint32_t controlCycles) { return MOTOR_CONTROL_TIME_MS(controlCycles); }
static inline uint32_t _Motor_ControlCyclesOf(uint32_t millis) { return MOTOR_CONTROL_CYCLES(millis); }
