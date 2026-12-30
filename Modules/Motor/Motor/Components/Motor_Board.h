/* SPDX-License-Identifier: GPL-3.0-or-later */
/* Copyright (C) 2025 FireSourcery. License: https://github.com/FireSourcery/FireSourcery_Library/blob/main/LICENSE */
#pragma once

/******************************************************************************/
/*!
    @file   Motor_Board.h
    @brief  The board's unit bases and ratings. Global "Static" Const, for all Motor instances.
*/
/******************************************************************************/
#include "Motor_Clock.h"
#include "Math/Fixed/fract16.h"
#include "../Math/motor_electrical_math.h"


/*!
    @brief  Phase Board and Scaling References.
    @remark Compile time defined. [extern const] allows runtime overwrite.
    @see    [Motor_Electrical.md § Speed Base](../../Docs/Design/MotorElectrical/Motor_Electrical.md#speed-base)
*/
typedef const struct Motor_Board
{
    volatile uint16_t V_MAX_VOLTS;      /*!< Sensor/Type/Calibration Max. Unit conversion reference. Type max using sensor saturation */
    volatile uint16_t I_MAX_AMPS;       /*!< Sensor/Type/Calibration Max. Unit conversion reference. Type max using sensor saturation */

    volatile uint16_t V_RATED_PU;       /*!< Limit for config input */
    volatile uint16_t I_RATED_PEAK_PU;  /*!< Limit for config input */
    volatile uint16_t I_RATED_FW_PU;    /*!< Limit for config input */
    volatile uint16_t _RESV[3U];
}
Motor_Board_T;

/*!
    @brief  Define in Main App.
    @note   run-time overwrite or compile time def.
*/
extern const Motor_Board_T MOTOR_BOARD;

#if !defined(MOTOR_BOARD_V_TYPE_MAX_VOLTS) && !defined(MOTOR_BOARD_I_TYPE_MAX_AMPS)
#define MOTOR_BOARD_V_TYPE_MAX_VOLTS MOTOR_BOARD.V_MAX_VOLTS
#define MOTOR_BOARD_I_TYPE_MAX_AMPS MOTOR_BOARD.I_MAX_AMPS
#endif

/*!
    @brief      SI to per unit at compile time, for the MOTOR_BOARD initializer.
    @param[in]  VMaxVolts, IMaxAmps - the values V_MAX_VOLTS and I_MAX_AMPS are initialized with
    @return     [-32768:32767], saturated
*/
#define MOTOR_BOARD_V_PU(volts, VMaxVolts)    FRACT16((float)(volts) / (VMaxVolts))
#define MOTOR_BOARD_I_PU(amps, IMaxAmps)      FRACT16((float)(amps) / (IMaxAmps))

/*!
    @remark Keep virtual getters in case structure changes.
*/
static inline uint16_t Motor_Board_IMaxAmps(void) { return MOTOR_BOARD.I_MAX_AMPS; }
static inline uint16_t Motor_Board_VMaxVolts(void) { return MOTOR_BOARD.V_MAX_VOLTS; }
static inline uint16_t Motor_Board_VRated_Pu(void) { return MOTOR_BOARD.V_RATED_PU; }
static inline uint16_t Motor_Board_IRatedPeak_Pu(void) { return MOTOR_BOARD.I_RATED_PEAK_PU; }
static inline uint16_t Motor_Board_IRatedFw_Pu(void) { return MOTOR_BOARD.I_RATED_FW_PU; }
static inline uint16_t Motor_Board_VRated_Volts(void) { return (Motor_Board_VRated_Pu() * Motor_Board_VMaxVolts() + (32768 / 2)) / 32768; }

/*!
    @brief      The highest bus the board stands, min(1.25 · V_RATED, 0.98 · V_MAX).
    @return     [0:32112]
    @note       A board whose bus parts stand less than 1.25 · V_RATED takes a lower V_RATED.
    @remark     The ADC reads up to 32760, so a limit at V_MAX would never trip.
*/
static inline uint16_t Motor_Board_VLimit_Pu(void) { return math_min(Motor_Board_VRated_Pu() * 5 / 4, FRACT16(0.98F)); }

static inline int16_t Motor_Board_IRatedPeak_Amps(void) { return (Motor_Board_IRatedPeak_Pu() * Motor_Board_IMaxAmps() + (32768 / 2)) / 32768; }
static inline int16_t Motor_Board_IRatedRms_Amps(void) { return Motor_Board_IRatedPeak_Pu() * Motor_Board_IMaxAmps() / FRACT16_SQRT2; }


static inline bool _Motor_Board_IsValid(uint16_t value) { return ((value != 0U) && (value != 0xFFFFU)); }

/*!
    @brief  (0, 1.0] of the base.
*/
static inline bool _Motor_Board_IsValidRated(uint16_t value) { return ((value != 0U) && (value <= FRACT16_SCALE)); }

/*!
    @note   Id within the rated vector, leaving Iq > 0. 0 disables FW.
*/
static inline bool Motor_Board_IsValid(void)
{
    return
    (
        _Motor_Board_IsValid(Motor_Board_VMaxVolts()) &&
        _Motor_Board_IsValid(Motor_Board_IMaxAmps()) &&
        _Motor_Board_IsValidRated(Motor_Board_VRated_Pu()) &&
        _Motor_Board_IsValidRated(Motor_Board_IRatedPeak_Pu()) &&
        (Motor_Board_IRatedFw_Pu() < Motor_Board_IRatedPeak_Pu())
    );
}


static inline accum32_t Motor_Board_I_PuOfAmps(int16_t amps) { return amps * INT16_MAX / Motor_Board_IMaxAmps(); }
static inline int16_t   Motor_Board_I_AmpsOfPu(accum32_t fract16) { return fract16 * Motor_Board_IMaxAmps() / 32768; }
static inline accum32_t Motor_Board_V_PuOfVolts(int16_t volts) { return volts * INT16_MAX / Motor_Board_VMaxVolts(); }
static inline int16_t   Motor_Board_V_VoltsOfPu(accum32_t fract16) { return fract16 * Motor_Board_VMaxVolts() / 32768; }
static inline accum32_t Motor_Board_Power_VoltAmpsOfPu(accum32_t fract16) { return fract16 * Motor_Board_IMaxAmps() * Motor_Board_VMaxVolts() / 32768; }

/*!
    @brief  Resistance Ref. Rs_Pu represents (R_Ohm / R_REF) in fract16, R_REF = V_MAX_VOLTS / I_MAX_AMPS [Ohm].
*/
static inline accum32_t Motor_Board_R_PuOfMilliOhms(uint16_t milliOhms)
{
    return ((accum32_t)milliOhms * Motor_Board_IMaxAmps() * INT16_MAX) / ((accum32_t)Motor_Board_VMaxVolts() * 1000);
}

/*!
    @brief  Rs_MilliOhms = Rs_Pu * V_MAX_VOLTS * 1000 / (I_MAX_AMPS * 32768)
*/
static inline uint16_t Motor_Board_R_MilliOhmsOfPu(accum32_t fract16)
{
    return ((accum32_t)fract16 * Motor_Board_VMaxVolts() * 1000) / ((accum32_t)Motor_Board_IMaxAmps() * 32768);
}

/*!
    @param[in]  speedBase - ω_base. τ_base = 1 / ω_base
*/
static inline accum32_t Motor_Board_L_PuOfMicroHenries(angle_freq_t speedBase, uint16_t microHenries)
{
    return l_pu_of_h(Motor_Board_VMaxVolts(), Motor_Board_IMaxAmps(), speedBase, microHenries, 1000000UL);
}

/*!
    @brief  The turn base, at the control frequency MOTOR_CONTROL_FREQ.
*/
static inline accum32_t Motor_Board_L_PuTurnOfMicroHenries(uint16_t microHenries)
{
    return l_pu_turn_of_h(MOTOR_CONTROL_FREQ, Motor_Board_VMaxVolts(), Motor_Board_IMaxAmps(), microHenries, 1000000UL);
}
