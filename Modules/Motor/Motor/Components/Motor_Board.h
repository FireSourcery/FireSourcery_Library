#pragma once

/******************************************************************************/
/*!
    @section LICENSE

    Copyright (C) 2025 FireSourcery

    This file is part of FireSourcery_Library (https://github.com/FireSourcery/FireSourcery_Library).

    This program is free software: you can redistribute it and/or modify
    it under the terms of the GNU General Public License as published by
    the Free Software Foundation, either version 3 of the License, or
    (at your option) any later version.

    This program is distributed in the hope that it will be useful,
    but WITHOUT ANY WARRANTY; without even the implied warranty of
    MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
    GNU General Public License for more details.

    You should have received a copy of the GNU General Public License
    along with this program.  If not, see <https://www.gnu.org/licenses/>.
*/
/******************************************************************************/
/******************************************************************************/
/*!
    @file   Motor_Board.h
    @author FireSourcery
    @brief  The board's unit bases and ratings. Global "Static" Const, for all Motor instances
*/
/******************************************************************************/
#include "Motor_Clock.h"
#include "Math/Fixed/fract16.h"
#include "../Math/motor_electrical_math.h"


/******************************************************************************/
/*!
    Phase Board and Scaling References
*/
/******************************************************************************/
typedef const struct Motor_Board
{
    /* Sensor/Type/Calibration Max. Unit conversion reference. Compile time defined. [extern const] allows runtime overwrite */
    /* Type max using sensor saturation. */
    volatile uint16_t V_MAX_VOLTS;
    volatile uint16_t I_MAX_AMPS;

    /* Limits for config input */
    /* Optionally include si units, alternate base */
    volatile uint16_t V_RATED_PU;
    volatile uint16_t I_RATED_PEAK_PU;
    volatile uint16_t I_RATED_FW_PU;
    volatile uint16_t V_LIMIT_PU; /* The highest bus the board stands, [Motor_Board_VLimit_Pu] */
    volatile uint16_t _RESV[2U];
    // volatile uint16_t F_MOD_HZ; /* Der */
}
Motor_Board_T;

/* separately interface to base */


/* Define in Main App */
/* run-time overwrite or compile time def. */
extern const Motor_Board_T MOTOR_BOARD;

#if !defined(MOTOR_BOARD_V_TYPE_MAX_VOLTS) && !defined(MOTOR_BOARD_I_TYPE_MAX_AMPS)
#define MOTOR_BOARD_V_TYPE_MAX_VOLTS MOTOR_BOARD.V_MAX_VOLTS
#define MOTOR_BOARD_I_TYPE_MAX_AMPS MOTOR_BOARD.I_MAX_AMPS
#else /* Compile time def only */
#define MOTOR_BOARD_V_PU(volts) FRACT16((float)volts / MOTOR_BOARD_V_TYPE_MAX_VOLTS)
#define MOTOR_BOARD_I_PU(amps) FRACT16((float)amps / MOTOR_BOARD_I_TYPE_MAX_AMPS)
#endif

static inline uint16_t Motor_Board_IMaxAmps(void) { return MOTOR_BOARD.I_MAX_AMPS; }
static inline uint16_t Motor_Board_VMaxVolts(void) { return MOTOR_BOARD.V_MAX_VOLTS; }
/* Keep virtual getters in case structure changes */
static inline uint16_t Motor_Board_VRated_Pu(void) { return MOTOR_BOARD.V_RATED_PU; }
static inline uint16_t Motor_Board_IRatedPeak_Pu(void) { return MOTOR_BOARD.I_RATED_PEAK_PU; }
static inline uint16_t Motor_Board_IRatedFw_Pu(void) { return MOTOR_BOARD.I_RATED_FW_PU; }
static inline uint16_t Motor_Board_VRated_Volts(void) { return (Motor_Board_VRated_Pu() * Motor_Board_VMaxVolts() + (32768 / 2)) / 32768; }
static inline int16_t Motor_Board_IRatedPeak_Amps(void) { return (Motor_Board_IRatedPeak_Pu() * Motor_Board_IMaxAmps() + (32768 / 2)) / 32768; }
static inline int16_t Motor_Board_IRatedRms_Amps(void) { return Motor_Board_IRatedPeak_Pu() * Motor_Board_IMaxAmps() / FRACT16_SQRT2; }


/******************************************************************************/

/******************************************************************************/
static inline bool _Motor_Board_IsValid(uint16_t value) { return ((value != 0U) && (value != 0xFFFFU)); }
static inline bool _Motor_Board_IsValidRated(uint16_t value) { return ((value != 0U) && (value <= FRACT16_SCALE)); } /* (0, 1.0] of the base */

/*!
    @brief  V_LIMIT_PU: the highest bus the board stands, set by its lowest-rated part on the bus.
    @note   Unset, 0 or erased, on a board programmed before the field: 1.22 · V_RATED, the fault level it ran at.
*/
static inline uint16_t Motor_Board_VLimit_Pu(void) { return _Motor_Board_IsValidRated(MOTOR_BOARD.V_LIMIT_PU) ? MOTOR_BOARD.V_LIMIT_PU : math_min(Motor_Board_VRated_Pu() + fract16_mul(Motor_Board_VRated_Pu(), FRACT16(0.22F)), FRACT16_MAX); }

static inline bool Motor_Board_IsValid(void)
{
    return
    (
        _Motor_Board_IsValid(Motor_Board_VMaxVolts()) &&
        _Motor_Board_IsValid(Motor_Board_IMaxAmps()) &&
        _Motor_Board_IsValidRated(Motor_Board_VRated_Pu()) &&
        _Motor_Board_IsValidRated(Motor_Board_IRatedPeak_Pu()) &&
        (Motor_Board_IRatedFw_Pu() < Motor_Board_IRatedPeak_Pu()) /* Id within the rated vector, leaving Iq > 0. 0 disables FW */
    );
}


/******************************************************************************/
/*
    Local unit conversions
*/
/******************************************************************************/
static inline accum32_t Motor_Board_I_PuOfAmps(int16_t amps) { return amps * INT16_MAX / Motor_Board_IMaxAmps(); }
static inline int16_t   Motor_Board_I_AmpsOfPu(accum32_t fract16) { return fract16 * Motor_Board_IMaxAmps() / 32768; }
static inline accum32_t Motor_Board_V_PuOfVolts(int16_t volts) { return volts * INT16_MAX / Motor_Board_VMaxVolts(); }
static inline int16_t   Motor_Board_V_VoltsOfPu(accum32_t fract16) { return fract16 * Motor_Board_VMaxVolts() / 32768; }
static inline accum32_t Motor_Board_Power_VoltAmpsOfPu(accum32_t fract16) { return fract16 * Motor_Board_IMaxAmps() * Motor_Board_VMaxVolts() / 32768; }

/*
    Resistance Ref
    R_REF = V_MAX_VOLTS / I_MAX_AMPS [Ohm]
    Rs_Pu represents (R_Ohm / R_REF) in fract16.
    Rs_MilliOhms = Rs_Pu * V_MAX_VOLTS * 1000 / (I_MAX_AMPS * 32768)
*/
static inline accum32_t Motor_Board_R_PuOfMilliOhms(uint16_t milliOhms)
{
    return ((accum32_t)milliOhms * Motor_Board_IMaxAmps() * INT16_MAX) / ((accum32_t)Motor_Board_VMaxVolts() * 1000);
    // return rs_pu_of_ohm(Motor_Board_VMaxVolts(), Motor_Board_IMaxAmps(), milliOhms , 1000000UL);
}

static inline uint16_t Motor_Board_R_MilliOhmsOfPu(accum32_t fract16)
{
    return ((accum32_t)fract16 * Motor_Board_VMaxVolts() * 1000) / ((accum32_t)Motor_Board_IMaxAmps() * 32768);
}

/* τ_base = 1 / ω_base */
static inline accum32_t Motor_Board_L_PuOfMicroHenries(angle_freq_t speedBase, uint16_t microHenries)
{
    return l_pu_of_h(Motor_Board_VMaxVolts(), Motor_Board_IMaxAmps(), speedBase, microHenries, 1000000UL);
}

/* The turn base, at the control frequency [Motor_Clock] */
static inline accum32_t Motor_Board_L_PuTurnOfMicroHenries(uint16_t microHenries)
{
    return l_pu_turn_of_h(MOTOR_CONTROL_FREQ, Motor_Board_VMaxVolts(), Motor_Board_IMaxAmps(), microHenries, 1000000UL);
}