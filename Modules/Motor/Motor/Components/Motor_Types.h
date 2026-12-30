/* SPDX-License-Identifier: GPL-3.0-or-later */
/* Copyright (C) 2025 FireSourcery. License: https://github.com/FireSourcery/FireSourcery_Library/blob/main/LICENSE */
#pragma once

/******************************************************************************/
/*!
    @file   Motor_Types.h
    @brief  Data object interfaces.
*/
/******************************************************************************/
#include "Math/Fixed/fract16.h"
#include "Math/Angle/angle_speed_math.h"
#include "Motor/Motor/Math/motor_electrical_math.h"

#include <stdint.h>
#include <stdbool.h>

/*!
    @brief  Unit basis -> 1.0 pu = V, I, F. The others derive.
    @see    [Motor_Electrical.md § Unit Basis](../../Docs/Design/MotorElectrical/Motor_Electrical.md#unit-basis)
*/
typedef struct Motor_UnitBasis
{
    uint16_t V;         /*!< [V] */
    uint16_t I;         /*!< [A] */
    angle_freq_t F;     /*!< [angle16/s] electrical */
}
Motor_UnitBasis_T;

/*!
    @brief  Conversions at the user boundary.
    @note   Units into pu scale 1.0 to INT16_MAX, as Motor_Board_V_PuOfVolts().
*/
static inline accum32_t Motor_UnitBasis_PuOfVolts(Motor_UnitBasis_T * p_basis, int16_t volts) { return volts * INT16_MAX / p_basis->V; }
static inline int16_t Motor_UnitBasis_VoltsOfPu(Motor_UnitBasis_T * p_basis, accum32_t pu) { return pu * p_basis->V / 32768; }

static inline accum32_t Motor_UnitBasis_PuOfAmps(Motor_UnitBasis_T * p_basis, int16_t amps) { return amps * INT16_MAX / p_basis->I; }
static inline int16_t Motor_UnitBasis_AmpsOfPu(Motor_UnitBasis_T * p_basis, accum32_t pu) { return pu * p_basis->I / 32768; }

/*!
    @brief  Mechanical rpm at 1.0 pu.
*/
static inline uint32_t Motor_UnitBasis_Rpm(Motor_UnitBasis_T * p_basis, uint8_t polePairs) { return mech_rpm_of_el_angle_freq(polePairs, p_basis->F); }
static inline accum32_t Motor_UnitBasis_PuOfRpm(Motor_UnitBasis_T * p_basis, uint8_t polePairs, int16_t rpm) { return rpm * INT16_MAX / (int32_t)Motor_UnitBasis_Rpm(p_basis, polePairs); }
static inline int16_t Motor_UnitBasis_RpmOfPu(Motor_UnitBasis_T * p_basis, uint8_t polePairs, accum32_t pu) { return pu * (int32_t)Motor_UnitBasis_Rpm(p_basis, polePairs) / 32768; }

static inline int32_t Motor_UnitBasis_WattsOfPu(Motor_UnitBasis_T * p_basis, accum32_t pu) { return (int64_t)pu * p_basis->V * p_basis->I / 32768; }

static inline uint32_t Motor_UnitBasis_PuOfMilliOhms(Motor_UnitBasis_T * p_basis, uint32_t mOhm) { return rs_pu_of_mohm(p_basis->V, p_basis->I, mOhm); }
static inline uint32_t Motor_UnitBasis_MilliOhmsOfPu(Motor_UnitBasis_T * p_basis, uint32_t pu) { return rs_mohm_of_pu(p_basis->V, p_basis->I, pu); }

static inline uint32_t Motor_UnitBasis_PuOfMicroWebers(Motor_UnitBasis_T * p_basis, uint32_t uWb) { return psi_pu_of_wb(p_basis->V, p_basis->F, uWb, 1000000UL); }
static inline uint32_t Motor_UnitBasis_MicroWebersOfPu(Motor_UnitBasis_T * p_basis, uint32_t pu) { return psi_wb_of_pu(p_basis->V, p_basis->F, pu, 1000000UL); }

static inline uint32_t Motor_UnitBasis_PuOfMicroHenries(Motor_UnitBasis_T * p_basis, uint32_t uH) { return l_pu_of_h(p_basis->V, p_basis->I, p_basis->F, uH, 1000000UL); }
static inline uint32_t Motor_UnitBasis_MicroHenriesOfPu(Motor_UnitBasis_T * p_basis, uint32_t pu) { return l_h_of_pu(p_basis->V, p_basis->I, p_basis->F, pu, 1000000UL); }


/*!
    @brief  sign encodes direction. bits [0:1] encode torque
    @note   state magnitude: 1=Motoring, 2=Regen, 3=Plugging
*/
typedef enum Motor_QuadrantId
{
    MOTOR_QUADRANT_REVERSE_PLUGGING = -3,    /*!< Q4: +Vq, +Iq, -ω - Vq opposes back-EMF */
    MOTOR_QUADRANT_REVERSE_REGEN    = -2,    /*!< Q4: -Vq, +Iq, -ω - VBemf < Vq < 0 */
    MOTOR_QUADRANT_REVERSE_MOTORING = -1,    /*!< Q3: -Vq, -Iq, -ω */
    MOTOR_QUADRANT_IDLE             = 0,
    MOTOR_QUADRANT_FORWARD_MOTORING = 1,    /*!< Q1: +Vq, +Iq, +ω */
    MOTOR_QUADRANT_FORWARD_REGEN    = 2,    /*!< Q2: +Vq, -Iq, +ω - VBemf > Vq > 0 */
    MOTOR_QUADRANT_FORWARD_PLUGGING = 3,    /*!< Q2: -Vq, -Iq, +ω - Vq opposes back-EMF */
}
Motor_QuadrantId_T;

/*!
    @param[in]  motion - sign(ω), deadbanded by the caller
    @note       Plugging is generating with v_q against the motion.
*/
static inline Motor_QuadrantId_T Motor_QuadrantId(sign_t motion, sign_t torque, sign_t vq)
{
    bool generating = (torque * motion < 0);
    bool plugging = generating && (vq * motion < 0);
    return (Motor_QuadrantId_T)(motion * (1 + generating + plugging));
}

static inline sign_t Motor_Quadrant_Motion(Motor_QuadrantId_T q) { return math_sign(q); }

/*!
    @return     sign(τ·ω)
*/
static inline sign_t Motor_Quadrant_Mechanical(Motor_QuadrantId_T q) { return (abs(q) == 1) - (abs(q) >= 2); }

/*!
    @return     sign(v_q·i_q): only regen returns power
*/
static inline sign_t Motor_Quadrant_Electrical(Motor_QuadrantId_T q) { return (abs(q) & 1) - (abs(q) == 2); }

static inline sign_t Motor_Quadrant_Torque(Motor_QuadrantId_T q) { return Motor_Quadrant_Motion(q) * Motor_Quadrant_Mechanical(q); }
