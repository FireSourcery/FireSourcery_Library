/* SPDX-License-Identifier: GPL-3.0-or-later */
/* Copyright (C) 2025 FireSourcery. License: https://github.com/FireSourcery/FireSourcery_Library/blob/main/LICENSE */
#pragma once

/******************************************************************************/
/*!
    @file   Motor_Limits.h
    @brief  The I limit envelope.
*/
/******************************************************************************/
#include "Math/Fixed/fract16.h"
#include "Math/math_general.h"
#include <stdint.h>
#include <stdbool.h>

/*!
    @brief  Envelope. The system-frame fan-in: magnitudes per frame, PU of the board I base. INT16_MAX => no cap.
    @note   Mot/Gen keyed by the motoring sign, Fwd/Rev by the forward sign.
    @remark Config holds the same type.
*/
typedef struct Motor_ILimit
{
    uint16_t Motoring;
    uint16_t Generating;
    uint16_t Forward;
    uint16_t Reverse;
}
Motor_ILimit_T;

static const Motor_ILimit_T MOTOR_I_LIMIT_NONE = { .Motoring = INT16_MAX, .Generating = INT16_MAX, .Forward = INT16_MAX, .Reverse = INT16_MAX, };

static inline Motor_ILimit_T Motor_ILimit_Min(Motor_ILimit_T a, Motor_ILimit_T b)
{
    return (Motor_ILimit_T) { .Motoring = math_min(a.Motoring, b.Motoring), .Generating = math_min(a.Generating, b.Generating), .Forward = math_min(a.Forward, b.Forward), .Reverse = math_min(a.Reverse, b.Reverse), };
}

/*!
    @brief  Ratios of a base, the derate form.
    @note   Mot/Gen only: the intersect caps both directions.
*/
static inline Motor_ILimit_T Motor_ILimit_Derate(Motor_ILimit_T base, ufract16_t motoring, ufract16_t generating)
{
    return (Motor_ILimit_T) { .Motoring = fract16_mul(motoring, base.Motoring), .Generating = fract16_mul(generating, base.Generating), .Forward = base.Forward, .Reverse = base.Reverse, };
}

/*!
    @brief  [Cw:Ccw] = Mot/Gen along motoring ∩ Fwd/Rev along forward
*/
static inline interval_t Motor_ILimit_Resolve(Motor_ILimit_T limit, sign_t forward, sign_t motoring)
{
    return interval_intersect(interval_of_sign(motoring, limit.Motoring, limit.Generating), interval_of_sign(forward, limit.Forward, limit.Reverse));
}
