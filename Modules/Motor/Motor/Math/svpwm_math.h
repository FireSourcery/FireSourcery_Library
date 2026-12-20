/* SPDX-License-Identifier: GPL-3.0-or-later */
/* Copyright (C) 2025 FireSourcery. License: https://github.com/FireSourcery/FireSourcery_Library/blob/main/LICENSE */
#pragma once

/******************************************************************************/
/*!
    @file   svpwm_math.h
    @brief  SVPWM pure math functions.
    @see    [ModulationLimit.md](../../Docs/Design/ModulationLimit.md)
*/
/******************************************************************************/
#include "Math/Fixed/fract16.h"


/*!
    @brief      vPhase / VBus, the svpwm input, normalized to VBus as 1.0F.
    @return     [-1.0/sqrt3:1.0/sqrt3], e.g. [VBus/sqrt3] -> [1.0/sqrt3]
    @note       The fract16 return wraps at |vPhase| ≥ VBus, with vBusInv_pu · vBus_pu = 2^30 [VBus_T].
                A vPhase at the linear limit VBus/√3 reaches it when VBus drops 42 % before vPhase updates. VBus fault detection should trip first.
*/
static inline fract16_t svpwm_norm_vbus_inv(uint32_t vBusInv_pu, fract16_t vphase_pu) { return (int32_t)vphase_pu * (int32_t)vBusInv_pu / FRACT16_SCALE; }
static inline fract16_t svpwm_norm_vbus(ufract16_t vBus_pu, fract16_t vphase_pu) { return fract16_div(vphase_pu, vBus_pu); }
static inline fract16_t svpwm_vphase_pu(ufract16_t vBus_pu, fract16_t vNorm) { return fract16_mul(vNorm, vBus_pu); }


struct svpwm_abc { ufract16_t a, b, c; };

/*!
    @brief      Midclamp, the null time shared equally between O111 and O000.
    @param[in]  vA, vB, vC - normalized to VBus as 1.0F, [-1/sqrt3:1/sqrt3]
    @return     [0:32767]
*/
static inline struct svpwm_abc svpwm_midclamp(fract16_t vA, fract16_t vB, fract16_t vC)
{
    int32_t vMax = math_max(math_max(vA, vB), vC);
    int32_t vMin = math_min(math_min(vA, vB), vC);

    int32_t vZero = (vMax + vMin) / 2 - FRACT16_1_DIV_2;

    int32_t dutyA = vA - vZero;
    int32_t dutyB = vB - vZero;
    int32_t dutyC = vC - vZero;

    return (struct svpwm_abc) { .a = fract16_sat_positive(dutyA), .b = fract16_sat_positive(dutyB), .c = fract16_sat_positive(dutyC) };
}

/*!
    @brief      General clamp. [vZero = k·(vMax − 1) + (1 − k)·vMin]
    @param[in]  vA, vB, vC - normalized to VBus as 1.0F, [-1/sqrt3:1/sqrt3]
    @param[in]  k - [0:32768] <=> [0:1], the share of the null time at O111
    @return     [0:32767]
    @see        [ModulationLimit.md § Zero-sequence placement](../../Docs/Design/ModulationLimit.md#zero-sequence-placement)
*/
static inline struct svpwm_abc svpwm_clamp(fract16_t vA, fract16_t vB, fract16_t vC, ufract16_t k)
{
    int32_t vMax = math_max(math_max(vA, vB), vC);
    int32_t vMin = math_min(math_min(vA, vB), vC);
    int32_t vZero = fract16_mul(k, vMax - FRACT16_SCALE) + fract16_mul(FRACT16_SCALE - k, vMin);

    return (struct svpwm_abc) { .a = fract16_sat_positive(vA - vZero), .b = fract16_sat_positive(vB - vZero), .c = fract16_sat_positive(vC - vZero) };
}

/******************************************************************************/
/*!
    Midclamp ceiling
*/
/******************************************************************************/
/*!
    @brief      svpwm_clamp() with k solved per vector for the highest duty at dutyCeiling, k = (dutyCeiling − spread) / (1 − spread), held to [0, 1/2].
    @param[in]  vA, vB, vC - normalized to VBus as 1.0F, [-1/sqrt3:1/sqrt3]
    @param[in]  dutyCeiling - [0:32767]
    @return     [0:32767]
    @remark     vZero is linear in k, so clamping vZero holds k, without the division.
    @see        [ModulationLimit.md § Zero-sequence placement](../../Docs/Design/ModulationLimit.md#zero-sequence-placement)
*/
static inline struct svpwm_abc svpwm_midclamp_ceiling(fract16_t vA, fract16_t vB, fract16_t vC, ufract16_t dutyCeiling)
{
    int32_t vMax = math_max(math_max(vA, vB), vC);
    int32_t vMin = math_min(math_min(vA, vB), vC);
    int32_t vZero = math_clamp(vMax - dutyCeiling, (vMax + vMin) / 2 - FRACT16_1_DIV_2, vMin);

    return (struct svpwm_abc) { .a = fract16_sat_positive(vA - vZero), .b = fract16_sat_positive(vB - vZero), .c = fract16_sat_positive(vC - vZero) };
}

/******************************************************************************/
/*!
    Modulation limit of a duty limit: the radius |v|/VBus at which the highest duty over a cycle reaches dutyPeak,
    leaving a current read in the low-side window (1 − dutyPeak)·T of the period.
*/
/******************************************************************************/
/*!
    @brief      The largest radius under svpwm_clamp() that leaves the low-side window: r = (1 − w/(1 − k)) / √3, with w = Window/Period.
    @param      Window, Period - in one unit
    @param      K - [0:1)
    @return     fract16, truncated, keeping the window
    @note       One floating-point expression, for precompile values.
    @remark     The highest duty over a cycle under svpwm_clamp() is k + (1 − k)·√3·r; r is that solved for the window.
    @see        [ModulationLimit.md § The window sets the modulation limit](../../Docs/Design/ModulationLimit.md#the-window-sets-the-modulation-limit)
*/
#define SVPWM_CLAMP_RADIUS_OF_WINDOW(Window, Period, K) FRACT16((1.0F - (float)(Window) / (float)(Period) / (1.0F - (float)(K))) / 1.73205080756887729F)

/*
    The macros are the constant-expression forms, for configuration: FOC_V_CIRCLE_PER_V_BUS, initializers, static_assert.
    The functions take and return the same fract16 values.
*/
/*!
    @brief      fract16 of a constant, rounded to nearest, in a constant expression.
    @remark     FRACT16_SQRT3_DIV_2 and FRACT16_1_DIV_SQRT3 are objects, not constant expressions, so the macros round their own to the same values.
    @see        [ModulationLimit.md § The radius for a window](../../Docs/Design/ModulationLimit.md#the-radius-for-a-window-svpwm_mathh)
*/
#define _SVPWM_FRACT16_OF(x)    ((int32_t)((x) * FRACT16_SCALE + 0.5))
#define _SVPWM_SQRT3_DIV_2      _SVPWM_FRACT16_OF(0.86602540378443865)
#define _SVPWM_1_DIV_SQRT3      _SVPWM_FRACT16_OF(0.57735026918962576)

#define SVPWM_MIDCLAMP_DUTY_PEAK(Radius)                        (FRACT16_SCALE / 2 + (((int32_t)(Radius) * _SVPWM_SQRT3_DIV_2) >> 15))
#define SVPWM_MIDCLAMP_RADIUS(DutyPeak)                         ((((int32_t)(DutyPeak) * 2 - FRACT16_SCALE) * _SVPWM_1_DIV_SQRT3) >> 15)
#define SVPWM_MIDCLAMP_CEILING_RADIUS(DutyPeak, DutyCeiling)    (((DutyPeak) < (DutyCeiling)) ? SVPWM_MIDCLAMP_RADIUS(DutyPeak) : (((int32_t)(DutyPeak) * _SVPWM_1_DIV_SQRT3) >> 15))

/*!
    @brief      The highest duty that leaves the low-side window Window in each Period: 1 − Window/Period, rounded down to keep the window.
    @param      Window, Period - in one unit, ns or timer ticks
    @see        [ModulationLimit.md § The radius for a window](../../Docs/Design/ModulationLimit.md#the-radius-for-a-window-svpwm_mathh)
*/
#define SVPWM_DUTY_PEAK_OF_WINDOW(Window, Period)                               ((int32_t)((int64_t)FRACT16_SCALE * ((Period) - (Window)) / (Period)))
#define SVPWM_MIDCLAMP_RADIUS_OF_WINDOW(Window, Period)                         SVPWM_MIDCLAMP_RADIUS(SVPWM_DUTY_PEAK_OF_WINDOW(Window, Period))
#define SVPWM_MIDCLAMP_CEILING_RADIUS_OF_WINDOW(Window, Period, DutyCeiling)    SVPWM_MIDCLAMP_CEILING_RADIUS(SVPWM_DUTY_PEAK_OF_WINDOW(Window, Period), DutyCeiling)



/*!
    @brief      The highest duty svpwm_midclamp() writes over a cycle at radius r, at each line-to-line peak: 1/2 + (√3/2)·r.
    @param[in]  radius - |v| normalized to VBus as 1.0F, [0:1/sqrt3]
    @return     [1/2:1]
*/
static inline ufract16_t svpwm_midclamp_duty_peak(ufract16_t radius)  { return FRACT16_1_DIV_2 + fract16_mul(radius, FRACT16_SQRT3_DIV_2); }

/*!
    @brief      The largest radius at which midclamp's highest duty stays at or under dutyPeak, the inverse of svpwm_midclamp_duty_peak(): (2·dutyPeak − 1) / √3.
    @param[in]  dutyPeak - [1/2:1]
    @return     [0:1/sqrt3]
*/
static inline ufract16_t svpwm_midclamp_radius(ufract16_t dutyPeak) { return SVPWM_MIDCLAMP_RADIUS(dutyPeak); }

/*!
    @brief      The largest radius at which the highest duty svpwm_midclamp_ceiling() writes over a cycle stays at or under dutyPeak.
    @param[in]  dutyPeak - [1/2:1]
    @param[in]  dutyCeiling - [0:32767]
    @return     [0:1/sqrt3]
    @see        [ModulationLimit.md § The radius for a window](../../Docs/Design/ModulationLimit.md#the-radius-for-a-window-svpwm_mathh)
*/
static inline ufract16_t svpwm_midclamp_ceiling_radius(ufract16_t dutyPeak, ufract16_t dutyCeiling)
{
    return fract16_mul((dutyPeak < dutyCeiling) ? (2 * (int32_t)dutyPeak - FRACT16_SCALE) : dutyPeak, FRACT16_1_DIV_SQRT3);
}


struct _svpwm_abc { int32_t a, b, c; };

/*!
    @brief      svpwm_midclamp() without the 1/2 duty offset.
*/
static inline struct _svpwm_abc svpwm_midclamp_transform(fract16_t vA, fract16_t vB, fract16_t vC)
{
    int32_t vMax = math_max(math_max(vA, vB), vC);
    int32_t vMin = math_min(math_min(vA, vB), vC);
    int32_t vZero = (vMax + vMin) / 2;

    return (struct _svpwm_abc){ .a = (vA - vZero), .b = (vB - vZero), .c = (vC - vZero) };
}
