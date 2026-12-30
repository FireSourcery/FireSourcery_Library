/* SPDX-License-Identifier: GPL-3.0-or-later */
/* Copyright (C) 2026 FireSourcery. License: https://github.com/FireSourcery/FireSourcery_Library/blob/main/LICENSE */
#pragma once

/******************************************************************************/
/*!
    @file   Motor_Electrical.h
    @brief  Motor electrical model. Speed base shapes, electrical parameters, field weakening tuning.
    @see    [Motor_Electrical.md](../../Docs/Design/MotorElectrical/Motor_Electrical.md)
*/
/******************************************************************************/
#include "Motor_Types.h"
#include "Motor/Motor/Math/motor_electrical_math.h"
#include "Math/Angle/angle_speed_math.h"
#include "Math/math_general.h"

#include "Motor/Motor/Components/Motor_Clock.h"
#include "Motor/Motor/Components/Motor_Board.h"


/*!
    @brief  Motor model. Canonical storage. Stores ψ and L as reciprocal, independent of Fs, V_base, I_base.
    @see    [Motor_Electrical.md § Model](../../Docs/Design/MotorElectrical/Motor_Electrical.md#model)
*/
typedef struct
{
    uint8_t PolePairs;
    angle_freq_t PsiInv;  /*!< 1 / ψ  [angle16/s / V], phase peak */
    angle_freq_t LdInv;   /*!< 1 / Ld [angle16/s · A/V] */
    angle_freq_t LqInv;   /*!< 1 / Lq [angle16/s · A/V] */
    uint32_t Rs;          /*!< [V_base / I_base] */
}
Motor_Electrical_T;

/*!
    @brief  The divisors set: PolePairs and the rates.
    @note   Their conversions assume it, unguarded.
*/
static inline bool Motor_Electrical_IsValid(const Motor_Electrical_T * p_electrical)
{
    return (p_electrical->PolePairs != 0U) && (p_electrical->PsiInv > 0) && (p_electrical->LdInv > 0) && (p_electrical->LqInv > 0);
}

/*!
    @brief  ψ_turn = Fs·2^30 / (PsiInv·V_base), v_emf = Δθ·ψ_turn
    @see    [Motor_Electrical.md § Turn Base](../../Docs/Design/MotorElectrical/Motor_Electrical.md#turn-base)
*/
static inline uint32_t Motor_Psi_PuTurn(const Motor_Electrical_T * p_electrical) { return psi_pu_of_angle_freq(MOTOR_ANGLE_FREQ_MAX, Motor_Board_VMaxVolts(), p_electrical->PsiInv); }
static inline void Motor_SetPsi_PuTurn(Motor_Electrical_T * p_electrical, uint32_t psi_turn) { p_electrical->PsiInv = angle_freq_of_psi_pu(MOTOR_ANGLE_FREQ_MAX, Motor_Board_VMaxVolts(), psi_turn); }

static inline uint16_t Motor_Kv(const Motor_Electrical_T * p_electrical) { return kv_of_angle_freq(p_electrical->PsiInv, p_electrical->PolePairs); }

/*!
    @brief      Kv, M = 2: phase-peak back-EMF V/2 at Kv · V rpm.
    @param[in]  kv - [rpm per bus volt]
    @note       Every speed bound trusts it: a Kv quoted per line-to-line peak volt converts as Kv_LL · √3/2; entered as is, the real back-EMF runs 2/√3 over the model.
    @see        [KvConvention.md](../../Docs/Design/MotorElectrical/KvConvention.md)
*/
static inline void Motor_SetKv(Motor_Electrical_T * p_electrical, uint16_t kv) { p_electrical->PsiInv = angle_freq_of_kv(kv, p_electrical->PolePairs); }

/*!
    @brief  L_turn = Fs · 2^30 · I_base / (LInv · V_base), v_L = Δθ·L·i_pu
    @see    [Motor_Electrical.md § Turn Base](../../Docs/Design/MotorElectrical/Motor_Electrical.md#turn-base)
*/
static inline uint32_t Motor_Ld_PuTurn(const Motor_Electrical_T * p_electrical) { return l_pu_of_angle_freq(MOTOR_ANGLE_FREQ_MAX, Motor_Board_VMaxVolts(), Motor_Board_IMaxAmps(), p_electrical->LdInv); }
static inline uint32_t Motor_Lq_PuTurn(const Motor_Electrical_T * p_electrical) { return l_pu_of_angle_freq(MOTOR_ANGLE_FREQ_MAX, Motor_Board_VMaxVolts(), Motor_Board_IMaxAmps(), p_electrical->LqInv); }

static inline void Motor_SetLd_PuTurn(Motor_Electrical_T * p_electrical, uint32_t ld_turn) { p_electrical->LdInv = angle_freq_of_l_pu(MOTOR_ANGLE_FREQ_MAX, Motor_Board_VMaxVolts(), Motor_Board_IMaxAmps(), ld_turn); }
static inline void Motor_SetLq_PuTurn(Motor_Electrical_T * p_electrical, uint32_t lq_turn) { p_electrical->LqInv = angle_freq_of_l_pu(MOTOR_ANGLE_FREQ_MAX, Motor_Board_VMaxVolts(), Motor_Board_IMaxAmps(), lq_turn); }

/*!
    @brief  e = ω · ψ as s = θ · r, at a unit arc: ψ in Wb, L in H are the radius, the rate is the angle.
    @note   Unset reads 0 both ways.
*/
static inline int32_t _Motor_Electrical_SiOf(angle_freq_t rate, uint32_t scale) { return (rate > 0) ? angle16_arc_radius(rate, scale) : 0; }
static inline angle_freq_t _Motor_Electrical_RateOfSi(int32_t si, uint32_t scale) { return (si > 0) ? angle16_of_arc(scale, si) : 0; }


/*!
    @brief  VBemf_Pu at the speed base, so ψ_pu at the speed base.
    @remark Speed_pu = 1.0 where phase peak BEMF = V_base / 2, the phase peak at VBus = V_base (M = 2).
    @see    [Motor_Electrical.md § Speed Base](../../Docs/Design/MotorElectrical/Motor_Electrical.md#speed-base)
*/
#define MOTOR_SPEED_BASE_V_PU (FRACT16_SCALE / 2)

/*!
    @brief  The speed at a phase-peak back-EMF, speed_pu = 2 · v_pu, saturated at the speed base.
    @remark The feedback saturates there too, Angle_ResolveSpeed_Pu().
*/
static inline uint16_t Motor_SpeedOfVPhase_Pu(ufract16_t vPhase) { return math_min((uint32_t)vPhase * FRACT16_SCALE / MOTOR_SPEED_BASE_V_PU, INT16_MAX); }

/*!
    @brief  speed_pu = 2 · V_RATED_pu / √3. The speed at which the line-to-line back-EMF reaches the board's rated voltage: the speed ceiling with field weakening.
    @note   A ceiling of the speed limits, which act on the speed loop: a torque or voltage command is not held to it.
    @remark A floated bridge rectifies the back-EMF into the bus. A hardware trip that resets the MCU floats it at any speed, so the ceiling does not count on V0.
*/
static inline uint16_t Motor_SpeedEmfLimit_Pu(void) { return Motor_SpeedOfVPhase_Pu(fract16_mul(Motor_Board_VRated_Pu(), FRACT16_1_DIV_SQRT3)); }


/*!
    @brief  Speed at a bus voltage, phase peak back-EMF = V_bus / 2.
    @remark V_MAX gives the base, VNominal the rated speed.
*/
static inline angle_freq_t Motor_Speed_AngleFreqOfVBus(const Motor_Electrical_T * p_electrical, uint16_t vBus_V) { return (uint64_t)p_electrical->PsiInv * vBus_V * MOTOR_SPEED_BASE_V_PU / FRACT16_SCALE; }

/*!
    @brief  ω_base, the speed at the board's V_MAX: SpeedBase [rpm] = Kv * V_MAX. Bounds PID input.
    @return [angle16/s] electrical
    @note   Motor_Board_VMaxVolts() is configurable VBus Max.
    @see    [Motor_Electrical.md § Speed Base](../../Docs/Design/MotorElectrical/Motor_Electrical.md#speed-base)
*/
static inline angle_freq_t Motor_SpeedBase_AngleFreq(const Motor_Electrical_T * p_electrical) { return Motor_Speed_AngleFreqOfVBus(p_electrical, Motor_Board_VMaxVolts()); }
static inline angle_dt_t Motor_SpeedBase_AngleDt(const Motor_Electrical_T * p_electrical) { return angle_dt_of_angle_freq(MOTOR_CONTROL_FREQ, Motor_SpeedBase_AngleFreq(p_electrical)); }
static inline uint32_t Motor_SpeedBase_Rpm(const Motor_Electrical_T * p_electrical) { return mech_rpm_of_el_angle_freq(p_electrical->PolePairs, Motor_SpeedBase_AngleFreq(p_electrical)); }

static inline accum32_t Motor_Speed_PuOfRpm(const Motor_Electrical_T * p_electrical, int16_t speed_rpm) { return speed_rpm * INT16_MAX / (int32_t)Motor_SpeedBase_Rpm(p_electrical); }
static inline int16_t Motor_Speed_RpmOfPu(const Motor_Electrical_T * p_electrical, accum32_t speed_pu) { return speed_pu * (int32_t)Motor_SpeedBase_Rpm(p_electrical) / 32768; }

/*!
    @brief  Field Weakening. Id budget bounded by the board FW rating. Iq budget is the remaining component of the rated current vector.
*/
typedef struct
{
    ufract16_t IfwLimit;     /*!< [0:32767] max demagnetizing I magnitude; 0 = FW disabled */
    ufract16_t IfwGain;      /*!< Field weakening integrator gain per I loop cycle, MOTOR_I_LOOP_FREQ: every control cycle as built */
}
Motor_FieldWeakeningTuning_T;

static inline ufract16_t Motor_FieldWeakening_IsMax(const Motor_FieldWeakeningTuning_T * p_tuning) { return Motor_Board_IRatedPeak_Pu(); }
static inline ufract16_t Motor_FieldWeakening_IdLimit(const Motor_FieldWeakeningTuning_T * p_tuning) { return math_min(p_tuning->IfwLimit, Motor_Board_IRatedFw_Pu()); }
static inline ufract16_t Motor_FieldWeakening_IqLimit(const Motor_FieldWeakeningTuning_T * p_tuning) { return fract16_vector_component(Motor_FieldWeakening_IdLimit(p_tuning), Motor_Board_IRatedPeak_Pu()); }

static inline bool Motor_FieldWeakening_IsEnabled(const Motor_FieldWeakeningTuning_T * p_tuning) { return (Motor_FieldWeakening_IdLimit(p_tuning) > 0U); }


static inline Motor_UnitBasis_T Motor_UnitBasis_Board(void) { return (Motor_UnitBasis_T) { .V = Motor_Board_VMaxVolts(), .I = Motor_Board_IMaxAmps(), .F = MOTOR_ANGLE_FREQ_MAX }; }
