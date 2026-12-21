#pragma once

/******************************************************************************/
/*!
    @section LICENSE

    Copyright (C) 2026 FireSourcery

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
    @file   VBus.h
    @author FireSourcery
    @brief  DC bus voltage module.
*/
/******************************************************************************/
#include "VBus_Config.h"
#include "../Components/Motor_Board.h" /* Motor_Board_VMaxVolts */
#include "Transducer/Monitor/Voltage/VMonitor.h"

#include "Math/Fixed/fract16.h"
#include "Math/Linear/linear_math.h"

#include <stdint.h>
#include <stdbool.h>


/*
    Unified VBus concept for cohesion across MotorController and Motor layers.
    This keeps all bus voltage concepts together in one place, instead of scattering them across multiple layers.
    - Motor's FOC/SVPWM code reads VBus_Pu and VBusInv_Pu for voltage normalization and derating calculations.
    - Controller layer calls VBus_Capture / VBus_PollMonitor

    Owns:
        - Live filtered ratio (VBus_Pu, 1/VBus) for FOC Vout normalization.
        - Battery / pack profile and derating thresholds.
        - I-limit and speed-limit derating curves.

    Does NOT own:
        - ADC channel binding / ADCU<->Volts unit conversion — held by
        the layer that binds the physical channel (MotorController).
*/
/*
    MOTOR_BOARD.V_MAX -> ADC Saturation
    MOTOR_BOARD.V_RATED -> controller voltage max
    Config.Nominal -> user set nominal voltage
    VBus -> live voltage
*/
/******************************************************************************/
/*!
    VBus — live state + embedded config
*/
/******************************************************************************/
typedef struct VBus
{
    uint16_t VBus_Pu;           /* Filtered live ratio — canonical FOC input */
    uint32_t VBusInv_Pu;        /* 1 / VBus, accum32-shifted — cached for Vout normalization */

    /* Precomputed derate slopes */
    int32_t IDerateUnderVSlope;     /* ((FRACT16_MAX - floor) << 15) / (WarnLow - FaultUnder), positive, rising  */
    int32_t IDerateOverVSlope;      /* ((floor - FRACT16_MAX) << 15) / (FaultOver - WarnHigh), negative, falling */

    /* Specialized composition of VMonitor */
    VMonitor_State_T MonitorState;  /* Holds the monitor partition, MonitorState.Config */
    /* Caller holds Nvm Address */
    VBus_Config_T Config;           /* Battery profile + derate shape. Loaded from NVM at init. */
}
VBus_T;

/******************************************************************************/
/*!
    Capture
*/
/******************************************************************************/
/* Phase scaling without filter */
/* 1/VBus_pu -> accum32, 1/VBus_V -> fract32 */
static inline void _VBus_Capture(VBus_T * p_vbus, uint16_t fract16)
{
    p_vbus->VBus_Pu = fract16;
    p_vbus->VBusInv_Pu = fract16_div(FRACT16_SCALE, p_vbus->VBus_Pu);
}

/*
    Rolling two-sample filter; matches the prior Phase_VBus single-pole behavior.
*/
static inline void VBus_Capture(VBus_T * p_vbus, uint16_t fract16)
{
    _VBus_Capture(p_vbus, ((uint32_t)fract16 + p_vbus->VBus_Pu) / 2U);
}

/*
    Optionally as Adc callback, per control cycle
*/
#include "../Phase_Input/Phase_ADC.h" /* for Phase_ADC_VPuOf() */
static inline void VBus_ADC_Capture(VBus_T * p_vbus, adc_result_t adcu) { VBus_Capture(p_vbus, Phase_ADC_VPuOf(adcu)); }
/* Proc divide separately */
static inline void VBus_ADC_CaptureVPu(VBus_T * p_vbus, adc_result_t adcu) { _VBus_Capture(p_vbus, Phase_ADC_VPuOf(adcu)); }
/* optionally separate filter for monitor vs vout scaling  */

/******************************************************************************/
/*!
    Accessors — live ratio (FOC / modulation)
    Motor Access
*/
/******************************************************************************/
static inline ufract16_t VBus_Pu(const VBus_T * p_vbus) { return p_vbus->VBus_Pu; }
static inline uint32_t VBus_Inv_Pu(const VBus_T * p_vbus) { return p_vbus->VBusInv_Pu; }

/* Motor_Board_VMaxVolts common base */
static inline uint16_t VBus_Volts(const VBus_T * p_vbus) { return fract16_mul(p_vbus->VBus_Pu, Motor_Board_VMaxVolts()); }

/* Runtime phase peak references — VBus/2 (sine) and VBus/√3 (SVPWM) */
static inline ufract16_t VBus_GetVPhaseRef(const VBus_T * p_vbus) { return p_vbus->VBus_Pu / 2U; }
static inline ufract16_t VBus_GetVPhaseRefSvpwm(const VBus_T * p_vbus) { return fract16_mul(p_vbus->VBus_Pu, FRACT16_1_DIV_SQRT3); }

/* Normalize a phase voltage to fraction-of-VBus (duty cycle) */
static inline ufract16_t VBus_NormOf(const VBus_T * p_vbus, fract16_t phaseV) { return (int32_t)phaseV * p_vbus->VBusInv_Pu / FRACT16_SCALE; }

/* Derived from Config.VSupplyNominal_V by VBus_Reinit */
static inline uint16_t VBus_VNominal_Pu(const VBus_T * p_vbus) { return p_vbus->MonitorState.Config.Nominal; }
/* The overvoltage fault threshold, the highest bus the system runs on */
static inline uint16_t VBus_VFaultHigh_Pu(const VBus_T * p_vbus) { return p_vbus->MonitorState.Config.Fault.LimitHigh; }

static inline void VBus_SetVNominal_V(VBus_T * p_vbus, uint16_t vNominal_V)
{
    VBus_SetVSupplyNominal_V(&p_vbus->Config, vNominal_V);
    VBus_Monitor_SetVNominal_V(&p_vbus->MonitorState.Config, vNominal_V);
}


/******************************************************************************/
/*!
    Derating — battery droop (UV ramp) and regen chopping (OV ramp).
    The ramps are ratios of 1.0, applied to the supply limits below. [VBus_FOC.h] maps those onto the q axis.

    Battery VBus spans a wide range: peak (freshly charged, no load),
    nominal (VSupplyRef), through sag under load, down to undervoltage cutoff.
    Two independent derating windows compensate:

      Undervoltage window  [VCut_Under:VFull]
        Shrinks current limit and/or speed limit as VBus falls.
        Purpose: prevent load-induced sag from tripping the UV fault,
        preserve battery runtime, respect chemistry discharge curves.

      Overvoltage window    [VFull_Regen:VCut_Over]
        Shrinks regen current as VBus rises.
        Purpose: prevent regen-induced OV fault, protect caps and pack.

    Linear two-point ramp. A floor keeps motion possible inside the
    warning region instead of cutting to zero. All thresholds are in
    fract16 VBus units so derating shares the same scale as the monitor.
*/
/******************************************************************************/
/*
    Undervoltage I-limit derate — ramp rising with VBus. (battery droop).
      VBus >= vFull_f16 → FRACT16_MAX (full I)
      VBus <= vCut_f16  → floor       (minimum I)
    [VCut_Under:VFull] => [floor, 1]
*/
static inline ufract16_t _VBus_IDerateUnderVOf(const VBus_T * p_vbus, const VMonitor_Config_T * p_config)
{
    return (ufract16_t)linear_map_slope_sat(p_vbus->IDerateUnderVSlope, 15, p_config->Fault.LimitLow, p_config->Warning.LimitLow, p_vbus->Config.IDerateUnderVFloor, FRACT16_MAX, p_vbus->VBus_Pu);
}

/*
    Overvoltage regen-I derate — ramp falling with VBus. (regen chopping).
      VBus <= vFull_f16 → FRACT16_MAX (full regen)
      VBus >= vCut_f16  → floor       (minimum regen)
    [VFull_Regen:VCut_Over] => [1, floor]
*/
static inline ufract16_t _VBus_IDerateOverVOf(const VBus_T * p_vbus, const VMonitor_Config_T * p_config)
{
    return (ufract16_t)linear_map_slope_sat(p_vbus->IDerateOverVSlope, 15, p_config->Warning.LimitHigh, p_config->Fault.LimitHigh, FRACT16_MAX, p_vbus->Config.IDerateOverVFloor, p_vbus->VBus_Pu);
}

/* UV rising:  floor + (slope * (vBus - vCutoff) >> 15) */
static inline ufract16_t VBus_GetIDerateUnderV(const VBus_T * p_vbus) { return _VBus_IDerateUnderVOf(p_vbus, &p_vbus->MonitorState.Config); }

/* OV falling: FRACT16_MAX - (slope * (vBus - vWarnHigh) >> 15) */
static inline ufract16_t VBus_GetIDerateOverV(const VBus_T * p_vbus) { return _VBus_IDerateOverVOf(p_vbus, &p_vbus->MonitorState.Config); }

/*
    Supply limits — the ramps on the configured DC limits. DC current PU of the I base.
*/
static inline uint16_t VBus_IDischargeLimit_Pu(const VBus_T * p_vbus) { return fract16_mul(VBus_GetIDerateUnderV(p_vbus), p_vbus->Config.IDischargeLimit_Pu); }
static inline uint16_t VBus_IChargeLimit_Pu(const VBus_T * p_vbus) { return fract16_mul(VBus_GetIDerateOverV(p_vbus), p_vbus->Config.IChargeLimit_Pu); }

/* The supply window on i_dc, drawing positive */
static inline interval_t VBus_ILimitInterval(const VBus_T * p_vbus) { return (interval_t){ .low = 0 - VBus_IChargeLimit_Pu(p_vbus), .high = VBus_IDischargeLimit_Pu(p_vbus) }; }

/*
    Derate expressed as mutually exclusive active condition.
*/
static inline ufract16_t VBus_IDerateActive(const VBus_T * p_vbus)
{
    switch (p_vbus->MonitorState.Status)
    {
        case VMONITOR_STATUS_WARNING_LOW: return VBus_GetIDerateUnderV(p_vbus);
        case VMONITOR_STATUS_WARNING_HIGH: return VBus_GetIDerateOverV(p_vbus);
        case VMONITOR_STATUS_FAULT_OVERVOLTAGE: return 0;
        case VMONITOR_STATUS_FAULT_UNDERVOLTAGE: return 0;
        case VMONITOR_STATUS_NORMAL: return FRACT16_MAX;
        default: return FRACT16_MAX;
    }
}
/* derate generating, motoring  */
// static inline interval_t VBus_IDeratePair(const VBus_T * p_vbus) { return (interval_t){ .low = VBus_GetIDerateOverV(p_vbus), .high = VBus_GetIDerateUnderV(p_vbus) }; }

/*
    Speed-limit derate — back-EMF constraint.
      scale = clamp(VBus / VSupplyNominal, floor, 1.0)

    Max achievable speed at unity modulation ∝ VBus. Running above forces
    field weakening or saturates current; clamping keeps the drive linear.
    Floor prevents the speed ceiling from collapsing to zero when the pack sags deep.
    Below the floor, without field weakening, the limit sits past the circle [Motor_FOC_SpeedVLimit_Pu]: the speed PI's anti-windup holds it [Decision 0014].
        alternatively floor 0 without field weakening, so the limit follows the circle all the way down.
*/
static inline ufract16_t VBus_GetSpeedDerate(const VBus_T * p_vbus)
{
    return math_clamp(fract16_div(p_vbus->VBus_Pu, VBus_VNominal_Pu(p_vbus)), p_vbus->Config.SpeedDerateFloor, FRACT16_MAX);
    // return math_clamp(fract16_mul(p_vbus->VBus_Pu, p_vbus->PerVNominal_Fract32), p_vbus->Config.SpeedDerateFloor, FRACT16_MAX);
}




/******************************************************************************/
/*!
    Charge-level estimator — % of (Nominal - Fault.LimitLow) span. Rough gauge for UI.
*/
/******************************************************************************/
static inline uint32_t VBus_GetChargeLevel(const VBus_T * p_vbus)
{
    return fract16_normalize_sat(p_vbus->MonitorState.Config.Fault.LimitLow, p_vbus->MonitorState.Config.Warning.LimitHigh, p_vbus->VBus_Pu);
}


/******************************************************************************/
/*!
    Init
*/
/******************************************************************************/
/*
    Seed live state to VSupplyNominal before the first ADC sample lands.
*/
static inline void VBus_InitLive(VBus_T * p_vbus)
{
    _VBus_Capture(p_vbus, Motor_Board_V_PuOfVolts(p_vbus->Config.VSupplyNominal_V));
    // p_vbus->PerVNominal_Fract32 = (uint32_t)FRACT16_MAX * 65536U / Motor_Board_V_PuOfVolts(p_vbus->Config.VSupplyNominal_V);
}

/* Precompute rising/falling slopes from config thresholds + floor values. Shift=15 is safe for fract16 range (max 32767<<15 = 1.07B < INT32_MAX). */
static inline void VBus_InitDerateSlopes(VBus_T * p_vbus)
{
    int32_t underSpan = (int32_t)p_vbus->MonitorState.Config.Warning.LimitLow - p_vbus->MonitorState.Config.Fault.LimitLow;
    int32_t overSpan = (int32_t)p_vbus->MonitorState.Config.Fault.LimitHigh - p_vbus->MonitorState.Config.Warning.LimitHigh;
    p_vbus->IDerateUnderVSlope = fract16_div((int32_t)FRACT16_MAX - p_vbus->Config.IDerateUnderVFloor, underSpan);
    p_vbus->IDerateOverVSlope = fract16_div((int32_t)p_vbus->Config.IDerateOverVFloor - FRACT16_MAX, overSpan);
}

/*
    Re-derive from both held partitions. Live state untouched.
    Call after writing either partition in place.
    Monitor last, its mode resolves once the derate slopes are consistent.
*/
static inline void VBus_Reinit(VBus_T * p_vbus)
{
    p_vbus->MonitorState.Config.Nominal = Motor_Board_V_PuOfVolts(p_vbus->Config.VSupplyNominal_V);
    VBus_InitDerateSlopes(p_vbus);
    RangeMonitor_InitFrom(&p_vbus->MonitorState, NULL);
}

/*
    Per partition. Monitor partition first at boot: the derate slopes divide by its threshold spans.
*/
static inline void VBus_InitMonitor(VBus_T * p_vbus, const VMonitor_Config_T * p_config)
{
    if (p_config != NULL) { p_vbus->MonitorState.Config = *p_config; }
    VBus_Reinit(p_vbus);
}

static inline void VBus_InitBase(VBus_T * p_vbus, const VBus_Config_T * p_config)
{
    if (p_config != NULL) { p_vbus->Config = *p_config; }
    VBus_Reinit(p_vbus);
}



/******************************************************************************/
/*!
    VarId accessors
*/
/******************************************************************************/
typedef enum VBus_VarId
{
    VBUS_VAR_ID_VBUS_FRACT16,
    VBUS_VAR_ID_PER_V_FRACT32,
    VBUS_VAR_ID_CHARGE_LEVEL_FRACT16,
}
VBus_VarId_T;

static inline uint32_t VBus_VarId_Get(const VBus_T * p_vbus, VBus_VarId_T var_id)
{
    switch (var_id)
    {
        case VBUS_VAR_ID_VBUS_FRACT16: return p_vbus->VBus_Pu;
        case VBUS_VAR_ID_PER_V_FRACT32: return p_vbus->VBusInv_Pu;
        case VBUS_VAR_ID_CHARGE_LEVEL_FRACT16: return VBus_GetChargeLevel(p_vbus);
        default: return 0U;
    }
}

/*
    The invariant across both partitions: thresholds anchored to nominal.
    VSupplyNominal re-anchors the monitor partition with it. Caller re-derives with VBus_Reinit
*/
static inline void VBus_Config_Set(VBus_T * p_vbus, VBus_ConfigId_T id, int value)
{
    VBus_ConfigId_Set(&p_vbus->Config, id, value);
    if (id == VBUS_CONFIG_ID_VSUPPLY_NOMINAL_V) { p_vbus->MonitorState.Config = VBus_MonitorConfig_LiIon(p_vbus->Config.VSupplyNominal_V); }
}

