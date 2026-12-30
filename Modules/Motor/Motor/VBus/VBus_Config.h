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
    @file   VBus_Config.h
    @author FireSourcery
    @brief  [Brief description of the file]
*/
/******************************************************************************/
#include "../Components/Motor_Board.h"
#include "Transducer/Monitor/Voltage/VMonitor.h"

#include "Math/Fixed/fract16.h"
#include "Math/Linear/linear_math.h"

#include <stdint.h>
#include <stdbool.h>


/******************************************************************************/
/*!
    NVM Config
*/
/******************************************************************************/
typedef struct VBus_Config
{
    /* Pack profile */
    uint16_t VSupplyNominal_V;     /* Pack nominal [V]. Speed-derate divisor, startup value, config-wizard anchor. alternatively update to pu*/
    // uint16_t VFullPower_V;      /* Full I at/above this. Typically same as VSupplyNominal, but may be raised for headroom. */
    uint16_t IDischargeLimit_Pu;   /* Supply DC current out of the pack, PU of the I base */
    uint16_t IChargeLimit_Pu;      /* Supply DC current into the pack (regen), PU of the I base */

    /* Derate floor scales — fraction of the respective limit at the ramp's saturated end */
    uint16_t IDerateUnderVFloor;   /* I-limit scale at VLowDerate  (e.g. 0.30). Floor for VBus_IDerate_UnderV ramp */
    uint16_t IDerateOverVFloor;    /* Regen-I scale at VHighDerate (e.g. 0). Floor for VBus_IDerate_OverV  ramp (regen) */
    uint16_t SpeedDerateFloor;     /* Speed-limit scale clamp (e.g. 0.70) — back-EMF headroom preserved even at low VBus. Floor for speed derate (back-EMF ceiling) */
}
VBus_Config_T;

/*
    The monitor thresholds are a separate partition, [VMonitor_Config_T] held by VBus_T.MonitorState.
    Configs do not nest: a nested Config is a second writable copy of the one its runtime holds.
*/

/*
    Li-ion default config — thresholds anchored to cell chemistry, scaled around VNominal.

    Per-cell voltages (3.7 V nominal / 3.0 V cutoff / 4.2 V fresh):
        Fresh charge   4.20 V → 114% of nominal  (Warning.LimitHigh) — regen derate starts here
        Nominal        3.70 V → 100%             (Nominal)
        BMS cutoff     3.00 V →  81% of nominal  (FaultUnderLimit)
    Hardware / pre-cutoff margins (tunable per platform):
        OV margin      over lead-acid boost, 14.7 V on 12 V or 122.5% → 125%  (FaultOverLimit), within the board's limit [VBus_MonitorConfig_LimitToBoard]
        Pre-UV margin  +10% above cutoff  →  89%  (Warning.LimitLow) — I-derate ramp start
        Warning hyst   3% of nominal       (~1 V at 37 V)
*/
#define VBUS_MONITOR_CONFIG_LIION(VNominal, VMax) (VMonitor_Config_T) \
{                                                                                                               \
    .Nominal                = ((VNominal) * ACCUM32(1.000F) / (VMax)),  /* 100% — 37 V VSupplyRef */              \
    .Fault.LimitHigh        = ((VNominal) * ACCUM32(1.250F) / (VMax)),  /* 125% — 46 V — over any charge level */ \
    .Warning.LimitHigh      = ((VNominal) * ACCUM32(1.135F) / (VMax)),  /* 114% — 42 V — fresh, regen chop */     \
    .Warning.LimitLow       = ((VNominal) * ACCUM32(0.890F) / (VMax)),  /*  89% — 33 V — I-derate start */        \
    .Fault.LimitLow         = ((VNominal) * ACCUM32(0.810F) / (VMax)),  /*  81% — 30 V — BMS cutoff */            \
    .Warning.Deadband       = ((VNominal) * ACCUM32(0.030F) / (VMax)),  /*   3% — ~1 V at 37 V */                 \
    .IsEnabled              = true,                                                                             \
}

/* i_dc = √3/2·|i_dq|, the supply current of a phase peak at full modulation and unity power factor */
#define VBUS_I_DC_OF_I_PHASE(IPhase) ((IPhase) * FRACT16(0.86602540F) / FRACT16_SCALE)

#define VBUS_CONFIG_LIION(VNominal, IRatedPeak) (VBus_Config_T) \
{                                                                                                  \
    .VSupplyNominal_V           = (VNominal),                                                    \
    .IDischargeLimit_Pu = VBUS_I_DC_OF_I_PHASE(IRatedPeak),  /* the board's rating until set to the pack's */ \
    .IChargeLimit_Pu    = VBUS_I_DC_OF_I_PHASE(IRatedPeak),                              \
    .IDerateUnderVFloor = FRACT16(0.30F),  /* 30% I-max at ramp bottom */                \
    .IDerateOverVFloor  = FRACT16(0.0F),   /* no regen at ramp top, the fault */         \
    .SpeedDerateFloor   = FRACT16(0.70F),  /* speed clamp never below 70% */             \
}


static inline VBus_Config_T VBus_Config_LiIon(uint16_t vNominal_V) { return VBUS_CONFIG_LIION(math_min(vNominal_V, Motor_Board_VRated_Volts()), Motor_Board_IRatedPeak_Pu()); }
static inline VMonitor_Config_T VBus_MonitorConfig_LiIon(uint16_t vNominal_V) { return VBUS_MONITOR_CONFIG_LIION(math_min(vNominal_V, Motor_Board_VRated_Volts()), Motor_Board_VMaxVolts()); }



/******************************************************************************/
/*!
    VMonitor alias
*/
/******************************************************************************/
/*
    - Regen-derate uses [VFullPower:VHighDerate] (OV ramp). Full regen below VFullPower, floor regen above VHighDerate.
    - I-derate uses [VLowDerate:VFullPower] (UV ramp). Full I above VFullPower, floor I below VLowDerate.
*/
static inline ufract16_t VBus_VFullPower_Pu(const VMonitor_Config_T * p_monitorConfig) { return p_monitorConfig->Nominal; }
static inline ufract16_t VBus_VHighDerate_Pu(const VMonitor_Config_T * p_monitorConfig) { return p_monitorConfig->Warning.LimitHigh; }
static inline ufract16_t VBus_VLowDerate_Pu(const VMonitor_Config_T * p_monitorConfig) { return p_monitorConfig->Warning.LimitLow; }

/* VBus_Reinit derives the monitor Nominal from it */
static inline uint16_t VBus_VSupplyNominal_V(const VBus_Config_T * p_vbus) { return p_vbus->VSupplyNominal_V; }
static inline void VBus_SetVSupplyNominal_V(VBus_Config_T * p_vbus, uint16_t vSupplyNominal_V) { p_vbus->VSupplyNominal_V = math_min(vSupplyNominal_V, Motor_Board_VRated_Volts()); }

static inline void VBus_Monitor_SetVNominal_V(VMonitor_Config_T * p_vbus, uint16_t vSupplyNominal_V) { p_vbus->Nominal = Motor_Board_V_PuOfVolts(math_min(vSupplyNominal_V, Motor_Board_VRated_Volts())); }


static inline uint16_t VBus_VFullPower_V(const VBus_Config_T * p_vbus) { return p_vbus->VSupplyNominal_V; }
static inline uint16_t VBus_GetVLowDerate_V(const VMonitor_Config_T * p_monitorConfig) { return Motor_Board_V_VoltsOfPu(p_monitorConfig->Warning.LimitLow); }
static inline uint16_t VBus_GetVHighDerate_V(const VMonitor_Config_T * p_monitorConfig) { return Motor_Board_V_VoltsOfPu(p_monitorConfig->Warning.LimitHigh); }


/******************************************************************************/
/*!
    Validate / IsValid
*/
/******************************************************************************/
/* Preliminary limit for current based on rated peak current */
static inline uint16_t _VBus_Config_ILimit() { return fract16_mul(Motor_Board_IRatedPeak_Pu(), FRACT16_SQRT3_DIV_2); }

static inline void VBus_Config_Validate(VBus_Config_T * p_config)
{
    p_config->VSupplyNominal_V   = math_min(p_config->VSupplyNominal_V, Motor_Board_VRated_Volts());
    p_config->IDischargeLimit_Pu = math_min(p_config->IDischargeLimit_Pu, _VBus_Config_ILimit());
    p_config->IChargeLimit_Pu    = math_min(p_config->IChargeLimit_Pu,    _VBus_Config_ILimit());
    p_config->IDerateUnderVFloor = math_min(p_config->IDerateUnderVFloor, INT16_MAX);
    p_config->IDerateOverVFloor  = math_min(p_config->IDerateOverVFloor,  INT16_MAX);
    p_config->SpeedDerateFloor   = math_min(p_config->SpeedDerateFloor,   INT16_MAX);
}

static inline bool VBus_Config_IsValid(const VBus_Config_T * p_config)
{
    return ((p_config->VSupplyNominal_V != 0U)
        && (p_config->VSupplyNominal_V   <= Motor_Board_VRated_Volts())
        && (p_config->IDischargeLimit_Pu <= _VBus_Config_ILimit())
        && (p_config->IChargeLimit_Pu    <= _VBus_Config_ILimit())
        && (p_config->IDerateUnderVFloor <= INT16_MAX)
        && (p_config->IDerateOverVFloor  <= INT16_MAX)
        && (p_config->SpeedDerateFloor   <= INT16_MAX));
}

/*!
    @brief  Hold the overvoltage thresholds within the board's limit, Motor_Board_VLimit_Pu(): the fault at the limit, the warning at 0.95 of it.
    @remark The fault protects the board, the warning the pack. 0.95 keeps the regen ramp at least 5 % of the limit wide.
*/
static inline void VBus_MonitorConfig_LimitToBoard(VMonitor_Config_T * p_monitorConfig)
{
    p_monitorConfig->Fault.LimitHigh   = math_min(p_monitorConfig->Fault.LimitHigh,   Motor_Board_VLimit_Pu());
    p_monitorConfig->Warning.LimitHigh = math_min(p_monitorConfig->Warning.LimitHigh, fract16_mul(Motor_Board_VLimit_Pu(), FRACT16(0.95F)));
}

/* The derate ramps span [Fault:Warning], nonzero on both sides */
static inline bool VBus_MonitorConfig_IsValid(const VMonitor_Config_T * p_monitorConfig)
{
    return ((p_monitorConfig->Warning.LimitLow  < p_monitorConfig->Nominal)
        && (p_monitorConfig->Warning.LimitHigh > p_monitorConfig->Nominal)
        && (p_monitorConfig->Fault.LimitLow  < p_monitorConfig->Warning.LimitLow)
        && (p_monitorConfig->Fault.LimitHigh > p_monitorConfig->Warning.LimitHigh));
}



/******************************************************************************/
/*!

*/
/******************************************************************************/
typedef enum VBus_ConfigId
{
    VBUS_CONFIG_ID_VSUPPLY_NOMINAL_V,
    VBUS_CONFIG_ID_IDERATE_UNDER_V_FLOOR,
    VBUS_CONFIG_ID_IDERATE_OVER_V_FLOOR,
    VBUS_CONFIG_ID_SPEED_DERATE_FLOOR,
    VBUS_CONFIG_ID_I_DISCHARGE_LIMIT,
    VBUS_CONFIG_ID_I_CHARGE_LIMIT,
}
VBus_ConfigId_T;

static int VBus_ConfigId_Get(const VBus_Config_T * p_config, VBus_ConfigId_T id)
{
    int value = 0;
    switch (id)
    {
        case VBUS_CONFIG_ID_VSUPPLY_NOMINAL_V:        value = p_config->VSupplyNominal_V; break;
        case VBUS_CONFIG_ID_IDERATE_UNDER_V_FLOOR:    value = p_config->IDerateUnderVFloor; break;
        case VBUS_CONFIG_ID_IDERATE_OVER_V_FLOOR:     value = p_config->IDerateOverVFloor; break;
        case VBUS_CONFIG_ID_SPEED_DERATE_FLOOR:       value = p_config->SpeedDerateFloor; break;
        case VBUS_CONFIG_ID_I_DISCHARGE_LIMIT:        value = p_config->IDischargeLimit_Pu; break;
        case VBUS_CONFIG_ID_I_CHARGE_LIMIT:           value = p_config->IChargeLimit_Pu; break;
        default: break;
    }
    return value;
}

/* alternatively move to a command id */
// caller handle VBus_Config_LiIon /* re-init whole partition, profile anchored to nominal */
static void VBus_ConfigId_Set(VBus_Config_T * p_config, VBus_ConfigId_T id, int value)
{
    switch (id)
    {
        case VBUS_CONFIG_ID_VSUPPLY_NOMINAL_V:        VBus_SetVSupplyNominal_V(p_config, value); break;
        case VBUS_CONFIG_ID_IDERATE_UNDER_V_FLOOR:    p_config->IDerateUnderVFloor = value; break;
        case VBUS_CONFIG_ID_IDERATE_OVER_V_FLOOR:     p_config->IDerateOverVFloor = value; break;
        case VBUS_CONFIG_ID_SPEED_DERATE_FLOOR:       p_config->SpeedDerateFloor = value; break;
        /* Clamped on set, a pack rating above the board's never binds. [VBus_Config_IsValid] would otherwise fault the next boot */
        case VBUS_CONFIG_ID_I_DISCHARGE_LIMIT:        p_config->IDischargeLimit_Pu = math_clamp(value, 0, _VBus_Config_ILimit()); break;
        case VBUS_CONFIG_ID_I_CHARGE_LIMIT:           p_config->IChargeLimit_Pu = math_clamp(value, 0, _VBus_Config_ILimit()); break;
        default: break;
    }
}

#include "../Phase_Input/Phase_ADC.h" /*  */
/*  */
static inline uint32_t VBus_BoardId_Get(VDivider_ConfigId_T var_id)
{
    switch (var_id)
    {
        case VDIVIDER_BOARD_R1: return PHASE_BOARD.V_PHASE_R1;
        case VDIVIDER_BOARD_R2: return PHASE_BOARD.V_PHASE_R2;
        default: return 0U;
    }
}