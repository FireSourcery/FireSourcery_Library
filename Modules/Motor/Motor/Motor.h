#pragma once
/******************************************************************************/
/*!
    @section LICENSE

    Copyright (C) 2023 FireSourcery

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
    @file   Motor.h
    @author FireSourcery
    @brief  Per Motor State Control.
*/
/******************************************************************************/
#include "Math/Fixed/fract16.h"
#include "Phase/Phase_VOut.h"
#include "Phase_Input/Phase_Input.h"
#include "Phase_Input/Phase_ADC.h"
#include "Phase_Input/Phase_Board.h"
#include "VBus/VBus.h"
#include "VBus/VBus_Monitor.h"
#include "VBus/VBus_FOC.h"

#include "Sensor/RotorSensor_Table.h"
#include "Sensor/RotorSensor.h"

#include "Math/FOC.h"

#include "Peripheral/ADC/ADC_Conversion.h"

#include "Transducer/Encoder/Encoder_MT.h"
#include "Transducer/Encoder/Encoder_ISR.h"
#include "Transducer/Monitor/Heat/HeatMonitor.h"

#include "Framework/StateMachine/StateMachine.h"
#include "Framework/StateMachine/_StateMachine.h" /* Include the private header to contain StateMachine_Active_T within Motor_Context_T */
#include "Framework/Timer/Timer.h"

#include "Math/Fixed/fixed.h"
#include "Math/Angle/Angle.h"
#include "Math/Angle/Angle_SpeedPu.h"
#include "Math/Linear/Linear.h"
#include "Math/Accumulator/Accumulator.h"
#include "Math/Ramp/Ramp.h"
#include "Math/PID/PID.h"

#include <stdint.h>
#include <stdbool.h>
#include <assert.h>

/* Static Def */
#include "Motor_Clock.h"
#include "Motor_Electrical.h"


/******************************************************************************/
/*
*/
/******************************************************************************/
#if !defined(MOTOR_V_MATCH_SENSOR) && !defined(MOTOR_V_MATCH_SPEED)
#define MOTOR_V_MATCH_SENSOR
#endif

#if !defined(MOTOR_UNIT_CONVERSION_LOCAL)
#define MOTOR_UNIT_CONVERSION_HOST
#endif

#if !defined(MOTOR_EXTERN_CONTROL_ENABLE)
#define MOTOR_EXTERN_CONTROL_DISABLE
#endif

#if !defined(MOTOR_OPEN_LOOP_RUN_ENABLE) && !defined(MOTOR_OPEN_LOOP_RUN_DISABLE)
#define MOTOR_OPEN_LOOP_RUN_ENABLE
#endif

#if !defined(MOTOR_CALIBRATION_ELECTRICAL_ENABLE) && !defined(MOTOR_CALIBRATION_ELECTRICAL_DISABLE)
#define MOTOR_CALIBRATION_ELECTRICAL_ENABLE
#endif

// #if !defined(MOTOR_CALIBRATION_HOMING_ENABLE) && !defined(MOTOR_CALIBRATION_HOMING_DISABLE)
// #define MOTOR_CALIBRATION_HOMING_ENABLE
// #endif

#if !defined(MOTOR_FOC_FIELD_WEAKENING_ENABLE) && !defined(MOTOR_FOC_FIELD_WEAKENING_DISABLE)
#define MOTOR_FOC_FIELD_WEAKENING_ENABLE
#endif


/*
    The freewheel limit's margin under the rectification onset [Motor_GetSpeedFreewheelLimit_Pu]: Kv tolerance and speed noise.
    alternatively FRACT16(0.866F) where the Kv may be a line-to-line figure (2/√3 over the model) [Motor_SetKv]; FRACT16_MAX for none.
*/
#if !defined(MOTOR_FREEWHEEL_V_MARGIN)
#define MOTOR_FREEWHEEL_V_MARGIN FRACT16(0.95F)
#endif

/* RUN's feedback loss continues on the open-loop ramp from the sensor's last angle [Motor_Sensor_FallbackState]. Off by default: the ramp imposes speed, not the command */
#if !defined(MOTOR_OPEN_LOOP_FALLBACK_ENABLE)
#define MOTOR_OPEN_LOOP_FALLBACK_DISABLE
#endif

// #if !defined(MOTOR_I_SUPPLY_LIMITS_ON_SPEED) && !defined(MOTOR_I_SUPPLY_LIMITS_ON_VBUS)  && !defined(MOTOR_I_SUPPLY_LIMITS_ON_MAIN)
// #define MOTOR_I_SUPPLY_LIMITS_ON_SPEED
// #endif


#ifndef MOTOR_CALIBRATION_BUFFER_SIZE
#define MOTOR_CALIBRATION_BUFFER_SIZE 128U
#endif

/******************************************************************************/
/*
*/
/******************************************************************************/
typedef enum Motor_CommutationMode
{
    MOTOR_COMMUTATION_MODE_FOC,
    MOTOR_COMMUTATION_MODE_SIX_STEP,
}
Motor_CommutationMode_T;

/*
    Direction Run SubState
*/
typedef enum Motor_Direction
{
    MOTOR_DIRECTION_CW = -1,
    MOTOR_DIRECTION_NULL = 0,
    MOTOR_DIRECTION_CCW = 1,
    MOTOR_DIRECTION_REVERSE = MOTOR_DIRECTION_CW,
    MOTOR_DIRECTION_FORWARD = MOTOR_DIRECTION_CCW,
}
Motor_Direction_T;

static inline Motor_Direction_T Motor_Direction_Cast(int direction)
{
    switch ((Motor_Direction_T)direction)
    {
        case MOTOR_DIRECTION_CW:
        case MOTOR_DIRECTION_CCW:
        case MOTOR_DIRECTION_NULL:
            return (Motor_Direction_T)direction;
        default: return MOTOR_DIRECTION_NULL; /* Invalid direction */
    }
}


/******************************************************************************/
/*
    Feedback Mode
*/
/******************************************************************************/
typedef union Motor_FeedbackMode
{
    struct
    {
        uint8_t OpenLoop   : 1U;
        uint8_t Current    : 1U;   /* 0 -> Voltage, 1-> Current */
        uint8_t Speed      : 1U;   /* 0 -> Voltage or Current only, 1 -> Speed feedback */
        uint8_t Position   : 1U;
    };
    uint8_t Value; /* Id */
}
Motor_FeedbackMode_T;

/* Defined as const bit-fields rather than enum. in line with bit as conditional, not all combination need to be defined */
/* OpenLoop handled with separate State Branch */
/* Run state may change to substate handling - Current/Speed same branch */
static const Motor_FeedbackMode_T MOTOR_FEEDBACK_MODE_VOLTAGE              = { .Speed = 0U, .Current = 0U, };
static const Motor_FeedbackMode_T MOTOR_FEEDBACK_MODE_CURRENT              = { .Speed = 0U, .Current = 1U, };
static const Motor_FeedbackMode_T MOTOR_FEEDBACK_MODE_SPEED_VOLTAGE        = { .Speed = 1U, .Current = 0U, };
static const Motor_FeedbackMode_T MOTOR_FEEDBACK_MODE_SPEED_CURRENT        = { .Speed = 1U, .Current = 1U, };

static inline Motor_FeedbackMode_T Motor_FeedbackMode_Cast(int value) { return (Motor_FeedbackMode_T) { .Value = value }; }

/*
    Voltage modes, Current = 0: Run on the voltage path [Motor_FOC_ProcAngleV], TorqueRamp and SpeedPid output in V.
    The one selection point of [MOTOR_VOLTAGE_CONTROL_MODE_ENABLE]. Without it IsVoltage reads false for every mode: the flag is stored, Run runs the current loop, and the voltage path folds out.
*/
#if defined(MOTOR_VOLTAGE_CONTROL_MODE_ENABLE)
#if defined(MOTOR_I_FEEDBACK_ON_PHASE)
#error "MOTOR_VOLTAGE_CONTROL_MODE_ENABLE with MOTOR_I_FEEDBACK_ON_PHASE: Run's ON_PHASE action runs the current loop in every mode"
#endif
static inline bool Motor_FeedbackMode_IsVoltage(Motor_FeedbackMode_T mode) { return (mode.Current == 0U); }
#else
static inline bool Motor_FeedbackMode_IsVoltage(Motor_FeedbackMode_T mode) { (void)mode; return false; }
#endif


/******************************************************************************/
/*
    Fault State Flags
*/
/******************************************************************************/
typedef union Motor_FaultFlags
{
    struct
    {
        uint16_t Overheat       : 1U;
        uint16_t PositionSensor : 1U;
        uint16_t InitCheck      : 1U;

        uint16_t RequestV0      : 1U;   /* Non-latching, held by the requester. A request: FAULT resolves it by speed, V0 above the freewheel limit, float within */
        uint16_t SafeStopTimeout : 1U;  /* [INTERVENTION_STATE_SAFE_STOP] did not reach zero speed in time. After RequestV0, to keep its bit */
    };
    uint16_t Value;
}
Motor_FaultFlags_T;

static const Motor_FaultFlags_T MOTOR_FAULT_OVERHEAT         = { .Overheat       = 1U };
static const Motor_FaultFlags_T MOTOR_FAULT_POSITION_SENSOR  = { .PositionSensor = 1U };
static const Motor_FaultFlags_T MOTOR_FAULT_INIT_CHECK       = { .InitCheck      = 1U };

static const Motor_FaultFlags_T MOTOR_FAULT_REQUEST_V0       = { .RequestV0 = 1U };


/*!
    @brief Motor Config - Runtime variable configuration. Store/Load from non volatile memory.
*/
typedef struct Motor_Config
{
    /*
        Calibration parameters
    */
    RotorSensor_Id_T SensorMode;
    Motor_Direction_T DirectionForward;         /* CCW/CW Assigned positive direction. Effectively Direction actual CCW */
    Motor_Electrical_T Electrical;              /* PolePairs, BEMF speed per volt, reactance speed per ohm d and q, Rs. Derives the speed base and the FOC parameters */
    uint16_t VSpeedAdjustment;                  /* Additional adjustment for VBemf match. ensure resume control at lower speed. */
    Phase_Triplet_T IabcZeroRef_Adcu;

    /*
        Persistent Base Limits.
        Limits of Input Ramps
        User view as unsigned. Physical frame.
        Use same units as Req/Feedback
    */
    uint16_t SpeedLimitForward_Pu;     /* [0:32767] = [0:100%] of SpeedTypeMax */
    uint16_t SpeedLimitReverse_Pu;
    uint16_t ILimitMotoring_Pu;        /* [0:32767] = [0:100%] of I_TYPE_MAX_AMPS. */
    uint16_t ILimitGenerating_Pu;

    /*
        Acceleration as slope:
        Pu per tick with additional ACCUMULATOR_SHIFT.
    */
    uint32_t SpeedRampSlope_PuPerTick;
    uint32_t TorqueRampSlope_PuPerTick;     /* Per I loop cycle, MOTOR_I_LOOP_FREQ: every control cycle as built */

    PID_Config_T PidSpeed;  /* Speed Control */
    PID_Config_T PidI;      /* Idq Control */
    Motor_FieldWeakeningTuning_T FieldWeakening;

    /*
        OpenLoop
    */
    /* Calibration and Jog Align */
    uint16_t IAlign_Pu;                 /* OpenLoop/Calibration Align Current, as fract16 of I_TYPE_MAX_AMPS. */
    uint16_t VAlign_Pu;                 /* OpenLoop/Calibration Align Voltage, as fract16 of V_TYPE_MAX_VOLTS. */
    uint32_t AlignTime_Cycles;               /* Ramp time and step duration */

    /* OpenLoop Run/StartUp Preset */
// #if defined(MOTOR_OPEN_LOOP_ENABLE)
    uint16_t OpenLoopRampSpeedFinal_Pu;
    uint32_t OpenLoopRampSpeedTime_Cycles;      /* Time to reach OpenLoopSpeed. Ticks at CONTROL_FREQ */
    uint16_t OpenLoopRampIFinal_Pu;
    uint32_t OpenLoopRampITime_Cycles;          /* Time to reach OpenLoopI */
// #endif

    Motor_CommutationMode_T CommutationMode; /* optional for runtime selection */

#if defined(MOTOR_SIX_STEP_ENABLE)
    Phase_Polar_Mode_T PhasePwmMode;     /* Only 1 nvm param for phase module. */
#endif
}
Motor_Config_T;


/*
    Motor Run-time variable "state". Referred to as context to avoid naming collision with StateMachine State_T
    "Procedural composition over a passive aggregate." Cohesion of StateMachine NvmConfig
*/
typedef struct Motor_Context
{
    /*
        State and SubStates
    */
    StateMachine_Active_T StateMachine;     /* Compile time mapped address */
    uint32_t ControlTimerBase;              /* Control Freq ~ 20kHz, state counter. Overflow 20Khz: 59 hours */

    /* Effectively Substates StateMachine Controlled */
    Motor_FeedbackMode_T FeedbackMode;      /* Active FeedbackMode, Control/Run SubState Flags */
    int32_t UserCmd;                        /* Feedback mode value */
    Motor_FaultFlags_T FaultFlags;          /* Fault SubState */
    Motor_Direction_T Direction;            /* Direction lock policy. same as VLimit when VLimit is one-sided */

    /*
        Position Sensor
    */
    const RotorSensor_T * p_ActiveSensor;   /* runtime selectable sensor. Pointer to entry in SENSOR_TABLE */
    RotorSensor_State_T SensorState;        /* Hold the sensor publish destination. Compile time mapped. Sensor State includes [Angle_T] */

    /*
        Active State binds ProcNextOf
    */
    /*
        Speed Feedback
    */
    Ramp_T SpeedRamp;                   /* { Target, Output, Limit, Coefficient } — full speed setpoint contract */
    PID_T PidSpeed;                     /* Input PidSpeed(RampCmd - Speed_Pu), Output => VPwm, Vq, Iq. */
    // PID_T PidPosition;

    volatile Phase_Input_T PhaseInput;
    // Phase_Data_T VOut; /* testing output buffer */

    /*
        FOC
    */
    Ramp_T TorqueRamp;                      /* { Target, Output, Limit, Coefficient } — full torque setpoint contract */
    FOC_T Foc;                              /* d-q vectors AND inner-loop PIDs (Foc.PidIq, Foc.PidId) */
    // PID_T PidIPhase; /* Align, or use getter */
    // Ramp_T VRamp;    /* Optional VRamp */

    /*
        Operating envelope. FOC layer owns voltage limits.
        Active Limit inputs. Unsigned user frame, PU. Ramp.Limits holds the materialized [Cw:Ccw] output.

        Held because Direction/FeedbackMode changes re-resolve without the upper layer,
            and Ramp.Limits cannot be read back — [0:0] on Direction NULL.
        Pushed by the upper layer. FRACT16_MAX => no cap, Config is the ceiling.
    */
    /*
        This layer exists in Motor as state data, or passes as parameter data object.
        It is the interface that separate what the caller can resolve without knowing Motor runtime state.
        caller handles restore on source clear (e.g., when a limit is removed, the caller must reapply the appropriate ILimit).
        e.g. System frame fan in.
        Resolve converts to Ramp limits. Caller select timing and priority.
    */
    /* Pu or Ratio. I pu is global. */
    struct Motor_ILimit { uint16_t Motoring; uint16_t Generating; uint16_t Forward; uint16_t Reverse; } ILimit;
    interval_t ISupplyLimits;   /* [Cw:Ccw] supply window at the operating point. Signed by power flow, independent of Direction. */

    /* Ratio or angle16 can be global */
    /* Pu for now */
    struct { uint16_t Forward; uint16_t Reverse; } SpeedLimit;     /* one sided [0:Lim] [Lim:0]  */

    /* OpenLoop Preset, StartUp. No boundary checking */
    Ramp_T OpenLoopSpeedRamp;       /* Preset Speed Ramp */
    Ramp_T OpenLoopIRamp;           /* Preset I Ramp */
    // Ramp_T OpenLoopTorqueRamp;   /* Preset V/I Ramp */
    Angle_T OpenLoopAngle;      /* Integrated through SensorState.UnitRef.SpeedPuRef */

    /*  */
    HeatMonitor_State_T HeatMonitorState;

    /*
        Storable Config
    */
    Motor_Config_T Config;

    uint8_t CalibrationBuffer[MOTOR_CALIBRATION_BUFFER_SIZE]; /* Opaque buffer for one-shot calibration procedures. */


    /* Jog */
    // uint32_t JogIndex;

    /*
        Six-Step
    */
#if defined(MOTOR_SIX_STEP_ENABLE)
    /* MotorSixStep_T */
    BEMF_T Bemf;
    Phase_Id_T NextPhase;
    Phase_Id_T CommutationPhase;
    uint32_t CommutationTimeRef;
    uint32_t IBus_Pu;
    uint16_t VPwm;     /* Six-Step Control Variable */
    uint16_t VBemfPeak_Adcu;
    uint16_t VBemfPeakTemp_Adcu;
    uint16_t IPhasePeak_Adcu;
    uint16_t IPhasePeakTemp_Adcu;
    uint32_t OpenLoopCommutationPeriod;
#endif

#if  defined(MOTOR_DEBUG_ENABLE) && !defined(NDEBUG)
    volatile uint32_t MicrosRef;
    volatile uint32_t DebugCounter;
    volatile uint32_t DebugBuffer[16];
#endif
}
Motor_Context_T;


/*!
    @brief [Motor] Compile-time const configuration instance.
    program, meta, unrelated to end user config.
    Full Context for Thread and StateMachine.
*/
typedef const struct Motor
{
    Motor_Context_T * P_MOTOR;
    const VBus_T * P_VBUS; /* Read-only. static instance. */
    Phase_VOut_T PHASE;
    Phase_ADC_T PHASE_ADC;
    // RotorSensor_T SENSOR; /* Compile time default */
    RotorSensor_Table_T SENSOR_TABLE; /* Runtime selection. Init macros in Motor_Sensor.h */
    StateMachine_T STATE_MACHINE;
    TimerT_T CONTROL_TIMER;     /* State Timer. Map to ControlTimerBase */
    TimerT_T SPEED_TIMER;       /* Outer Speed Loop Timer. Millis */
    const Motor_Config_T * P_NVM_CONFIG;
    /* may move to parallel array or Instance wrap */
    HeatMonitor_T HEAT_MONITOR;
    ADC_Conversion_T HEAT_MONITOR_CONVERSION;
    void * P_EXTENSION;
}
Motor_T;

// #define MOTOR_CONTROL_TIMER_INIT(p_MotorDev, MotorState) TIMER_T_ALLOC(

static inline Motor_Config_T * Motor_Config(Motor_T * p_motor)
{
#ifdef MOTOR_CONFIG_NVM_ONLY
    return p_motor->P_NVM_CONFIG;
#else
    return &p_motor->P_MOTOR->Config;
#endif
}

/******************************************************************************/
/*
    virtualized getters
*/
/******************************************************************************/
static inline Phase_VOut_T * Motor_PhaseVOut(Motor_T * p_motor) { return &p_motor->PHASE; }
/* handle single selection case */
static inline RotorSensor_T * Motor_RotorSensor(Motor_T * p_motor) { return p_motor->P_MOTOR->p_ActiveSensor; }
static inline const Angle_T * Motor_AngleSpeed(Motor_T * p_motor) { return &p_motor->P_MOTOR->SensorState.AngleSpeed; }
static inline Phase_VOutMode_T Motor_GetPhaseState(Motor_T * p_const) { return Phase_ReadVOut(&p_const->PHASE); }

/*
    Speed VBus Ref
    [SpeedRated] at VBusNominal. Speed_pu = VNominal_pu
*/
static inline uint16_t Motor_GetSpeedVNominalRef_Pu(Motor_T * p_motor) { return VBus_VNominal_Pu(p_motor->P_VBUS); } /* VBus handles sync V / VPu */
static inline uint16_t Motor_GetSpeedVNominalRef_Rpm(Motor_T * p_motor) { return Motor_Speed_RpmOfPu(&Motor_Config(p_motor)->Electrical, Motor_GetSpeedVNominalRef_Pu(p_motor)); }
// static inline uint16_t Motor_GetSpeedVNominalRef_Angle(Motor_T * p_motor)

/*
    Uniform interface for parameter variations.
*/
static inline uint16_t Motor_SpeedRated_Rpm(Motor_T * p_motor) { return Motor_GetSpeedVNominalRef_Rpm(p_motor); }
static inline uint16_t Motor_SpeedRated_Pu(Motor_T * p_motor) { return Motor_GetSpeedVNominalRef_Pu(p_motor); }

/* Optionally select a base other than controller V_MAX */
static inline angle_freq_t Motor_SpeedBase(Motor_T * p_motor) { return Motor_SpeedBase_AngleFreq(&Motor_Config(p_motor)->Electrical); }

/*
    Applied direction. Readers go through here, so the source can move to Foc.VLimit or speed.
*/
static inline Motor_Direction_T Motor_Direction(const Motor_Context_T * p_motor) { return (Motor_Direction_T)p_motor->Direction; }
/* VLimit form: the lock is the half-plane. Symmetric reads NULL, no lock */
// static inline Motor_Direction_T Motor_Direction(const Motor_Context_T * p_motor) { return (Motor_Direction_T)FOC_GetVLimitDirection(&p_motor->Foc); }

/* Run arming, some v_q allowed. Equals Direction != NULL while VLimit is only ever a half-plane */
// static inline bool Motor_IsArmed(const Motor_Context_T * p_motor) { return FOC_IsVLimitOpen(&p_motor->Foc); }

static inline interval_t Motor_GetVLimitsAntiPlugging(Motor_T * p_motor) { return interval_of(Motor_Direction(p_motor->P_MOTOR) * VBus_GetVPhaseRefSvpwm(p_motor->P_VBUS)); }
static inline interval_t Motor_GetVLimitsSymmetric(Motor_T * p_motor) { return interval_symmetric(0, VBus_GetVPhaseRefSvpwm(p_motor->P_VBUS)); }


/* Restart the state counter. A divided I loop [MOTOR_I_LOOP_DIVIDER] keeps the bits under the divider instead: the analog cycle's parity */
static inline void Motor_ResetControlTimer(Motor_Context_T * p_context) { p_context->ControlTimerBase = 0U; }


/******************************************************************************/
/*
    Resolve Limits - Materialize virtual fields for hot path access
*/
/*
    Trace:
    [Pushed, Config] => Motor_*Limit{Motoring,Generating,Forward,Reverse}() comparison
        => Motor_Get*Limits() direction resolve => Motor_Resolve*Limits() => *Ramp.Limits
        Ramp.Limits is enforced by saturation on every Ramp_ProcNext()
*/
/*
    Ramp -> Feedback State
    Ramp as the speed/torque setpoint contract. Hold entire commanded trajectory
    Resolve writes the canonical pair into the Ramp itself.
    Ramp.Target is user input
    Ramp holds Cached directional limits — single materialized layer for hot-path PID/Ramp clamps
*/
/******************************************************************************/

/*
    Inline local compose — function IS the spec for which local sources exist.
    The comparison. Unsigned user frame, direction independent.
        limit = min(Pushed, Config)
*/
// return math_min(HeatMonitor_GetDerate(&p_motor->HEAT_MONITOR), Motor_GetILimitStall(p_motor->P_MOTOR));
static inline ufract16_t Motor_ILimitMotoring(const Motor_Context_T * p_motor) { return math_min(p_motor->ILimit.Motoring, p_motor->Config.ILimitMotoring_Pu); }
static inline ufract16_t Motor_ILimitGenerating(const Motor_Context_T * p_motor) { return math_min(p_motor->ILimit.Generating, p_motor->Config.ILimitGenerating_Pu); }
static inline ufract16_t Motor_SpeedLimitForward(const Motor_Context_T * p_motor) { return math_min(p_motor->SpeedLimit.Forward, p_motor->Config.SpeedLimitForward_Pu); }
static inline ufract16_t Motor_SpeedLimitReverse(const Motor_Context_T * p_motor) { return math_min(p_motor->SpeedLimit.Reverse, p_motor->Config.SpeedLimitReverse_Pu); }

static inline interval_t Motor_ILimitInterval(const Motor_Context_T * p_motor) { return interval_of_sign((sign_t)Motor_Direction(p_motor), Motor_ILimitMotoring(p_motor), Motor_ILimitGenerating(p_motor)) ; }

/* Mot/Gen by the mechanical quadrant, for no direction lock. At standstill both sides draw, so both take the motoring limit */
static inline interval_t Motor_ILimitIntervalOfMotion(const Motor_Context_T * p_motor, sign_t motion)
{
    return (motion != SIGN_ZERO) ? interval_of_sign(motion, Motor_ILimitMotoring(p_motor), Motor_ILimitGenerating(p_motor)) : interval_symmetric(0, Motor_ILimitMotoring(p_motor));
}


/*
    Direction resolve. I: Motoring aligns with Direction, NULL collapses to [0:0], within the supply window. Speed: Forward aligns with Config.DirectionForward.
*/
static inline interval_t _Motor_ResolveILimits(const Motor_Context_T * p_motor) { return interval_intersect(Motor_ILimitInterval(p_motor), p_motor->ISupplyLimits); }


static inline interval_t _Motor_ResolveSpeedLimits(const Motor_Context_T * p_motor) { return interval_of_sign((sign_t)p_motor->Config.DirectionForward, Motor_SpeedLimitForward(p_motor), Motor_SpeedLimitReverse(p_motor)); }

/* interval helper  */
static inline void _Motor_ApplyILimits(Motor_Context_T * p_motor, interval_t iLimits)
{
    Ramp_SetLimits(&p_motor->TorqueRamp, iLimits.low, iLimits.high);
    PID_SetOutputLimits(&p_motor->PidSpeed, iLimits.low, iLimits.high);
}

static inline void _Motor_ApplySpeedLimits(Motor_Context_T * p_motor, interval_t sLimits)
{
    Ramp_SetLimits(&p_motor->SpeedRamp, sLimits.low, sLimits.high);
}


static inline void Motor_CaptureILimits(Motor_Context_T * p_motor, uint16_t motoring_pu, uint16_t generating_pu) { p_motor->ILimit.Motoring = motoring_pu; p_motor->ILimit.Generating = generating_pu; }



/******************************************************************************/
/*
    Resolved Ramp Limits
*/
/******************************************************************************/
static inline fract16_t Motor_ILimitCcw(const Motor_Context_T * p_motor) { return Ramp_GetLimitUpper(&p_motor->TorqueRamp); }
static inline fract16_t Motor_ILimitCw(const Motor_Context_T * p_motor) { return Ramp_GetLimitLower(&p_motor->TorqueRamp); }
static inline fract16_t Motor_SpeedLimitCcw(const Motor_Context_T * p_motor) { return Ramp_GetLimitUpper(&p_motor->SpeedRamp); }
static inline fract16_t Motor_SpeedLimitCw(const Motor_Context_T * p_motor) { return Ramp_GetLimitLower(&p_motor->SpeedRamp); }

/*
    Applied pair — the materialized [Cw:Ccw] as read back from the Ramp.
    interval_aligned/interval_opposed invert the direction resolve back to unsigned magnitudes:
        I:      aligned with Direction(Speed) => Motoring,   opposed => Generating
        Speed:  aligned with DirectionForward => Forward,    opposed => Reverse
*/
static inline interval_t Motor_RampILimits(const Motor_Context_T * p_motor) { return (interval_t) { .low = Motor_ILimitCw(p_motor), .high = Motor_ILimitCcw(p_motor) }; }
static inline interval_t Motor_RampSpeedLimits(const Motor_Context_T * p_motor) { return (interval_t) { .low = Motor_SpeedLimitCw(p_motor), .high = Motor_SpeedLimitCcw(p_motor) }; }



/******************************************************************************/
/*
    Outer Control Feedback State
*/
/******************************************************************************/
/* Result of Capture */
/* Feedback Speed interface getter */
/* move to Motor_T in case of compile time single sensor defined. alternatively, sensor state is always mapped into Motor_Context_T */
static inline accum32_t Motor_GetSpeedFeedback(const Motor_Context_T * p_motor) { return RotorSensor_GetSpeed_Pu(p_motor->p_ActiveSensor); }
/* State transition checks */
static inline bool Motor_IsSpeedZero(const Motor_Context_T * p_motor) { return (Motor_GetSpeedFeedback(p_motor) == 0); }


/*!
    V [Phase] approximation via Speed
    ψ_pu ~ .5
*/
static_assert(MOTOR_SPEED_BASE_V_PU == FRACT16_SCALE / 2, "VSpeed = Speed / 2, Speed = 2 * VPhase [Motor_SpeedOfVPhase_Pu], SpeedRated = VNominal");
// static_assert(MOTOR_SPEED_BASE_V_PU == FRACT16_SCALE , "VSpeed = Speed ,  SpeedRated = VNominal/√3");
static inline int32_t _Motor_GetVSpeed_Pu(Motor_T * p_motor) { return Motor_GetSpeedFeedback(p_motor->P_MOTOR) / 2; }
static inline int32_t Motor_GetVSpeed_Pu(Motor_T * p_motor) { return fract16_mul(_Motor_GetVSpeed_Pu(p_motor), p_motor->P_MOTOR->Config.VSpeedAdjustment); }

/*
    Freewheel limit: the rectification onset, where the line-to-line back-EMF reaches the bus, 2 · V_ref/√3 in speed pu, under [MOTOR_FREEWHEEL_V_MARGIN].
    V_ref is the live bus, capped at the overvoltage fault threshold: a float that charges a disconnected bus raises the bus with the speed,
    and the cap stops the limit following it past the level the system faults at.
    alternatively:
        the live bus alone (the prior form): with the bus disconnected the test sits on its edge while the bus rises
        min(live, VNominal): V0 also above nominal on a charged pack, where a float is safe
        min(live, Phase_VRated_Pu): the board rating as the cap [ShortCircuitFwBound]
        a fixed reference alone: floats into a lower live bus, uncontrolled charging
        Motor_SpeedRated_Pu (the rated form): floats past the onset whenever VBus < 0.866 VNominal
    The configured ψ, not the actual: VSpeedAdjustment is not applied. It scales the back-EMF only down (<= 1, the resume match), which would raise the limit.
    No hysteresis: every reader escalates one way, float to V0 [Motor_ProcFreewheelLimit], so the output cannot chatter at the limit.
*/
static inline ufract16_t _Motor_VFreewheelRef(Motor_T * p_motor) { return math_min(VBus_Pu(p_motor->P_VBUS), VBus_VFaultHigh_Pu(p_motor->P_VBUS)); }
static inline uint16_t Motor_GetSpeedFreewheelLimit_Pu(Motor_T * p_motor) { return Motor_SpeedOfVPhase_Pu(fract16_mul(fract16_mul(_Motor_VFreewheelRef(p_motor), FRACT16_1_DIV_SQRT3), MOTOR_FREEWHEEL_V_MARGIN)); }
/* Out of line [Motor.c]: read at a dozen transition sites, inlined it cost 0.6 KB on KE06 */
extern bool Motor_IsSpeedFreewheelLimitRange(Motor_T * p_motor);

/* The passive output: float within the freewheel limit, V0 above it - there the back-emf exceeds the bus, and a floated bridge rectifies it into the bus */
static inline void Motor_ActivatePassiveOutput(Motor_T * p_motor) { if (Motor_IsSpeedFreewheelLimitRange(p_motor) == true) { Phase_Deactivate(&p_motor->PHASE); } else { Phase_ActivateV0(&p_motor->PHASE); } }

/* Escalate only: a float pushed past the freewheel limit takes V0, which holds until the state's input or exit. Each control cycle of a hold state [Fault_Proc, Passive_Proc] */
static inline void Motor_ProcFreewheelLimit(Motor_T * p_motor) { if ((Motor_IsSpeedFreewheelLimitRange(p_motor) == false) && (Phase_IsFloat(&p_motor->PHASE) == true)) { Phase_ActivateV0(&p_motor->PHASE); } }

/*
    The no-FW reach: the speed at the current loop's circle [_FOC_VCircle], 2 · FOC_V_CIRCLE_PER_V_BUS · VBus, at no load.
    The speed ceiling without field weakening [Motor_SpeedLimitCeiling_Pu]. Current through R and L meets the circle lower.
*/
static inline uint16_t Motor_SpeedVCircleOf_Pu(ufract16_t vBus) { return Motor_SpeedOfVPhase_Pu(_FOC_VCircle(vBus)); }
/* At the live bus */
static inline uint16_t Motor_SpeedVLimit_Pu(Motor_T * p_motor) { return Motor_SpeedVCircleOf_Pu(VBus_Pu(p_motor->P_VBUS)); }
static inline bool Motor_IsSpeedVLimited(Motor_T * p_motor) { return (math_abs(Motor_GetSpeedFeedback(p_motor->P_MOTOR)) >= Motor_SpeedVLimit_Pu(p_motor)); }


/******************************************************************************/
/*
    Speed Feedback Loop
    Ramp input ~100Hz,
    SpeedFeedback update 1000Hz - SpeedRamp, SpeedPid
    Cascade: SpeedPID output drives TorqueRamp target.
*/
/******************************************************************************/
/*
    Map an alternative input, while User/Drive still controls RampTarget
    alternatively StateMachine guards Ramp_SetTarget(&p_motor->SpeedRamp, speedReq)
*/
/*
    Speed loop hold at the Iq loop's voltage bound, Decision 0014: on the side the Iq PI is pinned, the request stops at the Iq it delivers.
    Call ahead of [Motor_ProcSpeedControlOf], after the persistent band is resolved: the capture lapses on the next resolve.
    Only where the speed PI feeds the current loop. Run in a voltage mode does not run PidIq, so its Output is stale.
*/
static inline void Motor_CaptureSpeedHold(Motor_Context_T * p_motor)
{
    PID_CaptureOutputHold(&p_motor->PidSpeed, PID_SaturationSign(&p_motor->Foc.PidIq), FOC_Iq(&p_motor->Foc));
}

static inline fract16_t Motor_ProcSpeedControlOf(Motor_Context_T * p_motor, int16_t speedReq)
{
    // PID_CaptureOutputLimits(&p_motor->PidSpeed, Ramp_GetLimitLower(&p_motor->SpeedRamp), Ramp_GetLimitUpper(&p_motor->SpeedRamp));
    return PID_ProcPI(&p_motor->PidSpeed, Motor_GetSpeedFeedback(p_motor), Ramp_ProcNextOf(&p_motor->SpeedRamp, speedReq));
}

/*
    Pid State on FeedbackMode/Resume
*/
static inline void Motor_MatchSpeedTorqueState(Motor_Context_T * p_motor, int16_t torqueState)
{
    Ramp_SetOutputState(&p_motor->SpeedRamp, Motor_GetSpeedFeedback(p_motor));
    PID_SetOutputState(&p_motor->PidSpeed, torqueState);
}


/******************************************************************************/
/*
    Direction - User/Unsigned Config

    [p_motor->Config.DirectionForward * Motor_Direction]
    Physical rotor rotation — CW or CCW as viewed from shaft end
    User/application direction — "Forward"/"Reverse" is application-defined (a vehicle, a pump, a spindle)

    [Motor_Direction]
    Electrical commutation direction — determines torque sign
    Feedback sign conventions — speed, current, voltage must be consistently signed
*/
/******************************************************************************/
/* Rotating along the applied Direction. False at standstill or counter-rotation */
static inline bool Motor_IsSpeedAligned(Motor_T * p_motor) { return ((Motor_GetSpeedFeedback(p_motor->P_MOTOR) * Motor_Direction(p_motor->P_MOTOR)) > 0); }

/*
    One direction clamp
    Ccw: [0:value]
    Cw: [value:0]
*/
static inline int32_t _Motor_MotoringOnly(const Motor_Context_T * p_motor, int32_t value) { return (Motor_Direction(p_motor) == (Motor_Direction_T)math_sign(value)) * value; }
static inline int32_t _Motor_GeneratingOnly(const Motor_Context_T * p_motor, int32_t value) { return (Motor_Direction(p_motor) != (Motor_Direction_T)math_sign(value)) * value; }

/* Torque against the motion only, by the mechanical quadrant. Nothing at standstill */
static inline int32_t _Motor_BrakingOnly(sign_t motion, int32_t value) { return (math_sign(value) == -motion) * value; }

/* UserCmd as a q-current request. Its units follow FeedbackMode, so only current (torque) mode holds one */
static inline int32_t Motor_GetUserICmd(const Motor_Context_T * p_motor) { return (p_motor->FeedbackMode.Value == MOTOR_FEEDBACK_MODE_CURRENT.Value) ? p_motor->UserCmd : 0; }

static inline Motor_Direction_T Motor_GetDirectionForward(const Motor_Context_T * p_motor) { return p_motor->Config.DirectionForward; }
static inline Motor_Direction_T Motor_GetDirectionReverse(const Motor_Context_T * p_motor) { return (p_motor->Config.DirectionForward * -1); }
/* User reference Motoring. Interpret as CCW/CW or Positive */
/* Motoring Ccw / Forward */
static inline Motor_Direction_T Motor_GetUserDirection(const Motor_Context_T * p_motor) { return p_motor->Config.DirectionForward * Motor_Direction(p_motor); }
/* IsMotoringForward */
static inline bool Motor_IsDirectionForward(const Motor_Context_T * p_motor) { return (Motor_GetUserDirection(p_motor) == 1); } /* DirectionForward == Direction, excluding null case */
static inline bool Motor_IsDirectionReverse(const Motor_Context_T * p_motor) { return (Motor_GetUserDirection(p_motor) == -1); }
static inline bool Motor_IsDirectionStopped(const Motor_Context_T * p_motor) { return (Motor_Direction(p_motor) == MOTOR_DIRECTION_NULL); }



/******************************************************************************/
/*
    runtime accessor
    decouple config implementation
    config applies policy on set
*/
/******************************************************************************/
static inline uint16_t _Motor_GetIAlign(const Motor_Context_T * p_motor) { return p_motor->Config.IAlign_Pu; }
static inline uint16_t _Motor_GetVAlign(const Motor_Context_T * p_motor) { return p_motor->Config.VAlign_Pu; }

/* d-axis align within [0:IAlign], independent of Direction and the pushed limits. Unused: the align clamps its own request, the driving states take the slot on entry */
static inline void Motor_ResolveAlignILimits(Motor_Context_T * p_motor) { Ramp_SetLimits(&p_motor->TorqueRamp, 0, _Motor_GetIAlign(p_motor)); }


/******************************************************************************/
/*!
    Extern — public Motor_T outer-handle API.
    Layer 3: composes via p_motor->P_MOTOR to reach component structs.
*/
/******************************************************************************/
// extern void Motor_InitFrom(Motor_T * p_dev, const Motor_Config_T * p_config);
extern void Motor_Init(Motor_T * p_dev);
extern void Motor_Reset(Motor_Context_T * p_motor);
extern void Motor_Reinit(Motor_T * p_motor);
extern void Motor_InitUnits(Motor_Context_T * p_motor);
extern bool Motor_IsConfigValid(Motor_T * p_motor);
extern void Motor_ValidateConfig(Motor_T * p_motor);
extern void Motor_FOC_InitParams(Motor_Context_T * p_motor);

extern void Motor_SetFeedbackMode(Motor_T * p_motor, Motor_FeedbackMode_T mode);
extern void Motor_SetDirection(Motor_T * p_motor, Motor_Direction_T direction);

extern void Motor_ResetSpeedPid(Motor_Context_T * p_motor);
extern void Motor_ResetIPid(Motor_Context_T * p_motor);
extern void _Motor_ResetTuning(Motor_T * p_motor);
/* Maintain consistency between runtime and Nvm */
extern void _Motor_Tuning_SetSpeedKp(Motor_Context_T * p_state, uint32_t value);
extern void _Motor_Tuning_SetSpeedKi(Motor_Context_T * p_state, uint32_t value);
extern void _Motor_Tuning_SetIKp(Motor_Context_T * p_state, uint32_t value);
extern void _Motor_Tuning_SetIKi(Motor_Context_T * p_state, uint32_t value);

/*
    Active Limits — push interface. Unsigned PU in, direction-resolved Ramp limits out.
*/
extern void Motor_ResolveILimits(Motor_Context_T * p_motor);
extern void Motor_ResolveVLimits(Motor_T * p_motor);
extern void Motor_ResolveSpeedLimits(Motor_Context_T * p_motor);

/* TorqueRamp and SpeedPid output units follow FeedbackMode. Run resolves on entry and on its speed tick; Intervention runs the current loop in every mode, [Motor_ResolveILimits] */
extern void Motor_ResolveFeedbackLimits(Motor_T * p_motor);

extern void Motor_SetILimits(Motor_Context_T * p_motor, uint16_t motoring_pu, uint16_t generating_pu);
extern void Motor_SetILimitMotoring(Motor_Context_T * p_motor, uint16_t motoring_pu);
extern void Motor_SetILimitGenerating(Motor_Context_T * p_motor, uint16_t generating_pu);
// extern void Motor_SetILimit(Motor_Context_T * p_motor, uint16_t i_pu);
extern void Motor_ResetILimit(Motor_Context_T * p_motor);

extern void Motor_SetSpeedLimits(Motor_Context_T * p_motor, uint16_t forward_pu, uint16_t reverse_pu);
extern void Motor_SetSpeedLimitForward(Motor_Context_T * p_motor, uint16_t forward_pu);
extern void Motor_SetSpeedLimitReverse(Motor_Context_T * p_motor, uint16_t reverse_pu);
extern void Motor_SetSpeedLimit(Motor_Context_T * p_motor, uint16_t speed_pu);
extern void Motor_ResetSpeedLimit(Motor_Context_T * p_motor);

/* Derate interface. Ratio of Config */
extern void Motor_SetILimitDerates(Motor_Context_T * p_motor, ufract16_t motoring, ufract16_t generating);
extern void Motor_SetSpeedLimitDerate(Motor_Context_T * p_motor, ufract16_t ratio);

/*
    Parts - with dependency on Motor_T forward declared
    This way sub modules contain handling details
*/
// #include "Motor_Var.h"
// #include "ADC/Motor_ADC.h"
// #include "Sensor/Motor_Sensor.h"
// #include "Motor_Config.h"
