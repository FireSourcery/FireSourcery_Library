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
    @file   Motor_User.h
    @author FireSourcery
    @brief  User Interface. Outer logic function.
            Input/Output/Cmd functions, includes error checking.
*/
/******************************************************************************/
#include "Motor_StateMachine.h"
#include "StateMachine/Motor_Calibration.h"
#include "StateMachine/Motor_OpenLoop.h"

#include "Motor_FOC.h"

#include <stdint.h>
#include <stdbool.h>


/******************************************************************************/
/*!
    Inline Getters/Setters
*/
/******************************************************************************/
/*! @return [-32767/2:32767/2] <=> [-1:1) */
static inline accum32_t Motor_User_GetSpeed_Pu(const Motor_Context_T * p_motor) { return Motor_GetSpeedFeedback(p_motor) * p_motor->Config.DirectionForward; }
// /*! @return [0:65535] <=> [0:4) */
// static inline ufract16_t Motor_GetSpeed_UFract16(const Motor_Context_T * p_motor) { return math_abs(Motor_GetSpeedFeedback(p_motor)); }

static inline angle16_t Motor_User_GetElectricalSpeed_AngleDt(const Motor_Context_T * p_motor) { return RotorSensor_GetElectricalDelta(p_motor->p_ActiveSensor) * p_motor->Config.DirectionForward; }
// static inline angle16_t Motor_User_GetMechanicalSpeed_AngleDt(const Motor_Context_T * p_motor) { return RotorSensor_GetMechanicalDelta(p_motor->p_ActiveSensor) * p_motor->Config.DirectionForward; }


static inline fract16_t Motor_User_GetVSpeed_Pu(Motor_T * p_motor) { return Motor_GetVSpeed_Pu(p_motor) * p_motor->P_MOTOR->Config.DirectionForward; }

/*
    Conversion functions only on user call. No periodic proc.
    Partial conversion local side. Alternatively app side handle
*/
/* FOC_ calls migrate wrap with commutation as needed */
/*!
    @return IPhase Zero to Peak.
*/
static inline ufract16_t Motor_GetIPhaseMagnitude_Pu(const Motor_Context_T * p_motor) { return FOC_GetIMagnitude(&p_motor->Foc); }
/* iPhase motoring as positive. generating as negative. */
static inline fract16_t Motor_GetIPhase_Pu(const Motor_Context_T * p_motor) { return Motor_GetIPhaseMagnitude_Pu(p_motor) * Motor_Direction(p_motor); ; }

/*
    Sampled BEMF during freewheel or VOut during active control
*/
static inline ufract16_t Motor_GetVPhaseMagnitude_Pu(const Motor_Context_T * p_motor) { return FOC_GetVMagnitude(&p_motor->Foc); }
static inline fract16_t Motor_GetVPhase_Pu(const Motor_Context_T * p_motor) { return Motor_GetVPhaseMagnitude_Pu(p_motor) * Motor_Direction(p_motor); ; }

/*
    Ideal electrical power physical VA
*/
/* [1:1.5] */
static inline ufract16_t Motor_GetElectricalPower_Pu(const Motor_Context_T * p_motor) { return FOC_GetActivePower(&p_motor->Foc); }
static inline ufract16_t Motor_GetIBus_Pu(Motor_T * p_motor) { return VBus_FOC_IBusOf(p_motor->P_VBUS, _FOC_GetActivePower(&p_motor->P_MOTOR->Foc)); }

static inline fract16_t _Motor_GetElectricalPower_Pu(const Motor_Context_T * p_motor) { return _FOC_GetActivePower(&p_motor->Foc); }
static inline fract16_t _Motor_GetIBus_Pu(Motor_T * p_motor) { return _VBus_FOC_IBusOf(p_motor->P_VBUS, _FOC_GetActivePower(&p_motor->P_MOTOR->Foc)); }

/*  */
static inline uint16_t Motor_GetHeat_Adcu(const Motor_Context_T * p_motor) { return Monitor_GetValue(&p_motor->HeatMonitorState); }

// #ifdef MOTOR_UNIT_CONVERSION_LOCAL
static inline int16_t Motor_GetSpeed_Rpm(const Motor_Context_T * p_motor)             { return  fract16_mul(Motor_User_GetSpeed_Pu(p_motor), Motor_SpeedBase_Rpm(&p_motor->Config.Electrical)); }
static inline int16_t Motor_GetIPhase_Amps(const Motor_Context_T * p_motor)           { return  Motor_Board_I_AmpsOfPu(Motor_GetIPhase_Pu(p_motor) ); }
static inline int16_t Motor_GetVPhase_Volts(const Motor_Context_T * p_motor)          { return  Motor_Board_V_VoltsOfPu(Motor_GetVPhase_Pu(p_motor)); }
// static inline int32_t Motor_GetElectricalPower_VA(const Motor_Context_T * p_motor)    { return  (Motor_GetElectricalPower_Pu(p_motor)); }
// static inline thermal_t Motor_GetHeat_DegC(const Motor_Context_T * p_motor)           { return  (&p_motor->Thermistor, p_motor->AnalogResults.Heat_Adcu); }
// #endif

/******************************************************************************/
/*!
    Control State
*/
/******************************************************************************/
/*
    Caller maintain feedback state to determine units
*/
static inline int16_t _Motor_GetIVSetpoint(const Motor_Context_T * p_motor) { return Ramp_GetOutput(&p_motor->TorqueRamp) * Motor_Direction(p_motor); }
static inline int16_t _Motor_GetSpeedMotoringSetpoint(const Motor_Context_T * p_motor) { return Ramp_GetOutput(&p_motor->SpeedRamp) * Motor_Direction(p_motor); }

static inline int16_t _Motor_GetTorqueSetpoint(const Motor_Context_T * p_motor) { return Ramp_GetOutput(&p_motor->TorqueRamp) * p_motor->Config.DirectionForward; }
static inline int16_t _Motor_GetSpeedSetpoint(const Motor_Context_T * p_motor) { return Ramp_GetOutput(&p_motor->SpeedRamp) * p_motor->Config.DirectionForward; }

/* 0 for view */
static inline fract16_t Motor_GetVSetpoint(const Motor_Context_T * p_motor) { return (p_motor->FeedbackMode.Current == 0U) ? _Motor_GetTorqueSetpoint(p_motor) : 0; }
static inline fract16_t Motor_GetISetpoint(const Motor_Context_T * p_motor) { return (p_motor->FeedbackMode.Current == 1U) ? _Motor_GetTorqueSetpoint(p_motor) : 0; }
static inline fract16_t Motor_GetSpeedSetpoint(const Motor_Context_T * p_motor) { return (p_motor->FeedbackMode.Speed == 1U) ? _Motor_GetSpeedSetpoint(p_motor) : 0; }
// static inline bool Motor_IsSpeedRampEnabled(const Motor_Context_T * p_motor) { return !_Ramp_IsDisabled(&p_motor->SpeedRamp); }

/* Unsigned magnitudes of the resolved envelope. The Ramp holds it only while a state runs the current loop. */
static inline ufract16_t Motor_User_ILimitMotoring(const Motor_Context_T * p_motor) { return interval_aligned(_Motor_ResolveILimits(p_motor), (sign_t)Motor_Direction(p_motor)); }
static inline ufract16_t Motor_User_ILimitGenerating(const Motor_Context_T * p_motor) { return interval_opposed(_Motor_ResolveILimits(p_motor), (sign_t)Motor_Direction(p_motor)); }
static inline ufract16_t Motor_User_SpeedLimit(const Motor_Context_T * p_motor) { return interval_aligned(_Motor_ResolveSpeedLimits(p_motor), (sign_t)p_motor->Config.DirectionForward); }
static inline ufract16_t Motor_User_SpeedLimitReverse(const Motor_Context_T * p_motor) { return interval_opposed(_Motor_ResolveSpeedLimits(p_motor), (sign_t)p_motor->Config.DirectionForward); }

/*

*/
// static inline bool Motor_IsILimitSaturate(const Motor_Context_T * p_motor)
// {
//     return (Motor_User_ILimitMotoring(p_motor) != p_motor->Config.ILimitMotoring_Pu) || (Motor_User_ILimitGenerating(p_motor) != p_motor->Config.ILimitGenerating_Pu);
// }
// static inline bool Motor_IsSpeedLimitSaturate(const Motor_Context_T * p_motor)
// {
//     return (Motor_SpeedLimitForward(p_motor) != p_motor->Config.SpeedLimitForward_Pu) || (Motor_SpeedLimitReverse(p_motor) != p_motor->Config.SpeedLimitReverse_Pu);
// }


/******************************************************************************/
/*!
    Data Interfaces
*/
/******************************************************************************/
/* Move to SyncControl extension */
/* Buffered Sync Input for statemachine */
// typedef struct Motor_InputData
// {
//     uint8_t MotorId;
//     int16_t CmdValue;   /* [-32768:32767] */
//     Motor_Direction_T Direction;
//     Motor_FeedbackMode_T FeedbackMode;
//     Phase_VOutMode_T PhaseOutput;
//     /* optionally */
//     uint16_t SpeedLimit;
//     uint16_t ILimit;
//     // uint16_t RampOnOff;
//     // stateCmd for on edge
// }
// Motor_Input_T;

static inline Motor_QuadrantId_T Motor_FOC_GetQuadrant(const Motor_Context_T * p_motor)
{
    return Motor_QuadrantId(Motor_GetSpeedFeedback(p_motor), FOC_Iq(&p_motor->Foc), FOC_Vq(&p_motor->Foc));
}

// static inline Motor_UnitBasis_T Motor_CalibUnitBasis(Motor_T * p_motor)
// {
//     return (Motor_UnitBasis_T) { .V = Motor_Board_VMaxVolts(), .I = Motor_Board_IMaxAmps(), .F = Motor_SpeedBase_AngleFreq(&Motor_Config(p_motor)->Electrical) };
// }

static inline Motor_UnitBasis_T Motor_RatedUnitBasis(Motor_T * p_motor)
{
    uint16_t vNominal = VBus_VSupplyNominal_V(&p_motor->P_VBUS->Config);
    return (Motor_UnitBasis_T) { .V = vNominal, .I = Motor_Board_IRatedPeak_Amps(), .F = Motor_Speed_AngleFreqOfVBus(&Motor_Config(p_motor)->Electrical, vNominal) };
}



/******************************************************************************/
/*!
    Extern
*/
/******************************************************************************/
extern void Motor_ActivateControl(Motor_T * p_const);
extern void Motor_ReleaseVZ(Motor_T * p_const);
extern void Motor_ReleaseV0(Motor_T * p_const);
extern void Motor_ApplyControlState(Motor_T * p_const, Phase_VOutMode_T state);

extern void Motor_Disable(Motor_T * p_const);
extern void Motor_Enable(Motor_T * p_motor);

extern void Motor_ApplyFeedbackMode(Motor_T * p_const, Motor_FeedbackMode_T mode);

extern void Motor_ApplyVirtualDirection(Motor_T * p_const, Motor_Direction_T direction);
extern void Motor_ApplyUserDirection(Motor_T * p_motor, Motor_Direction_T sign);
extern void Motor_ApplyDirectionForward(Motor_T * p_const);
extern void Motor_ApplyDirectionReverse(Motor_T * p_const);

extern void Motor_ForceDisableControl(Motor_T * p_const);

extern void Motor_StartVoltageMode(Motor_T * p_const);
extern void Motor_StartIMode(Motor_T * p_const);
extern void Motor_StartTorqueMode(Motor_T * p_const);
extern void Motor_StartSpeedMode(Motor_T * p_const);

/*
    Ramp Values
*/
extern void Motor_SetVoltageCmd(Motor_Context_T * p_motor, int16_t v_pu);
extern void Motor_SetVoltageCmd_Norm(Motor_T * p_motor, int16_t scalar);
extern void Motor_SetVSpeedScalarCmd(Motor_Context_T * p_motor, int16_t scalar);
extern void Motor_SetRegenCmd(Motor_Context_T * p_motor, int16_t scalar);

extern void Motor_SetICmd(Motor_Context_T * p_motor, int16_t i_pu);
extern void Motor_SetICmd_Norm(Motor_Context_T * p_motor, int16_t scalar);
extern void Motor_SetITest(Motor_Context_T * p_motor, int16_t scalar);

extern void Motor_ApplyTorqueZero(Motor_T * p_motor);
extern void Motor_ApplySpeedZero(Motor_T * p_motor);
extern void Motor_ApplySafeStop(Motor_T * p_motor);


extern void Motor_SetTorqueCmd(Motor_Context_T * p_motor, int16_t torque);
extern void Motor_SetTorqueCmd_Norm(Motor_Context_T * p_motor, int16_t scalar);

extern void Motor_SetSpeedMotoringCmd(Motor_Context_T * p_motor, int16_t speed_pu);
extern void Motor_SetSpeedMotoringCmd_Norm(Motor_Context_T * p_motor, int16_t scalar);
extern void Motor_SetSpeedCmd(Motor_Context_T * p_motor, int16_t speed_pu);
extern void Motor_SetSpeedCmd_Norm(Motor_Context_T * p_motor, int16_t scalar);
extern void Motor_SetPositionCmd(Motor_Context_T * p_motor, uint16_t angle);

extern void Motor_SetActiveCmd_Norm(Motor_T * p_motor, int16_t userCmd);

// extern void Motor_ProcSyncInput(Motor_T * p_motor, Motor_Input_T * p_input);

/*
    Request. Stored raw; Motor applies the frame key and the envelope each tick.
    The raw value is what makes "limit active" observable. A request clamped when stored can't report the clamp.
*/
// typedef enum Motor_UserCmdFrame
// {
//     MOTOR_CMD_FRAME_FORWARD,    /* signed by Config.DirectionForward: [Motor_SetTorqueCmd], [Motor_SetSpeedCmd] */
//     MOTOR_CMD_FRAME_MOTORING,   /* signed by Direction: [Motor_SetICmd], [Motor_SetSpeedMotoringCmd] */
// }
// Motor_UserCmdFrame_T;

// typedef struct Motor_UserCmd
// {
//     Motor_FeedbackMode_T Mode;  /* the quantity: V, I, or speed */
//     Motor_UserCmdFrame_T Frame;
//     int16_t Value;
// }
// Motor_UserCmd_T;

/* [Cw:Ccw] */
// static inline int32_t Motor_Cmd_Signed(Motor_UserCmd_T cmd, sign_t forward, sign_t motoring) { return ((cmd.Frame == MOTOR_CMD_FRAME_FORWARD) ? forward : motoring) * cmd.Value; }

// static inline Motor_Cmd_T Motor_Cmd_Motoring(int16_t Value) { return (Motor_Cmd_T){ .Frame = MOTOR_CMD_FRAME_MOTORING, .Value = Value, .Mode = MOTOR_FEEDBACK_MODE_CURRENT }; }
// static inline Motor_Cmd_T Motor_Cmd_Torque(int16_t Value) { return (Motor_Cmd_T){ .Frame = MOTOR_CMD_FRAME_FORWARD, .Value = Value, .Mode = MOTOR_FEEDBACK_MODE_CURRENT }; }
// static inline Motor_Cmd_T Motor_Cmd_Speed(int16_t Value) { return (Motor_Cmd_T){ .Frame = MOTOR_CMD_FRAME_FORWARD, .Value = Value, .Mode = MOTOR_FEEDBACK_MODE_SPEED_CURRENT }; }