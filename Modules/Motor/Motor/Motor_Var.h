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
    @file   Motor_Var.h
    @author FireSourcery
    @brief  Var - Field-like Property Interface Getter/Setter via Id Key
*/
/******************************************************************************/
#include "Motor.h"
#include <assert.h>

/******************************************************************************/
/*!

*/
/******************************************************************************/
/*
    [Var_UserOut] Motor_User.h Implementation
    Polling Read-Only
    Speed/IPhase/VPhase/Power -> UFract16, may over saturate
*/
typedef enum Motor_Var_UserOut
{
    MOTOR_VAR_SPEED,    /* User Direction */
    MOTOR_VAR_I_PHASE,
    MOTOR_VAR_V_PHASE,
    MOTOR_VAR_STATE,
    MOTOR_VAR_SUB_STATE,
    MOTOR_VAR_FAULT_FLAGS,
    MOTOR_VAR_STATUS_FLAGS,
    MOTOR_VAR_HEAT, /* included in HEAT_MONITOR_OUT */
    /*   */
    MOTOR_VAR_SPEED_REQ,  /* Ramp Out with User Sign */
    MOTOR_VAR_TORQUE_I_REQ, /*   */
    MOTOR_VAR_TORQUE_V_REQ, /*   */
    /* Derived Local */
    MOTOR_VAR_V_SPEED_EFFECTIVE,
    MOTOR_VAR_POWER,
    MOTOR_VAR_I_BUS,
}
Motor_Var_UserOut_T;


/*
    [Var_UserControl] Motor_User.h Implementation
    Polling IO Access
    in/out may differ
    May be paired getter/setter or a single variable
    Read effective value, write interface value
    polymorphic handling depending on state
*/
typedef enum Motor_Var_UserControl
{
    /* StateMachine Input with readable state */
    MOTOR_VAR_USER_DIRECTION,           // Calibrated direction. 1:Ccw, -1:Cw, 0:Stop
    MOTOR_VAR_USER_FEEDBACK_MODE,
    MOTOR_VAR_USER_PHASE_OUTPUT,        // Phase Output State: Float/Hold/VPwm. Direction must be set

    /* Limits do not invoke state machine. */
    MOTOR_VAR_USER_SPEED_LIMIT,
    MOTOR_VAR_USER_I_LIMIT_MOTORING,
    MOTOR_VAR_USER_I_LIMIT_GENERATING,
    // MOTOR_VAR_RAMP_ON_OFF,           // 1:Enable, 0:Disable
}
Motor_Var_UserControl_T;

/*
    [UserSetpoint]
    Polling, write only
    Value [-32768:32767]
    with User Direction
*/
typedef enum Motor_Var_UserSetpoint
{
    MOTOR_VAR_USER_SETPOINT_SCALAR,       // RampIn, I/Speed by default. Active/Generic mode select using active feedback mode, as scalar of full scale of active feedback mode. User Direction applies.
    MOTOR_VAR_USER_SETPOINT_SPEED,        // UserCmd as Speed
    MOTOR_VAR_USER_SETPOINT_TORQUE,
    MOTOR_VAR_USER_SETPOINT_CURRENT,
    MOTOR_VAR_USER_SETPOINT_VOLTAGE,
    MOTOR_VAR_USER_SETPOINT_ANGLE,
}
Motor_Var_UserSetpoint_T;

/*!
    [Var_StateCmd]
    Non polling, Write-Only, Get returns 0
*/
typedef enum Motor_Var_StateCmd
{
    MOTOR_VAR_CLEAR_FAULT,
    MOTOR_VAR_FORCE_DISABLE_CONTROL,    // No value arg. Force Disable control Non StateMachine checked, also handled via Call/Packet
    MOTOR_VAR_USER_ENABLE,
    MOTOR_VAR_USER_DISABLE,
    MOTOR_VAR_USER_TORQUE_ZERO,
    MOTOR_VAR_USER_SPEED_ZERO,
    // alternatively, main enter/exit only
    // MOTOR_VAR_CMD_EXIT_FAULT,
    // MOTOR_VAR_CMD_ENTER_CALIBRATION,
    // MOTOR_VAR_CMD_ENTER_OPEN_LOOP,
}
Motor_Var_StateCmd_T;

/*!
    @brief  [Var_OpenLoopCmd] Write-only commands on the OPEN_LOOP branch, each resolved to its Motor_OpenLoop_ function by _Motor_Var_OpenLoopCmd_Call().
    @remark The wire fixes these values, so the id lives here; Motor_OpenLoop.h holds only the functions.
    @see    [EnumIds.md § Fixed Values](../../../Docs/Design/EnumIds.md#fixed-values)
*/
typedef enum Motor_Var_OpenLoopCmd
{
    MOTOR_VAR_OPEN_LOOP_ENTER,   /* Enter State. optional pass sub statecmd */
    MOTOR_VAR_OPEN_LOOP_PHASE_OUTPUT,
    MOTOR_VAR_OPEN_LOOP_PHASE_ALIGN,
    MOTOR_VAR_OPEN_LOOP_ANGLE_ALIGN,
    MOTOR_VAR_OPEN_LOOP_JOG,
    MOTOR_VAR_OPEN_LOOP_RUN,
    // MOTOR_VAR_OPEN_LOOP_HOMING,
    // MOTOR_VAR_USER_SETPOINT_CURRENT_TEST, // Scalar of board rated peak I. Checks I calibration against an external meter
}
Motor_Var_OpenLoopCmd_T;

/*
    Calibration State Base Cmds
    Stop/Calibration/Fault State enforced same with Config
    Alternatively move type for separate policy handling
*/
typedef enum Motor_Var_CalibrationCmd
{
    MOTOR_VAR_CALIBRATION_ENTER,    /* Enter first before calling Substate */
    MOTOR_VAR_CALIBRATION_CMD_ADC,  /* Motor_ADC_Calibrate */
    MOTOR_VAR_CALIBRATION_CMD_VIRTUAL_HOME,
    MOTOR_VAR_CALIBRATION_CMD_ELECTRICAL,
    MOTOR_VAR_CALIBRATION_CMD_PID_TUNING,
    // MOTOR_VAR_CALIBRATION_SENSOR, /* Generic call for active type */
}
Motor_Var_CalibrationCmd_T;


/******************************************************************************/
/*
    Read-Only Ref
    static const
*/
/******************************************************************************/
typedef enum Motor_Var_Board
{
    MOTOR_VAR_BOARD_V_RATED,
    MOTOR_VAR_BOARD_I_RATED,
    MOTOR_VAR_BOARD_V_MAX,
    MOTOR_VAR_BOARD_I_MAX,
    MOTOR_VAR_BOARD_V_MAX_ADCU,
    MOTOR_VAR_BOARD_I_MAX_ADCU,
    MOTOR_VAR_BOARD_V_PHASE_R1,
    MOTOR_VAR_BOARD_V_PHASE_R2,
    MOTOR_VAR_BOARD_I_PHASE_R_BASE,
    MOTOR_VAR_BOARD_I_PHASE_R_MOSFETS,
    MOTOR_VAR_BOARD_I_PHASE_R_SHUNT,
    MOTOR_VAR_BOARD_I_PHASE_GAIN,
    MOTOR_VAR_BOARD_ROTOR_SENSOR_OPTION,
    MOTOR_VAR_BOARD_CONTROL_FREQ,           /* [Hz] MOTOR_CONTROL_FREQ, the turn base of the per-unit ψ and L */
}
Motor_Var_Board_T;


/******************************************************************************/
/*
    Debug/Diagnostic
*/
/******************************************************************************/
typedef enum Motor_Var_ConfigDebug
{
    MOTOR_VAR_SPEED_RATED_RPM,
    MOTOR_VAR_SPEED_V_REF_RPM,
    MOTOR_VAR_SPEED_V_SVPWM_REF_RPM,
    MOTOR_VAR_SPEED_V_MATCH_REF_RPM,
    MOTOR_VAR_SPEED_V_REF_DEG_PER_CYCLE,
    MOTOR_VAR_SPEED_V_SVPWM_REF_DEG_PER_CYCLE,
    MOTOR_VAR_V_SPEED_RATED_FRACT16,
    MOTOR_VAR_V_SPEED_REF_VOLTS,
}
Motor_Var_ConfigDebug_T;

int _Motor_Var_ConfigDebug_Get(const Motor_T * p_motor, Motor_Var_ConfigDebug_T varId);


/******************************************************************************/
/*
   Base Id Access
*/
/******************************************************************************/
int _Motor_Var_UserOut_Get(Motor_T * p_motor, Motor_Var_UserOut_T varId);

/* Caller handle access control */
int _Motor_Var_UserControl_Get(Motor_T * p_motor, Motor_Var_UserControl_T varId);
void _Motor_Var_UserControl_Set(Motor_T * p_motor, Motor_Var_UserControl_T varId, int varValue);
void _Motor_Var_UserSetpoint_Set(Motor_T * p_motor, Motor_Var_UserSetpoint_T varId, int varValue);

void _Motor_Var_StateCmd_Call(Motor_T * p_motor, Motor_Var_StateCmd_T varId, int varValue);
void _Motor_Var_OpenLoopCmd_Call(Motor_T * p_motor, Motor_Var_OpenLoopCmd_T varId, int varValue);
void _Motor_Var_CalibrationCmd_Call(Motor_T * p_motor, Motor_Var_CalibrationCmd_T varId, int varValue);

#include "Motor_Config.h"
int _Motor_Var_PidTuning_Get(Motor_T * p_motor, Motor_Var_ConfigPid_T varId);
void _Motor_Var_PidTuning_Set(Motor_T * p_motor, Motor_Var_ConfigPid_T varId, int varValue);

void Motor_Var_ConfigElectrical_Set(Motor_T * p_motor, Motor_Var_ConfigElectrical_T varId, int varValue);


/* static */
extern int Motor_Var_Board_Get(Motor_Var_Board_T varId);


// extern Nested Modules
// Hall_Config_T *  Motor_HallConfig(Motor_T * p_motor);