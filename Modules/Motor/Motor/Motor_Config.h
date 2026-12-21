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
    @file   Motor_Config.h
    @author FireSourcery
    @brief  Config Fields Interface. Part of User Interface.
            Modifying Config values. Derived calls keep in Motor.h/c
*/
/******************************************************************************/
#ifndef MOTOR_CONFIG_H
#define MOTOR_CONFIG_H

#include "Motor.h"

#include <stdint.h>
#include <stdbool.h>



/******************************************************************************/
/*

*/
/******************************************************************************/
extern void Motor_Config_Validate(Motor_Config_T * p_config);
extern bool Motor_Config_IsValid(const Motor_Config_T * p_config);
extern bool _Motor_Config_IsValidSpeed(const Motor_Config_T * p_config, uint16_t speedCeiling);
extern void Motor_Config_ValidateSpeed(Motor_Config_T * p_config, uint16_t speedCeiling);
extern void Motor_Config_ValidateVAlign(Motor_Config_T * p_config);
extern void Motor_Config_ValidateFw(Motor_Config_T * p_config);
extern void Motor_Config_ValidateFwSensorMode(Motor_Config_T * p_config);
extern uint16_t Motor_Config_SpeedFwLimit_Pu(const Motor_Config_T * p_config);


/******************************************************************************/
/*
    Config Field Id
    Preferably in dependency order. Simplify propagate write.
*/
/******************************************************************************/
/* direct field map or  */
typedef enum Motor_Var_ConfigCalibration
{
    MOTOR_VAR_COMMUTATION_MODE,       /* Motor_CommutationMode_T, if runtime supported */
    MOTOR_VAR_SENSOR_MODE,            /* RotorSensor_Id_T */
    MOTOR_VAR_DIRECTION_CALIBRATION,  /* Motor_DirectionCalibration_T */
    MOTOR_VAR_POLE_PAIRS,
    MOTOR_VAR_KV,                     /* rpm per bus volt, M = 2 [Motor_SetKv] */
    MOTOR_VAR_SPEED_RATED,
    MOTOR_VAR_V_SPEED_TUNING,
    MOTOR_VAR_IA_ZERO_ADCU,
    MOTOR_VAR_IB_ZERO_ADCU,
    MOTOR_VAR_IC_ZERO_ADCU,
    // MOTOR_VAR_I_PEAK_REF_ADCU,
    // MOTOR_VAR_PHASE_POLAR_MODE,
}
Motor_Var_ConfigCalibration_T;

/*
    Ramp / User Input
*/
typedef enum Motor_Var_ConfigActuation
{
    MOTOR_VAR_BASE_SPEED_LIMIT_FORWARD,
    MOTOR_VAR_BASE_SPEED_LIMIT_REVERSE,
    MOTOR_VAR_BASE_I_LIMIT_MOTORING,
    MOTOR_VAR_BASE_I_LIMIT_GENERATING,
    MOTOR_VAR_SPEED_RAMP_RATE,
    MOTOR_VAR_TORQUE_RAMP_RATE,
    MOTOR_VAR_OPEN_LOOP_POWER_LIMIT,
    MOTOR_VAR_I_ALIGN,
    MOTOR_VAR_V_ALIGN,
    MOTOR_VAR_ALIGN_TIME,
    MOTOR_VAR_OPEN_LOOP_RAMP_SPEED_FINAL,
    MOTOR_VAR_OPEN_LOOP_RAMP_SPEED_TIME,
    MOTOR_VAR_OPEN_LOOP_RAMP_I_FINAL,
    MOTOR_VAR_OPEN_LOOP_RAMP_I_TIME,
}
Motor_Var_ConfigActuation_T;

// typedef enum Motor_Var_ConfigActuationAlt
// {
//      MOTOR_VAR_SPEED_RAMP_TIME,
//      MOTOR_VAR_TORQUE_RAMP_TIME,
//      MOTOR_VAR_OPEN_LOOP_POWER_LIMIT,
// }
// Motor_Var_ConfigActuationAlt_T;

/*
    PID
    Fixed 16 Set with interface functions
    Shared with Tuning
*/
typedef enum Motor_Var_ConfigPid
{
    MOTOR_VAR_PID_SPEED_KP,
    MOTOR_VAR_PID_SPEED_KI,
    MOTOR_VAR_PID_SPEED_KD,
    MOTOR_VAR_PID_SPEED_SAMPLE_FREQ,
    MOTOR_VAR_PID_CURRENT_KP,
    MOTOR_VAR_PID_CURRENT_KI,
    MOTOR_VAR_PID_CURRENT_KD,
    MOTOR_VAR_PID_CURRENT_SAMPLE_FREQ,
}
Motor_Var_ConfigPid_T;

/* Same shape for AngleFreq and SI */
typedef enum Motor_Var_ConfigElectrical
{
    MOTOR_VAR_ELECTRICAL_PSI,
    MOTOR_VAR_ELECTRICAL_LD,
    MOTOR_VAR_ELECTRICAL_LQ,
    MOTOR_VAR_ELECTRICAL_RS,
    MOTOR_VAR_FW_ID_LIMIT,
    MOTOR_VAR_FW_ID_GAIN,
}
Motor_Var_ConfigElectrical_T;




/******************************************************************************/
/*

*/
/******************************************************************************/
int _Motor_Var_ConfigCalibration_Get(const Motor_Config_T * p_motor, Motor_Var_ConfigCalibration_T varId);
void _Motor_Var_ConfigCalibration_Set(Motor_Config_T * p_motor, Motor_Var_ConfigCalibration_T varId, int varValue);

int _Motor_Var_ConfigActuation_Get(const Motor_Config_T * p_motor, Motor_Var_ConfigActuation_T varId);
void _Motor_Var_ConfigActuation_Set(Motor_Config_T * p_motor, Motor_Var_ConfigActuation_T varId, int varValue);

int _Motor_Var_ConfigPid_Get(const Motor_Config_T * p_motor, Motor_Var_ConfigPid_T varId);
void _Motor_Var_ConfigPid_Set(Motor_Config_T * p_motor, Motor_Var_ConfigPid_T varId, int varValue);

int _Motor_Var_ConfigElectrical_Get(const Motor_Config_T * p_motor, Motor_Var_ConfigElectrical_T varId);
void _Motor_Var_ConfigElectrical_Set(Motor_Config_T * p_motor, Motor_Var_ConfigElectrical_T varId, int varValue);
int _Motor_Var_ConfigElectricalSi_Get(const Motor_Config_T * p_motor, Motor_Var_ConfigElectrical_T varId);
void _Motor_Var_ConfigElectricalSi_Set(Motor_Config_T * p_motor, Motor_Var_ConfigElectrical_T varId, int varValue);
int _Motor_Var_ConfigElectricalPu_Get(const Motor_Config_T * p_motor, Motor_Var_ConfigElectrical_T varId);
void _Motor_Var_ConfigElectricalPu_Set(Motor_Config_T * p_motor, Motor_Var_ConfigElectrical_T varId, int varValue);

#endif
