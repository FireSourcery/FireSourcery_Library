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
    @file   Motor_Intervention.c
    @author FireSourcery
    @brief  Motor Intervention SubStates
*/
/******************************************************************************/
#include "Motor_Intervention.h"

/******************************************************************************/
/*
    Intervention timeout - counts ControlTimerBase, one per control cycle [MOTOR_CONTROL_FREQ],
    not per PWM period: with KMC_PWM_ISR_DIVIDER 2 a count fixed at 20 kHz ran twice its stated time.
*/
/******************************************************************************/
/* Safe stop watchdog - escalate to fault if not stopped within this many control cycles */
#ifndef MOTOR_INTERVENTION_SAFE_STOP_WATCHDOG
#define MOTOR_INTERVENTION_SAFE_STOP_WATCHDOG MOTOR_CONTROL_CYCLES(10000U) /* 10 seconds */
#endif



/******************************************************************************/
/*
    Ramp Target is owned by user setters
    Intervention States used adjusted or alternate target.
*/
/******************************************************************************/
/*!
    @brief SubState: Torque Zero (ZTC)

    Immediate torque removal with active current control.
    Generates braking current only (no motoring).
    User may resume to Run by re-applying VOUT_PWM.
*/
/******************************************************************************/
static void TorqueZero_Entry(Motor_T * p_motor)
{
    Motor_Context_T * p_context = p_motor->P_MOTOR;
    Motor_ResetControlTimer(p_context);
    // Motor_SetFeedbackMode(p_motor, MOTOR_FEEDBACK_MODE_CURRENT); /* in case of voltage mode */
    // p_context->FeedbackMode = MOTOR_FEEDBACK_MODE_CURRENT; /* Torque control mode for active braking */
    /* seed Target to a small generating bias */
    // Ramp_SetTarget(&p_context->TorqueRamp, -1 * p_context->Direction * fract16_mul(Motor_ILimitGenerating(p_motor), 32768 / 20));
}

static void TorqueZero_Proc(Motor_T * p_motor)
{
    Motor_Context_T * p_context = p_motor->P_MOTOR;
    /* Filter the user's command: pass generating-side magnitude only */
    Motor_FOC_ProcTorqueReq(p_motor, _Motor_GeneratingOnly(p_context, Motor_GetUserICmd(p_context)));
    Motor_FOC_WriteDuty(p_motor);
}

static void TorqueZero_CaptureSpeed(Motor_T * p_motor)
{
    Motor_Context_T * p_context = p_motor->P_MOTOR;
    Motor_FOC_CaptureVSpeed(p_context);
    Motor_FOC_ResolveISupplyLimitsOnSpeed(p_motor);
    Motor_ResolveILimits(p_context);
}

static const State_Action_T TORQUE_ZERO_ACTION_TABLE[MOTOR_STATE_ACTION_TABLE_LENGTH] =
{
    [MOTOR_STATE_INPUT_ON_SPEED] = (State_Action_T)TorqueZero_CaptureSpeed,
#if defined(MOTOR_I_FEEDBACK_ON_PHASE)
    [MOTOR_STATE_INPUT_ON_PHASE] = (State_Action_T)Motor_FOC_ProcTorqueFeedback,
#endif
};

static State_T * TorqueZero_Next(Motor_T * p_motor)
{
    return NULL;
}

/* alternatively substate passive */
const State_T INTERVENTION_STATE_TORQUE_ZERO =
{
    .ID         = MOTOR_INTERVENTION_SUB_ID_TORQUE_ZERO,
    .PATH_ID    = { .Depth0 = MOTOR_STATE_ID_INTERVENTION, .Depth1 = MOTOR_INTERVENTION_SUB_ID_TORQUE_ZERO },

    .P_TOP      = &MOTOR_STATE_INTERVENTION,
    .P_PARENT   = &MOTOR_STATE_INTERVENTION,
    .DEPTH      = 1U,
    .ENTRY      = (State_Action_T)TorqueZero_Entry,
    .LOOP       = (State_Action_T)TorqueZero_Proc,
    .NEXT       = (State_Input0_T)TorqueZero_Next,
    .P_ACTION_TABLE = &TORQUE_ZERO_ACTION_TABLE[0U],
};


/******************************************************************************/
/*!
    @brief SubState: Speed Zero

    Active deceleration using speed PID targeting zero speed.
    Inherits Intervention_InputControl - user may resume to Run.
*/
/******************************************************************************/
static void SpeedZero_Entry(Motor_T * p_motor)
{
    Motor_Context_T * p_context = p_motor->P_MOTOR;
    /* Intervention_Entry calls MatchIVState */
    /* Match speed ramp to current speed for bumpless transfer */
    Motor_MatchSpeedTorqueState(p_context, Ramp_GetOutput(&p_context->TorqueRamp));
    Motor_ResetControlTimer(p_context);
}

static void SpeedZero_Proc(Motor_T * p_motor)
{
    Motor_Context_T * p_context = p_motor->P_MOTOR;
    Motor_FOC_ProcTorqueReq(p_motor, PID_GetOutput(&p_context->PidSpeed));
    Motor_FOC_WriteDuty(p_motor);
}

static State_T * SpeedZero_Next(Motor_T * p_motor)
{
    (void)p_motor;
    if (Motor_IsSpeedZero(p_motor->P_MOTOR)) { return &MOTOR_STATE_PASSIVE; }
    // if (Motor_IsSpeedFreewheelLimitRange(p_motor)) { return &MOTOR_STATE_PASSIVE; }
    return NULL;
}

static void SpeedZero_CaptureSpeed(Motor_T * p_motor)
{
    Motor_Context_T * p_context = p_motor->P_MOTOR;
    Motor_FOC_CaptureVSpeed(p_context);
    Motor_FOC_ResolveISupplyLimitsOnSpeed(p_motor);
    Motor_ResolveILimits(p_context); /* Before the speed loop clamps against them */
    Motor_FOC_CaptureSpeedHold(p_context); /* the current loop runs here in every feedback mode */
    Motor_ProcSpeedControlOf(p_context, 0); /* drive to zero speed */
}

/* Shared with SafeStop - action dispatch is leaf-only */
static const State_Action_T SPEED_ZERO_ACTION_TABLE[MOTOR_STATE_ACTION_TABLE_LENGTH] =
{
    [MOTOR_STATE_INPUT_ON_SPEED] = (State_Action_T)SpeedZero_CaptureSpeed,
#if defined(MOTOR_I_FEEDBACK_ON_PHASE)
    [MOTOR_STATE_INPUT_ON_PHASE] = (State_Action_T)Motor_FOC_ProcTorqueFeedback,
#endif
};

static const State_Input_T SPEED_ZERO_TRANSITION_TABLE[MOTOR_TRANSITION_TABLE_LENGTH] =
{
};

const State_T INTERVENTION_STATE_SPEED_ZERO =
{
    .ID         = MOTOR_INTERVENTION_SUB_ID_SPEED_ZERO,
    .PATH_ID    = { .Depth0 = MOTOR_STATE_ID_INTERVENTION, .Depth1 = MOTOR_INTERVENTION_SUB_ID_SPEED_ZERO },
    .P_TOP      = &MOTOR_STATE_INTERVENTION,
    .P_PARENT   = &MOTOR_STATE_INTERVENTION,
    .DEPTH      = 1U,
    .ENTRY      = (State_Action_T)SpeedZero_Entry,
    .LOOP       = (State_Action_T)SpeedZero_Proc,
    .NEXT       = (State_Input0_T)SpeedZero_Next,
    .P_TRANSITION_TABLE = &SPEED_ZERO_TRANSITION_TABLE[0U],
    .P_ACTION_TABLE = &SPEED_ZERO_ACTION_TABLE[0U],
};


/******************************************************************************/
/*!
    @brief SubState: Safe Stop (SS1)

    SpeedZero with user resume rejected - committed to stop.
    Inherits SpeedZero LOOP. Escalates to Fault on watchdog timeout.
*/
/******************************************************************************/
/* Entry from Run traverses SpeedZero_Entry. Entry from SpeedZero continues the ramp in progress. */
static void SafeStop_Entry(Motor_T * p_motor)
{
    Motor_ResetControlTimer(p_motor->P_MOTOR);
}

static State_T * SafeStop_Next(Motor_T * p_motor)
{
    Motor_Context_T * p_context = p_motor->P_MOTOR;
    if (Motor_IsSpeedZero(p_motor->P_MOTOR)) { return &MOTOR_STATE_PASSIVE; }
    if (p_context->ControlTimerBase > MOTOR_INTERVENTION_SAFE_STOP_WATCHDOG) { p_context->FaultFlags.SafeStopTimeout = 1U; return &MOTOR_STATE_FAULT; }
    return NULL;
}

static State_T * SafeStop_InputControl(Motor_T * p_motor, state_value_t phaseOutput)
{
    switch ((Phase_VOutMode_T)phaseOutput)
    {
        case PHASE_VOUT_Z:
        case PHASE_VOUT_0:      return Motor_IsSpeedZero(p_motor->P_MOTOR) ? &MOTOR_STATE_PASSIVE : NULL;
        case PHASE_VOUT_PWM:    return NULL; /* Reject resume, including brake */
        default:                return NULL;
    }
}

/* Committed. SafeStop re-entry would restart the watchdog */
static State_T * SafeStop_InputIntervention(Motor_T * p_motor, state_value_t statePtr) { (void)p_motor; (void)statePtr; return NULL; }

static const State_Input_T SAFE_STOP_TRANSITION_TABLE[MOTOR_TRANSITION_TABLE_LENGTH] =
{
    [MOTOR_STATE_INPUT_PHASE_OUTPUT]    = (State_Input_T)SafeStop_InputControl, /* override */
    [MOTOR_STATE_INPUT_INTERVENTION]    = (State_Input_T)SafeStop_InputIntervention, /* override */
};

const State_T INTERVENTION_STATE_SAFE_STOP =
{
    .ID         = MOTOR_SPEED_ZERO_SUB_ID_SAFE_STOP,
    .PATH_ID    = { .Depth0 = MOTOR_STATE_ID_INTERVENTION, .Depth1 = MOTOR_INTERVENTION_SUB_ID_SPEED_ZERO, .Depth2 = MOTOR_SPEED_ZERO_SUB_ID_SAFE_STOP },
    .P_TOP      = &MOTOR_STATE_INTERVENTION,
    .P_PARENT   = &INTERVENTION_STATE_SPEED_ZERO,
    .DEPTH      = 2U,
    .ENTRY      = (State_Action_T)SafeStop_Entry,
    .NEXT       = (State_Input0_T)SafeStop_Next,
    .P_TRANSITION_TABLE = &SAFE_STOP_TRANSITION_TABLE[0U],
    .P_ACTION_TABLE = &SPEED_ZERO_ACTION_TABLE[0U],
};
