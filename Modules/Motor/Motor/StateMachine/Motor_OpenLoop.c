/* SPDX-License-Identifier: GPL-3.0-or-later */
/* Copyright (C) 2025 FireSourcery. License: https://github.com/FireSourcery/FireSourcery_Library/blob/main/LICENSE */

/******************************************************************************/
/*!
    @file   Motor_OpenLoop.c
    @brief  OPEN_LOOP sub-states, and the commands on the OPEN_LOOP root that select them.
    @see    [Motor_StateMachine.md § OPEN_LOOP](../Motor_StateMachine.md#open_loop)
*/
/******************************************************************************/
#include "Motor_OpenLoop.h"


/******************************************************************************/
/*
    Phase Output
*/
/******************************************************************************/
static State_T * OpenLoop_PhaseOutput(Motor_T * p_motor, state_value_t mode)
{
    Motor_FOC_ClearFeedbackState(p_motor->P_MOTOR);
    Phase_ActivateVOut(&p_motor->PHASE, (Phase_VOutMode_T)mode);
    return NULL;
}

void Motor_OpenLoop_SetPhaseOutput(Motor_T * p_motor, Phase_VOutMode_T mode)
{
    static const StateMachine_TransitionCmd_T OPEN_LOOP_CMD_PHASE_OUTPUT = { .P_START = &MOTOR_STATE_OPEN_LOOP, .NEXT = (State_Input_T)OpenLoop_PhaseOutput, };
    StateMachine_HSM_InvokeTransition(&p_motor->STATE_MACHINE, &OPEN_LOOP_CMD_PHASE_OUTPUT, mode);
}


/******************************************************************************/
/*
    Phase Align, V mode, and Jog
*/
/******************************************************************************/
static void PhaseAlign_Entry(Motor_T * p_motor) { Phase_ActivateOutput(&p_motor->PHASE); }

/*!
    @brief  Holds the align duty its command wrote: no LOOP writes the duty.
    @remark Entered again on each command, so a running sub-state's LOOP stops writing over the align.
*/
static const State_T OPEN_LOOP_STATE_PHASE_ALIGN =
{
    .ID         = MOTOR_OPEN_LOOP_SUB_ID_PHASE_ALIGN,
    .PATH_ID    = { .Depth0 = MOTOR_STATE_ID_OPEN_LOOP, .Depth1 = MOTOR_OPEN_LOOP_SUB_ID_PHASE_ALIGN },
    .P_TOP      = &MOTOR_STATE_OPEN_LOOP,
    .P_PARENT   = &MOTOR_STATE_OPEN_LOOP,
    .DEPTH      = 1U,
    .ENTRY      = (State_Action_T)PhaseAlign_Entry,
    .LOOP       = NULL,
    .NEXT       = NULL,
};

static State_T * PhaseAlign(Motor_T * p_motor, Phase_Id_T align)
{
    Phase_Align_V(&p_motor->PHASE, align, VBus_Inv_Pu(p_motor->P_VBUS), _Motor_GetVAlign(p_motor->P_MOTOR));
    Angle_SetAngle(&p_motor->P_MOTOR->OpenLoopAngle, Phase_AngleOf(align));
    return &OPEN_LOOP_STATE_PHASE_ALIGN;
}

/*!
    @brief  PhaseAlign() at standstill only.
    @remark A fixed vector on a turning rotor has no current loop to bound it.
*/
static State_T * OpenLoop_PhaseAlign(Motor_T * p_motor, state_value_t align) { return (Motor_GetSpeedFeedback(p_motor->P_MOTOR) == 0U) ? PhaseAlign(p_motor, (Phase_Id_T)align) : NULL; }

static State_T * OpenLoop_Jog(Motor_T * p_motor, state_value_t direction)
{
    return OpenLoop_PhaseAlign(p_motor, (direction < 0) ? Phase_ReadAlignPrev(&p_motor->PHASE) : Phase_ReadAlignNext(&p_motor->PHASE));
}

void Motor_OpenLoop_SetPhaseAlign(Motor_T * p_motor, Phase_Id_T align)
{
    static const StateMachine_TransitionCmd_T OPEN_LOOP_CMD_PHASE_ALIGN = { .P_START = &MOTOR_STATE_OPEN_LOOP, .NEXT = (State_Input_T)OpenLoop_PhaseAlign, };
    StateMachine_HSM_InvokeTransition(&p_motor->STATE_MACHINE, &OPEN_LOOP_CMD_PHASE_ALIGN, align);
}

void Motor_OpenLoop_SetJog(Motor_T * p_motor, int8_t direction)
{
    static const StateMachine_TransitionCmd_T OPEN_LOOP_CMD_JOG = { .P_START = &MOTOR_STATE_OPEN_LOOP, .NEXT = (State_Input_T)OpenLoop_Jog, };
    StateMachine_HSM_InvokeTransition(&p_motor->STATE_MACHINE, &OPEN_LOOP_CMD_JOG, direction);
}


/******************************************************************************/
/*
    Angle Align, I mode
*/
/******************************************************************************/
static void AngleAlign_Entry(Motor_T * p_motor)
{
    Phase_ActivateT0(&p_motor->PHASE);
    Motor_FOC_StartAlignCmd(p_motor->P_MOTOR);
}

static void AngleAlign_Proc(Motor_T * p_motor)
{
    Motor_FOC_ProcAlignCmd(p_motor);
    Motor_FOC_WriteDuty(p_motor);
}

/*!
    @brief  The d-axis current at OpenLoopAngle, through the current loop.
*/
static const State_T OPEN_LOOP_STATE_ANGLE_ALIGN =
{
    .ID         = MOTOR_OPEN_LOOP_SUB_ID_ANGLE_ALIGN,
    .PATH_ID    = { .Depth0 = MOTOR_STATE_ID_OPEN_LOOP, .Depth1 = MOTOR_OPEN_LOOP_SUB_ID_ANGLE_ALIGN },
    .P_TOP      = &MOTOR_STATE_OPEN_LOOP,
    .P_PARENT   = &MOTOR_STATE_OPEN_LOOP,
    .DEPTH      = 1U,
    .ENTRY      = (State_Action_T)AngleAlign_Entry,
    .LOOP       = (State_Action_T)AngleAlign_Proc,
    .NEXT       = NULL,
};

static State_T * OpenLoop_AngleAlign(Motor_T * p_motor, state_value_t angle)
{
    Angle_SetAngle(&p_motor->P_MOTOR->OpenLoopAngle, angle);
    return &OPEN_LOOP_STATE_ANGLE_ALIGN;
}

void Motor_OpenLoop_SetAngleAlign(Motor_T * p_motor, angle16_t angle)
{
    static const StateMachine_TransitionCmd_T OPEN_LOOP_CMD_ANGLE_ALIGN = { .P_START = &MOTOR_STATE_OPEN_LOOP, .NEXT = (State_Input_T)OpenLoop_AngleAlign, };
    StateMachine_HSM_InvokeTransition(&p_motor->STATE_MACHINE, &OPEN_LOOP_CMD_ANGLE_ALIGN, angle);
}

void Motor_OpenLoop_SetAngleAlign_Phase(Motor_T * p_motor, Phase_Id_T align) { Motor_OpenLoop_SetAngleAlign(p_motor, Phase_AngleOf(align)); }


/******************************************************************************/
/*
    Run Chain: Start-Up Align, then Run
*/
/******************************************************************************/
static void Run_Entry(Motor_T * p_motor) { Motor_FOC_StartOpenLoop(p_motor->P_MOTOR); }

static void Run_Proc(Motor_T * p_motor)
{
    Motor_FOC_ProcOpenLoop(p_motor);
    Motor_FOC_WriteDuty(p_motor);
}

/*!
    @brief  The open-loop angle and current ramps, from OpenLoopAngle.
*/
static const State_T OPEN_LOOP_STATE_RUN =
{
    .ID         = MOTOR_OPEN_LOOP_SUB_ID_RUN,
    .PATH_ID    = { .Depth0 = MOTOR_STATE_ID_OPEN_LOOP, .Depth1 = MOTOR_OPEN_LOOP_SUB_ID_RUN },
    .P_TOP      = &MOTOR_STATE_OPEN_LOOP,
    .P_PARENT   = &MOTOR_STATE_OPEN_LOOP,
    .DEPTH      = 1U,
    .ENTRY      = (State_Action_T)Run_Entry,
    .LOOP       = (State_Action_T)Run_Proc,
    .NEXT       = NULL,
};

static void StartUpAlign_Entry(Motor_T * p_motor)
{
    TimerT_Periodic_Init(&p_motor->CONTROL_TIMER, p_motor->P_MOTOR->Config.AlignTime_Cycles);
    Motor_FOC_StartStartUpAlign(p_motor->P_MOTOR);
}

static void StartUpAlign_Proc(Motor_T * p_motor)
{
    Motor_FOC_ProcStartUpAlign(p_motor);
    Motor_FOC_WriteDuty(p_motor);
}

static State_T * StartUpAlign_Next(Motor_T * p_motor) { return (TimerT_Periodic_Poll(&p_motor->CONTROL_TIMER) == true) ? &OPEN_LOOP_STATE_RUN : NULL; }

/*!
    @brief  The align current at phase A for Config.AlignTime_Cycles, then OPEN_LOOP_STATE_RUN.
*/
static const State_T OPEN_LOOP_STATE_START_UP_ALIGN =
{
    .ID         = MOTOR_OPEN_LOOP_SUB_ID_START_UP_ALIGN,
    .PATH_ID    = { .Depth0 = MOTOR_STATE_ID_OPEN_LOOP, .Depth1 = MOTOR_OPEN_LOOP_SUB_ID_START_UP_ALIGN },
    .P_TOP      = &MOTOR_STATE_OPEN_LOOP,
    .P_PARENT   = &MOTOR_STATE_OPEN_LOOP,
    .DEPTH      = 1U,
    .ENTRY      = (State_Action_T)StartUpAlign_Entry,
    .LOOP       = (State_Action_T)StartUpAlign_Proc,
    .NEXT       = (State_Input0_T)StartUpAlign_Next,
};

static State_T * OpenLoop_StartUpRun(Motor_T * p_motor, state_value_t null)
{
    (void)null;
    if (Motor_Direction(p_motor->P_MOTOR) != MOTOR_DIRECTION_NULL)
    {
        Phase_ActivateV0(&p_motor->PHASE);
        return &OPEN_LOOP_STATE_START_UP_ALIGN;
    }
    return NULL;
}

void Motor_OpenLoop_StartRunChain(Motor_T * p_motor)
{
#if defined(MOTOR_OPEN_LOOP_RUN_ENABLE) || !defined(NDEBUG)
    static const StateMachine_TransitionCmd_T OPEN_LOOP_CMD_RUN = { .P_START = &MOTOR_STATE_OPEN_LOOP, .NEXT = (State_Input_T)OpenLoop_StartUpRun, };
    StateMachine_HSM_InvokeTransition(&p_motor->STATE_MACHINE, &OPEN_LOOP_CMD_RUN, 0);
#endif
}
